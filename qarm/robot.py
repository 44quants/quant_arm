# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Skills: what a person, a flow or an LLM asks the robot to do.

Every skill plans before it moves, verifies the result with sensors, and
returns a short dict with "ok" and a plain-language "msg" that a small model
can act on.  Units at this level: centimetres and degrees.
"""

from __future__ import annotations

import math
import threading
from typing import Callable

import numpy as np

from . import geometry as g, plan
from . import kin, mjcf
from .arm import Arm, ArmFault, Runner
from .house import WIPERS, Household, Reminders
from .kitchen import Kitchen, rot
from .result import SkillError, fail, ok
from .motion import Trajectory, Unreachable, line
from .plan import Obj, Planner

UPRIGHT = ("pot", "tray", "jar", "bowl", "lid", "spoon")  # never put down on their side
MAX_W = 0.064  # widest graspable width [m]
TIP = 0.009  # fingertip beyond the TCP
STALL = np.array([j.peak_nm for j in g.JOINTS])
HEAVY = 0.75  # largest share of the stall torque used for holding something
SPEEDS = {"slow": 0.35, "normal": 0.75, "fast": 1.0}


class Robot(Kitchen, Household):
    def __init__(self, arms: list[Arm], mounts, runner: Runner, perceive: Callable[[], list[Obj]]):
        self.arms = {a.name: a for a in arms}
        self.mounts = {m.name: m for m in mounts}
        self.runner, self.perceive = runner, perceive
        self.plan = Planner(mounts)
        self.held: dict[str, dict] = {}
        self.speed = SPEEDS["normal"]
        self.zones: list[Obj] = []  # keep-out boxes: no part of an arm may enter
        self.busy = threading.Lock()
        self.cancelled = threading.Event()
        self.on_event: Callable[[str], None] = lambda m: None
        self.pump: Callable[[str, float], None] | None = None
        self.soil: Callable[[], dict] | None = None  # plant word -> moisture in percent
        self.eyes: dict = {}  # arm -> wrist camera
        self.faces = None  # qarm.faces.Faces, loaded on first use
        self.places: dict[str, tuple] = {}  # tool -> grip pose where it was first taken from
        self.reminders, self.buttons = Reminders(), {}
        self.memory = None  # qarm.vision.WorldModel when the arm sees with its camera

    # ---- scene -----------------------------------------------------------------
    def objects(self) -> dict[str, Obj]:
        objs = {o.name: o for o in self.perceive()}
        for a, h in self.held.items():
            if h["name"] in objs:
                objs[h["name"]].held_by = a
        return objs

    def _sync(self, ignore=()):
        objs = self.objects()
        joints = {n: (a.q_ref, a.state.grip) for n, a in self.arms.items()}
        held = {a: (h["name"], h["R"], h["p"]) for a, h in self.held.items()}
        for h in self.held.values():  # the box of a held thing keeps the axes it had when it was grasped
            if h["name"] in objs:
                objs[h["name"]].size = np.asarray(h["size"], float)
        self.plan.update(joints, [*self.zones, *objs.values()], ignore, held)
        return objs

    def find(self, name: str) -> Obj:
        objs = self.objects()
        if name in objs:
            return objs[name]
        key = name.lower().strip().replace(" ", "_")
        for o in objs.values():
            if key == o.name.lower() or name.lower().strip() == o.label.lower():
                return o
        part = [o for o in objs.values() if key in o.name.lower()]
        if len(part) == 1:
            return part[0]
        raise SkillError(f"there is no '{name}' on the table. Visible: {', '.join(objs) or 'nothing'}")

    # ---- motion primitives ------------------------------------------------------
    def _run(self, arm: Arm, path, speed=None, guard=None) -> bool:
        """Execute joint waypoints. Returns False when a guarded move touched something."""
        if self.cancelled.is_set():
            raise SkillError("cancelled")
        t = Trajectory(path, speed or self.speed)
        arm.guard = guard
        arm.run(t)
        self.runner.wait(until=lambda: not arm.busy or self.cancelled.is_set(), timeout=t.T / max(arm.scale, 0.05) + 5)
        arm.guard = None
        if self.cancelled.is_set():
            arm.hold()
            raise SkillError("cancelled")
        if arm.fault:
            raise ArmFault(arm.fault)
        self._settle(arm)
        return not arm.contact

    def _settle(self, arm: Arm, tol=0.004, timeout=0.35):
        self.runner.wait(until=lambda: float(np.abs(arm.state.dq).max()) < 0.03 and float(np.abs(arm.state.q - arm.q_ref).max()) < tol, timeout=timeout)

    def _goto(self, arm: Arm, q, ignore=(), speed=None):
        self._sync(ignore)
        self._run(arm, self.plan.connect(arm.name, arm.q_ref, q), speed)

    def _line(self, arm: Arm, p, R=None, speed=0.5, guard=None):
        """Straight TCP move to a world point."""
        m = self.mounts[arm.name]
        B = kin.rz(math.radians(m.yaw)).T
        return self._run(arm, line(arm.q_ref, B @ (np.asarray(p) - m.pos), None if R is None else B @ R), speed, guard)

    def _tcp(self, arm: Arm):
        return self.plan.tcp(arm.name, arm.q_ref)

    def _grip(self, arm: Arm, opening, force=20.0, wait=True):
        arm.gripper(opening, force)
        if not wait:
            return
        self.runner.wait(0.05)
        last = [arm.state.grip, 0]

        def still():
            moved = abs(arm.state.grip - last[0]) > 1e-5
            last[0], last[1] = arm.state.grip, 0 if moved else last[1] + 1
            return last[1] > 8 and abs(arm.grip_ref - arm.grip_cmd) < 1e-6

        self.runner.wait(until=still, timeout=2.0)

    def set_zones(self, zones: list[dict]):
        """Keep-out boxes in cm: {name, min=[x, y, z], max=[x, y, z]}. Planned around, and watched live."""
        self.zones = []
        for z in zones:
            lo, hi = np.array(z["min"], float) / 100, np.array(z["max"], float) / 100
            if (hi <= lo).any():
                raise ValueError(f"zone {z.get('name')}: max must be larger than min")
            self.zones.append(Obj(f"zone {z.get('name', len(self.zones) + 1)}", (lo + hi) / 2, hi - lo, fixed=True))
        for n, a in self.arms.items():
            a.zone_check = (lambda q, n=n: self._in_zone(n, q)) if self.zones else None

    def _in_zone(self, arm, q):
        p, R = self.plan.tcp(arm, q)
        for pt in (p, p - R[:, 2] * 0.10, p - R[:, 2] * 0.16):  # finger tips, gripper, wrist
            for z in self.zones:
                if (np.abs(pt - z.pos) < z.size / 2 - 0.005).all():
                    return f"entered keep-out {z.name}"
        return None

    def plan_tcp(self, arm: str, q):
        return self.plan.tcp(arm, q)

    def jog(self, arm: str, q) -> str | None:
        """Stream a joint target from a slider or a 3-D handle. Returns why not, if refused."""
        a = self.arms[arm]
        if a.fault:
            return f"stopped: {a.fault}"
        if not self.busy.acquire(timeout=0.02):
            return "busy with another task"
        try:
            q = np.clip(q, kin.LO, kin.HI)
            self._sync([h["name"] for h in self.held.values()])
            hit = self.plan.hit(arm, q)
            if hit and self.plan.hit(arm, a.q_ref) is None:
                return f"that pose touches {hit}"
            a.stream(q)
        finally:
            self.busy.release()
        return None

    # ---- grasp planning -------------------------------------------------------------
    def _grasps(self, o: Obj, arm: Arm, crowded=False):
        """Candidate TCP poses (p, R, opening), best first."""
        if o.info.get("grip"):
            return self._grip_grasps(o, arm)
        base = np.asarray(self.mounts[arm.name].pos)
        az = math.atan2(o.pos[1] - base[1], o.pos[0] - base[0])
        s = o.size
        out = []
        if o.round:
            w = float(max(s[0], s[1]))
            closings = [(az + math.pi / 2 + d, w) for d in ((0, 0.25, -0.25, 0.75, -0.75, 1.25, -1.25) if crowded else (0, 0.5, -0.5, 1.0, -1.0, math.pi / 2))]
        else:
            closings = [(o.yaw, float(s[0])), (o.yaw + math.pi / 2, float(s[1]))]
            closings.sort(key=lambda c: c[1])
        closings = [c for c in closings if c[1] <= MAX_W]
        # something thin on a stand: close where it sticks out, or the stand comes along
        below = self._under(o, self.objects()) if s[2] <= 0.012 else None

        def overhang(ca, w):
            if below is None:
                return 0.0
            c_, s_ = abs(math.cos(ca - below.yaw)), abs(math.sin(ca - below.yaw))
            return (w - below.size[0] * c_ - below.size[1] * s_) / 2

        closings.sort(key=lambda c: overhang(*c) < 0.004)
        if not closings:
            raise SkillError(f"{o.name} is {min(s[0], s[1]) * 100:.1f} cm wide, the gripper opens {MAX_W * 100:.1f} cm")
        if s[2] < 0.004 and o.bottom < 0.004:
            raise SkillError(f"{o.name} lies flat and is only {s[2] * 1000:.0f} mm thick, fingers cannot get under it. Ask the person to put it on a stand or edge")
        z_mid = o.pos[2] if s[2] < 0.045 else o.top - 0.022
        if crowded and s[2] > 0.028:
            z_mid = o.top - 0.011  # just the tip of the fingers: keeps the gripper body above the neighbours
        side_only = o.kind == "pot"
        pitches = (100, 108, 92, 116) if side_only else (180, 165, 150, 135, 120, 105, 95)
        for pi_, pitch in enumerate(pitches):
            if pitch < 125 and s[2] < 0.05 and not side_only:
                continue  # flat things are only taken from above
            for ci, (ca, w) in enumerate(closings):
                # finger tips stay 2 mm above the table, but reach 3 mm below an overhanging edge
                z_top = max(z_mid, o.bottom + TIP + (0.002 if below is None else -0.003 if overhang(ca, w) >= 0.004 else 0.0005))
                for yaw in (ca - math.pi / 2, ca + math.pi / 2):
                    d = kin.wrap(yaw - az)
                    if pitch != 180 and abs(d) > math.radians(75):
                        continue
                    z = z_top if pitch > 125 else max(o.pos[2], 0.034 + 0.02 * (pitch < 100))
                    if side_only:
                        z = max(o.bottom + 0.035, o.top - 0.018)
                    R = kin.tool_rotation(pitch, yaw)
                    out.append((pi_ * 1.0 + ci * 0.6 + abs(d) * 0.15, np.array([o.pos[0], o.pos[1], z]), R, min(w + 0.014, g.GRIP_STROKE / 1000)))
        out.sort(key=lambda c: c[0])
        return [c[1:] for c in out]

    def _solve(self, arm: Arm, p, R, back, ignore):
        """Joint vectors (pre, at) with a free straight approach between them, or a reason."""
        why = "out of reach"
        pre = p - R[:, 2] * back
        for q in self.plan.ik(arm.name, p, R, arm.q_ref):
            h = self.plan.hit(arm.name, q)
            if h:
                why = f"blocked by {h}"
                continue
            m = self.mounts[arm.name]
            B = kin.rz(math.radians(m.yaw)).T
            try:
                pts = line(q, B @ (pre - m.pos), B @ R)
            except Unreachable:
                why = "no straight approach"
                continue
            h = self.plan.path_hit(arm.name, pts)
            if h:
                why = f"approach blocked by {h}"
                continue
            return pts[-1], q, None
        return None, None, why

    def _choose(self, name, p=None) -> list[Arm]:
        if name:
            if name not in self.arms:
                raise SkillError(f"no arm '{name}', use one of {', '.join(self.arms)}")
            return [self.arms[name]]
        arms = [a for a in self.arms.values()]
        if p is not None:
            arms.sort(key=lambda a: float(np.linalg.norm(np.asarray(self.mounts[a.name].pos)[:2] - np.asarray(p)[:2])))
        return arms

    # ---- skills -----------------------------------------------------------------------
    def look(self, scan=False):
        """What is on the table."""
        if scan and self.memory:
            self.memory.refresh()
        objs = self.objects()
        if self.soil:
            for k, pct in self.soil().items():
                for o in objs.values():
                    if k.lower() in f"{o.name} {o.label or ''}".lower():
                        o.info["soil_moisture_pct"] = pct
        rows = []
        for o in objs.values():
            r = dict(name=o.name, what=o.label or o.kind, x=round(float(o.pos[0]) * 100, 1), y=round(float(o.pos[1]) * 100, 1),
                     top=round(o.top * 100, 1), size_cm=[round(float(v) * 100, 1) for v in o.size])
            if o.held_by:
                r["held_by"] = o.held_by
            under = self._under(o, objs)
            if under:
                r["in" if under.kind == "tray" else "on"] = under.name
            r.update({k: v for k, v in o.info.items() if k not in ("grip", "solids")})
            rows.append(r)
        return ok(f"{len(rows)} objects", objects=rows,
                  arms={n: dict(holding=self.held.get(n, {}).get("name"), x=round(m.pos[0] * 100), y=round(m.pos[1] * 100)) for n, m in self.mounts.items()})

    @staticmethod
    def _under(o: Obj, objs) -> Obj | None:
        if o.held_by:
            return None
        for b in objs.values():
            if b.name == o.name or b.held_by:
                continue
            d = kin.rz(-b.yaw) @ (o.pos - b.pos)
            if abs(d[0]) < b.size[0] / 2 and abs(d[1]) < b.size[1] / 2:
                if b.kind == "tray" and o.bottom < b.top:
                    return b
                if -0.004 < o.bottom - b.top < 0.012:
                    return b
        return None

    def pick(self, name: str, arm: str | None = None, force: float | None = None):
        o = self.find(name)
        if o.held_by:
            return ok(f"{o.held_by} already holds {o.name}") if arm in (None, o.held_by) else fail(f"{o.name} is held by {o.held_by}; use handover")
        if o.fixed:
            return fail(f"{o.name} is fixed to the table")
        if o.info.get("grip") is None and o.kind == "bowl":
            return fail("the bowl stays on the scale")
        above = [x.name for x in self.objects().values() if self._under(x, {o.name: o}) and x.name != o.name]
        if above and o.kind != "tray":
            return fail(f"{above[0]} is on top of {o.name}; move it first")
        why = "no free arm"
        for a in self._choose(arm, o.pos):
            if a.name in self.held:
                why = f"{a.name} is holding {self.held[a.name]['name']}; place it first"
                continue
            self._sync((o.name,))
            # second pass for crowded spots: fingers open less, shorter approach
            near = [(*x, b) for b in (0.055, 0.04) for x in self._grasps(o, a)] if o.info.get("grip") else [(*x[:2], x[2] - 0.006, 0.045) for x in self._grasps(o, a, True)]
            for p, R, opening, back in [(*x, 0.07) for x in self._grasps(o, a)] + near:
                self.plan.d.qpos[self.plan.jadr[a.name]] = opening / 2
                pre, at, why = self._solve(a, p, R, back, ())
                if at is None:
                    continue
                try:
                    return self._pick(a, o, p, R, pre, at, opening, force)
                except Unreachable as e:
                    why = str(e)
        return fail(f"cannot pick {o.name}: {why}")

    def _pick(self, a: Arm, o: Obj, p, R, pre, at, opening, force):
        self.on_event(f"{a.name}: reaching for {o.name}")
        fragile = o.info.get("fragile")
        soft = any(w in f"{o.name} {o.label}".lower() for w in WIPERS)
        force = force or (6.0 if fragile else 10.0 if soft else 40.0 if o.info.get("grip", {}).get("keyed") else 22.0)
        self._grip(a, opening, wait=False)
        self._sync()  # the free-space move must also avoid the target itself
        self.plan.d.qpos[self.plan.jadr[a.name]] = opening / 2
        self._run(a, self.plan.connect(a.name, a.q_ref, pre))
        self._run(a, line(a.q_ref, kin.fk(at)[0], kin.fk(at)[1]), 0.45)
        self._grip(a, 0.0, force)
        width = a.state.grip
        if width < 0.0012:
            self._grip(a, opening)
            self._line(a, self._tcp(a)[0] - R[:, 2] * 0.06)
            return fail(f"closed on nothing; {o.name} was not where I saw it. Look again")
        tp, tR = self._tcp(a)
        self.places.setdefault(o.name, (tp, tR))
        self.held[a.name] = dict(name=o.name, R=tR.T @ kin.rz(o.yaw), p=tR.T @ (o.pos - tp), width=width, kind=o.kind, size=o.size, bottom=tp[2] - o.bottom, home=self.places[o.name])
        a.set_payload(0, self.held[a.name]["p"])
        if o.info.get("grip") or float(np.prod(o.size)) > 1.5e-4:  # may be heavy: lift a little and feel the weight first
            keep, a.lim.collision = a.lim.collision, 0
            try:
                for dz in (0.002, 0.004, 0.006, 0.009):  # the weight comes onto the arm bit by bit and is felt each time
                    self._line(a, tp + [0, 0, dz], tR, 0.2)
                    a.set_payload(max(self._mass(a, 0.15), 0.0))
                    share = np.abs(a.gravity(a.q_ref)) / STALL
                    if share.max() > HEAVY:  # the servos cut their own torque above 80 % of stall: never go near it
                        grams = a.payload * 1000
                        self._line(a, tp, tR, 0.2)
                        self._release(a)
                        return fail(f"{o.name} is too heavy for me here: {grams:.0f} g or more loads J{int(share.argmax()) + 1} to {share.max():.0%} of its limit. Take some out or bring it closer")
            finally:
                a.lim.collision = keep
        out = o.info.get("grip", {}).get("exit")
        if out:  # leaves its holder sideways
            out = kin.rz(o.yaw) @ np.asarray(out)
            self.held[a.name]["exit"] = out
            self._line(a, tp + [0, 0, out[2]], tR, 0.3)
            self._line(a, tp + out, tR, 0.4)
        else:
            self._back_off(a, [tp + [0, 0, dz] for dz in (0.07, 0.04, 0.02)], o.name, 0.45)
        if a.state.grip < 0.0012 or a.state.grip < width - 0.006:
            self._forget_held(a, dropped=True)
            return fail(f"{o.name} slipped out of the fingers")
        kg = max(self._mass(a), 0.0)  # rough: gear friction hides up to about 80 g, see weigh()
        a.set_payload(kg if kg > 0.015 else 0.0)
        heavy = kg > 0.6
        return ok(f"{a.name} holds {o.name}" + (f"; it is heavy (about {kg * 1000:.0f} g), keep it close to the base" if heavy else ""), arm=a.name, width_mm=round(width * 1000, 1))

    def place(self, x: float | None = None, y: float | None = None, on: str | None = None, arm: str | None = None, yaw: float | None = None):
        if not self.held:
            return fail("nothing is held; pick something first")
        if arm is None:
            if len(self.held) > 1:
                return fail(f"both arms hold something; say which arm ({', '.join(self.held)})")
            arm = next(iter(self.held))
        if arm not in self.held:
            return fail(f"{arm} holds nothing")
        a, h = self.arms[arm], self.held[arm]
        objs = self.objects()
        target = None
        if on:
            target = self.find(on)
            if target.name == h["name"]:
                return fail(f"{target.name} is the thing being held; choose another target")
            where = f"{'in' if target.kind == 'tray' else 'on'} {target.name}"
        else:
            if x is None or y is None:
                return fail("give x and y in cm, or 'on' with an object name")
            half = float(sorted(h["size"])[1]) / 2
            for o in objs.values():
                if o.name != h["name"] and not o.held_by:
                    gap = np.hypot(o.pos[0] - x / 100, o.pos[1] - y / 100) - half * 0.8 - min(o.size[:2]) / 2
                    if gap < 0:
                        return fail(f"({x:.0f}, {y:.0f}) is occupied by {o.name}. {self._suggest(a, x / 100, y / 100, half, objs, h['name'])}. To use exactly this place, put {h['name']} down there first, move {o.name} away, then come back")
            where = f"at ({x:.0f}, {y:.0f})"
        self._sync([h["name"]])
        why, room = "out of reach", target is None
        m = self.mounts[arm]
        B = kin.rz(math.radians(m.yaw)).T
        tries = 0
        poses = self._rest_poses(a, h, yaw)
        if target is None or target.kind == "tray":
            # far away the wrist cannot stay vertical: lean outwards a little, the object settles flat
            c = np.array([x / 100, y / 100]) if target is None else target.pos[:2]
            d = (c - np.asarray(m.pos)[:2]) / max(float(np.linalg.norm(c - np.asarray(m.pos)[:2])), 1e-6)
            s = np.asarray(h["size"], float)
            for deg in (8, 15, 22):
                T = rot(np.array([d[1], -d[0], 0.0]), math.radians(deg))
                for Ro, half in poses[:8]:
                    if deg > 8 and half[2] > 1.6 * min(half[:2]):
                        continue  # tall things would topple
                    Rt = T @ Ro
                    poses.append((Rt, np.array([sum(abs(Rt[i, n]) * s[n] / 2 for n in range(3)) for i in range(3)])))
        # first the best spots for every way to hold it, then some spread over the rest of the tray
        tray = target is not None and target.kind == "tray"
        rounds = [(P, wave, 0.0) for wave in ((slice(0, 4), slice(4, None, 7)) if tray else (slice(0, 4),)) for P in poses]
        if tray and not any(o.info.get("fragile") for o in objs.values() if o.name == h["name"]) and h["kind"] != "pot":
            # no room for the fingers beside the other things: let it drop the last 2 or 3.5 cm
            rounds += [(P, slice(0, None, 5), drop) for drop in (0.02, 0.035) for P in poses[:8]]
        for (Ro, half), wave, drop in rounds:
            if target is None:
                spots = [(x / 100, y / 100, 0.0)]
            else:
                spots = self._free_spots(target, half, h, objs, x, y)
            room = room or bool(spots)
            R1 = Ro @ h["R"].T
            if R1[2, 2] > -0.05:  # the gripper would have to come from below
                continue
            c = R1 @ h["p"]
            for tx, ty, support in spots[wave][:4]:
                p1 = np.array([tx - c[0], ty - c[1], support + half[2] - c[2] + 0.004 + drop])
                if target is None or target.kind == "tray":  # fingers may reach below a thin object
                    p1[2] = max(p1[2], support + 0.003 - TIP * R1[2, 2])
                if p1[2] + TIP * R1[2, 2] < -0.001:
                    continue
                for lift in (0.06, 0.03):
                    for q in self.plan.ik(arm, p1 + [0, 0, lift], R1, a.q_ref)[:3]:
                        hit = self.plan.hit(arm, q)
                        if hit:
                            why = f"blocked by {hit}"
                            continue
                        try:
                            down = line(q, B @ (p1 - m.pos), B @ R1)
                            hit = self.plan.path_hit(arm, down[:-1])
                            if not hit:  # room to open the fingers down there?
                                J = self.plan.d.qpos[self.plan.jadr[arm]].copy()
                                self.plan.d.qpos[self.plan.jadr[arm]] = min(h["width"] + 0.016, g.GRIP_STROKE / 1000) / 2
                                hit = self.plan.hit(arm, down[-1])
                                self.plan.d.qpos[self.plan.jadr[arm]] = J
                            if hit:
                                why = f"blocked by {hit}"
                                continue
                            tries += 1
                            if tries > 6:
                                return fail(f"cannot place {h['name']} {where}: {why}")
                            path = self.plan.connect(arm, a.q_ref, q)
                        except Unreachable as e:
                            why = str(e)
                            continue
                        self.on_event(f"{arm}: placing {h['name']} {where}")
                        self._run(a, path)
                        if a.state.grip < h["width"] - 0.006:
                            self._forget_held(a, dropped=True)
                            return fail(f"{h['name']} was lost on the way")
                        self._line(a, p1 - [0, 0, 0.004], speed=0.3, guard=1.0)  # stops on contact
                        self._release(a)
                        return ok(f"{h['name']} placed {where}")
        if not room:
            return fail(f"there is no room left on {target.name}")
        if target is None and "out of reach" in why:
            why += f". {self._suggest(a, x / 100, y / 100, float(sorted(h['size'])[1]) / 2, objs, h['name'])}"
        return fail(f"cannot place {h['name']} {where}: {why}")

    def _suggest(self, a: Arm, x, y, half, objs, skip) -> str:
        """The free, reachable table spot nearest to (x, y), in words."""
        base = np.asarray(self.mounts[a.name].pos)[:2]
        best = None
        for gx in np.arange(-0.10, 0.45, 0.02):
            for gy in np.arange(-0.62, 0.63, 0.02):
                rad = float(np.hypot(gx - base[0], gy - base[1]))
                if not 0.17 < rad < 0.34 or gx - base[0] < 0.02:
                    continue
                if all(np.hypot(o.pos[0] - gx, o.pos[1] - gy) - half - float(np.hypot(*o.size[:2])) / 2 > 0.022 for o in [*objs.values(), *self.zones] if o.name != skip):
                    d = float(np.hypot(gx - x, gy - y))
                    if best is None or d < best[0]:
                        best = (d, gx, gy)
        return f"Nearest free spot: ({best[1] * 100:.0f}, {best[2] * 100:.0f})" if best else "The table is full around here"

    def _rest_poses(self, a: Arm, h, yaw=None):
        """Stable orientations of the held object, least wrist motion first: (R, half extents)."""
        R0 = self._tcp(a)[1] @ h["R"]
        s = np.asarray(h["size"], float)
        out = []
        for k in range(3):
            if h["kind"] in UPRIGHT and k != 2:
                continue
            i, j = [n for n in range(3) if n != k]
            if k != 2 and min(s[i], s[j]) < 0.4 * s[k]:
                continue  # would topple
            for sg in (1, -1) if h["kind"] not in (*UPRIGHT, "pcb") else (1,):
                for ang in np.linspace(0, 2 * math.pi, 16, endpoint=False):
                    up = np.array([0, 0, 1.0]) * sg
                    ex = np.array([math.cos(ang), math.sin(ang), 0])
                    R = np.zeros((3, 3))
                    R[:, k], R[:, i] = up, ex
                    R[:, j] = np.cross(up, ex) if (k, i, j) in ((0, 1, 2), (1, 2, 0), (2, 0, 1)) else np.cross(ex, up)
                    if yaw is not None and k == 2 and abs(kin.wrap(ang - math.radians(yaw))) > 0.21:
                        continue
                    turn = math.acos(max(-1, min(1, (np.trace(R0.T @ R) - 1) / 2)))
                    half = np.array([sum(abs(R[r, n]) * s[n] / 2 for n in range(3)) for r in range(3)])
                    out.append((turn + (0.6 if k != 2 else 0), R, half))
        out.sort(key=lambda t: t[0])
        return [(R, half) for _, R, half in out]

    def _free_spots(self, t: Obj, half, h, objs, x, y):
        """Spots (x, y, support height) on or in t, clear of its contents, best first."""
        inside = t.kind == "tray"
        support = t.bottom + 0.004 if inside else t.top
        if x is not None and y is not None and abs(x / 100 - t.pos[0]) < t.size[0] / 2 and abs(y / 100 - t.pos[1]) < t.size[1] / 2:
            return [(x / 100, y / 100, support)]
        others = [o for o in objs.values() if o.name not in (h["name"], t.name) and not o.held_by and self._under(o, {t.name: t})]
        c, s_ = abs(math.cos(t.yaw)), abs(math.sin(t.yaw))
        hx, hy = half[0] * c + half[1] * s_, half[0] * s_ + half[1] * c
        lim = t.size[:2] / 2 - np.array([hx, hy]) - 0.005
        if inside and lim.min() < -0.001:
            return []
        out = []
        for fx in np.linspace(-1, 1, 9) if inside else (0.0,):
            for fy in np.linspace(-1, 1, 9) if inside else (0.0,):
                p = t.pos + kin.rz(t.yaw) @ [fx * max(lim[0], 0), fy * max(lim[1], 0), 0]
                gap = 1.0
                for o in others:
                    oc, os_ = abs(math.cos(o.yaw)), abs(math.sin(o.yaw))
                    ox, oy = (o.size[0] * oc + o.size[1] * os_) / 2, (o.size[0] * os_ + o.size[1] * oc) / 2
                    gap = min(gap, max(abs(o.pos[0] - p[0]) - ox - half[0], abs(o.pos[1] - p[1]) - oy - half[1]))
                if gap > 0.004:
                    # fill trays from a corner, so that later things still fit
                    out.append(((fx + fy) * 0.5 + min(gap, 0.012) * 40 if inside else 0.0, p))
        out.sort(key=lambda t: -t[0])
        return [(float(p[0]), float(p[1]), support) for _, p in out]

    def _forget_held(self, a: Arm, dropped=False):
        """The gripper no longer holds anything. Keeps the camera-based memory of the table right."""
        h = self.held.get(a.name)
        if h and self.memory:
            self.memory.let_go(h["name"], dropped)
        a.set_payload(0, (0, 0, 0))
        return self.held.pop(a.name, None)

    def _back_off(self, a: Arm, goals, ignore, speed):
        """Take the first straight move that is reachable and touches nothing, not even the arm itself."""
        self._sync((ignore,) if ignore else ())
        m = self.mounts[a.name]
        B = kin.rz(math.radians(m.yaw)).T
        for strict in (True, False):  # second round: we may start in contact, so forgive the first third
            self.plan.clear = plan.CLEAR if strict else 0.0
            try:
                for p in goals:
                    try:
                        path = line(a.q_ref, B @ (np.asarray(p) - m.pos))
                    except Unreachable:
                        continue
                    if self.plan.path_hit(a.name, path if strict else path[len(path) // 3 :]) is None:
                        self._run(a, path, speed)
                        return True
            finally:
                self.plan.clear = plan.CLEAR
        return False  # stay; the next planned move finds its own way out

    def _release(self, a: Arm):
        h = self._forget_held(a)
        w = (h["width"] if h else a.state.grip) + 0.016
        self._grip(a, min(w, g.GRIP_STROKE / 1000), 25)
        p, R = self._tcp(a)
        self._back_off(a, [p - R[:, 2] * b for b in (0.07, 0.045, 0.025)] + [p + [0, 0, 0.05]], h and h["name"], 0.6)

    def open(self, arm: str | None = None):
        a = self._choose(arm or next(iter(self.held), None))[0]
        self._forget_held(a, dropped=True)
        self._grip(a, g.GRIP_STROKE / 1000, 25)
        return ok(f"{a.name} gripper open")

    def move(self, x: float, y: float, z: float, pitch: float = 180.0, arm: str | None = None):
        """Move the fingertips' centre to a point (cm)."""
        p = np.array([x, y, z]) / 100
        why = "out of reach"
        for a in self._choose(arm, p):
            self._sync(tuple(h["name"] for h in self.held.values()))
            base = np.asarray(self.mounts[a.name].pos)
            az = math.atan2(p[1] - base[1], p[0] - base[0])
            for dp in (0, -15, 15, -30, 30, -45, -60, -80):
                if not 60 <= pitch + dp <= 180:
                    continue
                for q in self.plan.ik(a.name, p, kin.tool_rotation(pitch + dp, az), a.q_ref):
                    h = self.plan.hit(a.name, q)
                    if h:
                        why = f"would touch {h}"
                        continue
                    try:
                        self._goto(a, q, tuple(v["name"] for v in self.held.values()))
                    except Unreachable as e:
                        why = str(e)
                        continue
                    return ok(f"{a.name} at ({x:.0f}, {y:.0f}, {z:.0f})")
        return fail(f"cannot reach ({x:.0f}, {y:.0f}, {z:.0f}): {why}. {self.reach_hint()}")

    def reach_hint(self):
        return "Reach: 13 to 42 cm from an arm's base, heights 2 to 45 cm; bases at " + ", ".join(
            f"{n} ({m.pos[0] * 100:.0f}, {m.pos[1] * 100:.0f})" for n, m in self.mounts.items())

    def home(self, arm: str | None = None):
        for a in [self.arms[arm]] if arm else self.arms.values():
            self._goto(a, kin.HOME)
        return ok("home")

    def water(self, name: str, ml: float = 30, arm: str | None = None):
        """Hold the watering nozzle over a plant and pump."""
        o = self.find(name)
        if o.kind != "pot":
            return fail(f"{o.name} is not a plant")
        ml = float(np.clip(ml, 5, 200))
        r = self.move(o.pos[0] * 100, o.pos[1] * 100, o.top * 100 + 11, 180, arm)
        if not r["ok"]:
            return r
        if not self.pump:
            return fail("no pump is connected")
        self.pump(o.name, ml)
        self.runner.wait(min(ml / 15, 6))
        return ok(f"gave {o.name} {ml:.0f} ml")

    def inspect_pose(self, name: str, arm: str | None = None):
        """Point the wrist camera at an object."""
        o = self.find(name)
        for a in self._choose(arm, o.pos):
            self._sync((o.name,))
            base = np.asarray(self.mounts[a.name].pos)
            az = math.atan2(o.pos[1] - base[1], o.pos[0] - base[0])
            for pitch in (150, 135, 165, 180):
                R = kin.tool_rotation(pitch, az)
                for lift in (0.09, 0.12, 0.15):
                    p = np.array([*o.pos[:2], o.top]) - R[:, 2] * lift
                    for q in self.plan.ik(a.name, p, R, a.q_ref):
                        if self.plan.hit(a.name, q) is None:
                            try:
                                self._goto(a, q)
                            except Unreachable:
                                continue
                            return ok(f"camera on {o.name}", arm=a.name)
        return fail(f"cannot get a view of {o.name}")

    def give(self, arm: str | None = None, timeout=12.0):
        """Offer the held object to a person; let go when they pull."""
        if not self.held:
            return fail("nothing is held")
        a = self.arms[arm or next(iter(self.held))]
        self._goto(a, np.radians([np.degrees(a.q_ref[0]) * 0, 20, 55, 0, 20, 0]), (self.held[a.name]["name"],))
        self.runner.wait(0.5)
        base = a.ext.copy()
        if not self.runner.wait(until=lambda: float(np.abs(a.ext - base).max()) > 0.35, timeout=timeout):
            return fail("nobody took it; still holding")
        n = self._forget_held(a, dropped=True)["name"]
        self._grip(a, g.GRIP_STROKE / 1000, 25)
        return ok(f"{n} handed to the person")

    def handover(self, to: str, frm: str | None = None):
        """Pass the held object from one arm to the other in mid-air."""
        frm = frm or next((n for n in self.held if n != to), None)
        if frm is None or frm not in self.held:
            return fail("the giving arm holds nothing")
        if to not in self.arms or to == frm or to in self.held:
            return fail(f"{to} cannot receive")
        a, b = self.arms[frm], self.arms[to]
        h = self.held[frm]
        pa, pb = np.asarray(self.mounts[frm].pos), np.asarray(self.mounts[to].pos)
        mid = (pa + pb) / 2
        u = (pb - pa) / np.linalg.norm(pb - pa)
        side = np.array([-u[1], u[0], 0.0])
        if side[0] < 0:
            side = -side
        why = "no common pose"
        L = float(max(h["size"]))
        if L < 0.045:
            return fail(f"{h['name']} is too short ({L * 100:.0f} cm) to hand over in the air; place it where {to} can reach instead")
        o_long = int(np.argmax(h["size"]))
        axis_t = h["R"][:, o_long]  # long axis in the giver's tool frame
        for fwd in (0.24, 0.20, 0.28, 0.17):
            for z in (0.20, 0.26, 0.15):
                c = mid + side * fwd + [0, 0, z]
                for sgn in (1, -1):
                    # giver approaches along +u and holds the long axis along `side`
                    for ax in (np.array([0, 0, 1.0]), side):
                        Ra = self._align(u, axis_t, ax * sgn)
                        if Ra is None:
                            continue
                        long_w = Ra @ axis_t
                        ends = c + long_w * float(np.dot(h["p"], axis_t))
                        for e in (0.28, -0.28):
                            tgt = ends + long_w * L * e
                            pa1 = c
                            if np.linalg.norm(tgt - pa1) < 0.022:
                                continue
                            yb = np.cross(-u, long_w)
                            Rb = np.column_stack([np.cross(yb, -u), yb, -u])
                            r = self._try_handover(a, b, h, pa1, Ra, tgt, Rb)
                            if r is True:
                                return ok(f"{to} took {h['name']} from {frm}")
                            why = r
        return fail(f"handover failed: {why}")

    @staticmethod
    def _align(approach, axis_tool, want):
        """Tool rotation with z along approach and axis_tool turned as close to `want` as possible."""
        flat = np.array([axis_tool[0], axis_tool[1], 0.0])
        if np.linalg.norm(flat) < 0.6:
            return None
        z = approach / np.linalg.norm(approach)
        w = want - z * float(want @ z)
        if np.linalg.norm(w) < 0.5:
            return None
        w /= np.linalg.norm(w)
        f = flat / np.linalg.norm(flat)
        R0 = np.column_stack([f, np.cross([0, 0, 1], f), [0, 0, 1]])
        R1 = np.column_stack([w, np.cross(z, w), z])
        return R1 @ R0.T

    def _try_handover(self, a, b, h, pa, Ra, pb, Rb):
        self._sync((h["name"],))
        qa = next((q for q in self.plan.ik(a.name, pa, Ra, a.q_ref) if self.plan.hit(a.name, q) is None), None)
        if qa is None:
            return "giver cannot reach the meeting point"
        self.plan.d.qpos[self.plan.qadr[a.name]] = qa
        self.plan.d.qpos[self.plan.jadr[b.name]] = g.GRIP_TRAVEL / 1000
        pre, at, why = self._solve(b, pb, Rb, 0.08, ())
        if at is None:
            return f"receiver: {why}"
        self._goto(b, kin.HOME)
        self._goto(a, qa, (h["name"],))
        self._grip(b, g.GRIP_STROKE / 1000, wait=False)
        self._sync()
        self.plan.d.qpos[self.plan.jadr[b.name]] = g.GRIP_TRAVEL / 1000
        self._run(b, self.plan.connect(b.name, b.q_ref, pre))
        pa_, Ra_ = kin.fk(at)
        self._run(b, line(b.q_ref, pa_, Ra_), 0.4)
        self._grip(b, 0.0, 22)
        if b.state.grip < 0.0015:
            return "receiver closed on nothing"
        obj = self.objects()[h["name"]]
        tp, tR = self._tcp(b)
        Rw = self._tcp(a)[1] @ h["R"]
        old = self.held.pop(a.name)
        b.set_payload(a.payload)
        a.set_payload(0)
        self._grip(a, min(old["width"] + 0.02, 0.07), 25)
        self.held[b.name] = dict(name=old["name"], R=tR.T @ Rw, p=tR.T @ (obj.pos - tp), width=b.state.grip, kind=old["kind"], size=old["size"], bottom=float(max(old["size"]) / 2))
        p, R = self._tcp(a)
        self._line(a, p - R[:, 2] * 0.08, speed=0.5)
        self._goto(a, kin.HOME)
        return True

    def carry_together(self, name: str, x: float, y: float, z: float = 0.0):
        """Both arms lift a long object and set it down elsewhere, moving in step."""
        if len(self.arms) < 2:
            return fail("needs two arms")
        if self.held:
            return fail("both grippers must be empty")
        o = self.find(name)
        k = int(np.argmax(o.size[:2]))
        L, w = float(o.size[k]), float(o.size[1 - k])
        if L < 0.16 or w > MAX_W:
            return fail(f"{o.name} is not suited for two arms (needs 16 cm length and at most {MAX_W * 100:.0f} cm width)")
        ax = kin.rz(o.yaw)[:, k]
        ends = sorted((o.pos + ax * L * 0.36, o.pos - ax * L * 0.36), key=lambda p: p[1])
        arms = sorted(self.arms.values(), key=lambda a: self.mounts[a.name].pos[1])
        yaw = math.atan2(ax[1], ax[0]) + math.pi / 2  # close across the narrow side
        self._sync((o.name,))
        plan = []
        for a, e in zip(arms, ends):
            p = np.array([e[0], e[1], max(o.pos[2], o.bottom + TIP + 0.002)])
            for Y in (yaw - math.pi / 2, yaw + math.pi / 2):
                R = kin.tool_rotation(180, Y)
                self.plan.d.qpos[self.plan.jadr[a.name]] = (w + 0.014) / 2
                pre, at, why = self._solve(a, p, R, 0.07, ())
                if at is not None:
                    plan.append((a, pre, at))
                    break
            else:
                return fail(f"{a.name}: {why}")
        for a, pre, _ in plan:
            self._grip(a, w + 0.014, wait=False)
            self._sync()
            self._run(a, self.plan.connect(a.name, a.q_ref, pre))
        self._both([(a, [a.q_ref, at]) for a, _, at in plan], 0.35)
        for a, _, _ in plan:
            self._grip(a, 0.0, 25)
            a.coupled = True
        d = np.array([x / 100 - o.pos[0], y / 100 - o.pos[1], 0.0])
        try:
            for step in (np.array([0, 0, 0.08]), d, np.array([0, 0, -0.078 + z / 100])):
                self._both([(a, self._rel_line(a, step)) for a, _, _ in plan], 0.4)
        except Unreachable as e:
            for a, _, _ in plan:
                self._grip(a, w + 0.014)
            return fail(f"cannot carry it there: {e}")
        finally:
            for a, _, _ in plan:
                a.coupled = False
        for a, _, _ in plan:
            self._grip(a, w + 0.016)
        self._both([(a, self._rel_line(a, np.array([0, 0, 0.07]))) for a, _, _ in plan], 0.6)
        if self.memory:
            o.pos = np.array([x / 100, y / 100, z / 100 + o.size[2] / 2])
        return ok(f"both arms carried {o.name} to ({x:.0f}, {y:.0f})")

    def _rel_line(self, a: Arm, d):
        m = self.mounts[a.name]
        p, R = kin.fk(a.q_ref)
        return line(a.q_ref, p + kin.rz(math.radians(m.yaw)).T @ d, R)

    def _both(self, moves, speed):
        """Run several arms in lockstep: same duration, same time scaling."""
        ts = [Trajectory(p, speed) for _, p in moves]
        T, r = max(t.T for t in ts), max(ts, key=lambda t: t.T).r
        for (a, _), t in zip(moves, ts):
            t.T, t.r = T, r
        for (a, _), t in zip(moves, ts):
            a.run(t)
        self.runner.wait(until=lambda: not any(a.busy for a, _ in moves), timeout=T + 5)
        for a, _ in moves:
            if a.fault:
                raise ArmFault(a.fault)
            self._settle(a)

    def who(self, arm: str | None = None):
        """Look up and around for people. Names only those who were enrolled."""
        a = next((x for x in self._choose(arm) if x.name in self.eyes), None)
        if a is None:
            return fail("no camera")
        if a.name in self.held:
            return fail("put the held object down first")
        if self.faces is None:
            from .faces import Faces

            self.faces = Faces()
        seen, back = {}, a.q_ref.copy()
        for turn in (0, 40, -40):
            q = np.radians([turn, -25, 80, 0, -22, 0])  # camera about 45 cm up, looking 15 degrees above level
            self._goto(a, q)
            self.runner.wait(0.25)
            for box, name, score, _ in self.faces.find(self.eyes[a.name].shoot()):
                seen.setdefault(name or "someone I do not know", turn)
            if any(k in self.faces.people for k in seen):
                break
        else:
            self._goto(a, back)
        return ok(("I see " + ", ".join(seen)) if seen else "I see nobody", people=list(seen))

    def gesture(self, kind: str = "wave", arm: str | None = None):
        a = self._choose(arm)[0]
        H = np.degrees(kin.HOME)
        up = np.array([H[0], -10, 45, 0, 40, 0.0])
        moves = {
            "wave": [up, up + [0, 0, 0, 35, 0, 0], up + [0, 0, 0, -35, 0, 0], up + [0, 0, 0, 35, 0, 0], up],
            "nod": [up, up + [0, 0, 0, 0, 25, 0], up, up + [0, 0, 0, 0, 25, 0], up],
            "no": [up, up + [18, 0, 0, 0, 0, 0], up + [-18, 0, 0, 0, 0, 0], up + [18, 0, 0, 0, 0, 0], up],
        }
        if kind not in moves:
            return fail(f"unknown gesture; use {', '.join(moves)}")
        pts = [np.radians(p) for p in moves[kind]]
        self._goto(a, pts[0])
        self._sync()
        if self.plan.path_hit(a.name, pts):
            return fail("not enough free space to gesture")
        self._run(a, pts, 0.9)
        return ok(kind)

    def _mass(self, a: Arm, seconds=0.3) -> float:
        """Mass at the fingertips from the torque the model does not explain [kg]."""
        xs = []
        for _ in range(int(seconds / 0.01)):
            self.runner.wait(0.01)
            empty = a.gravity(a.state.q, 0.0)
            one = (a.gravity(a.state.q, 1.0) - empty)[1:3]
            xs.append(float(one @ (a.state.tau - empty)[1:3] / (one @ one)))
        return float(np.mean(xs))

    def weigh(self, arm: str | None = None):
        """Weigh the held object. Moving up and down cancels the friction of the gears."""
        a = self.arms[arm or next(iter(self.held), next(iter(self.arms)))]
        p, _ = self._tcp(a)
        out = []
        for dz in (0.03, 0.0, 0.03, 0.0):
            m = self.mounts[a.name]
            B = kin.rz(math.radians(m.yaw)).T
            t = Trajectory(line(a.q_ref, B @ (p + [0, 0, dz] - m.pos)), 0.12)
            a.run(t)
            self.runner.wait(t.T * 0.3)
            out.append(self._mass(a, t.T * 0.4))
            self.runner.wait(until=lambda: not a.busy, timeout=5)
            if a.fault:
                raise ArmFault(a.fault)
        kg = max(float(np.mean(out)), 0.0)
        a.set_payload(kg if kg > 0.015 else 0.0)
        return ok("weighed", grams=round(kg * 1000))

    # ---- teaching by hand -----------------------------------------------------------
    def guide(self, on: bool = True, arm: str | None = None):
        """Hand guiding on or off: the arm floats and can be moved by hand."""
        for a in self._choose(arm)[:1]:
            a.float(on)
        return ok("move me by hand" if on else "holding again")

    def teach(self, name: str, seconds: float = 20.0, arm: str | None = None):
        """Record a movement shown by hand, including the gripper."""
        from .record import save_motion

        a = self._choose(arm)[0]
        a.float(True)
        rows = []
        try:
            t0 = a.time
            while a.time - t0 < min(seconds, 120) and not self.cancelled.is_set():
                self.runner.wait(0.02)
                rows.append([a.time - t0, *a.state.q, a.state.grip])
        finally:
            a.float(False)
        n = save_motion(name, a.name, np.array(rows))
        return ok(f"learned '{name}' ({n:.1f} s)")

    def replay(self, name: str, speed: float = 1.0):
        """Repeat a taught movement."""
        from .record import load_motion

        arm, M = load_motion(name)
        a = self.arms[arm]
        self._sync([h["name"] for h in self.held.values()])
        for row in M[::10]:
            hit = self.plan.hit(arm, row[1:7])
            if hit:
                return fail(f"the taught path now touches {hit}")
        self._goto(a, M[0, 1:7])
        a.gripper(M[0, 7])
        t0, T = a.time, M[-1, 0] / max(0.1, min(speed, 1.5))
        while a.time - t0 < T and not self.cancelled.is_set():
            u = (a.time - t0) / T * M[-1, 0]
            a.stream(np.array([np.interp(u, M[:, 0], M[:, k]) for k in range(1, 7)]))
            a.gripper(float(np.interp(u, M[:, 0], M[:, 7])))
            self.runner.wait(0.02)
        a.hold()
        if a.fault:
            raise ArmFault(a.fault)
        return ok(f"played '{name}'")

    def stop(self):
        self.cancelled.set()
        for a in self.arms.values():
            a.hold()
        return ok("stopped")

    # ---- entry point ---------------------------------------------------------------------
    def do(self, skill: str, **kw) -> dict:
        """Run one skill with errors turned into readable results."""
        if skill == "stop":
            return self.stop()
        if not self.busy.acquire(timeout=0.2):
            return fail("busy with another task")
        try:
            self.cancelled.clear()
            return getattr(self, skill)(**kw)
        except (SkillError, ValueError) as e:  # Unreachable is a ValueError
            return fail(str(e))
        except ArmFault as e:
            for a in self.arms.values():
                if a.fault:
                    a.reset()
            return fail(f"safety stop: {e}")
        finally:
            self.busy.release()


def tool_obj(p: mjcf.Prop) -> Obj:
    """A kitchen tool at its place, as the planner and the skills see it."""
    s = {"jar": lambda: (p.size[0] + mjcf.WALL, p.size[0] + mjcf.WALL, p.size[1]), "bowl": lambda: (p.size[0] + mjcf.WALL, p.size[0] + mjcf.WALL, p.size[1]),
         "lid": lambda: (p.size[0], p.size[0], p.size[1])}.get(p.kind, lambda: p.size)()
    info = {k: v for k, v in (("grip", mjcf.grip_of(p)), ("solids", mjcf.solids_of(p))) if v}
    return Obj(p.name, np.array(p.pos, float), 2 * np.array(s, float), math.radians(p.yaw), p.kind, p.label or p.name, fixed=p.fixed, info=info)


# ---- simulated perception ------------------------------------------------------------
def sim_perception(world, noise=0.0) -> Callable[[], list[Obj]]:
    """Ground truth from the simulator, optionally with position noise [m]."""

    def see():
        out = []
        for p in world.props:
            pos, R = world.pose(p.name)
            if p.kind in ("cylinder", "pot"):
                size = np.array([2 * p.size[0], 2 * p.size[0], 2 * p.size[1]])
            elif p.kind == "sphere":
                size = np.full(3, 2 * p.size[0])
            elif p.kind in ("jar", "bowl"):
                size = 2 * np.array([p.size[0] + mjcf.WALL, p.size[0] + mjcf.WALL, p.size[1]])
            elif p.kind == "lid":
                size = 2 * np.array([p.size[0], p.size[0], p.size[1]])
            else:
                size = 2 * np.array(p.size[:3])
            up = int(np.argmax(np.abs(R[2])))  # which body axis points up
            if up != 2 and p.kind not in ("sphere", "cylinder", "pot"):
                order = [i for i in range(3) if i != up]
                yaw = math.atan2(R[1, order[0]], R[0, order[0]])
                size = np.array([size[order[0]], size[order[1]], size[up]])
            elif up != 2 and p.kind != "sphere":
                yaw = math.atan2(R[1, 2], R[0, 2])
                size = np.array([size[2], size[0], size[0]])
            else:
                yaw = math.atan2(R[1, 0], R[0, 0])
            if noise:
                pos = pos + np.append(world.rng.normal(0, noise, 2), 0)
            info = {}
            if mjcf.grip_of(p):
                info["grip"] = mjcf.grip_of(p)
            if mjcf.solids_of(p):
                info["solids"] = mjcf.solids_of(p)
            if "fragile" in p.tags:
                info["fragile"] = True
            if p.name in world.moisture:
                info["soil_moisture_pct"] = round(world.moisture[p.name])
            kind = "box" if up != 2 and p.kind == "cylinder" else p.kind
            out.append(Obj(p.name, pos, size, yaw, kind, p.label or p.name.replace("_", " "), fixed=p.fixed, info=info))
        return out

    return see


def sim_robot(mounts=(mjcf.Mount("a1"),), props=(), realtime=False, noise=0.0, visuals=True, seed=0, emulate=False, fills=()) -> Robot:
    """Simulated robot. emulate=True talks to it through the real servo driver and protocol."""
    from .sim import SimWorld

    w = SimWorld(mounts, props, visuals=visuals, seed=seed)
    w.moisture = {p.name: float(w.rng.integers(15, 80)) for p in props if p.kind == "pot"}
    if emulate:
        from .bus import Bus
        from .emulator import EmuPort, auto_calibrate
        from .hardware import HardwareArm

        backs = []
        for k, m in enumerate(mounts):
            port = EmuPort(w, m.name, seed=k)
            bus = Bus(port)
            h = HardwareArm(bus, auto_calibrate(bus, port, m.name))
            h.cfg.load_gain = [1.0, 0.931, 0.924, 1.0, 1.0, 1.0]  # what calibrate.tare() finds here
            h.torque(True)
            backs.append(h)
    else:
        backs = [w.backends[m.name] for m in mounts]
    arms = [Arm(b) for b in backs]
    run = Runner(arms, w)
    r = Robot(arms, mounts, run, sim_perception(w, noise))

    def pump(name, ml):
        w.moisture[name] = min(100.0, w.moisture[name] + ml * 0.8)

    r.pump = pump if w.moisture else None
    if fills:
        from .grains import Grains, SimScale

        w.grains = Grains(w, fills, seed)
        run.hooks.append(w.grains.step)
        r.scale = SimScale(w)
        r.kitchen = [p for p in props]
        run.hooks.append(r.scale.tick)
    r.world = w
    run.wait(0.3)
    if realtime:
        run.start()
    return r
