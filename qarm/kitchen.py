# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Kitchen skills: pour to a weight, stir with limited force, put tools back where they came from.

Tools carry a grip block at a known place (see mjcf.grip_of and hardware/cad/kitchen.py), so any jar,
spoon or lid becomes graspable. The scale under the bowl closes the loop: the arm does not need to know
how flour flows, it tilts until the scale says stop.
"""

from __future__ import annotations

import math

import numpy as np

from . import kin
from .arm import ArmFault
from .mjcf import grip_of
from .motion import Unreachable
from .plan import Obj
from .result import SkillError, fail, ok

STIR_LIMIT = 4.8  # N at the spoon. The wrist is rated for about 7 N there, and the grip slips at 7 N too


def rot(axis, a):
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


class Kitchen:
    """Mixin for Robot."""

    scale = None  # callable() -> grams on the scale
    baker = None
    kitchen: list = []  # mjcf.Prop of every tool of the bread station

    def _grip_grasps(self, o: Obj, arm):
        gr = o.info["grip"]
        Rz = kin.rz(o.yaw)
        p = np.asarray(o.pos) + Rz @ np.asarray(gr["pos"])
        base = np.asarray(self.mounts[arm.name].pos)
        az = math.atan2(p[1] - base[1], p[0] - base[0])
        out = []
        for i, pitch in enumerate(gr["pitch"]):
            for d in gr["dirs"]:
                yaw = o.yaw + d
                off = abs(kin.wrap(yaw - az))
                if off < math.radians(100):
                    for flip in (0, math.pi):  # the camera may sit above or below the gripper
                        R = kin.tool_rotation(pitch, yaw)
                        out.append((i * 0.3 + off + 0.1 * bool(flip), p, R @ kin.rz(flip), gr.get("width", 0.018) + 0.018))
        out.sort(key=lambda c: c[0])
        return [c[1:] for c in out]

    def learn_item(self, name: str, arm: str | None = None):
        """The person has guided the open fingers around a tool's grip: remember that this is its place."""
        from .config import save_kitchen

        item = next((p for p in self.kitchen if p.name == name or p.label == name), None)
        if item is None:
            return fail(f"unknown tool; I know {', '.join(p.name for p in self.kitchen)}")
        gr = grip_of(item)
        if gr is None:
            return fail(f"the {item.label} has no grip; its place is given in kitchen.json")
        a = self._choose(arm)[0]
        p, R = self.plan.tcp(a.name, a.state.q)
        yaw = math.atan2(R[1, 2], R[0, 2]) - gr["dirs"][0]
        pitch = math.degrees(math.acos(float(np.clip(R[2, 2], -1, 1))))
        if abs(pitch - gr["pitch"][0]) > 12:
            return fail(f"hold the gripper like the grooves of the grip: {gr['pitch'][0] - 90:.0f} degrees downwards, now it is {pitch - 90:.0f}")
        c = p - kin.rz(yaw) @ np.asarray(gr["pos"])
        item.pos, item.yaw = tuple(float(x) for x in c), math.degrees(kin.wrap(yaw))
        self.places.pop(name, None)
        save_kitchen(self.kitchen)
        if self.memory:
            self.memory.set_tools(self.kitchen)
        return ok(f"I will remember where the {item.label} is", x=round(c[0] * 100, 1), y=round(c[1] * 100, 1))

    def bread(self, action: str = "status", flour_g: float = 400, room_c: float = 21):
        """Overnight bread, step by step. See qarm.bake."""
        if self.baker is None:
            from .bake import Baker

            self.baker = Baker(self)
        self.busy.release()  # the baker calls single skills, each takes the lock itself
        try:
            return self.baker(action, flour_g, room_c)
        finally:
            self.busy.acquire()

    def _held_tool(self, kind, arm=None):
        for n, h in self.held.items():
            if arm in (None, n) and h["kind"] == kind:
                return self.arms[n], h
        return None, None

    def put_back(self, arm: str | None = None):
        """Return the held tool to the exact place it was taken from."""
        n = arm or next(iter(self.held), None)
        if n not in self.held:
            return fail("nothing is held")
        a, h = self.arms[n], self.held[n]
        if "home" not in h:
            return fail(f"I did not pick {h['name']} up myself, use place")
        p, R = h["home"]
        why = "out of reach"
        out = h.get("exit")
        for via in (out,) if out is not None else (np.array([0, 0, 0.05]), np.array([0, 0, 0.03])):
            self._sync((h["name"],))
            for q in self.plan.ik(n, p + via, R, a.q_ref):
                hit = self.plan.hit(n, q)
                if hit:
                    why = f"blocked by {hit}"
                    continue
                try:
                    self.on_event(f"{n}: putting {h['name']} back")
                    self._sync((h["name"],))
                    here, turn = self._tcp(a)
                    if out is not None and np.linalg.norm(here - p) < 0.11:  # stopped while leaving its holder: free it the same way
                        self._line(a, [here[0], here[1], max(here[2], p[2] + out[2])], turn, speed=0.3)
                    else:
                        self._run(a, self.plan.connect(n, a.q_ref, q))
                    if out is not None:
                        self._line(a, p + [0, 0, via[2]], R, speed=0.4)
                    self._line(a, p + [0, 0, -0.001], R, speed=0.3, guard=1.0)
                except Unreachable as e:
                    why = str(e)
                    continue
                self._release(a)
                return ok(f"{h['name']} is back in its place")
        return fail(f"cannot put {h['name']} back: {why}")

    # ---- pouring ---------------------------------------------------------------------
    def pour(self, into: str = "bowl", grams: float | None = None, arm: str | None = None, tolerance: float | None = None):
        """Pour from the held jar into a bowl: until the scale shows `grams` more, or everything."""
        a, h = self._held_tool("jar", arm)
        if not a:
            return fail("hold a jar or cup first")
        b = self.find(into)
        if b.kind != "bowl":
            return fail(f"{b.name} is not a bowl")
        if self.scale is None and grams is not None:
            return fail("no scale is connected, so I can only pour everything")
        if grams is not None and not 2 <= grams <= 2000:
            return fail("grams must be 2 to 2000")
        tol = tolerance or (max(3.0, 0.015 * grams) if grams else 0)
        qs = self._pour_path(a, h, b)
        self.on_event(f"{a.name}: pouring {h['name']}" + (f", {grams:.0f} g" if grams else ""))
        self._run(a, self.plan.connect(a.name, a.q_ref, qs[0]))
        self.runner.wait(0.5)
        m0 = self._mass(a)
        read = self.scale or (lambda: 0.0)
        g0 = float(np.mean([self._read(read) for _ in range(5)]))
        dt, u, rate, flow, got, last, idle, t, peak = 0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        umax = len(qs) - 1.0  # one step of the path is one degree
        hist = []
        lag = 0.40  # s from "over the rim" to "on the display": fall, load cell, filter. Learned during the pour
        state, at_stop = "pour", (0.0, 0.0)
        ref = 0.0
        while True:
            self.runner.wait(dt)
            t += dt
            if self.cancelled.is_set() or a.fault:
                a.hold()
                raise SkillError("cancelled") if self.cancelled.is_set() else ArmFault(a.fault)
            got = read() - g0
            hist.append(got)
            flow = 0.6 * flow + 0.4 * ((got - hist[-7]) / (6 * dt) if len(hist) > 6 else 0.0)
            peak = max(peak, flow)
            left = (grams - got) if grams is not None else 1e9
            if state == "pour":
                # what is in the air and in the scale's delay still lands after the stop
                if left <= max(flow, 0) * lag + 0.5:
                    state, ref, at_stop = "back", t, (got, flow)
                want = min(40.0, 2.5 + 0.30 * max(left, 0)) if grams is not None else 60.0
                rate = float(np.clip((want - flow) * 1.6, -60, 30 if flow < 1.5 and len(hist) < 12 + 20 * (u < 45) else 11))
                if left < 40 and flow < 2:
                    rate = min(rate, 6.0)  # near the target: creep up to the first grains
                if u > 68 and grams is not None:
                    rate = min(rate, 3.5)  # a nearly empty jar lets go of the rest all at once
                u += rate * dt
                idle = idle + dt if u >= umax - 1 and (len(hist) < 31 or hist[-1] - hist[-30] < 1.5) else 0.0
                if idle > 1.0:
                    break  # empty
            elif state == "back":
                u -= 95 * dt
                if t - ref > 0.45:
                    state = "wait"
            elif t - ref > 1.35:  # settled: finished or a little more?
                got = float(np.mean([self._read(read) for _ in range(4)])) - g0
                if at_stop[1] > 3:
                    lag = float(np.clip(0.5 * lag + 0.5 * (got - at_stop[0]) / at_stop[1], 0.2, 1.0))
                if grams - got <= tol:
                    break
                state, flow = "pour", 0.0
                hist.clear()
            u = float(np.clip(u, 0.0, umax))
            shake = math.radians(1.6) * math.sin(2 * math.pi * 6 * t) if state == "pour" and u > 40 else 0.0  # flour bridges, water does not mind
            i = min(int(u), len(qs) - 2)
            q = qs[i] + (qs[i + 1] - qs[i]) * (u - i)
            q[5] += shake
            a.stream(q)
            if self.scale:
                a.set_payload(max(m0 - max(got, 0) / 1000, 0.0))
            if t > 150:
                break
        for x in np.arange(u, 0, -5.0):  # upright again, last grains fall off the rim over the bowl
            a.stream(qs[int(x)])
            self.runner.wait(0.05)
        a.stream(qs[0])
        self.runner.wait(0.6)
        a.hold()
        if a.fault:
            raise ArmFault(a.fault)
        a.set_payload(max(self._mass(a), 0.0))
        if self.scale:
            got = float(np.mean([self._read(read) for _ in range(6)])) - g0
        info = dict(grams=round(got), seconds=round(t, 1))
        if grams is None:
            return ok(f"emptied {h['name']} into {b.name}" + (f", {got:.0f} g" if self.scale else ""), **info)
        if got < grams - 2 * tol:
            return fail(f"{h['name']} is empty: only {got:.0f} of {grams:.0f} g", **info)
        if got > grams + 2 * tol:
            return ok(f"poured {got:.0f} g, that is {got - grams:.0f} g too much", **info)
        return ok(f"poured {got:.0f} g into {b.name}" + (", which is close enough: this step is done" if grams else ""), **info)

    def _read(self, read):
        self.runner.wait(0.1)
        return read()

    def _pour_path(self, a, h, b: Obj):
        """Joint path from upright to 150 degrees, one point per degree, spout staying over the bowl."""
        r, H = h["size"][0] / 2, h["size"][2]
        base = np.asarray(self.mounts[a.name].pos)
        az = math.atan2(b.pos[1] - base[1], b.pos[0] - base[0])
        why = "out of reach"
        Rt = self._tcp(a)[1]
        app0 = Rt[:, 2]
        yaw0 = math.atan2(app0[1], app0[0])
        for dyaw in (0, 15, -15, 30, -30, 45, -45):
            turn = kin.rz(az + math.radians(dyaw) - yaw0)
            R0 = turn @ Rt
            Ro = R0 @ h["R"]
            lean = np.cross(Ro[:, 2], [0, 0, 1.0])  # it was picked nearly upright; make it exact
            n = float(np.linalg.norm(lean))
            if n > 1e-6:
                Ro = rot(lean / n, math.asin(min(n, 1.0))) @ Ro
            R0 = Ro @ h["R"].T
            ax = R0[:, 2] - np.array([0, 0, 1.0]) * R0[2, 2]
            ax /= np.linalg.norm(ax)  # tilt about the horizontal pointing direction: the last joint does the work
            for sg in (1, -1):
                for clear in (0.028, 0.045):
                    pts = []
                    for deg in range(0, 151):
                        T = rot(ax, sg * math.radians(deg))
                        side = np.cross(ax, [0, 0, 1.0]) * sg  # horizontal direction the mouth moves to
                        u, down = T @ np.array([0, 0, 1.0]), T @ side
                        lip = u * H / 2 + down * r  # from the jar centre to the lowest point of the rim
                        f = min(deg / 50, 1.0)
                        goal = np.array([b.pos[0], b.pos[1], b.top + clear + 0.02 * (1 - f)]) - side * 0.030 * f
                        if deg < 90:  # nothing of the jar below the rim of the bowl
                            low = min((T @ (s * side * r - np.array([0, 0, H / 2])))[2] for s in (1, -1))
                            goal[2] = max(goal[2], b.top + 0.012 - low + lip[2])
                        c = goal - lip
                        pts.append((c - T @ R0 @ h["p"], T @ R0))
                    path = self._track(a, pts)
                    if path is None:
                        why = "out of reach"
                        continue
                    self._sync((h["name"],))
                    hit = next((x for x in (self.plan.hit(a.name, q) for q in path[::6]) if x), None)
                    if hit:
                        why = f"blocked by {hit}"
                        continue
                    try:
                        self.plan.connect(a.name, a.q_ref, path[0])
                    except Unreachable as e:
                        why = str(e)
                        continue
                    return path
        raise Unreachable(f"cannot pour into {b.name} from here: {why}")

    def _track(self, a, pts, jump=0.12):
        """Continuous joint path through tool poses, or None."""
        for q0 in self.plan.ik(a.name, *pts[0], a.q_ref)[:6]:
            out = [q0]
            for p, R in pts[1:]:
                s = self.plan.ik(a.name, p, R, out[-1])
                if not s or np.abs(s[0] - out[-1]).max() > jump:
                    break
                out.append(s[0])
            else:
                return np.array(out)
        return None

    # ---- stirring ----------------------------------------------------------------------
    def stir(self, bowl: str = "bowl", seconds: float = 60.0, turns: float | None = None, arm: str | None = None):
        """Stir with the held spoon. Slows down when the dough pushes back harder than the wrist can take."""
        a, h = self._held_tool("spoon", arm)
        if not a:
            return fail("hold the spoon first")
        b = self.find(bowl)
        if b.kind != "bowl":
            return fail(f"{b.name} is not a bowl")
        seconds = float(np.clip(seconds, 5, 300)) if turns is None else 420.0
        L = h["size"][2] / 2  # spoon centre to its end
        Rt = self._tcp(a)[1]
        app = Rt[:, 2]
        base = np.asarray(self.mounts[a.name].pos)
        az = math.atan2(b.pos[1] - base[1], b.pos[0] - base[0])
        rad = b.size[0] / 2 - 0.003 - 0.017 - 0.008  # spoon stays off the wall
        floor = b.bottom + 0.009
        n = 720
        why = "out of reach"
        for dyaw in (0, 20, -20, 40, -40):
            R0 = kin.rz(az + math.radians(dyaw) - math.atan2(app[1], app[0])) @ Rt
            Ro = R0 @ h["R"]
            tip = R0 @ h["p"] - Ro[:, 2] * L  # spoon end seen from the fingertips
            def at(k, lift=0.0):  # noqa: E306, ANN001
                s = 2 * math.pi * k / n
                rr = rad * (0.62 + 0.38 * math.cos(5 * s))  # rosette with five petals: sweeps wall and middle
                e = np.array([b.pos[0] + rr * math.cos(3 * s), b.pos[1] + rr * math.sin(3 * s), floor + 0.006 * (1 + math.sin(4 * s)) + lift])
                return e - tip
            if at(0)[2] - 0.040 < b.top:
                return fail(f"the {h['name']} is too short for {b.name}")
            path = self._track(a, [(at(k), R0) for k in range(n + 1)], jump=0.2)
            if path is None:
                continue
            up = self._track(a, [(at(0, z), R0) for z in np.linspace(0, b.top - floor + 0.02, 24)], jump=0.2)
            if up is None or np.abs(up[0] - path[0]).max() > 0.05:
                continue
            self._sync((h["name"], b.name))
            hit = next((x for x in (self.plan.hit(a.name, q) for q in [*path[::12], *up[::6]]) if x), None)
            if hit:
                why = f"blocked by {hit}"
                continue
            break
        else:
            return fail(f"cannot stir in {b.name}: {why}")
        self._sync((h["name"],))
        self.on_event(f"{a.name}: stirring")
        self._run(a, self.plan.connect(a.name, a.q_ref, up[-1]))
        self._run(a, up[::-1], 0.35)
        self.runner.wait(0.3)
        bias = a.ext.copy()
        dt, k, speed, t, f, forces, over, crawl = 0.02, 0.0, 0.013, 0.0, 0.0, [], 0.0, 0.0
        step_m = np.linalg.norm(np.diff([at(i) for i in range(n + 1)], axis=0), axis=1)
        try:
            while t < seconds and (turns is None or k / n * 3 < turns):
                self.runner.wait(dt)
                t += dt
                if self.cancelled.is_set() or a.fault:
                    raise SkillError("cancelled") if self.cancelled.is_set() else ArmFault(a.fault)
                f += 0.12 * (self._tip_force(a, tip, a.ext - bias) - f)  # about 0.15 s of smoothing
                forces.append(f)
                # dough thins out only slowly with speed, so the speed is integrated until the force fits
                speed *= math.exp(2.5 * dt * float(np.clip(1 - f / STIR_LIMIT, -1.5, 0.4)))
                speed = float(np.clip(speed, 0.012, min(0.07 + 0.006 * t, 0.16)))  # m/s along the path
                if a.state.grip < h["width"] - 0.004:
                    a.hold()
                    self._forget_held(a, dropped=True)
                    return fail(f"the {h['name']} slipped out of my fingers; please take it out of {b.name} and put it back in its stand")
                crawl = crawl + dt if speed < 0.016 else max(crawl - 2 * dt, 0.0)
                over = 9.0 if crawl > 25 else over + dt if f > 1.35 * STIR_LIMIT and speed < 0.03 else max(over - dt, 0.0)
                if over > 2.0 or f > 2.6 * STIR_LIMIT:
                    a.hold()
                    return fail(f"the dough is too stiff to stir ({f:.0f} N); add water or let it rest 15 minutes", force_n=round(f, 1), turns=round(k / n * 3, 1))
                k += speed * dt / max(float(step_m[int(k) % n]), 1e-5)
                i = int(k) % n
                a.stream(path[i] + (path[i + 1] - path[i]) * (k - int(k)))
        finally:
            if not a.fault:
                a.hold()
                self.runner.wait(0.2)
                i = int(k) % n
                e = at(i)
                out = self._track(a, [(e + [0, 0, z], R0) for z in np.linspace(0, b.top - floor + 0.02, 24)], jump=0.2)
                if not self.cancelled.is_set():
                    if out is not None and a.name in self.held:
                        self._run(a, [a.q_ref, *out[1:]], 0.35)
                    elif a.name in self.held:  # no straight way up from here: go on to where the spoon came in
                        for j in range(i, n + 1, 3):
                            a.stream(path[j])
                            self.runner.wait(0.04)
                        a.stream(path[0])
                        self.runner.wait(0.5)
                        a.hold()
                        self._run(a, up, 0.35)
        half = forces[len(forces) // 2 :]
        return ok(f"stirred for {t:.0f} s", turns=round(k / n * 3, 1), force_n=round(float(np.percentile(half, 90)), 1))

    def _tip_force(self, a, tip, ext) -> float:
        """Size of the push on the spoon end [N]."""
        return float(np.linalg.norm(self._tip_push(a, tip, ext)))

    def _tip_push(self, a, tip, ext) -> np.ndarray:
        """Push of the arm at a point `tip` (seen from the TCP, world axes) that best explains the motor torques [N]."""
        J = kin.jacobian(a.state.q)
        m = self.mounts[a.name]
        t = kin.rz(math.radians(m.yaw)).T @ tip
        S = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]])
        Jt = J[:3] - S @ J[3:]
        W = np.array([0.6, 0.5, 0.8, 4.0, 3.0, 4.0]) ** 2  # trust the direct-drive wrist, geared joints hide small forces
        return kin.rz(math.radians(m.yaw)) @ np.linalg.solve((Jt * W) @ Jt.T + 0.003 * np.eye(3), (Jt * W) @ ext)
