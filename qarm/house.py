# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Everyday skills: wipe the table, press buttons and switches, remind.

Wiping and pressing touch things on purpose, so both watch the force at the fingertips the whole time.
"""

from __future__ import annotations

import json
import math
import time
from typing import Callable

import numpy as np

from . import kin
from .arm import ArmFault
from .motion import Unreachable
from .result import SkillError, fail, ok

WIPE_N = 3.0  # push on the sponge
PRESS_N = 4.0  # most buttons and switches need 1 to 3 N
WIPERS = ("sponge", "cloth", "wipe", "towel", "gąbk", "ścier")


class Reminders:
    """A short list of times and texts; kept in a file on the real robot."""

    def __init__(self, path=None, clock: Callable[[], float] = time.time):
        self.path, self.clock = path, clock
        self.items = json.loads(path.read_text()) if path and path.exists() else []

    def add(self, minutes: float, text: str):
        self.items.append(dict(at=self.clock() + minutes * 60, text=text))
        self._save()

    def due(self) -> list[str]:
        now = self.clock()
        out = [x["text"] for x in self.items if x["at"] <= now]
        if out:
            self.items = [x for x in self.items if x["at"] > now]
            self._save()
        return out

    def _save(self):
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            t = self.path.with_suffix(".tmp")
            t.write_text(json.dumps(self.items, ensure_ascii=False))
            t.replace(self.path)


class Household:
    """Mixin for Robot. Uses the force estimate and path tracking of the kitchen skills."""

    reminders: Reminders
    buttons: dict  # name -> (fingertip position, tool rotation), taught by hand
    buttons_file = None

    def remind(self, minutes: float, text: str):
        if not 0 < minutes <= 7 * 24 * 60:
            return fail("minutes must be more than 0 and at most a week")
        self.reminders.add(minutes, text)
        return ok(f"I will remind you in {minutes:g} minute{'' if minutes == 1 else 's'}: {text}")

    # ---- wiping -------------------------------------------------------------------------
    def wipe(self, x1: float, y1: float, x2: float, y2: float, arm: str | None = None):
        """Wipe a rectangle of the table (cm) with the sponge in the gripper."""
        a, h = next(((self.arms[n], h) for n, h in self.held.items() if arm in (None, n)), (None, None))
        label = (h["name"] + " " + (self.objects()[h["name"]].label if h["name"] in self.objects() else "")).lower() if h else ""
        if not a or not any(w in label for w in WIPERS):
            return fail("pick up a sponge or a cloth first")
        lo, hi = np.minimum([x1, y1], [x2, y2]) / 100, np.maximum([x1, y1], [x2, y2]) / 100
        if (hi - lo).max() > 0.6:
            return fail("that area is larger than my reach; wipe it in parts of at most 60 cm")
        base = np.asarray(self.mounts[a.name].pos)
        mid = (lo + hi) / 2
        az = math.atan2(mid[1] - base[1], mid[0] - base[0])
        size = np.asarray(h["size"], float)
        why, best = "out of reach", None
        self._sync((h["name"],))
        # edges of the sponge along the edges of the area; the wrist turns as little as possible
        flat = [kin.rz(k * math.pi / 2) @ h["R"].T for k in range(4)]
        for R in sorted(flat, key=lambda R: abs(math.sin(math.atan2(R[1, 0], R[0, 0]) - az))):
            Ro = R @ h["R"]
            half = np.abs(Ro) @ size / 2  # box around the turned sponge
            c = R @ h["p"]
            foot = half[:2]
            z = half[2] - c[2]  # tool height with the sponge just on the table
            a0, a1 = lo + np.minimum(foot, (hi - lo) / 2), hi - np.minimum(foot, (hi - lo) / 2)
            u = int(np.argmax(a1 - a0))  # rows along the longer side
            v = 1 - u
            rows = max(1, int(math.ceil((a1[v] - a0[v]) / (1.5 * foot[v]) - 1e-6)) + 1) if a1[v] - a0[v] > 0.004 else 1
            pts = []
            for i, s in enumerate(np.linspace(a0[v], a1[v], rows)):
                ends = (a0[u], a1[u]) if i % 2 == 0 else (a1[u], a0[u])
                for t in np.linspace(*ends, max(2, int(abs(a1[u] - a0[u]) / 0.01) + 1)):
                    q = np.zeros(2)
                    q[u], q[v] = t, s
                    if pts and i and len(pts) and np.linalg.norm(q - pts[-1]) > 0.012:  # step to the next row
                        pts += [pts[-1] + (q - pts[-1]) * k for k in np.linspace(0, 1, int(np.linalg.norm(q - pts[-1]) / 0.01) + 1)[1:-1]]
                    pts.append(q)
            pose = lambda q, dz: (np.array([q[0] - c[0], q[1] - c[1], z + dz]), R)  # noqa: E731, B023
            low = self._track(a, [pose(q, -0.010) for q in pts], jump=0.25)
            high = self._track(a, [pose(q, 0.006) for q in pts], jump=0.25)
            if low is None or high is None or np.abs(low - high).max() > 0.3:
                continue
            hit = next((x for x in (self.plan.hit(a.name, q) for q in high[::2]) if x), None)
            if hit:
                why = f"{hit} is in the way, move it first"
                continue
            up = self.plan.ik(a.name, pose(pts[0], 0.05)[0], R, high[0])
            if up and self.plan.hit(a.name, up[0]) is None:
                best = (low, high, up[0], np.array(pts), c)
                break
        if best is None:
            if why == "out of reach":
                d = [float(np.hypot(x - base[0], y - base[1])) * 100 for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]
                why = f"the area must lie between 14 and 37 cm from my base, its corners are {min(d):.0f} to {max(d):.0f} cm away. Wipe a smaller part"
            return fail(f"cannot wipe there: {why}")
        low, high, up, pts, c = best
        self.on_event(f"{a.name}: wiping")
        self._run(a, self.plan.connect(a.name, a.q_ref, up))
        self.runner.wait(0.2)
        bias = a.ext.copy()
        self._run(a, [up, high[0]], 0.4)
        step = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        d = np.diff(pts, axis=0) / np.maximum(step, 1e-6)[:, None]
        turn = np.r_[True, (d[1:] * d[:-1]).sum(1) < 0.9, True]  # corners: go slowly, so that they are not cut
        slow = np.array([turn[max(0, i - 1) : i + 3].any() for i in range(len(step))])
        dt, k, w, f, side, t, forces = 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, []
        tip = c
        try:
            while k < len(pts) - 1:
                self.runner.wait(dt)
                t += dt
                if self.cancelled.is_set() or a.fault:
                    raise SkillError("cancelled") if self.cancelled.is_set() else ArmFault(a.fault)
                F = -self._tip_push(a, tip, a.ext - bias)
                f += 0.12 * (F[2] - f)  # reaction of the table on the sponge
                side += 0.12 * (float(np.linalg.norm(F[:2])) - side)
                forces.append(f)
                if side > 14:
                    return fail("something holds the sponge back; I stopped", force_n=round(side, 1))
                w = float(np.clip(w + 0.25 * dt * (WIPE_N - f), 0.0, 1.0))  # deeper or lighter until the push is right
                if f > 0.4 * WIPE_N or w > 0.95:
                    n = min(int(k), len(step) - 1)
                    k = min(k + (0.035 if slow[n] else 0.09) * dt / max(float(step[n]), 1e-4), len(pts) - 1)
                i = min(int(k), len(pts) - 2)
                q = lambda P: P[i] + (P[i + 1] - P[i]) * (k - i)  # noqa: E731, B023
                a.stream(q(high) * (1 - w) + q(low) * w)
            self.runner.wait(0.25)
        finally:
            if not a.fault:
                a.hold()
                if not self.cancelled.is_set():
                    self._back_off(a, [self._tcp(a)[0] + [0, 0, dz] for dz in (0.06, 0.03)], h["name"], 0.4)
        return ok(f"wiped {(hi - lo)[0] * 100:.0f} x {(hi - lo)[1] * 100:.0f} cm", force_n=round(float(np.median(forces)), 1), seconds=round(t))

    # ---- pressing ------------------------------------------------------------------------------
    def learn_button(self, name: str, arm: str | None = None):
        """The person has put the closed fingertip on a button, pointing the way it is pushed."""
        a = self._choose(arm)[0]
        p, R = self.plan.tcp(a.name, a.state.q)
        self.buttons[name] = (p + R[:, 2] * 0.009, R)
        if self.buttons_file:
            self.buttons_file.parent.mkdir(parents=True, exist_ok=True)
            self.buttons_file.write_text(json.dumps({k: dict(p=v[0].tolist(), R=v[1].tolist()) for k, v in self.buttons.items()}))
        return ok(f"I will remember the button '{name}'")

    def press(self, name: str, arm: str | None = None):
        """Push a button or switch with the closed fingers, with a small, limited force."""
        if name in self.buttons:
            p, R = self.buttons[name]
            poses = [(p, R)]
        else:
            o = self.find(name)
            if o.kind != "button":
                return fail(f"{o.name} is not a button. I know: {', '.join(self.buttons) or 'no taught buttons'}")
            p = np.array([o.pos[0], o.pos[1], o.top])
            poses = None
        why = "no free arm"
        for a in self._choose(arm, p):
            if a.name in self.held:
                why = f"{a.name} is holding {self.held[a.name]['name']}; place it first"
                continue
            self._grip(a, 0.0, 10.0)
            self._sync((name,))
            b = self.mounts[a.name].pos
            az = math.atan2(p[1] - b[1], p[0] - b[0])
            each = poses or [(p, kin.tool_rotation(t, az) @ kin.rz(f)) for t in (180, 165, 150, 135) for f in (0, math.pi / 2, math.pi)]
            for p, R in each:
                z = R[:, 2]
                path = self._track(a, [(p - z * (0.009 + d), R) for d in np.arange(0.035, -0.0121, -0.001)], jump=0.2)
                if path is None:
                    why = "out of reach"
                    continue
                self._sync()
                hit = self.plan.hit(a.name, path[0])
                if hit:
                    why = f"blocked by {hit}"
                    continue
                try:
                    way = self.plan.connect(a.name, a.q_ref, path[0])
                except Unreachable as e:
                    why = str(e)
                    continue
                self.on_event(f"{a.name}: pressing {name}")
                self._run(a, way)
                self.runner.wait(0.2)
                bias, f, k, pushed = a.ext.copy(), 0.0, 0.0, False
                try:
                    while k < len(path) - 1 and not pushed:
                        self.runner.wait(0.02)
                        if self.cancelled.is_set() or a.fault:
                            raise SkillError("cancelled") if self.cancelled.is_set() else ArmFault(a.fault)
                        F = self._tip_push(a, z * 0.009, a.ext - bias)
                        f += 0.25 * (float(F @ z) - f)
                        pushed = f > PRESS_N
                        k = min(k + (1.2 if k < 25 else 0.4), len(path) - 1)  # 6 cm/s, then 2 cm/s
                        i = min(int(k), len(path) - 2)
                        a.stream(path[i] + (path[i + 1] - path[i]) * (k - i))
                    if not pushed:  # the last millimetres are still on their way
                        self.runner.wait(0.25)
                        f = max(f, float(self._tip_push(a, z * 0.009, a.ext - bias) @ z))
                    self.runner.wait(0.12)
                finally:
                    if not a.fault:
                        a.hold()
                        a.stream(path[0])
                        self.runner.wait(0.8)
                        a.hold()
                return ok(f"pressed {name}", force_n=round(f, 1)) if f > 0.8 else fail(f"I felt nothing where {name} should be; show me the button again")
        return fail(f"cannot press {name}: {why}")
