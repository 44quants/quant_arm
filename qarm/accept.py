# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Acceptance test: `qarm accept` measures a finished arm and says whether it is ready for use.

The camera and the printed board are the measuring instruments, so nothing else is needed than
a kitchen scale, one object of known weight and a cardboard box. `--emulate` rehearses everything
in the simulator, through the real servo driver.
"""

from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from . import geometry as g
from . import kin
from .arm import ArmFault
from .bus import BusError, R
from .vision import CamModel, calib_poses, find_board

BOX = (0.28, np.radians(-55))  # where the cardboard box stands: distance and direction from the base
BOARD_TOP = 0.001  # m


@dataclass
class Check:
    name: str
    value: float | None
    limit: float
    unit: str
    ok: bool
    advice: str
    at_most: bool = True


class People:
    """The person next to the real arm."""

    def __init__(self, con):
        self.con = con

    def do(self, text):
        import typer

        typer.prompt(f"\n{text}\nthen press Enter", default="", show_default=False)

    def grams(self) -> float:
        import typer

        return typer.prompt("Its exact weight in grams (kitchen scale)", type=float)

    def box(self, there: bool):
        self.do(f"Put a cardboard box, 15 cm or higher and with a book inside, at x={BOX[0] * np.cos(BOX[1]) * 100:.0f}, y={BOX[0] * np.sin(BOX[1]) * 100:.0f} cm from the middle of the base" if there else "Take the box away")

    def weight(self, close):
        self.do("Hold something solid of 300 to 600 g, 2 to 6 cm wide, between the open fingers. They close as soon as you press Enter: keep your own fingers out of the gap")
        close()

    def empty(self, release):
        self.do("Hold your hand under the object")
        release()

    def stop_button(self, wait_dead):
        self.con.print("\nHold the arm with one hand, then press the red STOP button. You have 30 seconds.")
        ok = wait_dead(30)
        self.do("Release STOP, press START")
        return ok


class Rehearsal:
    """Plays the person in the simulator."""

    GRAMS = 420.0

    def __init__(self, robot, port):
        self.r, self.port = robot, port

    def _put(self, name, p):
        w = self.r.world
        j = w.model.joint(w.model.body_jntadr[w.model.body(name).id])
        with w.lock:
            w.data.qpos[j.qposadr[0] : j.qposadr[0] + 7] = [*p, 1, 0, 0, 0]
            w.data.qvel[j.dofadr[0] : j.dofadr[0] + 6] = 0

    def do(self, text): ...

    def grams(self):
        return self.GRAMS

    def box(self, there):
        r, a = BOX if there else (1.2, 0.0)
        self._put("box", (r * np.cos(a), r * np.sin(a), 0.101))

    def weight(self, close):
        a = next(iter(self.r.arms.values()))
        hold = lambda: self._put("bottle", self.r._tcp(a)[0])  # noqa: E731
        self.r.runner.hooks.append(hold)
        try:
            close()
        finally:
            self.r.runner.hooks.remove(hold)

    def empty(self, release):
        release()
        self._put("bottle", (0.9, 0.5, 0.05))

    def stop_button(self, wait_dead):
        read, self.port.drop = self.port.drop, 1.0
        try:
            return wait_dead(5)
        finally:
            self.port.drop = read


def rehearsal(errors_deg=None, seed=0):
    """Emulated arm with the board, a box and a bottle at hand. errors_deg: joints that were never calibrated."""
    import tempfile

    from PIL import Image

    from .mjcf import Mount, Prop
    from .robot import sim_robot
    from .vision import BOARD, SimCamera, board_image

    f = Path(tempfile.mkdtemp(prefix="qarm-")) / "board.png"
    Image.fromarray(board_image(8)).convert("RGB").save(f)
    w, h = BOARD["nx"] * BOARD["square"] / 2, BOARD["ny"] * BOARD["square"] / 2
    props = [Prop("board", "board", (0.27, 0.0, BOARD_TOP / 2), (w, h, BOARD_TOP / 2), mass=0.05, label=str(f), fixed=True),
             Prop("box", "box", (1.2, 0.0, 0.101), (0.06, 0.06, 0.10), "0.72 0.55 0.36 1", 1.2), Prop("bottle", "cylinder", (0.9, 0.5, 0.05), (0.02, 0.045), "0.3 0.5 0.8 1", Rehearsal.GRAMS / 1000)]
    r = sim_robot((Mount("a1"),), props, seed=seed, emulate=True)
    b = r.arms["a1"].b
    if errors_deg is not None:
        from .hardware import apply_offset

        apply_offset(b.cfg, -np.asarray(errors_deg, float))
        r.arms["a1"].reset()
    return r, SimCamera(r.world, "a1"), CamModel(), Rehearsal(r, b.bus.p)


class Acceptance:
    def __init__(self, robot, arm, camera, cam: CamModel, person, log=print, minutes=10.0):
        self.r, self.a, self.camera, self.cam, self.person, self.log, self.minutes = robot, robot.arms[arm], camera, cam, person, log, minutes
        robot.perceive = lambda: []  # the test decides itself where everything is
        robot.memory = None
        self.out: list[Check] = []
        self.complete = False

    def add(self, name, value, limit, unit, advice, at_most=True):
        ok = value is not None and (value <= limit if at_most else value >= limit)
        c = Check(name, None if value is None else round(float(value), 2), limit, unit, bool(ok), advice, at_most)
        self.out.append(c)
        self.log(f"  {'pass' if ok else 'FAIL'}  {name}: {'not measured' if value is None else f'{value:.2f} {unit}'} ({'at most' if at_most else 'at least'} {limit:g})" + ("" if ok else f". {advice}"))
        return ok

    def goto(self, deg, speed=None):
        self.move(np.radians(deg), speed)

    def move(self, q, speed=None):
        self.r._goto(self.a, np.asarray(q), speed=speed)

    # ---- the checks, easy ones first ------------------------------------------------------
    def bus(self):
        """Electronics: lost messages, supply under load, twin motors that agree, a clean stroke of every joint."""
        b, lost, volts, late = self.a.b, [0, 0], [], []

        def probe():
            lost[0] += b.miss > 0
            lost[1] += 1
            volts.append(self.a.state.volt)
            if self.a.mode == "traj":
                late.append(np.degrees(np.abs(self.a.state.q - self.a.q_ref).max()))

        self.r.runner.hooks.append(probe)
        try:
            for q in ([40, -30, 110, 0, 60, 0], [-40, 20, 80, 60, 80, 60], [40, 20, 60, -60, 40, -60], [0, -35, 120, 0, 95, 0]):
                self.goto(q)
        finally:
            self.r.runner.hooks.remove(probe)
        self.add("lost bus messages", 100 * lost[0] / max(lost[1], 1), 1.0, "%", "check the servo leads, keep them away from the power wires")
        self.add("lowest supply voltage", min(volts), 11.0, "V", "use a 10 A supply and 1.5 mm² wire up to the splitter", at_most=False)
        self.add("following error in fast moves", float(np.percentile(late, 99)), 3.0, "deg", "look for rubbing cables and tight gears, grease the teeth")
        raw = {s: b.bus.read(s, R.POS) for j in g.JOINTS[:3] for s in j.servos}
        self.add("twin motors disagree", max(abs(np.subtract(*[b.cfg.degrees(s, raw[s]) * j.ratio for s in j.servos])) for j in g.JOINTS[:3]), 4.0, "deg",
                 "one pinion is loose or a tooth off (10 deg or more): open that joint, then qarm calibrate")

    def see(self, q):
        """Corners of the board on the table [m], as this arm position believes."""
        self.move(q)
        self.r.runner.wait(0.5)
        f = find_board(self.camera.shoot())
        if f is None:
            return None
        import cv2

        u = cv2.undistortPoints(f[1].astype(float).reshape(-1, 1, 2), self.cam.K, np.array(self.cam.dist), P=self.cam.K).reshape(-1, 2)
        P = self.cam.ground(u, self.cam.world(*kin.fk(self.a.state.q)), BOARD_TOP)
        return {int(i): p[:2] for i, p in zip(f[0], P)}

    @staticmethod
    def spread(views):
        """Distance [mm] of every corner from its own average, over all views."""
        d = []
        for i in set().union(*views):
            p = np.array([v[i] for v in views if i in v])
            if len(p) > 2:
                d += (np.linalg.norm(p - p.mean(0), axis=1) * 1000).tolist()
        return np.array(d)

    def precision(self):
        q, views = calib_poses(1, seed=11)[0], []
        for k in range(10):  # arrive from alternating sides, so that gear play shows
            self.move(q + np.radians([12, 8, -8, 10, 10, 10]) * (1 if k % 2 else -1))
            views.append(self.see(q))
        views = [v for v in views if v]
        self.add("repeatability, 95 % of returns", float(np.percentile(self.spread(views), 95)) if len(views) > 5 else None, 3.0, "mm", "tighten the horn screws; if the board was not found: more light, clean lens")
        views = [v for v in (self.see(q) for q in calib_poses(10, seed=23)) if v]
        self.add("position accuracy over the table", float(self.spread(views).mean()) if len(views) > 5 else None, 3.0, "mm", "repeat qarm calibrate-camera; the camera must not move in its holder")

    def contact(self):
        r, az = BOX
        poses = [min(kin.ik_all((r * np.cos(x), r * np.sin(x), 0.10), kin.tool_rotation(180, x)), key=lambda q: float(np.abs(q - kin.HOME).sum())) for x in (az - 0.75, az + 0.75)]
        self.move(poses[0])
        self.person.box(True)
        push, a = [0.0], self.a
        probe = lambda: push.__setitem__(0, max(push[0], abs(a.ext[0]) / r))  # noqa: E731
        self.r.runner.wait(0.3)
        self.r.runner.hooks.append(probe)
        hit = False
        try:
            self.r._run(a, [poses[0] + (poses[1] - poses[0]) * u for u in np.linspace(0, 1, 40)], 0.3)
        except ArmFault as e:
            hit = "touched" in str(e)
        finally:
            self.r.runner.hooks.remove(probe)
        a.reset()
        self.add("stops when it touches the box", push[0] if hit else None, 30.0, "N", "do not use the arm near people. Repeat qarm calibrate-camera (it also weighs the arm), then test again")
        self.r._run(a, [a.q_ref + (poses[0] - a.q_ref) * u for u in np.linspace(0, 1, 30)], 0.3)
        self.person.box(False)

    def load(self):
        a = self.a
        self.goto([25, 5, 95, 0, 80, 0])
        self.r._grip(a, 0.066)
        a.set_payload(0, (0, 0, 0))
        self.person.weight(lambda: self.r._grip(a, 0.0, 30.0))
        self.r.runner.wait(0.5)
        true = self.person.grams()
        got = self.r.weigh()["grams"]
        self.add("weighing error", abs(got - true), 80.0, "g", "repeat qarm calibrate-camera with an empty gripper: it measures the gear losses")
        a.set_payload(true / 1000)
        width, warm = a.state.grip, a.state.temp.copy()
        rng, t0, faults, n = np.random.default_rng(3), a.time, [], 0
        while a.time - t0 < self.minutes * 60 and not faults:
            x, y, z = rng.uniform(0.18, 0.32), rng.uniform(-0.2, 0.2), rng.uniform(0.14, 0.24)
            s = kin.ik_all((x, y, z), kin.tool_rotation(180, np.arctan2(y, x)), margin=0.05)
            if not s:
                continue
            try:
                self.move(min(s, key=lambda q: float(np.abs(q - a.q_ref).sum())))
                self.r.runner.wait(0.5)
                n += 1
            except ArmFault as e:
                faults.append(str(e))
        self.log(f"  {n} moves with {true:.0f} g in {self.minutes:g} minutes")
        self.add("stops for no reason under load", len(faults), 0, "", f"it said: {faults[0] if faults else ''}")
        if faults:
            a.reset()
        self.add("slip in the fingers", (width - a.state.grip) * 1000, 2.0, "mm", "clean the finger pads")
        self.add("hottest servo", float(a.state.temp.max()), 58.0, "C", "check for tight gears; give the arm pauses")
        self.log(f"  warmed up by {(a.state.temp - warm).max():.0f} C")
        self.goto([25, 5, 95, 0, 80, 0])
        self.person.empty(lambda: self.r._grip(a, 0.066))
        a.set_payload(0, (0, 0, 0))

    def button(self):
        self.move(kin.HOME)

        def dead(seconds):
            """True when the servos went silent and the controller noticed."""
            end = self.a.time + seconds
            while self.a.time < end:
                self.r.runner.wait(0.05)
                if self.a.fault:
                    return True
            return False

        ok = self.person.stop_button(dead)
        self.add("STOP button cuts the power", 0 if ok else None, 0, "", "never use the arm like this: check the relay wiring")
        if not self.recover():
            raise BusError("the servos stay silent after START")

    def recover(self) -> bool:
        for _ in range(20):
            try:
                self.a.reset()
                return True
            except BusError:
                time.sleep(0.5)
        return False

    def run(self) -> list[Check]:
        for title, f in (("Electronics and drives", self.bus), ("STOP button", self.button), ("Precision, measured with the board", self.precision), ("Contact", self.contact), ("Load and endurance", self.load)):
            self.log(title)
            n = len(self.out)
            try:
                f()
            except (ArmFault, BusError) as e:
                self.add(title.lower(), None, 0, "", f"stopped: {e}")
                if not self.recover():
                    self.log("  The servos do not answer, so the test ends here.")
                    break
            if title in ("STOP button", "Contact") and not all(c.ok for c in self.out[n:]):
                self.log("  A safety check failed, so the test ends here.")
                break
        else:
            self.move(kin.HOME)
            self.complete = True
        return self.out


def report(checks, complete, arm, simulated, path: Path) -> bool:
    good = complete and all(c.ok for c in checks)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.with_suffix(".json").write_text(json.dumps(dict(arm=arm, simulated=simulated, passed=good, checks=[asdict(c) for c in checks]), indent=1))
    rows = "\n".join(f"| {c.name} | {'not measured' if c.value is None else f'{c.value:g} {c.unit}'} | {'at most' if c.at_most else 'at least'} {c.limit:g} {c.unit} | {'pass' if c.ok else '**FAIL**. ' + c.advice} |" for c in checks)
    path.write_text(f"# Acceptance test of arm {arm}{' (rehearsal in the simulator)' if simulated else ''}\n\n**{'Passed' if good else 'Not passed'}**, {time.strftime('%Y-%m-%d %H:%M')}\n\n| Check | Measured | Limit | |\n|---|---|---|---|\n{rows}\n")
    return good


def main(arm: str, emulate: bool, minutes: float, con) -> bool:
    from .config import DATA, Config

    if emulate:
        robot, camera, cam, person = rehearsal()
    else:
        from .hardware import ArmConfig
        from .server import make_real

        robot, cams = make_real([arm], Config.load())("")
        camera, cam, person = cams[arm], CamModel.load(ArmConfig.load(arm).camera), People(con)
        person.do("Lay the calibration board flat, its middle 27 cm in front of the arm. Clear everything else. Keep one hand near STOP during the whole test")
    robot.arms[arm].scale = 0.6  # start gently
    try:
        t = Acceptance(robot, arm, camera, cam, person, con.print, minutes)
        checks = t.run()
    finally:
        robot.runner.close()
    f = DATA / f"acceptance-{arm}{'-rehearsal' if emulate else ''}-{time.strftime('%Y%m%d-%H%M')}.md"
    good = report(checks, t.complete, arm, emulate, f)
    con.print(f"\n[{'green]PASSED' if good else 'red]NOT PASSED'}[/]  report: {f}", soft_wrap=True)
    return good
