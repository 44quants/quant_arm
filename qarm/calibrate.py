# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Camera-based self-calibration: `qarm calibrate-camera`."""

from __future__ import annotations

import tempfile
from pathlib import Path

import numpy as np

from . import kin
from .vision import BOARD, CamModel, board_image, calib_poses, calibrate_any_way_up, find_board


def collect(robot, arm: str, camera, n=24, log=print):
    a = robot.arms[arm]
    frames = []
    for k, q in enumerate(calib_poses(n)):
        try:
            robot._goto(a, q, ("board",))
        except Exception as e:  # noqa: BLE001 - skip viewpoints that are blocked
            log(f"  view {k + 1}: skipped ({e})")
            continue
        robot.runner.wait(0.4)
        img = camera.shoot()
        f = find_board(img)
        log(f"  view {k + 1:2}/{n}: {len(f[0]) if f else 0} corners")
        if f:
            frames.append((a.state.q.copy(), *f))
    robot._goto(a, kin.HOME)
    if len(frames) < 10:
        raise RuntimeError(f"the board was found in only {len(frames)} pictures; check light, focus and that it lies flat about 27 cm in front of the arm")
    return frames


def rehearsal(errors_deg=(0, 1.2, -0.9, 0.8, -1.1, 0.0)):
    """Simulated arm whose joints are wrong by errors_deg, with a board on the table."""
    from .mjcf import Mount, Prop
    from .robot import sim_robot
    from .vision import SimCamera
    from PIL import Image

    f = Path(tempfile.mkdtemp()) / "board.png"
    im = board_image(8)
    Image.fromarray(im).convert("RGB").save(f)
    w, h = BOARD["nx"] * BOARD["square"] / 2, BOARD["ny"] * BOARD["square"] / 2
    r = sim_robot((Mount("a1"),), [Prop("board", "board", (0.27, 0.0, 0.001), (w, h, 0.001), mass=0.05, label=str(f), fixed=True)])
    b, e = r.world.backends["a1"], np.radians(errors_deg)
    read, write = b.read, b.write

    def bad_read():
        s = read()
        s.q = s.q + e  # the encoders claim something else than the truth
        return s

    b.read, b.write = bad_read, lambda q, g, f: write(q - e, g, f)
    r.arms["a1"].reset()
    return r, SimCamera(r.world, "a1"), e


def tip_error(e, dq, n=200):
    """Mean fingertip error [mm] over the table for joint errors e corrected by dq."""
    rng, out = np.random.default_rng(1), []
    for p in rng.uniform([0.18, -0.2, 0.02], [0.36, 0.2, 0.2], (n, 3)):
        s = kin.ik_all(p, kin.tool_rotation(180, 0))
        if s:
            out.append(np.linalg.norm(kin.fk(s[0] + dq - e)[0] - p))
    return float(np.mean(out)) * 1000


def tare(robot, arm: str):
    """Teach the torque estimate the real motor constant and gear losses. The gripper must be empty.

    The arm's own weight is known from the CAD model, so it is the reference mass: move
    slowly up and down between low and high torque and compare. Both directions
    average out friction.
    """
    a = robot.arms[arm]
    cfg = a.b.cfg
    old, rows = np.array(cfg.load_gain, float), []

    def probe():
        if a.mode == "traj" and np.abs(a.dq_ref[1:3]).max() > 0.05:
            rows.append(np.concatenate([a.state.tau[1:3] * old[1:3], a.gravity(a.state.q, 0.0)[1:3]]))

    robot.runner.hooks.append(probe)
    try:
        lo, hi = np.radians([0, 35, 75, 0, 60, 0]), np.radians([0, -20, 100, 0, 60, 0])
        out = np.radians([0, 40, 40, 0, 60, 0])
        for q in (lo, hi, lo, out, hi, out, kin.HOME):
            robot._goto(a, q, speed=0.25)
    finally:
        robot.runner.hooks.remove(probe)
    M = np.array(rows)
    k = (M[:, :2] * M[:, 2:]).sum(0) / (M[:, 2:] ** 2).sum(0)
    if not ((k > 0.4) & (k < 1.8)).all():
        raise RuntimeError(f"torque reading is off by {k.round(2).tolist()}: is something in the gripper, or a gear stuck?")
    cfg.load_gain = [1.0, round(float(k[0]), 4), round(float(k[1]), 4), 1.0, 1.0, 1.0]
    return cfg.load_gain


def run(arm: str, emulate: bool, con):
    if emulate:
        robot, cam, e = rehearsal()
        base = CamModel()
    else:
        from .config import Config
        from .hardware import ArmConfig, apply_offset, limits_eeprom
        from .server import make_real

        robot, cams = make_real([arm], Config.load())("")
        cam = cams[arm]
        cfg = ArmConfig.load(arm)
        base = CamModel.load(cfg.camera)
    con.print("Lay the printed board flat, its centre about 27 cm in front of the arm. Keep hands away, the arm moves by itself.")
    frames = collect(robot, arm, cam, log=con.print)
    dq, model, rms, turned = calibrate_any_way_up(frames, base)
    con.print(f"{len(frames)} views, fit {rms:.2f} px, joint corrections in degrees {np.degrees(dq).round(2).tolist()}")
    if rms > 3.0:
        raise RuntimeError("the fit is poor; nothing was saved. Is the board printed at 100 % and flat? Is the camera screwed tight?")
    if turned:
        con.print("The camera board sits the other way round in its holder. That is fine: from now on its pictures are turned by 180 degrees.")
    if emulate:
        con.print(f"rehearsal: mean tip error {tip_error(e, 0 * dq):.2f} mm before, {tip_error(e, dq):.2f} mm after")
        return tip_error(e, 0 * dq), tip_error(e, dq), rms
    con.print("Now weighing its own arm, so that it can weigh things and feel contact. The gripper must be empty.")
    robot.arms[arm].b.cfg.load_gain = [1.0] * 6
    cfg.load_gain = tare(robot, arm)
    apply_offset(cfg, np.degrees(dq))
    focus, flip = cfg.camera.get("focus"), cfg.camera.get("flip", False) != turned
    cfg.camera = model.dump() | {"flip": flip}
    if focus is not None:
        cfg.camera["focus"] = focus
    robot.runner.close()
    limits_eeprom(robot.arms[arm].b.bus, cfg)
    cfg.save()
    con.print("[green]saved[/]")
    return None
