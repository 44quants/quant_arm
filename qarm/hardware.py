# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Real-arm back-end: ten bus servos behind the same interface as the simulator.

TwinDrive: J1-J3 have two servos on one gear. Their goals are offset by +/-
`preload` so they always push lightly against each other. The gear and gearbox
play is then taken up at all times instead of being crossed on every reversal.
"""

from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from . import geometry as g
from . import kin, mjcf
from .backend import State
from .bus import FEEDBACK, Bus, BusError, R, decode, faults

CONFIG = Path("~/.config/quantarm").expanduser()
CPR = g.ENC_COUNTS / 360.0  # counts per servo degree
NM_PER_A = g.STALL_NM / (g.STALL_A - g.IDLE_A)
SERVOS = [s for j in g.JOINTS for s in j.servos] + [g.GRIP_SERVO]
JOINT_OF = {s: i for i, j in enumerate(g.JOINTS) for s in j.servos}
GRIP_R = g.MODULE * g.GRIP_PINION / 2  # mm per rad of the gripper pinion

CHAINS = {"A": (1, 2, 3, 4), "B": (5, 6, 7, 8, 9, 10)}  # the two leads, in the order in which the servos are plugged together

SETUP = {  # EEPROM values every servo gets
    R.RETURN_DELAY: 0, R.MODE: 0, R.P: 32, R.D: 32, R.I: 0, R.DEAD_CW: 1, R.DEAD_CCW: 1,
    R.MAX_TEMP: 70, R.MAX_CURRENT: 310, R.PROT_TORQUE: 20, R.PROT_TIME: 200, R.OVERLOAD: 80,
}


@dataclass
class ArmConfig:
    """What calibration learns about one physical arm. Stored as JSON."""

    name: str = "a1"
    port: str = "/dev/ttyACM0"
    pos: tuple = (0.0, 0.0, 0.0)
    yaw: float = 0.0
    sign: dict = field(default_factory=dict)  # servo id -> +1 / -1
    zero: dict = field(default_factory=dict)  # servo id -> counts at joint 0 (gripper: closed)
    preload: float = 0.5  # servo degrees, each way
    load_gain: list = field(default_factory=lambda: [1.0] * 6)  # measured / expected torque, see calibrate.tare
    camera: dict = field(default_factory=dict)  # intrinsics and hand-eye, see qarm.vision
    calibrated: bool = False

    @classmethod
    def path(cls, name) -> Path:
        return CONFIG / f"arm_{name}.json"

    @classmethod
    def load(cls, name="a1") -> "ArmConfig":
        p = cls.path(name)
        if not p.exists():
            return cls(name=name)
        d = json.loads(p.read_text())
        for k in ("sign", "zero"):
            d[k] = {int(a): b for a, b in d.get(k, {}).items()}
        return cls(**d)

    def save(self):
        CONFIG.mkdir(parents=True, exist_ok=True)
        p = self.path(self.name)
        tmp = p.with_suffix(".tmp")
        tmp.write_text(json.dumps(asdict(self), indent=1))
        tmp.replace(p)

    # joint degrees <-> servo counts
    def counts(self, sid: int, deg: float) -> float:
        return self.zero[sid] + self.sign[sid] * deg * g.JOINTS[JOINT_OF[sid]].ratio * CPR

    def degrees(self, sid: int, counts: float) -> float:
        return (counts - self.zero[sid]) * self.sign[sid] / CPR / g.JOINTS[JOINT_OF[sid]].ratio


class HardwareArm:
    """Backend for qarm.arm.Arm."""

    def __init__(self, bus: Bus, cfg: ArmConfig):
        if not cfg.calibrated:
            raise RuntimeError(f"arm '{cfg.name}' is not calibrated; run: qarm calibrate --arm {cfg.name}")
        self.bus, self.cfg, self.name = bus, cfg, cfg.name
        self.t0 = time.monotonic()
        self.last: State | None = None
        self.miss = 0
        self.faults: dict[int, list[str]] = {}
        self._grip_limit = None
        self.on = False
        found = [i for i in SERVOS if bus.ping(i)]
        if found != SERVOS:
            raise BusError(f"servos not answering: {sorted(set(SERVOS) - set(found))}. Check 12 V power, the E-stop and the cables")

    def read(self) -> State:
        raw = self.bus.sync_read(SERVOS, *FEEDBACK)
        if len(raw) < len(SERVOS):
            self.miss += 1
            if self.last is None or self.miss > 10:  # 100 ms of silence
                raise BusError(f"lost contact with servos {sorted(set(SERVOS) - set(raw))}")
            return self.last
        self.miss = 0

        def f(i, reg):
            o = reg[0] - FEEDBACK[0]
            return decode(raw[i][o : o + reg[1]], reg)

        q, dq, tau = np.zeros(6), np.zeros(6), np.zeros(6)
        for k, j in enumerate(g.JOINTS):
            q[k] = np.mean([self.cfg.degrees(s, f(s, R.POS)) for s in j.servos])
            dq[k] = np.mean([self.cfg.sign[s] * f(s, R.SPEED) / CPR / j.ratio for s in j.servos])
            eff = g.GEAR_EFF if j.pinion else 1.0
            for s in j.servos:  # current gives the size, PWM load the direction
                amp = max(abs(f(s, R.CURRENT)) * 0.0065 - g.IDLE_A * 0.5, 0.0)
                tau[k] += np.sign(f(s, R.LOAD)) * amp * NM_PER_A * self.cfg.sign[s] * j.ratio * eff
        tau /= np.asarray(self.cfg.load_gain)
        s = g.GRIP_SERVO
        grip = (f(s, R.POS) - self.cfg.zero[s]) * self.cfg.sign[s] / CPR * np.pi / 180 * GRIP_R / 1000 * 2
        amp = max(abs(f(s, R.CURRENT)) * 0.0065 - g.IDLE_A * 0.5, 0.0)
        self.faults = {i: faults(f(i, R.STATUS)) for i in SERVOS if f(i, R.STATUS)}
        self.last = State(np.radians(q), np.radians(dq), tau, float(np.clip(grip, 0, g.GRIP_STROKE / 1000)), amp * NM_PER_A / (2 * GRIP_R / 1000),
                          min(f(i, R.VOLT) for i in SERVOS) / 10, np.array([f(i, R.TEMP) for i in SERVOS], float), time.monotonic() - self.t0)
        return self.last

    def write(self, q, grip, grip_force):
        q = np.degrees(np.clip(q, kin.LO, kin.HI))
        goal = {}
        for s, k in JOINT_OF.items():
            j = g.JOINTS[k]
            c = self.cfg.counts(s, q[k])
            if j.twin:
                c += (1 if s == j.servos[0] else -1) * self.cfg.sign[s] * self.cfg.preload * CPR
            goal[s] = int(np.clip(round(c), 0, g.ENC_COUNTS - 1))
        s = g.GRIP_SERVO
        rad = np.clip(grip, 0, g.GRIP_STROKE / 1000) / 2 / (GRIP_R / 1000)
        goal[s] = int(np.clip(round(self.cfg.zero[s] + self.cfg.sign[s] * np.degrees(rad) * CPR), 0, g.ENC_COUNTS - 1))
        lim = int(np.clip(min(grip_force, mjcf.GRIP_MAX_N) * 2 * GRIP_R / 1000 / g.STALL_NM * 1000, 60, 600))
        if lim != self._grip_limit:
            self.bus.write(s, R.TORQUE_LIMIT, lim)
            self._grip_limit = lim
        self.bus.sync_write(R.GOAL_POS, goal)

    def torque(self, on: bool):
        if on:  # goals first, so nothing jumps when power returns
            pos = {i: decode(b, R.POS) for i, b in self.bus.sync_read(SERVOS, *R.POS).items()}
            if len(pos) < len(SERVOS):
                raise BusError("cannot read all positions; torque stays off")
            self.bus.sync_write(R.GOAL_POS, pos)
            self.bus.sync_write(R.TORQUE_LIMIT, {i: int(mjcf.TORQUE_LIMIT * 1000) for i in SERVOS})
            self._grip_limit = None
            self.bus.sync_write(R.ACC, {i: 0 for i in SERVOS})
            self.bus.sync_write(R.GOAL_SPEED, {i: 0 for i in SERVOS})
        self.bus.sync_write(R.TORQUE_ON, {i: int(on) for i in SERVOS})
        self.on = on


# ---- commissioning -----------------------------------------------------------------
MID = [(j.lo + j.hi) / 2 for j in g.JOINTS]


def setup_servo(bus: Bus, sid: int):
    """Factory settings -> QuantArm settings, and shaft to its centre."""
    bus.eeprom(sid, SETUP)
    bus.write(sid, R.TORQUE_ON, 0)


def chain_hint(silent: list[int], asked: list[int]) -> list[str]:
    """Where to look when servos do not answer."""
    if silent and silent == asked:
        return ["No servo answers. Is START pressed, does the supply show 12 V, are the yellow jumpers of the adapter on B, is the USB cable in?",
                "Two servos with the same number also silence each other: connect them one at a time and run qarm setup-servo again."]
    out = []
    for name, ids in CHAINS.items():
        dead = [i for i in ids if i in silent]
        if not dead:
            continue
        first, k = dead[0], ids.index(dead[0])
        lead = f"the lead from servo {ids[k - 1]} to servo {first}" if k else f"lead {name}, from the adapter to servo {first}"
        rest = [i for i in ids[k:] if i in asked]
        out.append(f"Check {lead}: push both plugs in until they click." if dead == rest else f"Servo {first} is silent but a later one on its lead answers, so the cable is fine. Its number is probably wrong: connect it alone and run qarm setup-servo {first}.")
    return out


def set_mid(bus: Bus, sid: int):
    """Make the present shaft angle read 2048, so the joint range never wraps."""
    bus.write(sid, R.LOCK, 0)
    bus.write(sid, R.TORQUE_ON, 128)
    time.sleep(0.05)
    bus.write(sid, R.LOCK, 1)
    got = bus.read(sid, R.POS)
    if abs(got - 2048) > 6:
        raise BusError(f"servo {sid}: centring failed, reads {got}")


def learn_joint(cfg: ArmConfig, k: int, before: dict, after: dict) -> list[str]:
    """Learn servo signs from one hand movement in the positive direction. Returns problems."""
    j, bad, moved = g.JOINTS[k], [], []
    for s in j.servos:
        d = after[s] - before[s]
        if abs(d) < 8 * j.ratio * CPR:
            bad.append(f"servo {s} moved only {abs(d) / CPR / j.ratio:.1f} deg of joint angle; move {j.name} at least 10 deg")
            continue
        cfg.sign[s] = 1 if d > 0 else -1
        cfg.zero[s] = 2048 - cfg.sign[s] * MID[k] * j.ratio * CPR
        moved.append(abs(d))
    if len(moved) == 2 and abs(moved[0] - moved[1]) > 3 * CPR:
        bad.append(f"{j.name}: its two servos disagree by {abs(moved[0] - moved[1]) / CPR:.1f} deg; check pinion screws and gear mesh")
    return bad


def limits_eeprom(bus: Bus, cfg: ArmConfig, margin=2.0):
    """Joint limits also inside the servos: they hold even if the computer misbehaves."""
    for s, k in JOINT_OF.items():
        j = g.JOINTS[k]
        a, b = sorted((cfg.counts(s, j.lo - margin / j.ratio), cfg.counts(s, j.hi + margin / j.ratio)))
        bus.eeprom(s, {R.MIN_ANGLE: int(max(a, 0)), R.MAX_ANGLE: int(min(b, 4095))})


def stow_pose_error(cfg: ArmConfig, bus: Bus, pose) -> np.ndarray:
    """Joint error [deg] against a known pose, for the fine zero step."""
    pos = {s: bus.read(s, R.POS) for s in JOINT_OF}
    return np.array([np.mean([cfg.degrees(s, pos[s]) for s in j.servos]) for j in g.JOINTS]) - np.asarray(pose)


def apply_offset(cfg: ArmConfig, err_deg):
    """Shift the zeros so that the present reading minus err becomes the truth."""
    for s, k in JOINT_OF.items():
        cfg.zero[s] += cfg.sign[s] * float(err_deg[k]) * g.JOINTS[k].ratio * CPR
