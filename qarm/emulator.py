# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Ten emulated STS3215 servos on a fake serial port, driving the physics world.

Lets the real driver, the calibration and the whole software stack run against
bytes on a wire without hardware: `qarm serve --emulate`.
"""

from __future__ import annotations

import numpy as np

from . import geometry as g
from .bus import PING, READ, SYNC_READ, SYNC_WRITE, WRITE, R, encode, packet
from .hardware import CPR, GRIP_R, JOINT_OF, NM_PER_A, SERVOS


class EmuPort:
    """Serial port look-alike. Signs and horn phases are random, as on a real build."""

    def __init__(self, world, name: str, seed=3, drop=0.0):
        self.w, self.b = world, world.backends[name]
        self.rng = np.random.default_rng(seed)
        self.drop = drop
        self.rx = bytearray()
        self.sign = {s: int(self.rng.choice((-1, 1))) for s in SERVOS}
        self.raw0 = {s: float(self.rng.uniform(0, 4096)) for s in SERVOS}  # raw encoder at joint 0
        self.mem = {}
        for s in SERVOS:
            m = bytearray(128)
            for r, v in ((R.ID, s), (R.P, 32), (R.D, 32), (R.MAX_ANGLE, 4095), (R.MAX_TORQUE, 1000), (R.TORQUE_LIMIT, 1000),
                         (R.LOCK, 1), (R.RETURN_DELAY, 250), (R.OVERLOAD, 80)):
                m[r[0] : r[0] + r[1]] = encode(v, r)
            self.mem[s] = m
        self.w.backends[name].torque(False)

    def _shaft(self, s) -> float:
        """Unwrapped raw counts of the servo shaft."""
        d = self.w.data
        if s == g.GRIP_SERVO:
            return self.raw0[s] + self.sign[s] * np.degrees(d.qpos[self.b.jadr[0]] * 1000 / GRIP_R) * CPR
        k = JOINT_OF[s]
        return self.raw0[s] + self.sign[s] * np.degrees(d.qpos[self.b.qadr[k]]) * g.JOINTS[k].ratio * CPR

    def _get(self, s, r) -> int:
        from .bus import decode

        return decode(bytes(self.mem[s][r[0] : r[0] + r[1]]), r)

    def _pos(self, s) -> int:
        return int(round(self._shaft(s) - self._get(s, R.OFFSET) * 1.0)) % 4096

    def _refresh(self, s):
        m, d = self.mem[s], self.w.data
        k = JOINT_OF.get(s)
        if k is None:
            tau = float(d.actuator_force[self.b.gact]) * GRIP_R / 1000
            v = float(d.qvel[self.b.vadr[0]]) * 0
        else:
            j = g.JOINTS[k]
            tau = float(d.actuator_force[self.b.act[k]]) / len(j.servos) / j.ratio
            v = float(np.degrees(d.qvel[self.b.vadr[k]])) * j.ratio * CPR
        amp = abs(tau) / NM_PER_A + g.IDLE_A * 0.5
        self.b._heat(d.actuator_force[self.b.act], float(d.time))
        for r, x in ((R.POS, self._pos(s)), (R.SPEED, round(v * self.sign[s])), (R.LOAD, round(tau * self.sign[s] / g.STALL_NM * 1000)),
                     (R.VOLT, 119), (R.TEMP, int(self.b.temp[SERVOS.index(s)])), (R.CURRENT, round(amp / 0.0065)), (R.STATUS, 0)):
            m[r[0] : r[0] + r[1]] = encode(int(x), r)

    def _wrote(self, s, addr, data):
        m = self.mem[s]
        if addr == R.TORQUE_ON[0] and data and data[0] == 128:
            off = (self._shaft(s) - 2048) % 4096
            off = off - 4096 if off > 2047 else off
            m[R.OFFSET[0] : R.OFFSET[0] + 2] = encode(int(round(off)), R.OFFSET)
            return
        m[addr : addr + len(data)] = data
        self._apply()

    def _apply(self):
        """Servo goals -> actuator targets of the physics model."""
        on = all(self._get(s, R.TORQUE_ON) for s in SERVOS)
        if on != self.b.on:
            self.b.torque(on)
        if not on:
            return
        d = self.w.data
        for k, j in enumerate(g.JOINTS):
            err = []
            for s in j.servos:
                goal = np.clip(self._get(s, R.GOAL_POS), self._get(s, R.MIN_ANGLE), self._get(s, R.MAX_ANGLE))
                err.append((goal - self._pos(s)) * self.sign[s] / CPR / j.ratio)
            d.ctrl[self.b.act[k]] = d.qpos[self.b.qadr[k]] + np.radians(np.mean(err))
        s = g.GRIP_SERVO
        x = (self._get(s, R.GOAL_POS) - self._pos(s)) * self.sign[s] / CPR
        d.ctrl[self.b.gact] = np.clip(d.qpos[self.b.jadr[0]] + np.radians(x) * GRIP_R / 1000, 0, g.GRIP_TRAVEL / 1000)
        f = self._get(s, R.TORQUE_LIMIT) / 1000 * g.STALL_NM / (GRIP_R / 1000)
        self.w.model.actuator_forcerange[self.b.gact] = (-f, f)

    # serial interface
    def reset_input_buffer(self):
        self.rx.clear()

    def read(self, n):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def write(self, pkt: bytes):
        with self.w.lock:
            sid, inst, pl = pkt[2], pkt[4], pkt[5:-1]
            assert ~sum(pkt[2:-1]) & 0xFF == pkt[-1], "bad checksum"
            if inst == SYNC_WRITE:
                a, n = pl[0], pl[1]
                for i in range(2, len(pl), n + 1):
                    if pl[i] in self.mem:
                        self.mem[pl[i]][a : a + n] = pl[i + 1 : i + 1 + n]
                self._apply()
            elif inst == SYNC_READ:
                for s in pl[2:]:
                    if s in self.mem:
                        self._send(s, pl[0], pl[1])
            elif sid in self.mem:
                if inst == PING:
                    self.rx += packet(sid, 0)
                elif inst == READ:
                    self._send(sid, pl[0], pl[1])
                elif inst == WRITE:
                    if pl[0] == R.ID[0]:
                        self.mem[pl[1]] = self.mem.pop(sid)
                        sid = pl[1]
                    self._wrote(sid, pl[0], pl[1:])
                    self.rx += packet(sid, 0)

    def _send(self, s, a, n):
        self._refresh(s)
        p = bytearray(packet(s, 0, bytes(self.mem[s][a : a + n])))
        if self.drop and self.rng.random() < self.drop:
            p[-1] ^= 0x55  # line noise
        self.rx += p


def auto_calibrate(bus, port: EmuPort, name="a1"):
    """The commissioning steps of `qarm calibrate`, with physics moving the joints by hand."""
    from .hardware import MID, ArmConfig, learn_joint, limits_eeprom, set_mid, setup_servo

    import mujoco

    w, b = port.w, port.b
    cfg = ArmConfig(name=name)

    def put(q, jaw=0.0):
        w.data.qpos[b.qadr] = np.radians(q)
        w.data.qpos[b.jadr] = jaw
        w.data.qvel[:] = 0
        mujoco.mj_forward(w.model, w.data)

    put(MID, g.GRIP_TRAVEL / 2000)
    for s in SERVOS:
        setup_servo(bus, s)
        set_mid(bus, s)
    for k in range(6):
        q0 = {s: bus.read(s, R.POS) for s in SERVOS}
        q = list(MID)
        q[k] += 15
        put(q, g.GRIP_TRAVEL / 2000)
        bad = learn_joint(cfg, k, q0, {s: bus.read(s, R.POS) for s in SERVOS})
        assert not bad, bad
        put(MID, g.GRIP_TRAVEL / 2000)
    s = g.GRIP_SERVO
    a = bus.read(s, R.POS)
    put(MID, 0.0)
    c = bus.read(s, R.POS)
    cfg.sign[s], cfg.zero[s] = (1 if a > c else -1), c
    limits_eeprom(bus, cfg)
    cfg.calibrated = True
    put(np.degrees(np.array([0, *np.radians([-35, 120, 0, 95, 0])])))
    return cfg
