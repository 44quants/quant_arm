# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""MuJoCo world: physics, simulated arm back-ends and camera images."""

from __future__ import annotations

import os
import threading

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

from . import geometry as g  # noqa: E402
from . import kin, mjcf  # noqa: E402
from .backend import State  # noqa: E402


class SimWorld:
    def __init__(self, mounts=(mjcf.Mount("a1"),), props=(), visuals=True, timestep=0.002, seed=0):
        self.mounts, self.props = tuple(mounts), tuple(props)
        self.model = mujoco.MjModel.from_xml_string(mjcf.build(self.mounts, self.props, visuals, timestep))
        self.data = mujoco.MjData(self.model)
        self.lock = threading.RLock()
        self.rng = np.random.default_rng(seed)
        self.visuals = visuals
        self._ren: dict = {}
        self.backends = {m.name: SimBackend(self, m.name) for m in self.mounts}
        self.reset()

    @property
    def t(self) -> float:
        return float(self.data.time)

    def reset(self):
        with self.lock:
            mujoco.mj_resetData(self.model, self.data)
            for b in self.backends.values():
                self.data.qpos[b.qadr] = kin.HOME
                self.data.ctrl[b.act] = kin.HOME
                self.data.qpos[b.jadr] = 0.0
            mujoco.mj_forward(self.model, self.data)

    def step(self, dt=0.01):
        with self.lock:
            for _ in range(round(dt / self.model.opt.timestep)):
                mujoco.mj_step(self.model, self.data)

    def pose(self, body) -> tuple[np.ndarray, np.ndarray]:
        with self.lock:
            b = self.data.body(body)
            return b.xpos.copy(), b.xmat.reshape(3, 3).copy()

    def _turn_gears(self, data):
        if not self.visuals:
            return
        for b in self.backends.values():
            q = data.qpos[b.qadr]
            ang = [-q[0] * g.JOINTS[0].ratio] * 2 + [-q[1] * g.JOINTS[1].ratio] * 2 + [-q[2] * g.JOINTS[2].ratio] * 2
            ang.append(data.qpos[b.jadr[0]] * 1000 / (g.MODULE * g.GRIP_PINION / 2))
            for (bid, ax), a in zip(b.pins, ang):
                quat = np.zeros(4)
                mujoco.mju_axisAngle2Quat(quat, ax, a)
                self.model.body_quat[bid] = quat

    def render(self, camera="front", width=640, height=480) -> np.ndarray:
        """RGB image. Call from one thread per size (GL contexts are thread bound)."""
        key = (threading.get_ident(), width, height)
        if key not in self._ren:
            r = mujoco.Renderer(self.model, height, width)
            r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = True
            self._ren[key] = (r, mujoco.MjData(self.model))
        r, d = self._ren[key]
        with self.lock:
            d.qpos[:] = self.data.qpos
            self._turn_gears(d)
            mujoco.mj_kinematics(self.model, d)
            mujoco.mj_camlight(self.model, d)
            r.update_scene(d, camera)
        return r.render()


class SimBackend:
    """Position servos with the identified STS3215 dynamics."""

    def __init__(self, world: SimWorld, name: str):
        self.world, self.name = world, name
        m = world.model
        self.qadr = np.array([m.joint(f"{name}_j{i}").qposadr[0] for i in range(1, 7)])
        self.vadr = np.array([m.joint(f"{name}_j{i}").dofadr[0] for i in range(1, 7)])
        self.jadr = np.array([m.joint(f"{name}_{k}").qposadr[0] for k in ("ja", "jb")])
        self.act = np.array([m.actuator(f"{name}_a{i}").id for i in range(1, 7)])
        self.gact = m.actuator(f"{name}_grip").id
        self.on = True
        self._gain = m.actuator_gainprm[self.act].copy(), m.actuator_biasprm[self.act].copy()
        z, y = np.array([0, 0, 1.0]), np.array([0, 1.0, 0])
        self.pins = [(m.body(f"{name}_pin{k}").id, ax) for k, ax in ((1, z), (2, z), (3, y), (4, y), (5, y), (6, y), (10, z))] if world.visuals else []
        self.tcp = m.site(f"{name}_tcp").id
        self.temp = np.full(10, 25.0)
        self._tt = 0.0

    def read(self) -> State:
        w = self.world
        with w.lock:
            d = w.data
            q, dq = d.qpos[self.qadr].copy(), d.qvel[self.vadr].copy()
            tau = d.actuator_force[self.act].copy()
            gp, gf, t = float(d.qpos[self.jadr].sum()), float(abs(d.actuator_force[self.gact]) / 2), float(d.time)
        res = np.array([2 * np.pi / g.ENC_COUNTS / j.ratio for j in g.JOINTS])
        self._heat(tau, t)
        return State(np.round(q / res) * res, dq, tau, gp, gf, 12.0 - 0.12 * float(np.abs(tau).sum()) / 3, self.temp.copy(), t)

    def _heat(self, tau, t):
        """First-order winding model: I2R in, 9 K/W to ambient, tau ~ 600 s."""
        dt = max(t - self._tt, 0.0)
        self._tt = t
        i = 0
        for j, x in zip(g.JOINTS, np.abs(tau)):
            per = x / len(j.servos) / j.ratio / g.STALL_NM * g.STALL_A
            p = per**2 * (12.0 / g.STALL_A)
            for _ in j.servos:
                self.temp[i] += dt * ((25.0 + 9.0 * p) - self.temp[i]) / 600.0
                i += 1

    def write(self, q, grip, grip_force):
        w = self.world
        with w.lock:
            w.data.ctrl[self.act] = np.clip(q, kin.LO, kin.HI)
            w.data.ctrl[self.gact] = np.clip(grip / 2, 0, g.GRIP_TRAVEL / 1000)
            f = float(np.clip(grip_force, 0, mjcf.GRIP_MAX_N)) * 2
            w.model.actuator_forcerange[self.gact] = (-f, f)

    def torque(self, on: bool):
        m = self.world.model
        with self.world.lock:
            k = 1.0 if on else 0.0
            m.actuator_gainprm[self.act] = self._gain[0] * k
            m.actuator_biasprm[self.act] = self._gain[1] * k
        self.on = on
