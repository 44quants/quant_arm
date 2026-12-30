# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""100 Hz arm controller: trajectories, streaming, feed-forward, safety."""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass

import mujoco
import numpy as np

from . import geometry as g
from . import kin, mjcf
from .backend import Backend, State
from .motion import Follower, Trajectory

DT = 0.01
STIFF = np.array([mjcf.SERVO_KP * j.ratio**2 * len(j.servos) * (g.GEAR_EFF if j.pinion else 1) for j in g.JOINTS])
DAMP = np.array([mjcf.SERVO_DAMP * j.ratio**2 * len(j.servos) for j in g.JOINTS])


class ArmFault(RuntimeError):
    """Motion was stopped by the safety layer; the message says why."""


@dataclass
class Limits:
    track_err: float = np.radians(9.0)  # following error that means "blocked"
    track_time: float = 0.25  # s
    temp_warn: float = 58.0
    temp_stop: float = 68.0  # the servo itself cuts out at 70 C
    volt_min: float = 10.2
    contact_nm: tuple = (3.0, 4.0, 3.2, 1.6, 1.4, 1.2)  # unexpected torque that means contact
    collision: float = 1.0  # sensitivity during ordinary moves, 0 = off
    sustain: float = 0.03  # s the torque must last


class Arm:
    def __init__(self, backend: Backend, limits: Limits | None = None):
        self.b, self.name = backend, backend.name
        self.lim = limits or Limits()
        self._gm = mujoco.MjModel.from_xml_string(mjcf.build((mjcf.Mount("m"),), visuals=False))
        self._gd = mujoco.MjData(self._gm)
        self._site = self._gm.site("m_tcp").id
        self.payload = 0.0  # kg, set by the skills after a grasp
        self.state: State = backend.read()
        self.mode = "hold"  # hold | traj | stream | float | fault
        self.fault: str | None = None
        self.q_ref = self.state.q.copy()
        self.dq_ref = np.zeros(6)
        self.grip_ref, self.grip_cmd, self.grip_force = self.state.grip, self.state.grip, 20.0
        self.grip_speed = 0.12  # m/s total opening
        self.traj: Trajectory | None = None
        self.t0 = 0.0
        self.time = 0.0
        self.follow: Follower | None = None
        self.scale = 1.0  # live speed override, 0..1
        self.top_speed = 1.0  # upper limit for it: a small power supply cannot feed full speed
        self._late = 0.0
        self.payload_at = np.zeros(3)
        self.ext = np.zeros(6)  # estimated external torque
        self.guard: float | None = None  # contact sensitivity during guarded moves
        self.contact = False
        self.trim = np.zeros(6)
        self.rest = np.zeros(6)  # external torque before the move started
        self._hit = 0.0
        self._quiet = 0.0
        self.coupled = False  # sharing a load with another arm: they push on each other, expect it
        self.zone_check = None  # callable(q) -> reason, set by Robot when zones are configured
        self.lock = threading.RLock()
        self.log: deque = deque(maxlen=600)

    # ---- model ----------------------------------------------------------------
    def gravity(self, q, payload=None) -> np.ndarray:
        """Joint torque that holds the arm (and payload) still at q."""
        d, m = self._gd, self._gm
        d.qpos[:] = 0
        d.qpos[:6] = q
        d.qvel[:] = 0
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mujoco.mj_crb(m, d)
        mujoco.mj_comVel(m, d)
        mujoco.mj_rne(m, d, 0, d.qfrc_bias)
        tau = d.qfrc_bias[:6].copy()
        w = self.payload if payload is None else payload
        if w:
            J = np.zeros((3, m.nv))
            at = d.site_xpos[self._site] + d.site_xmat[self._site].reshape(3, 3) @ self.payload_at
            mujoco.mj_jac(m, d, J, None, at, m.site_bodyid[self._site])
            tau += J[2, :6] * 9.81 * w
        return tau

    # ---- commands ---------------------------------------------------------------
    def run(self, traj: Trajectory):
        with self.lock:
            self._need_ok()
            self.traj, self.t0, self.mode, self._prog, self.contact = traj, self.time, "traj", 0.0, False
            self.rest, self._hit = self.ext.copy(), 0.0

    def stream(self, q):
        """Follow a moving joint target (call as often as you like)."""
        with self.lock:
            self._need_ok()
            if self.mode != "stream":
                self.follow, self.mode = Follower(self.q_ref), "stream"
            self.follow.goal = np.clip(q, kin.LO, kin.HI)

    def hold(self):
        with self.lock:
            if self.mode != "fault":
                self.mode, self.traj, self.dq_ref = "hold", None, np.zeros(6)

    def set_payload(self, kg: float, at=None):
        """Mass in the gripper: used by gravity compensation, hand guiding and contact detection.

        at: its centre as seen from the fingertips (tool frame), kept until the next change.
        """
        with self.lock:
            if at is not None:
                self.payload_at = np.asarray(at, float)
            self.payload, self._quiet = float(np.clip(kg, 0.0, 1.5)), 0.25  # let the estimate settle

    def float(self, on=True):
        """Hand guiding. The motors carry the arm's own weight, so it stays where you leave it.

        Position servos have no torque mode worth using, but a goal placed
        gravity / stiffness ahead of the present angle makes them push with
        exactly the gravity torque and nothing else.
        """
        with self.lock:
            if on:
                self._need_ok()
            elif self.mode != "float":
                return
            self.mode, self.traj = ("float" if on else "hold"), None
            self.q_ref, self.dq_ref, self.trim = self.state.q.copy(), np.zeros(6), np.zeros(6)

    def gripper(self, opening, force=20.0):
        with self.lock:
            self.grip_cmd = float(np.clip(opening, 0, g.GRIP_STROKE / 1000))
            self.grip_force = float(np.clip(force, 1.0, mjcf.GRIP_MAX_N))

    def stop(self, why="stopped"):
        """Controlled stop: hold the present position, refuse motion until reset()."""
        with self.lock:
            self.mode, self.fault, self.traj = "fault", why, None
            self.q_ref, self.dq_ref = self.state.q.copy(), np.zeros(6)

    def reset(self):
        with self.lock:
            self.b.torque(True)  # raises when the servos are still unreachable
            self.state = self.b.read()
            self.fault, self.mode = None, "hold"
            self.q_ref, self._late, self.trim = self.state.q.copy(), 0.0, np.zeros(6)

    def _need_ok(self):
        if self.mode == "fault":
            raise ArmFault(self.fault or "fault")
        if self.mode == "float":
            raise ArmFault("the arm is in hand-guiding mode; end it first")

    @property
    def busy(self) -> bool:
        return self.mode == "traj"

    # ---- loop --------------------------------------------------------------------
    def tick(self, dt=DT):
        with self.lock:
            self.time += dt
            try:
                s = self.state = self.b.read()
            except Exception as e:  # noqa: BLE001 - whatever the bus says, stop commanding
                if self.mode != "fault":
                    self.mode, self.fault, self.traj = "fault", str(e), None
                return
            if self.mode == "traj" and self.traj:
                scale = min(self.scale, self.top_speed)
                self._prog += dt * scale
                self.q_ref, v = self.traj.sample(self._prog)
                self.dq_ref = v * scale
                if self._prog >= self.traj.T:
                    self.mode, self.traj, self.dq_ref = "hold", None, np.zeros(6)
            elif self.mode == "stream" and self.follow:
                q, v = self.follow.step(dt)
                self.q_ref, self.dq_ref = q.copy(), v.copy()
            grav = self.gravity(self.q_ref)
            self._watch(s, grav, dt)
            if self.mode == "float":
                self.q_ref = np.clip(s.q, kin.LO, kin.HI)
                grav = self.gravity(self.q_ref)
            step = self.grip_speed * dt
            self.grip_ref += float(np.clip(self.grip_cmd - self.grip_ref, -step, step))
            # position servos sag under load; bias the goal by the predicted torque
            if self.mode == "hold":  # slow integral removes what the model misses
                e = self.q_ref - s.q
                # deadband: integrating against static friction makes joints creep back and forth
                self.trim = np.clip(self.trim + 1.5 * dt * np.where(np.abs(e) > 0.002, e, 0.0), -0.035, 0.035)
            cmd = self.q_ref + (grav + DAMP * self.dq_ref) / STIFF + self.trim
            self.b.write(cmd, self.grip_ref, self.grip_force)
            self.log.append((self.time, self.q_ref.copy(), s.q, s.tau))

    def _watch(self, s: State, grav, dt):
        lim = self.lim
        self.ext = 0.85 * self.ext + 0.15 * (s.tau - grav - DAMP * self.dq_ref)
        if self.mode == "fault":
            return
        if self.guard is not None and self.mode == "traj" and self._prog > 0.12:
            if np.any(np.abs(self.ext) > np.array(lim.contact_nm) * self.guard):
                self.contact, self.mode, self.traj = True, "hold", None
                self.q_ref, self.dq_ref = s.q.copy(), np.zeros(6)
                return
        self._quiet = max(0.0, self._quiet - dt)
        if lim.collision and self.guard is None and self.mode == "traj" and self._prog > 0.12 and not self._quiet:
            # 12.8 Nm is the largest push seen between two arms on one object, on J2
            # Relief is not a hit: only torque outside the range between zero and the start value counts.
            push = self.ext - np.clip(self.ext, np.minimum(self.rest, 0), np.maximum(self.rest, 0))
            hit = np.abs(push) > np.array(lim.contact_nm) * (4.0 if self.coupled else 1.0) / lim.collision
            self._hit = self._hit + dt if hit.any() else 0.0
            if self._hit > lim.sustain:
                return self.stop(f"touched something (J{int(np.argmax(hit)) + 1})")
        if self.zone_check and self.mode in ("traj", "stream"):
            why = self.zone_check(s.q)
            if why:
                return self.stop(why)
        err = np.abs(self.q_ref - s.q)
        self._late = self._late + dt if self.mode in ("traj", "stream", "hold") and np.any(err > lim.track_err) else 0.0
        if self._late > lim.track_time:
            j = int(np.argmax(err))
            return self.stop(f"J{j + 1} is blocked: {np.degrees(err[j]):.0f} deg behind the path")
        if s.temp.max() > lim.temp_stop:
            return self.stop(f"servo {int(s.temp.argmax()) + 1} overheated ({s.temp.max():.0f} C)")
        if s.volt < lim.volt_min:
            return self.stop(f"supply voltage dropped to {s.volt:.1f} V")

    # ---- helpers -------------------------------------------------------------------
    def tcp(self):
        return kin.fk(self.state.q)


class Runner:
    """Ticks arms and world together, in real time or as fast as possible."""

    def __init__(self, arms, world=None, realtime=False):
        self.arms, self.world, self.realtime = list(arms), world, realtime
        self._stop = threading.Event()
        self._th: threading.Thread | None = None
        self.jitter = deque(maxlen=500)
        self.hooks: list = []

    def once(self):
        for a in self.arms:
            a.tick(DT)
        if self.world:
            self.world.step(DT)
        for h in self.hooks:
            h()

    def start(self):
        self.realtime = True
        self._stop.clear()
        self._th = threading.Thread(target=self._loop, daemon=True, name="qarm-100Hz")
        self._th.start()
        return self

    def _loop(self):
        nxt = time.perf_counter()
        while not self._stop.is_set():
            t = time.perf_counter()
            self.jitter.append(t - nxt)
            self.once()
            nxt += DT
            lag = nxt - time.perf_counter()
            if lag > 0:
                time.sleep(lag)
            elif lag < -0.1:
                nxt = time.perf_counter()

    def close(self):
        self._stop.set()
        if self._th:
            self._th.join(1.0)

    def wait(self, seconds=0.0, until=None, timeout=60.0):
        """Block a skill for `seconds`, or until the predicate is true."""
        n = int(round((timeout if until else seconds) / DT))
        for _ in range(max(n, 1)):
            if until and until():
                return True
            if self.realtime:
                time.sleep(DT)
            else:
                self.once()
        return until is None
