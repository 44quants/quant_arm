# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Smooth time-optimal-ish trajectories: spline path + jerk-limited time scaling."""

from __future__ import annotations

import math

import numpy as np

from . import geometry as g
from . import kin

# keep 35 % speed in reserve: a loaded DC motor cannot reach its no-load speed
VMAX = np.radians([min(j.max_dps * 0.65, 160.0) for j in g.JOINTS])
AMAX = np.array([7.0, 5.0, 6.5, 14.0, 14.0, 18.0])  # rad/s2


class Trajectory:
    """Joint path q(s), s in [0, 1], with s(t) a smooth-ramp velocity profile."""

    def __init__(self, path, speed=1.0, vmax=VMAX, amax=AMAX):
        path = [np.asarray(p, float) for p in path]
        keep = [path[0]]
        for p in path[1:]:
            if np.abs(p - keep[-1]).max() > 1e-6:
                keep.append(p)
        self.P = np.array(keep)
        n = len(self.P)
        if n == 1:
            self.T = 0.0
            return
        seg = np.linalg.norm(np.diff(self.P, axis=0), axis=1)
        self.s = np.concatenate([[0], np.cumsum(seg)]) / seg.sum()
        self.M = self._spline()
        u = np.linspace(0, 1, max(60, 12 * n))
        d1 = np.array([self._eval(x, 1) for x in u])
        d2 = np.array([self._eval(x, 2) for x in u])
        v, a = np.asarray(vmax) * speed, np.asarray(amax) * min(1.0, speed**1.2)
        best = None
        for r in (0.12, 0.2, 0.3, 0.4, 0.5):  # ramp fraction: pick the fastest that obeys the limits
            tt = np.linspace(0, 1, 160)
            sv, sd, sdd = np.array([self._scale(x, r) for x in tt]).T
            D1 = np.array([np.interp(sv, u, d1[:, k]) for k in range(6)]).T
            D2 = np.array([np.interp(sv, u, d2[:, k]) for k in range(6)]).T
            V = np.abs(D1 * sd[:, None]).max(0)
            A = np.abs(D2 * sd[:, None] ** 2 + D1 * sdd[:, None]).max(0)
            T = max((V / v).max(), math.sqrt((A / a).max()), 0.08)
            if best is None or T < best[0]:
                best = (T, r)
        self.T, self.r = best

    def _spline(self):
        """Second derivatives of the clamped cubic spline (zero end velocity handled by s(t))."""
        s, P = self.s, self.P
        n = len(s)
        if n == 2:
            return np.zeros_like(P)
        h = np.diff(s)
        A, B = np.zeros((n, n)), np.zeros_like(P)
        A[0, 0] = A[-1, -1] = 1  # natural ends
        for i in range(1, n - 1):
            A[i, i - 1 : i + 2] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]
            B[i] = 6 * ((P[i + 1] - P[i]) / h[i] - (P[i] - P[i - 1]) / h[i - 1])
        return np.linalg.solve(A, B)

    def _eval(self, x, d=0):
        s, P, M = self.s, self.P, self.M
        i = min(max(int(np.searchsorted(s, x, "right")) - 1, 0), len(s) - 2)
        h = s[i + 1] - s[i]
        a, b = (s[i + 1] - x) / h, (x - s[i]) / h
        if d == 0:
            return a * P[i] + b * P[i + 1] + ((a**3 - a) * M[i] + (b**3 - b) * M[i + 1]) * h * h / 6
        if d == 1:
            return (P[i + 1] - P[i]) / h + ((3 * b * b - 1) * M[i + 1] - (3 * a * a - 1) * M[i]) * h / 6
        return a * M[i] + b * M[i + 1]

    @staticmethod
    def _scale(t, r):
        """s, s', s'' of a unit move with smoothstep velocity ramps of length r."""
        vp = 1 / (1 - r)
        if t <= 0:
            return 0.0, 0.0, 0.0
        if t >= 1:
            return 1.0, 0.0, 0.0
        if t < r:
            u = t / r
            return vp * r * (u**3 - u**4 / 2), vp * (3 * u * u - 2 * u**3), vp * 6 * (u - u * u) / r
        if t > 1 - r:
            u = (1 - t) / r
            return 1 - vp * r * (u**3 - u**4 / 2), vp * (3 * u * u - 2 * u**3), -vp * 6 * (u - u * u) / r
        return vp * (t - r / 2), vp, 0.0

    def sample(self, t) -> tuple[np.ndarray, np.ndarray]:
        if self.T <= 0:
            return self.P[-1].copy(), np.zeros(6)
        s, sd, _ = self._scale(t / self.T, self.r)
        return self._eval(s), self._eval(s, 1) * sd / self.T

    def points(self, n=40):
        return [self._eval(x) for x in np.linspace(0, 1, n)] if self.T > 0 else [self.P[-1]]


class Unreachable(ValueError):
    """The requested pose or path has no valid joint solution."""


def _rotvec(R):
    a = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
    if a < 1e-9:
        return np.zeros(3)
    if math.pi - a < 1e-6:
        w, v = np.linalg.eigh((R + np.eye(3)) / 2)
        return v[:, -1] * a
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) * a / (2 * math.sin(a))


def _rot(v):
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.eye(3)
    k = v / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def line(q0, p1, R1=None, step=0.008) -> list[np.ndarray]:
    """Joint waypoints that move the TCP on a straight line to p1."""
    p0, R0 = kin.fk(q0)
    p1 = np.asarray(p1, float)
    R1 = R0 if R1 is None else R1
    w = _rotvec(R0.T @ R1)
    n = max(2, int(math.ceil(max(np.linalg.norm(p1 - p0) / step, np.linalg.norm(w) / 0.08))))
    out, q = [np.asarray(q0, float)], np.asarray(q0, float)
    for k in range(1, n + 1):
        f = k / n
        s = kin.ik_all(p0 + (p1 - p0) * f, R0 @ _rot(w * f))
        if not s:
            raise Unreachable(f"line leaves the workspace at {f:.0%}")
        nq = min(s, key=lambda x: float(np.abs(x - q).max()))
        if np.abs(nq - q).max() > 0.45:
            raise Unreachable(f"line passes a singularity at {f:.0%}")
        out.append(nq)
        q = nq
    return out


class Follower:
    """Critically damped tracking filter for streamed targets (jog, teleop, hand following)."""

    def __init__(self, q, vmax=VMAX, amax=AMAX, w=14.0):
        self.q, self.v = np.array(q, float), np.zeros(6)
        self.goal = self.q.copy()
        self.vmax, self.amax, self.w = np.asarray(vmax), np.asarray(amax), w

    def step(self, dt):
        e = self.goal - self.q
        # velocity that still allows braking before the goal
        vlim = np.minimum(self.vmax, np.sqrt(2 * 0.8 * self.amax * np.abs(e)))
        want = np.clip(self.w * e, -vlim, vlim)
        self.v += np.clip(want - self.v, -self.amax * dt, self.amax * dt)
        self.q = self.q + self.v * dt
        return self.q, self.v
