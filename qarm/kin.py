# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Forward and closed-form inverse kinematics.

J4, J5 and J6 intersect in the wrist centre, so the inverse problem splits
into a planar two-link arm and a Z-Y-Z wrist: exact, ~20 us per solution and
no seed or convergence issues.  SI units, radians.
"""

from __future__ import annotations

import math

import numpy as np

from . import geometry as g

H = g.H_SHOULDER / 1000
L2 = g.L_UPPER / 1000
L3 = g.L_FORE / 1000
LT = g.L_TOOL / 1000
LO = np.radians([j.lo for j in g.JOINTS])
HI = np.radians([j.hi for j in g.JOINTS])
HOME = np.radians(g.HOME)
AXES = ("z", "y", "y", "z", "y", "z")


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk(q) -> tuple[np.ndarray, np.ndarray]:
    """TCP position and rotation in the arm base frame."""
    R = rz(q[0]) @ ry(q[1])
    p = np.array([0, 0, H]) + R @ [0, 0, L2]
    R = R @ ry(q[2])
    p = p + R @ [0, 0, L3]
    R = R @ rz(q[3]) @ ry(q[4]) @ rz(q[5])
    return p + R @ [0, 0, LT], R


def jacobian(q) -> np.ndarray:
    """6x6 geometric Jacobian of the TCP (linear rows first)."""
    p_tcp, _ = fk(q)
    J = np.zeros((6, 6))
    R, p = np.eye(3), np.array([0, 0, H])
    step = (np.zeros(3), np.array([0, 0, L2]), np.array([0, 0, L3]), np.zeros(3), np.zeros(3), np.zeros(3))
    for i, ax in enumerate(AXES):
        z = R[:, 2] if ax == "z" else R[:, 1]
        J[:3, i] = np.cross(z, p_tcp - p)
        J[3:, i] = z
        R = R @ (rz if ax == "z" else ry)(q[i])
        p = p + R @ step[i]
    return J


def manipulability(q) -> float:
    return float(np.sqrt(max(np.linalg.det(jacobian(q) @ jacobian(q).T), 0.0)))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ik_all(p, R, margin=0.0) -> list[np.ndarray]:
    """All solutions inside the joint limits."""
    p, R = np.asarray(p, float), np.asarray(R, float)
    w = p - R @ [0, 0, LT]
    out = []
    rho = math.hypot(w[0], w[1])
    base = math.atan2(w[1], w[0]) if rho > 1e-6 else 0.0
    h = w[2] - H
    for q1, r in ((base, rho), (wrap(base + math.pi), -rho)):
        c3 = (r * r + h * h - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        if abs(c3) > 1.0:
            if abs(c3) > 1.0 + 1e-9:
                continue
            c3 = math.copysign(1.0, c3)
        for s in (1, -1):
            q3 = s * math.acos(c3)
            q2 = wrap(math.atan2(r, h) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3)))
            W = ry(-(q2 + q3)) @ rz(-q1) @ R
            c5 = max(-1.0, min(1.0, W[2, 2]))
            for sw in (1, -1):
                q5 = sw * math.acos(c5)
                if abs(math.sin(q5)) < 1e-5:  # wrist aligned: share the roll on J6
                    q4 = 0.0
                    q6 = math.atan2(W[1, 0], W[0, 0]) if c5 > 0 else math.atan2(W[1, 0], -W[0, 0])
                else:
                    q4 = math.atan2(sw * W[1, 2], sw * W[0, 2])
                    q6 = math.atan2(sw * W[2, 1], -sw * W[2, 0])
                q = np.array([q1, q2, q3, q4, q5, q6])
                if np.all(q >= LO + margin - 1e-9) and np.all(q <= HI - margin + 1e-9):
                    out.append(q)
    return out


WEIGHT = np.array([2.0, 1.6, 1.2, 0.6, 0.6, 0.3])


def ik(p, R, near=None, margin=0.0) -> np.ndarray | None:
    """Solution closest to `near` (weighted joint distance), or None."""
    sols = ik_all(p, R, margin)
    if not sols:
        return None
    near = HOME if near is None else np.asarray(near)
    return min(sols, key=lambda q: float(np.sum(WEIGHT * np.abs(q - near))))


def tool_rotation(pitch_deg: float, yaw: float, roll_deg: float = 0.0) -> np.ndarray:
    """Gripper orientation. pitch 180 = straight down, 90 = horizontal along yaw.

    roll turns the jaws about the approach axis; roll 0 opens them sideways.
    """
    return rz(yaw) @ ry(math.radians(pitch_deg)) @ rz(math.radians(roll_deg))
