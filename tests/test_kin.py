# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
import mujoco
import numpy as np
import pytest

from qarm import geometry as g
from qarm import kin, mjcf
from qarm.motion import AMAX, VMAX, Trajectory, Unreachable, line

RNG = np.random.default_rng(0)


def rand_q():
    return RNG.uniform(kin.LO, kin.HI)


def test_forward_kinematics_matches_the_physics_model():
    m = mujoco.MjModel.from_xml_string(mjcf.build((mjcf.Mount("a1"),), [], visuals=False))
    d = mujoco.MjData(m)
    adr = [m.joint(f"a1_j{i}").qposadr[0] for i in range(1, 7)]
    for _ in range(50):
        q = rand_q()
        d.qpos[adr] = q
        mujoco.mj_kinematics(m, d)
        p, R = kin.fk(q)
        site = d.site("a1_tcp")
        assert np.allclose(p, site.xpos, atol=1e-6)
        assert np.allclose(R, site.xmat.reshape(3, 3), atol=1e-6)


def test_every_inverse_solution_reaches_the_pose():
    n = 0
    for _ in range(200):
        p, R = kin.fk(rand_q())
        for q in kin.ik_all(p, R):
            p2, R2 = kin.fk(q)
            assert np.allclose(p, p2, atol=1e-6) and np.allclose(R, R2, atol=1e-6)
            assert (q >= kin.LO - 1e-9).all() and (q <= kin.HI + 1e-9).all()
            n += 1
    assert n > 150


def test_trajectory_respects_speed_and_acceleration():
    t = Trajectory([kin.HOME, kin.HOME + 0.6, kin.HOME + [1.2, 0.2, -0.4, 0.3, -0.9, 1.0]])
    ts = np.arange(0, t.T, 0.002)
    dq = np.array([t.sample(x)[1] for x in ts])
    assert (np.abs(dq) <= np.asarray(VMAX) * 1.02).all()
    assert (np.abs(np.diff(dq, axis=0) / 0.002) <= np.asarray(AMAX) * 1.15).all()
    assert np.allclose(t.sample(0)[1], 0) and np.allclose(t.sample(t.T)[1], 0)


def test_line_is_straight():
    q0 = kin.ik(np.array([0.27, -0.1, 0.1]), kin.tool_rotation(180, 0), kin.HOME)
    pts = line(q0, np.array([0.27, 0.12, 0.1]))
    P = np.array([kin.fk(q)[0] for q in pts])
    assert np.abs(P[:, 0] - 0.27).max() < 1e-3 and np.abs(P[:, 2] - 0.1).max() < 1e-3


def test_out_of_reach_is_reported():
    with pytest.raises(Unreachable):
        line(kin.HOME, np.array([0.9, 0, 0.2]))


def test_reach_constant():
    assert g.REACH == g.L_UPPER + g.L_FORE + g.L_TOOL
