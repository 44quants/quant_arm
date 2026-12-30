# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
import numpy as np
import pytest

from qarm import geometry as g
from qarm.bus import R, decode, encode, packet
from qarm.hardware import ArmConfig
from qarm.robot import sim_robot


def test_packet_matches_the_feetech_manual():
    # PING servo 1: FF FF 01 02 01 FB
    assert packet(1, 1) == bytes([0xFF, 0xFF, 1, 2, 1, 0xFB])


@pytest.mark.parametrize("v", [0, 5, -5, 1000, -1000])
def test_signed_registers_round_trip(v):
    for reg in (R.SPEED, R.LOAD):
        assert decode(encode(v, reg), reg) == v


def test_config_counts_and_degrees_are_inverse():
    c = ArmConfig(sign={s: (-1) ** s for s in range(1, 11)}, zero={s: 2000 + s for s in range(1, 11)})
    for s in range(1, 10):
        for d in (-40.0, 0.0, 33.3):
            assert abs(c.degrees(s, c.counts(s, d)) - d) < 1e-9


def test_whole_arm_works_through_the_emulated_wire():
    r = sim_robot(emulate=True, visuals=False)
    a = r.arms["a1"]
    assert r.do("move", x=25, y=8, z=12)["ok"]
    r.runner.wait(0.5)
    w = r.world
    true = w.data.qpos[w.backends["a1"].qadr]
    assert np.degrees(np.abs(true - a.q_ref)).max() < 0.6
    assert len(a.state.temp) == len([s for j in g.JOINTS for s in j.servos]) + 1
