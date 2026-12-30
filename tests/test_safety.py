# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The arm must stop, refuse and recover the right way."""

import numpy as np
import pytest

from qarm import kin, mjcf
from qarm.motion import Trajectory
from qarm.plan import CLEAR, Planner
from qarm.robot import sim_robot


def test_planner_keeps_clear_of_the_arm_itself():
    P = Planner([mjcf.Mount("a1")])
    P.update({"a1": (kin.HOME, 0.05)}, [])
    assert P.hit("a1", kin.HOME) is None
    assert P.hit("a1", np.radians([101, 57, 142, 54, -92, 17])) == "itself"  # wrist against turret


def test_the_curve_that_is_driven_is_clear_not_only_its_corners():
    r = sim_robot(props=[mjcf.Prop("post", "box", (0.27, 0, 0.12), (0.02, 0.02, 0.12), mass=0.3)], visuals=False)
    r._sync()
    q0 = kin.ik(np.array([0.27, 0.14, 0.12]), kin.tool_rotation(180, 0), kin.HOME)
    q1 = kin.ik(np.array([0.27, -0.14, 0.12]), kin.tool_rotation(180, 0), kin.HOME)
    t = Trajectory(r.plan.connect("a1", q0, q1))
    assert all(r.plan.hit("a1", t._eval(x)) is None for x in np.linspace(0, 1, 300))


def test_unknown_obstacle_stops_the_arm():
    r = sim_robot(props=[mjcf.Prop("post", "box", (0.28, 0, 0.15), (0.02, 0.02, 0.15), fixed=True, mass=1)], visuals=False)
    r.perceive = lambda: []  # the camera missed it
    assert r.do("move", x=24, y=16, z=12)["ok"]
    x = r.do("move", x=24, y=-16, z=12)
    assert not x["ok"] and "touched" in x["msg"]


def test_keep_out_zone():
    r = sim_robot(visuals=False)
    r.set_zones([dict(name="monitor", min=[18, -6, 0], max=[40, 6, 40])])
    assert not r.do("move", x=28, y=0, z=12)["ok"]
    assert r.do("move", x=20, y=17, z=12)["ok"]
    low = [0.0]

    def watch():
        p = r.world.data.site("a1_tcp").xpos
        low[0] += 0.18 < p[0] < 0.40 and abs(p[1]) < 0.06 and p[2] < 0.40

    r.runner.hooks.append(watch)
    assert r.do("move", x=20, y=-17, z=12)["ok"]
    assert low[0] == 0
    with pytest.raises(ValueError):
        r.set_zones([dict(name="bad", min=[1, 1, 1], max=[0, 2, 2])])


def test_hand_guiding_floats_and_holds():
    r = sim_robot(visuals=False)
    a, w = r.arms["a1"], r.world
    adr = w.backends["a1"].qadr
    a.float(True)
    q0 = w.data.qpos[adr].copy()
    r.runner.wait(3)
    assert np.degrees(np.abs(w.data.qpos[adr] - q0)).max() < 0.5  # does not sink
    assert not r.do("home")["ok"]  # no surprise motion while a hand is on it
    a.float(False)
    assert r.do("home")["ok"]


def test_stop_is_immediate():
    r = sim_robot(visuals=False)
    a = r.arms["a1"]
    a.run(Trajectory([kin.HOME, kin.HOME + [1.5, 0, 0, 0, 0, 0]]))
    r.runner.wait(0.5)
    r.stop()
    q = a.state.q[0]
    r.runner.wait(1.0)
    assert abs(a.state.q[0] - q) < np.radians(6)
    assert CLEAR >= 0.003
