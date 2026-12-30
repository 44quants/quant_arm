# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Skills in physics. Each case was once a bug."""

import numpy as np
import pytest

from qarm import mjcf, scenes
from qarm.robot import sim_robot


def table(scene):
    m, p = scenes.SCENES[scene]()
    return sim_robot(m, p, visuals=False)


def run(r, *steps):
    for skill, kw in steps:
        x = r.do(skill, **kw)
        assert x["ok"], (skill, kw, x["msg"])
    r.runner.wait(0.4)


def pick(n):
    return ("pick", dict(name=n))


def place(**k):
    return ("place", k)


def inside(r, n, t):
    p, q = r.world.pose(n)[0], r.world.pose(t)[0]
    return abs(p[0] - q[0]) < 0.06 and abs(p[1] - q[1]) < 0.05


def test_four_cubes_fit_into_one_tray():
    r = table("cubes")
    for c in ("red", "green", "blue", "yellow"):
        run(r, pick(f"{c}_cube"), place(on="tray"))
    assert all(inside(r, f"{c}_cube", "tray") for c in ("red", "green", "blue", "yellow"))


def test_far_spot_needs_a_tilted_wrist():
    r = table("cubes")
    run(r, pick("green_cube"), place(x=30, y=20))
    assert np.hypot(*(r.world.pose("green_cube")[0][:2] - [0.30, 0.20])) < 0.01


def test_swap_two_cubes():
    r = table("cubes")
    R, B = (r.world.pose(f"{c}_cube")[0][:2] * 100 for c in ("red", "blue"))
    run(r, pick("red_cube"), place(x=30, y=20), pick("blue_cube"), place(x=R[0], y=R[1]), pick("red_cube"), place(x=B[0], y=B[1]))
    assert np.hypot(*(r.world.pose("red_cube")[0][:2] * 100 - B)) < 1


def test_board_comes_off_its_stand_alone():
    r = table("workshop")
    run(r, pick("sensor_board"))
    assert r.world.pose("pcb_stand")[0][2] < 0.025  # the stand stays on the table
    run(r, place(on="tray"))
    assert inside(r, "sensor_board", "tray")


def test_tower_of_three():
    r = table("cubes")
    run(r, pick("red_cube"), place(on="green_cube"), pick("blue_cube"), place(on="red_cube"))
    assert r.world.pose("blue_cube")[0][2] > 0.07


@pytest.mark.parametrize("grams", [30, 250])
def test_weighing(grams):
    r = sim_robot(props=[mjcf.Prop("b", "box", (0.28, 0.05, 0.02), (0.015, 0.015, 0.02), mass=grams / 1000)], visuals=False)
    run(r, pick("b"))
    assert abs(r.do("weigh")["grams"] - grams) < 15


def test_two_arms():
    r = table("duo")
    run(r, ("pick", dict(name="marker", arm="left")), ("handover", dict(to="right")))
    assert r.held["right"]["name"] == "marker"
    r = table("duo")
    b = r.world.pose("beam")[0] * 100
    run(r, ("carry_together", dict(name="beam", x=b[0] + 6, y=b[1])))
    assert abs(r.world.pose("beam")[0][0] * 100 - b[0] - 6) < 1


def test_refusals_explain_themselves():
    r = table("cubes")
    run(r, pick("red_cube"))
    B = r.world.pose("blue_cube")[0] * 100
    m = r.do("place", x=float(B[0]), y=float(B[1]))["msg"]
    x, y = map(float, m.split("free spot: (")[1].split(")")[0].split(","))  # it offers a spot, and the spot works
    run(r, place(x=x, y=y))
    r = table("workshop")
    assert "no 'banana'" in r.do("pick", name="banana")["msg"]
    assert "nothing is held" in r.do("place", x=20, y=0)["msg"]
    assert not r.do("move", x=90, y=0, z=10)["ok"]


def test_camera_memory_follows_the_object():
    """After a place the memory once kept the object floating in the gripper."""
    from qarm.vision import WorldModel

    r = table("cubes")
    truth = r.perceive()

    class Scan:
        def __init__(self):
            self.r = r

        def scan(self, arm):
            return truth

    r.perceive = r.memory = WorldModel(Scan())
    r.memory.refresh()
    run(r, pick("red_cube"), place(x=30, y=20))
    o = r.find("red_cube")
    assert o.held_by is None and abs(o.pos[2] - 0.015) < 0.002 and np.hypot(*(o.pos[:2] - [0.30, 0.20])) < 0.01


def test_teach_and_replay(tmp_path, monkeypatch):
    import qarm.record as rec

    monkeypatch.setattr(rec, "DATA", tmp_path)
    r = sim_robot(visuals=False)
    a, w = r.arms["a1"], r.world
    body = w.model.body("a1_tool").id
    t0 = a.time

    def hand():
        w.data.xfrc_applied[body, 1] = 8.0 if 0.5 < a.time - t0 < 1.5 else 0.0

    r.runner.hooks.append(hand)
    assert r.do("teach", name="Push left", seconds=3)["ok"]
    r.runner.hooks.remove(hand)
    end = a.state.q.copy()
    assert r.do("home")["ok"]
    assert r.do("replay", name="push left")["ok"]
    r.runner.wait(0.5)
    assert np.degrees(np.abs(a.state.q - end)).max() < 3
    assert "not learned" in r.do("replay", name="unknown")["msg"]


def test_thing_turned_on_its_side_still_fits_in_a_tray():
    """The planner must keep the axes a held object had at the grasp, also after a handover turned it."""
    r = sim_robot(*scenes.duo(), visuals=False)
    for skill, kw in (("pick", dict(name="marker", arm="left")), ("handover", dict(to="right")), ("place", dict(on="right_tray"))):
        x = r.do(skill, **kw)
        assert x["ok"], x["msg"]
    p = r.world.pose("marker")[0]
    assert abs(p[0] - 0.30) < 0.06 and abs(p[1] + 0.22) < 0.05 and p[2] < 0.03


def test_fourth_cube_finds_room_between_the_others():
    """Camera noise once left the last cube a spot without room for the fingers; now it may drop the last bit."""
    m, p = scenes.cubes()
    r = sim_robot(m, p, noise=0.0015, seed=102, visuals=False)
    for c in ("red", "green", "blue", "yellow"):
        run(r, pick(f"{c}_cube"), place(on="tray"))
    assert all(inside(r, f"{c}_cube", "tray") for c in ("red", "green", "blue", "yellow"))
