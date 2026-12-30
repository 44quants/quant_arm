# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Bread station and household skills."""

import json

import numpy as np

from qarm import scenes
from qarm.bake import Baker
from qarm.house import Reminders
from qarm.result import SkillError, fail, ok
from qarm.robot import sim_robot


def bakery(fills=None, **k):
    m, p = scenes.bakery()
    return sim_robot(m, p, visuals=False, fills=scenes.FILLS["bakery"] if fills is None else fills, **k)


def home():
    m, p = scenes.home()
    return sim_robot(m, p, visuals=False)


def good(r, skill, **kw):
    x = r.do(skill, **kw)
    assert x["ok"], (skill, x["msg"])
    return x


# ---- kitchen physics -----------------------------------------------------------------------
def test_pours_water_to_the_gram_and_puts_the_jug_back():
    r = bakery()
    before = r.world.pose("water")[0].copy()
    good(r, "pick", name="water")
    good(r, "pour", grams=100)
    good(r, "put_back")
    r.runner.wait(0.5)
    g = r.world.grains
    assert abs(g.grams("bowl") - 100) < 5 and g.spilled() < 1
    assert np.linalg.norm(r.world.pose("water")[0] - before) < 0.006


def test_pour_stops_when_the_scale_dies():
    r = bakery()
    good(r, "pick", name="water")
    real, n = r.scale, [0]

    def dying():
        n[0] += 1
        if n[0] > 60:
            raise SkillError("the scale does not answer")
        return real()

    r.scale = dying
    x = r.do("pour", grams=300)
    assert not x["ok"] and "scale" in x["msg"]
    r.runner.wait(1.0)
    now = r.world.grains.grams("bowl")
    r.runner.wait(2.0)
    assert r.world.grains.grams("bowl") - now < 3, "it must not keep on pouring"


def test_refuses_dough_that_is_too_stiff_and_keeps_the_spoon():
    r = bakery([("bowl", "water", 350), ("bowl", "flour", 500)])
    r.world.grains.stiff = 12
    good(r, "pick", name="spoon")
    x = r.do("stir", turns=24)
    assert not x["ok"] and "stiff" in x["msg"] and "a1" in r.held
    assert r.world.grains.spilled() < 10


def test_nothing_without_a_scale():
    r = bakery()
    r.scale = None
    good(r, "pick", name="water")
    assert not r.do("pour", grams=50)["ok"]
    good(r, "put_back")


# ---- the baker's memory and clock, without physics --------------------------------------------
class Fake:
    """Answers skills at once; `broken` maps a skill to a message."""

    def __init__(self):
        self.held, self.broken, self.calls, self.w = {}, {}, [], 0.0
        self.runner = type("R", (), dict(wait=lambda s, t=0, **k: None))()

    def scale(self):
        return self.w

    def objects(self):
        return dict.fromkeys(("bowl", "flour", "water", "salt_yeast", "spoon", "lid"))

    def do(self, skill, **kw):
        self.calls.append((skill, kw))
        if skill in self.broken:
            return fail(self.broken[skill])
        if skill == "pick":
            self.held["a"] = dict(name=kw["name"])
        elif skill in ("place", "put_back"):
            self.held.clear()
        elif skill == "pour":
            g = kw.get("grams", 11) + (40 if self.held["a"]["name"] == "flour" and kw.get("grams", 0) > 170 else 0)
            self.w += g
            return ok("poured", grams=g)
        return ok(skill)


def baker(tmp_path, r=None, t=None):
    t = t or [0.0]
    said = []
    return Baker(r or Fake(), path=tmp_path / "b.json", clock=lambda: t[0], notify=said.append), t, said


def test_a_whole_loaf_from_start_to_done(tmp_path):
    b, t, said = baker(tmp_path)
    assert b("start", 400)["ok"]
    assert not b("next")["ok"], "too early"
    for minutes in (30, 12 * 60, 40, 30):
        t[0] += minutes * 60 + 1
        assert b.tick() and b.tick() is None, "says it exactly once"
        assert b("next")["ok"]
    t[0] += 901
    assert "take the bread out" in b.tick()
    assert b.s["stage"] == "done" and b("start", 300)["ok"], "ready for the next loaf"


def test_more_flour_gets_more_water(tmp_path):
    b, _, _ = baker(tmp_path)
    assert b("start", 400)["ok"]
    got = b.s["in"]
    assert got["flour"] > 430 and abs(got["water"] / got["flour"] - 0.70) < 0.03


def test_help_and_resume_after_a_restart(tmp_path):
    r = Fake()
    b, t, _ = baker(tmp_path, r)
    r.broken["stir"] = "the dough is too stiff to stir (7 N); add water or let it rest 15 minutes"
    x = b("start", 300)
    assert not x["ok"] and "first stir" in x["msg"]
    r.broken.clear()
    pours = sum(c[0] == "pour" for c in r.calls)
    again, _, _ = baker(tmp_path, r, t)  # the computer was restarted
    assert again("next")["ok"]
    water = [c for c in r.calls[: -1] if c == ("pick", dict(name="water"))]
    assert len(water) == 1 and sum(c[0] == "pour" for c in r.calls) > pours, "nothing is added twice"
    assert json.loads((tmp_path / "b.json").read_text())["stage"] == "fold"


def test_bad_orders(tmp_path):
    b, _, _ = baker(tmp_path)
    assert not b("next")["ok"] and not b("start", 900)["ok"] and not b("dance")["ok"] and b("status")["ok"]


# ---- household ------------------------------------------------------------------------------------
def test_presses_a_button_gently():
    r = home()
    j = r.world.model.joint("coffee_button_cap").qposadr[0]
    low = []
    r.runner.hooks.append(lambda: low.append(r.world.data.qpos[j]))
    assert good(r, "press", name="coffee_button")["force_n"] < 7
    assert min(low) < -0.003 and abs(r.world.data.qpos[j]) < 0.001
    assert not r.do("press", name="remote")["ok"]


def test_wipes_only_a_free_and_reachable_area():
    r = home()
    assert "sponge" in r.do("wipe", x1=20, y1=-5, x2=30, y2=5)["msg"]
    good(r, "pick", name="sponge")
    assert "in the way" in r.do("wipe", x1=22, y1=-10, x2=34, y2=5)["msg"]
    assert "smaller" in r.do("wipe", x1=30, y1=-5, x2=48, y2=5)["msg"]
    r2 = home()
    for n in ("remote", "pill_box"):
        good(r2, "pick", name=n)
        good(r2, "place", on="tray")
    good(r2, "pick", name="sponge")
    x = good(r2, "wipe", x1=20, y1=-10, x2=32, y2=8)
    assert 1.5 < x["force_n"] < 5
    good(r2, "place", x=20, y=24)


def test_learned_button_is_found_again():
    r = home()
    a = r.arms["a1"]
    good(r, "press", name="coffee_button")
    # as if the person had guided the finger there
    from qarm import kin

    o = r.objects()["coffee_button"]
    R = kin.tool_rotation(165, np.arctan2(o.pos[1], o.pos[0]))
    q = r.plan.ik("a1", np.array([o.pos[0], o.pos[1], o.top]) - R[:, 2] * 0.009, R, a.q_ref)[0]
    keep, a.state.q = a.state.q, q
    good(r, "learn_button", name="espresso")
    a.state.q = keep
    good(r, "press", name="espresso")


def test_reminders_come_once_and_survive(tmp_path):
    t = [0.0]
    f = tmp_path / "r.json"
    a = Reminders(f, clock=lambda: t[0])
    a.add(5, "tea")
    a.add(60, "bread")
    t[0] = 301
    b = Reminders(f, clock=lambda: t[0])
    assert b.due() == ["tea"] and b.due() == [] and len(b.items) == 1


def test_spoon_leaves_and_returns_again_and_again():
    """Its stand once had a slot so narrow that a spoon hung a few mm off got stuck the second time."""
    from qarm.proofs import _bakery

    r, _ = _bakery(0, 0.0015, jitter=0.006)
    for _ in range(4):
        good(r, "pick", name="spoon")
        good(r, "move", x=30, y=12, z=34)
        good(r, "put_back")


def test_frees_the_spoon_after_a_stop_at_the_stand():
    r = bakery()
    good(r, "pick", name="spoon")
    a, h = r.arms["a1"], r.held["a1"]
    p, R = h["home"]
    out = h["exit"]
    r._line(a, p + out * [0.4, 0.4, 1.0], R, 0.3)  # half way out of the slot
    good(r, "put_back")
    r.runner.wait(0.5)
    good(r, "pick", name="spoon")
