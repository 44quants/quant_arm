# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Overnight bread: the arm weighs, pours, stirs and covers; the person shapes the loaf and works the oven.

The state lives in a file, so a rise of twelve hours survives a restart. Nothing moves by itself: when a
waiting time is over the arm says so, and goes on when the person says "next".
"""

from __future__ import annotations

import json
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

from .config import DATA
from .result import fail, ok

WATER = 0.70  # g per g of flour
SALT, YEAST = 0.020, 0.003  # baker's proportions for the cup that the person fills
STAGES = ("mix", "fold", "shape", "oven", "uncover", "done")


@dataclass
class Baker:
    """One loaf at a time. `robot` needs the bakery tools and a scale."""

    robot: object
    path: Path = field(default_factory=lambda: DATA / "bread.json")
    clock: Callable[[], float] = time.time
    notify: Callable[[str], None] | None = None

    def __post_init__(self):
        self.s = json.loads(self.path.read_text()) if self.path.exists() else {}

    # ---- entry point for the model, the app and the command line -----------------------------
    def __call__(self, action: str = "status", flour_g: float = 400, room_c: float = 21):
        f = dict(start=self.start, next=self.next, status=self.status, cancel=self.cancel).get(action)
        if not f:
            return fail("action must be start, next, status or cancel")
        return f(flour_g, room_c) if action == "start" else f()

    def start(self, flour_g=400, room_c=21):
        if self.s.get("stage") not in (None, "done"):
            return fail(f"a loaf is already on its way: {self.text()}. Use cancel first")
        if not 250 <= flour_g <= 450:
            return fail("flour_g must be 250 to 450: a fuller flour jar is too heavy for my wrist")
        why = self._ready()
        if why:
            return fail(why)
        self.s = dict(stage="mix", step=0, flour=float(flour_g), water=round(flour_g * WATER), room=float(room_c), started=self.clock(), empty=self._grams(), log=[])
        self._save()
        return self._mix()

    def next(self):
        st = self.s.get("stage")
        if st in (None, "done"):
            return fail("no bread is in progress; use start")
        early = 4 * 3600 if st == "shape" else 60  # the person may judge the rise by eye
        if self.s.get("ready_at", 0) > self.clock() + early:
            return fail(f"too early: {self.text()}")
        return dict(mix=self._mix, fold=self._fold, shape=self._shaped, oven=self._in_oven, uncover=self._uncovered)[st]()

    def cancel(self):
        self.s = {}
        self.path.unlink(missing_ok=True)
        return ok("bread cancelled; the bowl stays as it is")

    def status(self):
        return ok(self.text(), stage=self.s.get("stage", "none"), minutes_left=max(0, round((self.s.get("ready_at", 0) - self.clock()) / 60)) if self.s else 0)

    def text(self) -> str:
        if not self.s:
            return "no bread in progress"
        left = (self.s.get("ready_at", 0) - self.clock()) / 60
        t = self.s.get("todo", "")
        if left > 1:
            t += f" in {left / 60:.1f} hours" if left > 90 else f" in {left:.0f} minutes"
        return t

    # ---- arm work ----------------------------------------------------------------------------------
    def _mix(self):
        """Water first, half the flour, stir, the rest, stir: the spoon never meets a dry lump."""
        s = self.s
        half = s["flour"] * 0.55
        plan = [("water", lambda: self._add("water", s["water"], 0)),
                ("salt and yeast", lambda: self._empty("salt_yeast")),
                ("first flour", lambda: self._add("flour", half, 1)),
                ("first stir", lambda: self._stir(9)),
                ("rest of the flour", lambda: self._add("flour", s["flour"] - half, 2)),
                ("water correction", self._trim),
                ("stir", lambda: self._stir(30)),
                ("cover", self._cover)]
        while s["step"] < len(plan):
            name, act = plan[s["step"]]
            r = act()
            s["log"].append([round(self.clock() - s["started"]), name, r["msg"]])
            if not r["ok"]:
                s["todo"] = f"waiting for help at '{name}': {r['msg']}"
                self._save()
                return fail(f"{s['todo']}. Fix it, then say next", stage="mix")
            s["step"] += 1
            self._save()
        self.robot.do("home")
        self._wait("fold", 30, "stir the dough once more")
        return ok(f"dough is mixed and covered: {s['in']['flour']:.0f} g flour, {s['in']['water']:.0f} g water. I will remind you in 30 minutes for one more stir", log=[x[1:] for x in s["log"]])

    def _fold(self):
        do = self.robot.do
        for name, kw in (("pick", dict(name="lid")), ("put_back", {})):
            r = do(name, **kw)
            if not r["ok"]:
                return r
        r = self._stir(8)
        stiff = not r["ok"] and "too stiff" in r["msg"]  # it is mixed already, so this is no reason to stop
        if not r["ok"] and not stiff:
            return r
        r = self._cover()
        if not r["ok"]:
            return r
        do("home")
        hours = min(18.0, max(7.0, 12.0 * 2 ** ((21 - self.s["room"]) / 8)))  # yeast doubles its pace every 8 degrees or so
        self._wait("shape", hours * 60, "tip the dough out, shape it, let it rest 40 minutes and heat the oven with the pot to 230 C")
        return ok(("the dough was too firm for a second stir, fold it by hand if you like; it is covered. " if stiff else "stirred again and covered. ") + f"Now it rises for about {hours:.0f} hours at {self.s['room']:.0f} C")

    # ---- the person's part: the arm only keeps the time --------------------------------------------------
    def _shaped(self):
        self._wait("oven", 40, "put the loaf into the hot pot, lid on, into the oven at 230 C (you, not the arm)")
        return ok("resting for 40 minutes; heat the oven and the pot to 230 C now")

    def _in_oven(self):
        self._wait("uncover", 30, "take the pot lid off, bake on at 220 C")
        return ok("baking with the lid on, 30 minutes")

    def _uncovered(self):
        self._wait("done", 15, "take the bread out: it is done at 93 to 96 C inside. Cool it for an hour")
        return ok("15 more minutes without the lid")

    # ---- helpers ------------------------------------------------------------------------------------------------
    def tick(self) -> str | None:
        """Call now and then: announces a waiting time that is over, once."""
        s = self.s
        if s and s.get("ready_at") and not s.get("told") and self.clock() >= s["ready_at"]:
            s["told"] = True
            self._save()
            msg = f"Bread: {s['todo']}."
            (self.notify or desktop)(msg)
            return msg
        return None

    def _wait(self, stage, minutes, todo):
        self.s.update(stage=stage, ready_at=self.clock() + minutes * 60, todo=todo, told=False)
        self._save()

    def _save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        t = self.path.with_suffix(".tmp")
        t.write_text(json.dumps(self.s))
        t.replace(self.path)

    def _grams(self) -> float:
        r = self.robot
        r.runner.wait(0.5)
        xs = []
        for _ in range(5):
            r.runner.wait(0.1)
            xs.append(r.scale())
        return sum(xs) / len(xs)

    def _ready(self) -> str | None:
        r = self.robot
        if r.scale is None:
            return "no scale is connected; bread needs the scale under the bowl"
        have = r.objects()
        miss = [n for n in ("bowl", "flour", "water", "salt_yeast", "spoon", "lid") if n not in have]
        if miss:
            return f"missing on the table: {', '.join(miss)}"
        if r.held:
            return "the gripper is not empty"
        return None

    def _add(self, jar, grams, key):
        """Adds up to the target even after a refill, because the scale remembers what is already in."""
        s = self.s
        goal = s.setdefault("goals", {}).setdefault(str(key), self._grams() + grams)
        if goal - self._grams() < 4:
            return ok(f"{jar} is in")
        r = self._hold(jar)
        if not r["ok"]:
            return r
        before = self._grams()
        for _ in range(2):
            r = self.robot.do("pour", grams=max(goal - self._grams(), 2))
            if not r["ok"] or goal - self._grams() < max(4, 0.015 * grams):
                break
        s.setdefault("in", {})[jar] = s.get("in", {}).get(jar, 0) + self._grams() - before
        b = self.robot.do("put_back")
        return r if not r["ok"] else b if not b["ok"] else r

    def _trim(self):
        """A nearly empty jar can drop its last flour at once. The scale knows, so water follows the real amount."""
        got = self.s.get("in", {})
        more = got.get("flour", 0) * WATER - got.get("water", 0)
        if more < 0.04 * self.s["flour"]:  # 66 instead of 70 % water: nobody notices, and small pours are the least exact
            return ok("flour and water match")
        r = self._add("water", more, 3)
        if not r["ok"] and not self.robot.held:
            return ok(f"dough is {more:.0f} g of water short, a little firm but fine")
        return ok(f"{more:.0f} g more water, because more flour went in") if r["ok"] else r

    def _empty(self, jar):
        r = self._hold(jar)
        if not r["ok"]:
            return r
        r = self.robot.do("pour")
        b = self.robot.do("put_back")
        if r["ok"] and r.get("grams", 9) < 3:
            return fail("the salt and yeast cup was empty")
        return r if not r["ok"] else b

    def _hold(self, name):
        h = next(iter(self.robot.held.values()), None)
        if h and h["name"] == name:
            return ok("holding it")
        if h:
            r = self.robot.do("put_back")
            if not r["ok"]:
                return r
        return self.robot.do("pick", name=name)

    def _stir(self, turns):
        r = self._hold("spoon")
        if not r["ok"]:
            return r
        # after help it goes on with the turns that are missing; dough also gets softer while it rests
        left = self.s.get("turns", {}).get(str(turns), turns)
        r = self.robot.do("stir", turns=left)
        if not r["ok"] and r.get("turns"):
            left -= r["turns"]
            self.s.setdefault("turns", {})[str(turns)] = max(left, 3)
            if left < 0.25 * turns:
                r = ok("stirred well enough, it got too stiff for the last turns")
        if self.robot.held:
            b = self.robot.do("put_back")
            if r["ok"] and not b["ok"]:
                return b
        return r

    def _cover(self):
        r = self._hold("lid")
        return self.robot.do("place", on="bowl") if r["ok"] else r


def desktop(msg: str):
    """Desktop notification; harmless when there is no desktop."""
    try:
        subprocess.run(["notify-send", "-u", "critical", "-a", "QuantArm", "QuantArm", msg], timeout=5, check=False)
    except (OSError, subprocess.TimeoutExpired):
        pass
