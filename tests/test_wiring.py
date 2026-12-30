# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The power box on paper: STOP must win against everything. The first drawing of this project failed this test."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "hardware/cad"))
import wiring as W  # noqa: E402

OFF = {"L": False, "P": False}


def play(wires, relays, out, steps):
    """Does the arm have power after each (stop, start)?"""
    r, got = dict.fromkeys(relays, False), []
    for stop, start in steps:
        r, hot = W.settle(stop, start, r, wires)
        got.append(out in hot)
    return got


SEQUENCE = [(0, 0), (0, 1), (0, 0), (1, 0), (0, 0), (1, 1), (1, 0), (0, 0)]
WANTED = [False, True, True, False, False, False, False, False]  # off, START, stays on, STOP, stays off, START while STOP is in, ...


def test_start_and_stop():
    assert play(W.WIRES, "LP", 7, SEQUENCE) == WANTED


def test_a_single_relay_that_holds_itself_would_ignore_stop():
    old = [("supply +", "fuse a"), ("fuse b", "P 30"), ("fuse b", "STOP 1"), ("STOP 2", "START 1"), ("START 2", "P 86"), ("P 87", "P 86")]
    assert play(old, "P", "P 87", SEQUENCE) != WANTED, "the check cannot tell a good circuit from a bad one"


def test_buttons_never_carry_the_current_of_the_arm():
    for stop in (0, 1):
        for latch in (False, True):
            hot = W.live(stop, True, {"L": latch, "P": False})
            assert 6 not in hot and 7 not in hot


def test_power_cut_means_off():
    r, _ = W.settle(False, True, OFF)
    assert r == {"L": True, "P": True}
    dead = [w for w in W.WIRES if w[0] != "supply +"]
    r, _ = W.settle(False, False, r, dead)
    assert r == OFF
    assert W.settle(False, False, r)[0] == OFF, "must not start by itself when the power returns"


def test_plus_never_meets_minus():
    for stop in (0, 1):
        for start in (0, 1):
            for r in (OFF, {"L": True, "P": True}, {"L": True, "P": False}):
                hot = W.live(stop, start, r)
                assert not hot & {"supply -", 5, 8, "L 85", "P 85", "board DC-"}


def test_drawing_shows_every_wire_and_the_file_is_current():
    assert set(W.DRAWN) == {(a, b) for a, b, *_ in W.WIRES}
    assert (W.ROOT / "docs/wiring.svg").read_text() == W.svg(), "run: uv run python hardware/cad/wiring.py"
    ends = [n for a, b, *_ in W.WIRES for n in (a, b) if n in W.CONNECTORS]
    assert max(ends.count(n) for n in W.CONNECTORS) <= 5, "a lever connector takes five wires"
