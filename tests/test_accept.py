# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The acceptance test must pass a good arm and, more important, fail a bad one."""

import json

from qarm.accept import Acceptance, rehearsal, report


def run(prepare=lambda r, person: None, **kw):
    r, camera, cam, person = rehearsal(**kw)
    r.arms["a1"].scale = 0.6
    prepare(r, person)
    t = Acceptance(r, "a1", camera, cam, person, lambda *_: None, minutes=0.3)
    t.run()
    return t, {c.name: c for c in t.out}


def test_good_arm_passes(tmp_path):
    t, c = run()
    assert t.complete and all(x.ok for x in t.out), [x for x in t.out if not x.ok]
    assert report(t.out, t.complete, "a1", True, tmp_path / "r.md")
    assert json.loads((tmp_path / "r.json").read_text())["passed"] and "rehearsal" in (tmp_path / "r.md").read_text()


def test_uncalibrated_arm_fails(tmp_path):
    t, c = run(errors_deg=(0, 2.0, -2.0, 1.5, -2.0, 0))
    assert not c["position accuracy over the table"].ok
    assert not report(t.out, t.complete, "a1", True, tmp_path / "r.md")


def test_dead_stop_button_ends_the_test(tmp_path):
    def broken(r, person):
        person.stop_button = lambda wait_dead: wait_dead(1)

    t, c = run(broken)
    assert not c["STOP button cuts the power"].ok and not t.complete
    assert "stops when it touches the box" not in c, "no contact test with an arm that cannot be stopped"


def test_arm_that_feels_nothing_ends_the_test():
    def numb(r, person):
        r.arms["a1"].lim.collision = 0
        r.arms["a1"].lim.track_err = 9.0

    t, c = run(numb)
    assert not c["stops when it touches the box"].ok and not t.complete
    assert "weighing error" not in c
