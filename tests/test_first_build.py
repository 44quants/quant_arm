# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Things that would spoil the first build: parts that do not fit, wrong numbers in the guide, unclear help."""

import json
import re
import sys
from pathlib import Path

import numpy as np
import pytest

from qarm import calibrate as C
from qarm import geometry as g
from qarm import vision as V
from qarm.hardware import CHAINS, SERVOS, chain_hint

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "hardware/cad"))
import cables  # noqa: E402
from steps import STEPS  # noqa: E402


def test_insert_holes_are_between_tip_and_body_of_the_insert():
    for k, d in g.INSERT_HOLE.items():
        lo, hi = g.INSERT_SIZE[k]
        assert lo < d < hi, "smaller: the insert will not start; larger: it will not hold"


def test_all_insert_holes_come_from_geometry():
    for f in (ROOT / "hardware/cad").glob("*.py"):
        for n, line in enumerate(f.read_text().splitlines(), 1):
            assert not re.search(r"cyl\((4\.1|4\.0|5\.2|5\.6),", line), f"{f.name}:{n} has its own insert hole"


def test_every_lead_is_long_enough_and_follows_the_chains():
    rows = json.loads((ROOT / "qarm/assets/cables.json").read_text())
    assert len(rows) == 10
    for r in rows:
        assert r["need"] < r["cable"], r
        assert r["gap"] >= 5.0, "a plug does not pass here"
    assert {(r["a"], r["b"]) for r in rows} == {(a, b) for ids in CHAINS.values() for a, b in zip((cables.BOARD, *ids), ids)}
    assert sorted(i for ids in CHAINS.values() for i in ids) == sorted(SERVOS)


def test_step_count_and_pictures():
    n = len(STEPS)
    for f in ("README.md", "docs/05-assembly.md"):
        for m in re.findall(r"(\d+) steps", (ROOT / f).read_text()):
            assert int(m) == n, f"{f} says {m} steps, there are {n}"
    for i, s in enumerate(STEPS, 1):
        assert s["text"], f"step {i} has no text"
        assert (ROOT / f"docs/img/steps/{i:02d}.jpg").exists()


def test_screws_in_the_text_match_the_model():
    """A wrong length can break a servo, so the words must agree with the CAD."""
    built = json.loads((ROOT / "qarm/assets/steps.json").read_text())
    for i, s in enumerate(built, 1):
        named = {f"M{a}x{b}" for a, b in re.findall(r"M(\d)x(\d+)", s["text"])}
        assert named <= set(s["fasteners"]), f"step {i} mentions {named - set(s['fasteners'])}"
        assert set(s["fasteners"]) <= named, f"step {i} does not mention {set(s['fasteners']) - named}"


@pytest.mark.parametrize("silent, asked, words", [
    ([3, 4], range(1, 11), "from servo 2 to servo 3"),
    ([1, 2, 3, 4], range(1, 11), "lead A, from the adapter"),
    ([7], range(1, 11), "setup-servo 7"),
    ([1, 2], [1, 2], "START"),
])
def test_doctor_says_where_to_look(silent, asked, words):
    assert words in " ".join(chain_hint(silent, list(asked)))
    assert chain_hint([], list(asked)) == []


def test_camera_board_may_sit_either_way_round():
    cam, e = V.CamModel(), np.radians([0, 0.8, -0.6, 0.5, -0.7, 0.4])
    pts = V.board().getChessboardCorners().astype(float)
    pts = pts - pts.mean(0) + [0.27, 0, 0]
    straight, rng = [], np.random.default_rng(1)
    for q in V.calib_poses():
        uv = cam.project(pts, cam.world(*C.kin.fk(q - e)))
        straight.append((q, np.arange(len(pts)), uv + rng.normal(0, 0.1, uv.shape)))
    turned = [(q, i, np.array([cam.w - 1, cam.h - 1]) - uv) for q, i, uv in straight]
    for frames, want in ((straight, False), (turned, True)):
        dq, _, rms, flip = V.calibrate_any_way_up(frames, cam)
        assert flip is want and rms < 1.0
        assert np.degrees(np.abs(dq - e))[:5].max() < 0.05
        assert np.degrees(abs(dq[5] - e[5])) < 0.5  # J6 and a twisted camera look almost the same


def test_camera_settings_survive_loading():
    d = V.CamModel().dump() | {"focus": 120, "flip": True}
    assert V.CamModel.load(d).f == V.CamModel().f
    assert V.CamModel.load({"focus": 120}).w == V.CamModel().w


def test_top_speed_protects_a_small_supply():
    from qarm.robot import sim_robot

    took = []
    for top in (1.0, 0.5):
        r = sim_robot(visuals=False)
        r.arms["a1"].top_speed = top
        r.arms["a1"].scale = 1.0  # the slider in the browser cannot go above it
        t = r.world.t
        assert r.do("move", x=24, y=16, z=14)["ok"]
        took.append(r.world.t - t)
    assert took[1] > 1.6 * took[0]


def test_five_amperes_are_enough_at_the_recommended_speed():
    rows = {r["speed"]: r for r in json.loads((ROOT / "docs/data/proofs.json").read_text())["supply"]["rows"]}
    assert "max_speed = 0.6" in (ROOT / "docs/12-wiring.md").read_text()
    assert rows[0.6]["peak"] < 4.0 and rows[0.6]["ok"] == rows[0.6]["n"]


def test_inserts_fit_into_the_bought_set():
    t = json.loads((ROOT / "qarm/assets/arm.json").read_text())["insert_table"]
    need = {k: sum(e["holes"] for e in t if (e["kind"], e["length"]) == k) for k in (("M3", 5), ("M3", 6), ("M4", 8))}
    assert need["M3", 5] + 4 <= 50 and need["M3", 6] <= 40 and need["M4", 8] <= 20  # + 4 in the power box
    assert all(e["grip"] >= 3.5 for e in t), "too little thread in the brass"


def test_doctor_checks_an_arm_that_is_half_built(monkeypatch):
    """The guide asks for `qarm doctor --servos 1-4` when only four servos are connected."""
    from typer.testing import CliRunner

    from qarm import cli
    from qarm.hardware import setup_servo
    from qarm.robot import sim_robot

    r = sim_robot(emulate=True, visuals=False)
    bus = r.arms["a1"].b.bus
    for s in SERVOS:
        setup_servo(bus, s)
    here = {1, 2, 3, 4}
    ping = bus.ping
    monkeypatch.setattr(bus, "ping", lambda s: s in here and ping(s))
    monkeypatch.setattr(cli, "_bus", lambda port: bus)

    def doctor(*a):
        x = CliRunner().invoke(cli.app, ["doctor", *a])
        return x.exit_code, " ".join(x.output.split())

    assert doctor("--servos", "1-4")[0] == 0
    code, text = doctor()
    assert code == 1 and "lead B, from the adapter to servo 5" in text
    here.discard(3), here.discard(4)
    code, text = doctor("--servos", "1-4")
    assert code == 1 and "from servo 2 to servo 3" in text
    assert doctor("--servos", "one")[0] == 2


def test_shopping_list_has_the_long_leads_beside_the_servos():
    """The first list forgot them. Ordered alone, 3 USD of cables cost 40 USD of delivery."""
    import csv
    import json
    import re
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    rows = list(csv.DictReader((root / "docs/shopping-list.csv").open()))
    parts = [r["part"] for r in rows]
    servos = next(i for i, p in enumerate(parts) if "ST3215" in p)
    leads = next(i for i, p in enumerate(parts) if "5264" in p)
    assert leads - servos <= 2
    have = {int(cm) * 10: int(n) for n, cm in re.findall(r"(\d+) × (\d+) cm", parts[leads])}
    cables = [c["cable"] for c in json.loads((root / "qarm/assets/cables.json").read_text())]
    for mm in {c for c in cables if c > 150}:
        assert have.get(mm, 0) >= cables.count(mm), f"{mm} mm"
    text = (root / "docs/03-shopping-list.md").read_text()
    assert text.index("## Before you order") < text.index("## Botland, one arm")


def test_guide_checks_bought_leads_before_the_first_servo_goes_in():
    """A bought lead with swapped wires can destroy a servo. The lengths in the text must match the cable routes."""
    import json
    import math
    import re
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    text = (root / "docs/05-assembly.md").read_text()
    check = text.index("Check every bought lead before it touches a servo")
    assert check < text.index("Plug first, then lower the servo") < text.index("## Step 1.")
    short, long = map(int, re.search(r"three leads of at least (\d+) cm and two of at least (\d+) cm", text).groups())
    cables = json.loads((root / "qarm/assets/cables.json").read_text())
    assert short == max(math.ceil(c["need"] / 10) for c in cables if c["cable"] == 300)
    assert long == max(math.ceil(c["need"] / 10) for c in cables if c["cable"] == 900)
    assert sum(c["cable"] == 300 for c in cables) == 3 and sum(c["cable"] == 900 for c in cables) == 2


def test_guide_warns_about_the_gears_before_they_go_in():
    from pathlib import Path

    docs = Path(__file__).resolve().parents[1] / "docs"
    text = (docs / "05-assembly.md").read_text()
    warning = text[text.index("### F. Look after the gears"):text.index("## Step 1.")]
    for word in ("Hard knocks", "silicone or PTFE grease", "Dirt", "spare `pinion_20`"):
        assert word in warning
    assert "After the first week" in text and "After the first week" in (docs / "11-maintenance.md").read_text()
