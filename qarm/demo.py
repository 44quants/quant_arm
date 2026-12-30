# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Builds docs/demo.html: the 3D viewer, the build guide and recorded physics clips in one file.

    python -m qarm.demo        (opens from disk, needs no server and no network)
"""

from __future__ import annotations

import base64
import json
from pathlib import Path

import numpy as np

from . import mjcf, scenes
from .robot import sim_robot

HERE = Path(__file__).parent
FPS = 25

P = lambda n, **k: ("pick", dict(name=n, **k))  # noqa: E731
D = lambda **k: ("place", k)  # noqa: E731
CLIPS = [
    ("Bake bread", "bakery", [("", ("bread", dict(action="start", flour_g=450)))]),
    ("Coffee and crumbs", "home", [("Press the coffee machine button, gently: it stops at 4 N", ("press", dict(name="coffee_button"))), ("There are crumbs on the table. First, clear the area", P("remote")), ("", D(on="tray")),
                                  ("", P("pill_box")), ("", D(on="tray")), ("Then fetch the sponge", P("sponge")), ("Wiping, pressed down with about 3 N", ("wipe", dict(x1=20, y1=-13, x2=34, y2=9))),
                                  ("", D(x=20, y=23)), ("", ("home", {}))]),
    ("Tidy the desk", "workshop", [("Someone asks: put the red cube and the tomato in the tray, gently", P("red_cube")), ("Down until it touches, then let go", D(on="tray")),
                                  ("The tomato gets 6 N instead of 22 N", P("tomato", force=6.0)), ("", D(on="tray")), ("Done", ("home", {}))]),
    ("Handle a circuit board", "workshop", [("Gripped where the board overhangs its stand", P("sensor_board")), ("The person can take it: it lets go when they pull", ("give_demo", {})), ("", D(on="pcb_stand")), ("", ("home", {}))]),
    ("Water the plants", "plants", [("Soil sensors say that the driest plant comes first", ("water", dict(name="mint", ml=40))), ("", ("water", dict(name="chili", ml=30))), ("", ("home", {}))]),
    ("Build a tower", "cubes", [("Green stays, red goes on top", P("red_cube")), ("", D(on="green_cube")), ("Blue on red", P("blue_cube")), ("", D(on="red_cube")), ("", ("home", {}))]),
    ("Two arms, one beam", "duo", [("Both arms grip, lift and move in step", ("carry_together", dict(name="beam", x=27, y=0))), ("Now a handover: left picks up the marker", P("marker", arm="left")),
                                   ("The right arm takes it in mid-air", ("handover", dict(to="right"))), ("", D(on="right_tray")), ("", ("home", {}))]),
    ("Bump into it", "bump", [("A post is in the way that the camera did not see", ("move", dict(x=24, y=16, z=12))), ("The arm feels the contact and stops", ("move", dict(x=24, y=-16, z=12))), ("", ("wait", {}))]),
    ("Push it around", "push", [("Hand guiding: the motors carry only the arm's own weight", ("push", {})), ("It stays where you leave it", ("wait", {}))]),
]


def crumbs(track, props, n=160):
    """Decoration for the wiping clip: crumbs on the table and the frame in which the sponge picks up each one."""
    size = next(p.size for p in props if p.name == "sponge")
    rng = np.random.default_rng(4)
    v = np.array(track) / 1e4
    yaw = 2 * np.arctan2(v[:, 6], v[:, 3])
    low = v[:, 2] < size[2] + 0.004
    low[: int(np.argmax(~low))] = False  # not while it still waits at its place
    out = []
    while len(out) < n:
        x, y = rng.uniform(0.215, 0.325), rng.normal(-0.02, 0.05)
        if not -0.115 < y < 0.075 or any(abs(x - p.pos[0]) < 0.035 and abs(y - p.pos[1]) < 0.045 for p in props if p.name in ("remote", "pill_box")):
            continue
        dx, dy = x - v[:, 0], y - v[:, 1]
        u, w = np.cos(yaw) * dx + np.sin(yaw) * dy, np.cos(yaw) * dy - np.sin(yaw) * dx
        on = np.flatnonzero(low & (abs(u) < size[0]) & (abs(w) < size[1]))
        out.append([round(x, 4), round(y, 4), round(float(rng.uniform(0.0007, 0.0019)), 4), int(on[0]) if len(on) else 10**6])
    return out


def record(title, scene, steps):
    if scene in scenes.SCENES:
        mounts, props = scenes.SCENES[scene]()
    else:
        mounts, props = (mjcf.Mount("a1"),), [mjcf.Prop("post", "box", (0.28, 0, 0.15), (0.015, 0.015, 0.15), "0.95 0.45 0.1 1", fixed=True, mass=1)] if scene == "bump" else []
    r = sim_robot(mounts, props, visuals=False, fills=scenes.FILLS.get(scene, ()))
    if scene == "bakery":
        return record_bread(title, mounts, props, r)
    if scene == "bump":
        r.perceive = lambda: []
    w, tick, caps = r.world, [0], []
    tr = {**{n: [] for n in r.arms}, **{f"prop:{p.name}": [] for p in props}}

    def hook():
        tick[0] += 1
        if tick[0] % (100 // FPS):
            return
        for n in r.arms:
            b = w.backends[n]
            tr[n].append([*np.round(w.data.qpos[b.qadr] * 1e4).astype(int).tolist(), round(float(w.data.qpos[b.jadr].sum()) * 1e5)])
        for p in props:
            b = w.data.body(p.name)
            tr[f"prop:{p.name}"].append(np.round(np.concatenate([b.xpos, b.xquat]) * 1e4).astype(int).tolist())

    r.runner.hooks.append(hook)
    r.runner.wait(0.6)
    body = w.model.body("a1_tool").id if "a1" in r.arms else None
    for text, (skill, kw) in steps:
        if text:
            caps.append([round(tick[0] / 100, 2), text])
        if skill == "wait":
            r.runner.wait(1.5)
        elif skill == "give_demo":
            r.do("move", x=24, y=10, z=22)
            r.runner.wait(1.0)
        elif skill == "push":
            a = r.arms["a1"]
            a.float(True)
            for f in ((0, 9, 3), (0, 0, 0), (-3, -10, 5), (0, 0, 0), (6, 4, -8), (0, 0, 0)):
                w.data.xfrc_applied[body, :3] = f
                r.runner.wait(0.9)
            a.float(False)
        else:
            x = r.do(skill, **kw)
            if not x["ok"] and scene != "bump":
                raise RuntimeError(f"{title}: {x['msg']}")
            r.runner.wait(0.25)
    n = len(next(iter(tr.values())))
    crumb = crumbs(tr["prop:sponge"], props) if "prop:sponge" in tr else None
    for k, v in tr.items():  # things that never move need one frame only
        if k.startswith("prop:") and np.ptp(np.array(v), axis=0).max() < 3:
            tr[k] = v[:1]
    return dict(title=title, fps=FPS, n=n, captions=caps, tracks=tr, crumbs=crumb, arms=[dict(name=m.name, pos=list(m.pos), yaw=m.yaw) for m in mounts],
                props=[dict(name=p.name, label=p.label, kind=p.kind, size=list(map(float, p.size)), rgba=p.rgba) for p in props])


SAY = {"reaching for water": "Water first. The scale under the bowl tells the arm when to stop", "reaching for salt_yeast": "Salt and yeast, measured by you beforehand",
       "reaching for flour": "Flour: it tilts, shakes and creeps up to the gram", "reaching for spoon": "The handle has grooves, so the spoon cannot pivot in the fingers",
       "stirring": "Stirring at constant force: stiffer dough, slower spoon", "reaching for lid": "Covered. Now yeast works for 12 hours, and the arm reminds you"}


def record_bread(title, mounts, props, r):
    """The whole mixing sequence, 4 to 10 times faster than real."""
    import gzip
    import tempfile

    from .bake import Baker

    w, gr = r.world, r.world.grains
    gr.stiff = 4.5
    r.baker = Baker(r, path=Path(tempfile.mkdtemp()) / "bread.json", clock=lambda: w.t, notify=lambda m: None)
    tr = {**{n: [] for n in r.arms}, **{f"prop:{p.name}": [] for p in props}}
    X, W, caps, st = [], [], [], dict(next=0.0, gap=0.24)

    def event(m):
        t = m.split(": ", 1)[-1].split(",")[0]
        st["gap"] = 0.14 if t.startswith("pouring") else 0.40 if t.startswith("stirring") else 0.24
        say = SAY.get(t)
        if t == "reaching for water" and len(caps) > 2:
            say = "More flour slid in than planned, so the arm adds water to match"
        if say and (not caps or caps[-1][1] != say):
            caps.append([round(len(X) / FPS, 2), say])

    def hook():
        if w.t < st["next"]:
            return
        st["next"] = w.t + st["gap"]
        for n in r.arms:
            b = w.backends[n]
            tr[n].append([*np.round(w.data.qpos[b.qadr] * 1e4).astype(int).tolist(), round(float(w.data.qpos[b.jadr].sum()) * 1e5)])
        for p in props:
            b = w.data.body(p.name)
            tr[f"prop:{p.name}"].append(np.round(np.concatenate([b.xpos, b.xquat]) * 1e4).astype(int).tolist())
        X.append(np.round(gr.x * 4000).astype("<i2"))
        W.append((gr.wet * 255).astype("u1"))

    r.on_event = event
    r.runner.hooks.append(hook)
    r.runner.wait(1.0)
    x = r.do("bread", action="start", flour_g=450)
    if not x["ok"]:
        raise RuntimeError(x["msg"])
    r.runner.wait(4)
    for k, v in tr.items():
        if k.startswith("prop:") and np.ptp(np.array(v), axis=0).max() < 3:
            tr[k] = v[:1]
    X, W = np.array(X), np.array(W)
    still = np.abs(np.diff(X, axis=0)).max(axis=2) <= 1  # drop jitter below a quarter of a millimetre
    for i in range(1, len(X)):
        X[i][still[i - 1]] = X[i - 1][still[i - 1]]
    every = 2
    a, b = X[::every].copy(), W[::every].copy()
    a[1:] -= X[::every][:-1]
    b[1:] -= W[::every][:-1]
    beads = dict(r=gr.r.round(5).tolist(), kind=gr.kind.tolist(), every=every, frames=len(a), pack=base64.b64encode(gzip.compress(a.tobytes() + b.tobytes(), 9)).decode())
    return dict(title=title, fps=FPS, n=len(X), captions=caps, tracks=tr, beads=beads, arms=[dict(name=m.name, pos=list(m.pos), yaw=m.yaw) for m in mounts],
                props=[dict(name=p.name, label=p.label, kind=p.kind, size=list(map(float, p.size)), rgba=p.rgba) for p in props])


def _record(i):
    return record(*CLIPS[i])


def all_clips():
    from .proofs import _pool  # one process per clip

    return _pool(_record, range(len(CLIPS)))


def build(out=Path("docs/demo.html"), clips=None):
    clips = clips or all_clips()
    for c in clips:
        print(f"{c['title']}: {c['n'] / FPS:.0f} s")
    data = dict(pack=base64.b64encode((HERE / "assets/arm.pack").read_bytes()).decode(), steps=json.loads((HERE / "assets/steps.json").read_text()), leads=json.loads((HERE / "assets/cables.json").read_text()), clips=clips)
    js = lambda s: "data:text/javascript;base64," + base64.b64encode(s.encode()).decode()  # noqa: E731
    v = HERE / "web/vendor"
    mods = {"three-core": (v / "three.core.js").read_text(), "three": (v / "three.module.js").read_text().replace('"./three.core.js"', '"three-core"')}
    app = (HERE / "web/app.js").read_text()
    for m in ("OrbitControls", "TransformControls", "RoomEnvironment"):
        mods[m] = (v / f"{m}.js").read_text()
        app = app.replace(f'"./vendor/{m}.js"', f'"{m}"')
    html = (HERE / "web/index.html").read_text()
    html = html.replace('<script type="importmap">{"imports":{"three":"./vendor/three.module.js"}}</script>', '<script type="importmap">' + json.dumps(dict(imports={k: js(s) for k, s in mods.items()})) + "</script>")
    html = html.replace('<link rel="stylesheet" href="style.css">', "<style>" + (HERE / "web/style.css").read_text() + "</style>")
    html = html.replace('<script type="module" src="app.js"></script>',
                        "<script>globalThis.QARM_DEMO=" + json.dumps(data, separators=(",", ":")).replace("</", "<\\/") + "</script>\n<script type=\"module\">" + app.replace("</script", "<\\/script") + "</script>")
    assert "src=\"app.js\"" not in html and 'href="style.css"' not in html
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html)
    print(f"{out}: {out.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    import sys

    if "--clips" in sys.argv:  # raw tracks for hardware/cad/render.py
        Path(sys.argv[-1]).write_text(json.dumps(all_clips()))
    elif "--guide" in sys.argv:  # only the parts and the building steps are new, keep the recorded clips
        old = Path("docs/demo.html").read_text().split("globalThis.QARM_DEMO=", 1)[1]
        build(clips=json.JSONDecoder().raw_decode(old)[0]["clips"])
    else:
        build()
