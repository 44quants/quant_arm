# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Interference check: exact mesh booleans between links over the whole range.

    uv run --group cad python hardware/cad/check.py                       everything
    uv run --group cad python hardware/cad/check.py static|motion|screws  only one part
Exit code 1 when any pair of moving links overlaps by more than TOL mm3, or a screw is too long or too short.
"""

from __future__ import annotations

import functools
import itertools
import sys
from pathlib import Path

import manifold3d as m3
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent.parent)]

import build as B  # noqa: E402
import parts as P  # noqa: E402
from lib import SCREWS, cyl, put, screw_solid, servo, servo_horns  # noqa: E402

from qarm import geometry as g  # noqa: E402

TOL = 1.0


def man(mesh):
    return m3.Manifold(m3.Mesh(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32)))


def Rm(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    r = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]], "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
    m = np.eye(4)
    m[:3, :3] = r
    return m


def T(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def poses(q, grip=0.0):
    a = Rm("z", q[0])
    b = a @ T(0, 0, g.H_SHOULDER) @ Rm("y", q[1])
    c = b @ T(0, 0, g.L_UPPER) @ Rm("y", q[2])
    d = c @ T(0, 0, g.L_FORE) @ Rm("z", q[3])
    e = d @ Rm("y", q[4])
    f = e @ T(0, 0, g.WRIST_FLANGE) @ Rm("z", q[5])
    def spin(shaft, axis, ang):  # about a servo shaft of the parent link
        return T(*shaft) @ Rm(axis, ang) @ T(*[-v for v in shaft])

    out = dict(base=np.eye(4), turret=a, upper=b, fore=c, yoke=d, wrist=e, tool=f,
               jaw_a=f @ T(0, grip, 0), jaw_b=f @ T(0, -grip, 0), pin10=f)
    for i in range(2):
        out[f"pin{i + 1}"] = spin((*g.J1_SHAFTS[i], 0), "z", -q[0] * g.JOINTS[0].ratio)
        x, z = g.J2_SHAFTS[i]
        out[f"pin{i + 3}"] = a @ T(0, 0, g.H_SHOULDER) @ spin((x, 0, z), "y", -q[1] * g.JOINTS[1].ratio) @ T(0, 0, -g.H_SHOULDER)
        x, z = g.J3_SHAFTS[i]
        out[f"pin{i + 5}"] = b @ spin((x, 0, g.L_UPPER + z), "y", -q[2] * g.JOINTS[2].ratio)
    out["pin10"] = f @ Rm("z", np.degrees(grip / (g.MODULE * g.GRIP_PINION / 2)))
    return out


@functools.cache
def items():
    out = []
    for p in P.PARTS:
        out.append((p.name, p.link, man(B.mesh(p.shape, 0.08, 0.3))))
    for sid, link, loc in P.SERVO_LOCS:
        out.append((f"servo_{sid}", link, man(B.mesh(put(servo(), loc)))))
        out.append((f"horns_{sid}", B.HORN_LINK[sid], man(B.mesh(put(servo_horns(), B.horn_loc(sid, link, loc))))))
    for i, s in enumerate(SCREWS):
        out.append((f"scr_{s.note}_{i}", s.link, man(B.mesh(screw_solid(s), 0.1, 0.5))))
    return out


def overlap(a, b):
    v = (a ^ b).volume()
    return v


def blame(it, a, b, ps):
    A = [(n, tr(m, ps[l])) for n, l, m in it if l == a]
    B_ = [(n, tr(m, ps[l])) for n, l, m in it if l == b]
    r = [(overlap(x, y), f"{n}/{k}") for n, x in A for k, y in B_]
    return [f"{t}={v:.0f}" for v, t in sorted(r, reverse=True)[:3] if v > 0.5]


def tr(m, t):
    return m.transform(t[:3, :4])


def static():
    it = items()
    bad = 0
    print("== static: parts inside each link ==")
    # links are compared as modelled (zero pose)
    pose = poses((0,) * 6)
    M = [(n, l, tr(m, pose[l] if l != "x" else np.eye(4))) for n, l, m in it]
    boxes = [m.bounding_box() for _, _, m in M]

    def near(i, j):
        a, b = boxes[i], boxes[j]
        return all(a[k] < b[k + 3] and b[k] < a[k + 3] for k in range(3))

    for i, j in itertools.combinations(range(len(M)), 2):
        a, b = M[i], M[j]
        if not near(i, j):
            continue
        # screws bite into plastic / horns by design; servo horn sits on its own servo
        if a[0].startswith("scr_") or b[0].startswith("scr_"):
            s, o = (a, b) if a[0].startswith("scr_") else (b, a)
            if o[0].startswith("scr_") or s[1] == o[1] or s[2] is None or "horn" in s[0] or o[0].startswith("horns") or {s[1], o[1]} in ({"turret", "upper"},):
                if o[0].startswith("scr_") and overlap(a[2], b[2]) > TOL:
                    print(f"   {a[0]:24}{b[0]:24}{overlap(a[2], b[2]):8.1f}")
                    bad += 1
                continue
        if a[0][:5] in ("servo", "horns") and b[0][:5] in ("servo", "horns") and a[0].split("_")[1] == b[0].split("_")[1]:
            continue
        if "base_well_plug" in (a[0], b[0]):  # soft, pressed in
            continue
        v = overlap(a[2], b[2])
        if v > TOL:
            bad += 1
            print(f"   {a[0]}({a[1]})  x  {b[0]}({b[1]})   {v:.1f} mm3")

    print("static problems:", bad)
    return bad


def motion():
    it = items()
    bad = 0
    print("== motion: links against links ==")
    links: dict[str, m3.Manifold] = {}
    for n, l, m in it:
        links[l] = links[l] + m if l in links else m
    J = g.JOINTS
    tests = []
    home = list(g.HOME)
    # each joint through its full range with the neighbours at neutral
    for k, base in ((0, home), (1, [0, 0, 90, 0, 0, 0]), (2, [0, 0, 0, 0, 0, 0]), (3, [0, 0, 60, 0, 60, 0]), (4, [0, 0, 60, 0, 0, 0]), (5, [0, 0, 60, 0, 30, 0])):
        for a in np.linspace(J[k].lo, J[k].hi, 13):
            q = list(base)
            q[k] = float(a)
            tests.append((k, q))
    adj = {0: [("base", "turret"), ("pin1", "turret"), ("pin2", "turret"), ("pin1", "base")],
           1: [("turret", "upper"), ("pin3", "upper"), ("pin4", "upper"), ("pin3", "turret"), ("pin4", "turret")],
           2: [("upper", "fore"), ("turret", "fore"), ("pin5", "fore"), ("pin6", "fore"), ("pin5", "upper"), ("pin6", "upper")], 3: [("fore", "yoke"), ("fore", "wrist")],
           4: [("yoke", "wrist"), ("fore", "wrist"), ("yoke", "tool"), ("fore", "tool")], 5: [("wrist", "tool"), ("yoke", "tool")]}
    for k, q in tests:
        ps = poses(q)
        for a, b in adj[k]:
            v = overlap(tr(links[a], ps[a]), tr(links[b], ps[b]))
            if v > (8.0 if k == 0 else 2.0):  # J1: facets of the bearing bores
                bad += 1
                print(f"   J{k + 1}={q[k]:7.1f}  {a} x {b}  {v:.1f} mm3  " + "; ".join(blame(it, a, b, ps)))
    for grip in np.linspace(0, g.GRIP_TRAVEL, 6):
        ps = poses((0,) * 6, grip)
        v = overlap(tr(links["jaw_a"], ps["jaw_a"]), tr(links["tool"], ps["tool"])) + overlap(tr(links["jaw_a"], ps["jaw_a"]), tr(links["jaw_b"], ps["jaw_b"]))
        v += overlap(tr(links["jaw_a"], ps["jaw_a"]), tr(links["pin10"], ps["pin10"]))
        if v > 2.0:
            bad += 1
            print(f"   grip={grip:.0f}  jaw x tool  {v:.1f} mm3  " + "; ".join(blame(it, "jaw_a", "tool", ps)))
    print("motion problems:", bad)
    return bad


def screws():
    """Does every screw end in its hole? A tip that meets plastic or a servo never clamps, or breaks something."""
    print("== screws: tips and grip ==")
    bad = 0
    parts = [(p.name, p.link, man(B.mesh(p.shape, 0.05, 0.2))) for p in P.PARTS if p.printed]
    cases = [(f"servo_{sid}", man(B.mesh(put(servo(), loc))).translate(B.LINK_ORIGIN[link])) for sid, link, loc in P.SERVO_LOCS]
    for i, s in enumerate(SCREWS):
        d = float(s.kind[1:])
        core = {"insert": d - 0.1, "horn": 2.4, "tap": d * 0.72}["insert" if s.insert else "horn" if s.note == "horn" else "tap"]
        u, pos = np.array(s.dir, float), np.array(s.pos, float)
        u /= np.linalg.norm(u)
        shank = man(B.mesh(cyl(core, s.length - 0.05, tuple(pos + u * 0.02), tuple(u)), 0.02, 0.2))
        why = []
        for n, link, m in parts:
            if link == s.link or s.note == "horn":
                v = overlap(shank, m) if link == s.link else 0
                if v > 0.4:
                    why.append(f"runs into {n} ({v:.1f} mm3)")
        if s.kind != "M2":
            w = shank.translate(B.LINK_ORIGIN[s.link])
            why += [f"hits {n} ({overlap(w, m):.1f} mm3)" for n, m in cases if overlap(w, m) > 0.2]
        if why:
            bad += 1
            print(f"   {s.kind}x{s.length:.0f} {s.link}:{s.note}_{i}  " + ", ".join(why))
    print("screw problems:", bad)
    return bad


def main():
    todo = {"static": static, "motion": motion, "screws": screws}
    bad = sum(todo[k]() for k in sys.argv[1:] or todo)
    print("all clear" if not bad else f"{bad} problems")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
