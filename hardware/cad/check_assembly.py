# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Can it be built?  Checks every insertion path and every screwdriver approach.

    uv run --group cad python hardware/cad/check_assembly.py

Uses the assembly order in steps.py and the geometry of the last build. A part
may touch its neighbours only when seated; a screw needs a free cylinder for
the tool behind its head at the moment it is driven.
"""

from __future__ import annotations

import gzip
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path[:0] = [str(HERE), str(ROOT)]
from steps import JOIN_PATH, STEPS  # noqa: E402

TOOL = {"M2": (4.0, 60.0), "M3": (3.6, 60.0), "M4": (4.6, 70.0)}  # driver shaft diameter, free length behind the head
HEAD_H = {"M2": 1.7, "M3": 3.0, "M4": 4.0}


def load(path=ROOT / "qarm/assets/arm.pack"):
    raw = gzip.decompress(path.read_bytes())
    n = int.from_bytes(raw[:4], "little")
    head = json.loads(raw[4 : 4 + n])
    b = raw[4 + n :]
    out = {}
    for it in head["items"]:
        a = it["at"]
        v = np.frombuffer(b, "<u2", it["nv"] * 3, a).reshape(-1, 3) / 65535 * (np.array(it["hi"]) - it["lo"]) + it["lo"]
        a += it["nv"] * 6
        f = np.frombuffer(b, "<u4" if it["wide"] else "<u2", it["nf"] * 3, a).reshape(-1, 3)
        out[it["key"]] = (it, v, f)
    return head, out


def solid(v, f):
    from manifold3d import Manifold, Mesh

    m = Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32))
    m.merge()
    return Manifold(m)


def screw_filter(spec, it):
    link, note, *rest = spec.split(":")
    if it["link"] != link or it.get("note") != note:
        return False
    if rest == ["J4"]:
        return abs(it["dir"][2]) > 0.5
    if rest == ["J6"]:
        return abs(it["dir"][2]) > 0.5
    if rest == ["J5"]:
        return abs(it["dir"][1]) > 0.5
    return True


def main():
    _, P = load()
    M = {}

    def man(k):
        if k not in M:
            M[k] = solid(P[k][1], P[k][2])
            if M[k].is_empty():
                raise SystemExit(f"{k}: not a valid solid")
        return M[k]

    subs: dict[str, list[str]] = {}
    seen, bad = set(), 0
    order = []

    def clash(keys, off, present, limit):
        worst = (0, "", "")
        for k in keys:
            a = man(k).translate(off)
            ba = a.bounding_box()
            for o in present:
                bb = man(o).bounding_box()
                if any(ba[i] > bb[i + 3] or bb[i] > ba[i + 3] for i in range(3)):
                    continue
                v = (a ^ man(o)).volume()
                if v > limit and v > worst[0]:
                    worst = (v, k, o)
        return worst

    def travel(keys, path, present, label):
        nonlocal bad
        pts = [np.array(p, float) for p in path] + [np.zeros(3)]
        worst = (0, "", "", None)
        for a, b in zip(pts, pts[1:]):
            n = max(2, int(np.linalg.norm(b - a) / 2.0))
            for t in np.linspace(0, 1, n, endpoint=False):
                off = a + (b - a) * t
                w = clash(keys, tuple(off), present, 6.0)
                if w[0] > worst[0]:
                    worst = (*w, off.round(1).tolist())
        if worst[0]:
            bad += 1
            print(f"  PATH   {label}: {worst[1]} hits {worst[2]} ({worst[0]:.0f} mm3) at offset {worst[3]}")

    for i, s in enumerate(STEPS, 1):
        cur = subs.setdefault(s["sub"], [])
        print(f"{i:2} {s['title']}")
        main_sub = "base"
        if s["join"]:
            j = s["join"]
            host = {"upper_r": "upper", "cam": "grip"}.get(j, main_sub)
            path = JOIN_PATH[j]
            if j == "grip":
                pass  # bayonet: checked in check.py at the locked angle, enters 60 deg rotated
            else:
                travel(subs[j], path, subs[host], f"sub-assembly {j}")
            if host != j:
                subs[host] += subs.pop(j)
            cur = subs[host]
        for spec, path in s["parts"]:
            keys = spec.split("+")
            for k in keys:
                if k not in P:
                    raise SystemExit(f"unknown part {k}")
            travel(keys, path, cur, spec)
            cur += keys
            seen.update(keys)
            order += keys
        for spec in s["screws"]:
            ks = [k for k, (it, _, _) in P.items() if "note" in it and screw_filter(spec, it)]
            if not ks:
                raise SystemExit(f"no screws match {spec}")
            for k in ks:
                it = P[k][0]
                d, L = TOOL[it["kind"]]
                u = np.array(it["dir"])
                p = np.array(it["pos"]) - u * (HEAD_H[it["kind"]] + 0.05)
                tool = _cyl(d, L, p, -u)
                hits = []
                for o in cur:
                    if o == k or "note" in P[o][0]:
                        continue
                    body = man(o)
                    if spec == "fore:nose cap" and o.startswith("yoke/"):  # J4 is turned by hand so the notch is over the screw
                        body = body.rotate((0, 0, float(np.degrees(np.arctan2(it["pos"][1], it["pos"][0])))))
                    v = (tool ^ body).volume()
                    if v > 3.0:
                        hits.append((round(v), o))
                if hits:
                    bad += 1
                    print(f"  DRIVER {k} ({spec} {it['kind']}x{it['length']:.0f}) blocked by {sorted(hits)[::-1][:3]}")
                cur.append(k)
                seen.add(k)
    left = set(P) - seen
    if left:
        bad += 1
        print("never assembled:", sorted(left))
    if len(subs) != 1:
        bad += 1
        print("loose sub-assemblies:", {k: len(v) for k, v in subs.items()})
    print("assembly problems:", bad)
    return bad


def _cyl(d, L, p, u):
    from manifold3d import Manifold

    c = Manifold.cylinder(L, d / 2, d / 2, 20)
    z = np.array(u, float)
    x = np.cross(z, [0, 1, 0] if abs(z[1]) < 0.9 else [1, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return c.transform(np.column_stack([x, y, z, p]))


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
