# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Build everything: print-ready STL, STEP, link meshes and the mass manifest.

    uv run --group cad python hardware/cad/build.py
"""

from __future__ import annotations

import gzip
import json
import math
import shutil
import sys
from collections import Counter
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path[:0] = [str(HERE), str(ROOT)]

import extras  # noqa: E402
import kitchen  # noqa: E402, F401  (adds the bread station to extras.PARTS)
import parts as P  # noqa: E402
from lib import S_CONN, SCREWS, put, screw_solid, servo, servo_horns  # noqa: E402

from qarm import geometry as g  # noqa: E402

DENSITY = {"PETG-CF": 1.25, "PAHT-CF": 1.06, "TPU 95A": 1.22, "PETG": 1.25}  # g/cm3
LINE = 0.42  # mm extrusion width

# link -> (parent, origin in the parent frame [mm]) at the zero pose
LINK_ORIGIN = {
    "base": (0, 0, 0),
    "turret": (0, 0, 0),
    "upper": (0, 0, g.H_SHOULDER),
    "fore": (0, 0, g.H_SHOULDER + g.L_UPPER),
    "yoke": (0, 0, g.H_SHOULDER + g.L_UPPER + g.L_FORE),
    "wrist": (0, 0, g.H_SHOULDER + g.L_UPPER + g.L_FORE),
    "tool": (0, 0, g.H_SHOULDER + g.L_UPPER + g.L_FORE + g.WRIST_FLANGE),
}
LINK_ORIGIN["jaw_a"] = LINK_ORIGIN["jaw_b"] = LINK_ORIGIN["pin10"] = LINK_ORIGIN["tool"]
# horns turn with whatever the servo drives, not with the servo case
HORN_LINK = {1: "pin1", 2: "pin2", 3: "pin3", 4: "pin4", 5: "pin5", 6: "pin6", 7: "yoke", 8: "yoke", 9: "tool", 10: "pin10"}
PIN_PARENT = {"pin1": "base", "pin2": "base", "pin3": "turret", "pin4": "turret", "pin5": "upper", "pin6": "upper", "pin10": "tool"}
for k, v in PIN_PARENT.items():
    LINK_ORIGIN[k] = LINK_ORIGIN[v]


def horn_loc(sid, link, loc):
    """Shaft frame of the servo re-expressed in the link its horns turn with."""
    a, b = LINK_ORIGIN[link], LINK_ORIGIN[HORN_LINK[sid]]
    return cq.Location(cq.Vector(*[a[i] - b[i] for i in range(3)])) * loc


def plugs():
    """Cable socket of every servo and of the adapter board: position in the zero pose [mm] and the way out."""
    t = P.BOARD_Z + 9.5
    out = {0: dict(link="base", pos=[P.BOARD_X + 30.5, 4.0, t], out=[0, 0, 1])}
    for sid, link, loc in P.SERVO_LOCS:
        o = cq.Location(cq.Vector(*LINK_ORIGIN[link])) * loc
        a, b = ((o * cq.Location(cq.Vector(-14.25, 0, S_CONN - d))).toTuple()[0] for d in (0, 1))
        out[sid] = dict(link=link, pos=[round(v, 2) for v in a], out=[round(b[i] - a[i], 3) for i in range(3)])
    return out


def mesh(shape, tol=0.04, ang=0.2) -> trimesh.Trimesh:
    vs, fs = [], []
    n = 0
    for s in shape.solids().vals():
        v, f = s.tessellate(tol, ang)
        vs += [p.toTuple() for p in v]
        fs += [(a + n, b + n, c + n) for a, b, c in f]
        n = len(vs)
    m = trimesh.Trimesh(np.array(vs), np.array(fs), process=True)
    m.merge_vertices()
    return m


def printed_mass(m: trimesh.Trimesh, p) -> float:
    """Shell + infill estimate in grams (what a slicer would report, no supports)."""
    vol = abs(m.volume) / 1000
    shell = min(vol, m.area / 100 * p.walls * LINE / 10 * 0.92)
    return DENSITY[p.material] * (shell + (vol - shell) * p.infill)


def rot(deg):
    r = trimesh.transformations
    return r.euler_matrix(*[math.radians(d) for d in deg], axes="sxyz")


def pack(links, path):
    """Compact per-part geometry for the browser, the renders and the assembly checker."""
    items, blob = [], bytearray()
    for link, rows in links.items():
        n = Counter()
        for name, col, m, mass in rows:
            v = np.asarray(m.vertices) + LINK_ORIGIN[link]
            f = np.asarray(m.faces)
            lo, hi = v.min(0), v.max(0)
            q = np.round((v - lo) / np.maximum(hi - lo, 1e-6) * 65535).astype("<u2")
            key = f"{link}/{name}#{n[name]}" if sum(r[0] == name for r in rows) > 1 else f"{link}/{name}"
            n[name] += 1
            it = dict(key=key, link=link, colour=col, lo=lo.round(4).tolist(), hi=hi.round(4).tolist(), nv=len(v), nf=len(f), at=len(blob), g=round(mass * 1000, 1))
            blob += q.tobytes()
            ft = "<u2" if len(v) < 65536 else "<u4"
            it["wide"] = ft == "<u4"
            blob += f.astype(ft).tobytes()
            blob += b"\0" * (-len(blob) % 4)
            if name.startswith("screw_"):
                sc = SCREWS[int(name[6:])]
                d = np.array(sc.dir, float)
                it.update(kind=sc.kind, length=sc.length, note=sc.note, dir=(d / np.linalg.norm(d)).round(5).tolist(),
                          pos=[round(sc.pos[i] + LINK_ORIGIN[link][i], 4) for i in range(3)])
            items.append(it)
    head = json.dumps(dict(items=items, origin=LINK_ORIGIN, pin_parent=PIN_PARENT), separators=(",", ":")).encode()
    head += b" " * (-len(head) % 4)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(gzip.compress(len(head).to_bytes(4, "little") + head + bytes(blob), 9))
    print(f"pack: {len(items)} parts, {path.stat().st_size / 1e6:.1f} MB")


def write_steps(path, links):
    """Assembly steps with every part and screw key resolved, for the 3-D guide and the video."""
    from check_assembly import screw_filter
    from steps import JOIN_PATH, STEPS

    keys = {}
    for link, rows in links.items():
        for name, *_ in rows:
            if name.startswith("screw_"):
                sc = SCREWS[int(name[6:])]
                keys[f"{link}/{name}"] = dict(link=link, note=sc.note, dir=sc.dir, kind=sc.kind, length=sc.length)
    subs, out = {}, []
    for s in STEPS:
        cur = subs.setdefault(s["sub"], [])
        e = dict(title=s["title"], text=s["text"], tools=s["tools"], check=s["check"], sub=s["sub"], view=s["view"], leads=s["leads"], parts=[], screws=[], join=None)
        if s["join"]:
            moved = subs.pop(s["join"]) if s["join"] != s["sub"] else []
            e["join"] = dict(keys=list(moved), path=[list(p) for p in JOIN_PATH[s["join"]]], twist=60 if s["join"] == "grip" else 0)
            cur += moved
        for spec, pts in s["parts"]:
            ks = spec.split("+")
            e["parts"].append(dict(keys=ks, path=[list(p) for p in pts]))
            cur += ks
        kinds = Counter()
        for spec in s["screws"]:
            ks = [k for k, it in keys.items() if screw_filter(spec, it)]
            e["screws"] += ks
            cur += ks
            for k in ks:
                kinds[f"{keys[k]['kind']}x{keys[k]['length']:.0f}"] += 1
        e["fasteners"] = dict(kinds)
        out.append(e)
    path.write_text(json.dumps(out, indent=1))


def insert_table():
    """Which printed part gets which brass inserts. Found by feeling along every screw, so it cannot disagree with the CAD."""
    from manifold3d import Manifold, Mesh

    def man(m):
        x = Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32))
        x.merge()
        return Manifold(x)

    parts = [(p.name, p.link, man(mesh(p.shape, 0.05, 0.2))) for p in P.PARTS if p.printed]
    out: dict = {}
    for s in (s for s in SCREWS if s.insert):
        z = np.array(s.dir, float) / np.linalg.norm(s.dir)
        x = np.cross(z, [0, 1, 0] if abs(z[1]) < 0.9 else [1, 0, 0])
        x /= np.linalg.norm(x)
        r, near = g.INSERT_HOLE[s.kind] / 2, [(n, m) for n, l, m in parts if l == s.link]

        def around(t):  # share of a thin collar around the hole that is plastic, per part
            c = Manifold.cylinder(0.2, r + 0.8, r + 0.8, 24) - Manifold.cylinder(1, r + 0.15, r + 0.15, 24).translate((0, 0, -0.4))
            c = c.transform(np.column_stack([x, np.cross(z, x), z, np.array(s.pos, float) + z * t]))
            return {n: (c ^ m).volume() / c.volume() for n, m in near}

        end = around(s.length - 0.6)
        seat = max(end, key=end.get)
        if end[seat] < 0.3:
            raise ValueError(f"{s.link}:{s.note} {s.kind}x{s.length}: no plastic around the end of this screw {end}")
        top = next(t for t in np.arange(0.2, s.length, 0.2) if around(t)[seat] > 0.7 * end[seat])
        grip = s.length - top + 0.2  # length of thread inside the insert's part
        k = (seat, s.kind)
        e = out.setdefault(k, dict(part=seat, kind=s.kind, holes=0, grip=grip))
        e["holes"] += 1
        e["grip"] = min(e["grip"], grip)
    for e in out.values():
        have = g.INSERT_LENGTHS[e["kind"]]
        e["length"] = have[1] if e["part"] in g.LONG_INSERTS else have[0]
        e["grip"] = round(float(min(e["grip"], e["length"])), 1)
    return sorted(out.values(), key=lambda e: (e["kind"], -e["length"], e["part"]))


def main():
    stl, step = ROOT / "hardware/stl", ROOT / "hardware/step"
    assets = ROOT / "qarm/assets"
    for d in (stl, step, assets / "meshes"):
        shutil.rmtree(d, ignore_errors=True)
        d.mkdir(parents=True)

    links: dict[str, list] = {k: [] for k in LINK_ORIGIN}
    table, manifest_parts = [], []
    asm = cq.Assembly(name="QuantArm")
    colour = {"body": (0.05, 0.33, 0.27), "dark": (0.08, 0.08, 0.09), "gear": (0.13, 0.13, 0.14),
              "rubber": (0.03, 0.03, 0.03), "accent": (0.85, 0.45, 0.2), "metal": (0.75, 0.76, 0.78),
              "servo": (0.10, 0.10, 0.11), "screw": (0.35, 0.35, 0.37)}
    done = set()

    def export_print(p, m):
        q = m.copy()
        q.apply_transform(rot(p.print_rot))
        q.apply_translation(-q.bounds[0])
        q.export(stl / f"{p.name}.stl")
        e = q.extents
        table.append(dict(name=p.name, extra=p.link == "extra", qty=p.qty, material=p.material, mass_g=round(printed_mass(m, p), 1),
                          size_mm=[round(float(x), 1) for x in e], walls=p.walls, infill=p.infill, supports=p.supports,
                          watertight=bool(q.is_watertight), note=p.note))

    for p in P.PARTS:
        m = mesh(p.shape)
        if p.printed and p.name not in done:
            done.add(p.name)
            export_print(p, m)
            put(p.shape, cq.Location(cq.Vector(0, 0, 0))).val().exportStep(str(step / f"{p.name}.step"))
        mass = printed_mass(m, p) / 1000 if p.printed else p.mass
        links[p.link].append((p.name, p.colour, m, mass))
        asm.add(p.shape.val(), name=f"{p.link}/{p.name}/{len(asm.children)}", loc=cq.Location(cq.Vector(*LINK_ORIGIN[p.link])),
                color=cq.Color(*colour[p.colour]))
    sv, hn = servo(), servo_horns()
    for sid, link, loc in P.SERVO_LOCS:
        links[link].append((f"servo_{sid}", "servo", mesh(put(sv, loc)), g.SERVO_MASS - 0.006))
        links[HORN_LINK[sid]].append((f"horns_{sid}", "metal", mesh(put(hn, horn_loc(sid, link, loc))), 0.006))
        o = cq.Location(cq.Vector(*LINK_ORIGIN[link]))
        asm.add(sv.val(), name=f"servo_{sid}", loc=o * loc, color=cq.Color(*colour["servo"]))
    for i, s in enumerate(SCREWS):
        d = float(s.kind[1:]) / 10
        mass = (math.pi * d * d / 4 * s.length / 10 + math.pi * (d * 0.9) ** 2 * d) * 7.85 / 1000
        links[s.link].append((f"screw_{i}", "screw", mesh(screw_solid(s), 0.1, 0.5), mass))
    pack(links, assets / "arm.pack")
    write_steps(assets / "steps.json", links)
    asm.export(str(step / "quantarm_assembly.step"))

    # wiring harness: 3-wire looms, spread over the links they run through
    HARNESS = {"turret": 0.015, "upper": 0.018, "fore": 0.014, "yoke": 0.003, "wrist": 0.006, "tool": 0.012}

    man_links = {}
    for link, items in links.items():
        if not items:
            continue
        M, C, I = 0.0, np.zeros(3), np.zeros((3, 3))
        by_col: dict[str, list] = {}
        for name, col, m, mass in items:
            by_col.setdefault(col, []).append(m)
        for col, ms in by_col.items():
            c = trimesh.util.concatenate(ms)
            c.export(assets / "meshes" / f"{link}__{col}.stl")
        tot = [(m, mass) for _, _, m, mass in items]
        for m, mass in tot:
            M += mass
            C += mass * m.center_mass if abs(m.volume) > 1e-6 else mass * m.centroid
        C /= M
        for m, mass in tot:
            k = m.copy()
            k.density = mass / abs(m.volume)
            I += k.moment_inertia_frame(trimesh.transformations.translation_matrix(C))
        M += HARNESS.get(link, 0)
        man_links[link] = dict(mass=round(M, 5), com=[round(float(x) / 1000, 6) for x in C],
                               inertia=(I * 1e-6).round(9).tolist(), meshes=sorted(f"{link}__{c}.stl" for c in by_col))
        for name, col, m, mass in items:
            if not name.startswith("screw"):
                manifest_parts.append(dict(name=name, link=link, colour=col, mass=round(mass, 5)))
    for p in extras.PARTS:
        export_print(p, mesh(p.shape))
        p.shape.val().exportStep(str(step / f"{p.name}.step"))

    screws = Counter((s.kind, int(s.length)) for s in SCREWS)
    inserts = Counter(s.kind for s in SCREWS if s.insert)
    out = dict(links=man_links, plugs=plugs(), parts=manifest_parts, print=table, link_origin=LINK_ORIGIN, pin_parent=PIN_PARENT,
               screws=[dict(kind=k, length=n, qty=q) for (k, n), q in sorted(screws.items())], inserts=dict(inserts))
    out["insert_table"] = insert_table()
    (assets / "arm.json").write_text(json.dumps(out, indent=1))
    per = {}
    for t in table:
        per[t["material"]] = per.get(t["material"], 0) + t["mass_g"] * max(t["qty"], 0)
    print("filament [g]:", {k: round(v) for k, v in per.items()})
    print("link masses:", {k: round(v["mass"], 3) for k, v in man_links.items()}, "total", round(sum(v["mass"] for v in man_links.values()), 3))
    bad = [t["name"] for t in table if not t["watertight"]]
    print("not watertight:", bad or "none")
    big = [t["name"] for t in table if max(t["size_mm"][0] - 330, t["size_mm"][1] - 320, t["size_mm"][2] - 325) > 0]
    print("too big for the H3C:", big or "none")
    print("screws:", dict(screws), "inserts:", dict(inserts))


if __name__ == "__main__":
    main()
