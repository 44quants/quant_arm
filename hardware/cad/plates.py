# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Ready print plates for the Bambu Lab H3C (3MF) and an overview picture.

    uv run --group cad python hardware/cad/plates.py      (after build.py)

Every plate holds one material, already turned the right way up. Settings per part are in docs/04-printing.md.
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import matplotlib
import numpy as np
import trimesh

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "hardware/plates"
BED = (300.0, 290.0)  # usable area with room for the purge tower and brims (H3C: 330 x 320)
GAP = 8.0
TEST = ("fit_coupon", "fit_journal", "gear_test_plate", "gear_test")
BREAD = ("jar_grip_flour", "jar_grip_water", "cup_grip", "spoon_grip", "spoon_stand", "bowl_cover", "cover_knob", "scale_base", "scale_top", "scale_spacer", "scale_foot")
SECOND = ("duo_rail_a", "duo_rail_b")
SHORT = {"PETG-CF": "petg-cf", "PAHT-CF": "paht-cf", "TPU 95A": "tpu", "PETG": "petg"}


def group(t):
    n = t["name"]
    if n == "power_lid_22":
        return "2-lid-without-solder"
    return "0-test" if n in TEST else "3-bread" if n in BREAD else "4-two-arms" if n in SECOND else "2-extras" if t["extra"] else "1-arm"


def shelves(items):
    """Rows of parts, tallest first. Returns plates: lists of (name, x, y, turned, w, d)."""
    plates = []
    for n, (w, d) in sorted(items, key=lambda i: -min(i[1])):
        turned = d > w  # long side along X
        if turned:
            w, d = d, w
        for pl in plates:
            row = next((r for r in pl["rows"] if r["x"] + w <= BED[0] and d <= r["d"] + 0.01), None)
            if row is None and pl["y"] + d <= BED[1]:
                row = dict(x=0.0, y=pl["y"], d=d)
                pl["rows"].append(row)
                pl["y"] += d + GAP
            if row:
                break
        else:
            row = dict(x=0.0, y=0.0, d=d)
            pl = dict(rows=[row], y=d + GAP, put=[])
            plates.append(pl)
        pl["put"].append((n, row["x"], row["y"], turned, w, d))
        row["x"] += w + GAP
    return [p["put"] for p in plates]


def main():
    shutil.rmtree(OUT, ignore_errors=True)
    OUT.mkdir(parents=True)
    table = json.loads((ROOT / "qarm/assets/arm.json").read_text())["print"]
    sets: dict[tuple, list] = {}
    for t in table:
        sets.setdefault((group(t), t["material"]), []).extend([(t["name"], tuple(t["size_mm"][:2]))] * max(t["qty"], 1))
    info = {t["name"]: t for t in table}
    made, meshes = [], {}
    for (g, mat), items in sorted(sets.items()):
        ps = shelves(items)
        for i, put in enumerate(ps):
            name = f"{g}_{SHORT[mat]}" + (f"_{i + 1}" if len(ps) > 1 else "")
            sc = trimesh.Scene()
            count: dict[str, int] = {}
            for n, x, y, turned, w, d in put:
                m = meshes.setdefault(n, trimesh.load(ROOT / f"hardware/stl/{n}.stl"))
                T = np.eye(4)
                if turned:
                    T = trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1])
                    T[0, 3] = w
                T[0, 3] += x + 15
                T[1, 3] += y + 15
                count[n] = count.get(n, 0) + 1
                sc.add_geometry(m, node_name=f"{n}_{count[n]}", geom_name=n, transform=T)
            sc.export(OUT / f"{name}.3mf")
            made.append(dict(name=name, material=mat, parts=count, grams=round(sum(info[n]["mass_g"] * k for n, k in count.items())), put=put))
    (OUT / "plates.json").write_text(json.dumps([{k: v for k, v in m.items() if k != "put"} for m in made], indent=1))
    cols = 5
    rows = -(-len(made) // cols)
    f, axs = plt.subplots(rows, cols, figsize=(3.2 * cols, 3.4 * rows))
    fill = {"PETG-CF": "#cfe3fb", "PAHT-CF": "#fbd9c5", "TPU 95A": "#c9efe5", "PETG": "#fbe7b5"}
    for ax, m in zip(axs.flat, made):
        for n, x, y, turned, w, d in m["put"]:
            ax.add_patch(plt.Rectangle((x + 15, y + 15), w, d, fc=fill[m["material"]], ec="#888", lw=0.6))
            if w > 34:
                ax.text(x + 15 + w / 2, y + 15 + d / 2, n.replace("_", "\n") if w < 60 else n, ha="center", va="center", fontsize=6)
        ax.set(xlim=(0, 330), ylim=(0, 320), xticks=[], yticks=[], aspect="equal")
        ax.set_title(f"{m['name']}\n{m['grams']} g {m['material']}", fontsize=8.5, loc="left")
    for ax in axs.flat[len(made):]:
        ax.axis("off")
    f.tight_layout()
    f.savefig(ROOT / "docs/img/plates.png", dpi=130, facecolor="white")
    for m in made:
        print(m["name"], m["material"], f"{m['grams']} g", m["parts"])


if __name__ == "__main__":
    main()
