# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Is there room for the cables, and how long must they be?

    uv run --group cad python hardware/cad/check_cables.py        (after build.py)

Turns the assembled arm into a 1 mm grid and looks for a way from plug to plug. Inside means inside:
the table and the air around the arm are closed for leads that should not be seen.
"""

from __future__ import annotations

import json
import multiprocessing
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as nd
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path[:0] = [str(HERE), str(ROOT)]
from cables import BEND, BOARD, LEADS, SLACK, VIA  # noqa: E402
from check_assembly import load, solid  # noqa: E402

from qarm import geometry as g  # noqa: E402

R = 2.2  # half the thickness of a three-wire lead with room to move [mm]
PLUG = 2.9  # the plug is 5 mm thick and about 9 mm wide: the narrowest gap on the way must let it through
CHAIN = (("turret", "Z", (0, 0, 0)), ("upper", "Y", (0, 0, g.H_SHOULDER)), ("fore", "Y", (0, 0, g.H_SHOULDER + g.L_UPPER)),
         ("yoke", "Z", (0, 0, 0)), ("wrist", "Y", (0, 0, g.H_SHOULDER + g.L_UPPER + g.L_FORE)), ("tool", "Z", (0, 0, 0)))
RIDES = dict(pin1="base", pin2="base", pin3="turret", pin4="turret", pin5="upper", pin6="upper", pin10="tool", jaw_a="tool", jaw_b="tool")


def poses(angles):
    """Link -> 4x4 matrix in mm for joint angles in degrees."""
    T, out = np.eye(4), {"base": np.eye(4)}
    for i, (link, axis, at) in enumerate(CHAIN):
        a = np.radians(angles.get(f"J{i + 1}", 0))
        c, s = np.cos(a), np.sin(a)
        M = np.eye(4)
        M[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]] if axis == "Z" else [[c, 0, s], [0, 1, 0], [-s, 0, c]]
        A, B = np.eye(4), np.eye(4)
        A[:3, 3], B[:3, 3] = at, [-x for x in at]
        T = T @ A @ M @ B
        out[link] = T
    return out | {k: out[v] for k, v in RIDES.items()}


class Grid:
    """Occupancy of the arm in one pose, limited to the links a lead passes."""

    def __init__(self, P, angles, links):
        T = poses(angles)
        body = {k: solid(v, f).transform(T[it["link"]][:3]) for k, (it, v, f) in P.items() if RIDES.get(it["link"], it["link"]) in links}
        bb = np.array([m.bounding_box() for m in body.values()])
        self.lo, hi = np.floor(bb[:, :3].min(0)) - 45, np.ceil(bb[:, 3:].max(0)) + 45
        self.n = (hi - self.lo).astype(int)
        self.solid = np.zeros(self.n[::-1], bool)
        for m in body.values():
            self.solid |= self.fill(m)
        self.solid[: max(0, int(-self.lo[2]))] = True  # the table
        self.dist = nd.distance_transform_edt(~self.solid)
        self.hull = np.zeros_like(self.solid)
        for link in links:
            printed = [m for k, m in body.items() if RIDES.get(P[k][0]["link"], P[k][0]["link"]) == link and P[k][0]["colour"] in ("body", "dark")]
            if printed:
                self.hull |= self.fill(sum(printed[1:], printed[0]).hull())
        self.T = T

    def fill(self, m):
        out = np.zeros(self.n[::-1], bool)
        b = m.bounding_box()
        for iz in range(max(0, int(b[2] - self.lo[2])), min(self.n[2], int(b[5] - self.lo[2]) + 1)):
            im = np.zeros((self.n[1], self.n[0]), bool)
            for p in m.slice(self.lo[2] + iz + 0.5).to_polygons():
                if len(p) > 2:
                    i = Image.new("1", (int(self.n[0]), int(self.n[1])))
                    ImageDraw.Draw(i).polygon([(x - self.lo[0] - 0.5, y - self.lo[1] - 0.5) for x, y in p], fill=1)
                    im ^= np.array(i)
            out[iz] = im
        return out

    def index(self, p, free):
        c = np.round((np.asarray(p) - self.lo)[::-1] - 0.5).astype(int)
        a = np.maximum(c - 8, 0)
        q = np.argwhere(free[a[0]:c[0] + 9, a[1]:c[1] + 9, a[2]:c[2] + 9])
        return None if not len(q) else tuple((q + a)[np.argmin(((q + a - c) ** 2).sum(1))])

    def route(self, a, b, r, inside):
        """Shortest way of a ball with radius r. Returns length [mm] and the points."""
        free = self.dist >= r
        if inside:
            free &= self.hull
        s, e = self.index(a, free), self.index(b, free)
        if s is None or e is None:
            return None, None
        ids = np.full(free.shape, -1, np.int32)
        lab, _ = nd.label(free, np.ones((3, 3, 3)))
        if lab[s] != lab[e]:
            return None, None
        keep = lab == lab[s]
        ids[keep] = np.arange(keep.sum())
        I, J, W = [], [], []
        for d in [(z, y, x) for z in (0, 1) for y in (-1, 0, 1) for x in (-1, 0, 1) if (z, y, x) > (0, 0, 0)]:
            u = tuple(slice(max(0, -k), min(n, n - k)) for k, n in zip(d, ids.shape))
            v = tuple(slice(max(0, k), min(n, n + k)) for k, n in zip(d, ids.shape))
            i, j = ids[u].ravel(), ids[v].ravel()
            ok = (i >= 0) & (j >= 0)
            I.append(i[ok]), J.append(j[ok]), W.append(np.full(ok.sum(), np.linalg.norm(d)))
        n = int(keep.sum())
        M = coo_matrix((np.concatenate(W), (np.concatenate(I), np.concatenate(J))), (n, n)).tocsr()
        dist, prev = dijkstra(M, directed=False, indices=ids[s], return_predecessors=True)
        cells = np.argwhere(keep)
        k, way = ids[e], []
        while k >= 0:
            way.append(cells[k][::-1] + self.lo + 0.5)
            k = prev[k]
        return float(dist[ids[e]]), np.array(way[::-1])

    def widest(self, a, b, inside):
        """Radius of the thickest ball that still gets from a to b."""
        lo, hi = 0.0, 12.0
        for _ in range(6):
            mid = (lo + hi) / 2
            free = self.dist >= mid
            if inside:
                free &= self.hull
            s, e = self.index(a, free), self.index(b, free)
            ok = s is not None and e is not None
            if ok:
                lab, _ = nd.label(free, np.ones((3, 3, 3)))
                ok = lab[s] == lab[e]
            lo, hi = (mid, hi) if ok else (lo, mid)
        return lo


def between(a, b):
    """Links that a lead touches on its way."""
    order = ["base", "turret", "upper", "fore", "yoke", "wrist", "tool"]
    home = lambda s: 0 if s <= 2 else 1 if s <= 4 else 2 if s <= 6 else 3 if s == 7 else 5 if s <= 9 else 6  # noqa: E731
    return order[home(a): home(b) + 1]


def check(lead):
    """Longest way over all poses [mm], thickest ball that gets through [mm], the way itself, the way with the arm upright."""
    a, b, inside, _, angles, _ = lead
    _, P = load()
    plugs = {int(k): v for k, v in json.loads((ROOT / "qarm/assets/arm.json").read_text())["plugs"].items()}
    need, gap, way, rest = 0.0, 99.0, None, None
    for q in angles:
        G = Grid(P, q, between(a, b))
        ends = [(G.T[plugs[s]["link"]] @ [*(np.array(plugs[s]["pos"]) + np.array(plugs[s]["out"]) * 5), 1])[:3] for s in (a, b)]
        stops = [ends[0], *[(G.T[link] @ [*p, 1])[:3] for link, p in VIA.get((a, b), ())], ends[1]]
        legs = [G.route(p, r, R, inside) for p, r in zip(stops, stops[1:])]
        gap = min(gap, *(G.widest(p, r, inside) for p, r in zip(stops, stops[1:])))
        L, w = (None, None) if any(x is None for x, _ in legs) else (sum(x for x, _ in legs), np.concatenate([x for _, x in legs]))
        if L is None:
            return None, gap, None, None
        if rest is None:  # the first pose is the one in which the guide shows the arm
            tips = [np.array(plugs[s]["pos"], float) for s in (a, b)]
            rest = np.array([tips[0], *nd.uniform_filter1d(w, 9, axis=0, mode="nearest")[4::7], tips[1]]).round(1).tolist()
        if L > need:
            need, way = L, w
    return round(need + 2 * BEND + SLACK.get((a, b), 0)), gap, way, rest


def main():
    leads = [x for x in LEADS if not sys.argv[1:] or str(x[1]) in sys.argv[1:]]
    with multiprocessing.get_context("spawn").Pool(min(5, len(leads))) as pool:
        res = pool.map(check, leads, chunksize=1)
    bad, table = 0, []
    for (a, b, _, cable, _, where), (need, gap, way, rest) in zip(leads, res):
        ok = need is not None and gap >= PLUG and need <= cable
        bad += not ok
        print(f"{'ok ' if ok else 'BAD'} {'board' if a == BOARD else a:>5} -> {b:<2}  needs {need or '   -'} mm, lead {cable} mm, narrowest gap {2 * gap:.1f} mm")
        if not ok:
            print("     ", "no way through" if way is None else " ".join(str(tuple(int(v) for v in p)) for p in way[:: max(1, len(way) // 9)]))
        table.append(dict(a=a, b=b, need=need, gap=round(2 * gap, 1), cable=cable, where=where, path=rest))
    if len(leads) == len(LEADS) and not bad:
        (ROOT / "qarm/assets/cables.json").write_text("[\n" + ",\n".join(json.dumps(t) for t in table) + "\n]\n")
    print("cable problems:", bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
