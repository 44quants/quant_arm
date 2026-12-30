# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Finite-element check of the load-bearing prints. Writes docs/data/fea.json and stress fields.

    .venv/bin/python hardware/cad/fea.py [case ...]

Deliberately pessimistic: printed plastic is modelled with the strength it has *across*
layers in every direction, and the loads are what the motors can do at stall plus a
2x dynamic factor on weights, not what they do in normal use. Screwed half shells are
treated as one piece. Linear elastic, 10-node tetrahedra.
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

import gmsh
import numpy as np
import pyamg
from skfem import Basis, ElementTetP1, ElementTetP2, ElementVector, FacetBasis, Functional, LinearForm, MeshTet, asm, condense
from skfem.helpers import dot
from skfem.models.elasticity import lame_parameters, linear_elasticity

ROOT = Path(__file__).resolve().parents[2]
STEP = ROOT / "hardware/step"
OUT = ROOT / "docs/data/fea.json"
FIELDS = Path(tempfile.gettempdir()) / "qarm_fea"

E, NU = 1500.0, 0.38  # MPa. PETG-CF is about 2500 in plane; reduced for infill and layers
ALLOW = 25.0  # MPa, across layers. In plane it is about twice that


def mesh(parts, h):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    vol = []
    for p in parts:
        vol += gmsh.model.occ.importShapes(str(STEP / f"{p}.step"))
    if len(vol) > 1:
        gmsh.model.occ.fuse(vol[:1], vol[1:])
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", h / 4)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 8)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)
    gmsh.model.mesh.generate(3)
    tag, xyz, _ = gmsh.model.mesh.getNodes()
    types, _, conn = gmsh.model.mesh.getElements(3)
    gmsh.finalize()
    idx = np.zeros(int(tag.max()) + 1, int)
    idx[tag.astype(int)] = np.arange(len(tag))
    t = idx[np.concatenate([c for k, c in zip(types, conn) if k == 4]).astype(int)].reshape(-1, 4)
    used = np.unique(t)
    new = np.full(len(tag), -1)
    new[used] = np.arange(len(used))
    return MeshTet(xyz.reshape(-1, 3)[used].T, new[t].T)


def solve(parts, h, fixed, loads):
    """fixed(x) selects clamped facets. loads: (selector, force [N], moment [N mm], centre)."""
    m = mesh(parts, h)
    el = ElementVector(ElementTetP2())
    b = Basis(m, el, intorder=3)
    K = asm(linear_elasticity(*lame_parameters(E, NU)), b)
    f = np.zeros(b.N)
    bf = m.boundary_facets()
    mid = m.p[:, m.facets[:, bf]].mean(1)
    for sel, F, M, c in loads:
        fs = bf[sel(mid)]
        assert len(fs), "load surface not found"
        fb = FacetBasis(m, el, facets=fs, intorder=3)
        c = np.asarray(c, float)
        area = Functional(lambda w: 1 + 0 * w.x[0]).assemble(fb)
        # traction = F / A + a x (r - c): scaled so that it carries exactly F and M
        cen = np.array([Functional(lambda w, i=i: w.x[i]).assemble(fb) for i in range(3)]) / area
        I = np.array([[Functional(lambda w, i=i, j=j: (i == j) * sum((w.x[k] - cen[k]) ** 2 for k in range(3)) - (w.x[i] - cen[i]) * (w.x[j] - cen[j])).assemble(fb) for j in range(3)] for i in range(3)])
        a = np.linalg.solve(I, np.asarray(M, float) - np.cross(cen - c, F))
        q = np.asarray(F, float) / area

        @LinearForm
        def trac(v, w):
            r = [w.x[k] - cen[k] for k in range(3)]
            t = np.array([q[0] + a[1] * r[2] - a[2] * r[1], q[1] + a[2] * r[0] - a[0] * r[2], q[2] + a[0] * r[1] - a[1] * r[0]])
            return dot(t, v)

        f += asm(trac, fb)
    ff = bf[fixed(mid)]
    assert len(ff), "clamped surface not found"
    D = b.get_dofs(ff).all()
    A, rhs, x, I = condense(K, f, D=D)
    B = np.zeros((b.N, 6))  # rigid-body modes make the multigrid converge
    X = b.doflocs
    comp = np.zeros(b.N, int)
    for k in range(3):
        comp[b.split_indices()[k] if False else np.concatenate([b.nodal_dofs[k], b.edge_dofs[k]])] = k
    for k in range(3):
        B[comp == k, k] = 1
        i, j = (k + 1) % 3, (k + 2) % 3
        B[comp == j, 3 + k] = X[i, comp == j]
        B[comp == i, 3 + k] = -X[j, comp == i]
    ml = pyamg.smoothed_aggregation_solver(A.tocsr(), B=B[I], max_coarse=300)
    res = []
    x[I] = ml.solve(rhs, tol=1e-8, accel="cg", maxiter=400, residuals=res)
    assert res[-1] < 1e-6 * res[0], "solver did not converge"

    sb = Basis(m, el, intorder=2)
    g = sb.interpolate(x).grad
    e = 0.5 * (g + g.transpose(1, 0, 2, 3))
    lam, mu = lame_parameters(E, NU)
    s = 2 * mu * e + lam * (e[0, 0] + e[1, 1] + e[2, 2]) * np.eye(3)[:, :, None, None]
    dev = s - (s[0, 0] + s[1, 1] + s[2, 2]) / 3 * np.eye(3)[:, :, None, None]
    vm = np.sqrt(1.5 * (dev**2).sum((0, 1))).mean(1)
    vol = sb.dx.sum(1)
    # stress right at an idealised rigid clamp is not physical: leave out elements touching it
    clamp = np.zeros(m.p.shape[1], bool)
    clamp[np.unique(m.facets[:, ff])] = True
    ok = ~clamp[m.t].any(0)
    o = np.argsort(vm[ok])
    cum = np.cumsum(vol[ok][o]) / vol[ok].sum()
    peak = float(vm[ok][o][np.searchsorted(cum, 0.9995)])
    u = np.stack([x[b.nodal_dofs[k]] for k in range(3)])
    return m, vm, u, dict(elements=int(m.t.shape[1]), peak_mpa=round(peak, 1), max_element_mpa=round(float(vm[ok].max()), 1), moved_mm=round(float(np.linalg.norm(u, axis=0).max()), 2), safety=round(ALLOW / peak, 1))


def near(x, cx, cz, r0, r1):  # radius around an axis along y
    r = np.hypot(x[0] - cx, x[2] - cz)
    return (r > r0) & (r < r1)


G = 9.81
CASES = {
    # shoulder motors at stall: 2 x 2.94 Nm x 2.35 x 0.92 = 12.7 Nm; the arm and 1 kg weigh 3 kg, doubled
    "turret": dict(parts=["turret"], h=5.0, fixed=lambda x: x[2] < 64.6,
                   loads=[(lambda x: near(x, 0, 145, 20.5, 21.3), (0, 0, -60), (0, 12700, 0), (0, 0, 145))],
                   note="both shoulder motors at stall, plus twice the weight of the arm and 1 kg"),
    # elbow at stall: 2 x 2.94 x 1.9 x 0.92 = 10.3 Nm; side load twists the arm
    "upper arm": dict(parts=["upper_left", "upper_right"], h=5.0, fixed=lambda x: near(x, 0, 0, 0, 24) & ((np.abs(x[1] + 28) < 0.05) | (np.abs(x[1] - 13) < 0.05)),
                      loads=[(lambda x: near(x, 0, 180, 20.5, 21.3), (40, 10, 0), (0, 10300, 2000), (0, 0, 180))],
                      note="both elbow motors at stall, 40 N across, 10 N sideways, 2 Nm twist"),
    "wrist yoke": dict(parts=["wrist_yoke"], h=2.5, fixed=lambda x: x[2] < -73.0,
                       loads=[(lambda x: near(x, 0, 0, 0, 10) & ((np.abs(x[1] - 18.2) < 0.4) | (np.abs(x[1] + 18.35) < 0.4)), (25, 0, 0), (0, 2940, 0), (0, 0, 0))],
                       note="wrist motor at stall and 25 N across"),
    "finger": dict(parts=["finger"], h=1.5, fixed=lambda x: x[2] < 67.35,
                   loads=[(lambda x: (x[2] > 100) & (x[1] < 4.0), (0, 25, 0), (0, 0, 0), (0, 3, 106))],
                   note="25 N grip force at the finger tip"),
}
DISPLACED = {"finger": 1.0}


def lewis():
    """Bending stress at the tooth root of the pinions, one tooth pair carrying everything, at motor stall."""
    Y = {16: 0.296, 20: 0.322, 34: 0.371, 38: 0.383, 39: 0.386, 47: 0.401}
    out = {}
    for name, z, b in (("J1 pinion", 34, 14), ("J2 / J3 pinion", 20, 14), ("gripper pinion", 16, 10)):
        T = 2940.0 if name != "gripper pinion" else 2940.0 * 0.35  # the gripper is current-limited
        Ft = T / (1.5 * z / 2)
        s = Ft / (b * 1.5 * Y[z])
        out[name] = dict(tooth_force_n=round(Ft), root_mpa=round(s, 1), safety=round(60 / s, 1))
    return out


def main(names):
    d = json.loads(OUT.read_text()) if OUT.exists() else {}
    FIELDS.mkdir(exist_ok=True)
    for n in names or CASES:
        c = CASES[n]
        m, vm, u, r = solve(c["parts"], c["h"], c["fixed"], c["loads"])
        r["load"] = c["note"]
        d[n] = r
        np.savez_compressed(FIELDS / f"{n.replace(' ', '_')}.npz", p=m.p, t=m.t, vm=vm, u=u)
        print(n, r, flush=True)
    d["gears"] = lewis()
    d["material"] = dict(E_mpa=E, allow_mpa=ALLOW, gear_allow_mpa=60, note="PETG-CF across layers; PAHT-CF gears in plane, moist")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(d, indent=1))
    print(d["gears"])


if __name__ == "__main__":
    main(sys.argv[1:])
