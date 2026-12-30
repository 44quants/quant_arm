# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Charts for the documentation, from docs/data. Run after qarm.proofs, qarm.bench and fea.py."""

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = Path(__file__).resolve().parents[2]
D, IMG = ROOT / "docs/data", ROOT / "docs/img"
BLUE, ORANGE, INK, SOFT, LINE = "#257de0", "#f47230", "#191919", "#666666", "#e3e5e8"
SEQ = LinearSegmentedColormap.from_list("seq", ["#eaf3fe", "#cce3fd", "#257de0", "#0e3d7e"])
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT, "axes.edgecolor": LINE,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.titleweight": "bold", "axes.titlelocation": "left", "axes.titlesize": 12, "figure.dpi": 160})


def save(f, name):
    IMG.mkdir(parents=True, exist_ok=True)
    f.savefig(IMG / f"{name}.png", bbox_inches="tight", facecolor="white")
    plt.close(f)


def payload(p):
    f, ax = plt.subplots(figsize=(7.2, 4.6))
    r, z, C = np.array(p["r"]) * 100, np.array(p["z"]) * 100, np.array(p["continuous"], float)
    C[C < 0] = np.nan
    m = ax.pcolormesh(r, z, C, cmap=SEQ, vmin=0, vmax=1500, shading="nearest")
    c = ax.contour(r, z, np.nan_to_num(C, nan=-1), levels=[250, 500, 1000], colors="white", linewidths=1.2)
    ax.clabel(c, fmt="%d g", fontsize=8.5)
    ax.set(xlabel="distance from the base axis [cm]", ylabel="height above the table [cm]", title="Payload the arm can hold all day (simulated)")
    b = f.colorbar(m, ax=ax, pad=0.02)
    b.set_label("grams, capped at 1500")
    b.outline.set_visible(False)
    save(f, "payload")


def backlash(b):
    f, ax = plt.subplots(figsize=(7.2, 3.4))
    for k, col, name in (("single", ORANGE, "one motor"), ("twin", BLUE, "two motors, preloaded")):
        t, y = np.array(b[k]["t"]), np.array(b[k]["deg"])
        ax.plot(t, y, color=col, lw=2, label=f"{name}: {b[k]['span_deg']:.2f}° swing")
    ax.grid(axis="y", color=LINE, lw=0.8)
    ax.legend(frameon=False, loc="upper left", bbox_to_anchor=(0, -0.2), ncol=2)
    ax.set(xlabel="time [s]", ylabel="shoulder angle [°]", title="Pushed back and forth: how far the joint gives (simulated)")
    save(f, "backlash")


def bench(b):
    names = list(b)
    f, ax = plt.subplots(figsize=(7.2, 0.62 * len(names) + 1.1))
    v = [100 * b[n]["passed"] / b[n]["total"] for n in names]
    y = np.arange(len(names))[::-1]
    ax.barh(y, v, height=0.5, color=BLUE)
    for i, n in zip(y, names):
        x = 100 * b[n]["passed"] / b[n]["total"]
        ax.text(x + 1.2, i, f"{b[n]['passed']} / {b[n]['total']}   {b[n]['llm_s_per_call']:.1f} s per call", va="center", fontsize=9)
    ax.set_yticks(y, [n.split(" seed=")[0] + "\nobjects moved and turned" if " seed=" in n else n for n in names])
    ax.tick_params(axis="y", length=0, labelcolor=INK)
    ax.set(xlim=(0, 128), xlabel="tasks done correctly [%]", title="Plain-language tasks by local model (simulated arm)", xticks=[0, 25, 50, 75, 100])
    ax.spines["left"].set_visible(False)
    save(f, "models")


def stress(d):
    import tempfile

    src = Path(tempfile.gettempdir()) / "qarm_fea"
    cases = [("turret", 25), ("upper arm", 30), ("wrist yoke", 25), ("finger", 40)]
    f = plt.figure(figsize=(10, 3.2))
    for i, (n, az) in enumerate(cases):
        z = np.load(src / f"{n.replace(' ', '_')}.npz")
        P, T, vm, U = z["p"], z["t"], z["vm"], z["u"]
        F = np.sort(np.concatenate([T[[0, 1, 2]], T[[0, 1, 3]], T[[0, 2, 3]], T[[1, 2, 3]]], axis=1), axis=0)
        own = np.tile(np.arange(T.shape[1]), 4)
        _, idx, cnt = np.unique(F, axis=1, return_index=True, return_counts=True)
        k = idx[cnt == 1]
        X = (P + U).T[F[:, k].T]
        nrm = np.cross(X[:, 1] - X[:, 0], X[:, 2] - X[:, 0])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
        shade = 0.72 + 0.28 * np.abs(nrm @ np.array([0.45, -0.6, 0.66]))
        c = SEQ(np.clip(vm[own[k]] / 12.5, 0, 1))
        c[:, :3] *= shade[:, None]
        ax = f.add_subplot(1, 4, i + 1, projection="3d", proj_type="persp")
        ax.add_collection3d(Poly3DCollection(X, facecolors=c, edgecolors="none"))
        lo, hi = X.reshape(-1, 3).min(0), X.reshape(-1, 3).max(0)
        mid, h = (lo + hi) / 2, (hi - lo).max() / 2 * 0.82
        ax.set(xlim=(mid[0] - h, mid[0] + h), ylim=(mid[1] - h, mid[1] + h), zlim=(mid[2] - h, mid[2] + h))
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(18, -az - 30)
        ax.set_axis_off()
        ax.set_title(f"{n}\n{d[n]['peak_mpa']} MPa, {d[n]['safety']}× reserve", fontsize=9.5, loc="center", fontweight="normal")
    m = plt.cm.ScalarMappable(cmap=SEQ, norm=plt.Normalize(0, 12.5))
    b = f.colorbar(m, ax=f.axes, shrink=0.7, pad=0.05)
    b.set_label("stress [MPa]; limit used: 25")
    b.outline.set_visible(False)
    f.suptitle("Printed parts with the motors at stall (finite elements)", fontweight="bold", fontsize=12, x=0.12, y=0.99, ha="left")
    save(f, "stress")


def bread(p):
    """Two panels: pour error per target, and what happens as dough gets stiffer."""
    f, (a, b) = plt.subplots(1, 2, figsize=(10.4, 3.9), gridspec_kw=dict(wspace=0.28))
    for jar, col, dx in (("water", BLUE, -5), ("flour", ORANGE, 5)):
        q = [r for r in p["pours"]["rows"] if r["jar"] == jar]
        a.plot([r["set"] + dx for r in q], [r["got"] - r["set"] for r in q], "o", ms=7, mfc=col, mec="white", mew=1, label=jar)
    a.axhline(0, color=SOFT, lw=1)
    a.set(xlabel="asked for [g]", ylabel="error [g]", title="Pouring to a weight (simulated)", ylim=(-12, 12))
    a.grid(axis="y", color=LINE, lw=0.8)
    a.legend(frameon=False, loc="upper left", ncol=2, handletextpad=0.1)
    q = p["stirring"]["rows"]
    good, bad = [r for r in q if r["ok"]], [r for r in q if not r["ok"]]
    b.plot([r["stiffness"] for r in good], [r["seconds"] for r in good], "o-", color=BLUE, lw=2, ms=7, mec="white", mew=1, label="24 turns done")
    b.plot([r["stiffness"] for r in bad], [r["seconds"] for r in bad], "X", color=ORANGE, ms=9, mec="white", mew=1, label="arm gives up and says so")
    b.set(xlabel="drag of the dough on the spoon at 10 cm/s [N]", ylabel="time [s]", title="Stiffer dough, slower spoon (simulated)", ylim=(0, None), xlim=(0, 15))
    b.grid(axis="y", color=LINE, lw=0.8)
    b.legend(frameon=False, loc="upper left")
    save(f, "bread")


def calibration(c):
    f, ax = plt.subplots(figsize=(7.2, 2.7))
    b, a = c["before_mm"], c["after_mm"]
    for i, (p, q) in enumerate(zip(b, a)):
        ax.plot([q, p], [i, i], color=LINE, lw=2, zorder=1)
    ax.scatter(b, range(len(b)), s=60, color=ORANGE, label=f"assembled by eye: {c['mean_before']:.1f} mm on average", zorder=2)
    ax.scatter(a, range(len(a)), s=60, color=BLUE, label=f"after self-calibration: {c['mean_after']:.1f} mm", zorder=2)
    ax.set(xlabel="fingertip position error [mm]", title="The arm calibrates itself with a printed board (simulated)", yticks=[], xlim=(0, None))
    ax.spines["left"].set_visible(False)
    ax.legend(frameon=False, loc="upper left", bbox_to_anchor=(0, -0.24), ncol=2)
    save(f, "calibration")


if __name__ == "__main__":
    p = json.loads((D / "proofs.json").read_text())
    payload(p["payload"])
    backlash(p["backlash"])
    calibration(p["calibration"])
    if "bread" in p:
        bread(p)
    stress(json.loads((D / "fea.json").read_text()))
    if (D / "llm_bench.json").exists():
        bench(json.loads((D / "llm_bench.json").read_text()))
