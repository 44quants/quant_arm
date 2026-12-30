# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Taught motions and demonstration episodes for imitation learning."""

from __future__ import annotations

import json
import re
import time
from pathlib import Path

import numpy as np

from .config import DATA


def _file(name: str) -> Path:
    s = re.sub(r"[^\w-]+", "_", name.strip().lower()).strip("_")
    if not s:
        raise ValueError("give the movement a name")
    return DATA / "motions" / f"{s}.npz"


def save_motion(name: str, arm: str, M: np.ndarray) -> float:
    """Trim the still parts at both ends, smooth the hand tremor, store. Returns its length [s]."""
    v = np.abs(np.diff(M[:, 1:7], axis=0)).max(1) + np.abs(np.diff(M[:, 7])) * 10
    move = np.nonzero(v > 0.002)[0]
    if not len(move):
        raise ValueError("nothing moved, so nothing was learned")
    M = M[max(move[0] - 5, 0) : move[-1] + 6].copy()
    M[:, 0] -= M[0, 0]
    w = np.hanning(17)
    w /= w.sum()
    for k in range(1, 7):
        M[:, k] = np.convolve(np.pad(M[:, k], 8, mode="edge"), w, "valid")
    f = _file(name)
    f.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(f, arm=arm, motion=M)
    return float(M[-1, 0])


def load_motion(name: str):
    f = _file(name)
    if not f.exists():
        have = sorted(p.stem for p in f.parent.glob("*.npz")) if f.parent.exists() else []
        raise ValueError(f"I have not learned '{name}'. Known: {', '.join(have) or 'nothing yet'}")
    d = np.load(f, allow_pickle=False)
    return str(d["arm"]), d["motion"]


class Episodes:
    """Demonstrations: 100 Hz joint state and commands plus camera frames, all on one clock.

    One folder per episode: state.npz (t, q, q_goal, dq, tau, grip), <arm>_<ms>.jpg
    frames and meta.json with the task text and the success label.
    """

    def __init__(self, robot, cameras, root=DATA / "episodes", fps=15):
        self.r, self.cams, self.root, self.every = robot, cameras, Path(root), max(1, round(100 / fps))
        self.rows: dict | None = None

    def start(self, task: str):
        self.dir = self.root / time.strftime("%Y%m%d-%H%M%S")
        self.dir.mkdir(parents=True)
        self.task, self.n = task, 0
        self.rows = {n: [] for n in self.r.arms}
        self.r.runner.hooks.append(self._tick)

    def _tick(self):
        for n, a in self.r.arms.items():
            s = a.state
            self.rows[n].append(np.concatenate([[a.time], s.q, a.q_ref, s.dq, s.tau, [s.grip, a.grip_cmd]]))
        self.n += 1

    def frame(self):
        """Call from the camera thread, about 15 times a second."""
        from .vision import jpeg

        for n, c in self.cams.items():
            t = self.r.arms[n].time
            (self.dir / f"{n}_{round(t * 1000):08d}.jpg").write_bytes(jpeg(c.shoot()))

    def stop(self, success: bool, note=""):
        self.r.runner.hooks.remove(self._tick)
        np.savez_compressed(self.dir / "state.npz", **{k: np.array(v, np.float32) for k, v in self.rows.items()})
        (self.dir / "meta.json").write_text(json.dumps(dict(task=self.task, success=success, note=note, hz=100, columns="t q[6] goal[6] dq[6] tau[6] grip grip_goal", arms=list(self.rows)), indent=1))
        return self.dir
