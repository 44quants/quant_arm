"""Collision checking and path planning on a kinematic copy of the scene."""

from __future__ import annotations

import numpy as np

import mujoco

from . import kin
from .motion import Unreachable


class Planner:
    """Checks whole paths for one arm while every other body stays where it is."""

    def __init__(self, model, name: str, seed=1):
        self.m, self.name = model, name
        self.d = mujoco.MjData(model)
        self.qadr = np.array([model.joint(f"{name}_j{i}").qposadr[0] for i in range(1, 7)])
        self.rng = np.random.default_rng(seed)
        root = model.body(f"{name}_base").id
        self.mine = {b for b in range(model.nbody) if self._root(b) == root}
        self.ignore: set[int] = set()  # bodies the arm may touch (grasp target, held object)

    def _root(self, b):
        return self.m.body_rootid[b]

    def sync(self, qpos):
        self.d.qpos[:] = qpos

    def allow(self, *bodies):
        self.ignore = {self.m.body(b).id for b in bodies if b}

    def hit(self, q) -> str | None:
        """Name of the first forbidden contact at joint vector q, else None."""
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        mujoco.mj_collision(self.m, self.d)
        for c in self.d.contact[: self.d.ncon]:
            b1, b2 = self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]
            a, b = b1 in self.mine, b2 in self.mine
            if not (a or b) or b1 in self.ignore or b2 in self.ignore or c.dist > -1e-4:
                continue
            names = [mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY, x) for x in (b1, b2)]
            if a and b and all("jaw" in n or n.endswith("_tool") for n in names):
                continue
            base = f"{self.name}_base"
            if base in names and "world" in names:
                continue
            return " / ".join("table" if n == "world" else n for n in names)
        return None

    def edge(self, a, b, res=0.05) -> str | None:
        n = max(1, int(np.ceil(np.abs(b - a).max() / res)))
        for k in range(1, n + 1):
            h = self.hit(a + (b - a) * k / n)
            if h:
                return h
        return None

    def path_hit(self, pts) -> str | None:
        for a, b in zip(pts, pts[1:]):
            h = self.edge(np.asarray(a), np.asarray(b))
            if h:
                return h
        return None

    def connect(self, q0, q1, iters=2500) -> list[np.ndarray]:
        """Collision-free waypoints from q0 to q1: straight, else RRT-Connect + shortcuts."""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        h = self.hit(q1)
        if h:
            raise Unreachable(f"target pose collides: {h}")
        if self.edge(q0, q1) is None:
            return [q0, q1]
        A, B = [(q0, -1)], [(q1, -1)]
        W = np.array([1.0, 1.0, 0.8, 0.4, 0.4, 0.2])
        step = 0.35

        def extend(tree, target):
            i = min(range(len(tree)), key=lambda k: float(np.sum((W * (tree[k][0] - target)) ** 2)))
            q = tree[i][0]
            d = target - q
            L = np.abs(d).max()
            n = target if L <= step else q + d * step / L
            if self.edge(q, n) is None:
                tree.append((n, i))
                return n, L <= step
            return None, False

        def trace(tree, i):
            out = []
            while i >= 0:
                out.append(tree[i][0])
                i = tree[i][1]
            return out

        swapped = False
        for it in range(iters):
            r = q1 if it % 10 == 0 and not swapped else self.rng.uniform(kin.LO, kin.HI)
            n, _ = extend(A, r)
            if n is not None:
                while True:
                    k, reached = extend(B, n)
                    if k is None:
                        break
                    if reached:
                        pa, pb = trace(A, len(A) - 1), trace(B, len(B) - 1)
                        path = pa[::-1] + pb[1:]
                        return self._shorten(path[::-1] if swapped else path)
            A, B, swapped = B, A, not swapped
        raise Unreachable("no collision-free path found")

    def _shorten(self, path, tries=120):
        path = list(path)
        for _ in range(tries):
            if len(path) < 3:
                break
            i, j = sorted(self.rng.integers(0, len(path), 2))
            if j - i >= 2 and self.edge(path[i], path[j]) is None:
                path = path[: i + 1] + path[j:]
        return path
