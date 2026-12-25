"""Collision checking and path planning on a private kinematic scene.

The planner never looks at the simulator: it gets the arms' joint vectors and
a list of perceived objects, so it works the same way on the real robot.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from . import kin, mjcf
from .motion import Unreachable

POOL = 24


@dataclass
class Obj:
    """A perceived object. Units: metres and radians, world frame, pos = centre."""

    name: str
    pos: np.ndarray
    size: np.ndarray  # full extents along its own axes
    yaw: float = 0.0
    kind: str = "box"
    label: str = ""
    held_by: str | None = None
    fixed: bool = False
    info: dict = field(default_factory=dict)

    @property
    def top(self) -> float:
        return float(self.pos[2] + self.size[2] / 2)

    @property
    def bottom(self) -> float:
        return float(self.pos[2] - self.size[2] / 2)

    @property
    def round(self) -> bool:
        return self.kind in ("cylinder", "sphere", "pot")


class Planner:
    def __init__(self, mounts, seed=1):
        pool = [mjcf.Prop(f"obs{i}", "box", (0, 0, -3 - i), (0.01, 0.01, 0.01), fixed=True) for i in range(POOL)]
        self.m = mujoco.MjModel.from_xml_string(mjcf.build(tuple(mounts), pool, visuals=False))
        self.d = mujoco.MjData(self.m)
        self.mounts = {m.name: m for m in mounts}
        self.qadr = {n: np.array([self.m.joint(f"{n}_j{i}").qposadr[0] for i in range(1, 7)]) for n in self.mounts}
        self.jadr = {n: np.array([self.m.joint(f"{n}_{k}").qposadr[0] for k in ("ja", "jb")]) for n in self.mounts}
        self.root = {n: self.m.body(f"{n}_base").id for n in self.mounts}
        self.slot = [(self.m.body(f"obs{i}").id, self.m.geom(f"obs{i}_g").id) for i in range(POOL)]
        self.names: dict[int, str] = {}
        self.held: dict[str, tuple] = {}  # arm -> (slot body, R_tool_obj, p_tool_obj)
        self.ignore: set[int] = set()
        self.rng = np.random.default_rng(seed)

    # ---- scene ------------------------------------------------------------------
    def update(self, joints: dict, objs, ignore=(), held=None):
        """joints: arm -> (q, jaw opening). held: arm -> (name, R, p) in the TCP frame."""
        held = held or {}
        for n, (q, grip) in joints.items():
            self.d.qpos[self.qadr[n]] = q
            self.d.qpos[self.jadr[n]] = grip / 2
        self.names, self.ignore, self.held = {}, set(), {}
        k = 0
        for o in objs:
            hx, hy, hz = np.maximum(np.asarray(o.size) / 2, 0.001)
            parts = [((0, 0, 0), (hx, hy, hz))]
            if o.kind == "tray":  # hollow: floor and four walls
                t = 0.0025
                parts = [((0, 0, -hz + t), (hx, hy, t)), ((hx, 0, 0), (t, hy, hz)), ((-hx, 0, 0), (t, hy, hz)),
                         ((0, hy, 0), (hx, t, hz)), ((0, -hy, 0), (hx, t, hz))]
            for c, h in parts:
                if k >= POOL:
                    break
                b, gid = self.slot[k]
                k += 1
                self.m.geom_size[gid] = h
                self.m.geom_rbound[gid] = float(np.linalg.norm(h))
                self.m.geom_aabb[gid, 3:] = h
                self.m.body_pos[b] = np.asarray(o.pos) + kin.rz(o.yaw) @ c
                self.m.body_quat[b] = (np.cos(o.yaw / 2), 0, 0, np.sin(o.yaw / 2))
                self.names[b] = o.name
                if o.name in ignore:
                    self.ignore.add(b)
                for arm, (nm, R, p) in held.items():
                    if nm == o.name:
                        self.held[arm] = (b, R, p)
        for b, _ in self.slot[k:]:
            self.m.body_pos[b] = (0, 0, -3 - b)

    def hit(self, arm: str, q, margin=0.0) -> str | None:
        """Name of the first forbidden contact at joint vector q, else None."""
        self.d.qpos[self.qadr[arm]] = q
        h = self.held.get(arm)
        if h:
            p, R = self.tcp(arm, q)
            self.m.body_pos[h[0]] = p + R @ h[2]
            mujoco.mju_mat2Quat(self.m.body_quat[h[0]], (R @ h[1]).flatten())
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        mujoco.mj_collision(self.m, self.d)
        root = self.root[arm]
        for c in self.d.contact[: self.d.ncon]:
            b = [int(self.m.geom_bodyid[c.geom1]), int(self.m.geom_bodyid[c.geom2])]
            mine = [self.m.body_rootid[x] == root for x in b]
            grip = [bool(h) and x == h[0] for x in b]
            if not any(mine) and not any(grip):
                continue
            if any(x in self.ignore and not g for x, g in zip(b, grip)):
                continue
            if any(grip) and (any(mine) or c.dist > -0.003):
                continue
            if c.dist > -1e-4 - margin:
                continue
            nm = [self.names.get(x) or self.m.body(x).name for x in b]
            if all(mine) and all("jaw" in n or n.endswith("_tool") for n in nm):
                continue
            if "world" in nm and f"{arm}_base" in nm:
                continue
            other = [("the table" if n == "world" else n) for n, x in zip(nm, mine) if not x]
            return other[0] if other else "itself"
        return None

    def tcp(self, arm, q):
        """World pose of the TCP."""
        m = self.mounts[arm]
        p, R = kin.fk(q)
        B = kin.rz(np.radians(m.yaw))
        return np.asarray(m.pos) + B @ p, B @ R

    def ik(self, arm, p, R, near=None) -> list[np.ndarray]:
        """Collision-unaware joint solutions for a world pose, nearest first."""
        m = self.mounts[arm]
        B = kin.rz(np.radians(m.yaw)).T
        near = kin.HOME if near is None else near
        return sorted(kin.ik_all(B @ (np.asarray(p) - m.pos), B @ R, margin=0.02), key=lambda q: float(np.sum(kin.WEIGHT * np.abs(q - near))))

    # ---- paths --------------------------------------------------------------------
    def edge(self, arm, a, b, res=0.05) -> str | None:
        n = max(1, int(np.ceil(np.abs(b - a).max() / res)))
        for k in range(1, n + 1):
            h = self.hit(arm, a + (b - a) * k / n)
            if h:
                return h
        return None

    def path_hit(self, arm, pts) -> str | None:
        for a, b in zip(pts, pts[1:]):
            h = self.edge(arm, np.asarray(a), np.asarray(b))
            if h:
                return h
        return None

    def connect(self, arm, q0, q1, iters=2500) -> list[np.ndarray]:
        """Collision-free waypoints from q0 to q1: straight, else RRT-Connect + shortcuts."""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        h = self.hit(arm, q1)
        if h:
            raise Unreachable(f"target pose touches {h}")
        if self.edge(arm, q0, q1) is None:
            return [q0, q1]
        A, B = [(q0, -1)], [(q1, -1)]
        W = np.array([1.0, 1.0, 0.8, 0.4, 0.4, 0.2])
        step = 0.35

        def extend(tree, target):
            pts = np.array([t[0] for t in tree])
            i = int(np.argmin(np.sum((W * (pts - target)) ** 2, axis=1)))
            q, d = tree[i][0], target - tree[i][0]
            L = float(np.abs(d).max())
            n = target if L <= step else q + d * step / L
            if self.edge(arm, q, n) is None:
                tree.append((n, i))
                return n, L <= step
            return None, False

        def trace(tree):
            out, i = [], len(tree) - 1
            while i >= 0:
                out.append(tree[i][0])
                i = tree[i][1]
            return out

        swapped = False
        for _ in range(iters):
            r = self.rng.uniform(kin.LO, kin.HI) if self.rng.random() > 0.15 else kin.HOME + self.rng.normal(0, 0.5, 6)
            r = np.clip(r, kin.LO, kin.HI)
            n, _ = extend(A, r)
            if n is not None:
                while True:
                    k, reached = extend(B, n)
                    if k is None:
                        break
                    if reached:
                        path = trace(A)[::-1] + trace(B)[1:]
                        return self._shorten(arm, path[::-1] if swapped else path)
            A, B, swapped = B, A, not swapped
        raise Unreachable("no collision-free path found")

    def _shorten(self, arm, path, tries=150):
        path = list(path)
        for _ in range(tries):
            if len(path) < 3:
                break
            i, j = sorted(self.rng.integers(0, len(path), 2))
            if j - i >= 2 and self.edge(arm, path[i], path[j]) is None:
                path = path[: i + 1] + path[j:]
        return path
