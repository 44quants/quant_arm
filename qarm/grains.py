# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Flour, water and dough as particles, coupled to the MuJoCo world.

Position-based dynamics: a few thousand contacts per step in compiled code, where a rigid-body
engine would crawl. Containers push the particles; the particles push back with the same impulse,
so a full jar is heavy in the gripper and the scale under the bowl reads what really lies in it.
"""

from __future__ import annotations

import math

import numpy as np
from numba import njit

G = 9.81
FLOUR, WATER, SALT = 0, 1, 2


@njit(cache=True, fastmath=True)
def _steps(x, v, r, m, kind, wet, C0, R0, C1, R1, dim, tip0, tip1, tip_r, n, h, iters, F, T, Ft, coh, mu):
    """n substeps of length h. C, R: container poses at both ends of the tick. dim: radius, height, wall."""
    N, K = len(x), len(C0)
    cell = 2.3 * r.max()
    NX = 64
    head = np.full(NX * NX * NX, -1, np.int64)
    nxt = np.empty(N, np.int64)
    cid = np.empty(N, np.int64)
    p = np.empty_like(x)
    pi, pj = np.empty(N * 24, np.int64), np.empty(N * 24, np.int64)
    for s in range(n):
        u = (s + 1.0) / n
        u0 = s / n
        C, Cp = C0 + (C1 - C0) * u, C0 + (C1 - C0) * u0
        Rm, Rp = R0 + (R1 - R0) * u, R0 + (R1 - R0) * u0
        tip, tipp = tip0 + (tip1 - tip0) * u, tip0 + (tip1 - tip0) * u0
        for i in range(N):
            v[i, 2] -= G * h
            for k in range(3):
                p[i, k] = x[i, k] + v[i, k] * h
            a = int(p[i, 0] / cell + 20) % NX
            b = int(p[i, 1] / cell + 32) % NX
            c = int(p[i, 2] / cell + 2) % NX
            cid[i] = (a * NX + b) * NX + c
            nxt[i] = head[cid[i]]
            head[cid[i]] = i
        np_ = 0
        for i in range(N):
            c0 = cid[i]
            a0, b0, z0 = c0 // (NX * NX), (c0 // NX) % NX, c0 % NX
            for da in (-1, 0, 1):
                for db in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        j = head[(((a0 + da) % NX) * NX + (b0 + db) % NX) * NX + (z0 + dz) % NX]
                        while j >= 0:
                            if j > i and np_ < len(pi):
                                d = 0.0
                                for k in range(3):
                                    d += (p[i, k] - p[j, k]) ** 2
                                if d < (1.25 * (r[i] + r[j])) ** 2:
                                    pi[np_], pj[np_] = i, j
                                    np_ += 1
                            j = nxt[j]
        for i in range(N):
            head[cid[i]] = -1
        for it in range(iters):
            for q in range(np_):
                i, j = pi[q], pj[q]
                d0, d1, d2 = p[i, 0] - p[j, 0], p[i, 1] - p[j, 1], p[i, 2] - p[j, 2]
                L = math.sqrt(d0 * d0 + d1 * d1 + d2 * d2) + 1e-9
                gap = L - r[i] - r[j]
                wi, wj = m[j] / (m[i] + m[j]), m[i] / (m[i] + m[j])
                if gap > 0:
                    if it == 0 and gap < 0.25 * r[i]:  # stickiness: flour a little, dough a lot
                        w = min(wet[i], wet[j])
                        ci = coh[kind[i]] if kind[i] == kind[j] else 0.0
                        s_ = min(max(ci, 14.0 * w * (1.6 - w)) * h * h, gap)
                        d0, d1, d2 = d0 / L * s_, d1 / L * s_, d2 / L * s_
                        p[i, 0] -= d0 * wi; p[i, 1] -= d1 * wi; p[i, 2] -= d2 * wi
                        p[j, 0] += d0 * wj; p[j, 1] += d1 * wj; p[j, 2] += d2 * wj
                    continue
                d0, d1, d2 = d0 / L, d1 / L, d2 / L
                p[i, 0] -= gap * d0 * wi; p[i, 1] -= gap * d1 * wi; p[i, 2] -= gap * d2 * wi
                p[j, 0] += gap * d0 * wj; p[j, 1] += gap * d1 * wj; p[j, 2] += gap * d2 * wj
                f = min(mu[kind[i]], mu[kind[j]])
                f = max(f, 0.8 * min(wet[i], wet[j]))
                if f > 0:
                    e0 = (p[i, 0] - x[i, 0]) - (p[j, 0] - x[j, 0])
                    e1 = (p[i, 1] - x[i, 1]) - (p[j, 1] - x[j, 1])
                    e2 = (p[i, 2] - x[i, 2]) - (p[j, 2] - x[j, 2])
                    en = e0 * d0 + e1 * d1 + e2 * d2
                    e0, e1, e2 = e0 - en * d0, e1 - en * d1, e2 - en * d2
                    en = math.sqrt(e0 * e0 + e1 * e1 + e2 * e2) + 1e-12
                    c = min(1.0, -gap * f / en)
                    p[i, 0] -= c * e0 * wi; p[i, 1] -= c * e1 * wi; p[i, 2] -= c * e2 * wi
                    p[j, 0] += c * e0 * wj; p[j, 1] += c * e1 * wj; p[j, 2] += c * e2 * wj
                if it == 0 and wet[i] != wet[j]:  # water soaks into flour, dough evens out when kneaded
                    rel = 0.0
                    for k in range(3):
                        rel += (v[i, k] - v[j, k]) ** 2
                    dw = (wet[j] - wet[i]) * min(0.5, (0.006 + 11.0 * max(math.sqrt(rel) - 0.02, 0.0)) * h)
                    wet[i] += dw * wi
                    wet[j] -= dw * wj
            for i in range(N):
                for c in range(K):
                    q0, q1, q2 = p[i, 0] - C[c, 0], p[i, 1] - C[c, 1], p[i, 2] - C[c, 2]
                    Rc, H, t = dim[c, 0], dim[c, 1], dim[c, 2]
                    if q0 * q0 + q1 * q1 + q2 * q2 > (Rc + H + 0.03) ** 2:
                        continue
                    a = Rm[c, 0, 0] * q0 + Rm[c, 1, 0] * q1 + Rm[c, 2, 0] * q2
                    b = Rm[c, 0, 1] * q0 + Rm[c, 1, 1] * q1 + Rm[c, 2, 1] * q2
                    z = Rm[c, 0, 2] * q0 + Rm[c, 1, 2] * q1 + Rm[c, 2, 2] * q2
                    rho = math.sqrt(a * a + b * b) + 1e-9
                    n0 = n1 = n2 = 0.0
                    ri = r[i]
                    if z >= H:  # the rim, a circle
                        er, ez = rho - Rc - t / 2, z - H
                        L = math.sqrt(er * er + ez * ez) + 1e-9
                        dp = ri + t / 2 - L
                        if dp <= 0:
                            continue
                        n0, n1, n2 = er / L * a / rho * dp, er / L * b / rho * dp, ez / L * dp
                    elif z > -ri - t:
                        if rho < Rc + t / 2 and z > -t:
                            if rho + ri > Rc:
                                dp = rho + ri - Rc
                                n0, n1 = -a / rho * dp, -b / rho * dp
                            if z < ri:
                                n2 = ri - z
                        elif z > 0 and rho - ri < Rc + t:
                            dp = Rc + t + ri - rho
                            n0, n1 = a / rho * dp, b / rho * dp
                        elif rho < Rc + t:
                            n2 = -(z + t + ri)
                    dp = math.sqrt(n0 * n0 + n1 * n1 + n2 * n2)
                    if dp < 1e-12:
                        continue
                    # friction against the moving wall
                    f = max(mu[kind[i]] * 0.7, 0.9 * wet[i])
                    a0 = Cp[c, 0] + Rp[c, 0, 0] * a + Rp[c, 0, 1] * b + Rp[c, 0, 2] * z
                    b0 = Cp[c, 1] + Rp[c, 1, 0] * a + Rp[c, 1, 1] * b + Rp[c, 1, 2] * z
                    c0_ = Cp[c, 2] + Rp[c, 2, 0] * a + Rp[c, 2, 1] * b + Rp[c, 2, 2] * z
                    N0 = Rm[c, 0, 0] * n0 + Rm[c, 0, 1] * n1 + Rm[c, 0, 2] * n2
                    N1 = Rm[c, 1, 0] * n0 + Rm[c, 1, 1] * n1 + Rm[c, 1, 2] * n2
                    N2 = Rm[c, 2, 0] * n0 + Rm[c, 2, 1] * n1 + Rm[c, 2, 2] * n2
                    s0, s1, s2 = (p[i, 0] - x[i, 0]) - (C[c, 0] + Rm[c, 0, 0] * a + Rm[c, 0, 1] * b + Rm[c, 0, 2] * z - a0), \
                                 (p[i, 1] - x[i, 1]) - (C[c, 1] + Rm[c, 1, 0] * a + Rm[c, 1, 1] * b + Rm[c, 1, 2] * z - b0), \
                                 (p[i, 2] - x[i, 2]) - (C[c, 2] + Rm[c, 2, 0] * a + Rm[c, 2, 1] * b + Rm[c, 2, 2] * z - c0_)
                    en = (s0 * N0 + s1 * N1 + s2 * N2) / (dp * dp)
                    s0, s1, s2 = s0 - en * N0, s1 - en * N1, s2 - en * N2
                    en = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2) + 1e-12
                    k_ = min(1.0, f * dp / en)
                    N0, N1, N2 = N0 - k_ * s0, N1 - k_ * s1, N2 - k_ * s2
                    p[i, 0] += N0; p[i, 1] += N1; p[i, 2] += N2
                    g_ = m[i] / (h * h) / n  # reaction, averaged over the tick
                    F[c, 0] -= N0 * g_; F[c, 1] -= N1 * g_; F[c, 2] -= N2 * g_
                    l0, l1, l2 = p[i, 0] - C[c, 0], p[i, 1] - C[c, 1], p[i, 2] - C[c, 2]
                    T[c, 0] -= (l1 * N2 - l2 * N1) * g_; T[c, 1] -= (l2 * N0 - l0 * N2) * g_; T[c, 2] -= (l0 * N1 - l1 * N0) * g_
                if tip_r > 0:
                    d0, d1, d2 = p[i, 0] - tip[0], p[i, 1] - tip[1], (p[i, 2] - tip[2]) * 0.6
                    L = math.sqrt(d0 * d0 + d1 * d1 + d2 * d2) + 1e-9
                    dp = r[i] + tip_r - L
                    if dp > 0:
                        d0, d1, d2 = d0 / L * dp, d1 / L * dp, d2 / L * dp
                        p[i, 0] += d0; p[i, 1] += d1; p[i, 2] += d2
                        g_ = m[i] / (h * h) / n
                        Ft[0] -= d0 * g_; Ft[1] -= d1 * g_; Ft[2] -= d2 * g_
                if p[i, 2] < r[i]:
                    p[i, 2] = r[i]
                    p[i, 0], p[i, 1] = x[i, 0], x[i, 1]
        for i in range(N):
            for k in range(3):
                w = (p[i, k] - x[i, k]) / h
                v[i, k] = min(max(w, -3.0), 3.0) * (1.0 - 1.5 * h)
                x[i, k] = p[i, k]


class Grains:
    """All loose material of one scene."""

    MU = np.array([0.55, 0.0, 0.45])
    COH = np.array([5.0, 2.0, 0.0])  # m/s2 between touching particles: flour clumps

    def __init__(self, world, fills, seed=0, grain_g=1.0):
        """fills: (container prop name, 'flour' | 'water' | 'salt', grams)."""
        self.w = world
        rng = np.random.default_rng(seed)
        self.boxes = [p for p in world.props if p.kind in ("jar", "bowl")]
        self.dim = np.array([(p.size[0], 2 * p.size[1] - 0.003, 0.003) for p in self.boxes])
        self.bid = np.array([world.model.body(p.name).id for p in self.boxes])
        self.base = np.array([[0, 0, -p.size[1] + 0.003] for p in self.boxes])  # inner floor in body coordinates
        self.idx = {p.name: i for i, p in enumerate(self.boxes)}
        x, k, ms, rs = [], [], [], []
        C, R = self._poses()
        level = np.zeros(len(self.boxes))
        for name, what, grams in fills:
            kk = dict(flour=FLOUR, water=WATER, salt=SALT)[what]
            gm = grain_g if what != "salt" else 0.5
            rad = (gm * 1e-6 * {FLOUR: 1.0 / 0.95, WATER: 0.64, SALT: 0.55}[kk] * 3 / 4 / math.pi) ** (1 / 3)
            c = self.idx[name]
            Rc, a = self.dim[c, 0] - rad * 1.05, rad * 2.02
            layer = [(i * a + (j % 2) * a / 2, j * a * 0.87) for i in range(-30, 31) for j in range(-30, 31)]
            layer = [q for q in layer if math.hypot(*q) < Rc]
            count = round(grams / gm)
            for n in range(count):
                q = layer[n % len(layer)]
                x.append(C[c] + R[c] @ np.array([*q, level[c] + rad * 1.02 + (n // len(layer)) * a * 0.92]) + rng.normal(0, 1e-5, 3))
                k.append(kk), ms.append(gm / 1000), rs.append(rad)
            level[c] += (count // len(layer) + 1) * a * 0.92 + rad
        self.x, self.kind = np.array(x), np.array(k)
        self.v = np.zeros_like(self.x)
        self.m, self.r = np.array(ms), np.array(rs)
        self.wet = (self.kind == WATER).astype(float)
        self.C, self.R = C, R
        self.spoon = next((p for p in world.props if p.kind == "spoon"), None)
        self.sid = world.model.body(self.spoon.name).id if self.spoon else 0
        self.tip = self._tip()
        self.force = np.zeros((len(self.boxes), 3))
        self.vtip = np.zeros(3)
        self.drag = 0.0  # N, last force of the dough on the spoon
        self.stiff = 5.0  # N, resistance of finished dough to the spoon at 10 cm/s: ASSUMED, see docs

    def _poses(self):
        d = self.w.data
        R = d.xmat[self.bid].reshape(-1, 3, 3).copy()
        return d.xpos[self.bid] + np.einsum("nij,nj->ni", R, self.base), R

    def _tip(self):
        if not self.spoon:
            return np.zeros(3)
        d = self.w.data
        return d.xpos[self.sid] + d.xmat[self.sid].reshape(3, 3) @ [0, 0, -self.spoon.size[2] + 0.012]

    def inside(self, name) -> np.ndarray:
        """Mask of particles inside a container."""
        c = self.idx[name]
        q = (self.x - self.C[c]) @ self.R[c]
        return (np.hypot(q[:, 0], q[:, 1]) < self.dim[c, 0] + 0.002) & (q[:, 2] > -0.004) & (q[:, 2] < self.dim[c, 1])

    def grams(self, name, kind=None) -> float:
        k = self.inside(name)
        return float(self.m[k if kind is None else k & (self.kind == kind)].sum() * 1000)

    def spilled(self) -> float:
        z = self.x[:, 2] < 0.02
        for p in self.boxes:
            z &= ~self.inside(p.name)
        return float(self.m[z].sum() * 1000)

    def unmixed(self, name) -> float:
        """0 = every crumb has the same moisture, 1 = flour and water apart."""
        k = self.inside(name)
        if k.sum() < 10:
            return 1.0
        w, m = self.wet[k], self.m[k]
        a = float((w * m).sum() / m.sum())
        return float(math.sqrt((m * (w - a) ** 2).sum() / m.sum()) / math.sqrt(max(a * (1 - a), 1e-9)))

    def step(self, dt=0.01):
        C, R = self._poses()
        tip = self._tip()
        F, T, Ft = np.zeros_like(C), np.zeros_like(C), np.zeros(3)
        _steps(self.x, self.v, self.r, self.m, self.kind, self.wet, self.C, self.R, C, R, self.dim, self.tip, tip, 0.016 if self.spoon else 0.0,
               4, dt / 4, 5, F, T, Ft, self.COH, self.MU)
        d = self.w.data
        com = d.xipos[self.bid]
        self.force = 0.6 * self.force + 0.4 * F
        d.xfrc_applied[self.bid, :3] = np.clip(self.force, -20, 20)
        d.xfrc_applied[self.bid, 3:] = np.clip(T + np.cross(C - com, F), -2, 2) * 0.4 + d.xfrc_applied[self.bid, 3:] * 0.6
        if self.spoon:
            d.xfrc_applied[self.sid] = 0
            # the spoon weighs 70 g: friction from its momentary speed would make it rattle, so use a 0.1 s mean
            self.vtip += 0.1 * ((tip - self.tip) / dt - self.vtip)
            v = self.vtip
            sp = float(np.linalg.norm(v))
            near = np.linalg.norm(self.x - tip, axis=1) < 0.04
            self.drag = 0.0
            push = np.clip(Ft, -15, 15)
            d.xfrc_applied[self.sid, :3] = push
            d.xfrc_applied[self.sid, 3:] = np.cross(tip - d.xipos[self.sid], push)
            self.push = float(np.linalg.norm(push))
            if near.sum() > 6 and sp > 1e-4:
                dough = float(np.mean(np.clip(self.wet[near] * (1 - self.wet[near]) * 4.2, 0, 1)))
                self.drag = self.stiff * dough * min(near.sum() / 60, 1) * (sp / 0.1) ** 0.35 * min(sp / 0.004, 1)
                f = -v / sp * self.drag
                arm = tip - d.xipos[self.sid]
                d.xfrc_applied[self.sid, :3] += f
                d.xfrc_applied[self.sid, 3:] += np.cross(arm, f)
        self.C, self.R, self.tip = C, R, tip


class SimScale:
    """Load cell under the platform: 10 readings a second, 0.15 s old, 0.5 g of noise."""

    def __init__(self, world, name="scale", seed=0):
        self.w, self.rng = world, np.random.default_rng(seed)
        self.body = world.model.body(name).id
        self.buf, self.out, self.n = [], 0.0, 0

    def tick(self):
        import mujoco

        d, m = self.w.data, self.w.model
        f, c6 = 0.0, np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            a, b = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if self.body in (a, b) and a != b:
                mujoco.mj_contactForce(m, d, i, c6)
                fw = c.frame.reshape(3, 3).T @ c6[:3]
                f += fw[2] if b == self.body else -fw[2]
        self.buf = [*self.buf[-24:], f / G * 1000]
        self.n += 1
        if self.n % 10 == 0:
            self.out = abs(float(np.mean(self.buf[:15]))) + float(self.rng.normal(0, 0.5))

    def __call__(self) -> float:
        return self.out
