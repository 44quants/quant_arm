# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Reproducible engineering evidence. Writes docs/data/proofs.json.

    uv run python -m qarm.proofs            (about 5 minutes)
    uv run --group cad python hardware/cad/plots.py
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from . import geometry as g
from . import kin, mjcf
from .arm import Arm, Runner
from .motion import Trajectory
from .sim import SimWorld

OUT = Path("docs/data/proofs.json")
RATED = np.array([j.rated_nm for j in g.JOINTS])
PEAK = np.array([j.peak_nm for j in g.JOINTS]) * mjcf.TORQUE_LIMIT


# ---- 1. payload over the workspace ---------------------------------------------------
def payload():
    """Largest mass [g] the arm holds for ever (rated torque) and briefly (60 % of peak)."""
    a = Arm(SimWorld(visuals=False).backends["a1"])
    rs, zs = np.arange(0.08, 0.541, 0.02), np.arange(0.0, 0.561, 0.02)
    cont, brief = np.full((len(zs), len(rs)), np.nan), np.full((len(zs), len(rs)), np.nan)
    for i, z in enumerate(zs):
        for j, r in enumerate(rs):
            for pitch in range(40, 181, 10):
                for q in kin.ik_all([r, 0, z], kin.tool_rotation(pitch, 0)):
                    t0 = a.gravity(q, 0.0)
                    per = a.gravity(q, 1.0) - t0  # Nm per kg

                    def cap(lim):
                        with np.errstate(divide="ignore", invalid="ignore"):
                            m = np.where(np.abs(per) < 1e-6, np.inf, (np.sign(per) * lim - np.sign(per) * np.sign(per) * t0) / per)
                        if np.any(np.abs(t0) > lim):
                            return np.nan
                        return min(float(np.min(m)), 1.5) * 1000

                    cont[i, j], brief[i, j] = np.fmax(cont[i, j], cap(RATED)), np.fmax(brief[i, j], cap(PEAK * 0.6))
    at = lambda M, r, z: float(M[int(round(z / 0.02)), int(round((r - 0.08) / 0.02))])  # noqa: E731
    table = [dict(reach_cm=round(r * 100), continuous_g=round(at(cont, r, 0.1)), brief_g=round(at(brief, r, 0.1))) for r in (0.2, 0.3, 0.4, 0.5)]
    return dict(r=rs.round(3).tolist(), z=zs.round(3).tolist(), continuous=np.nan_to_num(cont, nan=-1).round().tolist(), brief=np.nan_to_num(brief, nan=-1).round().tolist(), at_10cm_height=table)


# ---- 2. backlash: one motor against two preloaded ones -------------------------------
def _dead(x, half):
    return x - half if x > half else x + half if x < -half else 0.0


def drive(n, preload_deg, T=4.0, dt=2.5e-5):
    """Time simulation of joint J2: motor - gearbox play - encoder shaft - gear play - arm.

    The arm swings slowly through its balance point while a finger-tip force
    wiggles it, so the load on the teeth keeps changing sign.
    """
    j = g.JOINTS[1]
    N, r = j.ratio, []
    box, mesh = math.radians(g.SERVO_BACKLASH_DEG) / 2, 0.12 / 15.0 / 2  # half plays: measured gearbox, 0.12 mm printed mesh
    Km, Kg = 260.0, 420.0  # Nm/rad: gearbox and tooth stiffness at the servo shaft
    Im, Is, Ia = 0.028, 4e-5, 0.16
    kp, kd = mjcf.SERVO_KP, 0.62
    off = [math.radians(preload_deg), -math.radians(preload_deg)][:n] if n == 2 else [0.0]
    m, mv, s, sv = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    a = av = 0.0
    out = []
    for k in range(int(T / dt)):
        t = k * dt
        goal = 0.0  # hold still
        load = 0.55 * math.sin(2 * math.pi * 0.5 * t) + 0.25 * math.sin(2 * math.pi * 1.7 * t)  # Nm at the joint
        ta = load - 0.15 * av
        for i in range(n):
            tb = Km * _dead(m[i] - s[i], box) + 0.12 * (mv[i] - sv[i]) * (abs(m[i] - s[i]) > box)
            tg = Kg * _dead(s[i] - a * N, mesh) + 0.02 * (sv[i] - av * N) * (abs(s[i] - a * N) > mesh)
            u = kp * (goal + off[i] - s[i]) - kd * mv[i]
            u = max(-2.5, min(2.5, u)) - 0.052 * math.tanh(mv[i] / 0.02)
            mv[i] += (u - tb) / Im * dt
            sv[i] += (tb - tg - 0.004 * sv[i]) / Is * dt
            m[i] += mv[i] * dt
            s[i] += sv[i] * dt
            ta += tg * N
        av += ta / Ia * dt
        a += av * dt
        if k % 80 == 0:
            out.append((t, math.degrees(a), load))
    o = np.array(out)
    tail = o[o[:, 0] > 1.0]
    span = float(np.ptp(tail[:, 1]))
    r = dict(t=o[:, 0].round(4).tolist()[::4], deg=o[:, 1].round(4).tolist()[::4], span_deg=round(span, 3), tip_mm=round(math.radians(span) * g.REACH, 2))
    return r


def backlash():
    return dict(single=drive(1, 0.0), twin_no_preload=drive(2, 0.0), twin=drive(2, 0.5))


# ---- 3. work cycle: heat, current, reliability ----------------------------------------
def cycles(n=100, noise=0.0015, seed=5, speed=1.0):
    """Random pick-and-place without a language model: success, torque, current, temperature."""
    from .robot import sim_robot

    rng = np.random.default_rng(seed)
    ok, fails, t_all, amps, lead, tq2, track = 0, [], 0.0, [], [], np.zeros(6), []
    kinds = [("box", (0.015, 0.015, 0.015), 0.03), ("box", (0.011, 0.028, 0.012), 0.04), ("cylinder", (0.016, 0.03), 0.06), ("pot", (0.027, 0.03), 0.12), ("sphere", (0.021,), 0.04), ("box", (0.02, 0.02, 0.04), 0.25)]
    count = 0
    for k in range(n):
        kind, size, mass = kinds[k % len(kinds)]
        h = size[0] if kind == "sphere" else size[-1]
        a0, r0, a1, r1 = rng.uniform(-1.2, 1.2), rng.uniform(0.19, 0.36), rng.uniform(-1.2, 1.2), rng.uniform(0.20, 0.34)
        if abs(a1 - a0) < 0.35:
            a1 = a0 + 0.5 if a0 < 0 else a0 - 0.5
        p0, p1 = (r0 * math.cos(a0), r0 * math.sin(a0)), (r1 * math.cos(a1), r1 * math.sin(a1))
        r = sim_robot((mjcf.Mount("a1"),), [mjcf.Prop("item", kind, (*p0, h), size, mass=mass, yaw=float(rng.uniform(0, 90)))], noise=noise, visuals=False, seed=int(rng.integers(1e6)))
        arm = r.arms["a1"]
        arm.scale = speed

        def probe():
            nonlocal tq2, count
            s = arm.state
            f = np.abs(s.tau) / PEAK * mjcf.TORQUE_LIMIT  # fraction of stall
            n_s = np.array([len(j.servos) for j in g.JOINTS])
            per = n_s * (g.STALL_A - g.IDLE_A) * f * np.maximum(f, np.abs(s.dq) / np.radians([j.max_dps for j in g.JOINTS]) + f * 0.3)
            amps.append(float(per.sum()) + 10 * g.IDLE_A)
            lead.append((float(per[:2].sum()) + 4 * g.IDLE_A, float(per[2:].sum()) + 6 * g.IDLE_A))  # servos 1-4, 5-10
            tq2 = tq2 + (s.tau / RATED) ** 2
            count += 1
            if arm.mode == "traj":
                track.append(float(np.degrees(np.abs(s.q - arm.q_ref).max())))

        r.runner.hooks.append(probe)
        t0 = r.world.t
        a = r.do("pick", name="item")
        b = r.do("place", x=p1[0] * 100, y=p1[1] * 100) if a["ok"] else a
        r.runner.wait(0.3)
        q = r.world.pose("item")[0]
        good = b["ok"] and np.hypot(q[0] - p1[0], q[1] - p1[1]) < 0.015
        ok += good
        t_all += r.world.t - t0
        if not good:
            fails.append(dict(kind=kind, start=np.round(p0, 3).tolist(), to=np.round(p1, 3).tolist(), msg=b["msg"], off_mm=round(float(np.hypot(q[0] - p1[0], q[1] - p1[1])) * 1000, 1)))
    rms = np.sqrt(tq2 / count)
    amps, lead = np.array(amps), np.array(lead)
    return dict(n=n, leads=dict(p99=np.percentile(lead, 99, axis=0).round(2).tolist(), peak=lead.max(0).round(2).tolist()), ok=int(ok), fails=fails, seconds_per_cycle=round(t_all / n, 2), rms_of_rated=rms.round(3).tolist(), track_deg_p99=round(float(np.percentile(track, 99)), 2),
                amps=dict(mean=round(float(amps.mean()), 2), p99=round(float(np.percentile(amps, 99)), 2), peak=round(float(amps.max()), 2)),
                # Robonine: 1.5x rated-ish load for 10 min gave +15 C; scale with torque squared
                est_rise_c=(15.0 * (rms * 0.98 / (1.5 * 0.0981 * 10)) ** 2 * 2.0).round(1).tolist())


def _supply(speed):
    r = cycles(20, speed=speed)
    return dict(speed=speed, ok=r["ok"], n=r["n"], seconds=r["seconds_per_cycle"], leads=r["leads"], **r["amps"])


def supply():
    """The same work at lower speeds: how large must the 12 V supply be?"""
    return dict(rows=_pool(_supply, [1.0, 0.8, 0.6, 0.5, 0.4, 0.2]))


def duo(n=20):
    from . import scenes
    from .robot import sim_robot

    res = dict(handover=0, carry=0, n=n, msgs=[])
    for k in range(n):
        rng = np.random.default_rng(k)
        _, props = scenes.duo()
        props = [p for p in props if p.name != "red_cube"]  # would overlap the random marker positions
        m = next(p for p in props if p.name == "marker")
        m.pos = (0.24 + rng.uniform(0, 0.05), 0.38 + rng.uniform(-0.03, 0.03), m.pos[2])
        m.yaw = float(rng.uniform(-40, 40))
        r = sim_robot(scenes.DUO, props, noise=0.001, visuals=False, seed=k)
        for s, a in (("pick", dict(name="marker", arm="left")), ("handover", dict(to="right")), ("place", dict(on="right_tray", arm="right"))):
            x = r.do(s, **a)
            if not x["ok"]:
                res["msgs"].append(x["msg"])
                break
        r.runner.wait(0.3)
        res["handover"] += r._under(r.objects()["marker"], r.objects()) is not None
        r = sim_robot(scenes.DUO, props, noise=0.001, visuals=False, seed=k)
        dx = float(rng.uniform(4, 9))
        x = r.do("carry_together", name="beam", x=20 + dx, y=float(rng.uniform(-3, 3)))
        r.runner.wait(0.3)
        good = x["ok"] and abs(r.objects()["beam"].pos[0] - 0.20 - dx / 100) < 0.01
        res["carry"] += bool(good)
        if not good:
            res["msgs"].append(x["msg"])
    return res


# ---- 4. where the tip error comes from --------------------------------------------------
def error_budget(n=4000, twin_span=None):
    """Monte Carlo over random table poses. One-way repeatability and absolute accuracy [mm, mean]."""
    rng = np.random.default_rng(0)
    ratio = np.array([j.ratio for j in g.JOINTS])
    two = np.array([j.twin for j in g.JOINTS])
    rep = 0.17 / 2 / ratio / np.where(two, math.sqrt(2), 1)  # deg, 1 sigma from the measured 0.17 deg spread
    play = np.where(two, (twin_span or 0.05) / 2, g.SERVO_BACKLASH_DEG / 2)  # half play left after preload
    enc = 360 / g.ENC_COUNTS / ratio / math.sqrt(12) / np.where(two, math.sqrt(2), 1)
    src = {"servo repeatability": lambda: rng.normal(0, rep), "gear and gearbox play": lambda: play * rng.choice((-1, 1), 6), "encoder steps": lambda: rng.normal(0, enc)}
    out, tot = {k: [] for k in src}, []
    single = []
    k = 0
    while k < n:
        p = rng.uniform([0.18, -0.2, 0.02], [0.38, 0.2, 0.2])
        s = kin.ik_all(p, kin.tool_rotation(180, 0))
        if not s:
            continue
        k += 1
        J = kin.jacobian(s[0])[:3]
        d = {kk: np.radians(f()) for kk, f in src.items()}
        for kk, v in d.items():
            out[kk].append(np.linalg.norm(J @ v))
        tot.append(np.linalg.norm(J @ sum(d.values())))
        one = np.radians(g.SERVO_BACKLASH_DEG / 2 * rng.choice((-1, 1), 6)) + np.radians(rng.normal(0, 0.085, 6))
        single.append(np.linalg.norm(J @ one))
    return dict(sources={k: round(float(np.mean(v)) * 1000, 2) for k, v in out.items()}, total_mm=round(float(np.mean(tot)) * 1000, 2), total_p95=round(float(np.percentile(tot, 95)) * 1000, 2),
                direct_drive_mm=round(float(np.mean(single)) * 1000, 2))


# ---- 5. responsiveness ---------------------------------------------------------------------
def response():
    """Real-time loop on this computer with emulated servos; command-to-motion delay."""
    from .robot import sim_robot

    r = sim_robot(emulate=True, visuals=False)
    r.runner.jitter = type(r.runner.jitter)(maxlen=3000)
    r.runner.start()
    a = r.arms["a1"]
    time.sleep(1.0)
    d = []
    for k in range(20):
        q0 = a.state.q.copy()
        q = kin.HOME.copy()
        q[0] += 0.15 if k % 2 == 0 else -0.15
        t = time.perf_counter()
        a.stream(q)
        while np.abs(a.state.q - q0).max() < 0.004 and time.perf_counter() - t < 1:
            time.sleep(0.0005)
        d.append(time.perf_counter() - t)
        time.sleep(0.8)
    j = np.array(r.runner.jitter) * 1000
    r.runner.close()
    t = Trajectory([kin.HOME, kin.ik([0.30, 0.15, 0.1], kin.tool_rotation(180, 0))])
    return dict(loop_hz=100, jitter_ms_p99=round(float(np.percentile(j, 99)), 2), jitter_ms_max=round(float(j.max()), 2), first_motion_ms=round(float(np.median(d)) * 1000, 1), home_to_table_s=round(t.T, 2))


# ---- 6. camera only: scan, then pick what was seen ---------------------------------------------
def vision(layouts=8, model=None):
    """No ground truth reaches the robot: wrist camera + vision model + shape fitting, then real grasps."""
    from .config import Config
    from .robot import sim_robot
    from .vision import CamModel, Scanner, SimCamera, WorldModel

    c = Config.load()
    err, herr, picks, tries, seen, there, secs, msgs = [], [], 0, 0, 0, 0, [], []
    col = ["0.82 0.13 0.10 1", "0.12 0.60 0.22 1", "0.10 0.28 0.82 1", "0.95 0.75 0.10 1", "0.55 0.2 0.6 1"]
    for k in range(layouts):
        rng = np.random.default_rng(40 + k)
        spots, props = [], []
        while len(spots) < 5:
            a, r = rng.uniform(-0.9, 0.9), rng.uniform(0.21, 0.35)
            p = np.array([r * math.cos(a), r * math.sin(a)])
            if all(np.linalg.norm(p - s) > 0.085 for s in spots):
                spots.append(p)
        for i, p in enumerate(spots):
            kind, size = [("box", (0.015, 0.015, 0.015)), ("cylinder", (0.015, 0.035)), ("sphere", (0.02,)), ("pot", (0.027, 0.03)), ("box", (0.012, 0.03, 0.02))][i]
            props.append(mjcf.Prop(f"p{i}", kind, (*p, size[0] if kind == "sphere" else size[-1]), size, col[(i + k) % 5] if kind != "pot" else "0.72 0.38 0.24 1", 0.05, yaw=float(rng.uniform(0, 90))))
        r = sim_robot((mjcf.Mount("a1"),), props, seed=k)
        truth = r.objects()
        r.perceive = r.memory = WorldModel(Scanner(r, {"a1": SimCamera(r.world, "a1")}, {"a1": CamModel()}, model or c.model, c.ollama_url))
        t = time.time()
        r.do("look", scan=True)
        secs.append(time.time() - t)
        there += len(truth)
        found = {}
        for o in r.objects().values():
            n = min(truth.values(), key=lambda x: np.hypot(*(x.pos - o.pos)[:2]))
            d = float(np.hypot(*(n.pos - o.pos)[:2]))
            if d < 0.02 and n.name not in found:
                found[n.name] = o.name
                err.append(d * 1000)
                herr.append(abs(n.size[2] - o.size[2]) * 1000)
        seen += len(found)
        for true, name in found.items():
            tries += 1
            x = r.do("pick", name=name)
            up = r.world.pose(true)[0][2] - truth[true].pos[2] > 0.015
            picks += bool(x["ok"] and up)
            if not (x["ok"] and up):
                msgs.append(x["msg"])
            if x["ok"]:
                p = truth[true].pos
                y = r.do("place", x=float(p[0]) * 100, y=float(p[1]) * 100)
                if not y["ok"]:
                    msgs.append(y["msg"])
                    break
    return dict(layouts=layouts, objects=there, found=seen, position_mm=dict(mean=round(float(np.mean(err)), 2), p95=round(float(np.percentile(err, 95)), 2)), height_mm=round(float(np.mean(herr)), 2),
                picks=picks, tries=tries, scan_s=round(float(np.mean(secs)), 1), msgs=msgs)


def calibration(n=5):
    from .calibrate import collect, rehearsal, tip_error
    from .vision import CamModel, calibrate

    rows = []
    for k in range(n):
        e = np.append(0, np.random.default_rng(k).uniform(-2, 2, 5))
        r, cam, er = rehearsal(e)
        dq, _, rms = calibrate(collect(r, "a1", cam, log=lambda *_: None), CamModel())
        rows.append((tip_error(er, 0 * dq), tip_error(er, dq), rms))
    a = np.array(rows)
    return dict(n=n, before_mm=a[:, 0].round(2).tolist(), after_mm=a[:, 1].round(2).tolist(), mean_before=round(float(a[:, 0].mean()), 2), mean_after=round(float(a[:, 1].mean()), 2))


# ---- 9. the bread station -----------------------------------------------------------------
def _pool(f, jobs):
    """Runs simulations side by side, one thread each."""
    import multiprocessing as mp
    import os
    from concurrent.futures import ProcessPoolExecutor

    os.environ.update(NUMBA_NUM_THREADS="1", OMP_NUM_THREADS="1")
    with ProcessPoolExecutor(max(1, (os.cpu_count() or 4) * 3 // 5), mp_context=mp.get_context("spawn")) as ex:
        return list(ex.map(f, jobs))


def _bakery(seed, noise, fills=None, jitter=0.0):
    from . import scenes
    from .robot import sim_robot

    rng = np.random.default_rng(1000 + seed)
    m, p = scenes.bakery()
    for q in p:
        if jitter and q.name in ("flour", "water", "salt_yeast"):  # the person does not put things back exactly
            q.pos = (q.pos[0] + rng.uniform(-jitter, jitter), q.pos[1] + rng.uniform(-jitter, jitter), q.pos[2])
            q.yaw += rng.uniform(-5, 5)
    return sim_robot(m, p, visuals=False, fills=scenes.FILLS["bakery"] if fills is None else fills, noise=noise, seed=seed), rng


def _loaf(k):
    import tempfile

    from .bake import WATER, Baker

    flour = float(np.random.default_rng(k).choice([300, 350, 400, 450]))
    r, rng = _bakery(k, 0.0015, [("flour", "flour", 550), ("water", "water", 470), ("salt_yeast", "salt", round(flour * 0.023))], jitter=0.006)  # filled as the guide says
    stiff = float(rng.uniform(2.5, 7.5))
    w, g_ = r.world, r.world.grains
    g_.stiff = stiff
    skip = [0.0]
    r.baker = Baker(r, path=Path(tempfile.mkdtemp()) / "bread.json", clock=lambda: skip[0] + w.t, notify=lambda m: None)
    calls, msg = 1, []
    x = r.do("bread", action="start", flour_g=flour)
    while not x["ok"] and calls < 4:  # a person says "next" again
        msg.append(x["msg"])
        calls += 1
        x = r.do("bread", action="next")
    row = dict(flour_set=flour, stiffness=round(stiff, 1), minutes=round(w.t / 60, 1), flour=round(g_.grams("bowl", 0), 1), water=round(g_.grams("bowl", 1), 1), water_set=round(flour * WATER), mixed=x["ok"])
    if x["ok"]:
        skip[0] += 1801
        x = r.do("bread", action="next")
        msg += [] if x["ok"] else [x["msg"]]
    return dict(**row, ok=x["ok"], helps=calls - 1, spilled=round(g_.spilled(), 1), unmixed=round(g_.unmixed("bowl"), 2), msg=msg)


def bread(n=24):
    """Whole mixing sequences with random recipe, dough stiffness, jar positions and camera noise."""
    rows = _pool(_loaf, range(n))
    err = lambda k: [round(q[k] - q[k + "_set"], 1) for q in rows if q["mixed"]]  # noqa: E731
    return dict(n=n, ok=sum(q["ok"] for q in rows), without_help=sum(q["ok"] and not q["helps"] for q in rows), minutes=round(float(np.mean([q["minutes"] for q in rows])), 1),
                flour_error_g=err("flour"), water_error_g=err("water"), spilled_g=[q["spilled"] for q in rows], unmixed=[q["unmixed"] for q in rows], rows=rows)


def _pour(job):
    jar, grams, seed = job
    r, _ = _bakery(seed, 0.0015, jitter=0.006)
    x = r.do("pick", name=jar)
    x = r.do("pour", grams=grams) if x["ok"] else x
    return dict(jar=jar, set=grams, got=round(r.world.grains.grams("bowl"), 1), spilled=round(r.world.grains.spilled(), 1), ok=x["ok"], msg=x["msg"])


def pours():
    """Pouring to a weight, scale with 0.5 g noise and 0.1 s delay."""
    rows = _pool(_pour, [(j, g_, s) for j, gs in (("water", (50, 100, 200, 300)), ("flour", (50, 100, 200, 300, 400))) for g_ in gs for s in range(4)])
    e = lambda j: np.array([q["got"] - q["set"] for q in rows if q["jar"] == j])  # noqa: E731
    return dict(rows=rows, ok=sum(q["ok"] for q in rows), n=len(rows), **{f"{j}_error_g": dict(mean=round(float(e(j).mean()), 1), worst=round(float(np.abs(e(j)).max()), 1)) for j in ("water", "flour")})


def _stir(stiff):
    r, _ = _bakery(0, 0.001, fills=[("bowl", "water", 350), ("bowl", "flour", 500)])
    w, g_ = r.world, r.world.grains
    g_.stiff = stiff
    r.runner.wait(1)
    r.do("pick", name="spoon")
    F, t0, u0 = [], w.t, g_.unmixed("bowl")
    orig = r._tip_force

    def spy(a, tip, ext):
        f = orig(a, tip, ext)
        F.append((g_.drag + g_.push, f))
        return f

    r._tip_force = spy
    x = r.do("stir", turns=24)
    t1 = w.t
    F = np.array(F) if F else np.zeros((1, 2))
    smooth = np.convolve(F[:, 0], np.ones(25) / 25, "same")
    held = bool(r.held)
    return dict(stiffness=stiff, ok=x["ok"], msg=x["msg"], seconds=round(t1 - t0), force_p95=round(float(np.percentile(smooth, 95)), 1), before=round(u0, 2), unmixed=round(g_.unmixed("bowl"), 2), spilled=round(g_.spilled(), 1), spoon_held=held)


def stirring():
    """The same 24 turns in dough from soft to far too stiff. Stiffness: drag on the spoon at 10 cm/s."""
    return dict(rows=_pool(_stir, [2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 11.0, 14.0]))


ALL = dict(vision=vision, calibration=calibration, payload=payload, backlash=backlash, cycles=cycles, supply=supply, duo=duo, budget=error_budget, response=response, pours=pours, stirring=stirring, bread=bread)


def main(names):
    OUT.parent.mkdir(parents=True, exist_ok=True)
    d = json.loads(OUT.read_text()) if OUT.exists() else {}
    for n in names or ALL:
        t = time.time()
        d[n] = ALL[n](twin_span=d["backlash"]["twin"]["span_deg"]) if n == "budget" and "backlash" in d else ALL[n]()
        OUT.write_text(json.dumps(d))
        show = {k: v for k, v in d[n].items() if k not in ("continuous", "brief", "r", "z", "rows")} if n != "backlash" else {k: (v["span_deg"], v["tip_mm"]) for k, v in d[n].items()}
        print(f"{n} ({time.time() - t:.0f} s): {show}")


if __name__ == "__main__":
    main(sys.argv[1:])
