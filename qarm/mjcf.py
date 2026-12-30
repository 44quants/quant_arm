# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Generate the MuJoCo model from the CAD manifest: one or many arms, any props."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np

from . import geometry as g

ASSETS = Path(__file__).parent / "assets"

# Servo model. Damping = stall torque / no-load speed gives the DC motor
# torque-speed line; it matches the value identified on real STS3215 units
# (SO-ARM100 joints_properties.xml: damping 0.60, frictionloss 0.052, armature 0.028).
SERVO_KP = 40.0  # Nm/rad at the servo shaft, P = 32 (from published sag tests)
SERVO_DAMP = g.STALL_NM / (g.NO_LOAD_RPM * 2 * math.pi / 60)
SERVO_FRIC = 0.052
SERVO_ARM = 0.028
TORQUE_LIMIT = 0.85  # fraction of stall allowed by firmware (register 48)

RGBA = {
    "body": "0.055 0.36 0.29 1", "dark": "0.075 0.075 0.08 1", "gear": "0.14 0.14 0.15 1",
    "rubber": "0.03 0.03 0.03 1", "accent": "0.9 0.42 0.12 1", "metal": "0.72 0.73 0.75 1",
    "servo": "0.09 0.09 0.10 1", "screw": "0.45 0.45 0.47 1",
}

# collision primitives per link: (type, centre [mm], size [mm])
COLL = {
    "base": [("cylinder", (0, 0, 31), (88, 31))],
    "turret": [("box", (0, 0, 92), (55, 37, 27)), ("box", (0, 0, 146), (27, 37, 27))],
    "upper": [("box", (0, -7, 36), (22, 20, 34)), ("box", (-20, 0, 152), (39, 37, 53))],
    "fore": [("box", (0, -7, 14), (18, 20, 20)), ("box", (-12, 0, 64), (27, 17, 31)), ("box", (-12, 0, 92), (29, 22, 8)),
             ("cylinder", (0, 0, 111), (27, 12))],
    "yoke": [("box", (0, -3, -25), (13, 28, 18)), ("box", (0, 22, 0), (12, 2.6, 12)), ("box", (0, -29, 0), (12, 2.6, 12))],
    "wrist": [("box", (0, -2, -11), (15.8, 16, 27)), ("box", (-12.5, 0, 33), (26, 15.8, 17))],
    "tool": [("box", (-12.5, 0, 28), (27, 16.5, 22)), ("box", (0, 0, 57.5), (24, 43, 8)), ("box", (-52, 0, 48), (12, 22, 16))],
    "jaw_a": [("box", (5, 15, 69.5), (14, 12, 2.4)), ("box", (0, 6.3, 91), (7, 2.6, 19))],
    "jaw_b": [("box", (-5, -15, 69.5), (14, 12, 2.4)), ("box", (0, -6.3, 91), (7, 2.6, 19))],
}
PAD = {"jaw_a": ((0, 1.8, 94), (6, 1.8, 18.5)), "jaw_b": ((0, -1.8, 94), (6, 1.8, 18.5))}

GRIP_KP = 6000.0
GRIP_MAX_N = 45.0  # software cap per jaw; the servo could do ~120 N


@dataclass
class Mount:
    name: str
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)  # m
    yaw: float = 0.0  # deg


@dataclass
class Prop:
    name: str
    kind: str  # box | cylinder | sphere | pot | led ...
    pos: tuple[float, float, float]
    size: tuple[float, ...]
    rgba: str = "0.8 0.2 0.2 1"
    mass: float = 0.05
    yaw: float = 0.0
    fixed: bool = False
    tags: tuple[str, ...] = field(default_factory=tuple)
    label: str = ""


@lru_cache
def manifest() -> dict:
    return json.loads((ASSETS / "arm.json").read_text())


def _mm(v):
    return " ".join(f"{x / 1000:.6g}" for x in v)


def _inertial(link, extra=()):
    d = manifest()["links"][link]
    ms = [(d["mass"], np.array(d["com"]), np.array(d["inertia"]))]
    for l2 in extra:
        e = manifest()["links"][l2]
        ms.append((e["mass"], np.array(e["com"]), np.array(e["inertia"])))
    M = sum(m for m, _, _ in ms)
    C = sum(m * c for m, c, _ in ms) / M
    I = np.zeros((3, 3))
    for m, c, i in ms:
        r = c - C
        I += i + m * (r @ r * np.eye(3) - np.outer(r, r))
    w = np.linalg.eigvalsh((I + I.T) / 2)
    if w[0] <= 0 or w[0] + w[1] < w[2]:
        I = I + np.eye(3) * (abs(w[0]) + w[2] * 0.2)
    f = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
    return f'<inertial pos="{C[0]:.6g} {C[1]:.6g} {C[2]:.6g}" mass="{M:.6g}" fullinertia="{" ".join(f"{x:.8g}" for x in f)}"/>'


def _geoms(n, link, visuals):
    out = []
    if visuals:
        for f in manifest()["links"][link]["meshes"]:
            col = f.split("__")[1][:-4]
            out.append(f'<geom class="visual" type="mesh" mesh="{f[:-4]}" material="m_{col}"/>')
    for t, c, s in COLL.get(link, ()):
        out.append(f'<geom class="coll" name="{n}_{link}_{len(out)}" type="{t}" pos="{_mm(c)}" size="{_mm(s)}"/>')
    if link in PAD:
        c, s = PAD[link]
        out.append(f'<geom class="pad" name="{n}_{link}_pad" type="box" pos="{_mm(c)}" size="{_mm(s)}"/>')
    return "\n".join(out)


def _pinion(n, k, shaft):
    """Visual-only gear body; SimWorld turns it with the joint ratio."""
    ms = "".join(f'<geom class="visual" type="mesh" mesh="{f[:-4]}" material="m_{f.split("__")[1][:-4]}" pos="{_mm([-c for c in shaft])}"/>'
                 for f in manifest()["links"][k]["meshes"])
    return f'<body name="{n}_{k}" pos="{_mm(shaft)}">{ms}</body>'


def arm_xml(m: Mount, visuals=True) -> tuple[str, str, str]:
    """(worldbody, actuators, excludes) for one arm."""
    n = m.name
    J = g.JOINTS

    def jnt(i):
        j = J[i]
        r2, k = j.ratio**2, len(j.servos)
        ax = "0 0 1" if i in (0, 3, 5) else "0 1 0"
        return (f'<joint name="{n}_j{i + 1}" axis="{ax}" range="{j.lo} {j.hi}" '
                f'damping="{SERVO_DAMP * r2 * k:.4f}" frictionloss="{SERVO_FRIC * j.ratio * k:.4f}" armature="{SERVO_ARM * r2 * k:.5f}"/>')

    pins = {i: "" for i in range(4)}
    if visuals:
        pins[0] = "".join(_pinion(n, f"pin{i + 1}", (*g.J1_SHAFTS[i], 0)) for i in range(2))
        pins[1] = "".join(_pinion(n, f"pin{i + 3}", (g.J2_SHAFTS[i][0], 0, g.H_SHOULDER + g.J2_SHAFTS[i][1])) for i in range(2))
        pins[2] = "".join(_pinion(n, f"pin{i + 5}", (g.J3_SHAFTS[i][0], 0, g.L_UPPER + g.J3_SHAFTS[i][1])) for i in range(2))
        pins[3] = _pinion(n, "pin10", (0, 0, 0))
    G = lambda l: _geoms(n, l, visuals)  # noqa: E731
    cam_t = math.radians(42.0)
    # wrist camera: optical axis along the module's +Z (tilted 42 deg about Y); MuJoCo looks along -Z
    cx, cy = (0, -1, 0), (-math.cos(cam_t), 0, math.sin(cam_t))
    body = f"""
<body name="{n}_base" pos="{m.pos[0]} {m.pos[1]} {m.pos[2]}" euler="0 0 {m.yaw}">
 {_inertial("base", ("pin1", "pin2"))}{G("base")}{pins[0]}
 <body name="{n}_turret">{jnt(0)}{_inertial("turret", ("pin3", "pin4"))}{G("turret")}{pins[1]}
  <body name="{n}_upper" pos="0 0 {g.H_SHOULDER / 1000}">{jnt(1)}{_inertial("upper", ("pin5", "pin6"))}{G("upper")}{pins[2]}
   <body name="{n}_fore" pos="0 0 {g.L_UPPER / 1000}">{jnt(2)}{_inertial("fore")}{G("fore")}
    <body name="{n}_yoke" pos="0 0 {g.L_FORE / 1000}">{jnt(3)}{_inertial("yoke")}{G("yoke")}
     <body name="{n}_wrist">{jnt(4)}{_inertial("wrist")}{G("wrist")}
      <body name="{n}_tool" pos="0 0 {g.WRIST_FLANGE / 1000}">{jnt(5)}{_inertial("tool", ("pin10",))}{G("tool")}{pins[3]}
       <site name="{n}_tcp" pos="0 0 {g.TCP_FROM_FLANGE / 1000}" size="0.004" rgba="1 0.5 0 0" group="4"/>
       <camera name="{n}_wrist_cam" pos="{-0.058 + 0.019 * math.sin(cam_t):.5f} 0 {0.050 + 0.019 * math.cos(cam_t):.5f}" xyaxes="{cx[0]} {cx[1]} {cx[2]} {cy[0]:.5f} {cy[1]} {cy[2]:.5f}" fovy="70"/>
       <body name="{n}_jaw_a"><joint name="{n}_ja" type="slide" axis="0 1 0" range="0 {g.GRIP_TRAVEL / 1000}" damping="12" armature="0.15" frictionloss="0.6"/>{_inertial("jaw_a")}{G("jaw_a")}</body>
       <body name="{n}_jaw_b"><joint name="{n}_jb" type="slide" axis="0 -1 0" range="0 {g.GRIP_TRAVEL / 1000}" damping="12" armature="0.15" frictionloss="0.6"/>{_inertial("jaw_b")}{G("jaw_b")}</body>
      </body></body></body></body></body></body></body>"""
    act = []
    for i, j in enumerate(J):
        r2, k = j.ratio**2, len(j.servos)
        eff = g.GEAR_EFF if j.pinion else 1.0
        f = j.peak_nm * TORQUE_LIMIT
        act.append(f'<position name="{n}_a{i + 1}" joint="{n}_j{i + 1}" kp="{SERVO_KP * r2 * k * eff:.2f}" forcerange="{-f:.3f} {f:.3f}" '
                   f'ctrlrange="{math.radians(j.lo):.5f} {math.radians(j.hi):.5f}"/>')
    act.append(f'<position name="{n}_grip" tendon="{n}_grip" kp="{GRIP_KP}" forcerange="{-GRIP_MAX_N * 2} {GRIP_MAX_N * 2}" ctrlrange="0 {g.GRIP_TRAVEL / 1000}"/>')
    ex = []
    chain = ["base", "turret", "upper", "fore", "yoke", "wrist", "tool"]
    for a, b in ((0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 6), (3, 5), (4, 6)):
        ex.append(f'<exclude body1="{n}_{chain[a]}" body2="{n}_{chain[b]}"/>')
    for a in ("jaw_a", "jaw_b"):
        ex += [f'<exclude body1="{n}_{a}" body2="{n}_{b}"/>' for b in ("tool", "wrist")]
    return body, "\n".join(act), "\n".join(ex)


GRIP = (0.011, 0.009, 0.024)  # half size of the printed grip block that every kitchen tool carries
TILT = 12.0  # deg, the grooves point down a little: a level gripper would sit at the edge of the wrist's range
KEY = 0.0073  # half height of the groove in a keyed block: the finger sits between two shoulders, so a
#               long tool cannot pivot; friction alone gives way at about 4 N on a 15 cm spoon
WALL = 0.003


def grip_of(p: Prop) -> dict | None:
    """Where and how to hold a tool: block centre in object coordinates and the gripper pitches allowed."""
    if p.kind == "jar":  # handle on the +x side of the jar
        big = p.size[0] > 0.03
        return dict(pos=(p.size[0] + WALL + 0.027, 0.0, 0.0), pitch=(90 + TILT,) if big else (96, 102, 90, 108), dirs=(math.pi,), keyed=-1 if big else 0, width=0.034 if big else 0.018)
    if p.kind == "spoon":  # block at the top of the shaft
        return dict(pos=(0.0, 0.0, p.size[2] - GRIP[2]), pitch=(90 + TILT,), dirs=(0,), keyed=1, width=0.034, exit=(-0.075, 0.0, 0.012))  # the stand is open towards the arm
    if p.kind == "lid":
        return dict(pos=(0.0, 0.0, p.size[1] + GRIP[2] - 0.001), pitch=(120, 112, 128, 104, 136), dirs=(0, math.pi / 2, math.pi, -math.pi / 2))
    return None


def _block(name, at, keyed):
    """Grip block. keyed = -1 / +1: with grooves for fingers that come along -x / +x, 12 deg downwards."""
    x, y, z = at
    c, fr = 'rgba="0.95 0.45 0.1 1"', 'friction="1.0 0.01 0.0005" condim="4" solref="0.006 1"'
    s = f'<geom name="{name}_g" class="prop" type="box" size="{GRIP[0]} {GRIP[1]} {GRIP[2]}" pos="{x} {y} {z}" {c} mass="0.012" {fr}/>'
    if not keyed:
        return s
    s += f'<body name="{name}_key" pos="{x} {y} {z}" euler="0 {TILT if keyed > 0 else -TILT} 0">'
    # MuJoCo's contact stiffness scales with the (tiny) mass; plastic does not give way like that
    hard = 'priority="2" solref="0.004 1" solimp="0.99 0.9995 0.0003"'
    cx = -0.004 if keyed > 0 else 0.004
    for sy in (1, -1):  # flat walls hold, the round edge outside stands for the chamfer that guides the finger in
        for sz in (1, -1):
            q = f'{sz * (KEY + 0.0035):.5f}'
            s += f'<geom class="prop" type="box" size="0.014 0.0045 0.0035" pos="{cx} {sy * (GRIP[1] + 0.0045)} {q}" {c} mass="0.002" friction="0.4 0.005 0.0001" {hard}/>'
            s += f'<geom class="prop" type="capsule" size="0.0035" fromto="{cx - 0.012} {sy * (GRIP[1] + 0.009)} {q} {cx + 0.012} {sy * (GRIP[1] + 0.009)} {q}" {c} mass="0.001" friction="0.3 0.005 0.0001" {hard}/>'
    return s + "</body>"


def solids_of(p: Prop) -> list | None:
    """Boxes (centre, half size) for the path planner where one bounding box would be too coarse."""
    if p.kind == "rack":  # spoon stand: foot, post, two prongs that carry the grip block
        hx, hy, hz = p.size
        return [((0, 0, -hz + 0.005), (hx, hy, 0.005)), ((hx - 0.006, 0, 0), (0.006, 0.02, hz)),
                ((-0.002, 0.014, hz - 0.004), (hx - 0.010, 0.003, 0.004)), ((-0.002, -0.014, hz - 0.004), (hx - 0.010, 0.003, 0.004))]  # 22 mm slot: room for being a few mm off
    return None


def _ring(r, hh, rgba, mass, n=20, t=WALL / 2):
    """Open cylinder of n flat staves plus a floor. The staves end 1 mm higher: only the floor touches the table."""
    fr = 'friction="0.6 0.005 0.0001"'
    s = f'<geom class="prop" type="cylinder" size="{r + WALL} {t}" pos="0 0 {-hh + t}" rgba="{rgba}" mass="{mass * 0.4}" {fr}/>'
    for k in range(n):
        a = 2 * math.pi * k / n
        s += (f'<geom class="prop" type="box" size="{t} {(r + t) * math.tan(math.pi / n) + 0.0004:.5f} {hh - 0.001}" pos="{(r + t) * math.cos(a):.5f} {(r + t) * math.sin(a):.5f} 0.001" '
              f'euler="0 0 {math.degrees(a):.2f}" rgba="{rgba}" mass="{mass * 0.6 / n:.6f}" {fr}/>')
    return s


def prop_xml(p: Prop) -> str:
    x, y, z = p.pos
    fr = 'friction="1.0 0.01 0.0005" condim="4" solref="0.006 1"'
    if "soft" in p.tags:  # sponge: gives about 4 mm under 3 N
        fr = 'friction="0.9 0.01 0.0005" condim="4" priority="2" solref="0.03 1.2" solimp="0.6 0.95 0.006"'
    s = " ".join(f"{v:.5g}" for v in p.size)
    j = "" if p.fixed else f'<freejoint name="{p.name}"/>'
    o = f'<body name="{p.name}" pos="{x} {y} {z}" euler="0 0 {p.yaw}">{j}'
    if p.kind in ("box", "cylinder", "sphere", "capsule"):
        o += f'<geom name="{p.name}_g" class="prop" type="{p.kind}" size="{s}" rgba="{p.rgba}" mass="{p.mass}" {fr}/>'
    elif p.kind == "pot":  # plant pot with a seedling: size = (radius, half height)
        r, h = p.size[:2]
        o += f'<geom name="{p.name}_g" class="prop" type="cylinder" size="{r} {h}" rgba="{p.rgba}" mass="{p.mass}" {fr}/>'
        o += f'<geom type="cylinder" size="{r * 0.9} 0.001" pos="0 0 {h}" rgba="0.18 0.11 0.06 1" mass="0.001" contype="0" conaffinity="0"/>'
        o += f'<geom type="capsule" fromto="0 0 {h} 0 0 {h + 0.045}" size="0.0016" rgba="0.3 0.6 0.2 1" mass="0.001" contype="0" conaffinity="0"/>'
        for k in range(4):
            a = k * math.pi / 2 + 0.4
            dz = h + 0.03 + 0.006 * k
            o += (f'<geom type="ellipsoid" size="0.014 0.007 0.0016" pos="{0.013 * math.cos(a):.4f} {0.013 * math.sin(a):.4f} {dz:.4f}" '
                  f'euler="0 -20 {math.degrees(a):.0f}" rgba="0.25 0.68 0.22 1" mass="0.0005" contype="0" conaffinity="0"/>')
    elif p.kind == "tray":  # open box: size = (hx, hy, hz), wall 3 mm
        hx, hy, hz = p.size
        o += f'<geom class="prop" type="box" size="{hx} {hy} 0.002" pos="0 0 {-hz + 0.002}" rgba="{p.rgba}" mass="{p.mass}"/>'
        for px, py, sx, sy in ((hx, 0, 0.0015, hy), (-hx, 0, 0.0015, hy), (0, hy, hx, 0.0015), (0, -hy, hx, 0.0015)):
            o += f'<geom class="prop" type="box" size="{sx} {sy} {hz}" pos="{px} {py} 0" rgba="{p.rgba}" mass="{p.mass / 4}"/>'
    elif p.kind in ("jar", "bowl"):  # size = (inner radius, half height); jars carry a clip-on handle
        o += _ring(p.size[0], p.size[1], p.rgba, p.mass)
        if p.kind == "jar":
            o += _block(p.name, grip_of(p)["pos"], grip_of(p)["keyed"])
            for z in (-GRIP[2] + 0.004, GRIP[2] - 0.004):
                o += f'<geom class="prop" type="box" size="0.010 {GRIP[1]} 0.004" pos="{p.size[0] + WALL + 0.009} 0 {z}" rgba="0.95 0.45 0.1 1" mass="0.004"/>'
    elif p.kind == "spoon":  # size = (half width, half width, half length)
        h = p.size[2]
        o += _block(p.name, (0, 0, h - GRIP[2]), 1)
        o += f'<geom class="prop" type="box" size="0.014 0.017 0.002" pos="-0.002 0 {h - 2 * GRIP[2] + 0.002}" rgba="0.95 0.45 0.1 1" mass="0.004" {fr}/>'
        o += f'<geom class="prop" type="capsule" fromto="0 0 {h - 2 * GRIP[2]} 0 0 {-h + 0.02}" size="0.004" rgba="{p.rgba}" mass="0.02"/>'
        o += f'<geom class="prop" type="ellipsoid" size="0.016 0.016 0.018" pos="0 0 {-h + 0.018}" rgba="{p.rgba}" mass="0.02"/>'
    elif p.kind == "lid":  # size = (radius, half thickness)
        o += f'<geom name="{p.name}_g" class="prop" type="cylinder" size="{s}" rgba="{p.rgba}" mass="{p.mass}" friction="0.8 0.005 0.0001"/>'
        o += f'<geom class="prop" type="box" size="{GRIP[1]} {GRIP[1]} {GRIP[2]}" pos="0 0 {p.size[1] + GRIP[2] - 0.001}" rgba="0.95 0.45 0.1 1" mass="0.012" {fr}/>'
    elif p.kind == "rack":
        for c, h in solids_of(p):
            o += f'<geom class="prop" type="box" size="{h[0]} {h[1]} {h[2]}" pos="{c[0]} {c[1]} {c[2]}" rgba="{p.rgba}" mass="0.05"/>'
    elif p.kind == "scale":  # platform with four stops that centre the bowl
        hx, hy, hz = p.size
        o += f'<geom class="prop" type="box" size="{hx * 0.8} {hy * 0.8} {hz - 0.008}" pos="0 0 -0.008" rgba="0.12 0.13 0.15 1" mass="0.3"/>'
        o += f'<geom class="prop" type="box" size="{hx} {hy} 0.006" pos="0 0 {hz - 0.006}" rgba="{p.rgba}" mass="0.1"/>'
        for a in (45, 135, 225, 315):
            q = 0.1075 * math.cos(math.radians(a)), 0.1075 * math.sin(math.radians(a))
            o += f'<geom class="prop" type="cylinder" size="0.003 0.007" pos="{q[0]:.4f} {q[1]:.4f} {hz + 0.005}" rgba="{p.rgba}" mass="0.005"/>'
    elif p.kind == "button":  # a box with a push button that springs back: size = (hx, hy, half height with the button)
        hx, hy, hz = p.size
        o += f'<geom class="prop" type="box" size="{hx} {hy} {hz - 0.003}" pos="0 0 -0.003" rgba="{p.rgba}" mass="0.3"/>'
        o += (f'<body name="{p.name}_cap" pos="0 0 {hz - 0.003}"><joint name="{p.name}_cap" type="slide" axis="0 0 1" range="-0.004 0" limited="true" solreflimit="0.004 1" stiffness="400" springref="0.0025" damping="4" armature="0.05"/>'
              f'<geom class="prop" type="cylinder" size="0.011 0.003" rgba="0.95 0.35 0.1 1" mass="0.004"/></body>')
    elif p.kind == "board":  # printed calibration board, texture from qarm.vision
        o += f'<geom type="box" size="{s}" material="board" mass="{p.mass}"/>'
    elif p.kind == "pcb":
        hx, hy, hz = p.size
        o += f'<geom name="{p.name}_g" class="prop" type="box" size="{s}" rgba="{p.rgba}" mass="{p.mass}" {fr}/>'
        o += f'<geom type="box" size="0.006 0.006 0.0015" pos="0 0 {hz + 0.0015}" rgba="0.05 0.05 0.05 1" mass="0.001" contype="0" conaffinity="0"/>'
        o += f'<geom type="box" size="0.004 0.0035 0.0016" pos="{hx - 0.004} 0 {hz + 0.0016}" rgba="0.7 0.7 0.72 1" mass="0.001" contype="0" conaffinity="0"/>'
    else:
        raise ValueError(f"unknown prop kind {p.kind}")
    return o + "</body>"


def build(mounts=(Mount("a1"),), props=(), visuals=True, timestep=0.002) -> str:
    b, a, e, t = "", "", "", ""
    for m in mounts:
        x, y, z = arm_xml(m, visuals)
        b += x
        a += y
        e += z
        t += f'<fixed name="{m.name}_grip"><joint joint="{m.name}_ja" coef="0.5"/><joint joint="{m.name}_jb" coef="0.5"/></fixed>'
    eq = "".join(f'<joint joint1="{m.name}_ja" joint2="{m.name}_jb" solref="0.004 1"/>' for m in mounts)
    used = sorted({f for d in manifest()["links"].values() for f in d["meshes"]}) if visuals else []
    mesh = "".join(f'<mesh name="{f[:-4]}" file="{f}" scale="0.001 0.001 0.001"/>' for f in used)
    boards = [p for p in props if p.kind == "board"]
    if boards:
        mesh += f'<texture name="board" type="2d" file="{boards[0].label}"/><material name="board" texture="board" texuniform="false" specular="0"/>'
    mats = "".join(f'<material name="m_{k}" rgba="{v}" specular="0.35" shininess="0.45"/>' for k, v in RGBA.items())
    return f"""<mujoco model="quantarm">
<compiler angle="degree" autolimits="true" meshdir="{ASSETS / 'meshes'}" inertiafromgeom="auto"/>
<option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="10" noslip_iterations="4"/>
<visual><global offwidth="1280" offheight="960"/><quality shadowsize="4096"/><headlight ambient="0.35 0.35 0.35" diffuse="0.45 0.45 0.45"/><map znear="0.01"/></visual>
<default>
 <default class="visual"><geom contype="0" conaffinity="0" group="2" mass="0"/></default>
 <default class="coll"><geom group="3" rgba="0.9 0.3 0.3 0.4" friction="0.6 0.005 0.0001"/></default>
 <default class="pad"><geom group="3" rgba="0.9 0.6 0.2 0.5" friction="1.3 0.02 0.001" condim="4" solref="0.006 1" priority="1"/></default>
 <default class="prop"><geom group="0"/></default>
</default>
<asset>{mesh}{mats}
 <texture name="sky" type="skybox" builtin="gradient" rgb1="0.78 0.83 0.88" rgb2="0.93 0.95 0.97" width="64" height="64"/>
 <material name="table" rgba="0.80 0.78 0.74 1" specular="0.1"/></asset>
<worldbody>
 <light pos="0.4 -0.6 1.4" dir="-0.2 0.4 -1" diffuse="0.55 0.55 0.55" castshadow="true"/>
 <light pos="0.3 0.8 1.2" dir="0 -0.5 -1" diffuse="0.3 0.3 0.3" castshadow="false"/>
 <geom name="table" type="box" size="0.75 0.6 0.02" pos="0.15 0 -0.02" material="table" friction="0.8 0.005 0.0001"/>
 <camera name="overhead" pos="0.28 0 0.85" xyaxes="0 -1 0 1 0 0" fovy="50"/>
 <camera name="front" pos="1.05 -0.55 0.62" xyaxes="0.46 0.89 0 -0.42 0.22 0.88" fovy="42"/>
 {b}{"".join(prop_xml(p) for p in props)}
</worldbody>
<tendon>{t}</tendon><equality>{eq}</equality><contact>{e}</contact><actuator>{a}</actuator>
</mujoco>"""
