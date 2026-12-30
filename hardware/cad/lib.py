# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""CadQuery helpers: servo, gears, bearings, fasteners, placement."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cadquery as cq

from qarm.geometry import INSERT_HOLE, MODULE, PRESSURE_ANGLE, SELF_TAP

V = cq.Vector


# ---- placement --------------------------------------------------------------
def frame(origin, z, x) -> cq.Location:
    """Location whose local +Z / +X point along z / x."""
    return cq.Location(cq.Plane(origin=origin, xDir=x, normal=z))


def cyl(d, h, at=(0, 0, 0), axis=(0, 0, 1)) -> cq.Workplane:
    """Cylinder of diameter d starting at `at` and growing h along axis."""
    s = cq.Solid.makeCylinder(d / 2, h, V(*at), V(*axis))
    return cq.Workplane(obj=s)


def tube(od, idia, h, at=(0, 0, 0), axis=(0, 0, 1)):
    return cyl(od, h, at, axis).cut(cyl(idia, h, at, axis))


def box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    s = cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))
    return cq.Workplane(obj=s)


def put(wp: cq.Workplane, loc: cq.Location) -> cq.Workplane:
    return cq.Workplane(obj=wp.val().moved(loc)) if wp.solids().size() == 1 else cq.Workplane(
        obj=cq.Compound.makeCompound([s.moved(loc) for s in wp.solids().vals()])
    )


def union(*parts) -> cq.Workplane:
    r = parts[0]
    for p in parts[1:]:
        r = r.union(p)
    return r


def cut(a, *parts) -> cq.Workplane:
    for p in parts:
        a = a.cut(p)
    return a


class Hull(list):
    """Convex hull of circles, kept as [(circle, a0, a1)] arcs joined by tangents."""


def hull2d(circles, n=720):
    """Convex hull of circles [(x, y, r)], returned as true arcs + tangent lines."""
    best = []
    for k in range(n):  # support function: which circle is outermost per direction
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        best.append(max(range(len(circles)), key=lambda i: (round(circles[i][0] * c + circles[i][1] * s + circles[i][2], 7), -i)))
    seq = [best[0]]
    for i in best[1:]:
        if i != seq[-1]:
            seq.append(i)
    if len(seq) > 1 and seq[0] == seq[-1]:
        seq.pop()
    if len(seq) == 1:
        return Hull([(circles[seq[0]], 0.0, 2 * math.pi)])

    def tangent(a, b):  # outward normal angle of the common outer tangent a -> b (ccw)
        dx, dy = b[0] - a[0], b[1] - a[1]
        d = math.hypot(dx, dy)
        return math.atan2(dy, dx) - math.pi / 2 + math.asin(max(-1, min(1, (b[2] - a[2]) / d))) * -1

    out = Hull()
    m = len(seq)
    for j in range(m):
        prev, cur, nxt = circles[seq[j - 1]], circles[seq[j]], circles[seq[(j + 1) % m]]
        a0, a1 = tangent(prev, cur), tangent(cur, nxt)
        while a1 < a0 - 1e-9:
            a1 += 2 * math.pi
        while a1 > a0 + 2 * math.pi:
            a1 -= 2 * math.pi
        out.append((cur, a0, a1))
    return out


def _wire(shape, to3d):
    if not isinstance(shape, Hull):
        return cq.Wire.makePolygon([V(*to3d(x, y)) for x, y in shape], close=True)
    if len(shape) == 1:
        (x, y, r), _, _ = shape[0]
        n = V(*to3d(0, 0)) - V(*to3d(0, 0))
        ex, ey = V(*to3d(1, 0)) - V(*to3d(0, 0)), V(*to3d(0, 1)) - V(*to3d(0, 0))
        n = ex.cross(ey)
        return cq.Wire.makeCircle(r, V(*to3d(x, y)), n)
    P = lambda c, a: V(*to3d(c[0] + c[2] * math.cos(a), c[1] + c[2] * math.sin(a)))  # noqa: E731
    edges = []
    m = len(shape)
    for j in range(m):
        c, a0, a1 = shape[j]
        if a1 - a0 > 1e-6 and c[2] > 1e-6:
            edges.append(cq.Edge.makeThreePointArc(P(c, a0), P(c, (a0 + a1) / 2), P(c, a1)))
        n = shape[(j + 1) % m]
        p, q = P(c, a1), P(n[0], n[1])
        if (p - q).Length > 1e-6:
            edges.append(cq.Edge.makeLine(p, q))
    return cq.Wire.assembleEdges(edges)


def prism_y(shape, y0, y1) -> cq.Workplane:
    """Extrude an (x, z) polygon or Hull from y0 to y1."""
    f = cq.Face.makeFromWires(_wire(shape, lambda x, z: (x, y0, z)))
    return cq.Workplane(obj=cq.Solid.extrudeLinear(f, V(0, y1 - y0, 0)))


def prism_z(shape, z0, z1) -> cq.Workplane:
    f = cq.Face.makeFromWires(_wire(shape, lambda x, y: (x, y, z0)))
    return cq.Workplane(obj=cq.Solid.extrudeLinear(f, V(0, 0, z1 - z0)))


def hull_y(circles, y0, y1):
    return prism_y(hull2d(circles), y0, y1)


def hull_z(circles, z0, z1):
    return prism_z(hull2d(circles), z0, z1)


# ---- servo (ST3215 / STS3215) -------------------------------------------------
# Shaft frame: origin on the shaft axis at the front horn face, +Z out of the
# horn, body tail along -X. Dimensions from the vendor drawing and STEP model.
S_HEAD = 10.2  # shaft -> near end of the case
S_TAIL = 35.2  # shaft -> far end
S_HALF = 12.4
S_FRONT_LID = -2.8
S_FRONT_CASE = -4.3
S_REAR_CASE = -33.1
S_REAR_LID = -34.6
S_REAR_HORN = -36.4
S_CONN = -38.2
HORN_D = 20.0
HORN_BCD = 14.0
# M2 self-tapping holes in the lids, (x, y) from the shaft
S_REAR_HOLES = ((-8.3, 10.25), (-8.3, -10.25), (-32.8, 10.25), (-32.8, -10.25))
S_FRONT_HOLES = ((-8.3, 10.25), (-8.3, -10.25), (-29.0, 10.25), (-29.0, -10.25))


def servo() -> cq.Workplane:
    body = box(-S_TAIL, S_HEAD, -S_HALF, S_HALF, S_REAR_CASE, S_FRONT_CASE).edges("|Z").fillet(2.0)
    lid_f = box(-S_TAIL + 0.6, -7.0, -S_HALF + 0.6, S_HALF - 0.6, S_FRONT_CASE - 0.1, S_FRONT_LID)
    lid_r = box(-S_TAIL + 0.6, -7.0, -S_HALF + 0.6, S_HALF - 0.6, S_REAR_LID, S_REAR_CASE + 0.1)
    conn = box(-19.0, -9.5, -8.6, 8.6, S_CONN, S_REAR_LID + 0.1)
    boss_f = cyl(9, 1.88, (0, 0, S_FRONT_CASE - 0.1))
    boss_r = cyl(9, 0.98, (0, 0, S_REAR_CASE - 0.88))
    horn_gap = tube(HORN_D + 0.8, 9.2, 5, (0, 0, S_REAR_CASE - 0.7), (0, 0, -1))
    return union(body, lid_f, lid_r, conn, boss_f, boss_r).cut(horn_gap)


def servo_horns() -> cq.Workplane:
    f = cyl(HORN_D, 2.5, (0, 0, -2.5))
    r = cyl(HORN_D, 2.4, (0, 0, S_REAR_HORN))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        x, y = 7 * math.cos(a), 7 * math.sin(a)
        f = f.cut(cyl(2.5, 3, (x, y, -2.6)))
        r = r.cut(cyl(2.5, 3, (x, y, S_REAR_HORN - 0.1)))
    return f.add(r).combine(glue=False)


def servo_pocket(clear=0.2, z0=S_REAR_LID, z1=S_FRONT_CASE) -> cq.Workplane:
    """Volume to subtract so the servo case slides in."""
    c = clear
    return box(-S_TAIL - c, S_HEAD + c, -S_HALF - c, S_HALF + c, z0, z1)


def servo_rear_relief(depth=14.0) -> cq.Workplane:
    """Rear horn, connector and cable plug clearance behind the rear lid."""
    h = cyl(HORN_D + 1.6, depth, (0, 0, S_REAR_LID + 0.5), (0, 0, -1))
    c = box(-21.5, -7.0, -9.6, 9.6, S_REAR_LID - depth + 0.5, S_REAR_LID + 0.5)
    return h.union(c)


# ---- gears --------------------------------------------------------------------
def _inv(a):
    return math.tan(a) - a


def gear_profile(z, m=MODULE, pa=PRESSURE_ANGLE, thin=0.08, steps=9):
    """Involute spur profile. `thin` removes material per flank [mm at pitch]."""
    a = math.radians(pa)
    rp = m * z / 2
    rb = rp * math.cos(a)
    ra = rp + m
    rf = rp - 1.25 * m
    half = math.pi / (2 * z) - thin / rp  # half tooth angle at pitch radius
    start = max(rb, rf + 0.15)
    flank = []
    for i in range(steps + 1):
        r = start + (ra - start) * i / steps
        al = math.acos(min(1.0, rb / r))
        flank.append((r, half + _inv(a) - _inv(al)))
    # tip chamfer: ease the corner so printed blobs cannot jam the mesh
    r_t, t_t = flank[-1]
    flank[-1] = (r_t - 0.18, flank[-1][1] + 0.0)
    flank.append((r_t, max(t_t - 0.18 / r_t, 0.002)))
    pts = []
    pitch = 2 * math.pi / z
    for k in range(z):
        c = k * pitch
        r0, t0 = flank[0]
        pts.append((rf, c - pitch / 2 + 0.0))
        pts.append((rf, c - t0 - 0.10 / rf))
        pts += [(r, c - t) for r, t in flank]
        pts += [(r, c + t) for r, t in reversed(flank)]
        pts.append((rf, c + t0 + 0.10 / rf))
    return [(r * math.cos(t), r * math.sin(t)) for r, t in pts]


def spur(z, h, at=(0, 0, 0), phase=0.0, **kw) -> cq.Workplane:
    """Spur gear; flanks are splines so the STEP stays light and smooth."""
    p = gear_profile(z, **kw)
    c, s = math.cos(math.radians(phase)), math.sin(math.radians(phase))
    p = [V(at[0] + x * c - y * s, at[1] + x * s + y * c, at[2]) for x, y in p]
    per = len(p) // z  # root, root, flank (nf), tip chamfer, chamfer, flank (nf), root
    nf = (per - 3 - 2) // 2
    edges = []
    for k in range(z):
        t = p[k * per:(k + 1) * per] + [p[((k + 1) * per) % len(p)]]
        a0, a1 = 2, 2 + nf
        b0, b1 = a1 + 2, a1 + 2 + nf
        edges += [cq.Edge.makeLine(t[0], t[1]), cq.Edge.makeLine(t[1], t[2]), cq.Edge.makeSpline(t[a0:a1])]
        edges += [cq.Edge.makeLine(t[i], t[i + 1]) for i in range(a1 - 1, b0)]
        edges += [cq.Edge.makeSpline(t[b0:b1])]
        edges += [cq.Edge.makeLine(t[i], t[i + 1]) for i in range(b1 - 1, len(t) - 1)]
    f = cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))
    return cq.Workplane(obj=cq.Solid.extrudeLinear(f, V(0, 0, h)))


def rack(n, h, body, m=MODULE, pa=PRESSURE_ANGLE, thin=0.08):
    """Rack along +Y, pitch line at x=0, teeth towards -X, from y=0 to n*pi*m."""
    p = math.pi * m
    ta = math.tan(math.radians(pa))
    add, ded = m, 1.25 * m
    pts = [(body, 0.0)]
    for k in range(n):
        y = (k + 0.5) * p
        w = p / 4 - thin
        pts += [
            (ded, y - w - ded * ta),
            (-add, y - w + add * ta),
            (-add, y + w - add * ta),
            (ded, y + w + ded * ta),
        ]
    pts += [(body, n * p)]
    pts.insert(1, (ded, 0.0))
    pts.insert(-1, (ded, n * p))
    # drop duplicates
    out = [pts[0]]
    for q in pts[1:]:
        if abs(q[0] - out[-1][0]) + abs(q[1] - out[-1][1]) > 1e-6:
            out.append(q)
    return prism_z(out, 0, h)


# ---- bearings -------------------------------------------------------------------
BRG = {"6806": (30.0, 42.0, 7.0, 0.026), "6810": (50.0, 65.0, 7.0, 0.052)}


def bearing(kind) -> cq.Workplane:
    d, od, w, _ = BRG[kind]
    t = (od - d) / 2
    outer = tube(od, od - t * 0.62, w)
    inner = tube(d + t * 0.62, d, w)
    shield = tube(od - t * 0.6, d + t * 0.6, w - 0.8, (0, 0, 0.4))
    return union(outer, inner, shield)


# ---- fasteners ------------------------------------------------------------------
HEAD = {"M2": (3.8, 1.5), "M3": (5.5, 3.0), "M4": (7.0, 4.0)}  # head diameter, head height


@dataclass
class Screw:
    kind: str  # M2 self-tapper, M3, M4
    length: float
    link: str
    pos: tuple
    dir: tuple  # from the head towards the tip
    insert: bool  # True: heat-set insert in the mating part, False: servo horn / self-tap
    note: str = ""


@dataclass
class Part:
    name: str
    link: str
    shape: cq.Workplane
    material: str
    colour: str
    print_rot: tuple = (0, 0, 0)  # degrees about X, Y, Z to reach print pose
    infill: float = 0.25
    walls: int = 4
    supports: str = "none"
    qty: int = 1
    printed: bool = True
    mass: float | None = None  # kg, for bought parts
    note: str = ""
    tags: tuple = field(default_factory=tuple)


SCREWS: list[Screw] = []


def screw(kind, length, link, pos, dir, insert=True, note=""):
    SCREWS.append(Screw(kind, length, link, tuple(pos), tuple(dir), insert, note))


def screw_solid(s: Screw) -> cq.Workplane:
    hd, hh = HEAD[s.kind]
    d = float(s.kind[1:])
    u = V(*s.dir).normalized()
    head = cyl(hd, hh, (V(*s.pos) - u * hh).toTuple(), u.toTuple())
    sock = cyl(hd * 0.5, hh * 0.6, (V(*s.pos) - u * hh).toTuple(), u.toTuple())
    shaft = cyl(d * 0.96, s.length, s.pos, u.toTuple())
    return head.cut(sock).union(shaft)


def hole(d, depth, pos, dir) -> cq.Workplane:
    """Drill tool from pos along dir."""
    u = V(*dir).normalized()
    p = V(*pos) - u * 0.01
    return cyl(d, depth + 0.01, p.toTuple(), u.toTuple())


def insert_hole(kind, depth, pos, dir) -> cq.Workplane:
    """Hole for a brass insert. The diameter lives in qarm/geometry.py."""
    return hole(INSERT_HOLE[kind], depth, pos, dir)


def tap_hole(kind, depth, pos, dir) -> cq.Workplane:
    """Hole for a screw that cuts its own thread."""
    return hole(SELF_TAP[kind], depth, pos, dir)


def saddle(x, y, z, deg=0.0, height=6.0) -> cq.Workplane:
    """Strain relief: the cable lies on top along +X (turned by deg), one 2.5 mm zip tie goes underneath and around it."""
    b = box(-3.6, 3.6, -6.5, 6.5, 0, height).cut(box(-1.8, 1.8, -7, 7, height - 4.2, height - 1.8))
    return b.rotate((0, 0, 0), (0, 0, 1), deg).translate((x, y, z))


def label(text, size, origin, normal=(0, 0, 1), x=(1, 0, 0), depth=0.6) -> cq.Workplane:
    """Letters to engrave: they reach `depth` below the plane through origin. Uses a font that comes with matplotlib."""
    import matplotlib

    n = V(*normal).normalized()
    at = V(*origin) - n * depth
    font = f"{matplotlib.get_data_path()}/fonts/ttf/DejaVuSans-Bold.ttf"
    return cq.Workplane(cq.Plane(origin=at.toTuple(), xDir=x, normal=normal)).text(text, size, depth + 1, combine=False, fontPath=font)


def ring(n, r, phase=0.0):
    return [
        (r * math.cos(math.radians(phase + 360 * k / n)), r * math.sin(math.radians(phase + 360 * k / n)))
        for k in range(n)
    ]
