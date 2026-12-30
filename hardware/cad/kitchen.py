# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Printed parts of the bread station. Nothing printed touches food: only bought steel, glass and wood does."""

from __future__ import annotations

import math

import cadquery as cq
from extras import BLACK, CF, COPPER, GREEN, PG, TP, add
from lib import *  # noqa: F403

from qarm import geometry as g
from qarm import mjcf

TILT = mjcf.TILT  # deg, grooves point down like the simulated ones
CORE = mjcf.GRIP[1]  # half thickness between the fingers
SIDE = 18.0  # half width of a keyed block
H = mjcf.GRIP[2] * 1000  # half height
CORE = CORE * 1000
TIP = 9.0  # fingertip beyond the TCP
JARS = {"flour": 105.0, "water": 87.0}  # outer diameter of YOUR jars: measure and change, then rebuild
CUP = 54.0


def finger_groove(s, c=0.35):
    """Space of one finger at side s, block centre = TCP, finger pointing to +X. Real taper: 9 mm at the tip, 18 mm at the root."""
    z0, z1 = g.TCP_FROM_FLANGE + TIP, 62.0  # along the finger, from the tip backwards
    w = lambda z: 4.5 + 4.5 * (z0 - z) / 43.5 + c  # noqa: E731
    x = lambda z: z - g.TCP_FROM_FLANGE  # noqa: E731
    p = prism_y([(x(z0) + 0.8, -w(z0)), (x(z0) + 0.8, w(z0)), (x(z1), w(z1)), (x(z1), -w(z1))], CORE, 40)
    lead = prism_y([(x(z0) + 0.8, -w(z0) - 3), (x(z0) + 0.8, w(z0) + 3), (x(z1), w(z1) + 3), (x(z1), -w(z1) - 3)], SIDE - 3, 40)
    ramp = p.union(cq.Workplane(obj=cq.Solid.makeLoft([  # chamfer that guides the finger into the groove
        cq.Wire.makePolygon([V(x(z0) + 0.8, SIDE - 6, -w(z0)), V(x(z0) + 0.8, SIDE - 6, w(z0)), V(x(z1), SIDE - 6, w(z1)), V(x(z1), SIDE - 6, -w(z1))], close=True),
        cq.Wire.makePolygon([V(x(z0) + 0.8, SIDE + 0.1, -w(z0) - 3.5), V(x(z0) + 0.8, SIDE + 0.1, w(z0) + 3.5), V(x(z1), SIDE + 0.1, w(z1) + 3.5), V(x(z1), SIDE + 0.1, -w(z1) - 3.5)], close=True)], True)))
    del lead
    return ramp if s > 0 else ramp.mirror("XZ")


def keyed(x0=-19.0, x1=14.0):
    """Grip block with two finger grooves, fingers come along +X and TILT degrees down."""
    b = box(x0, x1, -SIDE, SIDE, -H, H).edges("|Z").fillet(3).edges("#Z").chamfer(0.8)
    for s in (1, -1):
        b = b.cut(finger_groove(s).rotate((0, 0, 0), (0, 1, 0), TILT))
    return b


def handle(od, keyed_grip=True, height=16.0):
    """Clamp ring for a jar, with the grip in front. Block centre is 27 mm from the jar wall as in the simulation."""
    r = od / 2 + 0.3
    ring = tube(2 * r + 7, 2 * r, height, (0, 0, -height / 2))
    ring = ring.union(box(-r - 14, -r - 1, -8, 8, -height / 2, height / 2)).cut(box(-r - 20, -r + 3, -1.5, 1.5, -40, 40))
    ring = ring.cut(cyl(4.4, 40, (-r - 9, -20, 0), (0, 1, 0))).cut(cyl(8.2, 10, (-r - 9, 5.0, 0), (0, 1, 0)))
    b = keyed() if keyed_grip else box(-11, 11, -9, 9, -H, H).edges("|Z").fillet(2)
    b = b.rotate((0, 0, 0), (0, 0, 1), 180).translate((r + 27, 0, 0))
    web = box(r + 1.5, r + 27 - (13.5 if keyed_grip else 10.5), -8, 8, -height / 2, height / 2)
    return ring.union(web).union(b).cut(cyl(2 * r, 200, (0, 0, -100)))


add("jar_grip_flour", handle(JARS["flour"]), CF, COPPER, infill=0.2, walls=3, note="flour jar, outer diameter 105 mm; M4x20 bolt and nut, thin rubber strip inside")
add("jar_grip_water", handle(JARS["water"]), CF, COPPER, infill=0.2, walls=3, note="water jug, outer diameter 87 mm; M4x20 bolt and nut")
add("cup_grip", handle(CUP, False, 14), CF, COPPER, infill=0.2, walls=3, note="small steel cup for salt and yeast, outer diameter 54 mm")


def spoon_grip():
    """Clamps on the handle of a wooden or steel spoon, 8 to 11 mm thick."""
    b = keyed(-17, 13).cut(cyl(11.2, 100, (0, 0, -50)))
    for z in (-15, 15):  # M3 set screws press the handle against the far wall
        b = b.cut(cyl(2.8, 40, (0, 0, z), (1, 0, 0)))
    return b


add("spoon_grip", spoon_grip(), CF, COPPER, infill=0.4, walls=4, note="two M3x10 screws clamp a spoon handle of 8 to 11 mm; spoon end 200 mm below the top of the grip")


def stand():
    x, y, z = 32, 30, 176
    s = box(-x, x, -y, y, 0, 8).edges("|Z").fillet(5).union(box(x - 14, x, -20, 20, 7.9, z).edges("|Z").fillet(3))
    s = s.union(prism_y([(x - 13, 7.9), (x - 34, 7.9), (x - 13, 40)], -4, 4))
    for k in (1, -1):
        y0, y1 = sorted((k * 11.0, k * 17.0))
        s = s.union(prism_y([(x - 8, z - 30), (x - 8, z), (-x + 8, z), (-x + 8, z - 7), (x - 18, z - 9)], y0, y1))
        s = s.cut(cyl(5.4, 20, (-20, k * 21, -1))).cut(cyl(5.4, 20, (12, k * 24, -1)))
    return s


add("spoon_stand", stand(), CF, GREEN, infill=0.3, note="screw or tape it down; the spoon hangs by its grip")


def cover():
    c = cyl(212, 3.2).cut(tube(196, 192, 1.2, (0, 0, -0.01))).union(cyl(44, 5, (0, 0, 3.1)))
    return c.cut(cyl(4.4, 20, (0, 0, -1))).cut(cyl(8.4, 3.2, (0, 0, -0.01)))


add("bowl_cover", cover(), PG, BLACK, infill=0.3, note="lies on the bowl rim, does not touch the dough; a bought 21 cm glass or steel lid works too")
add("cover_knob", box(-9, 9, -9, 9, 0, 48).edges("|Z").fillet(2).cut(insert_hole("M4", 9, (0, 0, 0), (0, 0, 1))).edges(">Z").chamfer(1.5), CF, COPPER, infill=0.8, note="M4 insert, screwed on from below")


# ---- scale: NA1 beam 97 x 24 x 22 mm between base and platform -------------------------------------------
def slots(y, z, d=6.4):
    return [box(x - 5, x + 5, y - d / 2, y + d / 2, z, z + 40).union(cyl(d, 40, (x - 5, y, z))).union(cyl(d, 40, (x + 5, y, z))) for x in (-37, 37)]


def scale_base():
    b = box(-72, 72, -72, 72, 0, 5).edges("|Z").fillet(8)
    b = b.union(box(-49, -26, -14, 14, 4.9, 8))  # the beam is bolted down at this end and floats elsewhere
    b = b.cut(slots(0, -1)[0]).cut(box(-47, -27, -6.5, 6.5, -0.1, 2.6))
    for x in (-62, 62):  # overload stops: M4 screws end 1 mm below the platform
        for y in (-62, 62):
            b = b.union(cyl(12, 18, (x, y, 4.9))).cut(insert_hole("M4", 9, (x, y, 22.9), (0, 0, -1))).cut(cyl(4.4, 30, (x, y, 6)))
    b = b.union(tube(5, 2.4, 6, (30, 45, 4.9))).union(tube(5, 2.4, 6, (55, 45, 4.9)))
    return b.union(box(20, 65, 30, 32, 4.9, 12))


def scale_top():
    p = box(-88, 88, -88, 88, 0, 5).edges("|Z").fillet(10)
    p = p.cut(slots(0, -10)[1]).cut(box(27, 47, -6.5, 6.5, 2.6, 10))
    for a in (45, 135, 225, 315):
        c = 107.5 * math.cos(math.radians(a)), 107.5 * math.sin(math.radians(a))
        p = p.union(cyl(6, 14, (*c, 4.9)))
    return p.edges(">Z").chamfer(0.6)


add("scale_base", scale_base(), PG, BLACK, infill=0.5, walls=4, note="M6x12 countersunk through the slot into the beam; four M4x16 screws set 1 mm of free travel")
add("scale_top", scale_top(), CF, GREEN, infill=0.6, walls=5, note="four pins centre a 20 cm steel bowl")
add("scale_spacer", box(26, 49, -14, 14, 0, 3).cut(slots(0, -10)[1]), PG, BLACK, infill=1.0, note="between beam and top plate, so that only the end of the beam carries")
add("scale_foot", cyl(16, 2), TP, "rubber", qty=4, infill=1.0)
