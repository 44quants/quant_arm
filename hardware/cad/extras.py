# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Printed extras: fit test, mounting, power box, quick-change tools, helpers."""

from __future__ import annotations

import math

import cadquery as cq
from lib import *  # noqa: F403
from parts import BRG_FIT, JRN_FIT, MOUNT_R, sector

from qarm import geometry as g

GREEN, BLACK, GEAR, COPPER = "body", "dark", "gear", "accent"
CF, NY, TP, PG = "PETG-CF", "PAHT-CF", "TPU 95A", "PETG"
PARTS: list[Part] = []


def add(name, shape, material, colour, **k):
    PARTS.append(Part(name, "extra", shape, material, colour, **k))


# ---- print this first ------------------------------------------------------------------
def coupon():
    """Every critical fit on one small plate. The insert holes carry their diameter."""
    b = box(0, 134, 0, 64, 0, 8).edges("|Z").fillet(3)
    tools = [cyl(42 + BRG_FIT, 10, (25, 31, 1.5)), cyl(36.5, 10, (25, 31, -1))]
    for kind, x, step in (("M3", 55, 11), ("M4", 97, 11)):
        for i, d in enumerate(COUPON[kind]):
            tools.append(cyl(d, 10, (x + i * step, 48, 1.5)))
            tools.append(label(f"{d:.1f}", 4.5, (x + i * step, 57, 8)))
    x0, y0 = 92, 23  # servo end pocket and the horn pattern
    tools.append(box(x0 - S_TAIL - 0.2, x0 + S_HEAD + 0.2, y0 - S_HALF - 0.2, y0 + S_HALF + 0.2, 3, 20))
    tools.append(cyl(22, 10, (x0, y0, -1)))
    for i in range(2):  # M2 screws that cut their own thread: camera, adapter board
        tools.append(tap_hole("M2", 6.5, (116, 16 + 14 * i, 8), (0, 0, -1)))
    return cut(b, *tools)


COUPON = {k: [round(g.INSERT_HOLE[k] + d, 1) for d in (-0.1, 0.0, 0.1, 0.2)] for k in ("M3", "M4")}
add("fit_coupon", coupon(), CF, BLACK, infill=0.3, note="print first: 6806 seat, M3 and M4 insert holes, servo pocket, M2 screw")
add("fit_journal", cyl(34, 3).union(cyl(30 - JRN_FIT, 9, (0, 0, 2.9))).cut(cyl(15, 20, (0, 0, -1))), CF, BLACK, infill=1.0,
    note="print first: must slide into a 6806 with thumb pressure")


def gear_test():
    p = box(-32, 32, -14, 14, 0, 4).edges("|Z").fillet(3)
    cd = g.centre_distance(20, 20)
    for s in (-1, 1):
        p = p.union(cyl(6.0, 14, (s * cd / 2, 0, 3.9)))
    return p


add("gear_test_plate", gear_test(), CF, BLACK, infill=0.5, note="print first: two gear_test wheels must turn without binding")
add("gear_test", spur(20, 8).cut(cyl(6.2, 20, (0, 0, -1))), NY, GEAR, qty=2, infill=0.5, walls=5)


# ---- mounting -----------------------------------------------------------------------------
def clamp():
    """C-clamp: presses one base ear onto a desk up to 40 mm thick; a pin locates the ear."""
    h, t = 52, 14  # opening = desk + 7 mm ear + screw foot
    s = prism_y([(0, 0), (62, 0), (62, 11), (t, 11), (t, 11 + h), (48, 11 + h), (48, 28 + h), (0, 28 + h)], -11, 11)
    s = s.union(prism_y([(t - 1, 10), (t + 10, 10), (t - 1, 21)], -11, 11)).union(prism_y([(t - 1, 12 + h), (t + 10, 12 + h), (t - 1, 1 + h)], -11, 11))
    s = s.union(cyl(6.2, 7, (44, 0, 5 + h)).intersect(box(0, 48, -11, 11, 0, 200)))
    s = s.cut(cyl(6.6, 30, (50, 0, -5)))  # M6 clamp bolt with captive nut
    return s.cut(prism_z([(50 + 5.85 * math.cos(math.radians(a)), 5.85 * math.sin(math.radians(a))) for a in range(0, 360, 60)], 5.5, 12))


add("desk_clamp", clamp(), CF, BLACK, qty=2, infill=0.6, walls=6, print_rot=(90, 0, 0), note="M6x60 screw and two nuts each, head at the bottom; hooks over a base ear")
# the second nut sits flush on the tip of the screw and spreads the load; the foot is pushed over it
add("clamp_foot", cyl(26, 7).cut(prism_z([(5.75 * math.cos(math.radians(a)), 5.75 * math.sin(math.radians(a))) for a in range(0, 360, 60)], 2.4, 8)), TP, "rubber", qty=2, infill=1.0, note="protects the desk")


def duo(half):
    """One half of the rail that fixes two arms exactly 500 mm apart."""
    gap = 500 - 140
    x0, x1 = (-14, gap / 2 + 30) if half == 0 else (gap / 2 - 30, gap + 14)
    s = box(x0, x1, -15, 15, 0, 8).edges("|Z").fillet(4)
    lap = box(gap / 2 - 30, gap / 2 + 30, -20, 20, *((4, 9) if half == 0 else (-1, 4)))
    s = s.cut(lap)
    s = s.cut(cyl(6.6, 20, (0 if half == 0 else gap, 0, -1)))
    for dx in (-20, 20):
        for y in (-8, 8):
            x = gap / 2 + dx
            s = s.cut(cyl(g.INSERT_HOLE["M3"] if half == 0 else 3.4, 20, (x, y, -1)))
            if half:
                s = s.cut(cyl(6.4, 3, (x, y, 5.2 + 0.0)))
    return s.translate((-(x0 + x1) / 2, 0, 0))


add("duo_rail_a", duo(0), CF, BLACK, qty=2, infill=0.5, walls=5, note="two rails join two arms, 500 mm apart")
add("duo_rail_b", duo(1), CF, BLACK, qty=2, infill=0.5, walls=5)


# ---- power and emergency stop --------------------------------------------------------------
BX, BY, BH = 81, 48, 74  # half length, half width, height; the stop button with its contact block needs about 62 mm below the lid
POSTS = [(x, y) for x in (-73.5, 73.5) for y in (-40.5, 40.5)]
STOP_X, START_X = -48, -2
RELAY_X = (31, 63)


def pbox():
    """STOP on the left, two car relays lying on the right, connectors loose on top of them. Cables leave at the back."""
    outer = box(-BX, BX, -BY, BY, 0, BH).edges("|Z").fillet(6)
    b = outer.cut(box(-BX + 3, BX - 3, -BY + 3, BY - 3, 3, BH + 2).edges("|Z").fillet(3.5))
    for x, y in POSTS:
        b = b.union(cyl(9.5, BH - 3, (x, y, 2.9)).intersect(outer)).cut(insert_hole("M3", 9, (x, y, BH), (0, 0, -1)))
    for x in RELAY_X:  # body 28 x 28 x 25 mm; two zip ties joined to one long one go through the tunnel and around it
        b = b.union(box(x - 14.5, x + 14.5, -21, -2, 2.9, 7.4)).cut(box(x - 16, x + 16, -13.4, -9.6, 4.2, 6.4))
        for s in (-1, 1):
            b = b.union(box(*sorted((x + s * 14.4, x + s * 15.6)), -21, -15.5, 2.9, 14)).union(box(*sorted((x + s * 14.4, x + s * 15.6)), -7.5, -2, 2.9, 14))
    for x, d in ((-62, 8.2), (-20, 8.2)):  # 12 V in, 12 V to the arm: each with a place for a zip tie
        b = b.cut(cyl(d, 10, (x, BY + 3, 12.4), (0, -1, 0))).union(saddle(x, 36, 2.9, 90, 6.6))
    b = b.cut(cyl(12.3, 10, (START_X, -BY - 3, 46), (0, 1, 0)))  # START, a 12 mm button in the front
    for x in range(20, 65, 6):  # the relay coils get warm
        b = b.cut(box(x - 1.2, x + 1.2, BY - 6, BY + 3, 14, 40)).cut(box(x - 1.2, x + 1.2, -BY - 3, -BY + 6, 14, 40))
    for x, t in ((-62, "IN"), (-20, "ARM")):
        b = b.cut(label(t, 8, (x, BY, 24), (0, 1, 0), (-1, 0, 0)))
    return b


def plid(start22=False):
    """Lid. With start22 a second 22 mm hole takes a START button with screw terminals: then nothing needs solder."""
    b = box(-BX, BX, -BY, BY, 0, 4).edges("|Z").fillet(6)
    b = b.cut(cyl(22.4, 10, (STOP_X, 0, -1)))  # 22 mm mushroom button
    if start22:
        b = b.cut(cyl(22.4, 10, (START_X, 0, -1)))
    for x, y in POSTS:
        b = b.cut(cyl(3.4, 10, (x, y, -1))).cut(cyl(6.4, 10, (x, y, 2.2)))
    return b


add("power_box", pbox(), PG, BLACK, infill=0.25, note="plain PETG, not carbon-filled: carbon conducts")
add("power_lid", plid(), PG, COPPER, infill=0.4, note="yellow or orange so the stop button stands out")
add("power_lid_22", plid(True), PG, COPPER, infill=0.4, note="instead of power_lid, for a 22 mm START button with screw terminals (no soldering)")


# ---- quick-change tools ----------------------------------------------------------------------
def socket(top):
    s = cyl(56, top - 1.2, (0, 0, 1.2))
    s = cut(s, cyl(38.5, 10).intersect(cyl(60, 7.25)), cyl(46, 7.25 - 3.95, (0, 0, 3.95)))
    for k in range(3):
        s = s.cut(sector(18, 23, 120 * k + 60 - 21, 120 * k + 60 + 21, 0, 5))
    return s.cut(cyl(2.8, 12, (30, 0, 5.6), (-1, 0, 0)))


add("tool_blank", socket(14), CF, BLACK, infill=0.6, note="starting point for your own tools: 6.7 mm of solid on top")


def pen():
    s = socket(12).union(cyl(26, 46, (0, 0, 11.9)))
    s = s.cut(cyl(13, 60, (0, 0, 14)))
    for a in (0, 120, 240):  # three screws centre anything from 6 to 12 mm
        u = (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)
        for z in (24, 48):
            s = s.cut(cyl(g.INSERT_HOLE["M3"], 20, (u[0] * 15, u[1] * 15, z), tuple(-c for c in u)).intersect(cyl(26.5, 60, (0, 0, 0)).cut(cyl(12, 60))))
    return s


add("tool_pen", pen(), CF, BLACK, infill=0.5, note="holds pens, probes, screwdriver bits, 6 to 12 mm")


def nozzle():
    s = socket(12)
    s = s.union(hull_z([(14, 0, 9), (-14, 0, 9)], 11.9, 40))
    s = s.cut(cyl(6.3, 80, (14, 0, 8)))  # 6 mm silicone tube
    s = s.cut(cyl(6.3, 60, (14, 0, 9), (1, 0, 0)))
    return s.cut(box(-17.8, -10.2, -12, 12, 16, 60)).union(box(-24, -22.4, -9, 9, 11.9, 40))


add("tool_water", nozzle(), PG, COPPER, infill=0.6, note="6 mm silicone tube and a capacitive soil probe")


# ---- helpers on the table ------------------------------------------------------------------------
def tray():
    b = box(-60, 60, -50, 50, 0, 24).edges("|Z").fillet(6)
    return b.cut(box(-57.5, 57.5, -47.5, 47.5, 2.4, 40).edges("|Z").fillet(4)).edges(">Z").fillet(0.8)


add("tray", tray(), PG, BLACK, infill=0.2)


def pcb_rest():
    """Holds a board on edge so that the fingers can take it, and steady for soldering."""
    b = box(-40, 40, -22, 22, 0, 8).edges("|Z").fillet(4).union(box(-40, 40, -7, 7, 7.9, 20).edges(">Z").chamfer(2))
    for i, w in enumerate((1.2, 1.8, 2.4)):
        b = b.cut(box(-41, 41, -0.0 + (i - 1) * 4.2 - w / 2, (i - 1) * 4.2 + w / 2, 10, 30))
    return b


add("pcb_rest", pcb_rest(), PG, BLACK, infill=0.5, note="slots for 1.0, 1.6 and 2.0 mm boards")
add("cable_clip", tube(13, 9, 8).cut(box(-3, 3, 0, 20, -1, 20)).union(box(-9, 9, -9, -6, 0, 8)).cut(cyl(3.4, 20, (-0.0, -20, 4), (0, 1, 0)).intersect(box(-3, 3, -20, -5, 0, 8))), PG, BLACK, qty=6, infill=1.0)
