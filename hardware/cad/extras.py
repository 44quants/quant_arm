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
    """Every critical fit on one small plate."""
    b = box(0, 118, 0, 62, 0, 8).edges("|Z").fillet(3)
    tools = [cyl(42 + BRG_FIT, 10, (25, 31, 1.5)), cyl(36.5, 10, (25, 31, -1))]
    for i, d in enumerate((4.0, 4.1, 4.2)):  # M3 insert
        tools.append(cyl(d, 10, (56 + i * 9, 53, 1.5)))
    for i, d in enumerate((5.5, 5.6, 5.7)):  # M4 insert
        tools.append(cyl(d, 10, (84 + i * 11, 53, 1.5)))
    x0, y0 = 90, 26  # servo end pocket and the horn pattern
    tools.append(box(x0 - S_TAIL - 0.2, x0 + S_HEAD + 0.2, y0 - S_HALF - 0.2, y0 + S_HALF + 0.2, 3, 20))
    tools.append(cyl(22, 10, (x0, y0, -1)))
    b = cut(b, *tools)
    return b


add("fit_coupon", coupon(), CF, BLACK, infill=0.3, note="print first: 6806 seat, M3 and M4 insert holes, servo pocket")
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


add("desk_clamp", clamp(), CF, BLACK, qty=2, infill=0.6, walls=6, print_rot=(90, 0, 0), note="M6x60 bolt and nut each; hooks over a base ear")
add("clamp_foot", cyl(26, 5).cut(cyl(10.5, 3.2, (0, 0, 2))), TP, "rubber", qty=2, infill=1.0, note="protects the desk")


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
            s = s.cut(cyl(4.1 if half == 0 else 3.4, 20, (x, y, -1)))
            if half:
                s = s.cut(cyl(6.4, 3, (x, y, 5.2 + 0.0)))
    return s.translate((-(x0 + x1) / 2, 0, 0))


add("duo_rail_a", duo(0), CF, BLACK, qty=2, infill=0.5, walls=5, note="two rails join two arms, 500 mm apart")
add("duo_rail_b", duo(1), CF, BLACK, qty=2, infill=0.5, walls=5)


# ---- power and emergency stop --------------------------------------------------------------
def pbox(h=74):  # the stop button with its contact block needs about 60 mm below the lid
    b = box(-60, 60, -42, 42, 0, h).edges("|Z").fillet(6)
    b = b.cut(box(-57, 57, -39, 39, 3, h + 2).edges("|Z").fillet(3.5))
    for x in (-52, 52):
        for y in (-34, 34):
            b = b.union(cyl(9, h - 3, (x, y, 2.9)).intersect(box(-60, 60, -42, 42, 0, h).edges("|Z").fillet(6))).cut(cyl(4.1, 9, (x, y, h - 8)))
    b = b.cut(cyl(8.2, 10, (-63, 14, 20), (1, 0, 0))).cut(cyl(12.4, 10, (55, 0, 20), (1, 0, 0)))  # DC jack in, cable gland out
    b = b.cut(cyl(12.3, 10, (36, -45, 46), (0, 1, 0)))  # start button, beside the body of the stop button
    for x in (-45, -40, -35, 35, 40, 45):
        b = b.cut(box(x - 1.2, x + 1.2, 35, 50, 14, 40))
    return b


def plid():
    b = box(-60, 60, -42, 42, 0, 4).edges("|Z").fillet(6)
    b = b.cut(cyl(22.4, 10, (0, 0, -1)))  # 22 mm mushroom button
    for x in (-52, 52):
        for y in (-34, 34):
            b = b.cut(cyl(3.4, 10, (x, y, -1))).cut(cyl(6.4, 10, (x, y, 2.2)))
    return b


add("power_box", pbox(), PG, BLACK, infill=0.25, note="plain PETG, not carbon-filled: carbon conducts")
add("power_lid", plid(), PG, COPPER, infill=0.4, note="yellow or orange so the stop button stands out")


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
            s = s.cut(cyl(4.1, 20, (u[0] * 15, u[1] * 15, z), tuple(-c for c in u)).intersect(cyl(26.5, 60, (0, 0, 0)).cut(cyl(12, 60))))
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
