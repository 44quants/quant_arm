# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Every QuantArm part, modelled in its own link frame at the zero pose.

Link frames (see qarm.geometry): base/turret = table centre, upper = J2 axis,
fore = J3 axis, yoke/wrist = wrist centre, tool/jaws = J6 horn face.
"""

from __future__ import annotations

import math

import cadquery as cq
from lib import *  # noqa: F403

from qarm import geometry as g

GREEN, BLACK, GEAR, RUBBER, COPPER = "body", "dark", "gear", "rubber", "accent"
CF, NY, TP = "PETG-CF", "PAHT-CF", "TPU 95A"

PARTS: list[Part] = []


def add(*a, **k) -> Part:
    p = Part(*a, **k)
    PARTS.append(p)
    return p


# ---- shared joint stack along Y ------------------------------------------------
Y_L, Y_R = -28.0, 13.0  # moving root block
Y_G0, Y_G1 = 13.0, 27.0  # bull gear
CH_L = (-37.5, -29.0)  # fixed cheeks, bearing pockets open to the inside
CH_R = (28.5, 37.0)
LIP = 1.5
BRG_FIT, JRN_FIT = g.BEARING_FIT, g.JOURNAL_FIT
M2_PLATE = 2.4  # plastic under the head of a servo screw: the M2x6 from the servo's own bag then grips 3.6 mm

GF = lambda y0: frame((0, y0, 0), (0, 1, 0), (1, 0, 0))  # noqa: E731  gear frame: z->+Y, y->-Z


def mesh_phase(z_bull, z_pin, beta, bull_phase=0.0):
    f = ((beta - bull_phase) / (360 / z_bull)) % 1.0
    return beta + 180 - (0.5 - f) * 360 / z_pin


def pinion(z, h, name, link, horn_loc, phase, floor=3.8):
    """Pinion screwed on the servo horn with 4x M3x6 sunk in counterbores."""
    p = spur(z, h, phase=phase).cut(cyl(9.5, 1.2, (0, 0, -0.01)))
    p = p.cut(cyl(6.2, h + 1, (0, 0, -0.5)))
    for x, y in ring(4, HORN_BCD / 2, 45):
        p = cut(p, cyl(3.3, h, (x, y, -0.5)), cyl(6.0, h, (x, y, floor)))
    loc = horn_loc
    for x, y in ring(4, HORN_BCD / 2, 45):
        q = loc * cq.Location(V(x, y, floor))
        d = (loc * cq.Location(V(x, y, 0))).toTuple()[0]
        o = q.toTuple()[0]
        screw("M3", 6, link, o, tuple(d[i] - o[i] for i in range(3)), insert=False, note="horn")
    return p


def cradle(zp, depth=12.0, wall=3.0, posts=True, slot=True):
    """Servo cradle in the shaft frame, growing from plane zp (behind the rear lid)."""
    top = S_REAR_LID + depth
    c = 0.2
    outer = box(-S_TAIL - c - wall, S_HEAD + c + wall, -S_HALF - c - wall, S_HALF + c + wall, zp, top)
    inner = box(-S_TAIL - c, S_HEAD + c, -S_HALF - c, S_HALF + c, zp - 0.01, top + 0.01)
    r = outer.cut(inner)
    if slot:
        h = S_REAR_LID - 0.8
        r = r.cut(box(-21, -7, -30, 30, zp + 0.6, h)).cut(box(-60, -30, -6, 6, zp + 0.6, h))
    if posts:
        for x, y in S_REAR_HOLES:
            px = (x - 2.6, x + 3.0) if x < -20 else (x - 4.2, x + 3.6)
            py = sorted((math.copysign(8.95, y), math.copysign(S_HALF + c + 0.5, y)))
            r = r.union(box(px[0], px[1], py[0], py[1], zp, S_REAR_LID))
        r = r.cut(cyl(HORN_D + 1.6, 30, (0, 0, S_REAR_LID + 0.4), (0, 0, -1)))
    return r


def cradle_screws(tool, loc, link, z_head=S_REAR_LID - M2_PLATE, length=6):
    """Holes and M2 screws through the cradle posts; heads sunk to z_head."""
    for x, y in S_REAR_HOLES:
        a = (loc * cq.Location(V(x, y, z_head))).toTuple()[0]
        b = (loc * cq.Location(V(x, y, z_head + 1))).toTuple()[0]
        u = tuple(b[i] - a[i] for i in range(3))
        tool.append(hole(2.3, 14, a, u))
        tool.append(hole(4.4, 40, a, tuple(-c for c in u)))
        screw("M2", length, link, a, u, insert=False, note="servo")


SERVO_LOCS: list[tuple[int, str, cq.Location]] = []  # (bus id, link, shaft frame)

# =============================================================================
# BASE
# =============================================================================
R_BASE = 88.0
Z_BASE = 60.0
Z_J1_HORN = 47.0
MOUNT_R = 140 / math.sqrt(2)  # 140 x 140 mm, M6

j1_locs = [frame((x, y, Z_J1_HORN), (0, 0, 1), (1, 0, 0)) for x, y in g.J1_SHAFTS]


def bevel(wp, c, faces=("<Y", ">Y")):
    """Chamfer the outline of an extrusion; keeps the raw solid if OCC refuses."""
    for f in faces:
        try:
            q = wp.faces(f).edges().chamfer(c)
            if q.val().isValid():
                wp = q
        except Exception:  # noqa: BLE001 - OCC raises many types; the bevel is cosmetic
            print("   bevel skipped")
    return wp


def make_base():
    b = bevel(cyl(2 * R_BASE, Z_BASE), 1.5, ("<Z",)).cut(cyl(2 * (R_BASE - 3.6), Z_BASE, (0, 0, 4)))
    ears = None
    for k in range(4):
        a = math.radians(45 + 90 * k)
        x, y = MOUNT_R * math.cos(a), MOUNT_R * math.sin(a)
        e = hull_z([(x, y, 9.5), (x * 0.8, y * 0.8, 15)], 0, 7)
        ears = e if ears is None else ears.union(e)
    b = b.union(ears.cut(cyl(2 * (R_BASE - 3.6), 20)))
    col = cyl(78, 44)
    b = b.union(col)
    add_, tools = [], []
    for loc in j1_locs:
        add_.append(put(cradle(4 - Z_J1_HORN), loc))
        cradle_screws(tools, loc, "base")
        tools.append(put(box(-20.5, -8, -9.4, 9.4, -60, S_REAR_LID - 3.6), loc))  # plug window
    b = union(b, *add_)
    # cover bosses
    for x, y in ring(6, R_BASE - 6.5, 0):
        b = b.union(cyl(9, Z_BASE - 3.0 - 30, (x, y, 30)).union(
            cq.Workplane(obj=cq.Solid.makeCone(0.5, 4.5, 8, V(x, y, 22), V(0, 0, 1)))))
        tools.append(insert_hole("M3", 8, (x, y, Z_BASE - 3.0), (0, 0, -1)))
        screw("M3", 8, "base", (x, y, Z_BASE), (0, 0, -1), note="cover")
    b = b.intersect(cyl(2 * R_BASE, 80).union(ears))
    # bearing column
    tools += [cyl(65 + BRG_FIT, 60, (0, 0, 10)), cyl(58, 30, (0, 0, -1))]
    for x, y in ring(3, 36, 60):
        tools.append(insert_hole("M3", 8, (x, y, 44), (0, 0, -1)))
        screw("M3", 8, "base", (x, y, 47), (0, 0, -1), note="J1 race clamp")
    # mounting holes, M6
    for k in range(4):
        a = math.radians(45 + 90 * k)
        tools.append(cyl(6.6, 20, (MOUNT_R * math.cos(a), MOUNT_R * math.sin(a), -1)))
    # rear: USB-C of the adapter board, 12 V cable; vents
    pa = math.radians(POWER_IN)
    tools += [box(-95, -78, USB_Y - 7.5, USB_Y + 7.5, 7, 17.5), cyl(8.2, 20, (95 * math.cos(pa), 95 * math.sin(pa), 12.4), (-math.cos(pa), -math.sin(pa), 0))]
    for k in (-3, -2, 2, 3):
        tools.append(box(-95, -78, k * 9 - 1.6, k * 9 + 1.6, 26, 46))
        tools.append(box(78, 95, k * 9 - 1.6, k * 9 + 1.6, 26, 46))
    # floor channels: servo 1 to servo 2, and the board to the open bottom of the hub, all below the lower bearing
    tools += [box(-27, -13, -47, 47, 1.6, 8.4), box(-47, -20, -7, 7, 1.6, 8.4)]
    # posts for the adapter board, screwed down with four M2x6
    for x, y in BOARD_HOLES:
        b = b.union(cyl(7, BOARD_Z - 3.5, (x, y, 3.5)))
        tools.append(tap_hole("M2", 7, (x, y, BOARD_Z), (0, 0, -1)))
        screw("M2", 6, "base", (x, y, BOARD_Z + 1.6), (0, 0, -1), insert=False, note="board")
    # rails that hold one lever connector on each side (plus and minus), wires up; strain relief for the 12 V cable
    for s in (-1, 1):
        for y in (22.4, 32.8):
            b = b.union(box(-60, -37, *sorted((s * y, s * (y + 1.6))), 3.5, 13))
    b = b.union(saddle(77 * math.cos(pa), 77 * math.sin(pa), 3.8, POWER_IN))
    b = b.intersect(cyl(2 * R_BASE, 80).union(ears))
    return cut(b, *tools)


# Waveshare Bus Servo Adapter (A): 42 x 33 mm, holes 37 x 28 mm. USB-C, terminal and DC socket face the rear wall.
BOARD_X, BOARD_Z = -78.5, 9.0  # rear edge, underside
USB_Y = -11.3
POWER_IN = 150.0  # deg around the base
BOARD_HOLES = [(BOARD_X + 2.5 + dx, dy) for dx in (0, 28) for dy in (-18.5, 18.5)]


def make_board():
    b = box(BOARD_X, BOARD_X + 33, -21, 21, BOARD_Z, BOARD_Z + 1.6)
    b = b.cut(cyl(2.5, 9, (*BOARD_HOLES[0], 5)))
    for x, y in BOARD_HOLES[1:]:
        b = b.cut(cyl(2.5, 9, (x, y, 5)))
    t = BOARD_Z + 1.5
    b = b.union(box(BOARD_X - 0.8, BOARD_X + 7, USB_Y - 4.5, USB_Y + 4.5, t, t + 3.3))  # USB-C
    b = b.union(box(BOARD_X - 0.3, BOARD_X + 14, 6.8, 15.8, t, t + 11))  # DC socket
    b = b.union(box(BOARD_X - 0.5, BOARD_X + 6.5, -3.7, 3.6, t, t + 8.5))  # screw terminal
    for y in (10.5, -1.7):  # two servo sockets, open at the top
        b = b.union(box(BOARD_X + 28, BOARD_X + 33, y - 5.2, y + 5.2, t, t + 8))
    return b


add("base_body", "base", make_base(), CF, GREEN, infill=0.2, note="stands on the table")
add("adapter_board", "base", make_board(), "bought", "servo", printed=False, mass=0.012)
add("base_well_plug", "base", cyl(58.3, 2.2).cut(cyl(9, 3, (24, 0, -0.5))), TP, RUBBER, infill=0.3, supports="none",
    note="closes the hole under the hub, so that no cable gets under the base")


def make_base_cover():
    c = bevel(cyl(2 * R_BASE, 3, (0, 0, Z_BASE)), 1.4, (">Z",)).cut(cyl(63.5, 10, (0, 0, Z_BASE - 1)))
    c = c.cut(tube(154, 150, 1.0, (0, 0, Z_BASE + 2.2)))
    # clearance for the two J1 pinions' screw heads is inside the housing height
    for x, y in ring(6, R_BASE - 6.5, 0):
        c = cut(c, cyl(3.4, 10, (x, y, Z_BASE - 1)), cyl(6.2, 5, (x, y, Z_BASE + 1.4)))
    lip = tube(2 * R_BASE - 8.0, 2 * R_BASE - 11, 2, (0, 0, Z_BASE - 2))
    for x, y in ring(6, R_BASE - 6.5, 0):
        lip = lip.cut(cyl(11, 10, (x, y, Z_BASE - 4)))
    return c.union(lip)


for s in SCREWS:
    if s.note == "cover":
        s.pos = (s.pos[0], s.pos[1], Z_BASE + 1.4)
add("base_cover", "base", make_base_cover(), CF, BLACK, print_rot=(180, 0, 0))

add("j1_race_clamp", "base",
    cut(tube(78, 59.5, 3, (0, 0, 44)), *[cyl(3.4, 10, (x, y, 40)) for x, y in ring(3, 36, 60)]),
    CF, BLACK, infill=0.4)
for s in SCREWS:
    if s.note == "J1 race clamp":
        s.pos = (s.pos[0], s.pos[1], 47.0)
        s.kind = "M3"
add("j1_race_spacer", "base", tube(64.8, 58.5, 17, (0, 0, 17)), CF, BLACK)

for i, ((x, y), loc) in enumerate(zip(g.J1_SHAFTS, j1_locs)):
    beta = math.degrees(math.atan2(y, x))
    ph = mesh_phase(39, 34, beta)
    p = pinion(34, 12, "j1_pinion", f"pin{i + 1}", loc, ph)
    add("j1_pinion", f"pin{i + 1}", put(p, loc), NY, GEAR, infill=0.4, walls=5, qty=2 if i == 0 else 0)
    SERVO_LOCS.append((i + 1, "base", loc))

# =============================================================================
# TURRET (rotates with J1)
# =============================================================================


HUB_SCREWS = [(25.4 * math.cos(math.radians(a)), 25.4 * math.sin(math.radians(a))) for a in (30, 90, 150, 240, 270, 300)]


def make_hub():
    h = cyl(50 - JRN_FIT, 31.2, (0, 0, 10.2))
    h = h.union(cyl(54, 6.2, (0, 0, 41)))
    h = h.union(spur(39, 12, at=(0, 0, 47)))
    h = h.union(cyl(61.0, 5.5, (0, 0, 59)))
    h = cut(h, cyl(40, 60, (0, 0, 20.2)), cyl(35, 60, (0, 0, 0)))
    h = h.cut(cq.Workplane(obj=cq.Solid.makeCone(17.5, 20, 2.5, V(0, 0, 18), V(0, 0, 1))))
    for x, y in HUB_SCREWS:
        h = h.cut(insert_hole("M4", 9, (x, y, g.HUB_TOP), (0, 0, -1)))
        screw("M4", 12, "turret", (x, y, g.HUB_TOP + 3.3), (0, 0, -1), note="turret to hub")
    for x, y in ring(4, 21.3, 45):
        h = h.cut(insert_hole("M3", 8, (x, y, 10.2), (0, 0, 1)))
        screw("M3", 10, "turret", (x, y, 7.0), (0, 0, 1), note="J1 retainer")
    return h


add("j1_hub", "turret", make_hub(), NY, GEAR, infill=0.4, walls=5, print_rot=(180, 0, 0),
    supports="none", note="gear and hollow shaft in one piece")
add("j1_retainer", "turret",
    cut(tube(54, 35, 3, (0, 0, 7.0)), *[cyl(3.4, 9, (x, y, 5)) for x, y in ring(4, 21.3, 45)]), CF, BLACK, infill=0.5)

Z2 = g.H_SHOULDER
j2_locs = [frame((x, Y_G0, Z2 + z), (0, 1, 0), (0, 0, 1)) for x, z in g.J2_SHAFTS]


def bearing_seat(y0, y1, inner_open_positive, cx=0.0, cz=0.0):
    """Tool that cuts a 6806 pocket with an outer lip into a cheek."""
    depth = (y1 - y0) - LIP + 0.63
    if inner_open_positive:  # left cheek: pocket opens towards +Y
        return cyl(42 + BRG_FIT, depth, (cx, y0 + LIP, cz), (0, 1, 0)).union(cyl(36.5, LIP + 2, (cx, y0 - 1, cz), (0, 1, 0)))
    return cyl(42 + BRG_FIT, depth, (cx, y1 - LIP, cz), (0, -1, 0)).union(cyl(36.5, LIP + 2, (cx, y1 + 1, cz), (0, -1, 0)))


def make_turret():
    zf = g.HUB_TOP
    ft = 7.5
    side = hull2d([(0, Z2, 28), (-51.6, zf + 4, 4), (51.6, zf + 4, 4), (-51.6, zf + 26, 4), (51.6, zf + 26, 4)])
    L = bevel(prism_y(side, *CH_L), 2.0, ("<Y",))
    R = bevel(prism_y(side, *CH_R), 2.0, (">Y",))
    floor = box(-55.6, 55.6, CH_L[0], CH_R[1], zf, zf + ft).edges("|Z").chamfer(2.0)
    walls = box(-55.6, -52.4, CH_L[0], CH_R[1], zf, Z2 - 38).union(box(52.4, 55.6, CH_L[0], CH_R[1], zf, Z2 - 38))
    t = union(L, R, floor, walls)
    adds, tools = [], []
    for loc in j2_locs:
        adds.append(put(cradle(CH_L[1] - 0.5 - Y_G0, depth=11.0), loc))
        cradle_screws(tools, loc, "turret")
        tools.append(put(box(-20.5, -8, -7, 7, -60, S_REAR_LID - 3.2), loc))  # plug access window
        o = loc.toTuple()[0]
        tools.append(cyl(35, 20, (o[0], CH_R[0] - 1, o[2]), (0, 1, 0)))  # pinion access
    t = union(t, *adds)
    # keep the volume swept by the arm root free
    tools.append(cyl(50, 57.0, (0, CH_L[1] + 0.3, Z2), (0, 1, 0)))
    tools.append(box(-70, 70, CH_L[1] + 0.3, CH_R[0] - 0.3, Z2 - 24.6, Z2 + 60))
    tools += [bearing_seat(*CH_L, True, 0, Z2), bearing_seat(*CH_R, False, 0, Z2)]
    tools.append(cyl(36, 40, (0, 0, zf - 1)))
    for x, y in HUB_SCREWS:
        tools += [cyl(4.6, 20, (x, y, zf - 1)), cyl(7.8, 30, (x, y, zf + 3.3))]
    # cable exit to the shoulder cap
    tools.append(cyl(13, 20, (0, CH_L[0] - 5, Z2 - 30), (0, 1, 0)))
    for x, z in CAP_L_HOLES_T:
        tools.append(tap_hole("M3", 7, (x, CH_L[0], Z2 + z), (0, 1, 0)))
        screw("M3", 8, "turret", (x, CH_L[0] - 2.4, Z2 + z), (0, 1, 0), insert=False, note="cap")
    for x, z in COVER_R_HOLES_T:
        tools.append(tap_hole("M3", 7, (x, CH_R[1], Z2 + z), (0, -1, 0)))
        screw("M3", 8, "turret", (x, CH_R[1] + 2.4, Z2 + z), (0, -1, 0), insert=False, note="cover")
    # lightening / look: chevrons in the front and rear walls
    for sx in (-60, 45):
        tools.append(hull_xz_slot(sx, 15, zf + 14, zf + 30))
    return cut(t, *tools)


def hull_xz_slot(x0, length, z0, z1):
    """Rounded window through a wall normal to X."""
    w = cq.Workplane("YZ", origin=(x0, 0, 0)).center(-0.25, (z0 + z1) / 2).slot2D(46, z1 - z0).extrude(length)
    return w


CAP_L_HOLES_T = ((-24.5, -6), (24.5, -6), (0, -44))
COVER_R_HOLES_T = ((0, -50), (-24.8, 4), (24.8, 4))

add("turret", "turret", make_turret(), CF, GREEN, infill=0.3, walls=5, supports="bearing lips only (tree)",
    note="prints upright")

for i, ((x, z), loc) in enumerate(zip(g.J2_SHAFTS, j2_locs)):
    beta = math.degrees(math.atan2(-z, x))
    lp = frame((0, Y_G0, Z2), (0, 1, 0), (1, 0, 0))
    gl = lp * cq.Location(V(x, -z, 0))
    p = pinion(20, 14, "pinion_20", f"pin{i + 3}", gl, mesh_phase(47, 20, beta))
    add("pinion_20", f"pin{i + 3}", put(p, gl), NY, GEAR, infill=0.6, walls=6, qty=4 if i == 0 else 0)
    SERVO_LOCS.append((i + 3, "turret", loc))


def cap_shell(circles, y, sign, height, holes, z_off=0.0, wall=2.4, open_=True):
    """Side cap: hollow when open_, else a flat cover. Grows outwards from y."""
    pts = [(x, z + z_off, r) for x, z, r in circles]
    y1 = y + sign * height
    c = bevel(hull_y(pts, min(y, y1), max(y, y1)), 1.6, (">Y" if sign > 0 else "<Y",))
    if open_:
        inner = [(x, z, r - wall) for x, z, r in pts]
        yi = y + sign * (height - wall)
        c = c.cut(hull_y(inner, min(y, yi) - (0.01 if sign > 0 else 0), max(y, yi) + (0.01 if sign < 0 else 0)))
    for x, z in holes:
        z += z_off
        if open_:
            c = c.union(cyl(8.5, height, (x, y, z), (0, sign, 0)).intersect(hull_y(pts, min(y, y1), max(y, y1))))
        c = c.cut(cyl(3.4, 40, (x, y - 20, z), (0, 1, 0)))
        c = c.cut(cyl(6.4, 40, (x, y + sign * 2.4, z), (0, sign, 0)))
    return c


add("shoulder_cap", "turret",
    cap_shell([(0, 0, 29), (0, -42, 9)], CH_L[0], -1, 10, CAP_L_HOLES_T, Z2), CF, BLACK, print_rot=(-90, 0, 0),
    note="covers the cable loop")
add("shoulder_cover", "turret",
    cap_shell([(0, 0, 29), (g.J2_SHAFTS[0][0], g.J2_SHAFTS[0][1], 19), (g.J2_SHAFTS[1][0], g.J2_SHAFTS[1][1], 19)],
              CH_R[1], 1, 4.0, COVER_R_HOLES_T, Z2, open_=False)
    .cut(cyl(37, 1.8, (0, CH_R[1] - 0.01, Z2), (0, 1, 0))), CF, BLACK, print_rot=(-90, 0, 0))

# =============================================================================
# BULL GEARS + STUB AXLES (shared design for J2 and J3)
# =============================================================================
STUB_SCREW_R = 11.0


def make_bull(z, link, r, phase):
    """Bull gear bolted to the root block, centred on the stub axle journal."""
    b = spur(z, Y_G1 - Y_G0).union(cyl(34, 1.5, (0, 0, Y_G1 - Y_G0)))
    b = b.cut(cyl(30.1, 40, (0, 0, -1)))
    for x, y in ring(6, r, phase):
        b = cut(b, cyl(3.4, 40, (x, y, -1)), cyl(5.8, 40, (x, y, 6)))
        loc = GF(Y_G0) * cq.Location(V(x, y, 6))
        screw("M3", 12, link, loc.toTuple()[0], (0, -1, 0), note="bull gear")
    if z > 40:  # lightening pockets
        for x, y in ring(6, 28.0, 0):
            b = b.cut(cyl(8, 40, (x, y, 4)))
    return put(b, GF(Y_G0))


def make_stub(side, link):
    """Hollow axle: journal for the 6806, bolted to the root block from outside."""
    if side == "L":
        y0, seat, end = Y_L, -29.0, CH_L[0] - 0.9
        s = cyl(30 - JRN_FIT, 7.4 + 1.0, (0, y0, 0), (0, -1, 0))
        s = s.union(cyl(33.6, 1.8, (0, -36.4, 0), (0, -1, 0)))
        d = (0, 1, 0)
        head_y = -38.2 + 3.4
        L = 12
    else:
        s = cyl(30 - JRN_FIT, 35.8 - Y_R, (0, Y_R, 0), (0, 1, 0))
        s = s.union(cyl(33.6, 1.8, (0, 35.7, 0), (0, 1, 0)))
        d = (0, -1, 0)
        head_y = Y_R + 14.0
        L = 20
    s = s.cut(cyl(15, 80, (0, -40, 0), (0, 1, 0)))
    for x, z in ring(4, STUB_SCREW_R, 45):
        s = s.cut(cyl(3.4, 80, (x, -40, z), (0, 1, 0)))
        s = s.cut(cyl(6.1, 40, (x, head_y, z), tuple(-c for c in d)))
        screw("M3", L, link, (x, head_y, z), d, note="stub axle")
    return s


# =============================================================================
# UPPER ARM (origin J2, J3 at z = L_UPPER)
# =============================================================================
U = g.L_UPPER
j3_locs = [frame((x, Y_G0, U + z), (0, 1, 0), (0, 0, 1)) for x, z in g.J3_SHAFTS]
UO = (-37.5, 37.0)  # outer faces of the wide section
U_BOSS = ((-47.5, U + 18.5), (-44.0, U - 44.0), (10.0, U - 70.0), (-8.0, 71.0), (10.0, 71.0))


def upper_outline(off=0.0):
    a = hull2d([(0, U, 27 + off), (-50, U + 14.5, 9.5 + off), (-53, U - 36, 9 + off), (-44, U - 46, 7 + off),
                (-24, U - 75, 8 + off), (8, U - 70, 15 + off)])
    b = hull2d([(-24, U - 75, 8 + off), (8, U - 70, 15 + off), (0, 66, 21 + off)])
    return a, b


def root_solid(y0, y1, r, z1, hw):
    return hull_y([(0, 0, r), (0, z1, hw)], y0, y1)


def forearm_sweep(y0, y1, lo=-17, hi=147, back=22.5, front=16.8, far=150):
    def rot(x, s, a):
        a = math.radians(a)
        return (x * math.cos(a) + s * math.sin(a), U - x * math.sin(a) + s * math.cos(a))

    pts = [rot(-back, 0, lo), rot(-back, far, lo)]
    pts += [rot(0, far * 1.3, a) for a in range(-10, 145, 8)]
    pts += [rot(front, far, hi), rot(front, 0, hi)]
    return prism_y(pts, y0, y1).union(cyl(2 * 23.5, y1 - y0, (0, y0, U), (0, 1, 0)))


def make_upper():
    a, b = upper_outline()
    ai, bi = upper_outline(-3.2)
    outer = bevel(prism_y(a, *UO), 2.0).union(bevel(prism_y(b, *UO), 2.0)).union(root_solid(Y_L, Y_R, 24, 80, 20.5))
    inner = prism_y(ai, UO[0] + 4, UO[1] - 4).union(prism_y(bi, UO[0] + 4, UO[1] - 4))
    inner = inner.union(root_solid(Y_L + 5, Y_R - 5, 20.5, 84, 17.2))
    s = outer.cut(inner)
    # clear the turret cheeks around J2 (radius 28) with margin
    ringclear = cyl(2 * 57.5, 30, (0, Y_R + 0.0, 0), (0, 1, 0)).union(cyl(2 * 57.5, 30, (0, Y_L, 0), (0, -1, 0)))
    s = s.cut(ringclear)
    adds, tools = [], []
    # bearing bosses at J3
    adds += [cyl(50, CH_L[1] - UO[0], (0, UO[0], U), (0, 1, 0)), cyl(50, UO[1] - CH_R[0], (0, CH_R[0], U), (0, 1, 0))]
    # root bosses carrying stub axle and bull gear inserts
    adds += [cyl(33, 9.5, (0, Y_L, 0), (0, 1, 0)), cyl(47.5, 9.5, (0, Y_R, 0), (0, -1, 0))]
    for loc in j3_locs:
        adds.append(put(cradle(UO[0] + 3.5 - Y_G0), loc))
        cradle_screws(tools, loc, "upper")
        tools.append(put(box(-20.5, -8, -7, 7, -60, S_REAR_LID - 3.2), loc))
        o = loc.toTuple()[0]
        tools.append(cyl(35, 20, (o[0], CH_R[0] - 3, o[2]), (0, 1, 0)))
    for x, z in U_BOSS:
        yl, yr = (UO[0] + 1, UO[1] - 1) if z > 90 else (Y_L + 1 if z < 60 else UO[0] + 1, Y_R - 1 if z < 60 else UO[1] - 1)
        adds.append(cyl(9.5, yr - yl, (x, yl, z), (0, 1, 0)))
        tools += [cyl(3.4, 60, (x, 0, z), (0, 1, 0)), cyl(6.2, 60, (x, 4.5, z), (0, 1, 0)),
                  insert_hole("M3", 9, (x, 0, z), (0, -1, 0))]
        screw("M3", 10, "upper", (x, 4.5, z), (0, -1, 0), note="shell")
    envelope = outer
    s = union(s, *[x.intersect(envelope) for x in adds])
    s = s.cut(ringclear).union(tube(34, 30.1, 1.3, (0, Y_L + 0.4, 0), (0, -1, 0)))  # bearing shoulder
    s = cut(s, bearing_seat(*CH_L, True, 0, U), bearing_seat(*CH_R, False, 0, U))
    # J3 swing and gear clearance
    tools += [forearm_sweep(-29.05, 28.55), cyl(2 * 31.5, 15.9, (0, 12.4, U), (0, 1, 0))]
    tools += [cyl(35.6, 15.4, (loc.toTuple()[0][0], 12.7, loc.toTuple()[0][2]), (0, 1, 0)) for loc in j3_locs]
    # stub axle + bull gear inserts at the root
    tools.append(cyl(15, 100, (0, -50, 0), (0, 1, 0)))
    for x, z in ring(4, STUB_SCREW_R, 45):
        tools += [insert_hole("M3", 8.5, (x, Y_L, z), (0, 1, 0)), insert_hole("M3", 8.5, (x, Y_R, z), (0, -1, 0))]
    for x, y in ring(6, 21.5, 30):
        tools.append(insert_hole("M3", 8.5, (x, Y_R, -y), (0, -1, 0)))
    # cable exit from the housing to the elbow cap
    tools.append(cyl(12, 12, (3, UO[0] - 1, U - 33), (0, 1, 0)))
    for x, z in CAP_L_HOLES_U:
        tools.append(tap_hole("M3", 6, (x, UO[0], U + z), (0, 1, 0)))
        screw("M3", 8, "upper", (x, UO[0] - 2.4, U + z), (0, 1, 0), insert=False, note="cap")
    for x, z in COVER_R_HOLES_U:
        tools.append(tap_hole("M3", 6, (x, UO[1], U + z), (0, -1, 0)))
        screw("M3", 8, "upper", (x, UO[1] + 2.4, U + z), (0, -1, 0), insert=False, note="cover")
    s = cut(s, *tools)
    L = s.intersect(box(-100, 100, -60, 0, -60, 300))
    R = s.intersect(box(-100, 100, 0, 60, -60, 300))
    return L, R


CAP_L_HOLES_U = ((-17, 16.5), (17, 16.5), (3, -45))
COVER_R_HOLES_U = ((-31, -28), (17.5, 16.5), (-26, 18.5))


def biggest(wp):
    v = sorted(wp.solids().vals(), key=lambda s: -s.Volume())
    lost = sum(s.Volume() for s in v[1:])
    if lost > 1:
        print(f"   dropped slivers: {lost:.0f} mm3 in {len(v) - 1} pieces")
    if lost > 0.05 * v[0].Volume():
        raise ValueError(f"this part falls into {len(v)} pieces, {lost:.0f} mm3 would be lost")
    return cq.Workplane(obj=v[0])


uL, uR = make_upper()
add("upper_left", "upper", biggest(uL), CF, GREEN, print_rot=(90, 0, 0), infill=0.25, supports="under the raised root block (tree)", note="outer face on the plate")
add("upper_right", "upper", biggest(uR), CF, GREEN, print_rot=(-90, 0, 0), infill=0.25, supports="under the raised root block (tree)", note="outer face on the plate")
add("bull_47", "upper", make_bull(47, "upper", 21.5, 30), NY, GEAR, infill=0.5, walls=5, print_rot=(90, 0, 0))
add("stub_left", "upper", make_stub("L", "upper"), CF, BLACK, infill=1.0, qty=2, print_rot=(90, 0, 0))
add("stub_right", "upper", make_stub("R", "upper"), CF, BLACK, infill=1.0, qty=2, print_rot=(-90, 0, 0))
add("elbow_cap", "upper", cap_shell([(0, 0, 26), (3, -40, 9)], UO[0], -1, 10, CAP_L_HOLES_U, U), CF, BLACK, print_rot=(-90, 0, 0))
add("elbow_cover", "upper",
    cap_shell([(0, 0, 26), (g.J3_SHAFTS[0][0], g.J3_SHAFTS[0][1], 19), (g.J3_SHAFTS[1][0], g.J3_SHAFTS[1][1], 19)],
              UO[1], 1, 4.0, COVER_R_HOLES_U, U, open_=False).cut(cyl(37, 1.8, (0, UO[1] - 0.01, U), (0, 1, 0))),
    CF, BLACK, print_rot=(-90, 0, 0))

for i, ((x, z), loc) in enumerate(zip(g.J3_SHAFTS, j3_locs)):
    beta = math.degrees(math.atan2(-z, x))
    gl = frame((0, Y_G0, U), (0, 1, 0), (1, 0, 0)) * cq.Location(V(x, -z, 0))
    p = pinion(20, 14, "pinion_20", f"pin{i + 5}", gl, mesh_phase(38, 20, beta))
    add("pinion_20", f"pin{i + 5}", put(p, gl), NY, GEAR, infill=0.6, walls=6, qty=0)
    SERVO_LOCS.append((i + 5, "upper", loc))

# =============================================================================
# FOREARM (origin J3, wrist centre at z = L_FORE)
# =============================================================================
F = g.L_FORE
S4 = F - 74.0  # J4 horn face
j4_loc = frame((0, 0, S4), (0, 0, 1), (1, 0, 0))
SERVO_LOCS.append((7, "fore", j4_loc))
F_BOSS = ((-14.5, 40.0), (9.5, 34.0), (-27.0, 58.5))


def make_fore():
    body = hull2d([(-1, 46.5, 14.5), (-34.5, 68, 4.5), (-34.5, S4 - 7, 4.5), (9.5, S4 - 7, 4.5), (9.5, 60, 4.5)])
    body_i = hull2d([(-1, 46.5, 11.3), (-34.5, 68, 1.3), (-34.5, S4 + 5, 1.3), (9.5, S4 + 5, 1.3), (9.5, 60, 1.3)])
    env = root_solid(Y_L, Y_R, 21, 30, 15).union(bevel(prism_y(body, -16.2, 16.2), 1.6))
    collar = box(-39.0, 14.0, -19.0, 19.0, S4 - 17.6, S4 - 2.6)
    env = env.union(collar)
    s = env.cut(root_solid(Y_L + 5, Y_R - 5, 17.5, 40, 11.5)).cut(prism_y(body_i, -12.6, 12.6))
    s = s.intersect(box(-60, 60, -40, 40, -40, S4 - 2.6))
    adds, tools = [], []
    adds += [cyl(33, 9.5, (0, Y_L, 0), (0, 1, 0)), cyl(41.5, 9.5, (0, Y_R, 0), (0, -1, 0))]
    # rear stop for the J4 servo lid (tail side only, connector stays free)
    adds.append(box(-36.5, -22.0, -13, 13, S4 + S_REAR_LID - 4.0, S4 + S_REAR_LID))
    adds.append(box(4.5, 11.5, -13, 13, S4 + S_REAR_CASE - 4.0, S4 + S_REAR_CASE))
    for x, z in F_BOSS:
        adds.append(cyl(9.5, 60, (x, -30, z), (0, 1, 0)))
        tools += [cyl(3.4, 60, (x, 0, z), (0, 1, 0)), cyl(6.2, 60, (x, 4.5, z), (0, 1, 0)), insert_hole("M3", 9, (x, 0, z), (0, -1, 0))]
        screw("M3", 10, "fore", (x, 4.5, z), (0, -1, 0), note="shell")
    s = union(s, *[a.intersect(env) for a in adds]).union(tube(34, 30.1, 1.3, (0, Y_L + 0.4, 0), (0, -1, 0)))
    tools.append(put(servo_pocket(0.15, S_REAR_CASE, 20), j4_loc))
    tools.append(cyl(HORN_D + 2, 12, (0, 0, S4 + S_REAR_CASE), (0, 0, -1)))
    tools.append(put(box(-S_TAIL - 0.1, 0, -S_HALF - 0.1, S_HALF + 0.1, S_REAR_LID, 0), j4_loc))
    tools.append(cyl(15, 100, (0, -50, 0), (0, 1, 0)))
    for x, z in ring(4, STUB_SCREW_R, 45):
        tools += [insert_hole("M3", 8.5, (x, Y_L, z), (0, 1, 0)), insert_hole("M3", 8.5, (x, Y_R, z), (0, -1, 0))]
    for x, y in ring(6, 18.2, 0):
        tools.append(insert_hole("M3", 8.5, (x, Y_R, -y), (0, -1, 0)))
    for x, z in NOSE_SCREWS:
        for sy in (-1, 1):
            tools.append(insert_hole("M3", 5.6, (x, sy * 19.0, z), (0, -sy, 0)))
            screw("M3", 6, "fore", (x, sy * 20.0, z), (0, -sy, 0), note="nose")  # 8 mm would touch servo 7
    # cable exit next to the nose (service loop to the wrist)
    tools.append(box(-45, -30, -6, 6, 54, 66))
    s = cut(s, *tools)
    return s.intersect(box(-100, 100, -60, 0, -60, 300)), s.intersect(box(-100, 100, 0, 60, -60, 300))


NOSE_SCREWS = ((-28.0, S4 - 10.0), (3.0, S4 - 10.0))


def make_nose():
    z0 = S4 - 17.4
    sleeve = hull_z([(-37.5, 17.5, 4.5), (-37.5, -17.5, 4.5), (12.5, 17.5, 4.5), (12.5, -17.5, 4.5)], z0, S4 - 1.0)
    barrel = cyl(54, 24.6, (0, 0, S4 - 3.1))
    n = sleeve.union(hull_z([(0, 0, 26.6), (-37.5, 17.5, 4.5), (-37.5, -17.5, 4.5), (12.5, 17.5, 4.5), (12.5, -17.5, 4.5)],
                            S4 - 7, S4 - 0.6)).union(barrel)
    tools = [box(-39.2, 14.2, -19.2, 19.2, z0 - 1, S4 - 2.4), cyl(23, 40, (0, 0, S4 - 5)),
             cyl(33, 40, (0, 0, S4 - 0.6)), cyl(42 + BRG_FIT, 40, (0, 0, S4 + 4.5))]
    for x, z in NOSE_SCREWS:
        for sy in (-1, 1):
            tools += [cyl(3.4, 60, (x, 0, z), (0, sy, 0)), cyl(6.2, 60, (x, sy * 20.0, z), (0, sy, 0))]
    for x, y in ring(4, 24.0, 45):
        tools.append(tap_hole("M3", 9, (x, y, S4 + 21.5), (0, 0, -1)))
        screw("M3", 10, "fore", (x, y, S4 + 24.0), (0, 0, -1), insert=False, note="nose cap")
    return cut(n, *tools)


fL, fR = make_fore()
add("fore_left", "fore", biggest(fL), CF, GREEN, print_rot=(-90, 0, 0), infill=0.25, supports="inner face on the plate, tree under steps")
add("fore_right", "fore", biggest(fR), CF, GREEN, print_rot=(90, 0, 0), infill=0.25, supports="inner face on the plate, tree under steps")
add("fore_nose", "fore", make_nose(), CF, BLACK, print_rot=(180, 0, 0), infill=0.35, walls=5, supports="none")
add("nose_cap", "fore",
    cut(tube(54, 36.5, 2.5, (0, 0, S4 + 21.5)), *[cyl(3.4, 9, (x, y, S4 + 18)) for x, y in ring(4, 24.0, 45)]), CF, BLACK, infill=1.0)
add("nose_spacer", "fore",
    tube(41.8, 38.5, 3, (0, 0, S4 + 11.5)), CF, BLACK, infill=1.0)
add("bull_38", "fore", make_bull(38, "fore", 18.2, 0), NY, GEAR, infill=0.5, walls=5, print_rot=(90, 0, 0))
add("stub_left", "fore", make_stub("L", "fore"), CF, BLACK, infill=1.0, qty=0)
add("stub_right", "fore", make_stub("R", "fore"), CF, BLACK, infill=1.0, qty=0)

# =============================================================================
# YOKE (J4 output, origin wrist centre)
# =============================================================================
Y5_HORN = 18.2  # J5 front horn face
YK_R = (19.4, 24.6)
YK_L = (-31.5, -26.6)  # leaves room for the J5 servo plugs
ZH = S4 - F  # J4 horn face seen from the wrist centre


def make_yoke():
    j = cyl(30 - JRN_FIT, 27.6, (0, 0, ZH)).union(cyl(35, 6.1, (0, 0, ZH + 21.5)))
    zb0, zb1 = ZH + 27.6, ZH + 31.8
    base = hull_z([(0, 0, 25), (0, YK_R[1] - 8, 12), (0, YK_L[0] + 8, 12)], zb0, zb1)
    base = base.intersect(box(-40, 40, YK_L[0], YK_R[1], zb0, zb1))
    y = j.union(base)
    for (a, b) in (YK_R, YK_L):
        y = y.union(prism_y(hull2d([(0, 0, 12.5), (-14, zb0 + 1, 1), (14, zb0 + 1, 1)]), a, b))
    y = y.union(cyl(19, YK_R[0] - Y5_HORN + 0.5, (0, Y5_HORN, 0), (0, 1, 0)))
    y = y.union(cyl(19, -18.35 - YK_L[1] + 0.5, (0, -18.35, 0), (0, -1, 0)))
    tools = [cyl(21, 40, (0, 0, ZH + 3.8)), cyl(7, 20, (0, 0, ZH - 1))]
    for x, yy in ring(4, HORN_BCD / 2, 45):
        tools += [cyl(3.3, 20, (x, yy, ZH - 1))]
        screw("M3", 6, "yoke", (x, yy, ZH + 3.8), (0, 0, -1), insert=False, note="horn")
    tools += [cyl(7, 20, (0, 15, 0), (0, 1, 0)), cyl(7, 30, (0, -15, 0), (0, -1, 0))]
    for x, z in ring(4, HORN_BCD / 2, 45):
        tools += [cyl(3.3, 100, (x, -50, z), (0, 1, 0)), cyl(6.2, 20, (x, Y5_HORN + 3.8, z), (0, 1, 0)),
                  cyl(6.2, 30, (x, -18.2 - 3.8, z), (0, -1, 0))]
        screw("M3", 6, "yoke", (x, Y5_HORN + 3.8, z), (0, -1, 0), insert=False, note="horn")
        screw("M3", 6, "yoke", (x, -18.2 - 3.8, z), (0, 1, 0), insert=False, note="horn")
    # cable notch through the base plate
    tools.append(hull_z([(-20, 5, 3), (-20, -5, 3)], zb0 - 1, zb1 + 1))
    # screwdriver notch: turn J4 to bring it over each nose cap screw
    tools.append(cyl(7, 10, (24, 0, zb0 - 2)))
    return cut(y, *tools)


add("wrist_yoke", "yoke", make_yoke(), CF, BLACK, infill=0.5, walls=5, supports="under the base plate")

# =============================================================================
# WRIST BOX (J5 output, carries the J5 and J6 servos)
# =============================================================================
j5_loc = frame((0, Y5_HORN, 0), (0, 1, 0), (0, 0, 1))
j6_loc = frame((0, 0, g.WRIST_FLANGE), (0, 0, 1), (1, 0, 0))
SERVO_LOCS += [(8, "wrist", j5_loc), (9, "wrist", j6_loc)]
Z6 = g.WRIST_FLANGE + S_REAR_LID  # J6 rear lid plane


def make_wrist():
    c = 0.2
    a = box(-S_HALF - 3.4, S_HALF + 3.4, -18.8, 14.0, -S_TAIL - 3.4, Z6)
    b = box(-S_TAIL - 3.4, S_HEAD + 3.4, -S_HALF - 3.4, S_HALF + 3.4, Z6 - 6.0, Z6 + 15)
    a = a.edges("|Y").fillet(2.5)
    b = b.edges("|Z").fillet(2.5)
    gus = prism_y([(-15.8, -14), (-38.6, Z6 - 6.0), (-15.8, Z6 - 6.0)], -15.8, -12.4).union(
        prism_y([(-15.8, -14), (-38.6, Z6 - 6.0), (-15.8, Z6 - 6.0)], 12.4, 15.8).intersect(box(-60, 0, 0, 14.0, -60, 60)))
    w = union(a, b, gus)
    tools = [box(-S_HALF - c, S_HALF + c, -16.4, 60, -S_TAIL - c, S_HEAD + c)]
    tools.append(put(servo_pocket(c, S_REAR_LID, 20), j6_loc))
    tools.append(box(-60, 60, -20, -18.2, -9.8, 12.4))  # lets the box slide between the yoke bosses
    # J5 rear horn, plugs
    tools.append(cyl(HORN_D + 1.6, 20, (0, -10, 0), (0, -1, 0)))
    tools.append(box(-9.4, 9.4, -30, -10, -21, -7.5))
    # J6 rear horn and plugs; the plug bay opens towards the back of the wrist
    tools.append(cyl(HORN_D + 1.6, 2.6, (0, 0, Z6 + 0.01), (0, 0, -1)))
    tools.append(box(-21.5, -8.0, -9.0, 9.0, Z6 - 9.0, Z6 + 0.01))
    tools.append(box(-30, -15.8, -9.0, 9.0, Z6 - 9.0, Z6 - 1.5))
    for x, y in S_REAR_HOLES:
        z_head = Z6 - M2_PLATE
        tools += [cyl(2.3, 20, (x, y, Z6 - 12)), cyl(4.4, 90, (x, y, z_head), (0, 0, -1))]
        screw("M2", 6, "wrist", (x, y, z_head), (0, 0, 1), insert=False, note="servo")
        p = (j5_loc * cq.Location(V(x, y, 0))).toTuple()[0]
        tools += [cyl(2.3, 20, (p[0], -25, p[2]), (0, 1, 0)), cyl(4.4, 5, (p[0], -17.7, p[2]), (0, -1, 0))]
        screw("M2", 6, "wrist", (p[0], -17.7, p[2]), (0, 1, 0), insert=False, note="servo")
    return cut(w, *tools)


add("wrist_box", "wrist", make_wrist(), CF, GREEN, infill=0.4, walls=5, print_rot=(90, 0, 0), supports="J6 pocket (tree)")

# =============================================================================
# QUICK-CHANGE + GRIPPER (origin J6 horn face)
# =============================================================================


def sector(r0, r1, a0, a1, z0, z1):
    n = 14
    pts = [(r1 * math.cos(math.radians(a0 + (a1 - a0) * i / n)), r1 * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]
    pts += [(r0 * math.cos(math.radians(a1 - (a1 - a0) * i / n)), r0 * math.sin(math.radians(a1 - (a1 - a0) * i / n))) for i in range(n + 1)]
    return prism_z(pts, z0, z1)


def make_plate():
    p = cyl(38, 7)
    for k in range(3):
        a = 120 * k
        p = p.union(sector(17, 22.6, a - 18, a + 18, 4.2, 7))
    for x, y in ring(4, HORN_BCD / 2, 45):
        p = cut(p, cyl(3.3, 20, (x, y, -1)), cyl(6.0, 20, (x, y, 3.8)))
        screw("M3", 6, "tool", (x, y, 3.8), (0, 0, -1), insert=False, note="horn")
    return p.cut(cyl(7, 20, (0, 0, -1))).cut(cyl(3.2, 4, (22.8, 0, 5.6), (-1, 0, 0)))


def socket(top=11.0):
    """Tool side of the QuickLock bayonet: insert, twist 60 deg, one M3 lock screw."""
    s = cyl(56, top - 1.2, (0, 0, 1.2))
    s = cut(s, cyl(38.5, 10, (0, 0, 0)).intersect(cyl(60, 7.25)), cyl(46, 7.25 - 3.95, (0, 0, 3.95)))
    for k in range(3):
        a = 120 * k + 60
        s = s.cut(sector(18, 23, a - 21, a + 21, 0, 5))
    s = s.cut(cyl(2.8, 12, (30, 0, 5.6), (-1, 0, 0)))
    return s


screw("M3", 8, "tool", (28.0, 0, 5.6), (-1, 0, 0), insert=False, note="QuickLock")
add("tool_plate", "tool", make_plate(), CF, COPPER, infill=1.0, print_rot=(180, 0, 0), note="stays on the arm")

ZG_LID = 17.0
ZG = ZG_LID - S_REAR_LID  # gripper horn face = 51.6
grip_loc = frame((0, 0, ZG), (0, 0, 1), (1, 0, 0))
SERVO_LOCS.append((10, "tool", grip_loc))
BED0, BED1 = ZG + S_FRONT_LID + 0.2, ZG + 11.2
CH_X0, CH_X1 = 10.3, 20.7
COV0, COV1 = BED1, BED1 + 3.0
BED_SCREWS = ((6.0, 20.5), (-6.0, 20.5), (6.0, -20.5), (-6.0, -20.5))
COVER_SCREWS = ((0, 34.0), (0, -34.0))


def make_grip_body():
    b = socket(11.0)
    b = b.union(put(cradle(9.0 - ZG, depth=28.0, wall=3.2), grip_loc))
    top = BED0
    tools = []
    for sy in (1, -1):
        b = b.union(box(-10.5, 10.5, *sorted((sy * 12.8, sy * 25.0)), top - 13, top).union(
            prism_y([(-10.5, top - 13), (10.5, top - 13), (10.5, top - 24), (-10.5, top - 24)], *sorted((sy * 12.8, sy * 15.8)))))
    b = b.union(box(-S_TAIL - 3.4, S_HEAD + 3.4, -15.8, 15.8, 38, top).cut(box(-S_TAIL - 0.2, S_HEAD + 0.2, -12.6, 12.6, 30, 80)))
    for x, y in BED_SCREWS:
        tools.append(insert_hole("M3", 8, (x, y, top), (0, 0, -1)))
    # camera bracket holes on the back face
    b = b.union(box(-S_TAIL - 7.5, -S_TAIL - 3.0, -13, 13, 26, 42))
    for y in (-9, 9):
        tools.append(insert_hole("M3", 6.5, (-S_TAIL - 7.5, y, 34), (1, 0, 0)))
        screw("M3", 8, "tool", (-S_TAIL - 11.0, y, 34), (1, 0, 0), note="camera")
    for x, y in S_REAR_HOLES:
        tools += [cyl(2.3, 30, (x, y, 5)), cyl(4.4, 30, (x, y, ZG_LID - M2_PLATE), (0, 0, -1))]
        screw("M2", 6, "tool", (x, y, ZG_LID - M2_PLATE), (0, 0, 1), insert=False, note="servo")
    return cut(b, *tools)


add("gripper_body", "tool", make_grip_body(), CF, GREEN, infill=0.35, walls=4, supports="under the camera pad")


def make_bed():
    b = box(-24, 24, -43, 43, BED0, BED1).edges("|Z").fillet(3)
    tools = [cyl(28.5, 40, (0, 0, BED0 - 1))]
    for s in (1, -1):
        x = sorted((s * CH_X0, s * CH_X1))
        tools.append(box(x[0], x[1], -50, 50, ZG + 0.7, BED1 + 1))
    tools.append(box(-CH_X0 - 1, CH_X0 + 1, -13.0, 13.0, ZG + 0.7, BED1 + 1))
    for x, y in BED_SCREWS:
        tools += [cyl(3.4, 40, (x, y, BED0 - 1)), cyl(6.0, 40, (x, y, BED0 + 3.2))]
        screw("M3", 8, "tool", (x, y, BED0 + 3.2), (0, 0, -1), note="gripper bed")
    for x, y in COVER_SCREWS:
        tools.append(insert_hole("M3", 8, (x, y, BED1), (0, 0, -1)))
        screw("M3", 8, "tool", (x, y, COV0 + 1.2), (0, 0, -1), note="gripper cover")
    # let the cradle front ring pass
    tools.append(box(-26, 26, -12.9, 12.9, BED0 - 0.1, BED0 + 0.1))
    return cut(b, *tools)


add("gripper_bed", "tool", make_bed(), CF, BLACK, infill=0.4)


def make_grip_cover():
    c = box(-24, 24, -43, 43, COV0, COV1).edges("|Z").fillet(3)
    for s in (1, -1):
        x = sorted((s * 12.8, s * 19.4))
        y = sorted((s * 3.5, s * 60))
        c = c.cut(box(x[0], x[1], y[0], y[1], COV0 - 1, COV1 + 1))
    for x, y in COVER_SCREWS:
        c = cut(c, cyl(3.4, 40, (x, y, COV0 - 1)), cyl(6.2, 40, (x, y, COV0 + 1.2)))
    return c.cut(cyl(6, 20, (0, 0, COV0 - 1)))


add("gripper_cover", "tool", make_grip_cover(), CF, GREEN, infill=0.6)

gp = spur(g.GRIP_PINION, 10.2, phase=0).cut(cyl(9.5, 1.2, (0, 0, -0.01))).cut(cyl(5.0, 30, (0, 0, -1)))
for x, y in ring(4, HORN_BCD / 2, 45):
    gp = cut(gp, cyl(3.3, 30, (x, y, -1)), cyl(5.8, 30, (x, y, 3.8)))
    screw("M3", 6, "pin10", (x, y, ZG + 3.8), (0, 0, -1), insert=False, note="horn")
add("pinion_16", "pin10", put(gp, cq.Location(V(0, 0, ZG))), NY, GEAR, infill=1.0, walls=6)

RACK_N = 14
RACK_Y0 = -38.0
P = math.pi * g.MODULE
RACK_X = g.MODULE * g.GRIP_PINION / 2  # pitch line
# with phase 0 a pinion tooth points along +X; the rack needs a gap at y = 0
_k = round((0 - RACK_Y0) / P)
RACK_Y0 = -_k * P  # gap centres of rack() sit at multiples of the pitch
Z_FING = COV1 + 1.5


def make_rack():
    r = rack(RACK_N, 10.0, 8.5).translate((RACK_X, RACK_Y0, ZG + 1.0))
    neck = box(13.3, 18.9, 5.0, 27.0, ZG + 10.0, Z_FING)
    r = r.union(neck)
    for y in (10.0, 22.0):
        r = r.cut(tap_hole("M3", 13, (16.1, y, Z_FING), (0, 0, -1)))
    return r


def make_finger():
    base = box(-9.0, 19.6, 2.6, 27.0, Z_FING, Z_FING + 5.0).edges("|Z").fillet(2)
    tip = g.TCP_FROM_FLANGE + 9.0
    blade = cq.Workplane("XY", origin=(0, 6.1, Z_FING)).rect(18, 7.0).workplane(offset=tip - Z_FING).center(0, -1.6).rect(9, 3.8).loft()
    wedge = cq.Workplane("YZ", origin=(-2.5, 0, 0)).polyline([(8.5, Z_FING + 4.9), (22, Z_FING + 4.9), (8.5, Z_FING + 24)]).close().extrude(5)
    f = union(base, blade, wedge)
    # flat inner face for the pad, with a shallow recess that locates it
    f = f.cut(box(-20, 20, -10, 2.6, 0, 200))
    f = f.cut(box(-20, 20, 2.0, 3.6, PAD_Z0 - 0.15, PAD_Z1 + 0.15).intersect(pad_env(0.15)))
    for y in (10.0, 22.0):
        f = cut(f, cyl(3.4, 40, (16.1, y, Z_FING - 1)), cyl(6.2, 40, (16.1, y, Z_FING + 3.0)))
    return f


PAD_Z0, PAD_Z1 = Z_FING + 8.0, g.TCP_FROM_FLANGE + 9.0


def pad_env(c=0.0):
    w0, w1 = 7.2 + c, 4.4 + c
    return cq.Workplane(obj=cq.Solid.extrudeLinear(
        cq.Face.makeFromWires(cq.Wire.makePolygon([V(-w0, 0, PAD_Z0 - c), V(w0, 0, PAD_Z0 - c), V(w1, 0, PAD_Z1 + c), V(-w1, 0, PAD_Z1 + c)], close=True)),
        V(0, 3.6, 0)))


def make_pad():
    p = pad_env()
    z = PAD_Z0 + 2.0
    while z < PAD_Z1 - 1.5:  # grip ribs
        p = p.cut(box(-20, 20, -1, 0.7, z, z + 0.9))
        z += 2.4
    # vertical V-groove: centres pens, stems and component leads
    p = p.cut(cq.Workplane("XY", origin=(0, 0, PAD_Z0 - 1)).polyline([(-1.6, -0.01), (1.6, -0.01), (0, 1.5)]).close().extrude(60))
    return p


for link, rot in (("jaw_a", 0), ("jaw_b", 180)):
    q = 2 if rot == 0 else 0
    R = cq.Location(V(0, 0, 0), V(0, 0, 1), rot)
    add("rack", link, put(make_rack(), R), NY, GEAR, infill=1.0, qty=q)
    add("finger", link, put(make_finger(), R), CF, BLACK, infill=1.0, qty=q, print_rot=(0, 0, 0))
    add("finger_pad", link, put(make_pad(), R), TP, RUBBER, infill=1.0, qty=q, print_rot=(-90, 0, 0))
    for y in (10.0, 22.0):
        o = (R * cq.Location(V(16.1, y, Z_FING + 3.0))).toTuple()[0]
        screw("M3", 12, link, o, (0, 0, -1), insert=False, note="finger")

# ---- camera: Waveshare OV5693 USB module (18 x 40 mm board, 18 mm cube lens) --------
CAM_TILT = 42.0
CAM_POS = (-58.0, 0.0, 50.0)
cam_loc = cq.Location(V(*CAM_POS), V(0, 1, 0), CAM_TILT)


CAM_HOLES = [(x, y) for x in (-7.2, 7.2) for y in (-18.1, 18.1)]


def make_cam():
    c = union(box(-9, 9, -20, 20, -1.6, 0), box(-9, 9, -9, 9, 0, 13).edges("|Z").fillet(1.0), cyl(14, 6, (0, 0, 13)))
    c = c.union(box(-4.5, 4.5, 13.5, 21.5, -5.8, -1.5))  # cable plug, on the back at one end
    return cut(c, cyl(9, 1.5, (0, 0, 17.8)), *[cyl(2.3, 5, (x, y, -3)) for x, y in CAM_HOLES])


def make_cam_mount():
    shell = box(-11.6, 11.6, -22.6, 22.6, -7.0, 7).cut(box(-9.4, 9.4, -20.4, 20.4, -4.4, 20))  # 2.6 mm of air behind the board
    for x, y in CAM_HOLES:  # the board is screwed down at its corners
        shell = shell.union(box(*sorted((math.copysign(5.4, x), math.copysign(11.6, x))), *sorted((math.copysign(14.5, y), math.copysign(22.6, y))), -7.0, -1.8))
    ends = union(box(-5.4, 5.4, 11, 30, -10, 20), box(-5.4, 5.4, -30, -11, -10, 20))  # the plug drops in and its cable leaves at either end
    shell = shell.cut(ends)
    m = put(biggest(shell), cam_loc)
    foot = box(-S_TAIL - 11.0, -S_TAIL - 7.7, -13, 13, 27, 45)
    m = m.union(foot).union(box(-S_TAIL - 16.0, -S_TAIL - 7.7, -13, -10.5, 38, 45)).union(box(-S_TAIL - 16.0, -S_TAIL - 7.7, 10.5, 13, 38, 45))
    m = m.cut(put(box(-9.4, 9.4, -20.4, 20.4, -1.8, 30), cam_loc)).cut(put(ends, cam_loc))
    for x, y in CAM_HOLES:
        m = m.cut(put(tap_hole("M2", 7, (x, y, -1.8), (0, 0, -1)), cam_loc))
        o, t = (cam_loc * cq.Location(V(x, y, 0))).toTuple()[0], (cam_loc * cq.Location(V(x, y, -1))).toTuple()[0]
        screw("M2", 6, "tool", o, tuple(t[i] - o[i] for i in range(3)), insert=False, note="camera board")
    for y in (-9, 9):
        m = m.cut(cyl(3.4, 60, (-80, y, 34), (1, 0, 0))).cut(cyl(6.4, 60, (-S_TAIL - 11.0, y, 34), (-1, 0, 0)))
    return m


add("camera_mount", "tool", biggest(make_cam_mount()), CF, BLACK, infill=0.5, supports="tree", print_rot=(0, 90, 0))
add("camera", "tool", put(make_cam(), cam_loc), "bought", "metal", printed=False, mass=0.012, qty=1)

# ---- bearings -----------------------------------------------------------------------
for link, kind, loc in (
    ("base", "6810", frame((0, 0, 10), (0, 0, 1), (1, 0, 0))),
    ("base", "6810", frame((0, 0, 34), (0, 0, 1), (1, 0, 0))),
    ("turret", "6806", frame((0, -29, Z2), (0, -1, 0), (1, 0, 0))),
    ("turret", "6806", frame((0, 28.5, Z2), (0, 1, 0), (1, 0, 0))),
    ("upper", "6806", frame((0, -29, U), (0, -1, 0), (1, 0, 0))),
    ("upper", "6806", frame((0, 28.5, U), (0, 1, 0), (1, 0, 0))),
    ("fore", "6806", frame((0, 0, S4 + 4.5), (0, 0, 1), (1, 0, 0))),
    ("fore", "6806", frame((0, 0, S4 + 14.5), (0, 0, 1), (1, 0, 0))),
):
    add(f"bearing_{kind}", link, put(bearing(kind), loc), "bought", "metal", printed=False, mass=BRG[kind][3])
