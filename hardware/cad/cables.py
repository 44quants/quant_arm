# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""The servo leads as data: which lead goes where, through which rooms, and at which joint angles it is longest.

Used by check_cables.py (is there room, how long must it be?) and guide.py (the table for the person who builds it).
"""

BOARD = 0  # the servo adapter in the base

# Leads that can be bought or come with the servos [mm]. The supplied one was scaled from the maker's photo: measure yours.
SUPPLIED, SHORT, LONG = 150, 300, 900

# (from, to, inside?, cable, poses to try as {joint: deg}, where it runs)
LEADS = (
    (BOARD, 1, True, SUPPLIED, ({},), "inside the base"),
    (1, 2, True, SUPPLIED, ({},), "inside the base, through the two floor channels"),
    (2, 3, True, SHORT, ({}, {"J1": 150}, {"J1": -150}), "floor channel, up through the hollow hub, into the turret"),
    (3, 4, True, SUPPLIED, ({},), "behind the two shoulder servos"),
    (BOARD, 5, True, LONG, ({}, {"J2": 90}, {"J2": -55}), "rear channel, hub, out through the left cheek, a loop under the cap, in through the hollow axle, up the arm"),
    (5, 6, True, SUPPLIED, ({},), "inside the upper arm"),
    (6, 7, True, LONG, ({}, {"J3": 145}, {"J3": -15}), "out through the left shell, a loop under the elbow cap, in through the hollow axle"),
    (7, 8, False, SHORT, ({}, {"J4": 165, "J5": 115}, {"J4": -165, "J5": -95}), "out at the back of the forearm, loose loop to the wrist"),
    (8, 9, False, SUPPLIED, ({},), "around the corner of the wrist box"),
    (9, 10, False, SHORT, ({}, {"J6": 165}, {"J6": -165}), "loose loop from the wrist to the gripper"),
)
# Points a lead has to pass [mm, arm upright]: through a joint only by its hollow axle, never between cheek and root,
# where it would be pinched. The first version of the check found exactly that wrong way.
VIA = {
    (BOARD, 5): (("turret", (0, -41.3, 115)), ("turret", (0, -41.3, 145)), ("upper", (0, -18, 145))),
    (6, 7): (("upper", (3, -41.3, 292)), ("upper", (0, -41.3, 325)), ("fore", (0, -18, 325))),
}
# extra length for the loop around an axle and for the bend at each plug [mm]
SLACK = {(BOARD, 5): 110, (6, 7): 110}
BEND = 15
