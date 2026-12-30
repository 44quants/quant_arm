# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Assembly order as data: used by the checker, the 3-D guide, the video and the manual.

Every step adds parts along a path of offsets (mm, zero pose, last = seated) and
then drives screws. `sub` names the sub-assembly it belongs to; `join` moves a
finished sub-assembly onto the rest. `view` is where to look from (degrees around, degrees up),
`leads` are the servo leads to draw: they are plugged in here or have both ends in place now.
"""

from __future__ import annotations

import math

UP, DOWN, LEFT, RIGHT = (0, 0, 90), (0, 0, -90), (0, -90, 0), (0, 90, 0)
_t = math.radians(42)
CAM = (math.sin(_t) * 60, 0, math.cos(_t) * 60)


def S(sub, title, text, parts=(), screws=(), join=None, tools="", check="", view=(-40, 28), leads=()):
    return dict(sub=sub, title=title, text=text, parts=[(p, [path] if isinstance(path[0], (int, float)) else list(path)) for p, path in parts],
                screws=list(screws), join=join, tools=tools, check=check, view=view, leads=[list(x) for x in leads])


STEPS = [
    # ---- base --------------------------------------------------------------------------------
    S("base", "Two J1 servos into the base",
      "Leads first: once a servo sits in its place, you cannot reach its sockets. Plug a 15 cm lead into servo 1: this is lead A, let its other end hang. Plug a second 15 cm lead into the other socket of servo 1 and a 30 cm lead into servo 2. "
      "Lower servo 1 into its cradle. Pass the free plug of the 15 cm lead through the floor channel, under the round column, to the other side and plug it into servo 2. Lower servo 2 into its cradle. Hold both servos, turn the base over and fix each one with four M2x6 from below. "
      "The 30 cm lead from servo 2 goes through the same channel and comes out in the big round hole in the middle.",
      [("base/base_body", UP), ("base/servo_1+pin1/horns_1", UP), ("base/servo_2+pin2/horns_2", UP)], ["base:servo"], tools="PH1 screwdriver, tweezers",
      check="Both servos sit flat and no wire is squeezed under them. Pull gently on every plug: it must stay in.", view=(-40, 60), leads=[(1, 2)]),
    S("base", "Main bearing",
      "Press the first 6810 bearing down to the bottom of the column, drop in the spacer ring, press in the second 6810. Close with the clamp ring and three M3x8.",
      [("base/bearing_6810#0", UP), ("base/j1_race_spacer", UP), ("base/bearing_6810#1", UP), ("base/j1_race_clamp", UP)], ["base:J1 race clamp"], tools="2.5 mm hex",
      check="Push only on the outer ring of a bearing, never on the inner one. Both inner rings must turn freely.", view=(-40, 55)),
    S("base", "J1 pinions", "Put a 34-tooth pinion on the horn of each servo and fix it with four M3x6 and a small drop of threadlocker on each. First start all four by hand, then tighten crosswise.",
      [("pin1/j1_pinion", UP), ("pin2/j1_pinion", UP)], ["pin1:horn", "pin2:horn"], tools="2.5 mm hex, threadlocker", view=(-40, 55)),
    S("base", "J1 hub", "Grease the teeth. Lower the hub through both bearings until its gear meshes with both pinions. From below, clamp it with the retainer ring and four M3x10. Pull the 30 cm lead up through the hollow hub.",
      [("turret/j1_hub", UP), ("turret/j1_retainer", DOWN)], ["turret:J1 retainer"], tools="2.5 mm hex, silicone grease",
      check="The hub turns smoothly by hand, feels a little heavy because of the servos, and does not move up and down.", view=(-40, 48)),
    S("base", "Electronics", "Take the four brass feet off the adapter board and set both yellow jumpers to B. Put it on its four posts, sockets towards the rear opening, and screw it down with four M2x6. "
      "Connect lead A, lead B and the board to connectors 7 and 8 exactly as described in Power box and wiring (chapter 12), with the power off. Stand the plus connector in the holder next to the round socket, the minus connector in the one next to the USB socket. "
      "Lead B (90 cm) goes through the rear floor channel and up through the hub. Let 50 cm of it stick out at the top, fold the rest and tie it beside the board. Fix the 12 V cable to its bridge with a zip tie.",
      [("base/adapter_board", [(5.8, 0, 90), (5.8, 0, 4), (0, 0, 4)])], ["base:board"], tools="PH1 screwdriver, zip ties",
      check="First electrical test: switch on, press START and run uv run qarm doctor --servos 1-2. Both must answer. Switch off again.", view=(172, 72), leads=[(0, 1)]),
    S("base", "Base cover", "Tuck all wires away from the gears and from the hub. Press the soft plug into the round hole underneath, then close the cover with six M3x8.",
      [("base/base_well_plug", DOWN), ("base/base_cover", UP)], ["base:cover"], tools="2.5 mm hex",
      check="Two leads come out of the hub: the one from servo 2, about 17 cm, and 50 cm of lead B. Turn the hub from stop to stop: nothing scratches, no wire is pulled.", view=(-40, 40)),
    # ---- turret ------------------------------------------------------------------------------
    S("turret", "Shoulder bearings", "Press one 6806 bearing into each cheek of the turret, from the inside.",
      [("turret/turret", UP), ("turret/bearing_6806#0", [(0, 22, 90), (0, 22, 0)]), ("turret/bearing_6806#1", [(0, -22, 90), (0, -22, 0)])], view=(-40, 35)),
    S("base", "Turret onto the base", "Pull both leads up through the hole in the turret floor and seat the empty turret on the hub, the round hole in its cheek on the left. Fix it with six M4x12, crosswise.",
      [], ["turret:turret to hub"], join="turret", tools="3 mm hex", check="Turn the turret by hand through its full range: even resistance everywhere, and no lead is pinched.", view=(-40, 35)),
    S("base", "Two J2 servos into the turret", "Leads first: the sockets will face the left cheek. Plug the lead from the hub into servo 3 and join servos 3 and 4 with a 15 cm lead. Lower both servos between the cheeks and slide them back into their cradles, servo 3 at the front. Four M2x6 each, driven from the outside of the left cheek.",
      [("turret/servo_3+pin3/horns_3", [(0, 15.1, 90), (0, 15.1, 0)]), ("turret/servo_4+pin4/horns_4", [(0, 15.1, 90), (0, 15.1, 0)])], ["turret:servo"], tools="PH1 screwdriver",
      check="Run uv run qarm doctor --servos 1-4 with the power on.", view=(35, 48), leads=[(2, 3), (3, 4)]),
    S("upper", "Two J3 servos into the upper arm", "Lay the left shell on its outer face, close to the left side of the turret, and press a 6806 into its pocket. Now thread lead B: out through the round hole in the left cheek, in through one of the two short hollow axles (from the end with the wide rim), through the bearing in the cheek, and through the hole in the root of the shell. The axle hangs on the lead for now. "
      "Leads first, because the sockets will face the shell: plug lead B into servo 5, join servos 5 and 6 with a 15 cm lead, and plug a 90 cm lead into servo 6. Pass the free end of that one out through the round hole below the elbow bearing. Lower both servos into their cradles and fix each with four M2x6 from the outside.",
      [("upper/upper_left", LEFT), ("upper/bearing_6806#0", RIGHT), ("upper/servo_5+pin5/horns_5", RIGHT), ("upper/servo_6+pin6/horns_6", RIGHT)], ["upper:servo"], tools="PH1 screwdriver", view=(70, 18), leads=[(5, 6)],
      check="Run uv run qarm doctor --servos 1-6 with the power on."),
    S("upper_r", "Right shell with the bull gear", "Press the other 6806 into the right shell and bolt the 47-tooth gear to its root with six M3x12.",
      [("upper/upper_right", RIGHT), ("upper/bearing_6806#1", LEFT), ("upper/bull_47", RIGHT)], ["upper:bull gear"], tools="2.5 mm hex",
      check="The gear sits flush on the shell. These screws go into brass, so no threadlocker near the plastic.", view=(55, 15)),
    S("upper", "Close the upper arm", "Lay lead B flat along the left shell. Of the 90 cm lead let 45 cm stick out of the round hole, fold the rest, tie it and lay it into the empty half below the servos. Nothing may reach over to the right side, where the gears turn. Close the shells and drive five M3x10 through the right side.",
      [], ["upper:shell"], join="upper_r", tools="2.5 mm hex with a long shaft, zip tie",
      check="No wire between the shells: the gap is even all around before you tighten.", view=(50, 15)),
    S("base", "Upper arm onto the shoulder", "Lower the root of the arm between the cheeks. Meanwhile pull lead B back through the hollow axle, so that it does not get caught. Push the left axle, which already hangs on the lead, through its bearing from the outside and bolt it on with four M3x12. The right axle is the longer one: four M3x20.",
      [("upper/stub_left", LEFT), ("upper/stub_right", RIGHT)], ["upper:stub axle"], join="upper", tools="2.5 mm hex", check="The arm swings freely and has no side play.", view=(-48, 14), leads=[(0, 5)]),
    S("base", "J2 pinions", "Hold the arm upright. Slide each 20-tooth pinion through its round opening. Turn it a little until the teeth mesh, then turn the servo by hand until the screw holes line up. Four M3x6 each, with threadlocker. Grease the teeth.",
      [("pin3/pinion_20", RIGHT), ("pin4/pinion_20", RIGHT)], ["pin3:horn", "pin4:horn"], tools="2.5 mm hex, threadlocker, silicone grease", view=(50, 18)),
    S("base", "Shoulder covers", "Lay lead B in one relaxed loop from the round hole to the hollow axle. Push what is too long back through the hole into the turret. Close both sides with three M3x8 each.",
      [("turret/shoulder_cap", LEFT), ("turret/shoulder_cover", RIGHT)], ["turret:cap", "turret:cover"], tools="2.5 mm hex", check="Lean the arm fully both ways: the loop never pulls tight and is never pinched.", view=(-48, 14)),
    # ---- forearm ---------------------------------------------------------------------------------
    S("fore", "J4 servo into the forearm", "Thread the lead from the upper arm as at the shoulder: in through the second short hollow axle from the end with the wide rim, through the elbow bearing on the left, and through the hole in the root of the left half. Plug it into servo 7, and a 30 cm lead into the other socket. Lay the servo in, horn pointing out of the end. "
      "The new lead leaves through the opening at the back. Close with the right half and three M3x10.",
      [("fore/fore_left", LEFT), ("fore/servo_7+yoke/horns_7", RIGHT), ("fore/fore_right", RIGHT)], ["fore:shell"], tools="2.5 mm hex",
      check="Run uv run qarm doctor --servos 1-7 with the power on. From here on the forearm hangs on its lead: support it.", view=(65, 18)),
    S("fore", "Forearm gear and nose", "Bolt the 38-tooth gear to the root with six M3x12. Push the nose over the end and fix it with four M3x6 from the sides. Not longer ones: they would press on the servo.",
      [("fore/bull_38", RIGHT), ("fore/fore_nose", UP)], ["fore:bull gear", "fore:nose"], tools="2.5 mm hex", view=(50, 18)),
    S("base", "Forearm into the elbow", "Lower the root of the forearm between the elbow cheeks and pull the lead back through the hollow axle meanwhile. Bolt on both axles as at the shoulder: four M3x12 on the left, four M3x20 on the right.",
      [("fore/stub_left", LEFT), ("fore/stub_right", RIGHT)], ["fore:stub axle"], join="fore", tools="2.5 mm hex", view=(-48, 14), leads=[(6, 7)]),
    S("base", "J3 pinions", "Mesh and fix the last two 20-tooth pinions through the elbow openings, as at the shoulder. Four M3x6 each, with threadlocker. Grease the teeth.",
      [("pin5/pinion_20", RIGHT), ("pin6/pinion_20", RIGHT)], ["pin5:horn", "pin6:horn"], tools="2.5 mm hex, threadlocker, silicone grease", view=(50, 18)),
    S("base", "Elbow covers", "Lay the lead in one relaxed loop from the round hole to the hollow axle. Push what is too long back into the upper arm. Close both sides with three M3x8 each.",
      [("upper/elbow_cap", LEFT), ("upper/elbow_cover", RIGHT)], ["upper:cap", "upper:cover"], tools="2.5 mm hex", check="Fold the elbow fully and stretch it: the loop never pulls tight.", view=(-48, 14)),
    # ---- wrist --------------------------------------------------------------------------------------
    S("yoke", "Wrist yoke with its bearings", "Slip the nose cap over the round journal of the yoke. Then press on a 6806, add the thin spacer and press on the second 6806.",
      [("yoke/wrist_yoke", UP), ("fore/nose_cap", DOWN), ("fore/bearing_6806#1", DOWN), ("fore/nose_spacer", DOWN), ("fore/bearing_6806#0", DOWN)],
      check="Here you push on the inner ring, because it sits on the journal.", view=(-40, 8)),
    S("base", "Yoke into the forearm", "Push the yoke with its bearings into the nose. Turn it until the holes line up with the horn of servo 7 and fix it with four M3x6 down the middle, with threadlocker. Then turn the yoke so that its round notch stands over each screw of the nose cap in turn: four M3x10.",
      [], ["yoke:horn:J4", "fore:nose cap"], join="yoke", tools="2.5 mm hex with a long shaft, threadlocker", view=(-40, 25)),
    S("wrist", "Wrist box", "Leads first: plug a 15 cm and a 30 cm lead into servo 9 and pass both free ends out through the opening at the back of the box. Lower the servo into the top and fix it with four M2x6, driven through the box from below. It has to go in before servo 8.",
      [("wrist/wrist_box", UP), ("wrist/servo_9+tool/horns_9", UP)], ["wrist:servo:J6"], tools="PH1 screwdriver", view=(-40, 28)),
    S("wrist", "J5 servo", "This is the only servo that needs both horns. Slide servo 8 in from the open side and fix it with four M2x6 from the back. Plug the 15 cm lead from servo 9 into one of its sockets.", [("wrist/servo_8+yoke/horns_8", RIGHT)], ["wrist:servo:J5"], tools="PH1 screwdriver", view=(60, 18)),
    S("base", "Wrist box into the yoke", "Plug the 30 cm lead from the forearm into the free socket of servo 8. Slide the box between the arms of the yoke from the front, a few millimetres low so that the plugs pass, then lift it into line. Fix both horns of servo 8 with four M3x6 on each side, with threadlocker.",
      [], ["yoke:horn:J5"], join="wrist", tools="2.5 mm hex, threadlocker", check="Run uv run qarm doctor --servos 1-9 with the power on.", view=(35, 14), leads=[(7, 8), (8, 9)]),
    S("base", "Tool plate", "Fix the QuickLock plate on the last horn with four M3x6 and threadlocker.", [("tool/tool_plate", UP)], ["tool:horn"], tools="2.5 mm hex, threadlocker", view=(-40, 38)),
    # ---- gripper ---------------------------------------------------------------------------------------
    S("grip", "Gripper drive", "Work next to the arm. Lead first: pass the 30 cm lead from servo 9 in through the opening at the back of the gripper body and plug it into servo 10. Lower the servo into the body and fix it with four M2x6 from below. Add the bed with four M3x8, then the 16-tooth pinion with four M3x6 and threadlocker.",
      [("tool/gripper_body", UP), ("tool/servo_10+pin10/horns_10", UP), ("tool/gripper_bed", UP), ("pin10/pinion_16", UP)], ["tool:servo", "tool:gripper bed", "pin10:horn"], tools="PH1 screwdriver, 2.5 mm hex, threadlocker", view=(-40, 40)),
    S("grip", "Racks and cover", "Grease the racks and lay both into their channels, so that the necks stand opposite each other at the same distance from the centre. Close with the cover and two M3x8.",
      [("jaw_a/rack", UP), ("jaw_b/rack", UP), ("tool/gripper_cover", UP)], ["tool:gripper cover"], tools="2.5 mm hex, silicone grease", check="Turn the pinion with a finger: both racks move the same distance.", view=(-40, 45)),
    S("grip", "Fingers", "Glue the soft pads into the fingers and let them dry. Screw each finger to its rack with two M3x12.",
      [("jaw_a/finger+jaw_a/finger_pad", UP), ("jaw_b/finger+jaw_b/finger_pad", UP)], ["jaw_a:finger", "jaw_b:finger"], tools="2.5 mm hex, superglue", view=(-40, 28)),
    S("cam", "Camera", "Plug the USB cable into the camera board. Lower the board into its holder, lens up, and fix the corners with four M2x6, only finger tight. The cable may leave at either end: the software finds out which way round the camera sits.",
      [("tool/camera_mount", UP), ("tool/camera", CAM)], ["tool:camera board"], tools="PH1 screwdriver", view=(15, 42)),
    S("grip", "Camera onto the gripper", "Fix the holder with two M3x8. The lens looks at the fingertips.", [], ["tool:camera"], join="cam", tools="2.5 mm hex", view=(205, 22)),
    S("base", "Gripper onto the arm", "Push the gripper onto the QuickLock plate, twist it 60 degrees until it stops and lock it with one M3x8. The lead between servos 9 and 10 makes a loose loop. "
      "Lead the camera cable down the outside of the arm with zip ties: one on the forearm, one on the upper arm, one on the base. Between them leave loops that are still loose when every joint is turned to its end.",
      [], ["tool:QuickLock"], join="grip", tools="2.5 mm hex, zip ties", check="Run uv run qarm doctor with the power on: ten servos answer. Then go on with chapter 6.", view=(-130, 20), leads=[(9, 10)]),
]
JOIN_PATH = {"turret": [UP], "upper_r": [RIGHT], "upper": [(0, 0, 130)], "fore": [(40, 0, 120)], "yoke": [UP], "wrist": [(70, 0, -2.6), (0, 0, -2.6)], "cam": [(-70, 0, 0)], "grip": [UP]}
