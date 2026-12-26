"""Assembly order as data: used by the checker, the 3-D guide, the video and the manual.

Every step adds parts along a path of offsets (mm, zero pose, last = seated) and
then drives screws. `sub` names the sub-assembly it belongs to; `join` moves a
finished sub-assembly onto the rest.
"""

from __future__ import annotations

import math

UP, DOWN, LEFT, RIGHT = (0, 0, 90), (0, 0, -90), (0, -90, 0), (0, 90, 0)
_t = math.radians(42)
CAM = (math.sin(_t) * 60, 0, math.cos(_t) * 60)


def S(sub, title, text, parts=(), screws=(), join=None, tools="", check=""):
    return dict(sub=sub, title=title, text=text, parts=[(p, [path] if isinstance(path[0], (int, float)) else list(path)) for p, path in parts],
                screws=list(screws), join=join, tools=tools, check=check)


STEPS = [
    # ---- base --------------------------------------------------------------------------------
    S("base", "Two J1 servos into the base",
      "Lower servos 1 and 2 (already numbered and centred) into the two cradles, cables towards the rear openings. Fix each with four M2x8 screws from below.",
      [("base/base_body", UP), ("base/servo_1+pin1/horns_1", UP), ("base/servo_2+pin2/horns_2", UP)], ["base:servo"], tools="PH1 screwdriver",
      check="Both servos sit flat; the horns still turn by hand."),
    S("base", "Main bearing",
      "Press the first 6810 bearing to the bottom of the column, drop in the spacer ring, press in the second 6810 and close with the clamp ring and three M3x8.",
      [("base/bearing_6810#0", UP), ("base/j1_race_spacer", UP), ("base/bearing_6810#1", UP), ("base/j1_race_clamp", UP)], ["base:J1 race clamp"], tools="2.5 mm hex",
      check="Push only on the outer ring of a bearing. Both inner rings must turn freely."),
    S("base", "J1 pinions", "Seat a 34-tooth pinion on each servo horn and fix it with four M3x6. A drop of blue threadlocker on every horn screw.",
      [("pin1/j1_pinion", UP), ("pin2/j1_pinion", UP)], ["pin1:horn", "pin2:horn"], tools="2.5 mm hex, blue threadlocker"),
    S("base", "J1 hub", "Grease the teeth, lower the hub through both bearings until its gear meshes with both pinions, then clamp it from below with the retainer ring and four M3x10.",
      [("turret/j1_hub", UP), ("turret/j1_retainer", DOWN)], ["turret:J1 retainer"], tools="2.5 mm hex, PTFE or silicone grease",
      check="The hub turns smoothly with no up-and-down play."),
    S("base", "Electronics and cover", "Fix the servo adapter board on its two rails with zip ties and lay the lever connectors beside it. Lead A goes to servo 1, on to servo 2, then up through the hub to servo 3. Lead B goes straight up through the hub to servo 5. See Wiring. Close the cover with six M3x8.",
      [("base/base_cover", UP)], ["base:cover"], tools="2.5 mm hex"),
    # ---- turret ------------------------------------------------------------------------------
    S("turret", "Shoulder bearings", "Press one 6806 bearing into each cheek of the turret from the inside.",
      [("turret/turret", UP), ("turret/bearing_6806#0", [(0, 22, 90), (0, 22, 0)]), ("turret/bearing_6806#1", [(0, -22, 90), (0, -22, 0)])]),
    S("turret", "Two J2 servos into the turret", "Lower servos 3 and 4 between the cheeks and slide them back into their cradles. Four M2x8 each, driven from the outside of the left cheek.",
      [("turret/servo_3+pin3/horns_3", [(0, 15.1, 90), (0, 15.1, 0)]), ("turret/servo_4+pin4/horns_4", [(0, 15.1, 90), (0, 15.1, 0)])], ["turret:servo"], tools="PH1 screwdriver"),
    S("base", "Turret onto the base", "Feed the loom through the turret floor, seat the turret on the hub and fix it with six M4x12 in a star pattern.",
      [], ["turret:turret to hub"], join="turret", tools="3 mm hex", check="Turn the turret by hand through its full range: even resistance everywhere."),
    # ---- upper arm -----------------------------------------------------------------------------
    S("upper", "Two J3 servos into the upper arm", "Lay the left shell on its outer face. Press a 6806 into its pocket, lower servos 5 and 6 into their cradles and fix each with four M2x8 from the outside.",
      [("upper/upper_left", LEFT), ("upper/bearing_6806#0", RIGHT), ("upper/servo_5+pin5/horns_5", RIGHT), ("upper/servo_6+pin6/horns_6", RIGHT)], ["upper:servo"], tools="PH1 screwdriver"),
    S("upper_r", "Right shell with the bull gear", "Press the other 6806 into the right shell and bolt the 47-tooth gear to its root with six M3x12.",
      [("upper/upper_right", RIGHT), ("upper/bearing_6806#1", LEFT), ("upper/bull_47", RIGHT)], ["upper:bull gear"], tools="2.5 mm hex",
      check="The gear sits flush on the shell; wipe threadlocker off the teeth."),
    S("upper", "Close the upper arm", "Lay the loom in the channel between the servos, close the shells and drive five M3x10 through the right side.",
      [], ["upper:shell"], join="upper_r", tools="2.5 mm hex, 50 mm long"),
    S("base", "Upper arm onto the shoulder", "Lower the arm root between the cheeks. Push a stub axle through each bearing from the outside and bolt it on: M3x12 on the left, M3x20 on the right.",
      [("upper/stub_left", LEFT), ("upper/stub_right", RIGHT)], ["upper:stub axle"], join="upper", tools="2.5 mm hex", check="The arm swings freely and has no side play."),
    S("base", "J2 pinions", "Hold the arm upright. Slide each 20-tooth pinion through its round opening, turning it slightly until the teeth mesh and the screw holes line up. Four M3x6 each.",
      [("pin3/pinion_20", RIGHT), ("pin4/pinion_20", RIGHT)], ["pin3:horn", "pin4:horn"], tools="2.5 mm hex, blue threadlocker, grease"),
    S("base", "Shoulder covers", "Loop the cables around the left axle (one relaxed turn), then close both sides with three M3x8 each.",
      [("turret/shoulder_cap", LEFT), ("turret/shoulder_cover", RIGHT)], ["turret:cap", "turret:cover"], tools="2.5 mm hex", check="Lean the arm fully both ways: the cable loop never pulls tight."),
    # ---- forearm ---------------------------------------------------------------------------------
    S("fore", "J4 servo into the forearm", "Lay servo 7 into the left half, horn pointing out of the end, close with the right half and three M3x10.",
      [("fore/fore_left", LEFT), ("fore/servo_7+yoke/horns_7", RIGHT), ("fore/fore_right", RIGHT)], ["fore:shell"], tools="2.5 mm hex"),
    S("fore", "Forearm gear and nose", "Bolt the 38-tooth gear to the root with six M3x12. Push the nose over the end and fix it with four M3x8 from the sides.",
      [("fore/bull_38", RIGHT), ("fore/fore_nose", UP)], ["fore:bull gear", "fore:nose"], tools="2.5 mm hex"),
    S("base", "Forearm into the elbow", "Lower the forearm root between the elbow cheeks and bolt on the two stub axles as you did at the shoulder.",
      [("fore/stub_left", LEFT), ("fore/stub_right", RIGHT)], ["fore:stub axle"], join="fore", tools="2.5 mm hex"),
    S("base", "J3 pinions", "Mesh and fix the last two 20-tooth pinions through the elbow openings, four M3x6 each.",
      [("pin5/pinion_20", RIGHT), ("pin6/pinion_20", RIGHT)], ["pin5:horn", "pin6:horn"], tools="2.5 mm hex, blue threadlocker, grease"),
    S("base", "Elbow covers", "Loop the cables around the left axle, then close both sides with three M3x8 each.",
      [("upper/elbow_cap", LEFT), ("upper/elbow_cover", RIGHT)], ["upper:cap", "upper:cover"], tools="2.5 mm hex", check="Fold the elbow fully: the cable loop never pulls tight."),
    # ---- wrist --------------------------------------------------------------------------------------
    S("yoke", "Wrist yoke with its bearings", "Slip the nose cap over the yoke journal, then a 6806, the thin spacer and the second 6806.",
      [("yoke/wrist_yoke", UP), ("fore/nose_cap", DOWN), ("fore/bearing_6806#1", DOWN), ("fore/nose_spacer", DOWN), ("fore/bearing_6806#0", DOWN)]),
    S("base", "Yoke into the forearm", "Push the yoke with its bearings into the nose. Fix it to servo 7 with four M3x6 down the middle. Then turn the yoke so that its round notch gives access to each nose-cap screw in turn (four M3x10).",
      [], ["yoke:horn:J4", "fore:nose cap"], join="yoke", tools="2.5 mm hex, 50 mm long"),
    S("wrist", "Wrist box", "Lower servo 9 into the top of the box and fix it with four M2x8, driven through the box from below. It has to go in before servo 8.",
      [("wrist/wrist_box", UP), ("wrist/servo_9+tool/horns_9", UP)], ["wrist:servo:J6"], tools="PH1 screwdriver"),
    S("wrist", "J5 servo", "Slide servo 8 in from the open side and fix it with four M2x6 from the back.", [("wrist/servo_8+yoke/horns_8", RIGHT)], ["wrist:servo:J5"], tools="PH1 screwdriver"),
    S("base", "Wrist box into the yoke", "Slide the box between the yoke arms from the front, a few millimetres low so the plugs pass the bosses, lift it into line and fix both horns of servo 8 with four M3x6 on each side.",
      [], ["yoke:horn:J5"], join="wrist", tools="2.5 mm hex, blue threadlocker"),
    S("base", "Tool plate", "Fix the orange QuickLock plate on the last horn with four M3x6.", [("tool/tool_plate", UP)], ["tool:horn"], tools="2.5 mm hex, blue threadlocker"),
    # ---- gripper ---------------------------------------------------------------------------------------
    S("grip", "Gripper drive", "Lower servo 10 into the gripper body (four M2x8 from below), add the bed (four M3x8) and the 16-tooth pinion (four M3x6).",
      [("tool/gripper_body", UP), ("tool/servo_10+pin10/horns_10", UP), ("tool/gripper_bed", UP), ("pin10/pinion_16", UP)], ["tool:servo", "tool:gripper bed", "pin10:horn"], tools="PH1 screwdriver, 2.5 mm hex"),
    S("grip", "Racks and cover", "Lay both racks into their channels so the necks stand opposite each other at the same distance from the centre. Close with the cover and two M3x8.",
      [("jaw_a/rack", UP), ("jaw_b/rack", UP), ("tool/gripper_cover", UP)], ["tool:gripper cover"], tools="2.5 mm hex, grease", check="Turn the pinion with a finger: both racks move the same distance."),
    S("grip", "Fingers", "Glue the soft pads into the fingers, then screw each finger to its rack with two M3x12.",
      [("jaw_a/finger+jaw_a/finger_pad", UP), ("jaw_b/finger+jaw_b/finger_pad", UP)], ["jaw_a:finger", "jaw_b:finger"], tools="2.5 mm hex, flexible CA glue"),
    S("cam", "Camera", "Slide the camera board into its holder.", [("tool/camera_mount", UP), ("tool/camera", CAM)]),
    S("grip", "Camera onto the gripper", "Fix the holder with two M3x8. The lens looks at the fingertips.", [], ["tool:camera"], join="cam", tools="2.5 mm hex"),
    S("base", "Gripper onto the arm", "Push the gripper onto the orange plate, twist it 60 degrees until it stops and lock it with one M3x8. Swapping tools later takes ten seconds.",
      [], ["tool:QuickLock"], join="grip", tools="2.5 mm hex"),
]
JOIN_PATH = {"turret": [UP], "upper_r": [RIGHT], "upper": [(0, 0, 130)], "fore": [(40, 0, 120)], "yoke": [UP], "wrist": [(70, 0, -2.6), (0, 0, -2.6)], "cam": [(-70, 0, 0)], "grip": [UP]}
