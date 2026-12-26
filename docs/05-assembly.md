# 5. Assembly

31 steps, about an unhurried weekend. The same steps are animated in 3-D in [`docs/demo.html`](demo.html) under **Build**, and as a film in [`media/assembly.mp4`](../media/assembly.mp4). There you can turn the arm and look from any side.

## Before the first screw

1. **Number the servos, one at a time.** New servos all have the number 1, so two of them on one cable cannot be told apart. For this, plug the still uncut power brick straight into the round socket of the adapter and set its jumper to USB (B). Connect a single servo and run `uv run qarm setup-servo 1`. The servo gets its number and settings and turns to its middle. Write the number on it. Repeat for 2 to 10.
2. **Do not turn the horns afterwards.** The middle position is what makes the joints fit.
3. Melt in all brass inserts and remove all support material.
4. Lay out the screws by length. An M3 screw that is too long can break a servo horn.

Tools: hex keys 2.5 and 3 mm (one with a long shaft), PH1 screwdriver, soldering iron, tweezers.

**Blue threadlocker belongs on metal threads only.** It cracks some plastics, so put a small drop on the screw and wipe off the rest.

## Step 1. Two J1 servos into the base

![Step 1](img/steps/01.jpg)

Lower servos 1 and 2 (already numbered and centred) into the two cradles, cables towards the rear openings. Fix each with four M2x8 screws from below.

**Screws:** 8 × M2×8. **Tools:** PH1 screwdriver.

**Check:** Both servos sit flat; the horns still turn by hand.

## Step 2. Main bearing

![Step 2](img/steps/02.jpg)

Press the first 6810 bearing to the bottom of the column, drop in the spacer ring, press in the second 6810 and close with the clamp ring and three M3x8.

**Screws:** 3 × M3×8. **Tools:** 2.5 mm hex.

**Check:** Push only on the outer ring of a bearing. Both inner rings must turn freely.

## Step 3. J1 pinions

![Step 3](img/steps/03.jpg)

Seat a 34-tooth pinion on each servo horn and fix it with four M3x6. A drop of blue threadlocker on every horn screw.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, blue threadlocker.

## Step 4. J1 hub

![Step 4](img/steps/04.jpg)

Grease the teeth, lower the hub through both bearings until its gear meshes with both pinions, then clamp it from below with the retainer ring and four M3x10.

**Screws:** 4 × M3×10. **Tools:** 2.5 mm hex, PTFE or silicone grease.

**Check:** The hub turns smoothly with no up-and-down play.

## Step 5. Electronics and cover

![Step 5](img/steps/05.jpg)

Fix the servo adapter board on its two rails with zip ties and lay the lever connectors beside it. Lead A goes to servo 1, on to servo 2, then up through the hub to servo 3. Lead B goes straight up through the hub to servo 5. See Wiring. Close the cover with six M3x8.

**Screws:** 6 × M3×8. **Tools:** 2.5 mm hex.

## Step 6. Shoulder bearings

![Step 6](img/steps/06.jpg)

Press one 6806 bearing into each cheek of the turret from the inside.

## Step 7. Two J2 servos into the turret

![Step 7](img/steps/07.jpg)

Lower servos 3 and 4 between the cheeks and slide them back into their cradles. Four M2x8 each, driven from the outside of the left cheek.

**Screws:** 8 × M2×8. **Tools:** PH1 screwdriver.

## Step 8. Turret onto the base

![Step 8](img/steps/08.jpg)

Feed the loom through the turret floor, seat the turret on the hub and fix it with six M4x12 in a star pattern.

**Screws:** 6 × M4×12. **Tools:** 3 mm hex.

**Check:** Turn the turret by hand through its full range: even resistance everywhere.

## Step 9. Two J3 servos into the upper arm

![Step 9](img/steps/09.jpg)

Lay the left shell on its outer face. Press a 6806 into its pocket, lower servos 5 and 6 into their cradles and fix each with four M2x8 from the outside.

**Screws:** 8 × M2×8. **Tools:** PH1 screwdriver.

## Step 10. Right shell with the bull gear

![Step 10](img/steps/10.jpg)

Press the other 6806 into the right shell and bolt the 47-tooth gear to its root with six M3x12.

**Screws:** 6 × M3×12. **Tools:** 2.5 mm hex.

**Check:** The gear sits flush on the shell; wipe threadlocker off the teeth.

## Step 11. Close the upper arm

![Step 11](img/steps/11.jpg)

Lay the loom in the channel between the servos, close the shells and drive five M3x10 through the right side.

**Screws:** 5 × M3×10. **Tools:** 2.5 mm hex, 50 mm long.

## Step 12. Upper arm onto the shoulder

![Step 12](img/steps/12.jpg)

Lower the arm root between the cheeks. Push a stub axle through each bearing from the outside and bolt it on: M3x12 on the left, M3x20 on the right.

**Screws:** 4 × M3×12, 4 × M3×20. **Tools:** 2.5 mm hex.

**Check:** The arm swings freely and has no side play.

## Step 13. J2 pinions

![Step 13](img/steps/13.jpg)

Hold the arm upright. Slide each 20-tooth pinion through its round opening, turning it slightly until the teeth mesh and the screw holes line up. Four M3x6 each.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, blue threadlocker, grease.

## Step 14. Shoulder covers

![Step 14](img/steps/14.jpg)

Loop the cables around the left axle (one relaxed turn), then close both sides with three M3x8 each.

**Screws:** 6 × M3×8. **Tools:** 2.5 mm hex.

**Check:** Lean the arm fully both ways: the cable loop never pulls tight.

## Step 15. J4 servo into the forearm

![Step 15](img/steps/15.jpg)

Lay servo 7 into the left half, horn pointing out of the end, close with the right half and three M3x10.

**Screws:** 3 × M3×10. **Tools:** 2.5 mm hex.

## Step 16. Forearm gear and nose

![Step 16](img/steps/16.jpg)

Bolt the 38-tooth gear to the root with six M3x12. Push the nose over the end and fix it with four M3x8 from the sides.

**Screws:** 6 × M3×12, 4 × M3×8. **Tools:** 2.5 mm hex.

## Step 17. Forearm into the elbow

![Step 17](img/steps/17.jpg)

Lower the forearm root between the elbow cheeks and bolt on the two stub axles as you did at the shoulder.

**Screws:** 4 × M3×12, 4 × M3×20. **Tools:** 2.5 mm hex.

## Step 18. J3 pinions

![Step 18](img/steps/18.jpg)

Mesh and fix the last two 20-tooth pinions through the elbow openings, four M3x6 each.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, blue threadlocker, grease.

## Step 19. Elbow covers

![Step 19](img/steps/19.jpg)

Loop the cables around the left axle, then close both sides with three M3x8 each.

**Screws:** 6 × M3×8. **Tools:** 2.5 mm hex.

**Check:** Fold the elbow fully: the cable loop never pulls tight.

## Step 20. Wrist yoke with its bearings

![Step 20](img/steps/20.jpg)

Slip the nose cap over the yoke journal, then a 6806, the thin spacer and the second 6806.

## Step 21. Yoke into the forearm

![Step 21](img/steps/21.jpg)

Push the yoke with its bearings into the nose. Fix it to servo 7 with four M3x6 down the middle. Then turn the yoke so that its round notch gives access to each nose-cap screw in turn (four M3x10).

**Screws:** 4 × M3×6, 4 × M3×10. **Tools:** 2.5 mm hex, 50 mm long.

## Step 22. Wrist box

![Step 22](img/steps/22.jpg)

Lower servo 9 into the top of the box and fix it with four M2x8, driven through the box from below. It has to go in before servo 8.

**Screws:** 4 × M2×8. **Tools:** PH1 screwdriver.

## Step 23. J5 servo

![Step 23](img/steps/23.jpg)

Slide servo 8 in from the open side and fix it with four M2x6 from the back.

**Screws:** 4 × M2×6. **Tools:** PH1 screwdriver.

## Step 24. Wrist box into the yoke

![Step 24](img/steps/24.jpg)

Slide the box between the yoke arms from the front, a few millimetres low so the plugs pass the bosses, lift it into line and fix both horns of servo 8 with four M3x6 on each side.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, blue threadlocker.

## Step 25. Tool plate

![Step 25](img/steps/25.jpg)

Fix the orange QuickLock plate on the last horn with four M3x6.

**Screws:** 4 × M3×6. **Tools:** 2.5 mm hex, blue threadlocker.

## Step 26. Gripper drive

![Step 26](img/steps/26.jpg)

Lower servo 10 into the gripper body (four M2x8 from below), add the bed (four M3x8) and the 16-tooth pinion (four M3x6).

**Screws:** 4 × M2×8, 4 × M3×8, 4 × M3×6. **Tools:** PH1 screwdriver, 2.5 mm hex.

## Step 27. Racks and cover

![Step 27](img/steps/27.jpg)

Lay both racks into their channels so the necks stand opposite each other at the same distance from the centre. Close with the cover and two M3x8.

**Screws:** 2 × M3×8. **Tools:** 2.5 mm hex, grease.

**Check:** Turn the pinion with a finger: both racks move the same distance.

## Step 28. Fingers

![Step 28](img/steps/28.jpg)

Glue the soft pads into the fingers, then screw each finger to its rack with two M3x12.

**Screws:** 4 × M3×12. **Tools:** 2.5 mm hex, flexible CA glue.

## Step 29. Camera

![Step 29](img/steps/29.jpg)

Slide the camera board into its holder.

## Step 30. Camera onto the gripper

![Step 30](img/steps/30.jpg)

Fix the holder with two M3x8. The lens looks at the fingertips.

**Screws:** 2 × M3×8. **Tools:** 2.5 mm hex.

## Step 31. Gripper onto the arm

![Step 31](img/steps/31.jpg)

Push the gripper onto the orange plate, twist it 60 degrees until it stops and lock it with one M3x8. Swapping tools later takes ten seconds.

**Screws:** 1 × M3×8. **Tools:** 2.5 mm hex.

## Wiring

![Wiring](wiring.svg)

1. Fit fuse holder, relay, STOP and START into the printed power box. STOP goes through the lid, START into the side. Leave the relay on the narrow side next to the cable entry. The box must be plain PETG: carbon fibre conducts.
2. Cut the plug off the power brick, push the cable through the 8 mm hole and tie a knot or a zip tie on the inside, so that nobody can pull it out. **Measure with a multimeter which wire is plus**, with the brick unplugged while you work on the wires.
3. Plus goes through the fuse and the relay contact to one lever connector. Minus goes to a second one directly. Use 1.5 mm² wire up to this point.
4. The adapter gets its power from these two connectors through the DC plug.
5. Take two servo leads, plug each into one of the two servo ports of the adapter, and cut the **red and the black** wire of each, 5 cm from the adapter. Leave the third wire, the signal, whole. The servo side of red goes to the plus connector, the servo side of black to the minus connector. Insulate the two short ends at the adapter. These are lead A and lead B. The adapter now only carries the signal and never the current of the arm.
6. From servo 1 and from servo 5 on, plug servo into servo with whole three-wire leads. Set the jumper on the adapter to USB (B).
7. **Before you connect any servo:** press START and measure 12 V at the end of both chains, with the correct polarity. Press STOP: it must drop to 0 V and stay there after the button is released, until you press START.

Bolt the base down or use both desk clamps before the arm moves for the first time. Free-standing, it can tip over when it reaches out.

Next: [first start and calibration](06-calibration.md).
