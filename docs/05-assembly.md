# 5. Assembly

32 steps. Plan a weekend, and an evening before it for the preparations below. The same steps are animated in 3-D in [`docs/demo.html`](demo.html) under **Build**, where you can turn the arm and look from any side, and as a film in [`media/assembly.mp4`](../media/assembly.mp4).

You need no experience. Every step ends with a check. **Do the check before you go on:** a loose plug takes a minute to fix now, and an afternoon once the arm is closed.

**Nothing in the arm itself is soldered.** The soldering iron is only a hot tool here, for pressing in the brass inserts.

## Preparation

Order of work: test plates ([printing](04-printing.md)) → print → **A** sort → **B** inserts → **C** number the servos → **D** horns → **E** check the servo leads → **F** check the gears → [power box](12-wiring.md) → the steps below.

### Tools

Hex keys 2.5 mm (one with a long shaft), 3 mm and 5 mm. A small Phillips screwdriver (PH1, magnetic if possible). Soldering iron with the tips for inserts. Tweezers, side cutters, a ruler, masking tape and a pen. A multimeter is worth its 30 PLN.

**Threadlocker** (blue, medium strength) is for screws that go into a metal servo horn: they shake loose without it. A drop on the thread is enough, then let it set for a day before the arm works hard. It cracks some plastics, so wipe off the rest. It is not needed on screws that go into brass inserts.

### A. Sort the small parts

Take a muffin tin or an egg box and label each place.

| Screw | Needed | Where it goes |
|---|---:|---|
| M2×6 | 44 | servo cases (36), adapter board (4), camera (4) |
| M3×6 | 48 | horns, nose of the forearm |
| M3×8 | 30 | covers, bearing clamp, gripper, camera holder, QuickLock |
| M3×10 | 16 | hub, shells, nose cap |
| M3×12 | 24 | gears, left axles, fingers |
| M3×20 | 8 | right axles |
| M4×12 | 6 | turret |

The M2×6 screws are in the bags that come with the servos: pointed or blunt, 6 mm long without the head. Collect them from all ten bags. **Measure before you use them. A screw that is too long presses on the inside of the servo and destroys it.** The same bags hold short M3 screws for the horns.

### B. Press in the brass inserts

An insert is a small brass nut that you melt into the plastic. Practise on the test plate first.

| Printed part | Insert | How many |
|---|---|---:|
| upper_left | M3×6 | 9 |
| upper_right | M3×6 | 10 |
| base_body | M3×5 | 9 |
| fore_left | M3×5 | 9 |
| fore_right | M3×5 | 12 |
| gripper_bed | M3×5 | 2 |
| gripper_body | M3×5 | 6 |
| j1_hub | M3×5 | 4 |
| j1_hub | M4×8 | 6 |

The power box takes 4 more M3×5. The rest of the set is spare.

1. Put the tip for M3 into the iron. Set 240 °C for PETG-CF, and 275 °C for the black gear with the hub, which is PAHT-CF. Give it five minutes.
2. Set the insert on the hole, the end with the smaller diameter down.
3. Hold the iron upright and let its weight do the work. The insert sinks within a few seconds. Do not push.
4. Stop when it stands 0.5 mm proud. Take the iron away, press a flat piece of metal on it for ten seconds. Now it is flush.
5. Turn an M3 screw in by hand. It must go in straight.

The iron is hot enough to burn skin through a glove. Keep it in its stand, and air the room.

### C. Number the servos, one at a time

New servos all have the number 1. Two with the same number on one cable cannot be told apart.

1. Install the software: [step 1 of chapter 6](06-calibration.md#1-software).
2. Take the adapter board. Set **both yellow jumpers to B**. Connect it to the computer with the USB cable.
3. Set the laboratory supply to **12.0 V and 1 A**, output off. Red goes to DC+, black to DC− on the green terminal of the board.
4. Plug **one** servo into the board with its own short lead. Output on.
5. Run `uv run qarm setup-servo 1`. The servo gets its number and its settings and turns to its middle.
6. Write the number on the case with a marker. Output off, next servo: `uv run qarm setup-servo 2`, and so on to 10.

If the supply shows 1 A and the voltage drops, switch off: something is connected the wrong way round. More about the first power-on is in [chapter 12](12-wiring.md).

### D. Put the horns on

A horn is the metal disc with four threaded holes that turns with the servo. Each box has two.

1. The one with teeth in its centre goes on the golden toothed shaft. Push it on straight and fix it with the short M3 screw from the bag, with threadlocker.
2. The angle does not matter. The first calibration measures it.
3. The smooth one belongs on the back of the servo. **Only servo 8 needs it.** Keep the others.

**Left and right** in this guide are as you see them in the pictures: you sit in front of the arm and it points at you. Printed parts follow the same rule, `upper_left` is on your left.

### E. Lay out the servo leads

All servos hang on two leads: **A** runs through servos 1 to 4, **B** through 5 to 10. Each servo has two equal sockets, and it does not matter which one you use.

**Check every bought lead before it touches a servo.** A lead with swapped wires can destroy a servo at once. It takes a minute each:

1. Fold the lead so that both plugs lie side by side, point the same way and show the same face up.
2. Follow the three wires. **The left wire of one plug must be the left wire of the other, the middle one the middle, the right one the right.** The middle one is plus.
3. Lay a lead that came with a servo beside it. The plugs must have the same shape and the same order.
4. With a multimeter, use the setting that beeps: left to left, middle to middle and right to right beep, every other pair stays silent.
5. Measure the length: three leads of at least 22 cm and two of at least 52 cm.

If one lead fails, do not use it, and check the others from the same bag twice.

**Plug first, then lower the servo.** Most sockets face a wall and cannot be reached later. Push each plug in until it clicks and pull on the wires once.

| From | To | Lead | Really needed | Where it runs |
|---|---|---:|---:|---|
| adapter board, lead A | servo 1 | 15 cm | 10 cm | inside the base |
| servo 1 | servo 2 | 15 cm | 14 cm | inside the base, through the two floor channels |
| servo 2 | servo 3 | 30 cm | 20 cm | floor channel, up through the hollow hub, into the turret |
| servo 3 | servo 4 | 15 cm | 11 cm | behind the two shoulder servos |
| adapter board, lead B | servo 5 | 90 cm | 52 cm | rear channel, hub, out through the left cheek, a loop under the cap, in through the hollow axle, up the arm |
| servo 5 | servo 6 | 15 cm | 9 cm | inside the upper arm |
| servo 6 | servo 7 | 90 cm | 36 cm | out through the left shell, a loop under the elbow cap, in through the hollow axle |
| servo 7 | servo 8 | 30 cm | 22 cm | out at the back of the forearm, loose loop to the wrist |
| servo 8 | servo 9 | 15 cm | 9 cm | around the corner of the wrist box |
| servo 9 | servo 10 | 30 cm | 17 cm | loose loop from the wrist to the gripper |

- **15 cm** leads come with the servos. Measure one: if yours is shorter than 14.5 cm, take the spare 90 cm lead for servo 1 to 2 and fold it up in the base.
- **30 cm and 90 cm** leads are one ready-made pack (Waveshare 34322, see the [shopping list](03-shopping-list.md)) with three of each. With it you neither solder nor crimp anything.
- In the ready-made leads all three wires may be black. **The wire in the middle is always plus.** Mark it with red tape at both ends of lead B.

**Power off whenever you plug or unplug something.**

### F. Look after the gears

The black gears are nylon with carbon fibre. By calculation their teeth are strong enough even when a motor is blocked at full power. How fast they wear has not been tested yet.

> **Warning: this is what ruins them**
>
> - **Hard knocks.** Never force the arm by hand while the power is on, and do not let it drop when you switch it off: hold it.
> - **Wrong grease or none.** Carbon fibre is abrasive. Use only **silicone or PTFE grease**. Oil and petroleum grease (Vaseline, car grease) can attack plastic.
> - **Dirt.** Brush off print crumbs and dust before you grease the teeth.
> - **A bad print.** Do not build in a gear with gaps between the layers, blobs or a damaged tooth. Print it again.

1. Turn the two test gears from the test plate against each other. They must run freely, without grinding.
2. Look at every tooth of the real gears and cut off strings and blobs.
3. Print four spare `pinion_20` now (16 g). They are the most heavily loaded gears, and the 500 g spool has enough left for a complete second set.

## How to read the pictures

Left: how the parts go in. Right: how it looks when it is done. New parts are light green. The leads of a step are orange and shine through the plastic, so that you see their way.


## Step 1. Two J1 servos into the base

![Step 1](img/steps/01.jpg)

Leads first: once a servo sits in its place, you cannot reach its sockets. Plug a 15 cm lead into servo 1: this is lead A, let its other end hang. Plug a second 15 cm lead into the other socket of servo 1 and a 30 cm lead into servo 2. Lower servo 1 into its cradle. Pass the free plug of the 15 cm lead through the floor channel, under the round column, to the other side and plug it into servo 2. Lower servo 2 into its cradle. Hold both servos, turn the base over and fix each one with four M2×6 from below. The 30 cm lead from servo 2 goes through the same channel and comes out in the big round hole in the middle.

**Screws:** 8 × M2×6. **Tools:** PH1 screwdriver, tweezers.

**Check:** Both servos sit flat and no wire is squeezed under them. Pull gently on every plug: it must stay in.

## Step 2. Main bearing

![Step 2](img/steps/02.jpg)

Press the first 6810 bearing down to the bottom of the column, drop in the spacer ring, press in the second 6810. Close with the clamp ring and three M3×8.

**Screws:** 3 × M3×8. **Tools:** 2.5 mm hex.

**Check:** Push only on the outer ring of a bearing, never on the inner one. Both inner rings must turn freely.

## Step 3. J1 pinions

![Step 3](img/steps/03.jpg)

Put a 34-tooth pinion on the horn of each servo and fix it with four M3×6 and a small drop of threadlocker on each. First start all four by hand, then tighten crosswise.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, threadlocker.

## Step 4. J1 hub

![Step 4](img/steps/04.jpg)

Grease the teeth. Lower the hub through both bearings until its gear meshes with both pinions. From below, clamp it with the retainer ring and four M3×10. Pull the 30 cm lead up through the hollow hub.

**Screws:** 4 × M3×10. **Tools:** 2.5 mm hex, silicone grease.

**Check:** The hub turns smoothly by hand, feels a little heavy because of the servos, and does not move up and down.

## Step 5. Electronics

![Step 5](img/steps/05.jpg)

Take the four brass feet off the adapter board and set both yellow jumpers to B. Put it on its four posts, sockets towards the rear opening, and screw it down with four M2×6. Connect lead A, lead B and the board to connectors 7 and 8 exactly as described in [power box and wiring](12-wiring.md), with the power off. Stand the plus connector in the holder next to the round socket, the minus connector in the one next to the USB socket. Lead B (90 cm) goes through the rear floor channel and up through the hub. Let 50 cm of it stick out at the top, fold the rest and tie it beside the board. Fix the 12 V cable to its bridge with a zip tie.

**Screws:** 4 × M2×6. **Tools:** PH1 screwdriver, zip ties.

**Check:** First electrical test: switch on, press START and run `uv run qarm doctor --servos 1-2`. Both must answer. Switch off again.

## Step 6. Base cover

![Step 6](img/steps/06.jpg)

Tuck all wires away from the gears and from the hub. Press the soft plug into the round hole underneath, then close the cover with six M3×8.

**Screws:** 6 × M3×8. **Tools:** 2.5 mm hex.

**Check:** Two leads come out of the hub: the one from servo 2, about 17 cm, and 50 cm of lead B. Turn the hub from stop to stop: nothing scratches, no wire is pulled.

## Step 7. Shoulder bearings

![Step 7](img/steps/07.jpg)

Press one 6806 bearing into each cheek of the turret, from the inside.

## Step 8. Turret onto the base

![Step 8](img/steps/08.jpg)

Pull both leads up through the hole in the turret floor and seat the empty turret on the hub, the round hole in its cheek on the left. Fix it with six M4×12, crosswise.

**Screws:** 6 × M4×12. **Tools:** 3 mm hex.

**Check:** Turn the turret by hand through its full range: even resistance everywhere, and no lead is pinched.

## Step 9. Two J2 servos into the turret

![Step 9](img/steps/09.jpg)

Leads first: the sockets will face the left cheek. Plug the lead from the hub into servo 3 and join servos 3 and 4 with a 15 cm lead. Lower both servos between the cheeks and slide them back into their cradles, servo 3 at the front. Four M2×6 each, driven from the outside of the left cheek.

**Screws:** 8 × M2×6. **Tools:** PH1 screwdriver.

**Check:** Run `uv run qarm doctor --servos 1-4` with the power on.

## Step 10. Two J3 servos into the upper arm

![Step 10](img/steps/10.jpg)

Lay the left shell on its outer face, close to the left side of the turret, and press a 6806 into its pocket. Now thread lead B: out through the round hole in the left cheek, in through one of the two short hollow axles (from the end with the wide rim), through the bearing in the cheek, and through the hole in the root of the shell. The axle hangs on the lead for now. Leads first, because the sockets will face the shell: plug lead B into servo 5, join servos 5 and 6 with a 15 cm lead, and plug a 90 cm lead into servo 6. Pass the free end of that one out through the round hole below the elbow bearing. Lower both servos into their cradles and fix each with four M2×6 from the outside.

**Screws:** 8 × M2×6. **Tools:** PH1 screwdriver.

**Check:** Run `uv run qarm doctor --servos 1-6` with the power on.

## Step 11. Right shell with the bull gear

![Step 11](img/steps/11.jpg)

Press the other 6806 into the right shell and bolt the 47-tooth gear to its root with six M3×12.

**Screws:** 6 × M3×12. **Tools:** 2.5 mm hex.

**Check:** The gear sits flush on the shell. These screws go into brass, so no threadlocker near the plastic.

## Step 12. Close the upper arm

![Step 12](img/steps/12.jpg)

Lay lead B flat along the left shell. Of the 90 cm lead let 45 cm stick out of the round hole, fold the rest, tie it and lay it into the empty half below the servos. Nothing may reach over to the right side, where the gears turn. Close the shells and drive five M3×10 through the right side.

**Screws:** 5 × M3×10. **Tools:** 2.5 mm hex with a long shaft, zip tie.

**Check:** No wire between the shells: the gap is even all around before you tighten.

## Step 13. Upper arm onto the shoulder

![Step 13](img/steps/13.jpg)

Lower the root of the arm between the cheeks. Meanwhile pull lead B back through the hollow axle, so that it does not get caught. Push the left axle, which already hangs on the lead, through its bearing from the outside and bolt it on with four M3×12. The right axle is the longer one: four M3×20.

**Screws:** 4 × M3×12, 4 × M3×20. **Tools:** 2.5 mm hex.

**Check:** The arm swings freely and has no side play.

## Step 14. J2 pinions

![Step 14](img/steps/14.jpg)

Hold the arm upright. Slide each 20-tooth pinion through its round opening. Turn it a little until the teeth mesh, then turn the servo by hand until the screw holes line up. Four M3×6 each, with threadlocker. Grease the teeth.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, threadlocker, silicone grease.

## Step 15. Shoulder covers

![Step 15](img/steps/15.jpg)

Lay lead B in one relaxed loop from the round hole to the hollow axle. Push what is too long back through the hole into the turret. Close both sides with three M3×8 each.

**Screws:** 6 × M3×8. **Tools:** 2.5 mm hex.

**Check:** Lean the arm fully both ways: the loop never pulls tight and is never pinched.

## Step 16. J4 servo into the forearm

![Step 16](img/steps/16.jpg)

Thread the lead from the upper arm as at the shoulder: in through the second short hollow axle from the end with the wide rim, through the elbow bearing on the left, and through the hole in the root of the left half. Plug it into servo 7, and a 30 cm lead into the other socket. Lay the servo in, horn pointing out of the end. The new lead leaves through the opening at the back. Close with the right half and three M3×10.

**Screws:** 3 × M3×10. **Tools:** 2.5 mm hex.

**Check:** Run `uv run qarm doctor --servos 1-7` with the power on. From here on the forearm hangs on its lead: support it.

## Step 17. Forearm gear and nose

![Step 17](img/steps/17.jpg)

Bolt the 38-tooth gear to the root with six M3×12. Push the nose over the end and fix it with four M3×6 from the sides. Not longer ones: they would press on the servo.

**Screws:** 6 × M3×12, 4 × M3×6. **Tools:** 2.5 mm hex.

## Step 18. Forearm into the elbow

![Step 18](img/steps/18.jpg)

Lower the root of the forearm between the elbow cheeks and pull the lead back through the hollow axle meanwhile. Bolt on both axles as at the shoulder: four M3×12 on the left, four M3×20 on the right.

**Screws:** 4 × M3×12, 4 × M3×20. **Tools:** 2.5 mm hex.

## Step 19. J3 pinions

![Step 19](img/steps/19.jpg)

Mesh and fix the last two 20-tooth pinions through the elbow openings, as at the shoulder. Four M3×6 each, with threadlocker. Grease the teeth.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, threadlocker, silicone grease.

## Step 20. Elbow covers

![Step 20](img/steps/20.jpg)

Lay the lead in one relaxed loop from the round hole to the hollow axle. Push what is too long back into the upper arm. Close both sides with three M3×8 each.

**Screws:** 6 × M3×8. **Tools:** 2.5 mm hex.

**Check:** Fold the elbow fully and stretch it: the loop never pulls tight.

## Step 21. Wrist yoke with its bearings

![Step 21](img/steps/21.jpg)

Slip the nose cap over the round journal of the yoke. Then press on a 6806, add the thin spacer and press on the second 6806.

**Check:** Here you push on the inner ring, because it sits on the journal.

## Step 22. Yoke into the forearm

![Step 22](img/steps/22.jpg)

Push the yoke with its bearings into the nose. Turn it until the holes line up with the horn of servo 7 and fix it with four M3×6 down the middle, with threadlocker. Then turn the yoke so that its round notch stands over each screw of the nose cap in turn: four M3×10.

**Screws:** 4 × M3×6, 4 × M3×10. **Tools:** 2.5 mm hex with a long shaft, threadlocker.

## Step 23. Wrist box

![Step 23](img/steps/23.jpg)

Leads first: plug a 15 cm and a 30 cm lead into servo 9 and pass both free ends out through the opening at the back of the box. Lower the servo into the top and fix it with four M2×6, driven through the box from below. It has to go in before servo 8.

**Screws:** 4 × M2×6. **Tools:** PH1 screwdriver.

## Step 24. J5 servo

![Step 24](img/steps/24.jpg)

This is the only servo that needs both horns. Slide servo 8 in from the open side and fix it with four M2×6 from the back. Plug the 15 cm lead from servo 9 into one of its sockets.

**Screws:** 4 × M2×6. **Tools:** PH1 screwdriver.

## Step 25. Wrist box into the yoke

![Step 25](img/steps/25.jpg)

Plug the 30 cm lead from the forearm into the free socket of servo 8. Slide the box between the arms of the yoke from the front, a few millimetres low so that the plugs pass, then lift it into line. Fix both horns of servo 8 with four M3×6 on each side, with threadlocker.

**Screws:** 8 × M3×6. **Tools:** 2.5 mm hex, threadlocker.

**Check:** Run `uv run qarm doctor --servos 1-9` with the power on.

## Step 26. Tool plate

![Step 26](img/steps/26.jpg)

Fix the QuickLock plate on the last horn with four M3×6 and threadlocker.

**Screws:** 4 × M3×6. **Tools:** 2.5 mm hex, threadlocker.

## Step 27. Gripper drive

![Step 27](img/steps/27.jpg)

Work next to the arm. Lead first: pass the 30 cm lead from servo 9 in through the opening at the back of the gripper body and plug it into servo 10. Lower the servo into the body and fix it with four M2×6 from below. Add the bed with four M3×8, then the 16-tooth pinion with four M3×6 and threadlocker.

**Screws:** 4 × M2×6, 4 × M3×8, 4 × M3×6. **Tools:** PH1 screwdriver, 2.5 mm hex, threadlocker.

## Step 28. Racks and cover

![Step 28](img/steps/28.jpg)

Grease the racks and lay both into their channels, so that the necks stand opposite each other at the same distance from the centre. Close with the cover and two M3×8.

**Screws:** 2 × M3×8. **Tools:** 2.5 mm hex, silicone grease.

**Check:** Turn the pinion with a finger: both racks move the same distance.

## Step 29. Fingers

![Step 29](img/steps/29.jpg)

Glue the soft pads into the fingers and let them dry. Screw each finger to its rack with two M3×12.

**Screws:** 4 × M3×12. **Tools:** 2.5 mm hex, superglue.

## Step 30. Camera

![Step 30](img/steps/30.jpg)

Plug the USB cable into the camera board. Lower the board into its holder, lens up, and fix the corners with four M2×6, only finger tight. The cable may leave at either end: the software finds out which way round the camera sits.

**Screws:** 4 × M2×6. **Tools:** PH1 screwdriver.

## Step 31. Camera onto the gripper

![Step 31](img/steps/31.jpg)

Fix the holder with two M3×8. The lens looks at the fingertips.

**Screws:** 2 × M3×8. **Tools:** 2.5 mm hex.

## Step 32. Gripper onto the arm

![Step 32](img/steps/32.jpg)

Push the gripper onto the QuickLock plate, twist it 60 degrees until it stops and lock it with one M3×8. The lead between servos 9 and 10 makes a loose loop. Lead the camera cable down the outside of the arm with zip ties: one on the forearm, one on the upper arm, one on the base. Between them leave loops that are still loose when every joint is turned to its end.

**Screws:** 1 × M3×8. **Tools:** 2.5 mm hex, zip ties.

**Check:** Run `uv run qarm doctor` with the power on: ten servos answer. Then go on with chapter 6.

## After the last step

1. **Fix the base to the table.** Four M6 bolts, or both desk clamps. Free-standing, the arm tips over when it reaches out. For a clamp, push an M6×60 screw up from below through the arm of the clamp with its nut in the pocket, put a second nut on the tip and the rubber foot over it. Tighten with a 5 mm hex key.
2. Move every joint **slowly** by hand from stop to stop, with the power off. Listen for scratching and watch the cables.
3. Let the threadlocker set for a day.
4. **After the first week of use, look at the gears** under the shoulder and elbow covers. Black dust, shiny or thin teeth, or new play in a joint mean wear: clean, grease, and replace the small gear if it does not get better. Then look again every 3 months ([care](11-maintenance.md)).

Next: [first start and calibration](06-calibration.md).
