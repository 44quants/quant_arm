# 2. Specification

![Exploded view](../media/exploded.png)

All performance numbers come from calculation and physics simulation. **No arm has been built yet**, so treat them as design values, not measurements.

| | |
|---|---|
| Joints | 6, plus a parallel gripper |
| Reach | 514 mm from the shoulder axis to the fingertips, about 420 mm useful on the table |
| Weight of the arm | 2.6 kg, of which 1.3 kg stands still in base and turret |
| Payload, all day | 870 g at 30 cm, 490 g at 40 cm, 220 g at 50 cm |
| Payload, briefly | 1500 g at 30 cm, 1040 g at 40 cm, 680 g at 50 cm |
| Position error after self-calibration | 1.9 mm typical, 2.7 mm worst of 95 % (error budget) |
| Finding an object by camera | 0.9 mm typical error (simulated camera, 40 of 40 objects) |
| Speed | 0.7 s for a quarter turn, 8.7 s for a full pick and place |
| Gripper | 0 to 70 mm, up to 40 N, grasps down to a 1 mm board |
| Control loop | 100 Hz |
| Supply | 12 V, 2.5 A mean, 6 A peak. At 60 % speed 3.5 A peak, so a 5 A laboratory supply is enough |
| Noise, heat | servo cases warm by about 6 °C in continuous pick and place |
| Printed plastic | 1.29 kg PETG-CF, 0.20 kg PAHT-CF, 4 g TPU for the arm |
| Bought parts | 10 identical servos, 8 bearings, 176 screws, 1 camera, 1 USB board |

![Payload](img/payload.png)

## Joints

| Joint | Range | Drive | Ratio | Rated / peak torque | Top speed |
|---|---|---|---:|---:|---:|
| J1 base | ±150° | 2 servos on one gear | 1.15 | 2.1 / 6.2 Nm | 235 °/s |
| J2 shoulder | −55° to 90° | 2 servos on one gear | 2.35 | 4.2 / 12.7 Nm | 115 °/s |
| J3 elbow | −15° to 145° | 2 servos on one gear | 1.90 | 3.4 / 10.3 Nm | 142 °/s |
| J4 roll | ±165° | direct | 1 | 1.0 / 2.9 Nm | 270 °/s |
| J5 pitch | −95° to 115° | direct | 1 | 1.0 / 2.9 Nm | 270 °/s |
| J6 twist | ±165° | direct | 1 | 1.0 / 2.9 Nm | 270 °/s |

Lengths: shoulder height 145 mm, upper arm 180 mm, forearm 175 mm, wrist to fingertips 159 mm. The three wrist axes cross in one point, so joint angles for any pose have an exact formula and are found in microseconds.

The single source for all of these numbers is [`qarm/geometry.py`](../qarm/geometry.py). CAD, simulator and controller all read it.

## TwinDrive: how a cheap servo becomes precise

Hobby servos have play. A test of this servo family found 0.87° between the teeth, which is about 8 mm at the fingertips of an arm this long.

Here, two servos turn the same gear in the three large joints and **push against each other a little** (0.5° each way). One always touches the left flank of a tooth, the other the right one, so there is nothing left to rattle. When a heavy load comes, both push the same way and the torque doubles.

![Backlash](img/backlash.png)

Simulated under a load that changes direction: 1.11° of play with one servo, 0.21° with two. At the fingertip that is 10 mm against 1.9 mm.

It also means the arm knows its position the moment it is switched on: every joint range fits into one turn of the servo's own encoder, so there is no homing.

## Strength

![Stress](img/stress.png)

Finite element analysis of the loaded parts, at peak load, material values reduced for layer lines:

| Part | Safety factor |
|---|---:|
| Finger | 2.2 |
| Wrist yoke | 2.1 |
| Turret | 3.9 |
| Upper arm | 4.1 |
| Gears J2 and J3 (tooth root) | 2.1 |
| Gear J1 | 4.1 |

## Files

| Where | What |
|---|---|
| `hardware/stl/` | one STL per part, turned the right way up |
| `hardware/plates/` | 3MF plates for the H3C, one material each |
| `hardware/step/` | STEP for changes in any CAD, plus the whole assembly |
| `hardware/urdf/` | URDF for ROS, Isaac Sim, PyBullet |
| `hardware/cad/` | the CadQuery source that makes all of the above |
