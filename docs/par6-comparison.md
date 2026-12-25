# QuantArm and PAR6 compared

[PAR6](https://github.com/Source-Robotics/PAR6-Collaborative-Robot-Arm) by Source Robotics is a 3D-printed
six-axis arm for research and physical AI. This page records what we learned from it, read on 2026-12-25.
PAR6 is in beta and much of its manual is still marked "Stub", so a missing number below means *not published
where we looked*, not *bad*. Neither column comes from tests we ran on real hardware.

| | QuantArm | PAR6 |
|---|---|---|
| Joint drive | 9 serial-bus servos, J1–J3 with two motors preloaded against each other | 6 NEMA 17 steppers with closed-loop FOC drives, planetary gearboxes and HTD 3M belts |
| Position after power-up | absolute, no movement needed | encoders are on the motors, so every joint has to home at an endstop (J6: Hall sensor) |
| Main bearings | thin-section ball bearings | 9 tapered roller bearings and a needle bearing: much stiffer and heavier |
| Payload | see `docs/data/proofs.json`: simulated, depends on reach | 0.5 kg besides the gripper |
| Torque control | estimated from servo load; position servos | real torque control at 250 Hz |
| Controller | any Linux PC over USB | separate control box with a Raspberry Pi 5 and real-time Linux |
| Supply | 12 V desktop brick | 24 V |
| Hardware licence | ours to choose | CERN-OHL-S-2.0, strongly reciprocal |
| Language model control | the main purpose: typed skills, planner, checks | Python API with about 100 commands; LeRobot and VLA export |

**In short:** PAR6 is the better *instrument*: stiffer, with true torque control. QuantArm is simpler to build,
needs no homing, and is made to be told what to do in plain words. Copying PAR6's drive train would mean six
gearboxes, six FOC drives and a control box, which does not fit the 3000 PLN budget together with everything else.

## What we took over

Ideas only. PAR6's licence would require us to publish derived hardware under the same terms, so no geometry,
drawing or code was copied.

| PAR6 does | We now do |
|---|---|
| compares joint torque with the torque at rest before the move, and stops on a sustained difference | the same during every ordinary move (`arm.py`, `_watch`) |
| `set_payload()`: the model must know the held mass, or the weight reads as a collision | done automatically: the arm weighs what it picks up |
| freedrive with gravity compensation | `guide`: the arm floats and can be moved by hand |
| safety zones around the robot | `[[zones]]` keep-out boxes in the config, planned around *and* watched live |
| records demonstrations with every frame and joint sample on one clock | `teach` / `replay`, and episode recording in `record.py` |
| known issue KI-9: a loaded joint creeps back and forth, as the drive fights static friction | our integral trim now has a deadband against it (seen in simulation only) |
| documents that a pressed E-stop does not free a trapped person, and that a limp arm falls | stated in our safety page, for our wiring |

## What the comparison found in our own design

Adding contact detection stopped 2 of 100 pick-and-place cycles that had passed until then. They were not
false alarms. The simulated arm had been touching things all along, and nothing had reported it:

1. **The retreat after letting go was never checked**, and could fold the wrist into the turret.
2. **The planner allowed zero clearance.** It now keeps 4 mm around the links and 2 mm around the gripper.
3. **The checked path was not the driven path.** Straight segments were checked, but the controller rounds the
   corners with a spline. The spline itself is now checked.
4. **Bounding boxes of obstacles were stale** in the collision library's first pass, so some obstacles were missed.

One group *was* false alarms: two arms carrying one object push on each other, by up to 12.8 Nm on the shoulder.
Contact limits are four times higher while a load is shared, so detection is much weaker during a two-arm carry.

## What we left out

- **Motor-side encoders and homing**: ours are on the output already.
- **A control box.** The laptop does this job. A Raspberry Pi 5 is an option for a stand-alone unit.
- **Tapered roller bearings**: a good upgrade for a heavier version, too large for these joints.
- **Calibration screws** that pin each joint at a known angle: camera calibration does this without extra parts.
- **An open network API.** PAR6 lists its unauthenticated ports as a known issue. Ours needs a token.
