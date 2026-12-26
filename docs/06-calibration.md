# 6. First start and calibration

Plan about an hour. **Until the end of step 4, always keep one hand on the arm and the other on STOP.** Read [safety](07-safety.md) first.

## 1. Software

```bash
git clone <this repository> && cd quant_arm
uv sync                          # Python packages
sudo usermod -aG uucp $USER      # Arch and Omarchy: access to USB serial. Log out and in again
uv run qarm serve                # try the simulation first: open the printed link
```

On Debian and Raspberry Pi OS the group is `dialout`.

## 2. Are all servos there?

```bash
uv run qarm doctor
```

Ten servos must answer, with about 12 V and room temperature. If some are missing, check the cable between the last one that answers and the next: 1-2-3-4 is one chain, 5-6-7-8-9-10 the other.

## 3. Teach the motors which way is which

```bash
uv run qarm calibrate
```

The motors are switched off, so the arm falls if you let go. First bring it to its middle pose:

![Middle pose](img/middle-pose.png)

| Joint | Angle | Looks like |
|---|---:|---|
| J1 base | 0° | arm points straight ahead, away from the cable side |
| J2 shoulder | 17.5° | upper arm leans a little forward |
| J3 elbow | 65° | forearm almost level, a touch upwards |
| J4 roll | 0° | camera on the top side |
| J5 pitch | 10° | hand level, fingers forward |
| J6 twist | 0° | QuickLock screw underneath |

A few degrees off is fine, the camera corrects it later. The program then asks you to move each joint by about 20°. It learns the direction of every motor this way, so nothing can run the wrong way because of a swapped cable or a servo mounted differently.

## 4. First movement

```bash
uv run qarm serve --real
```

Open the link and set **Speed to 20 %**. In the **Move** tab press **Home**, with your hand on STOP. Then move single joints with the sliders. If anything sounds or looks wrong, press STOP and run step 3 again.

## 5. Precise calibration with the camera

```bash
uv run qarm board                      # makes calibration_board.png
```

Print it at 100 % on A4. The squares must measure exactly 36.0 mm. Glue it onto something flat and lay it about 27 cm in front of the arm.

```bash
uv run qarm calibrate-camera --emulate # a rehearsal in the simulator, moves nothing
uv run qarm calibrate-camera
```

The arm looks at the board from 24 poses, works out its own small angle errors and the camera's position, and stores both. In simulation this brought the fingertip error from 11 mm to 0.4 mm:

![Calibration](img/calibration.png)

Then it weighs itself with an empty gripper. It needs that to notice contact and to weigh things.

**Repeat step 5** after you replaced a servo, took the wrist apart or bumped the camera.

## 6. The surroundings

Settings live in `~/.config/quantarm/config.toml`. Everything is optional:

```toml
model = "qwen3.8-256k:27b"
# pump_port = "/dev/ttyACM1"     # plants: ESP32 with firmware/plants
# scale_port = "/dev/ttyACM2"    # bread: ESP32 with firmware/scale
# bakery = true

[cameras]
a1 = 0                           # number of the video device

[[zones]]                        # boxes the arm must never enter, in cm
name = "monitor"
min = [-20, 30, 0]
max = [60, 45, 60]

[plants]
basil = 0                        # word in the object's name = soil sensor 0 to 3
```

To start the arm with the computer: `uv run qarm unit > ~/.config/systemd/user/quantarm.service`, then `systemctl --user enable --now quantarm`. At start it holds its position and does not move.
