# 4. Printing on the Bambu Lab H3C

![Plates](img/plates.png)

`hardware/plates/` has 3MF files with everything already placed and turned. Open one in Bambu Studio, choose filament and settings, slice, print. The files contain shapes only, no slicer settings.

## Print the test plates first

`0-test_petg-cf.3mf` and `0-test_paht-cf.3mf` take little filament and save a lot of it. Bearings, inserts and printers all differ by a few hundredths of a millimetre, and here you find out what yours need:

| Try | It should | If not |
|---|---|---|
| 6806 bearing into the big pocket | go in with firm thumb pressure | `BEARING_FIT` by 0.05: larger if it does not go in |
| the small journal into the bearing | slide in with thumb pressure | `JOURNAL_FIT` by 0.05: larger if it does not go in |
| M3 inserts into the holes 3.8, 3.9, 4.0 and 4.1 | melt in straight, without a collar of plastic, and hold when you pull on a screw | `INSERT_HOLE`: put in the best number. The parts use 3.9 |
| M4 inserts into 5.0, 5.1, 5.2 and 5.3 | the same | the parts use 5.1 |
| an M2 screw from the servo bag into the two small holes | cut its own thread and hold | `SELF_TAP`: 0.1 smaller if it turns freely |
| servo into the pocket | drop in without force, not rattle | XY compensation in the slicer |
| the two test gears on the plate | turn freely without grinding | XY compensation −0.05 on gears |

The numbers for the holes are engraved. All of these values stand together in [`qarm/geometry.py`](../qarm/geometry.py) under "fits". After a change:

```bash
uv run --group cad python hardware/cad/build.py     # all parts, about a minute
uv run --group cad python hardware/cad/plates.py    # the plates
```

## Settings

| Material | Parts | Nozzle | Notes |
|---|---|---|---|
| PETG-CF | structure | 0.4 mm hardened | 0.2 mm layers, dry at 65 °C for 8 h |
| PAHT-CF | gears, racks | 0.4 mm hardened | 0.16 mm layers, dry at 80 °C for 12 h, closed chamber, print slowly. Store gears dry |
| TPU 95A or 96A | finger pads, clamp feet, plug under the base | 0.4 mm | not through the AMS unless it is the "for AMS" type |
| PETG, no fibre | **power box**, trays, scale base, bowl cover | 0.4 mm | carbon fibre conducts, so never use CF for the power box |

The hardened nozzle is not optional for the CF filaments: they grind brass away. The H3C's tool changer keeps one nozzle per material, so you do not need to purge when you change.

Walls and infill decide how strong a part is. In Bambu Studio select a part, open **Objects** and set its own values:

<!-- parts -->
| Plate | Parts | Walls | Infill | Support |
|---|---|---:|---:|---|
| **0-test_paht-cf**<br>11 g | gear_test ×2 | 5 | 50 % | no |
| **0-test_petg-cf**<br>64 g | fit_coupon | 4 | 30 % | no |
|  | gear_test_plate | 4 | 50 % | no |
|  | fit_journal | 4 | 100 % | no |
| **1-arm_paht-cf**<br>203 g | j1_hub, j1_pinion ×2 | 5 | 40 % | no |
|  | bull_47, bull_38 | 5 | 50 % | no |
|  | pinion_20 ×4 | 6 | 60 % | no |
|  | pinion_16 | 6 | 100 % | no |
|  | rack ×2 | 4 | 100 % | no |
| **1-arm_petg-cf_1**<br>476 g | base_body | 4 | 20 % | no |
|  | upper_left | 4 | 25 % | under the raised root block (tree) |
|  | elbow_cover | 4 | 25 % | no |
|  | j1_retainer | 4 | 50 % | no |
| **1-arm_petg-cf_2**<br>217 g | base_cover, shoulder_cover | 4 | 25 % | no |
|  | upper_right | 4 | 25 % | under the raised root block (tree) |
|  | nose_cap | 4 | 100 % | no |
| **1-arm_petg-cf_3**<br>502 g | j1_race_spacer, shoulder_cap, elbow_cap | 4 | 25 % | no |
|  | fore_left, fore_right | 4 | 25 % | inner face on the plate, tree under steps |
|  | turret | 5 | 30 % | bearing lips only (tree) |
|  | gripper_body | 4 | 35 % | under the camera pad |
|  | fore_nose | 5 | 35 % | no |
|  | j1_race_clamp | 4 | 40 % | no |
|  | wrist_box | 5 | 40 % | J6 pocket (tree) |
|  | wrist_yoke | 5 | 50 % | under the base plate |
|  | camera_mount | 4 | 50 % | tree |
|  | nose_spacer, tool_plate | 4 | 100 % | no |
| **1-arm_petg-cf_4**<br>102 g | gripper_bed | 4 | 40 % | no |
|  | gripper_cover | 4 | 60 % | no |
|  | stub_left ×2, stub_right ×2, finger ×2 | 4 | 100 % | no |
| **1-arm_tpu**<br>10 g | base_well_plug | 4 | 30 % | no |
|  | finger_pad ×2 | 4 | 100 % | no |
| **2-extras_petg**<br>429 g | tray | 4 | 20 % | no |
|  | power_box | 4 | 25 % | no |
|  | power_lid | 4 | 40 % | no |
|  | pcb_rest | 4 | 50 % | no |
|  | tool_water | 4 | 60 % | no |
|  | cable_clip ×6 | 4 | 100 % | no |
| **2-extras_petg-cf**<br>164 g | tool_pen | 4 | 50 % | no |
|  | desk_clamp ×2 | 6 | 60 % | no |
|  | tool_blank | 4 | 60 % | no |
| **2-extras_tpu**<br>8 g | clamp_foot ×2 | 4 | 100 % | no |
| **2-lid-without-solder_petg**<br>67 g | power_lid_22 | 4 | 40 % | no |
| **3-bread_petg_1**<br>148 g | bowl_cover | 4 | 30 % | no |
|  | scale_spacer | 4 | 100 % | no |
| **3-bread_petg_2**<br>118 g | scale_base | 4 | 50 % | no |
| **3-bread_petg-cf_1**<br>382 g | jar_grip_water, cup_grip | 3 | 20 % | no |
|  | spoon_stand | 4 | 30 % | no |
|  | spoon_grip | 4 | 40 % | no |
|  | scale_top | 5 | 60 % | no |
|  | cover_knob | 4 | 80 % | no |
| **3-bread_petg-cf_2**<br>46 g | jar_grip_flour | 3 | 20 % | no |
| **3-bread_tpu**<br>2 g | scale_foot ×4 | 4 | 100 % | no |
| **4-two-arms_petg-cf**<br>198 g | duo_rail_a ×2, duo_rail_b ×2 | 5 | 50 % | no |
<!-- /parts -->

"Tree" is the support type to choose. Paint it only where the table says.

Leave the orientation alone. It was chosen so that the load runs along the layers and not across them. The fingers and stub axles depend on it.

## Order

1. Test plates.
2. `1-arm_paht-cf`: the gears take longest to get right. Print four more `pinion_20` as spares (16 g), they carry the highest load.
3. `1-arm_petg-cf_1` to `_4`, `1-arm_tpu`.
4. `2-extras_*`: power box, desk clamps, tools, trays.
5. Later, if you want them: `3-bread_*` and `4-two-arms_*`.

Of the two lids for the power box print **one**: `power_lid` for the small START button, or `power_lid_22` for a 22 mm button that needs no soldering ([power box](12-wiring.md)). The second one has its own file, `2-lid-without-solder_petg`; if you use it, delete `power_lid` from the big plate.

Next: the preparations in [assembly](05-assembly.md), with the brass inserts.
