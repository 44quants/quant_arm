# 4. Printing on the Bambu Lab H3C

![Plates](img/plates.png)

`hardware/plates/` has 3MF files with everything already placed and turned. Open one in Bambu Studio, choose filament and settings, slice, print. The files contain shapes only, no slicer settings.

## Print the test plates first

`0-test_petg-cf.3mf` and `0-test_paht-cf.3mf` take little filament and save a lot of it. Check on them:

| Try | It should | If not |
|---|---|---|
| 6806 bearing into the big pocket | go in with firm thumb pressure | change `BRG_FIT` in `hardware/cad/parts.py` by 0.05 |
| the small journal into the bearing | slide in with thumb pressure | change `JRN_FIT` |
| M3 insert into the three holes (4.0, 4.1, 4.2) | melt in straight, without a collar of plastic | the arm uses 4.1. Set your best one in `HEAD` in `hardware/cad/lib.py` |
| servo into the pocket | drop in without force, not rattle | XY compensation in the slicer |
| the two test gears on the plate | turn freely without grinding | XY compensation −0.05 on gears |

After a change run `uv run --group cad python hardware/cad/build.py`, then `plates.py`.

## Settings

| Material | Parts | Nozzle | Notes |
|---|---|---|---|
| PETG-CF | structure | 0.4 mm hardened | 0.2 mm layers, dry at 65 °C for 8 h |
| PAHT-CF | gears, racks | 0.4 mm hardened | 0.16 mm layers, dry at 80 °C for 12 h, closed chamber, print slowly. Store gears dry |
| TPU 95A or 96A | finger pads, feet | 0.4 mm | not through the AMS unless it is the "for AMS" type |
| PETG, no fibre | **power box**, trays, scale base, bowl cover | 0.4 mm | carbon fibre conducts, so never use CF for the power box |

The hardened nozzle is not optional for the CF filaments: they grind brass away. The H3C's tool changer keeps one nozzle per material, so you do not need to purge when you change.

Walls and infill decide how strong a part is. In Bambu Studio, select the part and set:

| Part | Walls | Infill | Support |
|---|---:|---:|---|
| base_body, base_cover, covers and caps | 4 | 20 to 25 % gyroid | no |
| turret | 5 | 30 % | tree, only under the bearing lips |
| upper_left, upper_right | 4 | 25 % | tree under the raised root block |
| fore_left, fore_right | 4 | 25 % | tree under steps |
| fore_nose | 5 | 35 % | no |
| wrist_yoke | 5 | 50 % | under the base plate |
| wrist_box | 5 | 40 % | tree in the J6 pocket |
| gripper_body, gripper_bed, camera_mount | 4 | 40 to 50 % | under the camera pad |
| stubs, tool_plate, fingers, nose cap and spacer | 4 | **100 %** | no |
| bull_47, bull_38 | 5 | 50 % | no |
| pinions | 6 | 60 % (16-tooth: 100 %) | no |
| racks | 4 | 100 % | no |
| desk_clamp | 6 | 60 % | no |
| jar and cup grips | 3 | 20 % | no. Light on purpose: every gram counts in the wrist |

Leave the orientation alone. It was chosen so that the load runs along the layers and not across them. The fingers and stub axles depend on it.

## Order

1. Test plates.
2. `1-arm_paht-cf`: the gears take longest to get right.
3. `1-arm_petg-cf_1` to `_4`, `1-arm_tpu`.
4. `2-extras_*`: power box, desk clamps, tools, trays.
5. Later, if you want them: `3-bread_*` and `4-two-arms_*`.

Melt the brass inserts in with a soldering iron at about 240 °C for PETG-CF. Go slowly, stop flush with the surface, and press a flat piece of metal on it while it cools.
