# 11. Care and troubleshooting

## Care

| When | What |
|---|---|
| Every week of use | wipe it, look for loose screws and rubbing cables |
| Every month | `uv run qarm doctor`; press STOP once and check that the power really goes off; listen for grinding |
| Every 6 months, and after a repair | `uv run qarm accept` and compare with the last report |
| Every 3 months | a little PTFE or silicone grease on the big gears. No oil and no petroleum grease on plastic |
| After any repair | precise calibration ([step 5](06-calibration.md#5-precise-calibration-with-the-camera)) |

Parts that wear: finger pads, gears (keep a spare set of pinions, 16 g each four), servo gears. Keep one spare servo in the drawer. Any servo can replace any other: number it with `qarm setup-servo`, then calibrate again.

## Something is wrong

| You see | Likely reason | Do |
|---|---|---|
| Light on, no servo answers | adapter jumper not on USB, STOP pressed | jumper to B, press START |
| Some servos missing in `doctor` | a plug in the chain | check the lead before the first missing one |
| "expected exactly one servo" | more than one connected while numbering | connect only the new one |
| "J2 is blocked" with nothing in the way | too heavy, or the two motors of a joint fight each other | lift less. If it happens without load, calibrate again (step 3) |
| "touched something" in empty space | the arm does not know its own weight, or a cable pulls | calibration step 5; make the cable loop longer |
| "supply voltage dropped" | power supply too weak, thin or long wires | 10 A supply, 1.5 mm² wires |
| "servo … overheated" | too much weight held far out for too long | pause, hold things closer |
| Trembles while holding still | loose horn screws, dry gears | tighten with threadlocker, grease |
| Grabs beside things | camera bumped, light too dim | calibration step 5, more light |
| Drops smooth things | worn or dusty pads | wash the pads, or new ones |
| Weights are off by 50 g and more | friction in the gears | `weigh` moves the arm slowly up and down to cancel it; keep the arm warm, and use the kitchen scale for exact weights |
| Model answers slowly | it does not fit into graphics memory | `ollama ps` must say 100 % GPU; otherwise use a smaller model |
| "not signed in" in the browser | old link | `uv run qarm token` |

## Settings of the servos

`qarm setup-servo` writes them, `qarm doctor` checks them. You never need to set them by hand. If a servo stops with a blinking light, its own protection tripped: turn the power off, wait ten seconds, turn it on.
