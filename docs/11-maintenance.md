# 11. Care and troubleshooting

## Care

| When | What |
|---|---|
| Every week of use | wipe it, look for loose screws and rubbing cables |
| Every month | `uv run qarm doctor`; press STOP once and check that the power really goes off; listen for grinding |
| Every 6 months, and after a repair | `uv run qarm accept` and compare with the last report |
| After the first week, then every 3 months | open the shoulder and elbow covers and look at the gears: black dust, shiny or thin teeth and new play mean wear. Wipe off the dust, then a little PTFE or silicone grease. No oil and no petroleum grease on plastic |
| After any repair | precise calibration ([step 5](06-calibration.md#5-precise-calibration-with-the-camera)) |

Parts that wear: finger pads, gears (keep a spare set of pinions, 16 g each four), servo gears. Keep one spare servo in the drawer. Any servo can replace any other: number it with `qarm setup-servo`, then calibrate again.

## Something is wrong

| You see | Likely reason | Do |
|---|---|---|
| No servo answers | STOP pressed, adapter jumpers not on USB, supply off | press START, both jumpers to B, 12 V on the supply |
| Some servos missing in `doctor` | a plug in the chain | check the lead that `doctor` names |
| "expected exactly one servo" | more than one connected while numbering | connect only the new one |
| "J2 is blocked" with nothing in the way | too heavy, or the two motors of a joint fight each other | lift less. If it happens without load, calibrate again (step 3) |
| "touched something" in empty space | the arm does not know its own weight, or a cable pulls | calibration step 5; make the cable loop longer |
| "supply voltage dropped" | power supply too weak, thin or long wires | `max_speed = 0.6` in the settings or a 10 A supply; 1.5 mm² wires |
| Everything goes off during a movement | the laboratory supply cuts out (OCP) | switch OCP off, limit to 5 A, press START |
| START does nothing, or the arm goes off when you let go | wiring of the power box | the table in [chapter 12](12-wiring.md#test-the-box-without-the-arm) |
| Calibration says "the fit is poor" | board not flat or not printed at 100 %, camera loose | print again, tighten the four camera screws |
| "servo … overheated" | too much weight held far out for too long | pause, hold things closer |
| Trembles while holding still | loose horn screws, dry gears | tighten with threadlocker, grease |
| Grabs beside things | camera bumped, light too dim | calibration step 5, more light |
| Drops smooth things | worn or dusty pads | wash the pads, or new ones |
| Weights are off by 50 g and more | friction in the gears | `weigh` moves the arm slowly up and down to cancel it; keep the arm warm, and use the kitchen scale for exact weights |
| Model answers slowly | it does not fit into graphics memory | `ollama ps` must say 100 % GPU; otherwise use a smaller model |
| "not signed in" in the browser | old link | `uv run qarm token` |

## Settings of the servos

`qarm setup-servo` writes them, `qarm doctor` checks them. You never need to set them by hand. If a servo stops with a blinking light, its own protection tripped: turn the power off, wait ten seconds, turn it on.
