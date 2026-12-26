# 10. Bread

![Bread](../media/bread.png)

Film: [`media/film_bread.mp4`](../media/film_bread.mp4). Interactive: [`docs/demo.html`](demo.html), clip **Bake bread**.

The arm makes an overnight no-knead dough: a wet dough that only needs mixing, because 12 hours of time do the work of kneading. That suits a small arm well. **Kneading by force is beyond it.**

## Who does what

| When | Arm | You |
|---|---|---|
| Evening, 5 min | | fill flour jar, water jug and the little cup with salt and yeast |
| Evening, about 9 min | weighs, pours and stirs, covers the bowl | |
| 30 min later | says it is time, stirs once more **when you say "next"** | say "next" |
| Overnight, about 12 h | keeps the time, adjusted to the room temperature | sleep |
| Morning | tells you when | shape the loaf |
| 40 min later | tells you when | hot pot out, dough in, lid on, 230 °C |
| 30 min later | tells you when | lid off, 220 °C |
| 15 min later | tells you when | bread out. Done at 93 to 96 °C inside |

**The arm stays away from the oven.** Its parts soften at 65 to 70 °C, and a hot pot of 5 kg is far beyond its strength. It also never starts moving because a timer ran out: you might be leaning over the bowl.

One arm is enough.

## Recipe

For **400 g of flour**: 280 g water, 8 g salt, 1.2 g dry yeast. You choose 250 to 450 g of flour, the arm works out the water. More does not work: a fuller flour jar is too heavy for its wrist.

**Always fill the jars to the same mark: about 550 g of flour and 470 g of water**, whatever the recipe. The arm takes what it needs. When a jar is nearly empty, the rest slides out all at once and is hard to dose. That is why 400 g loaves come out more exact than 450 g ones.

Common no-knead recipes use 70 to 80 % water. I chose 70 % as a start. Wetter dough is easier to stir and harder to shape.

## Build the station

Print `3-bread_*.3mf`. Buy the load cell, HX711 and a XIAO ESP32-S3 ([list](03-shopping-list.md#options)), and:

| Thing | Size | Why |
|---|---|---|
| Steel bowl | Ø 20 cm, 9 cm high | sits between the four pins of the scale |
| **Light plastic** jar for flour | Ø about 105 mm, 17 cm high, **under 150 g** | a glass jar would overload the wrist |
| Light plastic jug or cup for water | Ø about 87 mm, 13 cm high | |
| Small steel cup | Ø about 54 mm | salt and yeast |
| Wooden or steel spoon | 25 cm, handle 8 to 11 mm | cut it so that the end is 20 cm below the top of the grip |

Your jars will have other diameters. Measure them, change `JARS` and `CUP` in `hardware/cad/kitchen.py`, and run `build.py` again.

**The grips have grooves for the fingers.** Without them, a spoon held by friction alone swivels as soon as dough pushes on it. The grooves point 12° down because the wrist has more room to move that way.

**The scale:** bolt one end of the load cell to the base and the other end, with the spacer, to the top plate. The arrow on the cell points down. Set the four M4 screws so that there is 1 mm of air below the top plate; they protect the cell when someone leans on it. HX711: DT to D4, SCK to D5, VCC to 3V3.

Flash `firmware/scale` with the Arduino IDE (board "XIAO_ESP32S3"). Then calibrate with something you have weighed on your kitchen scale, 500 to 2000 g, for example a full juice carton:

```bash
uv run qarm scale calibrate --port /dev/ttyACM2
uv run qarm scale                                 # shows the weight, once scale_port is set
```

In `~/.config/quantarm/config.toml`, above the first `[section]`:

```toml
scale_port = "/dev/ttyACM2"
bakery = true
```

## Show the arm where things are

Put everything down as in the picture. For each tool, say "let me move you", guide the open fingers around its grip, and say "learn this as flour" (then water, salt_yeast, spoon, lid). The arm remembers the places. Mark them with tape, because it does not look for the jars: within about 6 mm is fine.

## Before you trust it: the spoon test

How hard is *your* dough to stir? I found no measurements, so the simulation assumes 5 N on the spoon. Test it once:

1. Mix a dough by hand, tie a string to the spoon at the height of the dough and pull it through with a luggage or kitchen scale, at about 10 cm/s.
2. **Below 700 g of pull:** fine. **700 to 900 g:** works, slowly, and the arm may ask for help. **More:** use more water or let a mixer or bread machine do the mixing. The arm can still weigh and pour.

## What the simulation shows

![Bread evidence](img/bread.png)

Flour, water and dough are simulated as about 2000 grains that flow, stick together and push back on spoon and jar.

| Test | Result (simulated) |
|---|---|
| 24 complete doughs, 300 to 450 g of flour, jars up to 6 mm off, dough from 2.7 to 6.8 N | 24 finished without help, 8.5 minutes on average, nothing spilled |
| Water in the finished dough | 67 to 72 % of the flour (goal 70 %) |
| 36 single pours of 50 to 400 g | all within 5 g |
| Flour in a whole dough | usually within 5 g, up to 32 g too much with 450 g loaves. The arm then adds water to match |
| Dough of 9 N and stiffer | the arm stops, keeps hold of the spoon and says so |
| Dough that is far too stiff (18 N) | the spoon slips out of the fingers. Up to 22 g spilled |

The simulation says nothing about taste, gluten, dust, or how evenly the last streaks of flour mix. Look into the bowl before you cover it for the night.

## When it asks for help

| It says | Do |
|---|---|
| "flour is empty: only … g" | refill the jar, put it back, "next". The scale knows what is already in |
| "the dough is too stiff to stir" | wait 15 minutes or add a spoon of water, "next" |
| "the spoon slipped out of my fingers" | put the spoon back into its stand, "next" |
| "flour is too heavy for me" | less flour or a lighter jar |
| "the scale does not answer" | check the cable, "next" |

It remembers where it was, even after a restart of the computer.

## Hygiene and flour dust

Only steel, wood and bought food-safe plastic touch the food. Wash bowl, spoon and jars after every use, and wipe the arm. Keep the dough covered.

Fine flour in the air can explode, but only at concentrations far higher than careful pouring makes (about 75 g/m³ and up, [HSE](https://web.archive.org/web/20250214004847/https://www.hse.gov.uk/food/dustexplosion.htm)). Pour low, do not blow flour about, and keep flames away from the station.
