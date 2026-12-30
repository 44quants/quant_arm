# QuantArm

**A robot arm you print yourself, run by a language model on your own computer.**

![QuantArm](media/hero.png)

You type "put the tomato in the tray, gently" or "podlej bazylię". A local model such as qwen3.8 27B decides what to do. Exact geometry, collision checks and force limits decide how. Nothing leaves your computer.

| | |
|---|---|
| Six axes and a gripper | reaches 51 cm, holds 0.9 kg at 30 cm all day |
| **TwinDrive** | two servos per large joint push against each other: 5 times less play |
| Calibrates itself | with its camera and a printed board |
| Feels contact | stops when it touches something unexpected |
| Useful skills | fetch, hand over, pour to the gram, stir, wipe, press buttons, weigh, water plants, make bread |
| Ready for two | arms avoid each other, pass things on, carry together |
| Cost | about **2600 PLN** for one arm, mostly from Botland |

> **Where this stands.** Design, software and simulation are finished and tested. **No arm has been built yet.** Every performance number here is calculated or simulated, and is labelled that way. The two firmware sketches compile but have not run on a board. Print the test plates, follow the calibration guide, and let `qarm accept` measure your finished arm: it says pass or fail before you trust it.

## See it now, without any hardware

Get the project, then open `docs/demo.html` in a browser. It is one file and works offline: watch clips, drag the arm, follow the assembly step by step in 3-D.

```bash
git clone https://github.com/44quants/quant_arm.git && cd quant_arm    # about 200 MB
```

With physics and the language model:

```bash
uv sync
uv run qarm serve                  # open the printed link
uv run qarm serve --scene bakery   # or: home, plants, cubes, duo
```

You need [uv](https://docs.astral.sh/uv/) and [Ollama](https://ollama.com) with a model that can call tools.

| Film | |
|---|---|
| [Assembly](media/assembly.mp4) | all 32 steps |
| [Bread](media/film_bread.mp4) | weighing, pouring, stirring |
| [Coffee and crumbs](media/film_home.mp4) | presses a button, clears the table, wipes it |
| [Tidying up](media/film_tidy.mp4), [electronics](media/film_board.mp4), [plants](media/film_plants.mp4) | everyday jobs |
| [Two arms](media/film_two_arms.mp4) | carrying a beam together |

## Build your own

1. [Research](docs/01-research.md): how such arms are built, and why this one is as it is
2. [Specification](docs/02-specification.md)
3. [What to buy](docs/03-shopping-list.md), with links, prices and stock. **Order the servo cables together with the servos**, delivery costs more than they do
4. [Printing](docs/04-printing.md) on the Bambu Lab H3C, plates included
5. [Assembly](docs/05-assembly.md), 32 steps with pictures, for people who have never built a robot
   and [Power box and wiring](docs/12-wiring.md), with or without soldering
6. [First start and calibration](docs/06-calibration.md)
7. **[Safety](docs/07-safety.md)**, before you switch it on
8. [Living with the arm](docs/08-using-it.md)
9. [Two arms, a moving base, which computer](docs/09-two-arms-and-computers.md)
10. [Bread](docs/10-bread.md)
11. [Care and troubleshooting](docs/11-maintenance.md)

Also: [comparison with PAR6](docs/par6-comparison.md), [notes for contributors](AGENTS.md).

## The evidence

![Payload](docs/img/payload.png)

| Simulated test | Result |
|---|---|
| 100 times pick and place in a row | 100 succeeded, 8.7 s each |
| Finding 40 objects by camera and picking them up | 40 of 40, 0.9 mm typical error |
| 90 plain-language tasks with qwen3.8 27B | 89 of 90, with objects moved and turned at random |
| 24 bread doughs from jar to covered bowl | 24 without help, nothing spilled |
| Pouring 50 to 400 g of water or flour, 36 times | all within 5 g |
| Two arms passing something on, carrying together | 20 of 20, 20 of 20 |
| Self-calibration | fingertip error from 11 mm to 0.4 mm |
| Play in the large joints | 1.11° with one servo, 0.21° with two |
| Weakest printed part at peak load | safety factor 2.1 |

Raw data: [`docs/data/`](docs/data). Run it yourself: `uv run python -m qarm.proofs`.

## Support

This is a personal project, and **support is best effort**: I read issues when I have time, and can't promise answers, fixes or dates. If you build an arm, I would love to see it: the report of `qarm accept` and what did not fit help everybody who comes after you.

## Licence

Copyright (C) 2026 Krzysztof Suchcicki.

| What | Licence |
|---|---|
| Software: `qarm/`, `firmware/`, `tests/`, `skills/` | [GNU AGPL, version 3 or later](LICENSE) |
| Hardware: `hardware/`, the part models in `qarm/assets/`, and the build guide in `docs/` and `media/` | [CERN-OHL-S-2.0](hardware/LICENSE) |
| CAD scripts in `hardware/cad/` and `qarm/geometry.py`, which belong to both | either of the two |
| three.js in `qarm/web/vendor/` | [MIT](qarm/web/vendor/LICENSE) |

In short: build, change, share and sell it. If you pass on a changed arm or changed software, share its source under the same licence. Source location of the hardware: https://github.com/44quants/quant_arm

**No warranty.** The design comes as it is, without any promise that it is safe or fits a purpose. You build and use the arm at your own risk: read [Safety](docs/07-safety.md) first. QuantArm isn't affiliated with Bambu Lab, Waveshare, Botland, Source Robotics or Ollama.

Part of [44quants](https://github.com/44quants).
