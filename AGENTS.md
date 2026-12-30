# AGENTS.md: working on QuantArm

A 3D-printed robot arm with a local language model as its brain. Someone who uses the arm reads
[`skills/quantarm/SKILL.md`](skills/quantarm/SKILL.md); this file is for changes to the project.

## Stack

`uv`, Python 3.12, typer, FastAPI, MuJoCo, Numba, CadQuery (group `cad`), vanilla JS with a vendored three.js.
Command `qarm`, port **8403** (8399 is QuantSieve, 8400 QuantFlow, 8401 QuantFit, 8402 QuantLab, 8404 QuantCoop). Token in `~/.config/quantarm/token`.

```bash
uv run qarm serve                                   # simulator and web app
uv run pytest -q                                    # about 3 minutes
uv run python -m qarm.proofs [name ...]             # evidence for the docs, about 40 minutes for all
uv run qarm bench --model M --runs 3                # language model benchmark
uv run qarm accept --emulate                        # acceptance test of a finished arm, rehearsed
uv run --group cad python hardware/cad/build.py     # CAD -> STL, STEP, meshes, masses, steps
uv run --group cad python hardware/cad/check.py     # collisions, clearances, reach of the CAD
uv run --group cad python hardware/cad/check_assembly.py   # can every part and tool get in?
uv run --group cad python hardware/cad/check_cables.py     # does every servo lead find a way, how long must it be?
uv run --group cad python hardware/cad/plates.py    # 3MF plates
uv run python hardware/cad/guide.py                 # chapter 5, wiring drawing, tables in chapters 4 and 12
uv run python -m qarm.demo                          # docs/demo.html (--guide: keep the recorded clips)
uv run python hardware/cad/film.py stills|film      # step pictures, assembly film
uv run python -m qarm.urdf                          # URDF for ROS, after changes to the geometry
```

## Where things are

| File | Role |
|---|---|
| `qarm/geometry.py` | **the only place for dimensions, ratios, ranges, fits** (insert holes, bearing seats) |
| `qarm/kin.py`, `motion.py`, `plan.py` | inverse kinematics, trajectories, collision-free paths |
| `qarm/arm.py` | 100 Hz controller, contact detection, limits |
| `qarm/robot.py`, `kitchen.py`, `house.py`, `bake.py` | skills |
| `qarm/agent.py` | tool list and loop for the model |
| `qarm/bus.py`, `hardware.py` | servo protocol, calibration data. `emulator.py` pretends to be ten servos |
| `qarm/accept.py` | acceptance test: measures a real arm, must fail a bad one |
| `qarm/mjcf.py`, `sim.py`, `grains.py`, `scenes.py` | simulation |
| `qarm/vision.py`, `calibrate.py`, `faces.py` | camera |
| `qarm/server.py`, `mcp.py`, `web/` | interfaces |
| `hardware/cad/` | parts, assembly steps, checks, renders. `wiring.py` and `cables.py` are the electrics as data, `guide.py` turns all of it into the docs |
| `firmware/` | ESP32 sketches for plants and scale |

## Rules

- Units: skills use centimetres and degrees, everything below uses metres and radians, CAD millimetres.
- A skill plans first, then moves, then verifies with sensors, and returns `ok()` or `fail()` with a sentence that tells a small model what to do next.
- Never let a timer start a movement. A person or a request does.
- Limits stay in `arm.py` and `robot.py`. Do not move them into prompts.
- Simulator and real arm run the same code. Only `Backend` differs.
- Anything generated (`hardware/stl`, `step`, `plates`, `qarm/assets`, `docs/demo.html`, `docs/data`) comes from a script. Change the script.
- The power circuit has two relays on purpose. `tests/test_wiring.py` plays START and STOP on paper; change `wiring.py` only together with it.
- After a change of a part: `build.py`, then the four checks, `plates.py`, `guide.py`, `qarm.demo --guide`, `film.py`.
- Every fixed bug gets a test in `tests/`.
- A new part to buy: first check whether it can be printed or reused, then compare prices with delivery. Safety parts and electrical contacts are bought.
- Numbers in the docs come from `docs/data/*.json`. Say "simulated" as long as nobody has measured it.
