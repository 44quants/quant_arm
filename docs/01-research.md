# 1. Research: how such arms are built, and why this one is as it is

Read in December 2026. Numbers with a link come from that page. Everything else is marked as my own calculation or judgement.

## The first idea was not an open project

It began with a look at the [Sweep Dynamics "Armold"](https://www.sweepdynamics.com/products/8446143070242). It looks open, but it is sold: the files cost $44.95 with a personal-use licence, and the electronics kit $595. It has 6 axes, 750 g payload, 475 mm reach, stepper motors with printed cycloidal and harmonic gearboxes, and runs on 24 V.

So nothing here is taken from it. QuantArm is a design of its own, drawn from scratch. PAR6, an open project, is compared on a [separate page](par6-comparison.md).

## What makes cheap arms disappointing

| Problem | What others found | Decision here |
|---|---|---|
| **Play in the gears.** The error grows with the length of the arm | Robonine [measured](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) 0.87° of play and 0.17° repeatability on this servo family | Two servos per large joint, pushing against each other. The idea is proven: [AhaRobot](https://arxiv.org/abs/2503.10070), [Actuators 13(8), 291](https://www.mdpi.com/2076-0825/13/8/291) |
| **Servos overheat or switch off** | The same test: 1.5 kg at 10 cm ran for 10 minutes and gained 15 °C; 2 kg tripped the protection | Loads planned below the rated torque; the arm refuses to lift what loads a joint above 75 % |
| **Weak, creeping prints** | PLA creeps under constant load and softens near 60 °C | Carbon-filled PETG for the structure, carbon-filled nylon for gears, screws into brass inserts, loads along the layers |
| **Sagging** | Position servos give way under load, so builders tune the gains by hand | The controller calculates the weight of the arm and corrects for it |
| **Homing after every start** | Steppers forget where they are | Every joint fits into one turn of the servo's absolute encoder |
| **Cables that break** | Loops around joints wear out first | Cables run through the hollow base and in a loop beside the axles |
| **"It is calibrated", but by eye** | A 1° error in the shoulder is 9 mm at the fingers | The arm calibrates itself with its camera and a printed board |

## Why these servos

| | Stepper with gearbox | Brushless with FOC | **Serial servo (chosen)** |
|---|---|---|---|
| Price for six axes | high | highest | lowest |
| Parts to build | gearboxes, drivers, end stops | gearboxes, drivers, encoders | none, all in one case |
| Precision | high | high | medium, better with TwinDrive |
| Force feedback | no | very good | rough, from load and position |
| Wiring | thick, per motor | thick, plus CAN | one thin chain |

For someone who builds a first robot under 3000 PLN, one kind of motor that knows its position, temperature and load wins. ST3215: 2.94 Nm peak, 0.98 Nm continuous at 12 V, 12-bit absolute encoder, about 55 g.

## The printer

The Bambu Lab H3C ([announcement](https://blog.bambulab.com/tool-changer-game-changer-bambu-lab-presents-h3c-the-defining-new-generation-of-3d-printers/), [data](https://simplyprint.io/compatibility/bambu-lab-h3c)) offers 330 × 320 × 325 mm, nozzles up to 350 °C, a chamber heated to 65 °C and a changer for nine tools. That allows:

- carbon-filled nylon for the gears, which needs heat and a warm chamber
- a separate nozzle for each material, without purging
- upper arm shells in one piece

Everything also fits a 256 mm printer except for the bread bowl cover, which can be replaced by a bought lid.

## Language models and robots

| What others did | Source | Here |
|---|---|---|
| Let Qwen3.8-27B, the model you want to use, write its own robot code: 30 of 45 trials worked, taking 3.4 to 67.5 minutes each | [arXiv 2609.26499](https://arxiv.org/abs/2609.26499) | Same model, but with ready-made skills, because a helper at the desk has to react within seconds |
| Compared generated code with a loop of tool calls, for ten models | [2601.19510](https://arxiv.org/abs/2601.19510) | A loop of tool calls: act, read the answer, decide again |
| Allowed only typed calls and checked each motion for reach and collisions before running it: up to 80 % success at pouring, 90 % at placing, on a real arm | [2608.29379](https://arxiv.org/abs/2608.29379) | The same principle. About 20 typed skills, checked below the model |
| Put limits on space, speed, force and retries into software gates, outside the model | [2510.05547](https://arxiv.org/abs/2510.05547) | Limits live in the controller, not in the prompt |
| Ran two arms from one modular system: language model, vision, trajectory optimiser | [2404.03570](https://arxiv.org/abs/2404.03570) | One planner that knows both arms |

Two additions are my own judgement: every failure says in plain words what to try next, and the arm looks at the table again before it says "done".

My own test of 23 kinds of task is in [the usage guide](08-using-it.md#which-model).

## Bread

- [Jim Lahey's no-knead bread](https://alexandracooks.com/2006/11/26/no-knead-bread/): 385 g flour, 308 g water (80 %), 1 g yeast, 11 g salt, 12 to 18 h of rest, no kneading.
- Bread is done at 93 to 96 °C inside.
- PETG-CF softens at about 65 to 72 °C according to data sheets. So the arm never goes to the oven.
- Flour dust is explosive from about [75 g/m³](https://web.archive.org/web/20250214004847/https://www.hse.gov.uk/food/dustexplosion.htm). Low pouring over a bowl stays far below.
- Pouring needs feedback. One group [senses the filling level in the gripper](https://arxiv.org/abs/2405.07423), another [closes the loop with a balance](https://arxiv.org/abs/2512.07091). A load cell under the bowl is the cheap version of the second.
- **Not found:** how much force stirring dough takes. Hence the spoon test in [the bread guide](10-bread.md#before-you-trust-it-the-spoon-test).

## Ideas I dropped

| Idea | Why not |
|---|---|
| Printed harmonic drives | They wear and flex, and building six is a project of its own |
| Direct drive, one servo per joint | Half the parts, but twice the error: 3.7 mm against 1.9 mm in my error budget |
| Letting the model steer directly | Small models are bad with numbers, and a mistake moves metal |
| Kneading | Needs several times the force of the wrist |
| Taking things out of the oven | Heat softens the arm, and the pot is too heavy |
| Mains power supply in the base | A first build should have no contact with 230 V |
