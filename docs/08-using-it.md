# 8. Living with the arm

## Three ways to talk to it

**Browser.** `uv run qarm serve` (simulation) or `uv run qarm serve --real`, then open the printed link. Type what you want, watch what it does, stop it at any time. **Move** has sliders, a handle for the fingertip, and hand guiding.

**Terminal.** One request in a private simulation:

```bash
uv run qarm ask "Put the cubes in the tray, but not the green one"
uv run qarm ask "Podlej bazylię, jeśli ma sucho"
```

**Other agents.** The arm is an MCP server, so opencode, QuantFlow and others can use it:

```json
{"mcp": {"quantarm": {"type": "local", "command": ["uv", "run", "--directory", "/path/to/quant_arm", "qarm", "mcp"]}}}
```

An agent gets every skill plus `ask_arm`, which hands a whole task to the arm's own model. `qarm serve` must be running. [`skills/quantarm/SKILL.md`](../skills/quantarm/SKILL.md) explains the arm to an agent.

## What it can do

| Say | Skill behind it |
|---|---|
| "What is on the table?" | look |
| "Put the tomato in the tray, gently" | pick, place |
| "Hand me the screwdriver" | give: offers it and lets go when you pull |
| "What does this weigh?" | weigh |
| "Read the label on that chip" | inspect: a close-up for the vision model |
| "Water the plant that needs it most" | water, with soil sensors |
| "Wipe the table where the flour was" | wipe: about 3 N on the sponge |
| "Press the coffee machine button and remind me in 5 minutes" | press, remind |
| "Start a loaf with 400 g of flour" | bread, see [bread](10-bread.md) |
| "Who is there?" | who: recognises people you introduced |
| "Watch what I do and repeat it" | teach, replay |
| "Pass the marker to the other arm" | handover, carry_together (two arms) |

### Things that need teaching

- **A button or switch:** say "let me move you", put the closed fingertip on the button, pointing the way it is pushed, and say "learn this button as coffee machine".
- **A movement:** "learn 'stir tea' for 20 seconds", then guide the arm by hand.
- **A face:** `uv run qarm faces enroll --name Anna`. `forget --name Anna` deletes it.

## The electronics bench

The gripper holds bare boards down to 1 mm by their edges, at 6 N for anything marked fragile. `pcb_rest` holds a board upright so that it can be grasped. Useful from day one: fetch and return parts, hold a board up to the camera and read markings, act as a third hand. Say "hold it there", and the arm keeps the position while you solder at a distance from the gripper. Soldering itself and placing SMD parts are beyond its accuracy of about 2 mm.

`tool_pen` replaces the gripper: power off, loosen the QuickLock screw, twist, done. It holds a probe or a pen of 6 to 12 mm. The gripper stays on its two leads meanwhile, so lay it down next to the wrist and fix it with a zip tie.

## Which model?

![Models](img/models.png)

Each task is one plain sentence, judged by where things really ended up in the physics simulation.

- **qwen3.8 27B** is the default. It needs about 20 GB of graphics memory and decides in less than a second per step.
- **qwen3.5 4B** did 27 of 30. It is a good choice for a small computer and fails at jobs that need thinking ahead, such as swapping two things.
- **gemma4 e2b** is too weak for daily use.
- The first row of the 27B model was measured on the layouts I also used to find and fix errors. The row "objects moved and turned" was measured afterwards and is the fairer one.
- Whatever you choose, the skills keep it safe: a bad plan leads to a refusal and not to a crash.

Compare your own models: `uv run qarm bench --model name1 --model name2 --runs 3`.

## How it works inside

```
your words
   │
local model (Ollama)            chooses skills and objects, never sees a joint angle
   │  pick(name="red_cube")
skills (qarm/robot.py …)        check, plan, act, verify, answer in plain words
   │
planner (qarm/plan.py)          exact inverse kinematics, collision-free path, smooth speed
   │
arm controller, 100 Hz          gravity compensation, contact detection, limits
   │
10 servos    or    simulator    the same code drives both
```

After three or more moves, the arm shows the model the table once more and asks it to compare it with your request before it says "done".
