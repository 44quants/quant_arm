---
name: quantarm
description: Control the QuantArm robot arm on the desk through its MCP server or HTTP API - look, pick, place, pour, stir, wipe, press buttons, water plants, make bread, hand things over. Use when a request needs something moved, weighed, looked at or done on the physical table.
---

# QuantArm

A real six-axis arm. Movements are slow (2 to 10 s each) and have physical effects. Do only what was asked.

## Connect

- MCP: `qarm mcp` on stdio. `qarm serve` must be running.
- HTTP: `http://127.0.0.1:8402`, header `Authorization: Bearer $(cat ~/.config/quantarm/token)`.
  - `GET /api/scene` objects and what each arm holds
  - `GET /api/tools` the skills with their parameters
  - `POST /api/skill` `{"name": "pick", "args": {"name": "red_cube"}}`
  - `POST /api/ask` `{"text": "tidy up"}`: the arm's own model plans and does it
  - `POST /api/stop`

Every skill answers `{"ok": true|false, "msg": "..."}`. Read `msg` when `ok` is false, it says what to do instead.

## World

Centimetres on the table. x forward, y left, z up, arm base at 0, 0. Useful reach 13 to 42 cm.

## Work like this

1. `look` first. Use exact names from the answer.
2. One thing at a time: `pick`, then `place(on="tray")` or `place(x=30, y=10)`.
3. Clear what stands on something before you pick it. Clear an area before you `wipe` it.
4. After a failure try one other way, at most twice, then tell the person.
5. `look` again at the end and compare with the request.

## Things that surprise

- `bread(action="start")` runs for about 9 minutes. After waiting times nothing moves until someone calls `bread(action="next")`. Only call it when the person says that they are ready.
- Jars, spoon and bowl cover go back with `put_back`, not with `place`.
- `press` needs an empty gripper. `wipe` needs a sponge or a cloth in it.
- `give` waits up to 12 s for the person to pull.
- "too heavy" and "too stiff" are measured facts. Do not repeat, change the situation.
- Never use the arm for anything hot, sharp or near the oven, and not to throw things.
