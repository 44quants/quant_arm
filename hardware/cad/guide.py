# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Writes docs/05-assembly.md from the assembly steps, and the generated tables in chapters 4 and 12.

    uv run python hardware/cad/guide.py        (after build.py and check_cables.py)
"""

import json
import re
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path[:0] = [str(ROOT), str(Path(__file__).resolve().parent)]
import wiring  # noqa: E402
from qarm import geometry as g  # noqa: E402

HEAD = """# 5. Assembly

{steps} steps. Plan a weekend, and an evening before it for the preparations below. The same steps are animated in 3-D in [`docs/demo.html`](demo.html) under **Build**, where you can turn the arm and look from any side, and as a film in [`media/assembly.mp4`](../media/assembly.mp4).

You need no experience. Every step ends with a check. **Do the check before you go on:** a loose plug takes a minute to fix now, and an afternoon once the arm is closed.

**Nothing in the arm itself is soldered.** The soldering iron is only a hot tool here, for pressing in the brass inserts.

## Preparation

Order of work: test plates ([printing](04-printing.md)) → print → **A** sort → **B** inserts → **C** number the servos → **D** horns → **E** check the servo leads → **F** check the gears → [power box](12-wiring.md) → the steps below.

### Tools

Hex keys 2.5 mm (one with a long shaft), 3 mm and 5 mm. A small Phillips screwdriver (PH1, magnetic if possible). Soldering iron with the tips for inserts. Tweezers, side cutters, a ruler, masking tape and a pen. A multimeter is worth its 30 PLN.

**Threadlocker** (blue, medium strength) is for screws that go into a metal servo horn: they shake loose without it. A drop on the thread is enough, then let it set for a day before the arm works hard. It cracks some plastics, so wipe off the rest. It is not needed on screws that go into brass inserts.

### A. Sort the small parts

Take a muffin tin or an egg box and label each place.

| Screw | Needed | Where it goes |
|---|---:|---|
{screws}

The M2×6 screws are in the bags that come with the servos: pointed or blunt, 6 mm long without the head. Collect them from all ten bags. **Measure before you use them. A screw that is too long presses on the inside of the servo and destroys it.** The same bags hold short M3 screws for the horns.

### B. Press in the brass inserts

An insert is a small brass nut that you melt into the plastic. Practise on the test plate first.

| Printed part | Insert | How many |
|---|---|---:|
{inserts}

The power box takes {box} more M3×5. The rest of the set is spare.

1. Put the tip for M3 into the iron. Set 240 °C for PETG-CF, and 275 °C for the black gear with the hub, which is PAHT-CF. Give it five minutes.
2. Set the insert on the hole, the end with the smaller diameter down.
3. Hold the iron upright and let its weight do the work. The insert sinks within a few seconds. Do not push.
4. Stop when it stands 0.5 mm proud. Take the iron away, press a flat piece of metal on it for ten seconds. Now it is flush.
5. Turn an M3 screw in by hand. It must go in straight.

The iron is hot enough to burn skin through a glove. Keep it in its stand, and air the room.

### C. Number the servos, one at a time

New servos all have the number 1. Two with the same number on one cable cannot be told apart.

1. Install the software: [step 1 of chapter 6](06-calibration.md#1-software).
2. Take the adapter board. Set **both yellow jumpers to B**. Connect it to the computer with the USB cable.
3. Set the laboratory supply to **12.0 V and 1 A**, output off. Red goes to DC+, black to DC− on the green terminal of the board.
4. Plug **one** servo into the board with its own short lead. Output on.
5. Run `uv run qarm setup-servo 1`. The servo gets its number and its settings and turns to its middle.
6. Write the number on the case with a marker. Output off, next servo: `uv run qarm setup-servo 2`, and so on to 10.

If the supply shows 1 A and the voltage drops, switch off: something is connected the wrong way round. More about the first power-on is in [chapter 12](12-wiring.md).

### D. Put the horns on

A horn is the metal disc with four threaded holes that turns with the servo. Each box has two.

1. The one with teeth in its centre goes on the golden toothed shaft. Push it on straight and fix it with the short M3 screw from the bag, with threadlocker.
2. The angle does not matter. The first calibration measures it.
3. The smooth one belongs on the back of the servo. **Only servo 8 needs it.** Keep the others.

**Left and right** in this guide are as you see them in the pictures: you sit in front of the arm and it points at you. Printed parts follow the same rule, `upper_left` is on your left.

### E. Lay out the servo leads

All servos hang on two leads: **A** runs through servos 1 to 4, **B** through 5 to 10. Each servo has two equal sockets, and it does not matter which one you use.

**Check every bought lead before it touches a servo.** A lead with swapped wires can destroy a servo at once. It takes a minute each:

1. Fold the lead so that both plugs lie side by side, point the same way and show the same face up.
2. Follow the three wires. **The left wire of one plug must be the left wire of the other, the middle one the middle, the right one the right.** The middle one is plus.
3. Lay a lead that came with a servo beside it. The plugs must have the same shape and the same order.
4. With a multimeter, use the setting that beeps: left to left, middle to middle and right to right beep, every other pair stays silent.
5. Measure the length: three leads of at least 22 cm and two of at least 52 cm.

If one lead fails, do not use it, and check the others from the same bag twice.

**Plug first, then lower the servo.** Most sockets face a wall and cannot be reached later. Push each plug in until it clicks and pull on the wires once.

| From | To | Lead | Really needed | Where it runs |
|---|---|---:|---:|---|
{leads}

- **15 cm** leads come with the servos. Measure one: if yours is shorter than 14.5 cm, take the spare 90 cm lead for servo 1 to 2 and fold it up in the base.
- **30 cm and 90 cm** leads are one ready-made pack (Waveshare 34322, see the [shopping list](03-shopping-list.md)) with three of each. With it you neither solder nor crimp anything.
- In the ready-made leads all three wires may be black. **The wire in the middle is always plus.** Mark it with red tape at both ends of lead B.

**Power off whenever you plug or unplug something.**

### F. Look after the gears

The black gears are nylon with carbon fibre. By calculation their teeth are strong enough even when a motor is blocked at full power. How fast they wear has not been tested yet.

> **Warning: this is what ruins them**
>
> - **Hard knocks.** Never force the arm by hand while the power is on, and do not let it drop when you switch it off: hold it.
> - **Wrong grease or none.** Carbon fibre is abrasive. Use only **silicone or PTFE grease**. Oil and petroleum grease (Vaseline, car grease) can attack plastic.
> - **Dirt.** Brush off print crumbs and dust before you grease the teeth.
> - **A bad print.** Do not build in a gear with gaps between the layers, blobs or a damaged tooth. Print it again.

1. Turn the two test gears from the test plate against each other. They must run freely, without grinding.
2. Look at every tooth of the real gears and cut off strings and blobs.
3. Print four spare `pinion_20` now (16 g). They are the most heavily loaded gears, and the 500 g spool has enough left for a complete second set.

## How to read the pictures

Left: how the parts go in. Right: how it looks when it is done. New parts are light green. The leads of a step are orange and shine through the plastic, so that you see their way.

"""

TAIL = """## After the last step

1. **Fix the base to the table.** Four M6 bolts, or both desk clamps. Free-standing, the arm tips over when it reaches out. For a clamp, push an M6×60 screw up from below through the arm of the clamp with its nut in the pocket, put a second nut on the tip and the rubber foot over it. Tighten with a 5 mm hex key.
2. Move every joint **slowly** by hand from stop to stop, with the power off. Listen for scratching and watch the cables.
3. Let the threadlocker set for a day.
4. **After the first week of use, look at the gears** under the shoulder and elbow covers. Black dust, shiny or thin teeth, or new play in a joint mean wear: clean, grease, and replace the small gear if it does not get better. Then look again every 3 months ([care](11-maintenance.md)).

Next: [first start and calibration](06-calibration.md).
"""

WHERE = {"M2x6": "servo cases (36), adapter board (4), camera (4)", "M3x6": "horns, nose of the forearm", "M3x8": "covers, bearing clamp, gripper, camera holder, QuickLock",
         "M3x10": "hub, shells, nose cap", "M3x12": "gears, left axles, fingers", "M3x20": "right axles", "M4x12": "turret"}


def x(s):
    return re.sub(r"(?<=M\d)x(?=\d)", "×", s)


def fill(doc: Path, name: str, text: str):
    """Replaces what stands between <!-- name --> and <!-- /name -->."""
    s, n = re.subn(rf"(<!-- {name} -->\n).*?(<!-- /{name} -->)", lambda m: m[1] + text + "\n" + m[2], doc.read_text(), flags=re.S)
    assert n == 1, f"{doc} has no place for {name}"
    doc.write_text(s)


def print_table(arm, plates):
    info = {t["name"]: t for t in arm["print"]}
    rows = ["| Plate | Parts | Walls | Infill | Support |", "|---|---|---:|---:|---|"]
    for p in plates:
        alike: dict = {}
        for n, k in p["parts"].items():
            t = info[n]
            alike.setdefault((t["walls"], t["infill"], t["supports"]), []).append(f"{n}" + (f" ×{k}" if k > 1 else ""))
        for i, ((w, f, s), names) in enumerate(sorted(alike.items(), key=lambda a: a[0][1])):
            rows.append(f"| {'**' + p['name'] + '**<br>' + str(p['grams']) + ' g' if i == 0 else ''} | {', '.join(names)} | {w} | {f * 100:.0f} % | {'no' if s == 'none' else s} |")
    return "\n".join(rows)


def supply_table(proofs):
    rows = ["| `max_speed` | Average | Peak | One pick and place |", "|---:|---:|---:|---:|"]
    return "\n".join(rows + [f"| {r['speed']:.1f} | {r['mean']:.1f} A | {r['peak']:.1f} A | {r['seconds']:.0f} s |" for r in proofs["supply"]["rows"]])


def main():
    arm, steps = (json.loads((ROOT / f"qarm/assets/{n}.json").read_text()) for n in ("arm", "steps"))
    leads = json.loads((ROOT / "qarm/assets/cables.json").read_text())
    screws = Counter()
    for s in steps:
        screws.update(s["fasteners"])
    ins = sorted(arm["insert_table"], key=lambda e: (e["kind"], -e["length"], e["part"]))
    out = [HEAD.format(
        steps=len(steps),
        screws="\n".join(f"| {x(k)} | {n} | {WHERE[k]} |" for k, n in sorted(screws.items(), key=lambda i: (i[0][:2], int(i[0][3:])))),
        inserts="\n".join(f"| {e['part']} | {e['kind']}×{e['length']} | {e['holes']} |" for e in ins), box=4,
        leads="\n".join(f"| {'adapter board, lead ' + ('A' if r['b'] == 1 else 'B') if r['a'] == 0 else 'servo ' + str(r['a'])} | servo {r['b']} | {r['cable'] // 10} cm | {r['need'] / 10:.0f} cm | {r['where']} |" for r in leads))]
    for i, s in enumerate(steps, 1):
        out.append(f"## Step {i}. {s['title']}\n\n![Step {i}](img/steps/{i:02d}.jpg)\n\n{x(s['text'])}\n")
        line = ["**Screws:** " + ", ".join(f"{n} × {x(k)}" for k, n in s["fasteners"].items()) + "."] if s["fasteners"] else []
        line += [f"**Tools:** {s['tools']}."] if s["tools"] else []
        if line:
            out.append(" ".join(line) + "\n")
        if s["check"]:
            out.append("**Check:** " + re.sub(r"(uv run qarm doctor(?: --servos [\d-]+)?)", r"`\1`", s["check"]) + "\n")
    text = "\n".join(out) + "\n" + TAIL
    (ROOT / "docs/05-assembly.md").write_text(text.replace("Power box and wiring (chapter 12)", "[power box and wiring](12-wiring.md)"))
    (ROOT / "docs/wiring.svg").write_text(wiring.svg())
    fill(ROOT / "docs/12-wiring.md", "connections", wiring.table())
    fill(ROOT / "docs/12-wiring.md", "supply", supply_table(json.loads((ROOT / "docs/data/proofs.json").read_text())))
    fill(ROOT / "docs/04-printing.md", "parts", print_table(arm, json.loads((ROOT / "hardware/plates/plates.json").read_text())))
    lo, hi = g.INSERT_SIZE["M3"]
    print(f"{len(steps)} steps, {sum(screws.values())} screws, {sum(e['holes'] for e in ins)} inserts (M3 hole {g.INSERT_HOLE['M3']}, insert {lo} to {hi})")


if __name__ == "__main__":
    main()
