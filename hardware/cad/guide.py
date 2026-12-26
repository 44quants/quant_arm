"""Writes docs/05-assembly.md from the assembly steps.

    uv run --group cad python hardware/cad/guide.py        (after build.py)
"""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent

HEAD = """# 5. Assembly

31 steps, about an unhurried weekend. The same steps are animated in 3-D in [`docs/demo.html`](demo.html) under **Build**, and as a film in [`media/assembly.mp4`](../media/assembly.mp4). There you can turn the arm and look from any side.

## Before the first screw

1. **Number the servos, one at a time.** New servos all have the number 1, so two of them on one cable cannot be told apart. For this, plug the still uncut power brick straight into the round socket of the adapter and set its jumper to USB (B). Connect a single servo and run `uv run qarm setup-servo 1`. The servo gets its number and settings and turns to its middle. Write the number on it. Repeat for 2 to 10.
2. **Do not turn the horns afterwards.** The middle position is what makes the joints fit.
3. Melt in all brass inserts and remove all support material.
4. Lay out the screws by length. An M3 screw that is too long can break a servo horn.

Tools: hex keys 2.5 and 3 mm (one with a long shaft), PH1 screwdriver, soldering iron, tweezers.

**Blue threadlocker belongs on metal threads only.** It cracks some plastics, so put a small drop on the screw and wipe off the rest.
"""

TAIL = """## Wiring

![Wiring](wiring.svg)

1. Fit fuse holder, relay, STOP and START into the printed power box. STOP goes through the lid, START into the side. Leave the relay on the narrow side next to the cable entry. The box must be plain PETG: carbon fibre conducts.
2. Cut the plug off the power brick, push the cable through the 8 mm hole and tie a knot or a zip tie on the inside, so that nobody can pull it out. **Measure with a multimeter which wire is plus**, with the brick unplugged while you work on the wires.
3. Plus goes through the fuse and the relay contact to one lever connector. Minus goes to a second one directly. Use 1.5 mm² wire up to this point.
4. The adapter gets its power from these two connectors through the DC plug.
5. Take two servo leads, plug each into one of the two servo ports of the adapter, and cut the **red and the black** wire of each, 5 cm from the adapter. Leave the third wire, the signal, whole. The servo side of red goes to the plus connector, the servo side of black to the minus connector. Insulate the two short ends at the adapter. These are lead A and lead B. The adapter now only carries the signal and never the current of the arm.
6. From servo 1 and from servo 5 on, plug servo into servo with whole three-wire leads. Set the jumper on the adapter to USB (B).
7. **Before you connect any servo:** press START and measure 12 V at the end of both chains, with the correct polarity. Press STOP: it must drop to 0 V and stay there after the button is released, until you press START.

Bolt the base down or use both desk clamps before the arm moves for the first time. Free-standing, it can tip over when it reaches out.

Next: [first start and calibration](06-calibration.md).
"""


def main():
    out = [HEAD]
    for i, s in enumerate(json.loads((ROOT / "qarm/assets/steps.json").read_text()), 1):
        out.append(f"## Step {i}. {s['title']}\n\n![Step {i}](img/steps/{i:02d}.jpg)\n\n{s['text']}\n")
        screws = ", ".join(f"{n} × {k.replace('x', '×')}" for k, n in s["fasteners"].items())
        line = [f"**Screws:** {screws}."] if screws else []
        line += [f"**Tools:** {s['tools']}."] if s["tools"] else []
        if line:
            out.append(" ".join(line) + "\n")
        if s["check"]:
            out.append(f"**Check:** {s['check']}\n")
    (ROOT / "docs/05-assembly.md").write_text("\n".join(out) + "\n" + TAIL)


if __name__ == "__main__":
    main()
