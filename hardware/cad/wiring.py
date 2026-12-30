# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""The wiring as data. The drawing, the table in docs/12-wiring.md and the test all read this one list.

    uv run python hardware/cad/wiring.py        writes docs/wiring.svg

Two car relays: L (latch) remembers that START was pressed, P (power) switches the arm. STOP sits in front of
both coils, so pressing it always drops both. A single relay that holds itself through its own power contact
would bypass STOP: do not simplify this.
"""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent

# lever connectors: number -> (name, what it is, short label for a strip of tape)
CONNECTORS = {
    1: ("plus from the supply", "IN +"),
    2: ("plus behind the fuse", "FUSE +"),
    3: ("plus behind STOP", "STOP +"),
    4: ("both relay coils", "COILS"),
    5: ("minus", "MINUS"),
    6: ("plus to the arm", "ARM +"),
    7: ("plus in the base", "BASE +"),
    8: ("minus in the base", "BASE -"),
}
# from, to, colour, mm2, cm (0 = the part comes with its own wire)
WIRES = [
    ("supply +", 1, "red", 1.5, 80),
    ("supply -", 5, "black", 1.5, 80),
    (1, "fuse a", "own", 0, 0),
    ("fuse b", 2, "own", 0, 0),
    (2, "P 30", "own", 0, 0),
    (2, "STOP 1", "red", 0.5, 25),
    ("STOP 2", 3, "red", 0.5, 25),
    (3, "START 1", "white", 0.5, 25),
    ("START 2", 4, "white", 0.5, 25),
    (3, "L 30", "own", 0, 0),
    ("L 87", 4, "own", 0, 0),
    (4, "L 86", "own", 0, 0),
    (4, "P 86", "own", 0, 0),
    ("L 85", 5, "own", 0, 0),
    ("P 85", 5, "own", 0, 0),
    ("P 87", 6, "own", 0, 0),
    (6, 7, "red", 1.5, 60),
    (5, 8, "black", 1.5, 60),
    (7, "board DC+", "red", 0.5, 15),
    (8, "board DC-", "black", 0.5, 15),
    (7, "lead A red", "own", 0, 0),
    (7, "lead B red", "own", 0, 0),
    (8, "lead A black", "own", 0, 0),
    (8, "lead B black", "own", 0, 0),
]
INSULATE = ("L 87a", "P 87a")  # P 87a carries 12 V whenever the arm is off


def live(stop: bool, start: bool, relays: dict[str, bool], wires=WIRES) -> set:
    """Everything that carries plus, for given buttons and relay positions."""
    links = [(a, b) for a, b, *_ in wires] + [("fuse a", "fuse b")]
    links += [("STOP 1", "STOP 2")] * (not stop) + [("START 1", "START 2")] * start
    for r, on in relays.items():
        links.append((f"{r} 30", f"{r} 87" if on else f"{r} 87a"))
    hot, new = set(), {"supply +"}
    while new:
        hot |= new
        new = {y for a, b in links for x, y in ((a, b), (b, a)) if x in hot} - hot
    return hot


def settle(stop, start, relays, wires=WIRES):
    """Relay positions once they stop moving."""
    for _ in range(10):
        hot = live(stop, start, relays, wires)
        now = {r: f"{r} 86" in hot for r in relays}
        if now == relays:
            return relays, hot
        relays = now
    raise RuntimeError("the relays buzz")


# ---- drawing ------------------------------------------------------------------------------------
RED, BLACK, WHITE, BLUE = "#c9362b", "#22272c", "#8a94a0", "#257de0"
W15, W05 = 4.0, 2.4
# wire -> (colour, width, points). The keys must match WIRES; tests/test_wiring.py checks it.
DRAWN = {
    ("supply +", 1): (RED, W15, [(170, 130), (262, 130)]),
    (1, "fuse a"): (RED, W15, [(322, 130), (356, 130)]),
    ("fuse b", 2): (RED, W15, [(456, 130), (490, 130)]),
    (2, "P 30"): (RED, W15, [(550, 130), (660, 130)]),
    ("P 87", 6): (RED, W15, [(810, 130), (860, 130)]),
    (6, 7): (RED, W15, [(920, 130), (1010, 130)]),
    (2, "STOP 1"): (RED, W05, [(520, 150), (520, 214)]),
    ("STOP 2", 3): (RED, W05, [(520, 274), (520, 326)]),
    (3, "START 1"): (WHITE, W05, [(550, 346), (590, 346)]),
    ("START 2", 4): (WHITE, W05, [(700, 346), (730, 346)]),
    (3, "L 30"): (RED, W05, [(505, 366), (505, 452), (570, 452)]),
    ("L 87", 4): (RED, W05, [(720, 452), (745, 452), (745, 366)]),
    (4, "L 86"): (RED, W05, [(775, 366), (775, 492), (720, 492)]),
    (4, "P 86"): (RED, W05, [(760, 326), (760, 262), (690, 262), (690, 208)]),
    ("P 85", 5): (BLACK, W05, [(785, 208), (785, 240), (820, 240), (820, 556), (690, 556), (690, 576)]),
    ("L 85", 5): (BLACK, W05, [(645, 516), (645, 576)]),
    ("supply -", 5): (BLACK, W15, [(97, 214), (97, 596), (610, 596)]),
    (5, 8): (BLACK, W15, [(720, 596), (1010, 596)]),
    (7, "board DC+"): (RED, W05, [(1026, 150), (1026, 270)]),
    (8, "board DC-"): (BLACK, W05, [(1026, 576), (1026, 372)]),
    (7, "lead A red"): (RED, 3, [(1070, 122), (1196, 122)]),
    (7, "lead B red"): (RED, 3, [(1070, 138), (1196, 138)]),
    (8, "lead A black"): (BLACK, 3, [(1070, 588), (1196, 588)]),
    (8, "lead B black"): (BLACK, 3, [(1070, 604), (1196, 604)]),
}


def svg() -> str:
    o = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1240 900" font-family="DejaVu Sans, Arial, sans-serif" font-size="15">',
         '<rect width="1240" height="900" fill="#ffffff"/>',
         "<defs><style>.b{fill:#f4f6f8;stroke:#4a5560;stroke-width:1.6}.c{fill:#fff3df;stroke:#d08a1e;stroke-width:2}.t{fill:#191919}.s{fill:#5a6470;font-size:12.5px}.n{fill:#191919;font-size:17px;font-weight:bold}</style></defs>"]

    def text(x, y, t, cls="t", at="start", **k):
        extra = "".join(f' {a.replace("_", "-")}="{v}"' for a, v in k.items())
        o.append(f'<text x="{x}" y="{y}" class="{cls}" text-anchor="{at}"{extra}>{t}</text>')

    def box(x, y, w, h, *lines, cls="b", r=7):
        o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" class="{cls}"/>')
        for i, t in enumerate(lines):
            text(x + w / 2, y + h / 2 + 5 + (i - (len(lines) - 1) / 2) * 18, t, "t" if i == 0 else "s", "middle")

    text(24, 32, "Wiring of one arm", font_size=19, font_weight="bold")
    text(24, 54, "Orange boxes with a number are lever connectors. Thick lines: 1.5 mm² wire. All of it is 12 V, nothing carries mains voltage.", "s")
    o.append('<rect x="236" y="72" width="700" height="560" rx="10" fill="#fafbfc" stroke="#c4ccd4" stroke-width="1.5"/>')
    o.append('<rect x="984" y="72" width="172" height="560" rx="10" fill="#fafbfc" stroke="#c4ccd4" stroke-width="1.5"/>')
    text(250, 94, "Printed power box", "s"), text(998, 94, "Base of the arm", "s")
    for colour, w, pts in DRAWN.values():
        d = "M" + " L".join(f"{x} {y}" for x, y in pts)
        o.append(f'<path d="{d}" fill="none" stroke="{colour}" stroke-width="{w}" stroke-linejoin="round"/>')
    box(24, 104, 146, 110, "Power supply", "12.0 V")
    text(160, 122, "+", "t", "end"), text(97, 206, "−", "t", "middle")
    box(356, 106, 100, 48, "Fuse", "10 A")
    box(450, 214, 140, 60, "STOP", "NC contact, 1 and 2")
    box(590, 320, 110, 52, "START", "push button")
    box(660, 104, 150, 104, "Relay P", "power")
    box(570, 428, 150, 88, "Relay L", "latch")
    for x, y, t, at in ((666, 124, "30", "start"), (804, 124, "87", "end"), (690, 202, "86", "middle"), (785, 202, "85", "middle"),
                        (576, 446, "30", "start"), (714, 446, "87", "end"), (714, 497, "86", "end"), (645, 511, "85", "middle")):
        text(x, y, t, "s", at, font_weight="bold")
    for n, (x, y, w) in {1: (262, 110, 60), 2: (490, 110, 60), 3: (490, 326, 60), 4: (730, 326, 60), 5: (610, 576, 110), 6: (860, 110, 60), 7: (1010, 110, 60), 8: (1010, 576, 60)}.items():
        o.append(f'<rect x="{x}" y="{y}" width="{w}" height="40" rx="6" class="c"/>')
        text(x + w / 2, y + 26, str(n), "n", "middle")
    text(250, 420, "Pin 87a of both relays stays unused:", "s"), text(250, 438, "put heat-shrink or tape over the bare end.", "s")
    text(250, 474, "STOP feeds both coils. Press it and", "s"), text(250, 492, "both relays drop. They stay down", "s"), text(250, 510, "until you press START.", "s")
    box(1000, 270, 140, 102, "Adapter board", "jumpers on B (USB)")
    text(1032, 286, "DC+", "s"), text(1032, 366, "DC−", "s")
    text(1204, 126, "A", "n"), text(1204, 144, "B", "n"), text(1204, 594, "A", "n"), text(1204, 612, "B", "n")
    o.append(f'<path d="M1140 305 H1196 M1140 337 H1196" fill="none" stroke="{BLUE}" stroke-width="2.4"/>')
    text(1204, 311, "A", "n"), text(1204, 343, "B", "n"), text(1146, 298, "signal", "s")
    # the two chains
    text(24, 672, "The two servo leads", font_size=17, font_weight="bold")
    text(24, 692, "Red and black of leads A and B come from connectors 7 and 8. Only the third wire, the signal, comes from the board.", "s")
    rows = ((726, "A", ("1 base", "2 base", "3 shoulder", "4 shoulder")), (806, "B", ("5 elbow", "6 elbow", "7 roll", "8 pitch", "9 twist", "10 gripper")))
    for y, name, servos in rows:
        text(30, y + 31, name, "n")
        x = 60
        for k, t in enumerate(servos):
            for dy, c in ((14, BLACK), (24, RED), (34, BLUE)):
                o.append(f'<path d="M{x} {y + dy} h{40 if k else 34}" stroke="{c}" stroke-width="2.4"/>')
            x += 40 if k else 34
            box(x, y, 136, 48, f"Servo {t}")
            x += 136
    text(24, 884, "Red: plus.  Black: minus.  Grey: the white wires of START.  Blue: signal (white in the leads that come with the servos).", "s")
    return "\n".join(o) + "\n</svg>\n"


def table() -> str:
    """Markdown: what goes into which lever connector."""
    other = {n: [] for n in CONNECTORS}
    for a, b, colour, mm2, _ in WIRES:
        for n, end in ((a, b), (b, a)):
            if n in other:
                w = "" if colour == "own" else f", {colour} {mm2} mm²"
                where = f"connector {end}" if end in CONNECTORS else NAMES.get(end, end)
                other[n].append(where + w)
    rows = ["| Connector | Name | Wires that go in |", "|---:|---|---|"]
    return "\n".join(rows + [f"| **{n}** | {CONNECTORS[n][0]} | " + "; ".join(v) + " |" for n, v in other.items()])


NAMES = {"supply +": "supply plus", "supply -": "supply minus", "fuse a": "one wire of the fuse holder", "fuse b": "the other wire of the fuse holder",
         "STOP 1": "STOP, first screw", "STOP 2": "STOP, second screw", "START 1": "START, first pin", "START 2": "START, second pin",
         "board DC+": "adapter board DC+", "board DC-": "adapter board DC−",
         **{f"{r} {p}": f"relay {r}, pin {p}" for r in "LP" for p in ("30", "85", "86", "87")}}

if __name__ == "__main__":
    (ROOT / "docs/wiring.svg").write_text(svg())
    print(table())
