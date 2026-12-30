# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Ready-made tables for the simulator, the demo and the benchmark."""

from __future__ import annotations

import math

from .mjcf import Mount, Prop

R, G, B, Y = "0.82 0.13 0.10 1", "0.12 0.60 0.22 1", "0.10 0.28 0.82 1", "0.95 0.75 0.10 1"
ONE = (Mount("a1"),)
DUO = (Mount("left", (0, 0.25, 0)), Mount("right", (0, -0.25, 0)))


def cube(name, x, y, c, s=0.015, **k):
    return Prop(name, "box", (x, y, s), (s, s, s), c, 0.03, **k)


def pot(name, x, y, **k):
    return Prop(name, "pot", (x, y, 0.03), (0.027, 0.03), "0.72 0.38 0.24 1", 0.12, **k)


def tray(name, x, y, c="0.25 0.26 0.29 1", hx=0.06, hy=0.05, **k):
    return Prop(name, "tray", (x, y, 0.012), (hx, hy, 0.012), c, 0.15, **k)


def workshop():
    """Electronics corner plus windowsill plants: the default demo table."""
    return ONE, [
        cube("red_cube", 0.27, 0.10, R), cube("green_cube", 0.33, 0.02, G, yaw=25), cube("blue_cube", 0.24, -0.02, B, yaw=40),
        tray("tray", 0.20, 0.25),
        pot("basil", 0.24, -0.24), pot("chili", 0.34, -0.19),
        Prop("screwdriver", "cylinder", (0.38, 0.13, 0.05), (0.011, 0.05), "0.92 0.45 0.08 1", 0.06),
        Prop("pcb_stand", "box", (0.31, -0.08, 0.02), (0.012, 0.018, 0.02), "0.35 0.35 0.38 1", 0.2),
        Prop("sensor_board", "pcb", (0.31, -0.08, 0.0412), (0.022, 0.018, 0.0012), "0.04 0.36 0.14 1", 0.012, tags=("fragile",), label="sensor board"),
        Prop("tomato", "sphere", (0.16, -0.18, 0.021), (0.021,), "0.86 0.12 0.07 1", 0.04, tags=("fragile",)),
    ]


def cubes():
    return ONE, [cube("red_cube", 0.26, 0.12, R), cube("green_cube", 0.32, -0.02, G, yaw=20), cube("blue_cube", 0.24, -0.10, B, yaw=50),
                 cube("yellow_cube", 0.36, 0.10, Y), tray("tray", 0.20, 0.25), tray("bin", 0.20, -0.25, "0.5 0.15 0.12 1")]


def plants():
    return ONE, [pot("basil", 0.26, 0.17), pot("mint", 0.33, 0.02), pot("chili", 0.27, -0.16), cube("red_cube", 0.22, 0.03, R)]


def duo():
    return DUO, [
        cube("red_cube", 0.24, 0.36, R), cube("blue_cube", 0.26, -0.36, B),
        tray("left_tray", 0.30, 0.22), tray("right_tray", 0.30, -0.22, "0.5 0.15 0.12 1"),
        Prop("beam", "box", (0.20, 0.0, 0.015), (0.015, 0.15, 0.015), "0.78 0.62 0.40 1", 0.12, label="wooden beam"),
        Prop("marker", "box", (0.26, 0.40, 0.009), (0.007, 0.055, 0.009), "0.15 0.15 0.6 1", 0.02),
    ]


def home():
    """Household corner: a sponge, a coffee machine button, small things that lie around."""
    return ONE, [
        Prop("sponge", "box", (0.20, 0.22, 0.0175), (0.042, 0.029, 0.0175), "0.96 0.80 0.16 1", 0.02, yaw=48, tags=("soft",)),
        Prop("coffee_button", "button", (0.30, -0.24, 0.035), (0.03, 0.03, 0.035), "0.16 0.17 0.19 1", fixed=True, label="coffee machine button"),
        Prop("remote", "box", (0.30, 0.03, 0.010), (0.022, 0.048, 0.010), "0.10 0.10 0.12 1", 0.08, yaw=20, label="remote control"),
        Prop("espresso_cup", "cylinder", (0.37, 0.12, 0.028), (0.026, 0.028), "0.92 0.92 0.88 1", 0.09, label="espresso cup"),
        Prop("pill_box", "box", (0.25, -0.07, 0.012), (0.018, 0.028, 0.012), "0.20 0.45 0.80 1", 0.03, yaw=-15, label="pill box"),
        tray("tray", 0.13, -0.24, hx=0.075, hy=0.06),
    ]


def bakery():
    """Bread station: bowl on a scale, flour, water, a cup with salt and yeast, a spoon in its stand and a lid."""
    steel, clear, green = "0.72 0.74 0.77 1", "0.80 0.88 0.94 0.35", "0.18 0.48 0.40 1"
    c = lambda r, a: (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))  # noqa: E731
    jar = lambda n, r, a, R, h, lab, m: Prop(n, "jar", (*c(r, a), h + 0.0005), (R, h), clear, m, yaw=a + 180, label=lab)  # noqa: E731
    return ONE, [
        Prop("scale", "scale", (0.335, 0.0, 0.020), (0.088, 0.088, 0.020), green, fixed=True, label="kitchen scale"),
        Prop("bowl", "bowl", (0.335, 0.0, 0.0855), (0.100, 0.045), steel, 0.35, label="mixing bowl"),
        jar("flour", 0.41, 46, 0.049, 0.088, "flour jar", 0.15),
        jar("water", 0.41, -42, 0.040, 0.065, "water jug", 0.13),
        jar("salt_yeast", 0.37, -70, 0.024, 0.040, "salt and yeast cup", 0.06),
        Prop("spoon_stand", "rack", (*c(0.32, 82), 0.088), (0.032, 0.03, 0.088), green, 0.2, yaw=82, fixed=True, label="spoon stand"),
        Prop("spoon", "spoon", (*c(0.32, 82), 0.128), (0.009, 0.009, 0.100), "0.76 0.60 0.40 1", 0.06, yaw=82, label="mixing spoon"),
        Prop("lid", "lid", (*c(0.30, 118), 0.004), (0.106, 0.004), "0.30 0.33 0.37 1", 0.12, yaw=118, label="bowl cover"),
    ]


FILLS = {"bakery": [("flour", "flour", 550), ("water", "water", 470), ("salt_yeast", "salt", 11)]}

SCENES = {"workshop": workshop, "cubes": cubes, "plants": plants, "duo": duo, "home": home, "bakery": bakery}
