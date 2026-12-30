# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Paths, settings and the access token."""

from __future__ import annotations

import json
import os
import secrets
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

CONF = Path(os.environ.get("QARM_CONFIG", "~/.config/quantarm")).expanduser()
DATA = Path(os.environ.get("QARM_DATA", "~/.local/share/quantarm")).expanduser()


@dataclass
class Config:
    host: str = "127.0.0.1"
    port: int = 8402
    ollama_url: str = "http://127.0.0.1:11434"
    model: str = "qwen3.8-256k:27b"
    allowed_hosts: list[str] = field(default_factory=list)  # extra Host names when served on the LAN
    cameras: dict = field(default_factory=dict)  # arm name -> V4L2 device
    max_speed: float = 1.0  # of the real arm, 0.05 to 1. A 12 V supply below 7 A needs less, see docs/12-wiring.md
    zones: list = field(default_factory=list)  # keep-out boxes in cm: [[zones]] name, min, max
    pump_port: str = ""  # serial port of an ESP32 running firmware/plants
    scale_port: str = ""  # serial port of an ESP32 running firmware/scale
    bakery: bool = False  # the bread station stands on the table, see docs/10-bread.md
    plants: dict = field(default_factory=dict)  # word in the object's name -> soil sensor 0..3

    @classmethod
    def load(cls) -> "Config":
        c, f = cls(), CONF / "config.toml"
        if f.exists():
            for k, v in tomllib.loads(f.read_text()).items():
                if not hasattr(c, k):
                    raise SystemExit(f"{f}: unknown setting '{k}'")
                setattr(c, k, v)
        return c


def load_kitchen() -> list:
    """Tools of the bread station: the standard layout, corrected by what the person has taught."""
    from .scenes import bakery

    items = bakery()[1]
    f = CONF / "kitchen.json"
    saved = json.loads(f.read_text()) if f.exists() else {}
    for p in items:
        if p.name in saved:
            p.pos, p.yaw = tuple(saved[p.name]["pos"]), saved[p.name]["yaw"]
    return items


def save_kitchen(items):
    CONF.mkdir(parents=True, exist_ok=True)
    (CONF / "kitchen.json").write_text(json.dumps({p.name: dict(pos=[round(x, 4) for x in p.pos], yaw=round(p.yaw, 2)) for p in items}, indent=1))


def load_buttons() -> dict:
    """Buttons and switches the person has shown: name -> (fingertip position, tool rotation)."""
    import numpy as np

    f = CONF / "buttons.json"
    return {k: (np.array(v["p"]), np.array(v["R"])) for k, v in json.loads(f.read_text()).items()} if f.exists() else {}


def token(rotate=False) -> str:
    f = CONF / "token"
    if f.exists() and not rotate:
        return f.read_text().strip()
    CONF.mkdir(parents=True, exist_ok=True)
    t = secrets.token_urlsafe(24)
    fd = os.open(f, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as h:
        h.write(t)
    os.chmod(f, 0o600)
    return t
