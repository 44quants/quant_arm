# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""What the controller needs from an arm, real or simulated."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np


@dataclass
class State:
    q: np.ndarray  # rad, joint side
    dq: np.ndarray  # rad/s
    tau: np.ndarray  # Nm, joint side, motor effort
    grip: float  # m, jaw opening (total)
    grip_force: float  # N per jaw
    volt: float = 12.0
    temp: np.ndarray = field(default_factory=lambda: np.full(10, 25.0))
    t: float = 0.0


class Backend(Protocol):
    name: str

    def read(self) -> State: ...

    def write(self, q: np.ndarray, grip: float, grip_force: float) -> None: ...

    def torque(self, on: bool) -> None: ...
