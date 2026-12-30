# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""ESP32 helpers: watering pump with soil sensors, and the kitchen scale."""

from __future__ import annotations

from .result import SkillError


class SerialPump:
    """Line protocol: `P <ml>` pumps, `M` returns moisture in percent per channel."""

    def __init__(self, port: str, timeout=20.0):
        import serial

        self.s = serial.Serial(port, 115200, timeout=timeout)

    def __call__(self, plant: str, ml: float):
        self.s.reset_input_buffer()
        self.s.write(f"P {min(ml, 200):.0f}\n".encode())
        a = self.s.readline().decode(errors="replace").strip()
        if a != "OK":
            raise RuntimeError(f"pump: {a or 'no answer'}")

    def moisture(self) -> list[int]:
        self.s.reset_input_buffer()
        self.s.write(b"M\n")
        return [int(x) for x in self.s.readline().split()]


class SerialScale:
    """Load cell on an ESP32 (see firmware/scale). It streams `<grams>` lines about ten times a second."""

    def __init__(self, port: str):
        import threading

        import serial

        self.s = serial.Serial(port, 115200, timeout=1.0)
        self.v, self.t = None, 0.0
        threading.Thread(target=self._read, daemon=True, name="qarm-scale").start()

    def _read(self):
        import time

        while True:
            try:
                self.v, self.t = float(self.s.readline()), time.monotonic()
            except ValueError:
                continue
            except OSError:
                self.v = None
                return

    def __call__(self) -> float:
        import time

        if self.v is None or time.monotonic() - self.t > 0.6:
            raise SkillError("the scale does not answer")  # pouring must never go on blind
        return self.v
