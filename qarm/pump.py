"""Watering pump and soil sensors on an ESP32 (see firmware/plants)."""

from __future__ import annotations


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
