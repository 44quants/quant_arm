# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Feetech STS/SMS serial-bus protocol (half duplex, 1 Mbit/s).

Register addresses are those of the STS3215 memory table. Multi-byte values are
little endian; position offset, speed, load and current use sign-magnitude.
"""

from __future__ import annotations

import threading
import time

PING, READ, WRITE, SYNC_READ, SYNC_WRITE = 1, 2, 3, 0x82, 0x83
BROADCAST = 0xFE


class R:  # address, size
    ID = (5, 1)
    BAUD = (6, 1)
    RETURN_DELAY = (7, 1)
    MIN_ANGLE = (9, 2)
    MAX_ANGLE = (11, 2)
    MAX_TEMP = (13, 1)
    MAX_TORQUE = (16, 2)
    P = (21, 1)
    D = (22, 1)
    I = (23, 1)  # noqa: E741
    DEAD_CW = (26, 1)
    DEAD_CCW = (27, 1)
    MAX_CURRENT = (28, 2)
    OFFSET = (31, 2)
    MODE = (33, 1)
    PROT_TORQUE = (34, 1)
    PROT_TIME = (35, 1)
    OVERLOAD = (36, 1)
    TORQUE_ON = (40, 1)
    ACC = (41, 1)
    GOAL_POS = (42, 2)
    GOAL_TIME = (44, 2)
    GOAL_SPEED = (46, 2)
    TORQUE_LIMIT = (48, 2)
    LOCK = (55, 1)
    POS = (56, 2)
    SPEED = (58, 2)
    LOAD = (60, 2)
    VOLT = (62, 1)
    TEMP = (63, 1)
    STATUS = (65, 1)
    MOVING = (66, 1)
    CURRENT = (69, 2)


SIGN_BIT = {R.POS: 15, R.GOAL_POS: 15, R.OFFSET: 11, R.SPEED: 15, R.GOAL_SPEED: 15, R.LOAD: 10, R.CURRENT: 15}
FAULTS = ("voltage", "encoder", "overheat", "overcurrent", "angle", "overload")
FEEDBACK = (56, 15)  # one block: position .. current


class BusError(RuntimeError):
    pass


def encode(v: int, reg) -> bytes:
    bit = SIGN_BIT.get(reg)
    if bit is not None:
        v = (1 << bit) | min(-v, (1 << bit) - 1) if v < 0 else min(v, (1 << bit) - 1)
    return int(v).to_bytes(reg[1], "little")


def decode(b: bytes, reg) -> int:
    v = int.from_bytes(b, "little")
    bit = SIGN_BIT.get(reg)
    if bit is not None and v >> bit & 1:
        return -(v & ((1 << bit) - 1))
    return v


def packet(sid: int, inst: int, params: bytes = b"") -> bytes:
    body = bytes([sid, len(params) + 2, inst]) + params
    return b"\xff\xff" + body + bytes([~sum(body) & 0xFF])


def faults(status: int) -> list[str]:
    return [n for i, n in enumerate(FAULTS) if status >> i & 1]


class Bus:
    """One serial line. `port` needs write(bytes), read(n) and reset_input_buffer()."""

    def __init__(self, port, retries=2):
        self.p, self.retries = port, retries
        self.lock = threading.RLock()
        self.errors = 0
        self.status: dict[int, int] = {}

    @classmethod
    def open(cls, device: str, baud=1_000_000, timeout=0.004):
        import serial

        s = serial.Serial(device, baud, timeout=timeout, write_timeout=0.1, exclusive=True)
        try:
            s.set_low_latency_mode(True)
        except (AttributeError, ValueError, OSError):
            pass  # CDC adapters have no such knob and do not need it
        return cls(s)

    def _reply(self, sid: int, size: int) -> bytes:
        """Read one status packet, resynchronising on the header."""
        buf = b""
        want = size + 6
        end = time.monotonic() + 0.02
        while time.monotonic() < end:
            chunk = self.p.read(want - len(buf))
            if not chunk:
                break
            buf += chunk
            i = buf.find(b"\xff\xff")
            if i < 0:
                buf = buf[-1:]
                continue
            buf = buf[i:]
            while len(buf) > 2 and buf[2] == 0xFF:
                buf = buf[1:]
            if len(buf) >= want:
                body = buf[2 : want - 1]
                if ~sum(body) & 0xFF != buf[want - 1] or body[0] != sid or body[1] != size + 2:
                    raise BusError(f"servo {sid}: corrupt reply")
                self.status[sid] = body[2]
                return body[3:]
        raise BusError(f"servo {sid}: no reply")

    def _ask(self, sid, inst, params, size) -> bytes:
        with self.lock:
            for k in range(self.retries + 1):
                try:
                    self.p.reset_input_buffer()
                    self.p.write(packet(sid, inst, params))
                    return self._reply(sid, size)
                except BusError:
                    self.errors += 1
                    if k == self.retries:
                        raise
        raise AssertionError

    def ping(self, sid: int) -> bool:
        try:
            self._ask(sid, PING, b"", 0)
            return True
        except BusError:
            return False

    def scan(self, ids=range(1, 21)) -> list[int]:
        return [i for i in ids if self.ping(i)]

    def read(self, sid: int, reg) -> int:
        return decode(self._ask(sid, READ, bytes(reg), reg[1]), reg)

    def write(self, sid: int, reg, value: int):
        self._ask(sid, WRITE, bytes([reg[0]]) + encode(value, reg), 0)

    def eeprom(self, sid: int, values: dict):
        """Persistent settings; written only when different (EEPROM wears out)."""
        todo = {r: v for r, v in values.items() if self.read(sid, r) != v}
        if not todo:
            return 0
        self.write(sid, R.TORQUE_ON, 0)
        self.write(sid, R.LOCK, 0)
        try:
            for r, v in todo.items():
                self.write(sid, r, v)
                time.sleep(0.01)
                if self.read(sid, r) != v:
                    raise BusError(f"servo {sid}: register {r[0]} did not accept {v}")
        finally:
            self.write(sid, R.LOCK, 1)
        return len(todo)

    def set_id(self, old: int, new: int):
        if self.ping(new):
            raise BusError(f"id {new} is already on the bus")
        self.write(old, R.LOCK, 0)
        self.p.write(packet(old, WRITE, bytes([R.ID[0], new])))
        time.sleep(0.05)
        self.write(new, R.LOCK, 1)

    def sync_write(self, reg, values: dict[int, int]):
        self.sync_write_block(reg[0], reg[1], {i: encode(v, reg) for i, v in values.items()})

    def sync_write_block(self, addr: int, size: int, data: dict[int, bytes]):
        pl = bytes([addr, size]) + b"".join(bytes([i]) + d for i, d in data.items())
        with self.lock:
            self.p.write(packet(BROADCAST, SYNC_WRITE, pl))

    def sync_read(self, ids, addr: int, size: int) -> dict[int, bytes]:
        """Block read from many servos in one transaction; missing replies are left out."""
        out = {}
        with self.lock:
            self.p.reset_input_buffer()
            self.p.write(packet(BROADCAST, SYNC_READ, bytes([addr, size, *ids])))
            for i in ids:
                try:
                    out[i] = self._reply(i, size)
                except BusError:
                    self.errors += 1
                    break  # the rest of the train is unusable
        return out
