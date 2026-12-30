# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later OR CERN-OHL-S-2.0
"""Single source of truth for QuantArm geometry.

CAD (hardware/cad), kinematics (qarm.kin), simulation (qarm.sim) and the
servo joint mapping (qarm.bus) all read the numbers below. Millimetres and
degrees here; the consumers convert.

Zero pose: the arm stands straight up. X = forward, Y = left, Z = up.
J2, J3 and J5 turn about +Y (positive = lean forward), J1, J4 and J6 about +Z.
"""

from __future__ import annotations

from dataclasses import dataclass

# ---- link lengths [mm] ------------------------------------------------------
HUB_TOP = 64.5  # table -> turret seat
H_SHOULDER = 145.0  # table -> J2 axis
L_UPPER = 180.0  # J2 -> J3
L_FORE = 175.0  # J3 -> wrist centre (J4, J5, J6 axes intersect here)
WRIST_FLANGE = 55.0  # wrist centre -> J6 horn face
TCP_FROM_FLANGE = 104.0  # horn face -> grasp point between the pads
L_TOOL = WRIST_FLANGE + TCP_FROM_FLANGE  # wrist centre -> TCP
REACH = L_UPPER + L_FORE + L_TOOL  # J2 axis -> TCP, stretched

# ---- servo: Waveshare ST3215 / Feetech STS3215-C018 (12 V, 1:345) -----------
SERVO_MASS = 0.055  # kg
STALL_NM = 2.94  # 30 kg.cm @ 12 V
RATED_NM = 0.98  # 10 kg.cm, manufacturer continuous rating
NO_LOAD_RPM = 45.0
STALL_A = 2.7
IDLE_A = 0.18
ENC_COUNTS = 4096
SERVO_BACKLASH_DEG = 0.87  # measured by Robonine (datasheet says <= 0.5)

# ---- fits: change these after your test plate, then run hardware/cad/build.py ------
# Printed hole for a melted-in brass insert [mm]: between the insert's pilot and its outer diameter.
INSERT_HOLE = {"M3": 3.9, "M4": 5.1}
INSERT_SIZE = {"M3": (3.8, 4.2), "M4": (5.0, 5.5)}  # tip, body of the inserts in docs/03-shopping-list.md
INSERT_LENGTHS = {"M3": (5, 6), "M4": (8, 8)}  # normal, long
LONG_INSERTS = ("upper_left", "upper_right")  # the rest gets the normal length: the nose holes in the forearm are only 5.6 mm deep
SELF_TAP = {"M2": 1.7, "M3": 2.8}  # hole for a screw that cuts its own thread into plastic
BEARING_FIT = 0.10  # printed bore larger than the bearing's outer ring
JOURNAL_FIT = 0.08  # printed shaft smaller than the bearing's inner ring

# ---- gears ------------------------------------------------------------------
MODULE = 1.5
PRESSURE_ANGLE = 20.0
GEAR_EFF = 0.92


@dataclass(frozen=True)
class Joint:
    name: str
    lo: float  # deg
    hi: float  # deg
    servos: tuple[int, ...]  # bus ids
    pinion: int  # teeth on the servo (0 = direct drive)
    bull: int  # teeth on the joint
    servo_sign: int  # +1 when a positive servo angle moves the joint positive

    @property
    def ratio(self) -> float:
        return self.bull / self.pinion if self.pinion else 1.0

    @property
    def twin(self) -> bool:
        return len(self.servos) == 2

    @property
    def peak_nm(self) -> float:
        eff = GEAR_EFF if self.pinion else 1.0
        return len(self.servos) * STALL_NM * self.ratio * eff

    @property
    def rated_nm(self) -> float:
        eff = GEAR_EFF if self.pinion else 1.0
        return len(self.servos) * RATED_NM * self.ratio * eff

    @property
    def max_dps(self) -> float:
        return NO_LOAD_RPM * 6.0 / self.ratio

    @property
    def servo_travel(self) -> float:
        """Servo degrees needed for the joint range; must stay below 360."""
        return (self.hi - self.lo) * self.ratio


# External gears reverse direction, hence servo_sign = -1 on geared joints.
JOINTS: tuple[Joint, ...] = (
    Joint("J1", -150.0, 150.0, (1, 2), 34, 39, -1),
    Joint("J2", -55.0, 90.0, (3, 4), 20, 47, -1),
    Joint("J3", -15.0, 145.0, (5, 6), 20, 38, -1),
    Joint("J4", -165.0, 165.0, (7,), 0, 0, +1),
    Joint("J5", -95.0, 115.0, (8,), 0, 0, +1),
    Joint("J6", -165.0, 165.0, (9,), 0, 0, +1),
)
GRIP_SERVO = 10
GRIP_PINION = 16
GRIP_STROKE = 70.0  # total jaw opening [mm]
GRIP_TRAVEL = GRIP_STROKE / 2  # per jaw


def centre_distance(z1: int, z2: int) -> float:
    return MODULE * (z1 + z2) / 2


CD_J1 = centre_distance(34, 39)
CD_J2 = centre_distance(20, 47)
CD_J3 = centre_distance(20, 38)

# Servo shaft positions. J1: (x, y) in the base frame; J2/J3: (x, z) about the axis.
J1_SHAFTS = ((0.0, CD_J1), (0.0, -CD_J1))
_x2 = 35.0
J2_SHAFTS = ((_x2, -((CD_J2**2 - _x2**2) ** 0.5)), (-_x2, -((CD_J2**2 - _x2**2) ** 0.5)))
_x3 = 14.9
J3_SHAFTS = ((-_x3, -((CD_J3**2 - _x3**2) ** 0.5)), (-CD_J3, 0.0))

HOME = (0.0, -35.0, 120.0, 0.0, 95.0, 0.0)

for _j in JOINTS:  # absolute at power-up: the whole range fits in one encoder turn
    assert _j.servo_travel < 350.0, (_j.name, _j.servo_travel)
