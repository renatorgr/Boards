#!/usr/bin/env python3
"""
AiO_Micro45_IMU: the parts, nets and PCB places of a small board with an ST LSM6DSK320X IMU that plugs
into the BNO085 slot of the AgOpenGPS AiO v4.5 Micro (the Adafruit BNO085's place), on I2C.
Credits: the slot (outline, holes, pins) is the AiO v4.5 Micro's (AgOpenGPS-Official/Boards, U15 and its
headers H13 / H14); the IMU circuit follows ST's DS15060 and the wheel IMU board in this repository.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later
"""

PROJECT = "AiO_Micro45_IMU"
TITLE = "AiO_Micro45_IMU: LSM6DSK320X for the AiO BNO085 slot"
REV = "0.1"
DATE = "2026-12-18"
PAGE = "A4"

FP = {
    "lga14": ("Package_LGA", "LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y"),
    "hdr6": ("Connector_PinHeader_2.54mm", "PinHeader_1x06_P2.54mm_Vertical"),
    "c0603": ("Capacitor_SMD", "C_0603_1608Metric"),
    "c0805": ("Capacitor_SMD", "C_0805_2012Metric"),
}

POWER_NETS = {"GND": "power:GND", "+3V3": "power:+3V3"}
PARTS = {}


def add(ref, sym, fp, value, pins, sch, lcsc="", desc="", val_at=None, ref_at=None):
    """One part. sym = (library, symbol): KiCad's standard libraries, or PROJECT for the LSM6DSK320X
    that make_sch.py draws. pins = {pin number: net}; a pin left out gets a no-connect cross.
    sch = (x, y, rotation) in mm on the A4 sheet. val_at, ref_at = (dx, dy) from the symbol's origin
    for its value / reference text, where the default spot is taken."""
    PARTS[ref] = dict(ref=ref, sym=sym, fp=FP[fp], value=value, pins=pins, sch=("root",) + sch,
                      lcsc=lcsc, desc=desc, val_at=val_at, ref_at=ref_at)


C100N = dict(lcsc="C14663", desc="Capacitor 0603 100 nF")

# --- the slot's two rows, seen from the top as on the AiO's silkscreen --------------------------------
# J1 = the row VIN 3V3 GND SCL SDA INT (the AiO's H14): 3.3 V from the AiO, its I2C bus "Wire"
# (Teensy pins 18 / 19, with the AiO's 2.2 k pull-ups). 3V3 is the BNO085 board's own output: not used.
add("J1", ("Connector_Generic", "Conn_01x06"), "hdr6", "AiO H14",
    {"1": "+3V3", "3": "GND", "4": "SCL", "5": "SDA", "6": "IMU_INT1"}, (60, 90, 180),
    desc="Pin header 1x06 2.54 mm, male, soldered with its plastic under the board (into the AiO's socket H14)")
# J2 = the row BT P0 P1 RST DI CS (the AiO's H13): nothing of this board on it, it only holds the board.
add("J2", ("Connector_Generic", "Conn_01x06"), "hdr6", "AiO H13",
    {}, (60, 130, 180),
    desc="Pin header 1x06 2.54 mm, male, as J1 (into the AiO's socket H13); holds the board, no signal")

# --- the IMU on I2C: CS high = I2C, SDO/SA0 low = address 0x6A ---------------------------------------
add("U1", (PROJECT, "LSM6DSK320X"), "lga14", "LSM6DSK320X",
    {"1": "GND", "2": "GND", "3": "GND", "4": "IMU_INT1", "5": "+3V3", "6": "GND", "7": "GND",
     "8": "+3V3", "12": "+3V3", "13": "SCL", "14": "SDA"},
    (140, 100, 0), val_at=(2, 15), ref_at=(-5, -14),
    lcsc="C53025794", desc="ST LSM6DSK320XTR 6-axis IMU (gyro, +-16 g and +-32 g accel), LGA-14L 2.5x3 mm: JLCPCB fits it")
add("C1", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (105, 70, 0), **C100N)
add("C2", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (117, 70, 0), **C100N)
add("C3", ("Device", "C"), "c0805", "22uF", {"1": "+3V3", "2": "GND"}, (93, 70, 0),
    lcsc="C45783", desc="Capacitor 0805 22 uF 25 V (Samsung CL21A226MAQNNNE)")

NOTES = [
    ("Plugs into the BNO085 slot (U15, sockets H13 / H14) of the AiO v4.5 Micro, chip side up.\\n"
     "On the AiO: SJ1 on I2C-SDA0 (not RVC-RX5) and SLC bridged, as for a BNO085 on I2C.\\n"
     "The AiO has the I2C pull-ups (2.2 k) and the 3.3 V. Address 0x6A.", 30, 160),
]

# --- the PCB: the Adafruit BNO085's outline, 25.4 x 22.86 mm, two layers; (x, y, rotation), y down -----
# Seen from the top as on the AiO: the row BT..CS along the top edge, VIN..INT along the bottom edge,
# 2.54 mm in from the edges; the four holes of the Adafruit board in the corners, the IMU in the middle.
BOARD_W, BOARD_H = 25.4, 22.86
HOLES = [(2.54, 2.54), (22.86, 2.54), (2.54, 20.32), (22.86, 20.32)]      # 3.2 mm: M2.5 or M3
PCB = {
    "J2": (6.35, 2.54, 90), "J1": (6.35, 20.32, 90),
    # the IMU not turned: its X and Y axes point the same way as the Adafruit BNO085's (X along the
    # VIN..INT row towards INT, Y towards the BT..CS row), so the firmware reads it as a BNO085
    "U1": (12.7, 11.43, 0), "C1": (15.4, 11.405, 90), "C2": (9.8, 13.66, 180), "C3": (8.0, 15.5, 0),
}
AXES = (18.8, 14.4)        # where the silkscreen draws the IMU's X and Y arrows (they start here)
