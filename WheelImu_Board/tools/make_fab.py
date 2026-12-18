#!/usr/bin/env python3
"""
JLCPCB fabrication files for WheelImu_Board: Gerber + drill zip, BOM and CPL (pick and place) CSVs,
PNG views of the board.
Credits: the code is Relay24_ESP32's (tools/make_fab.py), run with this board's design.py.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later

Usage: python3 make_fab.py [project folder]     (needs kicad-cli 7 and rsvg-convert; default "..")
Two BOM/CPL pairs: *_all.csv with every part, *_smd.csv without the parts that are easy to solder by
hand (the three screw terminals and the 120 ohm jumper header).
"""
import csv
import importlib.util
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)                                   # design.py: this board's


import design as D  # noqa: E402

_spec = importlib.util.spec_from_file_location("relay24_fab", os.path.join(REPO, "Relay24_ESP32", "tools", "make_fab.py"))
F = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(F)
F.D = D

# Through-hole parts (CPL at the middle of the courtyard, left out of the *_smd files): this board's
# screw terminals come from another KiCad library than Relay24's.
F.THT_REFS = {p["ref"] for p in D.PARTS.values()
              if p["fp"][0] in ("TerminalBlock_Phoenix", "Connector_PinHeader_2.54mm")}

# JLCPCB's assembly preview of v0.2 showed where its models sit. Surface-mount parts go by KiCad's
# anchor. The USB-C receptacle's model sat 1.5 mm towards its opening, its legs off the pads: move it
# back by that much, along the part.
SHIFT_BY_FP = {"USB_C_Receptacle_HRO_TYPE-C-31-M-12": (0.0, -1.5)}   # mm, in the footprint's own axes
_mid = F.mid


def mid(fp, tht):
    x, y = _mid(fp, tht)
    dx, dy = SHIFT_BY_FP.get(D.PARTS[fp.GetReference()]["fp"][1], (0.0, 0.0))
    a = math.radians(fp.GetOrientationDegrees())   # KiCad turns counter-clockwise on screen, y down
    return x + dx * math.cos(a) + dy * math.sin(a), y - dx * math.sin(a) + dy * math.cos(a)


F.mid = mid

# The same preview showed the small chips' models turned against their pads: KiCad and JLCPCB start
# these packages from other sides. Added to the CPL rotation, by footprint (pin 1 on the triangle).
# Not needed for the ESP32-C3 chip and the crystal: JLCPCB's footprints of C2858491 (pin 1 top left)
# and C9010 (pin 1 bottom left) start from the same corner as KiCad's.
ROT_BY_FP = {"SOT-23": 180, "SOT-23-5": 270, "SOT-23-6": 270, "TSOT-23-6": 270, "SOT-363_SC-70-6": 270,
             "SOIC-8_3.9x4.9mm_P1.27mm": 270}


def turn_chips(folder):
    """Add ROT_BY_FP to the rotations in both CPL files written by Relay24's code."""
    for variant in ("all", "smd"):
        path = os.path.join(folder, "fabrication_JLCPCB", f"CPL_{D.PROJECT}_{variant}.csv")
        with open(path, newline="") as f:
            rows = list(csv.reader(f))
        for r in rows[1:]:
            add = ROT_BY_FP.get(D.PARTS[r[0]]["fp"][1], 0)
            if add:
                r[4] = f"{(float(r[4]) + add) % 360:.0f}"
        with open(path, "w", newline="") as f:
            csv.writer(f).writerows(rows)
        print("turned the small chips in", path)


if __name__ == "__main__":
    # absolute path, so no file argument handed to the tools can start with "-" and pass as an option
    folder = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, ".."))
    F.main(folder)
    turn_chips(folder)
