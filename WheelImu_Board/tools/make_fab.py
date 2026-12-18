#!/usr/bin/env python3
"""
JLCPCB fabrication files for WheelImu_Board: Gerber + drill zip, BOM and CPL (pick and place) CSVs,
PNG views of the board.
Credits: the code is Relay24_ESP32's (tools/make_fab.py), run with this board's design.py.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later

Usage: python3 make_fab.py [project folder]     (needs kicad-cli 7 and rsvg-convert; default "..")
Two BOM/CPL pairs: *_all.csv with every part, *_smd.csv without the parts that are easy to solder by
hand (the two screw terminals, the TM171 socket and the 120 ohm jumper header).
"""
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)                                   # design.py: this board's

import pcbnew  # noqa: E402

import design as D  # noqa: E402

_spec = importlib.util.spec_from_file_location("relay24_fab", os.path.join(REPO, "Relay24_ESP32", "tools", "make_fab.py"))
F = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(F)
F.D = D

# KiCad anchors these two away from the middle of the part (the ESP32-C3 module on its pin rows, the
# TO-263 on its tab); JLCPCB places a part by the middle of its body: the CPL gets the middle of the
# footprint's outline on the Fab layer for them.
BODY_CENTRE = {"U1", "U5"}
_mid = F.mid


def mid(fp, tht):
    if fp.GetReference() not in BODY_CENTRE:
        return _mid(fp, tht)
    box = None
    for item in fp.GraphicalItems():
        if item.GetLayer() == pcbnew.F_Fab and isinstance(item, pcbnew.FP_SHAPE):
            bb = item.GetBoundingBox()
            if box is None:
                box = bb
            else:
                box.Merge(bb)
    c = box.GetCenter()
    return c.x / 1e6, c.y / 1e6


F.mid = mid

if __name__ == "__main__":
    # absolute path, so no file argument handed to the tools can start with "-" and pass as an option
    F.main(os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..")))
