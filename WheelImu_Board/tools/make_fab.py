#!/usr/bin/env python3
"""
JLCPCB fabrication files for WheelImu_Board: Gerber + drill zip, BOM and CPL (pick and place) CSVs,
PNG views of the board.
Credits: the code is Relay24_ESP32's (tools/make_fab.py), run with this board's design.py.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later

Usage: python3 make_fab.py [project folder]     (needs kicad-cli 7 and rsvg-convert; default "..")
Two BOM/CPL pairs: *_all.csv with every part, *_smd.csv without the parts that are easy to solder by
hand (the two screw terminals, the TM171 plug and the 120 ohm jumper header).
"""
import importlib.util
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
# screw terminals and TM171 plug come from other KiCad libraries than Relay24's.
F.THT_REFS = {p["ref"] for p in D.PARTS.values()
              if p["fp"][0] in ("TerminalBlock_Phoenix", "Connector_JST", "Connector_PinHeader_2.54mm")}

# JLCPCB's assembly preview of v0.2 showed where its models sit: the ESP32-C3 module by the
# middle of its pins (KiCad's anchor, the plain surface-mount rule), the JST plug by its row of pins,
# not by the middle of its body (the courtyard centre put it about 3 mm past the board's edge).
_mid = F.mid


def mid(fp, tht):
    if D.PARTS[fp.GetReference()]["fp"][0] == "Connector_JST":
        pads = list(fp.Pads())
        return (sum(p.GetPosition().x for p in pads) / len(pads) / 1e6,
                sum(p.GetPosition().y for p in pads) / len(pads) / 1e6)
    return _mid(fp, tht)


F.mid = mid

if __name__ == "__main__":
    # absolute path, so no file argument handed to the tools can start with "-" and pass as an option
    F.main(os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..")))
