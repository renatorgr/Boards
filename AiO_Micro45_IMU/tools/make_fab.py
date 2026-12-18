#!/usr/bin/env python3
"""
JLCPCB fabrication files for AiO_Micro45_IMU: Gerber + drill zip, BOM and CPL (pick and place) CSVs,
PNG views of the board, the schematic as PDF.
Credits: the code is Relay24_ESP32's (tools/make_fab.py), run with this board's design.py.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later

Usage: python3 make_fab.py [project folder]     (needs kicad-cli 7 and rsvg-convert; default "..")
One BOM/CPL pair, *_smd.csv: JLCPCB fits the IMU and its three capacitors; the two pin headers are
soldered by hand with their plastic UNDER the board (JLCPCB would put them on top), so the *_all
files Relay24's code also writes are removed.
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
F.THT_REFS = {p["ref"] for p in D.PARTS.values() if p["fp"][0] == "Connector_PinHeader_2.54mm"}


if __name__ == "__main__":
    # absolute path, so no file argument handed to the tools can start with "-" and pass as an option
    folder = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, ".."))
    F.main(folder)
    for kind in ("BOM", "CPL"):
        path = os.path.join(folder, "fabrication_JLCPCB", f"{kind}_{D.PROJECT}_all.csv")
        if os.path.exists(path):
            os.remove(path)
