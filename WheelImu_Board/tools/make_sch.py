#!/usr/bin/env python3
"""
Writes the KiCad 7 schematic of WheelImu_Board from design.py, then checks it against design.py.
Credits: the drawing code is Relay24_ESP32's (tools/make_sch.py); the LM66100 symbol is
AiO_Micro45_XIAO_C3's; the LSM6DSK320X is KiCad's LSM6DSL with the pin names of ST's DS15060.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later
"""
import copy
import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)                                   # design.py: this board's
sys.path.append(os.path.join(REPO, "Relay24_ESP32", "tools"))  # sexp.py and the drawing code

import design as D  # noqa: E402
import sexp  # noqa: E402
from sexp import q  # noqa: E402

_spec = importlib.util.spec_from_file_location("relay24_sch", os.path.join(REPO, "Relay24_ESP32", "tools", "make_sch.py"))
M = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(M)

ADAPTER_LIB = os.path.join(REPO, "AiO_Micro45_XIAO_C3", "AiO_XIAO_Adapter.kicad_sym")

# KiCad 7's symbol libraries and kicad-cli: KICAD7_SYMBOL_DIR / KICAD_CLI if set, else where Linux,
# Windows and macOS put them.
for _d in (os.environ.get("KICAD7_SYMBOL_DIR", ""), M.SYMDIR, "C:/Program Files/KiCad/7.0/share/kicad/symbols",
           "/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols"):
    if _d and os.path.isdir(_d):
        M.SYMDIR = os.path.join(_d, "")
        break
KICAD_CLI = (os.environ.get("KICAD_CLI") or shutil.which("kicad-cli")
             or next((p for p in ("C:/Program Files/KiCad/7.0/bin/kicad-cli.exe",
                                  "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli") if os.path.isfile(p)),
                     "kicad-cli"))
LSM_PIN_NAMES = {"1": "SDO/SA0", "2": "SDx", "3": "SCx", "10": "OCS_AUX", "11": "SDO_AUX"}
# ESP32-C3 QFN-32 pins (datasheet, pin layout): left side top to bottom, right side, None = a gap
# four empty rows at the top and the bottom: room for the names of the pins on the top and bottom edges
ESP32C3_LEFT = [None, None, None, None, ("7", "CHIP_EN", "input"), ("15", "GPIO9", "bidirectional"), ("14", "GPIO8", "bidirectional"),
                ("6", "GPIO2", "bidirectional"), None, ("25", "GPIO18/USB_D-", "bidirectional"),
                ("26", "GPIO19/USB_D+", "bidirectional"), None, ("30", "XTAL_P", "input"),
                ("29", "XTAL_N", "output"), None, ("1", "LNA_IN", "passive"),
                ("4", "XTAL_32K_P/GPIO0", "bidirectional"), ("5", "XTAL_32K_N/GPIO1", "bidirectional"),
                None, None, None, None]
ESP32C3_RIGHT = [None, None, None, None, ("8", "GPIO3", "bidirectional"), ("9", "MTMS/GPIO4", "bidirectional"),
                 ("10", "MTDI/GPIO5", "bidirectional"), ("12", "MTCK/GPIO6", "bidirectional"),
                 ("13", "MTDO/GPIO7", "bidirectional"), ("16", "GPIO10", "bidirectional"), None,
                 ("27", "U0RXD/GPIO20", "bidirectional"), ("28", "U0TXD/GPIO21", "bidirectional"), None,
                 ("19", "SPIHD", "bidirectional"), ("20", "SPIWP", "bidirectional"), ("21", "SPICS0", "bidirectional"),
                 ("22", "SPICLK", "bidirectional"), ("23", "SPID", "bidirectional"), ("24", "SPIQ", "bidirectional"),
                 None, None]
ESP32C3_TOP = [("2", "VDD3P3", "power_in"), ("3", "VDD3P3", "power_in"), ("31", "VDDA", "power_in"),
               ("32", "VDDA", "power_in"), ("11", "VDD3P3_RTC", "power_in"), ("17", "VDD3P3_CPU", "power_in"),
               ("18", "VDD_SPI", "power_out")]


def box_symbol(name, left, right, top, bottom, half_w, rows, ref="U", datasheet="", description=""):
    """A box with named pins, in the form flat_symbol() returns: left / right = [(number, name, type) or
    None], top to bottom, 2.54 mm apart; top / bottom = pins on the top and bottom edges, left to right."""
    font = ["effects", ["font", ["size", "1.27", "1.27"]]]
    hide = ["effects", ["font", ["size", "1.27", "1.27"]], "hide"]
    half_h = 2.54 * (rows + 1) / 2
    y0 = 2.54 * (rows - 1) / 2

    def pin(num, pname, kind, x, y, ang):
        return ["pin", kind, "line", ["at", M.fmt(x), M.fmt(y), M.fmt(ang)], ["length", "2.54"],
                ["name", q(pname), copy.deepcopy(font)], ["number", q(num), copy.deepcopy(font)]]
    pins = []
    for side, x, ang in ((left, -half_w - 2.54, 0), (right, half_w + 2.54, 180)):
        for i, e in enumerate(side):
            if e:
                pins.append(pin(e[0], e[1], e[2], x, y0 - 2.54 * i, ang))
    for edge, y, ang in ((top, half_h + 2.54, 270), (bottom, -half_h - 2.54, 90)):
        for i, (num, pname, kind) in enumerate(edge):
            pins.append(pin(num, pname, kind, 2.54 * (i - (len(edge) - 1) / 2) * 2, y, ang))
    return ["symbol", q(name), ["pin_names", ["offset", "1.016"]], ["in_bom", "yes"], ["on_board", "yes"],
            ["property", q("Reference"), q(ref), ["at", M.fmt(-half_w), M.fmt(half_h + 1.27), "0"],
             ["effects", ["font", ["size", "1.27", "1.27"]], ["justify", "left"]]],
            ["property", q("Value"), q(name), ["at", "2.54", M.fmt(half_h + 1.27), "0"],
             ["effects", ["font", ["size", "1.27", "1.27"]], ["justify", "left"]]],
            ["property", q("Footprint"), q(""), ["at", "0", "0", "0"], copy.deepcopy(hide)],
            ["property", q("Datasheet"), q(datasheet), ["at", "0", "0", "0"], copy.deepcopy(hide)],
            ["property", q("ki_description"), q(description), ["at", "0", "0", "0"], copy.deepcopy(hide)],
            ["symbol", q(name + "_0_1"),
             ["rectangle", ["start", M.fmt(-half_w), M.fmt(half_h)], ["end", M.fmt(half_w), M.fmt(-half_h)],
              ["stroke", ["width", "0.254"], ["type", "default"]], ["fill", ["type", "background"]]]],
            ["symbol", q(name + "_1_1")] + pins]


def rename_units(node, old, new):
    for unit in sexp.find_all(node, "symbol"):
        unit[1] = q(str(unit[1]).replace(old + "_", new + "_", 1))


def custom_symbol(name):
    """The symbols KiCad 7's libraries lack, named 'WheelImu_Board:name' as lib_symbols wants: the
    ESP32-C3 drawn as a box with the pins of Espressif's datasheet (KiCad 7 has its footprint,
    not its symbol), the LSM6DSK320X from KiCad's LSM6DSL (same LGA-14L package and pin order), and
    the LM66100 copied from AiO_Micro45_XIAO_C3's library."""
    if name == "ESP32-C3":
        node = box_symbol(name, ESP32C3_LEFT, ESP32C3_RIGHT, ESP32C3_TOP, [("33", "GND/EPAD", "power_in")], 17.78,
                          max(len(ESP32C3_LEFT), len(ESP32C3_RIGHT)),
                          datasheet="https://www.espressif.com/sites/default/files/documentation/esp32-c3_datasheet_en.pdf",
                          description="Espressif ESP32-C3 RISC-V chip, WiFi + BLE, QFN-32 5x5 mm (FH4 / FN4: 4 MB flash inside)")
    elif name == "LSM6DSK320X":
        node = M.flat_symbol("Sensor_Motion", "LSM6DSL")
        rename_units(node, "LSM6DSL", name)
        for unit in sexp.find_all(node, "symbol"):
            for p in sexp.find_all(unit, "pin"):
                num = str(sexp.find(p, "number")[1])
                if num in LSM_PIN_NAMES:
                    sexp.find(p, "name")[1] = q(LSM_PIN_NAMES[num])
        for prop in sexp.find_all(node, "property"):
            if str(prop[1]) == "Value":
                prop[2] = q(name)
            elif str(prop[1]) == "Datasheet":
                prop[2] = q("https://www.st.com/resource/en/datasheet/lsm6dsk320x.pdf")
            elif str(prop[1]) == "ki_description":
                prop[2] = q("ST 6-axis IMU, gyro + low-g and high-g accelerometers, I2C/SPI/I3C, LGA-14L 2.5x3 mm")
    else:
        with open(ADAPTER_LIB) as f:
            top = sexp.parse(f.read())[0]
        found = {str(s[1]): s for s in sexp.find_all(top, "symbol")}
        if name not in found:
            raise SystemExit("no symbol " + name + " in " + ADAPTER_LIB)
        node = copy.deepcopy(found[name])
    node[1] = q("WheelImu_Board:" + name)
    return node


class Sheet(M.Sheet):
    """Relay24's sheet, with three changes for a small, dense sheet: a power net on a pin that points
    sideways gets a global label of the same name (sideways power symbols put their names on top of
    each other), a second power symbol of the same net within 6 mm on the same part hides its name,
    and design.py may move a part's value text (val_at)."""

    def use(self, libname, name):
        key = libname + ":" + name
        if key not in self.libsyms:
            self.libsyms[key] = custom_symbol(name) if libname == "WheelImu_Board" else M.flat_symbol(libname, name)
        return self.libsyms[key]

    def part(self, p, path):
        start = len(self.items)
        power_nets = D.POWER_NETS
        D.POWER_NETS = {}                       # Relay24's part() then draws every net as a label ...
        try:
            super().part(p, path)
        finally:
            D.POWER_NETS = power_nets
        drawn, self.items[start:] = self.items[start:], []
        placed = []
        for item in drawn:                      # ... and here the labels on up/down pins become power symbols
            if item[0] == "global_label" and str(item[1]) in power_nets:
                at = sexp.find(item, "at")
                x, y, ang = float(at[1]), float(at[2]), float(at[3])
                if ang in (90.0, 270.0):
                    net = str(item[1])
                    self.power(net, x, y, path, 0, -1 if ang == 90.0 else 1)
                    if any(n == net and abs(x - px) < 6 and abs(y - py) < 6 for n, px, py in placed):
                        for prop in sexp.find_all(self.items[-1], "property"):
                            if str(prop[1]) == "Value":
                                sexp.find(prop, "effects").append("hide")
                    placed.append((net, x, y))
                    continue
            if item[0] == "global_label" and float(sexp.find(item, "at")[3]) == 270.0:
                sexp.find(sexp.find(item, "effects"), "justify")[1] = "right"   # as KiCad writes a label pointing down
            if item[0] == "symbol":
                self.place_fields(item, p)
            self.items.append(item)

    def place_fields(self, item, p):
        """A two-pin part keeps its reference and value level: above and below it when it lies
        flat, to its right when it stands and is turned; val_at / ref_at in design.py move them where
        the default spot is taken."""
        _, sx, sy, srot = p["sch"]
        spots = {}
        pins = M.symbol_pins(self.use(*p["sym"]))
        if len(pins) == 2:
            (x1, y1), (x2, y2) = (M.rot(px, -py, srot) for _, _, px, py, _ in pins)
            if abs(x1 - x2) > abs(y1 - y2):
                spots = {"Reference": (0, -2.8, "center"), "Value": (0, 3.4, "center")}
            elif srot:
                spots = {"Reference": (2.5, -0.8, "left"), "Value": (2.5, 1.8, "left")}
        if p.get("ref_at"):
            spots["Reference"] = p["ref_at"] + ("right",)
        if p.get("val_at"):
            spots["Value"] = p["val_at"] + ("left",)
        for prop in sexp.find_all(item, "property"):
            name = str(prop[1])
            if name not in spots:
                continue
            dx, dy, just = spots[name]
            at = sexp.find(prop, "at")
            at[1], at[2], at[3] = M.fmt(sx + dx), M.fmt(sy + dy), M.fmt(90 if srot in (90, 270) else 0)
            effects = sexp.find(prop, "effects")
            effects[:] = [x for x in effects if not (isinstance(x, list) and x[0] == "justify")]
            if just != "center":
                effects.append(["justify", just])


def write_project(folder):
    """A minimal project file: KiCad fills in its defaults when it opens it."""
    with open(os.path.join(folder, D.PROJECT + ".kicad_pro"), "w") as f:
        f.write('{\n  "meta": {\n    "filename": "%s.kicad_pro",\n    "version": 1\n  }\n}\n' % D.PROJECT)


def expected_nets():
    nets = {}
    for p in D.PARTS.values():
        for num, net in p["pins"].items():
            nets.setdefault(net, set()).add((p["ref"], num))
    return nets


def check(folder):
    """Export the netlist with kicad-cli and compare it with design.py. Returns a list of problems."""
    sch = os.path.join(folder, D.PROJECT + ".kicad_sch")
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, "net.net")
        subprocess.run([KICAD_CLI, "sch", "export", "netlist", "--format", "kicadsexpr", "-o", out, sch],
                       check=True, capture_output=True)
        with open(out) as f:
            top = sexp.parse(f.read())[0]
    got = {}
    for net in sexp.find_all(sexp.find(top, "nets"), "net"):
        nodes = {(str(sexp.find(n, "ref")[1]), str(sexp.find(n, "pin")[1])) for n in sexp.find_all(net, "node")}
        got[str(sexp.find(net, "name")[1]).lstrip("/")] = nodes
    problems = []
    want = expected_nets()
    for net, pins in want.items():
        if len(pins) < 2:
            problems.append(f"net {net} has only one pin: {sorted(pins)}")
        if got.get(net) != pins:
            problems.append(f"net {net}: schematic {sorted(got.get(net, set()))}, design {sorted(pins)}")
    wired = {pin for pins in want.values() for pin in pins}
    for net, pins in got.items():
        if net not in want:
            stray = pins & wired
            if stray:
                problems.append(f"net {net} not in the design holds {sorted(stray)}")
    refs = {str(sexp.find(c, "ref")[1]) for c in sexp.find_all(sexp.find(top, "components"), "comp")}
    if refs != set(D.PARTS):
        problems.append(f"references: schematic {sorted(refs ^ set(D.PARTS))} differ from the design")
    return problems


def main(folder):
    """python3 make_sch.py [output folder]   (default: the board folder, ..)"""
    os.makedirs(folder, exist_ok=True)
    root = Sheet(D.PROJECT, "A3", D.TITLE)
    path = "/" + root.uuid
    for p in D.PARTS.values():
        root.part(p, path)
    for text, x, y in D.NOTES:
        root.text(text, x, y, 1.5)
    tmp = tempfile.mkdtemp(prefix=".make_sch-", dir=folder)   # written whole first, then swapped in
    try:
        root.write(tmp)
        write_project(tmp)
        for ext in (".kicad_sch", ".kicad_pro"):
            os.replace(os.path.join(tmp, D.PROJECT + ext), os.path.join(folder, D.PROJECT + ext))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    problems = check(folder)
    for line in problems:
        print("PROBLEM:", line)
    print(f"wrote {folder}/{D.PROJECT}.kicad_sch: {len(D.PARTS)} parts, {len(expected_nets())} nets,",
          "netlist matches the design" if not problems else f"{len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..")))
