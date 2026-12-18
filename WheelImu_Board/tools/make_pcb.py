#!/usr/bin/env python3
"""
Builds the KiCad 7 PCB of WheelImu_Board from design.py with the pcbnew Python module.
Credits: the grid router (router.py) and the DRC / clean-up helpers are Relay24_ESP32's (tools/make_pcb.py).
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later

Usage: python3 make_pcb.py [project folder]   (run with the python3 that has pcbnew; default "..")
Steps: place the footprints (design.PCB), assign the nets, draw the outline and the holes, fan out the
fine-pitch IMU by formula, pour ground on both sides, route the rest with the grid router, fill the
zones, tidy dangling ends, run the DRC.
"""
import importlib.util
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
R24 = os.path.join(REPO, "Relay24_ESP32", "tools")
sys.path.insert(0, HERE)                                   # design.py: this board's
sys.path.append(R24)                                       # router.py

import pcbnew  # noqa: E402
from pcbnew import FromMM, VECTOR2I, VECTOR2I_MM, F_Cu, B_Cu  # noqa: E402

import design as D  # noqa: E402
import router  # noqa: E402

_spec = importlib.util.spec_from_file_location("relay24_pcb", os.path.join(R24, "make_pcb.py"))
M = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(M)
M.D = D                       # its DRC helpers read PROJECT from this board's design

FPDIR = next((os.path.join(d, "") for d in (os.environ.get("KICAD7_FOOTPRINT_DIR", ""), "/usr/share/kicad/footprints",
                                            "C:/Program Files/KiCad/7.0/share/kicad/footprints",
                                            "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints")
              if d and os.path.isdir(d)), "/usr/share/kicad/footprints/")
board = None
NETS = {}
SIG_W = 0.25       # signal track width
PWR_W = 0.4        # 12 V, 5 V, 3.3 V tracks (the board draws about 0.15 A)
VIA_D, VIA_DRILL = 0.6, 0.3
POWER_NETS = {"VIN_12V", "+12V", "SW", "5V_BUCK", "+5V"}   # +3V3: 0.25 mm (tens of mA; it must pass between the chip's fan-out tracks)
# where tracks may go: the whole board (no antenna: the ESP32-C3's radio is not used)
REGIONS = [(0.0, 0.0, D.BOARD_W, D.BOARD_H)]
# the small parts around the ESP32-C3: no ground via before the routing (it would box in the chip's
# lines); the top pour joins their ground pads, or main() adds a via after the fill where it does not
NEAR_CHIP = {"Y1", "C20", "C21", "C16", "C11", "C17", "C18", "C19", "C12", "LED2", "C10", "C4"}
CHIP_LOCAL = {"XTAL_P", "XTAL_N", "ESP_EN", "ESP_IO2", "LED_STATUS", "VDD_SPI"}
QFN_W = 0.2        # the ESP32-C3's fan-out tracks


def mm(x, y):
    return VECTOR2I_MM(float(x), float(y))


def track(x1, y1, x2, y2, w, layer, netname):
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(mm(x1, y1))
    t.SetEnd(mm(x2, y2))
    t.SetWidth(FromMM(w))
    t.SetLayer(layer)
    t.SetNet(NETS[netname])
    board.Add(t)
    return t


def polyline(pts, w, layer, netname):
    for a, b in zip(pts, pts[1:]):
        if a != b:
            track(a[0], a[1], b[0], b[1], w, layer, netname)


def via(x, y, netname, d=VIA_D, drill=VIA_DRILL):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(mm(x, y))
    v.SetDrill(FromMM(drill))
    v.SetWidth(FromMM(d))
    v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetLayerPair(F_Cu, B_Cu)
    v.SetNet(NETS[netname])
    board.Add(v)
    return v


def zone(netname, layer, pts, name, clearance=0.3):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNetCode(NETS[netname].GetNetCode())
    z.SetLocalClearance(FromMM(clearance))
    z.SetMinThickness(FromMM(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(FromMM(0.4))
    z.SetThermalReliefSpokeWidth(FromMM(0.5))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.SetZoneName(name)
    z.Outline().NewOutline()
    for x, y in pts:
        z.Outline().Append(FromMM(x), FromMM(y))
    board.Add(z)


def text(s, x, y, layer=pcbnew.F_SilkS, size=1.0, rot=0, thick=0.15, h="c"):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetPosition(mm(x, y))
    t.SetLayer(layer)
    t.SetTextSize(VECTOR2I(FromMM(size), FromMM(size)))
    t.SetTextThickness(FromMM(thick))
    t.SetTextAngleDegrees(rot)
    if layer == pcbnew.B_SilkS:
        t.SetMirrored(True)
    if h == "l":
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    elif h == "r":
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_RIGHT)
    board.Add(t)


def edge(x1, y1, x2, y2):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(mm(x1, y1))
    s.SetEnd(mm(x2, y2))
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetWidth(FromMM(0.1))
    board.Add(s)


def pad_pos(ref, num):
    p = board.FindFootprintByReference(ref).FindPadByNumber(str(num)).GetPosition()
    return p.x / 1e6, p.y / 1e6


# ------------------------------------------------------------------------------- build
def design_rules():
    ds = board.GetDesignSettings()
    ds.m_TrackMinWidth = FromMM(0.2)
    ds.m_ViasMinSize = FromMM(0.5)
    ds.m_MinThroughDrill = FromMM(0.3)
    ds.m_MinClearance = FromMM(0.12)
    ds.m_ViasMinAnnularWidth = FromMM(0.13)
    ds.m_CopperEdgeClearance = FromMM(0.4)
    ds.m_HoleClearance = FromMM(0.25)
    ds.m_HoleToHoleMin = FromMM(0.5)
    ds.m_SilkClearance = FromMM(0.0)
    ds.SetCopperLayerCount(2)
    nc = ds.m_NetSettings.m_DefaultNetClass
    nc.SetClearance(FromMM(0.2))
    nc.SetTrackWidth(FromMM(SIG_W))
    nc.SetViaDiameter(FromMM(VIA_D))
    nc.SetViaDrill(FromMM(VIA_DRILL))
    tb = board.GetTitleBlock()
    tb.SetTitle(D.TITLE)
    tb.SetDate(D.DATE)
    tb.SetRevision(D.REV)
    tb.SetCompany("renatorgr")


def place_parts():
    names = sorted({n for p in D.PARTS.values() for n in p["pins"].values()})
    for name in names:
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        NETS[name] = ni
    for ref, p in D.PARTS.items():
        lib, fpname = p["fp"]
        fp = pcbnew.FootprintLoad(FPDIR + lib + ".pretty", fpname)
        if fp is None:
            raise SystemExit(f"footprint {lib}:{fpname} not found")
        fp.SetReference(ref)
        fp.SetValue(p["value"])
        x, y, rot = D.PCB[ref]
        fp.SetPosition(mm(x, y))
        fp.SetOrientationDegrees(rot)
        fp.SetProperty("LCSC", p["lcsc"])
        fp.SetProperty("Description", p["desc"])
        r = fp.Reference()
        r.SetTextSize(VECTOR2I(FromMM(0.8), FromMM(0.8)))
        r.SetTextThickness(FromMM(0.12))
        r.SetVisible(False)                    # small board, dense: the silkscreen names what matters
        fp.Value().SetVisible(False)
        board.Add(fp)
        missing = set(p["pins"]) - {pad.GetNumber() for pad in fp.Pads()}
        if missing:
            raise SystemExit(f"{ref}: no pad {sorted(missing)} in {lib}:{fpname}")
        for pad in fp.Pads():
            n = p["pins"].get(pad.GetNumber())
            if n:
                pad.SetNet(NETS[n])
        if fpname.startswith("TerminalBlock_Phoenix_MPT"):
            kf128_pads(fp)
        if ref == "U5":
            thermal_vias(fp)
        if ref == "U3":
            fp.SetLocalClearance(FromMM(0.12))   # LGA-14: 0.15 mm between its own pads
    for i, (x, y) in enumerate(D.HOLES):
        fp = pcbnew.FootprintLoad(FPDIR + "MountingHole.pretty", "MountingHole_3.2mm_M3")
        fp.SetReference(f"H{i + 1}")
        fp.SetPosition(mm(x, y))
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        board.Add(fp)


def kf128_pads(fp):
    """The 2.54 mm screw terminals are Kefa KF128 (LCSC footprint CONN-TH_xP-P2.54_KF128): one row of
    pins, holes 1.3 mm, no plastic pegs. Phoenix's MPT outline fits, so keep it, open its holes to
    1.3 mm and drop its two peg holes."""
    for pad in list(fp.Pads()):
        if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
            fp.Remove(pad)
        else:
            pad.SetDrillSize(VECTOR2I(FromMM(1.3), FromMM(1.3)))


def thermal_vias(fp):
    """Five vias (0.3 / 0.6 mm, JLCPCB's standard) in the ESP32-C3's ground pad (33), between its paste
    windows, down to the bottom ground plane."""
    for dx, dy in ((0.0, 0.0), (1.25, 0.0), (-1.25, 0.0), (0.0, 1.25), (0.0, -1.25)):
        pad = pcbnew.PAD(fp)
        pad.SetNumber("33")
        pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
        pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        pad.SetSize(VECTOR2I(FromMM(0.6), FromMM(0.6)))
        pad.SetDrillSize(VECTOR2I(FromMM(0.3), FromMM(0.3)))
        pad.SetLayerSet(pad.PTHMask())
        pad.SetPos0(VECTOR2I_MM(dx, dy))            # a symmetric pattern: U5's turn changes nothing
        pad.SetPosition(fp.GetPosition() + VECTOR2I_MM(dx, dy))
        fp.Add(pad)
        pad.SetNet(NETS["GND"])


def outline():
    W, H = D.BOARD_W, D.BOARD_H
    edge(0, 0, W, 0)
    edge(W, 0, W, H)
    edge(W, H, 0, H)
    edge(0, H, 0, 0)


def imu_fanout():
    """The IMU's own pads (LGA-14, 0.5 mm apart, too close for the router), U3 turned 270: ground pads
    joined in pairs with a via, the 3.3 V pads straight into C4 and C5."""
    w = QFN_W
    p = lambda n: pad_pos("U3", n)  # noqa: E731
    (x6, y6), (x7, y7) = p(6), p(7)                     # left column: ground, ground
    polyline([(x6, y6), (x7, y7)], w, F_Cu, "GND")
    ym = (y6 + y7) / 2
    polyline([(x6, ym), (x6 - 1.09, ym)], w, F_Cu, "GND")
    via(x6 - 1.09, ym, "GND")
    c2 = pad_pos("C4", 2)
    polyline([(x6 - 1.09, ym), c2], SIG_W, F_Cu, "GND")
    x5, y5 = p(5)                                       # left column: 3.3 V into C4
    c1 = pad_pos("C4", 1)
    polyline([(x5, y5), (c1[0] + 0.3, y5), c1], SIG_W, F_Cu, "+3V3")
    x8, y8 = p(8)                                       # bottom row: 3.3 V into C5
    polyline([(x8, y8), pad_pos("C5", 1)], SIG_W, F_Cu, "+3V3")
    (x2, y2), (x3, y3) = p(2), p(3)                     # top row: ground, ground (with C17, below)
    polyline([(x2, y2), (x3, y3)], w, F_Cu, "GND")


def fan_end(pad, c):
    """Where qfn_fanout's track for this ESP32-C3 pad ends (see there)."""
    px, py = pad[0] - c[0], pad[1] - c[1]
    side = abs(px) > abs(py)
    o = py if side else px
    n = math.copysign(1.0, px if side else py)
    e = math.copysign(0.5 + 1.5 * (abs(o) - 0.25), o)
    r = 3.0 + 2.0 * abs(e - o)
    return (c[0] + n * r, c[1] + e) if side else (c[0] + e, c[1] + n * r)


def chip_links():
    """The lines from the ESP32-C3's crowded sides, by formula. Left side (top to bottom): INT1, CS, 3.3 V,
    CAN TX, CAN RX, MISO, MOSI, SCK. The IMU is turned so that its pins meet them in the same order,
    except CS, which crosses under the others on the bottom layer. CAN TX / RX and, on the right side,
    the TM171 lines drop to the bottom layer under the USB and crystal lines (the router goes on from
    there). MISO and MOSI each get a via where their neighbours are 0.75 mm away, for the pull-ups and
    BOOT. Every via sits where the tracks next to it run straight, 0.75 mm off (0.35 mm of copper gap)."""
    w = QFN_W
    c = D.PCB["U5"][:2]
    end = {pn: fan_end(pad_pos("U5", pn), c) for pn in ("9", "10", "11", "12", "13", "14", "15", "16", "27", "28")}
    p = lambda n: pad_pos("U3", n)  # noqa: E731
    # INT1: along the top of the bundle, then down onto the IMU's top-left pad
    (xa, ya), (x4, y4) = end["9"], p(4)
    polyline([(xa, ya), (x4, ya), (x4, y4)], w, F_Cu, "IMU_INT1")
    # CS: a via 1 mm out, down the bottom layer, a via beside the IMU's CS pad
    (xa, ya), (x12, y12) = end["10"], p(12)
    v1, v2 = (xa - 1.0, ya), (x12 + 1.09, y12 + 0.75)
    polyline([(xa, ya), v1], w, F_Cu, "IMU_CS")
    via(*v1, "IMU_CS")
    polyline([v1, (v1[0], v2[1]), v2], w, B_Cu, "IMU_CS")
    via(*v2, "IMU_CS")
    polyline([v2, (x12 + 0.34, y12), (x12, y12)], w, F_Cu, "IMU_CS")
    polyline([v2, pad_pos("R5", 2)], w, F_Cu, "IMU_CS")            # its pull-up, right below
    # 3.3 V (pin 11) into C17, between INT1 and MISO
    (xa, ya), c1 = end["11"], pad_pos("C17", 1)
    polyline([(xa, ya), (c1[0] + 0.25, ya), c1], SIG_W, F_Cu, "+3V3")
    # ground: the IMU's top-row pair and C17 into one via
    (x2, y2), (x3, y3) = p(2), p(3)
    g = ((x2 + x3) / 2, y2 - 0.94)
    polyline([((x2 + x3) / 2, y2), g], w, F_Cu, "GND")
    via(*g, "GND")
    polyline([pad_pos("C17", 2), g], SIG_W, F_Cu, "GND")
    # MISO, MOSI, SCK straight across into the IMU (SCK steps up 0.25 mm in front of its pad)
    (xa, ya), (x1, y1) = end["14"], p(1)
    polyline([(xa, ya), (x1, ya)], w, F_Cu, "IMU_MISO")            # ends inside the pad
    via(x1 + 1.0, ya, "IMU_MISO")
    (xa, ya), (x14, y14) = end["15"], p(14)
    polyline([(xa, ya), (x14, y14)], w, F_Cu, "IMU_MOSI")
    via(x14 + 1.34, ya, "IMU_MOSI")
    (xa, ya), (x13, y13) = end["16"], p(13)
    polyline([(xa, ya), (x13 + 0.94, ya), (x13 + 0.69, y13), (x13, y13)], w, F_Cu, "IMU_SCK")
    # CAN TX / RX: vias 0.5 mm out, down the bottom layer side by side (TX right of RX, as on U4)
    (xt, yt), (xr, yr) = end["12"], end["13"]
    polyline([(xt, yt), (xt - 0.5, yt)], w, F_Cu, "CAN_TX")
    via(xt - 0.5, yt, "CAN_TX")
    polyline([(xt - 0.5, yt), (xt + 0.25, yt + 0.75), (xt + 0.25, c[1] + 4.5)], w, B_Cu, "CAN_TX")
    polyline([(xr, yr), (xr - 0.5, yr)], w, F_Cu, "CAN_RX")
    via(xr - 0.5, yr, "CAN_RX")
    polyline([(xr - 0.5, yr), (xr - 0.5, c[1] + 4.5)], w, B_Cu, "CAN_RX")
    # the TM171's TX / RX (pins 28, 27): vias just out, down the bottom layer
    (xt, yt), (xr, yr) = end["28"], end["27"]
    polyline([(xt, yt), (xt + 0.5, yt)], w, F_Cu, "ESP_TX")
    via(xt + 0.5, yt, "ESP_TX")
    polyline([(xt + 0.5, yt), (xt + 0.5, c[1] + 4.5)], w, B_Cu, "ESP_TX")
    polyline([(xr, yr), (xr + 0.75, yr)], w, F_Cu, "ESP_RX")
    via(xr + 0.75, yr, "ESP_RX")
    polyline([(xr + 0.75, yr), (xr + 0.5, yr + 0.25), (xr + 0.5, c[1] + 4.5)], w, B_Cu, "ESP_RX")  # clear of U7's via


def usb_fanout():
    """USB-C: the two D+ pads joined in front of the pads, the two D- pads behind them (under the
    receptacle), VBUS into vias, and the vias of U7's VBUS and GND pins (its middle pins, between
    its D+ / D- lines). Positions from the footprint (pads 0.5 mm apart, see design.PCB for J6 and U7)."""
    w = SIG_W
    b6, a6, a7, b7 = (pad_pos("J6", n) for n in ("B6", "A6", "A7", "B7"))
    xin = b6[0] - 1.055                       # 0.2 mm clear of the inner end of the D- pad between
    polyline([b6, (xin, b6[1]), (xin, a6[1]), a6], w, F_Cu, "USB_DP")
    xout = a7[0] + 1.095                      # behind the outer pad ends, 0.25 mm clear of A6
    polyline([a7, (xout, a7[1]), (xout, b7[1]), b7], w, F_Cu, "USB_DN")
    xv = b6[0] - 1.355
    vb1 = pad_pos("J6", "B4")                 # A9 / B4, next to the GND pad on the U7 side
    polyline([vb1, (xv, vb1[1] - 0.25)], w, F_Cu, "VBUS")
    via(xv, vb1[1] - 0.25, "VBUS")
    vb2 = pad_pos("J6", "A4")                 # A4 / B9
    polyline([vb2, (xv, vb2[1])], w, F_Cu, "VBUS")
    via(xv, vb2[1], "VBUS")
    c = board.FindFootprintByReference("U7").GetPosition()
    cx, cy = c.x / 1e6, c.y / 1e6
    for pin, net in ((5, "VBUS"), (2, "GND")):       # the middle pins: a via just outside the part
        px, py = pad_pos("U7", pin)
        d = math.hypot(px - cx, py - cy)
        vx, vy = px + (px - cx) / d * 1.2, py + (py - cy) / d * 1.2
        polyline([(px, py), (vx, vy)], w, F_Cu, net)
        via(vx, vy, net)


def qfn_fanout():
    """The ESP32-C3's pads are 0.5 mm apart, too close for the router: a fan of 0.2 mm tracks by formula.
    Each used pad: straight out to 3.0 mm from the chip's centre, then outwards at 1 in 2 (0.45 mm
    between neighbours, 0.25 mm of copper gap) until the ends sit 0.75 mm apart on the 0.25 mm grid
    (offsets 0.5, 1.25, 2.0, 2.75 mm from the middle of the side, 3.5 to 5.0 mm out). chip_links and
    the router start from those ends."""
    fp = board.FindFootprintByReference("U5")
    c = (fp.GetPosition().x / 1e6, fp.GetPosition().y / 1e6)
    for pad in fp.Pads():
        net = pad.GetNetname()
        if pad.GetNumber() == "33" or not net:
            continue
        x, y = pad.GetPosition().x / 1e6, pad.GetPosition().y / 1e6
        ex, ey = fan_end((x, y), c)
        if abs(x - c[0]) > abs(y - c[1]):               # left / right side: the pad runs along x
            kx = c[0] + math.copysign(3.0, x - c[0])
            pts = [(x, y), (kx, y), (ex, ey)]
        else:
            ky = c[1] + math.copysign(3.0, y - c[1])
            pts = [(x, y), (x, ky), (ex, ey)]
        polyline(pts, QFN_W, F_Cu, net)
    pads = [pd for pd in fp.Pads() if pd.GetNetname() and pd.GetNumber() != "33"]
    for i, p1 in enumerate(pads):                       # neighbours of one net (3.3 V: pins 2-3, 31-32)
        for p2 in pads[i + 1:]:
            if p1.GetNetname() == p2.GetNetname() and \
                    abs((p1.GetPosition() - p2.GetPosition()).EuclideanNorm() / 1e6 - 0.5) < 0.01:
                a, b = p1.GetPosition(), p2.GetPosition()
                polyline([(a.x / 1e6, a.y / 1e6), (b.x / 1e6, b.y / 1e6)], QFN_W, F_Cu, p1.GetNetname())


def zones():
    W, H = D.BOARD_W, D.BOARD_H
    zone("GND", F_Cu, M.rect(0.5, 0.5, W - 0.5, H - 0.5), "GND top")
    zone("GND", B_Cu, M.rect(0.5, 0.5, W - 0.5, H - 0.5), "GND bottom")


def silkscreen():
    text(f"v{D.REV}", *D.VERSION_AT, size=1.0, thick=0.15)
    text("BOOT", D.PCB["SW1"][0] + 2.5, D.PCB["SW1"][1], size=0.8, thick=0.12, rot=90)
    jx, jy = pad_pos("JP1", 1)
    text("120R", jx + 2.05, jy + 1.27, size=0.8, thick=0.12, rot=90)
    ux, uy = D.PCB["U3"][:2]
    text("IMU Z up", ux + 1.5, uy + 5.45, size=0.8, thick=0.12)   # under C5 and R5
    # the three screw terminals along the bottom edge: pin names inside each block's outline, group names above it
    for ref, names in (("J2", ("H", "L")), ("J1", ("+", "-")), ("J5", ("GND", "5V", "TX", "RX"))):
        for i, name in enumerate(names):
            x, y = pad_pos(ref, i + 1)
            text(name, x, y - 1.85, size=0.8, thick=0.15)
    text("CAN", pad_pos("J2", 1)[0] - 3.2, pad_pos("J2", 1)[1] - 3.9, size=0.8, thick=0.15)
    x1, x2 = pad_pos("J1", 1)[0], pad_pos("J1", 2)[0]
    text("12V", (x1 + x2) / 2, pad_pos("J1", 1)[1] - 3.9, size=0.8, thick=0.15)
    x2, x3 = pad_pos("J5", 2)[0], pad_pos("J5", 3)[0]
    text("TM171", (x2 + x3) / 2, pad_pos("J5", 2)[1] - 3.9, size=0.8, thick=0.15)
    lx, ly = D.PCB["LED1"][:2]
    text("PWR", lx + 1.15, ly, size=0.8, thick=0.12, rot=90)
    sx, sy = D.PCB["LED2"][:2]
    text("STATUS", sx, sy + 1.35, size=0.8, thick=0.12)
    text(f"WheelImu_Board v{D.REV}  2026  renatorgr  GPL v3", D.BOARD_W / 2, D.BOARD_H - 1.4,
         layer=pcbnew.B_SilkS, size=0.8, thick=0.12)          # under the screw terminals, clear of vias


class Router(router.Router):
    """Relay24's router, with one addition for the ESP32-C3's thin slanted fan-out tracks: the router counts
    a grid cell as a track's copper up to 0.02 mm past the track's edge, and KiCad joins a track whose end
    lies inside another track, not one that only overlaps it. So a path that starts on such a cell gets a
    short stub onto the pre-drawn track's centre line."""

    def load_board(self, regions):
        super().load_board(regions)
        self.pre = {}                    # net code -> pre-drawn track segments
        for t in self.board.GetTracks():
            if not isinstance(t, pcbnew.PCB_VIA):
                a, b = t.GetStart(), t.GetEnd()
                self.pre.setdefault(t.GetNetCode(), []).append(
                    (a.x / 1e6, a.y / 1e6, b.x / 1e6, b.y / 1e6, t.GetWidth() / 1e6, self.layers_of(t)))

    def snap(self, l, x, y, netname, code, width):
        for (x1, y1, x2, y2, cx, cy, ls) in self.padboxes.get(code, ()):
            if l in ls and x1 - 0.1 <= x <= x2 + 0.1 and y1 - 0.1 <= y <= y2 + 0.1:
                return super().snap(l, x, y, netname, code, width)
        best = None
        for (x1, y1, x2, y2, w, ls) in self.pre.get(code, ()):
            if l not in ls:
                continue
            dx, dy = x2 - x1, y2 - y1
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / L2))
            px, py = x1 + t * dx, y1 + t * dy
            d = math.hypot(x - px, y - py)
            if d <= w / 2 - 0.005:
                return                           # the end is inside the track already
            if d < 0.2 and (best is None or d < best[0]):
                best = (d, px, py, min(w, width))
        if best:
            _, px, py, w = best              # as thin as the track it joins (it lies beside a neighbour's)
            self._add(netname, self.track(x, y, px, py, w, [F_Cu, B_Cu][l], netname), [l], x, y, px, py, w, code)


def dedupe():
    """Two ground pads of one part (U1's tab and pin 3) can get the same via and stub: keep one."""
    seen = set()
    for t in list(board.GetTracks()):
        if isinstance(t, pcbnew.PCB_VIA):
            key = ("v", t.GetNetCode(), t.GetPosition().x, t.GetPosition().y)
        else:
            a, b = sorted([(t.GetStart().x, t.GetStart().y), (t.GetEnd().x, t.GetEnd().y)])
            key = ("t", t.GetNetCode(), t.GetLayer(), a, b, t.GetWidth())
        if key in seen:
            board.Remove(t)
        seen.add(key)


def merge_close_vias(min_d=0.85):
    """Two vias of one net closer than min_d mm (holes under 0.5 mm apart: two ground pads side by side
    each got one): keep the first, move the track ends of the second onto it, drop the second."""
    vias = [t for t in board.GetTracks() if isinstance(t, pcbnew.PCB_VIA)]
    gone = set()
    for i, a in enumerate(vias):
        if i in gone:
            continue
        pa = a.GetPosition()
        for j in range(i + 1, len(vias)):
            b = vias[j]
            if j in gone or b.GetNetCode() != a.GetNetCode():
                continue
            pb = b.GetPosition()
            if math.hypot(pa.x - pb.x, pa.y - pb.y) / 1e6 >= min_d:
                continue
            key = (pb.x, pb.y)
            for t in board.GetTracks():
                if isinstance(t, pcbnew.PCB_VIA) or t.GetNetCode() != b.GetNetCode():
                    continue
                if (t.GetStart().x, t.GetStart().y) == key:
                    t.SetStart(pa)
                if (t.GetEnd().x, t.GetEnd().y) == key:
                    t.SetEnd(pa)
            print("  via merged:", (pb.x / 1e6, pb.y / 1e6), "->", (pa.x / 1e6, pa.y / 1e6), flush=True)
            board.Remove(b)
            gone.add(j)


def stub_to_via(p, reach=1.5):
    """A track from a lone top-side ground pad at p to the nearest ground via within reach (mm)."""
    best = None
    for t in board.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA) and t.GetNetname() == "GND":
            q = (t.GetPosition().x / 1e6, t.GetPosition().y / 1e6)
            d = math.hypot(q[0] - p[0], q[1] - p[1])
            if d <= reach and (best is None or d < best[0]):
                best = (d, q)
    if best is None:
        return False
    track(p[0], p[1], best[1][0], best[1][1], SIG_W, F_Cu, "GND")
    print("  ground stub:", p, "->", best[1], flush=True)
    return True


def router_jobs():
    """[(net, [(x, y, tht)])] in routing order, and the top-side ground pads that get a via."""
    def rank(net):
        if net in CHIP_LOCAL:
            return 0                       # the ESP32-C3's short lines to its own parts first
        if net in ("USB_DP", "USB_DN", "USB_CC1", "USB_CC2"):
            return 1                       # the 0.5 mm USB-C pads, while there is room
        if net.startswith("IMU") or net in ("CAN_TX", "CAN_RX", "ESP_RX", "ESP_TX"):
            return 2
        if net in POWER_NETS:
            return 3
        return 4
    pins_of = {}
    for ref, p in D.PARTS.items():
        for pin, net in p["pins"].items():
            pins_of.setdefault(net, set()).add((ref, pin))
    order = []
    for net, pins in pins_of.items():
        if net == "GND":
            continue
        pads = []
        for ref, pin in sorted(pins):
            fp = board.FindFootprintByReference(ref)
            for pad in fp.Pads():
                if pad.GetNumber() == pin:
                    c = pad.GetPosition()
                    pads.append((c.x / 1e6, c.y / 1e6, pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH))
                    break
        order.append((rank(net), net, pads))
    gnd = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if ref in ("U3", "U5", "U7"):
            continue                       # fanned out above / thermal vias in the pad
        if ref in NEAR_CHIP:
            continue                       # the top pour, or a via after the fill (see main)
        seen = set()
        for pad in fp.Pads():
            if pad.GetNetname() == "GND" and pad.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
                c = pad.GetPosition()
                key = (round(c.x / 1e6, 2), round(c.y / 1e6, 2))
                if key not in seen:
                    seen.add(key)
                    gnd.append(key)
    order.sort(key=lambda t: (t[0], t[1]))
    return [(net, pads) for _, net, pads in order], gnd


def main(folder):
    global board
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, D.PROJECT + ".kicad_pcb")
    M.project_settings(folder)
    board = pcbnew.CreateEmptyBoard()
    board.SetFileName(path)
    M.board = board
    design_rules()
    place_parts()
    outline()
    imu_fanout()
    usb_fanout()
    qfn_fanout()
    chip_links()
    zones()
    silkscreen()
    if os.environ.get("WHEELIMU_PLACE_ONLY"):
        board.Save(path)
        print("DRC of the placement (unconnected items are expected):", M.drc(folder)[0])
        return
    todo, gnd = router_jobs()
    r = Router(board, NETS, track, via, SIG_W, PWR_W, D.BOARD_W, D.BOARD_H)
    failed = r.run(REGIONS, todo, POWER_NETS, gnd)
    dedupe()
    merge_close_vias()
    # EN is tied to VIN: join the buck's pins 2 and 3 at the chip (the 0.25 mm grid sees them as one pad)
    track(*pad_pos("U1", 2), *pad_pos("U1", 3), PWR_W, F_Cu, "+12V")
    board.Save(path)
    print("saved", path, "router failures:", len(failed), flush=True)
    # the zone filler needs a board that belongs to a project: reload the saved file
    board = pcbnew.LoadBoard(path)
    M.board = board
    for name in list(NETS):
        NETS[name] = board.FindNet(name)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    for _ in range(3):
        lost = M.gnd_islands(board)
        if not lost:
            break
        print("isolated ground items:", lost, flush=True)
        # a pad 0.1 mm from a ground via looks joined on the router's 0.25 mm grid: draw the stub
        lost = [(p, v) for p, v in lost if not (p and not v and stub_to_via(p))]
        again = [(v or p) + (v is not None,) for p, v in lost]
        r2 = Router(board, NETS, track, via, SIG_W, PWR_W, D.BOARD_W, D.BOARD_H)
        failed += r2.run(REGIONS, [("GND", again)], POWER_NETS, [], rippable=dict(todo))
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    print("DRC:", M.remove_dangling(board, folder, path))


if __name__ == "__main__":
    main(os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..")))
