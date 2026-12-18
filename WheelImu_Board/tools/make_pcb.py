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
POWER_NETS = {"VIN_12V", "+12V", "SW", "5V_BUCK", "+5V", "+3V3"}
# where tracks may go: the whole board but the antenna keep-out of U5 (its footprint's rule area)
_U5X = D.PCB["U5"][0]
KEEPOUT = (_U5X - 14.2, 0.0, _U5X + 14.2, 6.3)
REGIONS = [(0.0, KEEPOUT[3], D.BOARD_W, D.BOARD_H), (0.0, 0.0, KEEPOUT[0], KEEPOUT[3]),
           (KEEPOUT[2], 0.0, D.BOARD_W, KEEPOUT[3])]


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
    """The module's ground pad has 13 vias of 0.2 mm 0.55 mm apart; JLCPCB's standard via is 0.3 mm
    and holes need 0.5 mm between them: keep the six 1.1 mm apart and make them 0.3 / 0.6 mm."""
    c = fp.GetPosition()
    for pad in list(fp.Pads()):
        if pad.GetNumber() != "19" or pad.GetAttribute() != pcbnew.PAD_ATTRIB_PTH:
            continue
        dx = round((pad.GetPosition().x - c.x) / 1e6, 2)
        if abs(dx - 0.41) < 0.02 or abs(dx - 1.51) < 0.02:
            fp.Remove(pad)
        else:
            pad.SetDrillSize(VECTOR2I(FromMM(0.3), FromMM(0.3)))
            pad.SetSize(VECTOR2I(FromMM(0.6), FromMM(0.6)))


def outline():
    W, H = D.BOARD_W, D.BOARD_H
    edge(0, 0, W, 0)
    edge(W, 0, W, H)
    edge(W, H, 0, H)
    edge(0, H, 0, 0)


def imu_fanout():
    """LGA-14 pads 0.5 mm apart are too close for the router: short tracks out of each pad, ground
    pads joined in pairs with a via, the router starts from the ends."""
    w = 0.2
    p = lambda n: pad_pos("U3", n)  # noqa: E731
    x1, y1 = p(1)
    polyline([(x1, y1), (x1 - 0.85, y1)], w, F_Cu, "IMU_MISO")
    x4, y4 = p(4)
    polyline([(x4, y4), (x4 - 0.85, y4)], w, F_Cu, "IMU_INT1")
    (x2, y2), (x3, y3) = p(2), p(3)
    polyline([(x2, y2), (x3, y3)], w, F_Cu, "GND")
    ym = (y2 + y3) / 2
    polyline([(x2, ym), (x2 - 1.1, ym)], w, F_Cu, "GND")
    via(x2 - 1.1, ym, "GND")
    (x6, y6), (x7, y7) = p(6), p(7)
    polyline([(x6, y6), (x7, y7)], w, F_Cu, "GND")
    xm = (x6 + x7) / 2
    polyline([(xm, y6), (xm, y6 + 1.1)], w, F_Cu, "GND")
    via(xm, y6 + 1.1, "GND")
    x5, y5 = p(5)
    polyline([(x5, y5), (x5, y5 + 0.6), (x5 - 0.75, y5 + 1.35)], w, F_Cu, "+3V3")
    x8, y8 = p(8)
    polyline([(x8, y8), (x8 + 0.85, y8)], w, F_Cu, "+3V3")
    x14, y14 = p(14)
    polyline([(x14, y14), (x14, y14 - 0.6), (x14 - 0.5, y14 - 1.1)], w, F_Cu, "IMU_MOSI")
    x13, y13 = p(13)
    polyline([(x13, y13), (x13, y13 - 1.1)], w, F_Cu, "IMU_SCK")
    x12, y12 = p(12)
    polyline([(x12, y12), (x12, y12 - 0.6), (x12 + 0.5, y12 - 1.1)], w, F_Cu, "IMU_CS")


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


def zones():
    W, H = D.BOARD_W, D.BOARD_H
    zone("GND", F_Cu, M.rect(0.5, 0.5, W - 0.5, H - 0.5), "GND top")
    zone("GND", B_Cu, M.rect(0.5, 0.5, W - 0.5, H - 0.5), "GND bottom")


def silkscreen():
    text(f"v{D.REV}", 10.4, 2.6, size=1.0, thick=0.15)
    text("BOOT", D.PCB["SW1"][0] + 2.5, D.PCB["SW1"][1], size=0.8, thick=0.12, rot=90)
    jx, jy = pad_pos("JP1", 1)
    text("120R", jx + 2.05, jy + 1.27, size=0.8, thick=0.12, rot=90)
    ux, uy = D.PCB["U3"][:2]
    text("IMU Z up", ux, uy - 3.2, size=0.8, thick=0.12)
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
    text("PWR", lx + 0.75, ly + 1.9, size=0.8, thick=0.12)
    sx, sy = D.PCB["LED2"][:2]
    text("STATUS", sx - 1.7, sy - 2.6, size=0.8, thick=0.12)
    text(f"WheelImu_Board v{D.REV}  2026  renatorgr  GPL v3", D.BOARD_W / 2, D.BOARD_H / 2,
         layer=pcbnew.B_SilkS, size=1.0, thick=0.15)


class Router(router.Router):
    """Relay24's router, with no top-layer tracks under the ESP32-C3 module's body (only its pads
    and its ground pad there; the bottom layer is free)."""
    def load_board(self, regions):
        super().load_board(regions)
        x, y = D.PCB["U5"][:2]
        ix1, iy1, ix2, iy2 = self._span(x - 7.6, 0.0, x + 7.6, y + 7.2)
        top = self.owner[0, iy1:iy2 + 1, ix1:ix2 + 1]
        top[top == 0] = router.EDGE
        self.static = (self.owner.copy(), self.halo_s.copy(), self.halo_p.copy())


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
        if net in ("USB_DP", "USB_DN", "USB_CC1", "USB_CC2"):
            return 0                       # the 0.5 mm USB-C pads first, while there is room
        if net.startswith("IMU"):
            return 1
        if net in POWER_NETS:
            return 2
        return 3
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
