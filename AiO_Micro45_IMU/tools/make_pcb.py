#!/usr/bin/env python3
"""
Builds the KiCad 7 PCB of AiO_Micro45_IMU from design.py with the pcbnew Python module.
Credits: the code is WheelImu_Board's (tools/make_pcb.py); the grid router (router.py) and the DRC /
clean-up helpers are Relay24_ESP32's (tools/make_pcb.py).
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
PWR_W = 0.4        # the 3.3 V tracks
VIA_D, VIA_DRILL = 0.6, 0.3
POWER_NETS = {"+3V3"}
REGIONS = [(0.0, 0.0, D.BOARD_W, D.BOARD_H)]      # where tracks may go: the whole board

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


def silk_line(x1, y1, x2, y2, w=0.15):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(mm(x1, y1))
    s.SetEnd(mm(x2, y2))
    s.SetLayer(pcbnew.F_SilkS)
    s.SetWidth(FromMM(w))
    board.Add(s)


def arrow(x1, y1, x2, y2, head=0.6):
    """A silkscreen arrow from (x1, y1) to (x2, y2), the head at (x2, y2)."""
    silk_line(x1, y1, x2, y2)
    L = math.hypot(x2 - x1, y2 - y1)
    ux, uy = (x2 - x1) / L, (y2 - y1) / L
    for side in (1, -1):
        silk_line(x2, y2, x2 - head * ux + side * head * 0.6 * uy, y2 - head * uy - side * head * 0.6 * ux)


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
        if ref == "U1":
            fp.SetLocalClearance(FromMM(0.12))   # LGA-14: 0.15 mm between its own pads
    for i, (x, y) in enumerate(D.HOLES):
        fp = pcbnew.FootprintLoad(FPDIR + "MountingHole.pretty", "MountingHole_3.2mm_M3")
        fp.SetReference(f"H{i + 1}")
        fp.SetPosition(mm(x, y))
        # the Adafruit board's holes sit 3.8 mm from the end pins: the screw head (on top) clears the
        # pins' solder (2.75 mm for an M3 head, 2.9 mm to the pad), the headers' plastic is underneath;
        # drop the hole's courtyard, drawn for a washer, that overlaps the headers' courtyards
        for g in list(fp.GraphicalItems()):
            if g.GetLayer() in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
                fp.Remove(g)
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        board.Add(fp)


def outline():
    W, H = D.BOARD_W, D.BOARD_H
    edge(0, 0, W, 0)
    edge(W, 0, W, H)
    edge(W, H, 0, H)
    edge(0, H, 0, 0)


def imu_fanout():
    """LGA-14 pads 0.5 mm apart are too close for the router: short tracks out of each pad, ground
    pads joined with a via, the router starts from the ends. Offsets in the chip's own axes (the
    footprint at 0 degrees: pins 1-4 down the left side, 5-7 along the bottom, 8-11 up the right
    side, 12-14 along the top), turned with the chip (0 or 180 degrees)."""
    w = 0.2
    k = 1 if D.PCB["U1"][2] % 360 == 0 else -1
    p = lambda n: pad_pos("U1", n)  # noqa: E731

    def line(n, offsets, net):
        x, y = p(n)
        polyline([(x, y)] + [(x + k * dx, y + k * dy) for dx, dy in offsets], w, F_Cu, net)
    line(4, [(-0.85, 0.0)], "IMU_INT1")
    (x1, y1), (x2, y2), (x3, y3) = p(1), p(2), p(3)
    polyline([(x1, y1), (x3, y3)], w, F_Cu, "GND")          # SDO/SA0 (address 0x6A), SDx, SCx
    ym = (y2 + y3) / 2
    polyline([(x2, ym), (x2 - k * 1.1, ym)], w, F_Cu, "GND")
    via(x2 - k * 1.1, ym, "GND")
    (x6, y6), (x7, y7) = p(6), p(7)
    polyline([(x6, y6), (x7, y7)], w, F_Cu, "GND")
    xm = (x6 + x7) / 2
    polyline([(xm, y6), (xm, y6 + k * 1.1)], w, F_Cu, "GND")
    via(xm, y6 + k * 1.1, "GND")
    line(5, [(0.0, 0.6), (-0.75, 1.35)], "+3V3")             # VDDIO
    (x8, y8), (cx, cy) = p(8), pad_pos("C1", 1)               # VDD straight to its capacitor
    polyline([(x8, y8), (cx, y8), (cx, cy)], w, F_Cu, "+3V3")
    line(14, [(0.0, -0.6), (-0.5, -1.1)], "SDA")
    line(13, [(0.0, -1.1)], "SCL")
    line(12, [(0.0, -0.6), (0.5, -1.1)], "+3V3")             # CS high: I2C


def zones():
    W, H = D.BOARD_W, D.BOARD_H
    zone("GND", F_Cu, M.rect(0.5, 0.5, W - 0.5, H - 0.5), "GND top")
    zone("GND", B_Cu, M.rect(0.5, 0.5, W - 0.5, H - 0.5), "GND bottom")


def silkscreen():
    text(f"IMU v{D.REV}", D.BOARD_W / 2, 6.6, size=0.9, thick=0.15)
    # the IMU's axes, as the Adafruit BNO085 shows its own: X along the VIN..INT row towards INT, Y towards
    # the BT..CS row, Z up out of the board (the chip is not turned: design.py)
    assert D.PCB["U1"][2] % 360 == 0, "the axes drawn here are those of the chip at 0 degrees"
    ox, oy = D.AXES
    arrow(ox, oy, ox + 3.0, oy)
    arrow(ox, oy, ox, oy - 3.0)
    text("X", ox + 2.6, oy + 1.0, size=0.8, thick=0.12)
    text("Y", ox - 0.9, oy - 2.6, size=0.8, thick=0.12)
    text("Z up", ox + 1.4, oy + 2.1, size=0.8, thick=0.12)
    # the pins' names as on the AiO's silkscreen, inside the rows (the headers' plastic is underneath)
    for ref, names, dy in (("J1", ("VIN", "3V3", "GND", "SCL", "SDA", "INT"), -2.0),
                           ("J2", ("BT", "P0", "P1", "RST", "DI", "CS"), 2.0)):
        for i, name in enumerate(names):
            x, y = pad_pos(ref, i + 1)
            text(name, x, y + dy, size=0.8, thick=0.12)
    for i, line in enumerate((f"{D.PROJECT} v{D.REV}", "for the BNO085 slot", "2026 renatorgr GPL v3")):
        text(line, D.BOARD_W / 2, D.BOARD_H / 2 - 1.5 + 1.5 * i, layer=pcbnew.B_SilkS, size=0.8, thick=0.12)


Router = router.Router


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
        if net in ("SCL", "SDA", "IMU_INT1"):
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
        if ref == "U1":
            continue                       # fanned out above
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
    zones()
    silkscreen()
    if os.environ.get("PLACE_ONLY"):
        board.Save(path)
        print("DRC of the placement (unconnected items are expected):", M.drc(folder)[0])
        return
    todo, gnd = router_jobs()
    r = Router(board, NETS, track, via, SIG_W, PWR_W, D.BOARD_W, D.BOARD_H)
    failed = r.run(REGIONS, todo, POWER_NETS, gnd)
    dedupe()
    merge_close_vias()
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
