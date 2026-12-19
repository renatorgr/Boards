#!/usr/bin/env python3
"""
make_box.py: writes the box's STL files, its pictures and its drawing with the sizes, from wheel_imu_box.scad.
Needs OpenSCAD (2021 or later), xvfb-run (pictures on a machine without a screen) and rsvg-convert (the drawing).
Run from any folder: python3 WheelImu_Board/box/make_box.py
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later
"""
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SCAD = os.path.join(HERE, "wheel_imu_box.scad")


def openscad(out, part, *extra):
    cmd = ["openscad", "-o", out, "-D", 'part="%s"' % part, *extra, SCAD]
    if out.endswith(".png") and shutil.which("xvfb-run") and not os.environ.get("DISPLAY"):
        cmd = ["xvfb-run", "-a"] + cmd
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0 or "WARNING" in r.stderr or "ERROR" in r.stderr:
        sys.exit("openscad %s failed:\n%s" % (part, r.stderr))
    print("wrote", os.path.relpath(out, HERE))


def numbers():
    """The sizes set at the top of the .scad (name = number;) and the ones derived from them."""
    p = {}
    for m in re.finditer(r"^(\w+)\s*=\s*(-?[\d.]+)\s*;", open(SCAD).read(), re.M):
        p[m.group(1)] = float(m.group(2))
    p["CW"] = p["gap_left"] + p["board_w"] + p["gap_right"]
    p["CD"] = p["gap_front"] + p["board_d"] + p["gap_back"]
    p["H"] = p["floor_t"] + p["inner_h"]
    p["gland_z"] = p["floor_t"] + p["inner_h"] / 2
    p["ear_span"] = p["CW"] + 2 * p["wall"] + 2 * p["ear_hole_out"]
    return p


def fmt(v):
    return ("%.1f" % v).rstrip("0").rstrip(".")


def drawing(p, out_png):
    S = 7.0                          # pixels per mm
    W, Hc = 1280, 1260
    CW, CD, wall = p["CW"], p["CD"], p["wall"]
    ow, od = CW + 2 * wall, CD + 2 * wall
    ear = p["ear_len"]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="DejaVu Sans, Arial">' % (W, Hc),
           '<rect width="100%" height="100%" fill="white"/>',
           '<defs><marker id="a" markerWidth="10" markerHeight="10" refX="5" refY="5" orient="auto-start-reverse">'
           '<path d="M0,1 L10,5 L0,9 z" fill="#333"/></marker></defs>']

    def t(x, y, s, size=17, anchor="start", weight="normal", fill="#222"):
        svg.append('<text x="%.1f" y="%.1f" font-size="%d" text-anchor="%s" font-weight="%s" fill="%s">%s</text>'
                   % (x, y, size, anchor, weight, fill, s))

    def dim(x1, y1, x2, y2, label, off=0, vertical=False, at=0.5):
        svg.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#333" stroke-width="1.3" '
                   'marker-start="url(#a)" marker-end="url(#a)"/>' % (x1, y1, x2, y2))
        if vertical:
            xm, ym = x1 - 8 + off, y1 + (y2 - y1) * at
            svg.append('<text x="%.1f" y="%.1f" font-size="16" text-anchor="middle" transform="rotate(-90 %.1f %.1f)" '
                       'fill="#222">%s</text>' % (xm, ym, xm, ym, label))
        else:
            t((x1 + x2) / 2, y1 - 7 + off, label, 16, "middle")

    def leader(x1, y1, x2, y2, label, anchor="start"):
        svg.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#c0392b" stroke-width="1.3"/>' % (x1, y1, x2, y2))
        svg.append('<circle cx="%.1f" cy="%.1f" r="3" fill="#c0392b"/>' % (x1, y1))
        dx = 6 if anchor == "start" else -6
        for i, line in enumerate(label.split("\n")):
            t(x2 + dx, y2 + 5 + i * 20, line, 16, anchor)


    # ---------- top view, lid off: box x to the right, front (gland) wall at the bottom ----------
    ox, oy = 435, 140 + (od + 2 * (p["post_s"] + p["post_r"] - wall)) * S   # inside front-left corner, in pixels
    X = lambda x: ox + x * S
    Y = lambda y: oy - y * S
    t(X(CW / 2), 40, "Wheel IMU box (WheelImu_Board v0.4): sizes in mm", 26, "middle", "bold")
    t(X(CW / 2), 95, "From above, lid off", 20, "middle", "bold")
    # ears
    for side in (-1, 1):
        x0 = -wall if side < 0 else CW + wall
        xa, xb = sorted([x0, x0 + side * ear])
        svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%.1f" fill="#f6c26b" stroke="#a0522d" '
                   'stroke-width="2"/>' % (X(xa), Y(CD / 2 + p["ear_w"] / 2), (xb - xa) * S, p["ear_w"] * S,
                                           p["ear_w"] / 4 * S))
        cx = x0 + side * p["ear_hole_out"]
        r = p["ear_hole"] / 2
        svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%.1f" fill="white" stroke="#a0522d" '
                   'stroke-width="2"/>' % (X(cx - p["ear_slot"] / 2 - r), Y(CD / 2 + r), (p["ear_slot"] + 2 * r) * S,
                                           2 * r * S, r * S))
    # walls and corner posts
    posts = [(-p["post_s"], -p["post_s"]), (CW + p["post_s"], -p["post_s"]),
             (-p["post_s"], CD + p["post_s"]), (CW + p["post_s"], CD + p["post_s"])]
    for (px, py) in posts:
        svg.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#f6c26b" stroke="#a0522d" stroke-width="2"/>'
                   % (X(px), Y(py), p["post_r"] * S))
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%.1f" fill="#f6c26b" stroke="#a0522d" '
               'stroke-width="2"/>' % (X(-wall), Y(CD + wall), ow * S, od * S, (p["corner_r"] + wall) * S))
    for (px, py) in posts:
        svg.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="white" stroke="#a0522d" stroke-width="1.5"/>'
                   % (X(px), Y(py), p["lid_pilot"] / 2 * S))
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%.1f" fill="#fdf2dc" stroke="#a0522d" '
               'stroke-width="1.5"/>' % (X(0), Y(CD), CW * S, CD * S, p["corner_r"] * S))
    # board
    bx, by = p["gap_left"], p["gap_front"]
    bw, bd = p["board_w"], p["board_d"]
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#2e7d32" fill-opacity="0.85"/>'
               % (X(bx), Y(by + bd), bw * S, bd * S))
    hi = p["hole_in"]
    for hx in (hi, bw - hi):
        for hy in (hi, bd - hi):
            svg.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#f6c26b" stroke="#333"/>'
                       % (X(bx + hx), Y(by + hy), p["standoff_d"] / 2 * S))
            svg.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="white"/>' % (X(bx + hx), Y(by + hy), 1.3 * S))
    for (tx, n) in ((9.0, 2), (15.54, 2), (22.08, 4)):
        x1 = bx + tx - 1.47
        svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#3b6fd8" stroke="#1d3f8a"/>'
                   % (X(x1), Y(by + 6.6), ((n - 1) * 2.54 + 2.94) * S, 6.3 * S))
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#bbb" stroke="#555"/>'
               % (X(bx + bw - 6.8), Y(by + 24 + 4.47), 7.3 * S, 8.94 * S))
    # gland on the front wall
    gx = p["gap_left"] + p["gland_x"]
    gd = p["gland_d"]
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#888" stroke="#333"/>'
               % (X(gx - gd / 2), Y(0), gd * S, wall * S))
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#aaa" stroke="#333" stroke-dasharray="5,3"/>'
               % (X(gx - (gd + 5.5) / 2), Y(5), (gd + 5.5) * S, 5 * S))
    # dimensions
    dim(X(-wall - ear), Y(-p["post_s"] - p["post_r"]) + 60, X(CW + wall + ear), Y(-p["post_s"] - p["post_r"]) + 60,
        "%s with the ears" % fmt(ow + 2 * ear))
    dim(X(-wall - p["ear_hole_out"]), Y(CD / 2 - p["ear_w"] / 2) + 40, X(CW + wall + p["ear_hole_out"]),
        Y(CD / 2 - p["ear_w"] / 2) + 40, "slots %s apart (%s to %s)" % (fmt(p["ear_span"]),
        fmt(p["ear_span"] - p["ear_slot"] / 2), fmt(p["ear_span"] + p["ear_slot"] / 2)))
    dim(X(-wall), Y(CD + p["post_s"] + p["post_r"]) - 22, X(CW + wall), Y(CD + p["post_s"] + p["post_r"]) - 22,
        "%s (%s with the posts)" % (fmt(ow), fmt(CW + 2 * (p["post_s"] + p["post_r"]))))
    xr = X(CW + wall + ear) + 30
    dim(xr, Y(-wall), xr, Y(CD + wall), "%s (%s)" % (fmt(od), fmt(CD + 2 * (p["post_s"] + p["post_r"]))),
        off=34, vertical=True, at=0.2)
    # labels
    lx = X(-wall - ear) - 25
    leader(X(gx - gd / 2 - 1), Y(wall / 2 - wall), lx, Y(-14),
           "cable gland %s mm hole\n(M16: cable 4 to 8 mm)" % fmt(gd), "end")
    leader(X(bx + 12), Y(by + 3), lx, Y(by + 4), "screw terminals:\nwires in from the front", "end")
    leader(X(bx + hi), Y(by + bd - hi), lx, Y(by + bd + 2), "4 board screws M3 x 8\n(holes 36 x 31)", "end")
    leader(X(posts[2][0]), Y(posts[2][1]), lx, Y(CD + 14), "4 lid screws M3 x 16", "end")
    rx = X(CW + wall + ear) + 75
    leader(X(bx + bw - 3), Y(by + 24), rx, Y(by + 27),
           "USB-C: lift the board\nout to plug a cable")
    leader(X(CW + wall + p["ear_hole_out"]), Y(CD / 2), rx, Y(CD / 2 - 8), "slot for an M6 bolt\n(%s x %s mm)"
           % (fmt(p["ear_hole"] + p["ear_slot"]), fmt(p["ear_hole"])))

    # ---------- front view: the gland's wall ----------
    fy0 = Hc - 120                    # the box's bottom, in pixels
    Z = lambda z: fy0 - z * S
    t(X(CW / 2), Z(p["H"] + p["lid_t"]) - 50, "From the front (the gland's side)", 20, "middle", "bold")
    for side in (-1, 1):
        x0 = -wall if side < 0 else CW + wall
        xa, xb = sorted([x0, x0 + side * ear])
        svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#f6c26b" stroke="#a0522d" stroke-width="2"/>'
                   % (X(xa), Z(p["ear_t"]), (xb - xa) * S, p["ear_t"] * S))
        xg = x0 + side * p["gusset_l"]
        svg.append('<polygon points="%.1f,%.1f %.1f,%.1f %.1f,%.1f %.1f,%.1f" fill="#f6c26b" stroke="#a0522d" '
                   'stroke-width="1.5"/>' % (X(x0), Z(p["ear_t"]), X(xg), Z(p["ear_t"]), X(xg), Z(p["ear_t"]),
                                             X(x0), Z(p["ear_t"] + p["gusset_h"])))
    xl, xr2 = -p["post_s"] - p["post_r"], CW + p["post_s"] + p["post_r"]
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#f6c26b" stroke="#a0522d" stroke-width="2"/>'
               % (X(xl), Z(p["H"]), (xr2 - xl) * S, p["H"] * S))
    svg.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#e0e0e0" stroke="#777" stroke-width="2"/>'
               % (X(xl), Z(p["H"] + p["lid_t"]), (xr2 - xl) * S, p["lid_t"] * S))
    svg.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="white" stroke="#333" stroke-width="2"/>'
               % (X(gx), Z(p["gland_z"]), gd / 2 * S))
    dim(X(xr2) + 40, Z(0), X(xr2) + 40, Z(p["H"]), "base %s" % fmt(p["H"]), off=44, vertical=True)
    dim(X(xr2) + 95, Z(0), X(xr2) + 95, Z(p["H"] + p["lid_t"]), "with the lid %s" % fmt(p["H"] + p["lid_t"]),
        off=44, vertical=True)
    dim(X(gx) - gd / 2 * S - 40, Z(0), X(gx) - gd / 2 * S - 40, Z(p["gland_z"]), fmt(p["gland_z"]), off=-4,
        vertical=True)
    leader(X(-wall - ear / 2), Z(p["ear_t"] / 2), X(-wall - ear) - 25, Z(p["ear_t"] / 2), "ears %s thick, flat on the\n"
           "knuckle (the board lies flat)" % fmt(p["ear_t"]), "end")
    leader(X(-wall - p["gusset_l"] * 0.7), Z(p["ear_t"] + 1.5), X(-wall - ear) - 25,
           Z(p["ear_t"] + 12), "ribs %s high" % fmt(p["gusset_h"]), "end")
    leader(X(xl + 3), Z(p["H"] + p["lid_t"] / 2), X(-wall - ear) - 25, Z(p["H"] + 6),
           "lid: 2 mm silicone cord\nin its groove", "end")
    svg.append("</svg>")
    svg_path = out_png[:-4] + ".svg"
    open(svg_path, "w").write("\n".join(svg))
    subprocess.run(["rsvg-convert", "-o", out_png, svg_path], check=True)
    os.remove(svg_path)
    print("wrote", os.path.relpath(out_png, HERE))


def main():
    p = numbers()
    openscad(os.path.join(HERE, "wheel_imu_box_base.stl"), "base")
    openscad(os.path.join(HERE, "wheel_imu_box_lid.stl"), "lid")
    cx, cy = p["CW"] / 2, p["CD"] / 2
    view = ["--imgsize=1600,1200", "--colorscheme=Tomorrow", "--viewall", "--autocenter"]
    openscad(os.path.join(HERE, "wheel_imu_box.png"), "preview",
             "--camera=%g,%g,%g,%g,%g,%g" % (cx - 95, cy - 150, 140, cx, cy, 12), *view)
    openscad(os.path.join(HERE, "wheel_imu_box_inside.png"), "inside",
             "--camera=%g,%g,%g,%g,%g,%g" % (cx, cy - 40, 200, cx, cy, 0), *view)
    drawing(p, os.path.join(HERE, "wheel_imu_box_drawing.png"))


if __name__ == "__main__":
    main()
