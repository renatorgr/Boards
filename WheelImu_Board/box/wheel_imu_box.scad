// wheel_imu_box.scad - a 3D-printed box for the WheelImu_Board (v0.4, 43 x 38 mm) on the steering knuckle:
// a base with four standoffs for the board, one hole for a cable gland in front of the screw terminals, two ears
// with slots to bolt it to the knuckle, and a lid with a groove for a 2 mm silicone cord.
// Every size is a number below. Print in PETG or ASA (not PLA: sun and heat), 5 walls, 40 % infill or more.
// History: ../README.md changelog and the git log.
// Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later

part = "preview";        // "base", "lid", "plate" (both, ready to print), "preview" (with the board) or "inside"

// ---- the board (WheelImu_Board v0.4) ----
board_w = 43;            // along the terminals' row (USB-C on the right edge)
board_d = 38;
board_t = 1.6;
hole_in = 3.5;           // mounting holes 3.5 mm in from each edge: 36 x 31 mm apart, M3
tall    = 8.8;           // the tallest parts: the 2.54 mm screw terminals (KF128), above the board

// ---- room around the board ----
gap_left  = 3;           // to the wall on the BOOT button's side
gap_right = 4;           // to the wall on the USB-C's side
gap_back  = 3;
gap_front = 20;          // in front of the terminals: the gland's nut and the wires
standoff_h = 5;          // under the board (the terminals' pins stick out about 2 mm)
standoff_d = 7;
pilot_d    = 2.6;        // for M3 self-tapping screws (4.0 for M3 heat-set inserts)
stop_gap   = 0.3;        // L-shaped stops at the board's four corners, outside its edges, 1 mm above it
stop_t     = 1.6;
stop_l     = 6;          // along each edge (clear of the terminals, the USB-C and the BOOT button)

// ---- box ----
wall     = 3;
floor_t  = 3;
inner_h  = 23;           // floor to lid: room for an M16 gland nut (22 mm across the corners)
corner_r = 1.5;          // inside corners
fillet   = 3;            // where the corner posts meet the walls, outside

// ---- lid ----
lid_t      = 4;
lid_lip    = 2;          // the lip under the lid that keeps it in place (not on the gland's wall)
lip_w      = 1.6;
fit        = 0.4;        // gap between the lip and the walls
groove_w   = 2.1;        // groove under the lid for a 2 mm silicone cord, above the middle of the walls
groove_d   = 1.5;        // 2 mm cord in a 1.5 mm groove: squeezed 0.5 mm by the wall
lid_pilot  = 2.6;        // lid screws: M3 x 16 self-tapping into the corner posts
lid_hole   = 3.4;
lid_pilot_depth = 13;
post_r     = 3.6;        // corner posts outside the walls (the screws stay outside the seal)
post_s     = 3.2;        // post centre, out from the inside corner on both axes

// ---- cable gland ----
gland_d  = 16.2;         // hole: M16 16.2 (cable 4-8 mm), M12 12.2, PG7 12.7, PG9 15.4, M20 20.2
gland_x  = 11.5;         // from the board's left edge: in front of J2 (CAN) and J1 (12 V)
gland2   = false;        // a second hole, for a TM171's cable on J5
gland2_d = 12.2;
gland2_x = 33;

// ---- ears (bolted to the knuckle) ----
ear_t    = 5;
ear_len  = 19;           // out from the wall
ear_w    = 22;
ear_hole = 6.5;          // M6 bolts (8.5 for M8)
ear_hole_out = 10.5;     // slot centre, out from the wall
ear_slot = 4;            // slot length along the line between the two ears: drilling error
gusset_t = 3;
gusset_h = 12;
gusset_l = 8;

$fn = 64;

// ---- derived ----
CW = gap_left + board_w + gap_right;     // inside, along the terminals' row
CD = gap_front + board_d + gap_back;     // inside, front (gland) to back
H  = floor_t + inner_h;                  // the base's height
gland_z = floor_t + inner_h / 2;
posts = [[-post_s, -post_s], [CW + post_s, -post_s], [-post_s, CD + post_s], [CW + post_s, CD + post_s]];
// board holes, in box coordinates (the board's terminal edge faces the front wall)
holes = [for (x = [hole_in, board_w - hole_in], y = [hole_in, board_d - hole_in])
         [gap_left + x, gap_front + y]];
ear_span = CW + 2 * wall + 2 * ear_hole_out;   // centre to centre of the two ears' slots

echo(str("inside ", CW, " x ", CD, " x ", inner_h, " mm"));
echo(str("outside ", CW + 2 * wall, " x ", CD + 2 * wall, " x ", H + lid_t, " mm (without posts and ears)"));
echo(str("outside with posts ", CW + 2 * (post_s + post_r), " x ", CD + 2 * (post_s + post_r), " mm"));
echo(str("ear slots ", ear_span, " mm apart (", ear_span - ear_slot / 2, " to ", ear_span + ear_slot / 2, ")"));
echo(str("gland centre ", gland_z, " mm above the bottom, ", gap_left + gland_x, " mm from the inside left wall"));
echo(str("lid seal cord ", round(2 * (CW + CD + 2 * wall)), " mm"));

module cavity2d(grow = 0) {
    translate([corner_r, corner_r]) offset(r = corner_r + grow) square([CW - 2 * corner_r, CD - 2 * corner_r]);
}

module outer2d() {
    offset(r = -fillet) offset(r = fillet) union() {
        cavity2d(wall);
        for (p = posts) translate(p) circle(r = post_r);
    }
}

module ear(side) {   // side -1 = left, +1 = right
    x0 = side < 0 ? -wall : CW + wall;
    y0 = CD / 2;
    difference() {
        union() {
            hull() {
                translate([x0 - side * 1, y0 - ear_w / 2, 0]) cube([0.01, ear_w, ear_t]);
                for (dy = [-1, 1]) translate([x0 + side * (ear_len - ear_w / 4), y0 + dy * (ear_w / 4), 0])
                    cylinder(r = ear_w / 4, h = ear_t);
            }
            for (dy = [-1, 1]) {   // gussets at the ear's edges
                y = y0 + dy * (ear_w / 2 - gusset_t / 2);
                translate([0, y + gusset_t / 2, 0]) rotate([90, 0, 0]) linear_extrude(gusset_t)
                    polygon([[x0 - side * 1, 0], [x0 + side * gusset_l, 0], [x0 + side * gusset_l, ear_t],
                             [x0, ear_t + gusset_h], [x0 - side * 1, ear_t + gusset_h]]);
            }
        }
        hull() for (dx = [-ear_slot / 2, ear_slot / 2])
            translate([x0 + side * ear_hole_out + dx, y0, -1]) cylinder(d = ear_hole, h = ear_t + 2);
    }
}

module stops() {
    x0 = gap_left; y0 = gap_front; zt = floor_t + standoff_h + board_t + 1;
    for (cx = [0, 1], cy = [0, 1]) {
        sx = cx == 0 ? -1 : 1; sy = cy == 0 ? -1 : 1;
        ex = x0 + cx * board_w + sx * stop_gap; ey = y0 + cy * board_d + sy * stop_gap;
        translate([0, 0, floor_t - 0.01]) linear_extrude(zt - floor_t + 0.01) {
            translate([min(ex, ex + sx * stop_t), min(ey - sy * stop_l, ey + sy * stop_t)]) square([stop_t, stop_l + stop_t]);
            translate([min(ex - sx * stop_l, ex + sx * stop_t), min(ey, ey + sy * stop_t)]) square([stop_l + stop_t, stop_t]);
        }
    }
}

module base() {
    difference() {
        union() {
            difference() {
                linear_extrude(H) outer2d();
                translate([0, 0, floor_t]) linear_extrude(H) cavity2d();
            }
            for (h = holes) translate([h[0], h[1], floor_t - 0.01]) cylinder(d = standoff_d, h = standoff_h + 0.01);
            stops();
            ear(-1);
            ear(1);
        }
        for (h = holes) translate([h[0], h[1], floor_t - 1.5])
            cylinder(d = pilot_d, h = standoff_h + 2);
        for (p = posts) translate([p[0], p[1], H - lid_pilot_depth]) cylinder(d = lid_pilot, h = lid_pilot_depth + 1);
        translate([gap_left + gland_x, 1, gland_z]) rotate([90, 0, 0]) cylinder(d = gland_d, h = wall + 2);
        if (gland2)
            translate([gap_left + gland2_x, 1, gland_z]) rotate([90, 0, 0]) cylinder(d = gland2_d, h = wall + 2);
    }
}

module lid() {   // as it sits on the box: top face up, lip and groove underneath (z = 0 is the underside)
    difference() {
        union() {
            linear_extrude(lid_t) outer2d();
            translate([0, 0, -lid_lip]) linear_extrude(lid_lip + 0.01) difference() {
                cavity2d(-fit);
                cavity2d(-fit - lip_w);
                translate([-1, -1]) square([CW + 2, 8]);   // no lip on the gland's wall (its nut is there)
            }
        }
        translate([0, 0, -1]) linear_extrude(groove_d + 1) difference() {
            cavity2d(wall / 2 + groove_w / 2);
            cavity2d(wall / 2 - groove_w / 2);
        }
        for (p = posts) translate([p[0], p[1], -1]) cylinder(d = lid_hole, h = lid_t + 2);
    }
}

module board_dummy() {   // the board and its tall parts, to see the fit (not printed)
    translate([gap_left, gap_front, floor_t + standoff_h]) {
        color("darkgreen") difference() {
            cube([board_w, board_d, board_t]);
            for (x = [hole_in, board_w - hole_in], y = [hole_in, board_d - hole_in])
                translate([x, y, -1]) cylinder(d = 3.2, h = 3);
        }
        // screw terminals J2, J1 (2 pins) and J5 (4 pins), wire entry towards the front
        for (t = [[9.0, 2], [15.54, 2], [22.08, 4]])
            color("royalblue") translate([t[0] - 1.27 - 0.2, 0.3, board_t]) cube([(t[1] - 1) * 2.54 + 2.94, 6.3, tall]);
        color("silver") translate([board_w - 7.3 + 0.5, 24 - 4.47, board_t]) cube([7.3, 8.94, 3.2]);   // USB-C
        color("dimgray") translate([38.5, 8.6, board_t]) cube([4, 4, 3]);                              // L1
        color("black") translate([21.5, 25.5, board_t]) cube([5, 5, 0.9]);                             // ESP32-C3
    }
}

module gland_dummy(x, d) {
    color("gray") {
        translate([x, -wall, gland_z]) rotate([90, 0, 0]) cylinder(d = d + 5, h = 9, $fn = 6);
        translate([x, -wall - 9, gland_z]) rotate([90, 0, 0]) cylinder(d1 = d + 3, d2 = d - 5, h = 10);
        translate([x, 0, gland_z]) rotate([-90, 0, 0]) cylinder(d = d + 5.5, h = 5, $fn = 6);   // nut
    }
    color("black") translate([x, -wall - 15, gland_z]) rotate([90, 0, 0]) cylinder(d = d / 2.4, h = 25);  // cable
}

if (part == "base") base();
if (part == "lid") translate([0, CD, lid_t]) rotate([180, 0, 0]) lid();   // printed top face down
if (part == "plate") {
    base();
    translate([0, -CD - 2 * wall - 2 * post_s - 12, lid_t]) rotate([180, 0, 0]) translate([0, -CD, 0]) lid();
}
if (part == "preview" || part == "inside") {
    color("orange") render() base();
    board_dummy();
    gland_dummy(gap_left + gland_x, gland_d);
    if (gland2) gland_dummy(gap_left + gland2_x, gland2_d);
    if (part == "preview") color("lightgray", 0.45) translate([0, 0, H + 40]) render() lid();
}
