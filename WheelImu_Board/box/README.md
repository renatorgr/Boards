# Wheel IMU box

A 3D-printed box for the [wheel IMU board](../README.md) (v0.4, 43 × 38 mm) on the steering knuckle:

- a **base** with four standoffs for the board and a stop at each of its corners;
- one **hole for a cable gland** in the front wall, in front of the screw terminals;
- two **ears** with slots, to bolt the box to the knuckle;
- a **lid** with a groove for a 2 mm silicone cord, held by four screws outside the seal.

![The box, the board inside and the lid lifted](wheel_imu_box.png)

![The sizes](wheel_imu_box_drawing.png)

![Inside, from above](wheel_imu_box_inside.png)

| File | What |
|---|---|
| `wheel_imu_box_base.stl`, `wheel_imu_box_lid.stl` | the two parts, ready to slice (the lid upside down, as it prints) |
| `wheel_imu_box.scad` | the model in [OpenSCAD](https://openscad.org/). Every size is a number at the top of the file. |
| `make_box.py` | writes the STL files, the pictures and the drawing from the `.scad` |
| `wheel_imu_box*.png` | the pictures above |

## Sizes as set

- Outside 56 × 67 × 30 mm with the lid (63.6 × 74.6 mm over the corner posts), 94 mm wide over the ears.
- Inside 50 × 61 × 23 mm. The board sits 5 mm above the floor, 20 mm behind the front wall: room for the gland's nut
  and the wires. Its tallest parts, the screw terminals, stand 8.8 mm above the board.
- The four M3 screws hold the board. L-shaped stops at its corners (0.3 mm from its edges, 1 mm above it) put it in
  place and keep it from shifting sideways.
- Walls and floor 3 mm, lid 4 mm.
- Cable gland hole 16.2 mm (M16), its centre 14.5 mm above the bottom, in front of J2 (CAN) and J1 (12 V).
- Ears 5 mm thick, flush with the bottom, with two ribs each. Slots for M6 bolts, 77 mm apart (75 to 79 mm).

## What you need

| Part | How many |
|---|---|
| Cable gland **M16 × 1.5**, nylon, IP68, for a cable of 4 to 8 mm, with its nut | 1 |
| Cable: **4 cores**, round, 4 to 8 mm (CAN H, CAN L, 12 V, GND). Best two twisted pairs: CAN H with CAN L, 12 V with GND | as long as needed |
| Screws **M3 × 8** for the board (self-tapping for plastic, or plain M3 with heat-set inserts: see below) | 4 |
| Screws **M3 × 16** for the lid | 4 |
| **Silicone cord 2 mm** (O-ring cord) for the lid | 25 cm |
| Bolts **M6** with washers, for the ears | 2 |

## Printing

- **PETG or ASA**, not PLA: PLA goes soft in the sun.
- The base with the floor on the bed, the lid with its top face on the bed (as the STL files are). No supports.
- 0.2 mm layers, **5 walls** (perimeters), 40 % infill or more. Strong ears and a stiff floor keep the IMU still.
- The gland's hole is printed as a bridge: if its top sags, clean it with a knife or a 16 mm drill.

## Putting it together

1. The gland through the hole from outside, its rubber ring against the wall, the nut tightened inside (turn it so
   a flat faces the floor if a corner touches). The plain hole needs no thread: the wall is 3 mm thin so that the
   gland's thread (about 8 mm) takes the wall and the nut.
2. Pass the cable through the gland. Strip it so that the wires reach the terminals with **5 cm to spare** inside the
   box: the board can then be lifted out to plug the USB-C (it faces a wall, so a cable does not fit in the box).
3. Wires into the terminals: CAN H and CAN L into J2, 12 V and GND into J1 (as marked on the board).
4. The board on its standoffs, the terminals towards the gland, with the four M3 × 8 screws.
5. Tighten the gland on the cable.
6. Press the silicone cord into the lid's groove, all the way round, the two ends cut square and touching.
7. The lid on, the four M3 × 16 screws a little at a time, crosswise, until the lid sits on the walls. Not harder:
   the plastic threads strip.

The board's LEDs cannot be seen with the lid on: the AiO's web page shows the node's state.

## Fitting it on the knuckle

- **Flat:** the bottom of the box on a flat place, so the board lies flat (either face up). Never on its side.
- **Rigid:** no rubber, no foam under it. The IMU must turn with the wheel and nothing else.
- **Two M6 bolts** through the ears. The slots take holes from 75 to 79 mm apart.
- **Do not weld or drill the knuckle:** it holds the wheel. Use bolts that are already there (a cover, the steering arm)
  with a small steel plate or angle, 3 to 4 mm, and bolt the box onto the plate.
- The cable with slack for full lock both ways and for the axle's swing, tied along the steering's hoses.
- Away from the hot hydraulic lines if you can.
- A printed box with a cord seal and a gland keeps out rain and mud. Do not aim a pressure washer at the lid's edge or at
  the gland.

## Changing it

Open `wheel_imu_box.scad` in OpenSCAD (free), change a number at the top, then set `part` to `"base"` or `"lid"`,
render (F6) and export the STL (File > Export). Or run `python3 make_box.py`, which also redraws the pictures. The
numbers people change most:

| What | Number | Set to |
|---|---|---|
| Another gland | `gland_d` | M12 12.2, PG7 12.7, PG9 15.4, M16 16.2, M20 20.2 (an M20 needs `inner_h = 28` for its nut) |
| A second gland, for a TM171's cable on J5 | `gland2 = true` | an M12 hole beside the first one (`gland2_d`) |
| M8 bolts in the ears | `ear_hole` | 8.5 |
| Heat-set inserts for the board screws | `pilot_d` | 4.0 (M3 inserts, put in with a soldering iron) |
| A thicker silicone cord | `groove_w`, `groove_d` | the cord + 0.1 mm wide, 3/4 of the cord deep |

## Credits

Written 2026 by Claude (Anthropic) for renatorgr. GPL v3 or later, as the board.
