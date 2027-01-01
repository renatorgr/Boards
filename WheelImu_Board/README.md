# Wheel IMU board

A small board for the box of the **wheel IMU node** ([`Firmware/WheelImu_Node`](../Firmware/WheelImu_Node), its program) on
the steered wheel's knuckle.

- An **ESP32-C3 chip** (ESP32-C3FH4, 5 × 5 mm, the flash inside) is soldered on the board by JLCPCB. It uses the
  same GPIOs as a XIAO ESP32-C3 for CAN and the TM171. A **USB-C** on the board programs it.
- It reads an **ST LSM6DSK320X** IMU soldered beside it, the cheap IMU chriskinal is testing for AgOpenWeb.
- It puts the yaw on the AiO board's **CAN bus**, fed from the tractor's **12 V**.
- A **TM171** can be wired to the board on a short cable, beside it on the knuckle. The program uses it instead of the
  board's IMU when it sends at power-up.

**Status: schematic and PCB drawn (v0.4, 43 × 38 mm, about the size of a TM171), with the files for JLCPCB.**
Nothing ordered or tried yet. The part numbers are JLCPCB's (LCSC), but their stock was not checked: JLCPCB's site
cannot be reached from where this was drawn.

## Changelog

One row per day, in short; the details are in the sections below. Older changes are in the git history.

| Date | What changed |
|---|---|
| 19 Dec 2026 | A 3D-printed box (OpenSCAD): standoffs, an M16 cable gland in front of the terminals, two ears for M6 bolts on the knuckle, a lid with a silicone cord; [the box](#the-box). |
| 18 Dec 2026 | v0.1 85 × 55 mm; v0.2 52 × 38 (small buck); v0.3 48.5 × 38 (2.54 mm terminals); v0.4 43 × 38: the bare ESP32-C3 chip instead of the module, IMU SPI pins in the order of the IMU's; JLCPCB files; [PCB](#pcb), [pins](#esp32-c3-pins). |

## Schematic

![Schematic](WheelImu_Board_schematic.png)

The same as a PDF: [`WheelImu_Board_schematic.pdf`](WheelImu_Board_schematic.pdf). KiCad 7 opens
`WheelImu_Board.kicad_pro`.

## What is on the board

- **12 V in (J1):** D1 against reversed wires, D2 against spikes, U1 buck to 5 V. U1 is a Diodes AP63205, a buck
  in a small 6-pin package (TSOT-23-6) with its switch inside (2 A, takes up to 32 V), wired as its datasheet
  shows: L1 4.7 µH, C1 10 µF 50 V in, C2 and C14 22 µF out. The board needs about 0.15 A, so it runs cool. LED1
  lights when the 12 V is there.
- **Two "ideal diodes" (LM66100):** U2 lets the buck feed the board's 5 V, U8 lets the USB-C feed it. The higher one
  feeds the board and nothing flows back into the other. So on the bench the USB-C alone runs the whole board, CAN and
  TM171 included. The same part as the XIAO adapter board.
- **3.3 V (U6, ME6211):** from the 5 V, for the ESP32-C3, the IMU and the CAN chip's logic side. A regulator made to
  work with ceramic capacitors (the common AMS1117 wants a tantalum one to stay steady).
- **The ESP32-C3 chip (U5):** ESP32-C3FH4, QFN-32 5 × 5 mm, 4 MB flash inside. No module: the node has no WiFi, so it
  needs no antenna, and the chip alone is much smaller. Wired as Espressif's schematic checklist asks: Y1 40 MHz
  crystal (±10 ppm) with C20 and C21, 100 nF at each supply pin (C11, C16, C17, C18), 1 µF at VDD_SPI (C19), 22 µF
  near it (C10), R9 and C12 on EN, GPIO2, GPIO8 and GPIO9 held high at start-up (R10, R6, R8). Left out, as the
  radio is not used: the antenna and its matching parts, the filter on VDD3P3. SW1 is BOOT. No RESET button:
  unplugging the board does the same. JLCPCB must solder it (pins under the chip).
- **USB-C (J6):** the ESP32-C3's own USB (GPIO18 / GPIO19), so a plain cable programs it, as with the XIAO. R11 and R12
  ask any charger or PC for 5 V; U7 protects the data lines against static.
- **The IMU (U3):** on SPI, 3.3 V. Wired as on chriskinal's breakout: "mode 1", the auxiliary pins not used. R5, R6 and
  R8 hold CS, MISO and MOSI high while the ESP32-C3 starts.
- **CAN (U4, TJA1051T/3):** the AiO board's CAN3 (AmpSeal 16 CAN H, 17 CAN L), the Keya's pins, 250 kbit/s. Its bus pins
  take ±58 V, so a wrong wire on the tractor does not kill it. D4 against static. JP1 puts 120 Ω across the bus.
- **TM171 terminal (J5):** a 4-pin screw terminal, the same kind as J1 and J2: GND, 5V, TXD, RXD (one GND wire is
  enough); 1 kΩ in each signal line. The TM171 sits beside the board on a short cable. A
  BNO085 fits here too ([how](../Firmware/WheelImu_Node/README.md#bno085)).

## ESP32-C3 pins

Each pin is the one a XIAO ESP32-C3 has behind its D pin, and the CAN and TM171 pins are the ones of the first test node
(a XIAO in a box). The program is [`Firmware/WheelImu_Node`](../Firmware/WheelImu_Node) (`WheelImu_Node.bin`).

The IMU's SPI pins are new in v0.4: MISO, MOSI and SCK are GPIO8, GPIO9 and GPIO10 in another order than the XIAO's
labels (SCK, MISO, MOSI). The ESP32-C3 can put SPI on any pins, and this order is the IMU's own, so the three lines
reach it without crossing. The node program (v2) reads the LSM6DSK320X on these pins, with the chip's I2C switched off.

| GPIO | Goes to | XIAO C3 pin |
|---|---|---|
| GPIO2 | free, held high by R10 (a strapping pin) | D0 |
| GPIO3 | status LED (LED2) | D1 |
| GPIO4 | IMU INT1 | D2 |
| GPIO5 | IMU CS | D3 |
| GPIO6 | CAN TX (TJA1051 TXD) | D4 |
| GPIO7 | CAN RX (TJA1051 RXD) | D5 |
| GPIO21 | TM171 RXD (settings only) | D6 |
| GPIO20 | TM171 TXD (its data) | D7 |
| GPIO8 | IMU MISO (SDO), held high by R6 (a strapping pin) | D8 |
| GPIO9 | IMU MOSI (SDA), BOOT button, held high by R8 | D9 |
| GPIO10 | IMU SCK (SCL) | D10 |
| GPIO18, GPIO19 | USB-C D−, D+ | (the XIAO's USB-C) |
| GPIO0, GPIO1 | free | |
| EN | R9, C12 (no RESET button) | |

**To program it:** plug the USB-C into the PC and load the `.bin` as for a XIAO. If the PC does not see it, unplug it,
hold BOOT, plug it in again, let go of BOOT, and try again.

## Parts

| Ref | Part | LCSC | Note |
|---|---|---|---|
| J1 | Screw terminal 2 pins 2.54 mm KF128-2.54-2P (wires up to 0.5 mm²) | C474920 | 12 V switched with the ignition (2 A fuse in the wire), GND of the AiO board |
| D1 | Schottky B5819W, 1 A 40 V, SOD-123 | C8598 | reverse polarity protection |
| D2 | TVS SMAJ18A, 18 V standoff, 400 W, SMA (Littelfuse) | C148219 | spikes from the tractor |
| C1 | Capacitor 1206 10 µF 50 V (Samsung CL31A106KBHNNNE) | C13585 | buck input |
| C15, C13 | Capacitor 0603 100 nF | C14663 | buck input; buck boot capacitor |
| U1 | Diodes AP63205WU-7, buck 5 V 2 A, TSOT-23-6 | C2071056 | input 3.8 V to 32 V |
| L1 | Power inductor 4.7 µH 2 A, 4x4x3 mm (Sunlord SWPA4030S4R7MT) | C57269 | |
| C2, C14 | Capacitor 0805 22 µF 25 V (Samsung CL21A226MAQNNNE) | C45783 | buck output |
| R1, LED1 | 1 kΩ 0603, green LED 0603 | C21190, C965805 | 12 V present (from the buck's 5 V, about 3 mA) |
| U2, U8 | TI LM66100DCKR ideal diode, SC-70-6 | C2869734 | CE tied to VOUT; U2 the buck, U8 the USB-C |
| C3, C6, C9 | Capacitor 0805 22 µF 25 V (Samsung CL21A226MAQNNNE) | C45783 | the same part as C2, C10, C14 |
| U6 | Microne ME6211C33M5G-N regulator 3.3 V 500 mA, SOT-23-5 | C82942 | 5 V to 3.3 V, stable with ceramic capacitors |
| C10 | Capacitor 0805 22 µF 25 V (Samsung CL21A226MAQNNNE) | C45783 | 3.3 V, near the chip |
| U5 | Espressif ESP32-C3FH4, QFN-32 5x5 mm, 4 MB flash inside | C2858491 | the node's computer (also fits: ESP32-C3FN4 C5143572, ESP32-C3FH4AZ C20417906) |
| Y1 | Crystal 40 MHz 15 pF ±10 ppm, SMD 3225 (YXC X322540MPB4SI) | C9010 | the ESP32-C3's clock |
| C20, C21 | Capacitor 0603 22 pF C0G | C1653 | the crystal's load |
| R9, R10 | 10 kΩ 0603 | C25804 | EN pull-up; GPIO2 held high |
| C12, C19 | Capacitor 0603 1 µF (Samsung CL10A105KB8NNNC) | C15849 | EN delay at power-up; VDD_SPI |
| C11, C16, C17, C18 | Capacitor 0603 100 nF | C14663 | at the chip's supply pins (VDD3P3, VDDA, VDD3P3_RTC, VDD3P3_CPU) |
| SW1 | Tactile switch 3x2.5 mm SMD (Omron B3U-1000P) | C231329 | BOOT (a pen tip presses it) |
| J6 | USB-C receptacle 16 pins (HRO TYPE-C-31-M-12) | C165948 | program it, 5 V on the bench |
| R11, R12 | 5.1 kΩ 0603 | C23186 | CC1, CC2: ask for 5 V |
| U7 | ST USBLC6-2SC6, SOT-23-6 | C7519 | static on the USB lines |
| R2, LED2 | 1 kΩ 0603, yellow LED 0603 | C21190, C965802 | status, driven by GPIO3 |
| U3 | ST LSM6DSK320XTR IMU, LGA-14L 2.5x3 mm | C53025794 | JLCPCB fits it (not hand-solderable) |
| C4, C5, C7, C8 | Capacitor 0603 100 nF | C14663 | |
| R5, R6, R8 | 10 kΩ 0603 | C25804 | CS, MISO, MOSI held high at start-up |
| U4 | NXP TJA1051T/3 CAN transceiver, SOIC-8 | C58988 | |
| D4 | Nexperia PESD2CAN, SOT-23 | C75176 | static on CAN H / CAN L |
| R7 | 120 Ω 0805 1 % | C17437 | CAN termination, in with JP1 |
| JP1 | Pin header 1x2 2.54 mm (PZ254-1-02-Z-8.5) | C2894925 | jumper on = 120 Ω at this end |
| J2 | Screw terminal 2 pins 2.54 mm KF128-2.54-2P (wires up to 0.5 mm²) | C474920 | CAN H, CAN L |
| J5 | Screw terminal 4 pins 2.54 mm KF128-2.54-4P | C474922 | TM171: GND, 5V, TXD, RXD. Two 2-pin ones side by side do the same |
| R3, R4 | 1 kΩ 0603 | C21190 | TM171 TXD to GPIO20, GPIO21 to TM171 RXD |

Most of the others are the parts of Relay24_ESP32, the XIAO adapter board and the AiO v26 Micro.

## PCB

![PCB, top](pcb_top.png)

43 × 38 mm, two layers, 1.6 mm, every part on the top side. The bottom is a ground plane with a few tracks:
[`pcb_bottom.png`](pcb_bottom.png). The first drawing (v0.1) was 85 × 55 mm, too big for a knuckle; half of it was
the old LM2596 buck. v0.2 (52 × 38 mm) has a small buck, smaller diodes and plugs, and the TM171 on a cable instead of
on the board. v0.3 (48.5 × 38 mm) has the 2.54 mm screw terminals (Kefa KF128, wires up to 0.5 mm², enough for CAN,
the 12 V of this small board and the TM171) and a 3 × 2.5 mm BOOT button (Omron B3U). v0.4 is 5.5 mm shorter again:
the 18 × 20 mm module is now the bare ESP32-C3 chip (5 × 5 mm) with its crystal and capacitors.

- **Top, in the middle:** the ESP32-C3 chip, turned so that its SPI and CAN pins face left and its USB, TM171 and
  crystal pins face right. Its pins are 0.5 mm apart, so the first millimetres of each track are drawn by
  `make_pcb.py` (thin 0.2 mm tracks fanning out), then the router goes on. Five vias in its ground pad.
- **Left of the chip:** the IMU (U3), turned so that its pins meet the chip's in the same order; only CS crosses, on
  the bottom layer. Its silkscreen says "IMU Z up": the IMU's Z axis points out of the board, so the board lies flat
  on the knuckle.
- **Bottom edge, the three screw terminals side by side, all of one kind, facing out:** CAN (J2: H, L), 12 V (J1:
  +, −), the TM171 (J5: GND, 5V, TX, RX). So the 4-wire cable from the cab lands on J2 and J1 side by side: CAN H,
  CAN L, 12V, GND. The buck sits in the bottom right corner.
- **Right edge:** the USB-C, for the PC and the bench, beside the chip's USB pins (short USB tracks).
- **Left side:** BOOT, the CAN chip (U4) above J2, JP1 (the 120 Ω jumper).
- **Four M3 holes** 3.5 mm from the corners (41.5 × 31 mm apart).

KiCad's checks (DRC): no errors, nothing left unconnected. Two warnings only: the USB-C's outline on the silkscreen
runs past the board's edge, as it sits on the edge; JLCPCB cuts it off.

Tracks 0.25 mm (0.2 mm at the chip's and the IMU's pins), 0.4 mm for the 12 V and 5 V, 0.25 mm for the 3.3 V (a few
tens of mA), vias 0.6 / 0.3 mm, at least 0.2 mm between copper (0.15 mm between the IMU's own pads), all inside
JLCPCB's standard rules.

## Ordering at JLCPCB

The files are in [`fabrication_JLCPCB/`](fabrication_JLCPCB):

| File | What |
|---|---|
| `Gerber_WheelImu_Board.zip` | the board: upload it first |
| `BOM_WheelImu_Board_all.csv`, `CPL_WheelImu_Board_all.csv` | JLCPCB fits every part |
| `BOM_WheelImu_Board_smd.csv`, `CPL_WheelImu_Board_smd.csv` | JLCPCB fits all but J1, J2, J5 and JP1 (through-hole, easy to solder by hand) |

Board options: 2 layers, 1.6 mm, any colour, surface finish LeadFree HASL (or ENIG, flatter for the IMU) but not
OSP: with OSP JLCPCB offers only Standard assembly and adds rails to 70 × 70 mm. "PCB Assembly" on the top side.
Economic assembly is the cheaper one; if JLCPCB says a part needs Standard assembly,
choose Standard. The IMU (U3) and the ESP32-C3 (U5) must be fitted by JLCPCB: neither can be soldered by hand.
Standard assembly charges for each kind of part (about US$1.53 each, basic or extended alike), so the board uses as
few as it can: 25 kinds in the `_smd` BOM (R1 is the same 1 kΩ as R2 to R4; C3, C6 and C9 the same 22 µF as C2; the
crystal and its 22 pF are the two new ones of v0.4).

## The box

A 3D-printed box for the knuckle, 56 × 67 × 30 mm: the board on four standoffs, one hole for an M16 cable gland in front
of the screw terminals, two ears for M6 bolts, a lid with a 2 mm silicone cord. The STL files, the sizes and how to put
it together: [`box/`](box/README.md).

![The box](box/wheel_imu_box.png)

## Before ordering

- **Stock at JLCPCB:** above all the LSM6DSK320X (C53025794; 153 in stock on 18 Dec 2026, about US$8.45) and the
  ESP32-C3FH4 (C2858491; if out of stock, the ESP32-C3FN4 C5143572 or the ESP32-C3FH4AZ C20417906 fit the same
  pads: change U5's LCSC number in the BOM). The crystal (C9010) and its 22 pF (C1653) are new in v0.4. The
  AP63205WU-7 (C2071056) and the inductor (C57269) too. The LSM6DSK320X makes it a Standard
  assembly order. Renato solders the terminals and JP1 himself (the `_smd` files): per board two 2-pin and one
  4-pin 2.54 mm screw terminal (KF128-2.54-2P C474920 and -4P C474922, or any 2.54 mm one with 1 row of pins; two
  2-pin ones side by side make the 4-pin one), a 1x2 2.54 mm pin header and a jumper. The BOOT button (C231329) is
  new in v0.3: check its stock too.
- **The IMU's footprint:** KiCad's LGA-14 2.5x3 mm (the one of the LSM6DSL, same package and pin order). Not yet
  checked against ST's soldering note TN0018 (ST's site cannot be reached from here either).
- **The box:** a 3D-printed one is drawn ([the box](#the-box)). A bought IP67 box works too: about 50 × 60 × 23 mm
  inside, the board on its four M3 holes (36 × 31 mm apart), the terminals towards the cable gland.
- **The TM171 cable** (only to use a TM171): four short wires into J5: GND, 5V, TXD, RXD, in that order from J5's
  pin 1 (marked GND on the silkscreen).
- **JLCPCB's assembly preview:** look at each part on the board picture before paying. Renato's first preview showed
  the module 3 mm off, the USB-C 1.5 mm out and the small chips turned; the CPL files now place and turn them as that
  preview asked. Check again: U5's dot on the silkscreen's triangle (top right corner of the chip) and its pins on the
  pads, Y1's four pads, every chip's dot on its triangle, J6 with its mouth at the edge, the diodes' stripe and the
  LEDs. JLCPCB's footprints of U5 and Y1 start from the same corner as KiCad's, so no turn was added for them; Renato's
  v0.4 preview (18 Dec) showed every part on its pads. A part that sits turned or off its pads can be fixed right there.
- **Firmware:** the node program v3 ([`Firmware/WheelImu_Node`](../Firmware/WheelImu_Node)) reads the LSM6DSK320X, or a
  TM171 or BNO085 on J5; tried on a pretend chip only, so the first real board is its test.

## Files

| File | What |
|---|---|
| `WheelImu_Board.kicad_sch`, `.kicad_pro` | the KiCad 7 schematic, written by `tools/make_sch.py` |
| `WheelImu_Board_schematic.pdf`, `.png` | the same, to read without KiCad |
| `WheelImu_Board.kicad_pcb` | the KiCad 7 PCB, written by `tools/make_pcb.py` |
| `fabrication_JLCPCB/` | Gerber zip, BOM and CPL for JLCPCB, written by `tools/make_fab.py` |
| `pcb_top.png`, `pcb_bottom.png`, `pcb_copper_*.png` | pictures of the PCB |
| `tools/design.py` | the parts, their connections and their places on the PCB: the one place to change the design |
| `tools/make_sch.py`, `make_pcb.py`, `make_fab.py` | write the schematic, the PCB and the JLCPCB files from `design.py` |
| `box/` | the 3D-printed box: OpenSCAD model, STL files, pictures (its own README) |

To change the board: edit `tools/design.py`, then run (with KiCad 7's `python3` and `kicad-cli`):

1. `python3 tools/make_sch.py`: draws the sheet with the code of `Relay24_ESP32/tools`, exports the netlist and checks
   that every connection is the one `design.py` asks for. The pictures: `kicad-cli sch export pdf` and `svg`.
2. `python3 tools/make_pcb.py`: places the parts, routes the tracks with Relay24's router and runs KiCad's checks (under
   a minute). It ends with `DRC: [... 'DRC violations', '0', 'unconnected pads' ...]`.
3. `python3 tools/make_fab.py`: the Gerber zip, the BOM and CPL files and the pictures.

## Credits

The IMU part of the circuit follows chriskinal's LSM6DSK320X breakout
([AgOpenWeb-HAT, `hardware/imu-breakout`](https://github.com/chriskinal/AgOpenWeb-HAT/blob/main/hardware/imu-breakout/HARDWARE_IMU_BREAKOUT.md),
CERN-OHL-P) and ST's adapter boards. The ESP32-C3's parts follow Espressif's datasheet and schematic checklist, the
buck's Diodes' AP63205 datasheet. Symbols and footprints: KiCad's standard libraries ([licence](https://www.kicad.org/libraries/license/): CC BY-SA 4.0, free to use in a design),
but for three symbols they lack: the ESP32-C3's is drawn here from Espressif's datasheet, the LSM6DSK320X's is KiCad's
LSM6DSL with ST's pin names, and the LM66100's is the one drawn for the [XIAO adapter](../AiO_Micro45_XIAO_C3/README.md).
Written by Claude (Anthropic) for renatorgr, GPL v3 or later.
