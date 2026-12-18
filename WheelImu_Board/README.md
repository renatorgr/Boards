# Wheel IMU board (schematic)

A small board for the box of the **wheel IMU node** ([`Firmware/WheelImu_XIAO`](../Firmware/WheelImu_XIAO)) on the
steered wheel's knuckle.

- An **ESP32-C3 module** (ESP32-C3-WROOM-02) is soldered on the board by JLCPCB. It uses the same GPIOs as a XIAO
  ESP32-C3, so the node's C3 program runs on it unchanged. A **USB-C** on the board programs it.
- It reads an **ST LSM6DSK320X** IMU soldered beside it, the cheap IMU chriskinal is testing for AgOpenWeb.
- It puts the yaw on the AiO board's **CAN bus**, fed from the tractor's **12 V**.
- A **TM171** can plug onto the board too. Then the node runs today's firmware (v1), or a later one compares both IMUs
  on the same knuckle.

**Status: schematic only (v0.1).** No PCB yet, nothing ordered or tried. The part numbers are JLCPCB's (LCSC), but their
stock was not checked: JLCPCB's site cannot be reached from where this was drawn.

## Changelog

One row per day, in short; the details are in the sections below. Older changes are in the git history.

| Date | What changed |
|---|---|
| 18 Dec 2026 | First schematic (v0.1): ESP32-C3 module soldered on (XIAO C3 pins) with USB-C, LSM6DSK320X on SPI, TJA1051 CAN, LM2596 from 12 V, TM171 socket; [parts](#parts), [ESP32-C3 pins](#esp32-c3-pins), [before the PCB](#before-the-pcb). |

## Schematic

![Schematic](WheelImu_Board_schematic.png)

The same as a PDF: [`WheelImu_Board_schematic.pdf`](WheelImu_Board_schematic.pdf). KiCad 7 opens
`WheelImu_Board.kicad_pro`.

## What is on the board

- **12 V in (J1):** D1 against reversed wires, D2 against spikes, U1 LM2596 buck to 5 V. The same parts as the
  Relay24_ESP32 board. LED1 lights when the 12 V is there.
- **Two "ideal diodes" (LM66100):** U2 lets the buck feed the board's 5 V, U8 lets the USB-C feed it. The higher one
  feeds the board and nothing flows back into the other. So on the bench the USB-C alone runs the whole board, CAN and
  TM171 included. The same part as the XIAO adapter board.
- **3.3 V (U6, ME6211):** from the 5 V, for the ESP32-C3, the IMU and the CAN chip's logic side. A regulator made to
  work with ceramic capacitors (the common AMS1117 wants a tantalum one to stay steady).
- **The ESP32-C3 module (U5):** ESP32-C3-WROOM-02-N4, 4 MB flash, pins on its edges (it can be soldered by hand if
  ever needed). Wired as Espressif's datasheet asks: R9 and C12 on EN, GPIO2, GPIO8 and GPIO9 held high at start-up
  (R10, R8, R6). SW1 is BOOT, SW2 is RESET. WiFi is not used.
- **USB-C (J6):** the ESP32-C3's own USB (GPIO18 / GPIO19), so a plain cable programs it, as with the XIAO. R11 and R12
  ask any charger or PC for 5 V; U7 protects the data lines against static.
- **The IMU (U3):** on SPI, 3.3 V. Wired as on chriskinal's breakout: "mode 1", the auxiliary pins not used. R5, R6 and
  R8 hold CS, MISO and SCK high while the ESP32-C3 starts.
- **CAN (U4, TJA1051T/3):** the AiO board's CAN3 (AmpSeal 16 CAN H, 17 CAN L), the Keya's pins, 250 kbit/s. Its bus pins
  take ±58 V, so a wrong wire on the tractor does not kill it. D4 against static. JP1 puts 120 Ω across the bus.
- **TM171 socket (J5):** GND, GND, 5V, TXD, RXD; 1 kΩ in each signal line.

## ESP32-C3 pins

Each pin is the one a XIAO ESP32-C3 has behind its D pin. The CAN and TM171 pins are the ones of the node v1, so its
firmware for the C3 (`WheelImu_XIAO_C3_USB.bin`) runs on this board unchanged, with a TM171 in J5. The S3 version does
not fit this board.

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
| GPIO8 | IMU SCK (held high by R8: a strapping pin) | D8 |
| GPIO9 | IMU MISO (SDO), BOOT button (held high by R6) | D9 |
| GPIO10 | IMU MOSI (SDA) | D10 |
| GPIO18, GPIO19 | USB-C D−, D+ | (the XIAO's USB-C) |
| GPIO0, GPIO1 | free | |
| EN | R9, C12, RESET button | |

**To program it:** plug the USB-C into the PC and load the `.bin` as for a XIAO. If the PC does not see it, hold BOOT,
press RESET, let go of BOOT, and try again.

## Parts

| Ref | Part | LCSC | Note |
|---|---|---|---|
| J1 | Screw terminal 2 pins 5.08 mm KF301-5.0-2P | C8465 | 12 V switched with the ignition (2 A fuse in the wire), GND of the AiO board |
| D1 | Schottky SS34, 3 A 40 V, SMA | C8678 | reverse polarity protection |
| D2 | TVS SMBJ18A, 18 V standoff, SMB | C151256 | spikes from the tractor |
| C1 | Electrolytic SMD 8x10.5 mm 100 µF 50 V | C97812 | buck input |
| U1 | Buck regulator LM2596S-5.0, TO-263-5 | C347421 | |
| D3 | Schottky SS54, 5 A 40 V, SMA | C22452 | buck catch diode |
| L1 | Power inductor 33 µH 3 A, 12.3x12.3 mm | C2929502 | |
| C2 | Electrolytic SMD 8x10 mm 220 µF 25 V | C165536 | buck output |
| R1, LED1 | 2.2 kΩ 0603, green LED 0603 | C4190, C965805 | 12 V present |
| U2, U8 | TI LM66100DCKR ideal diode, SC-70-6 | C2869734 | CE tied to VOUT; U2 the buck, U8 the USB-C |
| C3, C6, C9 | Capacitor 0805 10 µF 25 V | C15850 | |
| U6 | Microne ME6211C33M5G-N regulator 3.3 V 500 mA, SOT-23-5 | C82942 | 5 V to 3.3 V, stable with ceramic capacitors |
| C10 | Capacitor 0805 22 µF 25 V (Samsung CL21A226MAQNNNE) | C45783 | 3.3 V, near the module |
| U5 | Espressif ESP32-C3-WROOM-02-N4, 18x20 mm | C2934560 | the node's computer |
| R9, R10 | 10 kΩ 0603 | C25804 | EN pull-up; GPIO2 held high |
| C12 | Capacitor 0603 1 µF (Samsung CL10A105KB8NNNC) | C15849 | EN delay at power-up |
| C11 | Capacitor 0603 100 nF | C14663 | at the module's 3V3 |
| SW1, SW2 | Tactile switch 5.1x5.1 mm SMD (XKB TS-1187A-B-A-B) | C318884 | BOOT, RESET |
| J6 | USB-C receptacle 16 pins (HRO TYPE-C-31-M-12) | C165948 | program it, 5 V on the bench |
| R11, R12 | 5.1 kΩ 0603 | C23186 | CC1, CC2: ask for 5 V |
| U7 | ST USBLC6-2SC6, SOT-23-6 | C7519 | static on the USB lines |
| R2, LED2 | 1 kΩ 0603, yellow LED 0603 | C21190, C965802 | status, driven by GPIO3 |
| U3 | ST LSM6DSK320XTR IMU, LGA-14L 2.5x3 mm | C53025794 | JLCPCB fits it (not hand-solderable) |
| C4, C5, C7, C8 | Capacitor 0603 100 nF | C14663 | |
| R5, R6, R8 | 10 kΩ 0603 | C25804 | CS, MISO, SCK held high at start-up |
| U4 | NXP TJA1051T/3 CAN transceiver, SOIC-8 | C58988 | |
| D4 | Nexperia PESD2CAN, SOT-23 | C75176 | static on CAN H / CAN L |
| R7 | 120 Ω 0805 1 % | C17437 | CAN termination, in with JP1 |
| JP1 | Pin header 1x2 2.54 mm (PZ254-1-02-Z-8.5) | C2894925 | jumper on = 120 Ω at this end |
| J2 | Screw terminal 2 pins 5.08 mm KF301-5.0-2P | C8465 | CAN H, CAN L |
| J5 | Female header 1x05 2.54 mm (PM254-1-05-Z-8.5) | C2897368 | TM171 |
| R3, R4 | 1 kΩ 0603 | C21190 | TM171 TXD to GPIO20, GPIO21 to TM171 RXD |

Most of these are the parts of Relay24_ESP32, the XIAO adapter board and the AiO v26 Micro.

## Before the PCB

- **Stock at JLCPCB:** above all the LSM6DSK320X (C53025794; 81 in stock on 6 Oct 2026, about US$8.45) and the
  ESP32-C3-WROOM-02-N4 (C2934560). Both are "extended" parts (a small fee each).
- **The TM171's pin order** on J5 (GND, GND, 5V, TXD, RXD) against the TM171 that goes in, and its 4 M2 holes.
- **The IMU's footprint:** KiCad's LGA-14 2.5x3 mm (the one of the LSM6DSL, same package and pin order), checked against
  ST's soldering note TN0018 when the PCB is drawn.
- **The box:** the board must fit the node's IP67 box (about 100 × 65 × 35 mm) with the two screw terminals at the cable
  glands and the USB-C reachable with the lid off.
- **The module's antenna:** WiFi is not used, but the module's antenna end goes at the board's edge with no copper under
  it, as Espressif asks.
- **Firmware:** the node v1 reads only a TM171. Reading the LSM6DSK320X needs a v2 (ST's C driver for the sister part,
  `lsm6dsv320x-pid`, is a starting point), with I2C switched off in the chip.

## Files

| File | What |
|---|---|
| `WheelImu_Board.kicad_sch`, `.kicad_pro` | the KiCad 7 schematic, written by `tools/make_sch.py` |
| `WheelImu_Board_schematic.pdf`, `.png` | the same, to read without KiCad |
| `tools/design.py` | the parts and their connections: the one place to change the design |
| `tools/make_sch.py` | writes the schematic from `design.py`, then checks it |

To change the board: edit `tools/design.py`, then `python3 tools/make_sch.py` (needs KiCad 7's `kicad-cli`). It draws the
sheet with the code of `Relay24_ESP32/tools`, then exports the netlist and checks that every connection is the one
`design.py` asks for. The pictures: `kicad-cli sch export pdf` and `kicad-cli sch export svg` (then `rsvg-convert` to PNG).

## Credits

The IMU part of the circuit follows chriskinal's LSM6DSK320X breakout
([AgOpenWeb-HAT, `hardware/imu-breakout`](https://github.com/chriskinal/AgOpenWeb-HAT/blob/main/hardware/imu-breakout/HARDWARE_IMU_BREAKOUT.md),
CERN-OHL-P) and ST's adapter boards. Written by Claude (Anthropic) for renatorgr, GPL v3 or later.
