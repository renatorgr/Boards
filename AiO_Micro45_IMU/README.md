# IMU board for the AiO v4.5 Micro's BNO085 slot

A small board with an **ST LSM6DSK320X** IMU (the cheap chip chriskinal is testing for AgOpenWeb, the same one as on
the [wheel IMU board](../WheelImu_Board)) that plugs into the **BNO085 slot of the AgOpenGPS AiO v4.5 Micro**, in the
place of the Adafruit BNO085 board: the same size (25.4 × 22.86 mm), the same two rows of pins, the same four holes.

- JLCPCB solders the IMU and its three capacitors; the two pin headers are soldered by hand.
- The Teensy reads the IMU straight on **I2C** (pins 18 / 19, the BNO085's I2C bus), at address 0x6A. No other
  processor on the board: the IMU only speaks I2C or SPI, and it sits a few centimetres from the Teensy.
- The AiO gives it 3.3 V and has the I2C pull-ups already.

**Status: schematic and PCB drawn (v0.1), with the files for JLCPCB.** Nothing ordered or tried. **The Teensy firmware
does not read this IMU yet**: that comes in its own change to [`Firmware/v4.5_AiO_WEB`](../Firmware/v4.5_AiO_WEB).

## Changelog

One row per day, in short; the details are in the sections below. Older changes are in the git history.

| Date | What changed |
|---|---|
| 18 Dec 2026 | First schematic and PCB (v0.1): LSM6DSK320X on I2C on the Adafruit BNO085's outline, pins and holes; JLCPCB files; the IMU's axes as the BNO085's, arrows X / Y; [solder jumpers](#solder-jumpers-on-the-aio), [PCB](#pcb), [ordering](#ordering-at-jlcpcb). |

## Solder jumpers on the AiO

The slot's SDA pin reaches the Teensy through the 3-pad jumper **SJ1** under the slot: **I2C-SDA0** (Teensy pin 18,
as it comes from JLCPCB) or **RVC-RX5** (Teensy pin 21, Serial5) for a TM171 or a BNO085 in RVC mode. This board
needs the I2C side, as a BNO085 on I2C does:

| Jumper (AiO silkscreen) | For a TM171 / BNO085 RVC | For this board |
|---|---|---|
| **SJ1** (I2C-SDA0 / RVC-RX5) | RVC-RX5 bridged, the I2C trace cut | **I2C-SDA0 bridged** (a drop of solder), RVC-RX5 open |
| **SLC** ("cut for RVC", inside the slot's outline) | cut | **bridged** (a drop of solder) if it was cut |
| **RVC Mode** ("solder for RVC", above the slot) | bridged | either: this board leaves that pin (P0) unused |

Do it before plugging the board in: SLC sits under it. Then a TM171 on the same slot no longer reaches the Teensy
(back to RVC-RX5 to use it again).

## Schematic

![Schematic](AiO_Micro45_IMU_schematic.png)

The same as a PDF: [`AiO_Micro45_IMU_schematic.pdf`](AiO_Micro45_IMU_schematic.pdf). KiCad 7 opens
`AiO_Micro45_IMU.kicad_pro`.

- **U1, LSM6DSK320X:** CS to 3.3 V (I2C), SDO/SA0 to GND (address 0x6A), the auxiliary I2C pins (SDx, SCx) to GND,
  INT1 to the slot's INT pin (nothing on the AiO uses it), INT2 and the two auxiliary outputs left open.
- **C1, C2:** 100 nF at VDD and VDDIO; **C3:** 22 µF on the 3.3 V where it comes in.
- **J1:** the row VIN 3V3 GND SCL SDA INT (the AiO's socket H14). VIN is the AiO's 3.3 V. 3V3 is the BNO085 board's
  own 3.3 V output, not used here.
- **J2:** the row BT P0 P1 RST DI CS (the AiO's socket H13): nothing on it, it holds the board.

## Parts

| Ref | Part | LCSC | Note |
|---|---|---|---|
| U1 | ST LSM6DSK320XTR, 6-axis IMU, LGA-14L 2.5 × 3 mm | C53025794 | JLCPCB fits it (it cannot be soldered by hand) |
| C1, C2 | Capacitor 0603 100 nF | C14663 | |
| C3 | Capacitor 0805 22 µF 25 V (Samsung CL21A226MAQNNNE) | C45783 | |
| J1, J2 | Pin header 1x06, 2.54 mm, male (the common 11.5 mm long ones) | — | soldered by hand, plastic under the board |

## PCB

![PCB, top](pcb_top.png)

25.4 × 22.86 mm (the Adafruit BNO085's outline), two layers, 1.6 mm, the IMU and capacitors on the top. Both sides
are ground with the few tracks between: [`pcb_bottom.png`](pcb_bottom.png).

- **Seen from the top it lies as the AiO's silkscreen shows the slot:** BT P0 P1 RST DI CS along one long edge, VIN
  3V3 GND SCL SDA INT along the other, each pin named on the board. The IMU in the middle, its silkscreen says
  "Z up": the board lies flat, like the AiO.
- **The IMU's axes are the BNO085's.** The chip is placed so that its X axis points along the VIN … INT row
  towards INT and its Y axis towards the BT … CS row, as the arrows on the Adafruit BNO085 show; the arrows X and Y
  on this board say the same. The firmware reads it as it reads a BNO085 on I2C (roll about X, pitch about Y), so an
  AiO set up for a BNO085 gives the same roll sign. Roll is right when the VIN … INT row lies along the direction of
  travel (Renato's AiO: the VIN / BT side to the front); check the sign once on the bench (tilt it to the right)
  and use the program's roll invert if it comes out the other way.
- **The pin headers go in from the top with their plastic UNDER the board,** pins pointing down into the AiO's
  sockets, then are soldered on the top (as on the Adafruit board). Turned the wrong way round, VIN lands on a free
  pin: nothing powers up, nothing is harmed.
- **Four 3.2 mm holes** where the Adafruit board has its holes (20.32 × 17.78 mm apart, 2.54 mm from the edges): the
  same standoffs (M2.5 or M3) hold this board down, so the IMU cannot shake on its pins. An M3 screw head clears the
  end pins' solder.

KiCad's checks (DRC): no errors, no warnings, nothing left unconnected. Tracks 0.25 mm, 0.4 mm for the 3.3 V, vias
0.6 / 0.3 mm, at least 0.2 mm between copper (0.15 mm between the IMU's own pads), all inside JLCPCB's standard rules.

## Ordering at JLCPCB

The files are in [`fabrication_JLCPCB/`](fabrication_JLCPCB):

| File | What |
|---|---|
| `Gerber_AiO_Micro45_IMU.zip` | the board: upload it first |
| `BOM_AiO_Micro45_IMU_smd.csv`, `CPL_AiO_Micro45_IMU_smd.csv` | JLCPCB fits the IMU and the three capacitors |

Board options: 2 layers, 1.6 mm, any colour, surface finish LeadFree HASL (or ENIG, flatter for the IMU) but not OSP.
"PCB Assembly" on the top side, **Standard** assembly: the LSM6DSK320X is not offered in Economic. Only four parts in
three kinds, so the assembly costs little more than its setup. The pin headers are not in the files: JLCPCB would
put them on the top side.

Before paying, check the LSM6DSK320X's stock (C53025794) and look at the assembly preview: the IMU's pin 1 dot on
the board's triangle.

## Making the files again

`tools/design.py` holds the parts, nets and places; in KiCad 7's Python:

```
cd tools
python3 make_sch.py     # the schematic, checked against design.py
python3 make_pcb.py     # the PCB: places, routes (Relay24's router), DRC; writes the full .kicad_pro
python3 make_fab.py     # Gerber, BOM, CPL, PNG views, schematic PDF
```

Run them in that order: `make_sch.py` after `make_pcb.py` leaves a short `.kicad_pro` without the design rules.

## Credits and licence

The slot (outline, pins, holes, jumpers) is the AiO v4.5 Micro's, from AgOpenGPS-Official/Boards. The generators are
the wheel IMU board's, on Relay24_ESP32's drawing code and router. The board follows the licence of the AgOpenGPS
board it plugs into; the scripts are GPL v3.

The IMU's circuit follows ST's DS15060 and the wheel IMU board's, which follows chriskinal's LSM6DSK320X breakout
([AgOpenWeb-HAT, `hardware/imu-breakout`](https://github.com/chriskinal/AgOpenWeb-HAT/blob/main/hardware/imu-breakout/HARDWARE_IMU_BREAKOUT.md),
CERN-OHL-P). The outline, the pins and the holes are those of Adafruit's BNO085 breakout, which the slot is made for.
Symbols and footprints: KiCad's standard libraries ([licence](https://www.kicad.org/libraries/license/): CC BY-SA 4.0, free to use in a design);
the LSM6DSK320X's symbol, which they lack, is their LSM6DSL with ST's pin names.
