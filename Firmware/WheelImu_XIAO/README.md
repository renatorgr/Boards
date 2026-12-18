# Wheel IMU node (test)

A TM171 IMU on the steered wheel's knuckle, read by a XIAO ESP32-C3 (or S3), which puts its yaw on the CAN bus of
the AiO board. The Teensy firmware (`Firmware/v4.5_AiO_WEB`) takes the tractor's own IMU from it and gets a **second
wheel angle**, next to the WAS: firmware README, [Wheel IMU (test)](../v4.5_AiO_WEB/README.md#wheel-imu-test).

**Test only:** the firmware shows the angle on the page and keeps the last 5 minutes for a CSV, but never steers with
it. The node itself does no sums: it passes the TM171's yaw on, 100 times a second.

## Changelog

One row per day, in short; the details are in the sections below. Older changes are in the git history.

| Date | What changed |
|---|---|
| 18 Dec 2026 | First version (node v1): the TM171's yaw on CAN id 0x300 (100 Hz, the frame of NikName227's firmware), its health on 0x301; [parts](#parts), [wiring](#wiring), [install](#install-usb-c). Not tried on a tractor yet. |

## Parts

A board for the node is being drawn: [`WheelImu_Board`](../../WheelImu_Board) (schematic only). The ESP32-C3 and a cheaper IMU are soldered on, on the XIAO C3 pins, so the C3 `.bin` runs on it; this TM171 can plug in too.

| Part | Notes |
|---|---|
| XIAO ESP32-C3 | the S3 works the same (same pins); the C3 is enough |
| TM171 | a second one, as the tractor's |
| CAN transceiver board, SN65HVD230 (3.3 V) | the small blue boards with CTX / CRX / CANH / CANL; most have a 120 Ω resistor fitted (marked 121) |
| 12 V to 5 V converter | 1 A is plenty (the node takes about 0.15 A); one for vehicles (8-36 V in) |
| aluminium box, IP67 | about 100 × 65 × 35 mm, two cable glands |
| cable | 4 cores: 12 V, GND, CAN H and CAN L as a twisted pair (a CAN or Ethernet cable) |
| fuse | 2 A, in the 12 V wire |

## Wiring

| From | To | |
|---|---|---|
| 12 V (switched with the ignition, through the fuse) | converter IN + | |
| GND, the same ground as the AiO board | converter IN −, XIAO GND, TM171 GND, transceiver GND | AmpSeal pin 21 or 23 of the AiO board is GND |
| converter 5 V | XIAO **5V** pin, TM171 5 V | the TM171 takes about 80 mA at 5 V |
| XIAO **3V3** | transceiver 3.3 V | |
| TM171 **TXD** | XIAO **D7** | the yaw comes in here |
| TM171 RXD | XIAO **D6** | not needed to read it; handy to change its settings later |
| XIAO **D4** | transceiver **CTX** (or D) | |
| XIAO **D5** | transceiver **CRX** (or R) | |
| transceiver CANH / CANL | AiO board **AmpSeal 16 (CAN H)** / **17 (CAN L)** | the same two pins a Keya motor uses (CAN3) |

- **Before the TM171's TXD goes to D7**, power it alone with 5 V and measure TXD to GND with a multimeter: it must idle at
  about 3.3 V. The XIAO's pins take 3.3 V at most (the Teensy's too, on the AiO board).
- **The AiO board needs its CAN chip**: the CAN transceiver (U17) and its protection (D5) must be fitted. Boards ordered
  without the Keya parts may not have them: look at the board before wiring.
- **Termination**: one 120 Ω resistor at each end of the CAN cable. On the AiO board, jumper **JP2** closed; at the node,
  the transceiver board's own resistor. With everything off, between CAN H and CAN L: about **60 Ω** is right; about 40 Ω
  means one resistor too many (a Keya on the bus may have its own), 120 Ω one missing.

## Fitting

- On the **knuckle or the steering arm**, so the box turns with the wheel; rigid (no rubber), with the TM171 screwed
  flat in the box. Which way up does not matter: the firmware learns it (it says so in its Messages).
- Away from the hot hydraulic lines if you can; the cable with slack for full lock both ways and for the axle's swing,
  tied along the steering's hoses.
- The **tractor's own TM171** at **100 Hz** too (module page, IMU tab, TM171 settings): at 25 Hz its yaw is up to 40 ms
  old in a turn.

## TM171 settings

As the tractor's (the AgOpenGPS forum set-up), but **100 Hz**: magnetometer **off** (steel and the wheel's motion upset
it), GyroErrFilter 3.50, Self-Adapt 1.00, **RPY + Status** output, UART **115200**, Auto boot. Two ways to set them,
before the node is closed:

- SYD's **ImuAssistant** on a PC, the TM171 on its USB cable.
- Or on the AiO board: plug this TM171 in place of the tractor's (with the wire to its RXD that the calibration needs),
  module page, IMU tab, **TM171 settings**: **AgOpenGPS defaults**, rate 100 Hz, **Write to TM171**. Then the tractor's
  back.

## Install (USB-C)

The compiled program is in [`../WheelImu_XIAO_bin`](../WheelImu_XIAO_bin):

- XIAO ESP32-C3: `WheelImu_XIAO_C3_USB.bin`; XIAO ESP32-S3: `WheelImu_XIAO_S3_USB.bin`.
- XIAO on the PC's USB-C (not in the node yet, or with the 12 V off), a Chrome or Edge browser,
  https://espressif.github.io/esptool-js/ : **Connect**, choose the XIAO's port, file at address **0x0**, **Program**.
- If it does not connect: hold the XIAO's **B** (boot) button while plugging it in.

Or from the Arduino IDE: the board package **esp32** by Espressif (3.3.x), board **XIAO_ESP32C3** (or XIAO_ESP32S3),
the board's default settings, open `WheelImu_XIAO.ino`, Upload. There is no update over WiFi: the node has no WiFi.

## Check on the bench

The XIAO on USB, the Arduino IDE's Serial Monitor at 115200: once a second a line such as

```
yaw 12.34 deg, 0.00 deg/s, TM171 100 Hz, QoS 4, bad frames 0 | CAN queued 101, waiting 0, not sent 0, bus off 0
```

- **TM171 0 Hz**: nothing from the TM171 (its TXD to D7? its power? its UART at 115200?).
- **waiting** at 8 and **not sent** growing: nobody on the bus acknowledges (the AiO board off, CAN H / L swapped or
  off, no termination). *Queued* frames are only sent once acknowledged; with the board on, *waiting* stays near 0.
- **CAN start, try N: NOT STARTED**: the XIAO's CAN part did not start; it tries again every 2 s (the transceiver on
  D4 / D5? its 3.3 V?).
- On the AiO board's page, Status tab: the card **Wheel IMU (test)** appears with the first frame, about 100 frames a
  second and the TM171's rate.

## What it sends

CAN 2.0A (11-bit ids), 250 kbit/s, 8 bytes:

| Id | When | Bytes |
|---|---|---|
| 0x300 | every TM171 yaw (100 a second), and at least every 20 ms | 0-1 yaw × 100 (signed, big-endian, −18000..18000); 2-3 yaw rate × 100 (°/s); 4 bit 0 valid (a yaw in the last 100 ms); 5 a counter; 6 the TM171's QoS (7 = none yet); 7 zero |
| 0x301 | once a second | 0 the node's version; 1 the TM171's yaw frames in the last second; 2-3 frames with a bad checksum since start-up; 4 QoS; 5-6 minutes since start-up; 7 CAN frames not sent in the last second |

The 0x300 frame is the one of the wheel IMU node of NikName227's AOG_v4_Firmware_WebConfig (bytes 0-4; that firmware
leaves 5-7 alone), so either firmware can read this node. Only the layout is taken from there, no code.
