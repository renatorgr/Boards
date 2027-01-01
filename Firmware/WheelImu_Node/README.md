# Wheel IMU node

The program of the wheel IMU board ([`WheelImu_Board`](../../WheelImu_Board)), the small board in a box on the steered
wheel's knuckle. It reads the board's own IMU (an ST LSM6DSK320X), or a TM171 or a BNO085 wired to the board, and puts its yaw on
the CAN bus of the AiO board. The Teensy firmware (`Firmware/v4.5_AiO_WEB`) takes the tractor's own IMU from it and gets
a **second wheel angle**, next to the WAS: firmware README, [Wheel IMU](../v4.5_AiO_WEB/README.md#wheel-imu).

By itself it is a test: the firmware shows the angle on the page and keeps the last 5 minutes for a CSV. Chosen on the page
(Settings, Steering, Wheel angle from), autosteer [steers by it instead of the WAS](../v4.5_AiO_WEB/README.md#steering-by-it).
The node itself does no sums: it passes the IMU's yaw on, at 100 Hz.

## Changelog

One row per day, in short; the details are in the sections below. Older changes are in the git history.

| Date | What changed |
|---|---|
| 1 Jan 2027 | Node v4: a board whose IMU did not answer at power-up asks it again every 2 s ([Which IMU](#which-imu)). Its program now runs in a [test harness](../../Tests/WheelImu_Node). |
| 25 Dec 2026 | Rates written in Hz. |
| 22 Dec 2026 | Node v3: a [BNO085](#bno085) on J5 too, in its UART-RVC mode, found by itself as a TM171 is. |
| 18 Dec 2026 | Node v1: a TM171's yaw on CAN 0x300 (100 Hz, NikName227's frame), health on 0x301. Node v2: for the wheel IMU board only (renamed from WheelImu_XIAO), reads its LSM6DSK320X; [which IMU](#which-imu), [LED](#status-led), [install](#install-usb-c). |

## Which IMU

Chosen once, in the first 3 seconds after power-up, and kept until the next power-up:

- a **TM171 or a BNO085 on J5** that sends in those 3 s: that one;
- otherwise the **board's own LSM6DSK320X** (U3);
- neither (the board's IMU does not answer): the first of them that does, later: one on J5, or the board's, asked again
  every 2 s. The LED blinks quickly meanwhile.

So to try the board's IMU, leave J5 empty; to use a TM171 or a BNO085, wire it before switching on. One
wired in later is not used until the next power-up. One IMU for a whole run, because two IMUs on one knuckle can turn
opposite ways (one fitted upside down), and the Teensy learns that way only once after each start.

**The board's IMU:** the chip fuses its own gyro and accelerometer (ST's SFLP, a game rotation vector: no magnetometer)
and the node reads the result at 100 Hz over SPI. The yaw comes from that fusion; its rate from the gyro, less
the bias the fusion has learned, turned to the vertical. Its first second after a start is not sent (the fusion settles).
If it stops answering or loses its settings (a power dip), the node sets it up again, at most every 2 s, and sends one
frame "not valid", so the Teensy learns the zero again. Not tried on a real chip yet.

## Parts

| Part | Notes |
|---|---|
| the wheel IMU board | [`WheelImu_Board`](../../WheelImu_Board), assembled by JLCPCB; the three screw terminals soldered by hand |
| aluminium box, IP67 | two cable glands; the board flat inside it |
| cable | 4 cores: 12 V, GND, CAN H and CAN L as a twisted pair (a CAN or Ethernet cable) |
| fuse | 2 A, in the 12 V wire |
| TM171 or BNO085 (only if you want it instead of the board's IMU) | on a short cable to J5, beside the board on the knuckle |

## Wiring

| Board terminal | To | |
|---|---|---|
| J1 **+** / **−** (12V) | 12 V switched with the ignition, through the fuse / GND, the same ground as the AiO board | AmpSeal pin 21 or 23 of the AiO board is GND |
| J2 **H** / **L** (CAN) | AiO board **AmpSeal 16 (CAN H)** / **17 (CAN L)** | the same two pins a Keya motor uses (CAN3) |
| J5 **GND 5V TX RX** (TM171) | the TM171's GND, 5 V, TXD, RXD | only with a TM171; one GND wire is enough; RX (its settings) is not needed to read it |
| J5 with a BNO085 | see [BNO085](#bno085) | GND, 5V and TX only |

- **Before the TXD of a TM171 or a BNO085 goes to J5**, power it alone with 5 V and measure TXD to GND with a multimeter: it
  must idle at about 3.3 V. The ESP32-C3 takes 3.3 V at most.
- **The AiO board needs its CAN chip**: the CAN transceiver (U17) and its protection (D5) must be fitted. Boards ordered
  without the Keya parts may not have them: look at the board before wiring.
- **Termination**: one 120 Ω resistor at each end of the CAN cable. On the AiO board, jumper **JP2** closed; at the node,
  the board's jumper **JP1** (120R) on. With everything off, between CAN H and CAN L: about **60 Ω** is right; about
  40 Ω means one resistor too many (a Keya on the bus may have its own), 120 Ω one missing.

## Fitting

- On the **knuckle or the steering arm**, so the box turns with the wheel; rigid (no rubber).
- The board **flat**, either face up, never standing on an edge. Which way it points and which face is up do not matter:
  the firmware learns them (it says so in its Messages). A TM171 the same: screwed flat.
- Away from the hot hydraulic lines if you can; the cable with slack for full lock both ways and for the axle's swing,
  tied along the steering's hoses.
- With the tractor's own TM171: set it to **100 Hz** (module page, IMU tab, TM171 settings): at 25 Hz its yaw is up to
  40 ms old in a turn.

## TM171 settings

Only with a TM171 on J5. As the tractor's (the AgOpenGPS forum set-up), but **100 Hz**: magnetometer **off** (steel and
the wheel's motion upset it), GyroErrFilter 3.50, Self-Adapt 1.00, **RPY + Status** output, UART **115200**, Auto boot.
Two ways to set them, before the node is closed:

- SYD's **ImuAssistant** on a PC, the TM171 on its USB cable.
- Or on the AiO board: plug this TM171 in place of the tractor's (with the wire to its RXD that the calibration needs),
  module page, IMU tab, **TM171 settings**: **Recommended settings**, rate 100 Hz, **Write to TM171**. Then the tractor's
  back.

## BNO085

Only with a BNO085 (or BNO086) board on J5 instead of the board's IMU. It must be in its **UART-RVC** mode, where it sends its
yaw by itself at 100 Hz (115200): nothing to set in software.

| BNO085 board | To |
|---|---|
| VIN | J5 **5V** (a board that only takes 3.3 V cannot go here) |
| GND | J5 **GND** |
| SDA (its TX in this mode) | J5 **TX** |
| P0 (also PS0) | the BNO085 board's own **3.3 V** pin (3Vo): this chooses UART-RVC |
| P1 (also PS1) | nothing, or GND |

- **Measure SDA before it goes to J5** (above). A board that raises its signals to VIN idles at 5 V: put a 20 kΩ resistor
  between SDA and GND (with the board's usual 10 kΩ to VIN that leaves about 3.3 V) and measure again.
- Screwed flat beside the wheel IMU board, on the knuckle. Which way it points does not matter.
- Tried only with made-up frames on a pretend node, not with a real BNO085 yet.

## Install (USB-C)

The compiled program is [`../WheelImu_Node_bin/WheelImu_Node.bin`](../WheelImu_Node_bin):

- The board on the PC's USB-C (the 12 V off), a Chrome or Edge browser, https://espressif.github.io/esptool-js/ :
  **Connect**, choose the board's port, file at address **0x0**, **Program**. Unplug and plug in again after.
- If it does not connect: unplug it, hold the board's **BOOT** button (SW1; a pen tip presses it), plug it in again, let
  go of BOOT, and try again.

Or from the Arduino IDE: the board package **esp32** by Espressif (3.3.x), board **XIAO_ESP32C3** (the same chip and
flash as the wheel IMU board, and its settings send the serial monitor to the USB-C), the board's default settings,
open `WheelImu_Node.ino`, Upload. Another board refuses to compile it. There is no update over WiFi: the board has no
antenna.

## Status LED

LED2 (**STATUS**) on the board:

| LED2 | Means |
|---|---|
| on | the IMU sends and the AiO board takes the frames: all well |
| slow blink, 1 Hz | the IMU sends, but nobody on the CAN bus takes the frames (the AiO board off, CAN H / L swapped or off, no termination) |
| quick blink, 5 Hz | no yaw: the first 3 seconds, the board's IMU restarting, or no IMU (a TM171 that stopped, the board's IMU not answering) |

LED1 (**PWR**) is the board's 3.3 V.

## Check on the bench

The board on USB, the Arduino IDE's Serial Monitor at 115200. At start-up it says whether the board's IMU answers and,
after up to 3 s, which IMU it uses. Then, at 1 Hz, a line such as

```
yaw 12.34 deg, 0.00 deg/s, board IMU 100 Hz, starts 1, bad readings 0 | CAN queued 101, waiting 0, not sent 0, bus off 0
```

or, with a TM171 (with a BNO085 the same, without the QoS):

```
yaw 12.34 deg, 0.00 deg/s, TM171 100 Hz, QoS 4, bad frames 0 | CAN queued 101, waiting 0, not sent 0, bus off 0
```

- **board IMU NOT FOUND** at start-up: the board's IMU does not answer (a soldering fault: ask JLCPCB); a TM171 or a
  BNO085 on J5 still works.
- **starts** growing: the board's IMU keeps losing its settings (its 3.3 V dips?).
- **TM171 0 Hz**: nothing from the TM171 (its TXD to J5 TX? its power? its UART at 115200?).
- A BNO085 wired but **IMU used: the board's LSM6DSK320X**: nothing came from it (P0 not at 3.3 V? its SDA to J5 TX? its
  power?).
- **waiting** at 8 and **not sent** growing: nobody on the bus acknowledges (the AiO board off, CAN H / L swapped or
  off, no termination). *Queued* frames are only sent once acknowledged; with the board on, *waiting* stays near 0.
- **CAN start, try N: NOT STARTED**: the chip's CAN part did not start; it tries again every 2 s.
- Turn the board by hand: the yaw follows (clockwise seen from above, the yaw grows), and the rate shows while it turns
  and about 0.00 at rest.
- On the AiO board's page, Status tab: the card **Wheel IMU** appears with the first frame, about 100 frames a
  second, which IMU it is and its rate.

## What it sends

CAN 2.0A (11-bit ids), 250 kbit/s, 8 bytes:

| Id | When | Bytes |
|---|---|---|
| 0x300 | every yaw (100 Hz), and at least every 20 ms | 0-1 yaw × 100 (signed, big-endian, −18000..18000; clockwise seen from above with the board's IMU); 2-3 yaw rate × 100 (°/s); 4 bit 0 valid (a yaw in the last 100 ms); 5 a counter; 6 the TM171's QoS (7 = none, always 7 with another IMU); 7 the IMU: 0 a TM171, 1 the board's LSM6DSK320X, 2 a BNO085 |
| 0x301 | at 1 Hz | 0 the node's version (4); 1 the IMU's yaws in the last second; 2-3 bad readings since start-up (TM171 or BNO085 frames with a bad checksum, or the board's IMU not answering); 4 QoS; 5-6 minutes since start-up; 7 CAN frames not sent in the last second |

The 0x300 frame is the one of the wheel IMU node of NikName227's AOG_v4_Firmware_WebConfig (bytes 0-4; that firmware
leaves 5-7 alone), so either firmware can read this node. Only the layout is taken from there, no code. The Teensy
firmware reads them all; a firmware from before 22 Dec 2026 does not know the 2 in byte 7 and only shows "not known yet".

## Credits and licence

| Part | From |
|---|---|
| The CAN frame 0x300 (its layout only, no code: that repository has no licence) | NikName227's [AOG_v4_Firmware_WebConfig](https://github.com/NikName227/AOG_v4_Firmware_WebConfig) |
| The LSM6DSK320X's registers and set-up steps (written anew here) | ST's `lsm6dsk320x-pid` driver ([STMicroelectronics/lsm6dsk320x-pid](https://github.com/STMicroelectronics/lsm6dsk320x-pid), Copyright (c) 2019 STMicroelectronics, BSD 3-Clause) |
| The TM171's frames | SYD Dynamics, TransducerM user guide (EasyProtocol) |
| The BNO085's UART-RVC frames | the AgOpenGPS AiO v4 Teensy firmware's `BNO_RVC.cpp`, from the Adafruit BNO08x RVC library |
| What it runs on: the Arduino core for the ESP32, its libraries and ESP-IDF, inside the compiled `.bin` too | Espressif Systems and contributors ([arduino-esp32](https://github.com/espressif/arduino-esp32), LGPL 2.1; [ESP-IDF](https://github.com/espressif/esp-idf), Apache 2.0, and [what it is made from](https://github.com/espressif/esp-idf/blob/master/docs/en/COPYRIGHT.rst)) |

The rest was written in 2026 by Claude (Anthropic) for renatorgr.

**Licence:** GNU General Public License v3 or later ([`COPYING`](../v4.5_AiO_WEB/COPYING)), WITHOUT ANY WARRANTY.
