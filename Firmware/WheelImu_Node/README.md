# Wheel IMU node

The program of the wheel IMU board ([`WheelImu_Board`](../../WheelImu_Board)), the small board in a box on the steered
wheel's knuckle. It reads the board's own IMU (an ST LSM6DSK320X), or a TM171 wired to the board, and puts its yaw on
the CAN bus of the AiO board. The Teensy firmware (`Firmware/v4.5_AiO_WEB`) takes the tractor's own IMU from it and gets
a **second wheel angle**, next to the WAS: firmware README, [Wheel IMU](../v4.5_AiO_WEB/README.md#wheel-imu).

By itself it is a test: the firmware shows the angle on the page and keeps the last 5 minutes for a CSV. Chosen on the page
(Settings, Steering, Wheel angle from), autosteer [steers by it instead of the WAS](../v4.5_AiO_WEB/README.md#steering-by-it).
The node itself does no sums: it passes the IMU's yaw on, 100 times a second.

## Changelog

One row per day, in short; the details are in the sections below. Older changes are in the git history.

| Date | What changed |
|---|---|
| 18 Dec 2026 | Node v1: a TM171's yaw on CAN 0x300 (100 Hz, NikName227's frame), health on 0x301. Node v2: for the wheel IMU board only (renamed from WheelImu_XIAO), reads its LSM6DSK320X; [which IMU](#which-imu), [LED](#status-led), [install](#install-usb-c). |

## Which IMU

Chosen once, in the first 3 seconds after power-up, and kept until the next power-up:

- a **TM171 on J5** that sends in those 3 s: the TM171;
- otherwise the **board's own LSM6DSK320X** (U3);
- neither (the board's IMU does not answer, a fault): it waits for a TM171, and the LED blinks quickly.

So to try the board's IMU, leave J5 empty (or the TM171 unpowered); to use a TM171, wire it before switching on. A TM171
wired in later is not used until the next power-up. One IMU for a whole run, because two IMUs on one knuckle can turn
opposite ways (one fitted upside down), and the Teensy learns that way only once after each start.

**The board's IMU:** the chip fuses its own gyro and accelerometer (ST's SFLP, a game rotation vector: no magnetometer)
and the node reads the result 100 times a second over SPI. The yaw comes from that fusion; its rate from the gyro, less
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
| TM171 (only if you want it instead of the board's IMU) | on a short cable to J5, beside the board on the knuckle |

## Wiring

| Board terminal | To | |
|---|---|---|
| J1 **+** / **−** (12V) | 12 V switched with the ignition, through the fuse / GND, the same ground as the AiO board | AmpSeal pin 21 or 23 of the AiO board is GND |
| J2 **H** / **L** (CAN) | AiO board **AmpSeal 16 (CAN H)** / **17 (CAN L)** | the same two pins a Keya motor uses (CAN3) |
| J5 **GND 5V TX RX** (TM171) | the TM171's GND, 5 V, TXD, RXD | only with a TM171; one GND wire is enough; RX (its settings) is not needed to read it |

- **Before a TM171's TXD goes to J5**, power it alone with 5 V and measure TXD to GND with a multimeter: it must idle at
  about 3.3 V. The ESP32-C3 takes 3.3 V at most.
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
  module page, IMU tab, **TM171 settings**: **AgOpenGPS defaults**, rate 100 Hz, **Write to TM171**. Then the tractor's
  back.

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
| slow blink, once a second | the IMU sends, but nobody on the CAN bus takes the frames (the AiO board off, CAN H / L swapped or off, no termination) |
| quick blink, 5 a second | no yaw: the first 3 seconds, the board's IMU restarting, or no IMU (a TM171 that stopped, the board's IMU not answering) |

LED1 (**PWR**) is the board's 3.3 V.

## Check on the bench

The board on USB, the Arduino IDE's Serial Monitor at 115200. At start-up it says whether the board's IMU answers and,
after up to 3 s, which IMU it uses. Then, once a second, a line such as

```
yaw 12.34 deg, 0.00 deg/s, board IMU 100 Hz, starts 1, bad readings 0 | CAN queued 101, waiting 0, not sent 0, bus off 0
```

or, with a TM171:

```
yaw 12.34 deg, 0.00 deg/s, TM171 100 Hz, QoS 4, bad frames 0 | CAN queued 101, waiting 0, not sent 0, bus off 0
```

- **board IMU NOT FOUND** at start-up: the board's IMU does not answer (a soldering fault: ask JLCPCB); a TM171 on J5
  still works.
- **starts** growing: the board's IMU keeps losing its settings (its 3.3 V dips?).
- **TM171 0 Hz**: nothing from the TM171 (its TXD to J5 TX? its power? its UART at 115200?).
- **waiting** at 8 and **not sent** growing: nobody on the bus acknowledges (the AiO board off, CAN H / L swapped or
  off, no termination). *Queued* frames are only sent once acknowledged; with the board on, *waiting* stays near 0.
- **CAN start, try N: NOT STARTED**: the chip's CAN part did not start; it tries again every 2 s.
- Turn the board by hand: the yaw follows (clockwise seen from above, the yaw grows), and the rate shows while it turns
  and about 0.00 at rest.
- On the AiO board's page, Status tab: the card **Wheel IMU** appears with the first frame, about 100 frames a
  second and the IMU's rate (the card still says "Its TM171" for either IMU).

## What it sends

CAN 2.0A (11-bit ids), 250 kbit/s, 8 bytes:

| Id | When | Bytes |
|---|---|---|
| 0x300 | every yaw (100 a second), and at least every 20 ms | 0-1 yaw × 100 (signed, big-endian, −18000..18000; clockwise seen from above with the board's IMU); 2-3 yaw rate × 100 (°/s); 4 bit 0 valid (a yaw in the last 100 ms); 5 a counter; 6 the TM171's QoS (7 = none, always 7 with the board's IMU); 7 the IMU: 0 a TM171, 1 the board's LSM6DSK320X |
| 0x301 | once a second | 0 the node's version (2); 1 the IMU's yaws in the last second; 2-3 bad readings since start-up (TM171 frames with a bad checksum, or the board's IMU not answering); 4 QoS; 5-6 minutes since start-up; 7 CAN frames not sent in the last second |

The 0x300 frame is the one of the wheel IMU node of NikName227's AOG_v4_Firmware_WebConfig (bytes 0-4; that firmware
leaves 5-7 alone), so either firmware can read this node. Only the layout is taken from there, no code. The Teensy
firmware reads bytes 0-6 and does not look at byte 7 yet.
