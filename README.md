# Boards

Hardware and firmware for the AgOpenGPS **AiO v4.5** autosteer boards (Micro and Standard), plus section controllers for a field sprayer and a no-till seed drill. Everything here works with [AgOpenWeb](https://github.com/AgOpenGPS-Official/AgOpenWeb) and [AgOpenGPS](https://github.com/AgOpenGPS-Official/AgOpenGPS).

> [!WARNING]
> This firmware steers a tractor. Test every new version on the bench before you use it in the field. It comes with no warranty.

## What's inside

| Folder | What it is |
|---|---|
| [`Firmware/v4.5_AiO_WEB`](Firmware/v4.5_AiO_WEB) | Teensy 4.1 firmware for the AiO v4.5 Micro and Standard. Handles the GPS (UM982, F9P, X20P or dual F9P), the IMU (TM171 or BNO085) and autosteer (Cytron, IBT2, Danfoss or Keya). Has its own web page for status, settings and firmware updates over the network. |
| [`Firmware/v4.5_AiO_WEB/v4.5_XIAO_ESP32`](Firmware/v4.5_AiO_WEB/v4.5_XIAO_ESP32) | Program for a Seeed XIAO ESP32C3 or ESP32S3 on the GPS2 port. The XIAO runs its own Wi-Fi network, so you can check the module from your phone without the tablet. |
| [`Firmware/v4.5_AiO_WEB/v4.5_XIAO_ESP32_bin`](Firmware/v4.5_AiO_WEB/v4.5_XIAO_ESP32_bin) | The XIAO program, compiled and ready to install. |
| [`Firmware/WheelImu_Node`](Firmware/WheelImu_Node) | Wheel IMU node (test): the program of the wheel IMU board on the steered wheel's knuckle; it puts the yaw of the board's own IMU (or of a TM171 or a BNO085 wired to it) on the AiO board's CAN bus. The Teensy shows a second wheel angle next to the WAS, or steers by it when you choose so on its page. Compiled in [`WheelImu_Node_bin`](Firmware/WheelImu_Node_bin). |
| [`Firmware/simulator`](Firmware/simulator) | The web pages of the Teensy, the XIAO and the ESP32 seed drill and sprayer modules with pretend boards behind them, to try online without a board: **[renatorgr.github.io/Boards](https://renatorgr.github.io/Boards/)**. Rebuilt from the code on every change. |
| [`AiO_Micro45_XIAO_C3`](AiO_Micro45_XIAO_C3) | Adapter board (KiCad) that plugs a XIAO into the GPS2 socket of the AiO v4.5 Micro. Gerber, BOM and CPL files are ready to order from JLCPCB. |
| [`AiO_Std45_XIAO_C3`](AiO_Std45_XIAO_C3) | The same adapter for the AiO v4.5 Standard. |
| [`AiO_Micro45_IMU`](AiO_Micro45_IMU) | Small board (KiCad) with an ST LSM6DSK320X IMU that plugs into the BNO085 slot of the AiO v4.5 Micro, in the Adafruit BNO085's place; the Teensy reads it on I2C. Gerber, BOM and CPL files for JLCPCB. |
| [`LED_Bezel`](LED_Bezel) | A small 3D-printed comb (OpenSCAD and STL) that slides over the three front LEDs of the AiO v4.5 so each one lights only its own window on the panel. |
| [`Relay24_ESP32`](Relay24_ESP32) | Relay board (KiCad) for an ESP32 DevKitC: 24 DPDT relays that drive 12 V linear actuators in both directions, a network socket and 12 V in, for the seed drill's sections. Gerber, BOM and CPL files for JLCPCB. |
| [`WheelImu_Board`](WheelImu_Board) | Board (KiCad, schematic and PCB, JLCPCB files) for the wheel IMU node: an ESP32-C3 chip and an ST LSM6DSK320X IMU soldered on by JLCPCB, USB-C to program it, CAN to the AiO board and 12 V in, 43 × 38 mm for the knuckle, with a 3D-printed box (`box/`); a TM171 can be wired in on a short cable. |
| [`Seeder/Seeder_ESP32`](Seeder/Seeder_ESP32) | Program for the Relay24_ESP32 board (or a KinCony KC868-A32: ESP32, 32 relays, network cable) that runs the 19 sections of the no-till seed drill, one linear actuator each, on command from AgOpenWeb or AgOpenGPS (the official machine-module messages, PGN 229 for sections 17–64). Has its own web page for setup and updates. |
| [`Sprayer/Sprayer_ESP32`](Sprayer/Sprayer_ESP32) | Program for an ESP32 relay board (the ESP32_Relay_X8, or a plain ESP32 with relay modules, up to 16 relays) that runs the sprayer sections over Wi-Fi. Opens and closes the section valves on command from AgOpenWeb or AgOpenGPS (the official machine-module messages), reports boom pressure and flow, and has its own web page for setup and updates. |
| [`Sprayer/Sprayer_Nano`](Sprayer/Sprayer_Nano) | The earlier Arduino Nano + Ethernet version of the same sprayer controller. |
| [`Tests/ESP32_Modules`](Tests/ESP32_Modules) | Test harness: runs the real sprayer and seed drill programs on a PC with a pretend board, and plays five kinds of user against them (careful, never set up, wrong settings, modules or sensors in the wrong place, a bad network). Runs on every change to either program. |
| [`Tests/Teensy_AiO`](Tests/Teensy_AiO) | Test harness: runs the real Teensy firmware on a PC with a pretend Teensy and tractor, and plays six kinds of user against it on four kits (careful, never set up, wrong settings, wrong wiring, failures in the field, careless with a wheel IMU). Runs on every change to the firmware. |
| [`Tests/XIAO_ESP32`](Tests/XIAO_ESP32) | Test harness: runs the real XIAO program on a PC with a pretend XIAO, a pretend Teensy on its link, phones on its page and a tablet on its WiFi bridge, and plays five kinds of user against it (careful, never set up, wrong settings, wrong connections, a bad link). Runs on every change to the XIAO program. |
| [`Tests/WheelImu_Node`](Tests/WheelImu_Node) | Test harness: runs the real program of the wheel IMU board on a PC, with its own IMU, a TM171 or a BNO085 and a CAN bus that fail at random. Runs on every change to that program. |

Each folder has its own README with the details.

## Status

- **Teensy firmware v4.5:** runs on the bench with a UM982, F9P or X20P and a TM171 or BNO085. The dual F9P, the Keya motor and steering with a BNO085 have not been tried on a tractor yet.
- **XIAO program v4.5:** must match the Teensy firmware version.
- **AiO_Micro45_IMU:** schematic and PCB drawn (v0.1) with the JLCPCB files; the Teensy firmware does not read it yet.
- **Adapter boards and Relay24_ESP32:** designed and checked in KiCad, but not built or tested yet.
- **WheelImu_Board:** schematic and PCB drawn (v0.4, 43 × 38 mm, the bare ESP32-C3 chip) with the JLCPCB files; not ordered or built yet.
- **Sprayer ESP32 v0.10:**
  - Runs on the bench (page, Wi-Fi), and was first used on the sprayer on 22 Nov 2026.
  - Also builds for a plain ESP32 with relay modules (up to 16 relays).
  - Sensor dividers use 10 kΩ and 22 kΩ resistors from a common kit.
  - The sensors fitted are ticked on its page. With none, it sends no PGN 160.
  - The Nano version (v0.3) is kept as it was.
- **Seeder ESP32 v0.2:**
  - The seed drill part of Sprayer ESP32 v0.8, in its own folder.
  - 19 sections over the network cable, relay 1 = section 1 and so on.
  - On the Relay24_ESP32 board (default) or a KC868-A32.
  - Written from the board design and KinCony's pin list, not yet run on a board.

## Getting started

### Teensy firmware

1. **First install:** connect the Teensy over USB, open the `.hex` file from [`Firmware/v4.5_AiO_WEB`](Firmware/v4.5_AiO_WEB) in Teensy Loader, then press the button on the Teensy.
2. **Web page:** open `http://192.168.5.126/` (or `http://aio.local/`) in a browser on the same network.
   - The third number follows the subnet set in AgOpenWeb.
   - It can also be changed from the XIAO's WiFi page (WiFi tab → Module network).
   - To see the page before you have a module: the [simulator](https://renatorgr.github.io/Boards/).
3. **Updates:** on the web page, go to **Firmware** and choose a new `.hex` file, or click **Install from GitHub**. The page checks this repository for new versions.

### XIAO

1. **First install:** over USB-C, using the `…_USB.bin` file for your XIAO and the [esptool-js](https://espressif.github.io/esptool-js/) web page. Step-by-step instructions are in the [`v4.5_XIAO_ESP32_bin` README](Firmware/v4.5_AiO_WEB/v4.5_XIAO_ESP32_bin).
2. Join the `XIAO-xxxx` Wi-Fi network (password `agopengps`) and open `http://192.168.4.1/`.
3. **Updates:** over Wi-Fi from the XIAO page.

### Seed drill

The [`Seeder_ESP32` README](Seeder/Seeder_ESP32) has:

- choosing the board
- wiring (actuators, end switches)
- the first upload, the setup and a bench test

Its web page can be tried without the board in the [simulator](https://renatorgr.github.io/Boards/seeder/).

### Sprayer

The [`Sprayer_ESP32` README](Sprayer/Sprayer_ESP32) has the wiring, the first upload, the Wi-Fi setup and a bench test.

- Its web page can be tried without the board in the [simulator](https://renatorgr.github.io/Boards/sprayer/).
- The pressure, flow and alarms show in the [AgOpenWeb fork with the sprayer readout](https://github.com/renatorgr/AgOpenWeb).
- The older Nano version is in [`Sprayer_Nano`](Sprayer/Sprayer_Nano).

## Building from source

- Arduino IDE 1.8 or 2.x with **Teensyduino 1.58**.
- Board settings: Teensy 4.1, USB Type "Serial", CPU Speed 600 MHz, Optimize "Faster".
- No extra libraries needed: everything the sketch uses is in its folder or comes with Teensyduino.
- GitHub Actions compiles the Teensy firmware on every pull request. A green check means it builds. The `.hex` file is under **Artifacts** on the run's page.

## Credits and licence

This work builds on the AgOpenGPS project and its community. Who made what, with the links and the licences:

- the [Teensy firmware](Firmware/v4.5_AiO_WEB/README.md#credits-and-licence) (the full list) and the [XIAO program](Firmware/v4.5_AiO_WEB/v4.5_XIAO_ESP32/README.md#credits-and-licence)
- the [sprayer](Sprayer/Sprayer_ESP32/README.md#credits-and-licence), [seed drill](Seeder/Seeder_ESP32/README.md#credits-and-licence) and [wheel IMU](Firmware/WheelImu_Node/README.md#credits-and-licence) programs
- the boards: [wheel IMU](WheelImu_Board/README.md#credits), [IMU for the Micro](AiO_Micro45_IMU/README.md#credits-and-licence), [Relay24](Relay24_ESP32/README.md#credits), the XIAO adapters ([Micro](AiO_Micro45_XIAO_C3/README.md#credits), [Standard](AiO_Std45_XIAO_C3/README.md#credits)) and the [LED bezel](LED_Bezel/README.md#licence)

Anything new from others gets its line there in the same pull request that brings it in. A check on every pull request (`.github/scripts/check_credits.py`) fails on a library or a link to another project that no list names.

- **Teensy and XIAO firmware:** GNU General Public License v3 or later. See [`COPYING`](Firmware/v4.5_AiO_WEB/COPYING).
- **Adapter boards:** same licence as the AgOpenGPS boards they fit.
