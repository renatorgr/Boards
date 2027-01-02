# CLAUDE.md

This file guides Claude Code (claude.ai/code) when working on the Teensy firmware in this folder.
The user-facing description (what each setting does, how to install, what the web page shows) is in
`README.md`. This file is for whoever changes the code.

## Project Overview

**v4.5_AiO_WEB** is the Teensy 4.1 firmware for the **AiO v4.5 boards** (Micro and Standard, same Teensy
wiring), for AgOpenWeb and AgOpenGPS. It is not the official AgOpenGPS firmware: it started from the AiO v4
firmware (27.04.2025), chriskinal's AOG_Teensy_UM982 and Balázs Gunics' V4.1, and took some ideas from the
official AiO 26 firmware (`AgOpenGPS-Official/Firmware_Teensy_AiO_26`, which is for the **AiO v5** board:
other pins, PCA9685 outputs, QNEthernet, so its code cannot be copied here as it is).

It provides:
- GNSS: UM982 (dual antenna, HPR), u-blox F9P / X20P (single), or dual F9P (second F9P on the GPS2 port)
- IMU: TM171, BNO085 (RVC on Serial5, or I2C) or LSM6DSK320X (I2C), roll always, heading when there is no dual heading
- Output to the program on UDP 9999: AgOpenWeb "standard set" or AgOpenGPS "classic" `$PAOGI` / `$PANDA`
- Autosteer: Cytron / IBT2 / Danfoss through the PWM outputs, or a Keya motor on CAN3
- Autosteer safety: WAS check, angle / speed cut-offs, Keya heartbeat, hardware watchdog, crash report
- Web page on the module (port 80): status, messages, settings, GPS receiver tools, Machine tab, OTA update
- Links to companion modules: XIAO ESP32 on the GPS2 port, the machine module (sprayer or seed drill, IP .123)

The owner, Renato, is a farmer and beginner programmer. GitHub builds the published `.hex` (below); he can still
build one in the Arduino IDE for the bench, and installs over USB or from the web page. Explain changes to him simply.

## Build

The build is the **Arduino IDE** (1.8 or 2.x) with **Teensyduino 1.58** (1.57 and 1.59-1.60 also build; 1.62
with gcc 15 has not been checked).

- Open `v4.5_AiO_WEB.ino`. Board: Teensy 4.1, USB type Serial, CPU 450 MHz (since 4 Nov 2026; the Action builds at 450 too), Optimize "Faster".
- Sketch → Export compiled binary writes `v4.5_AiO_WEB.ino.hex` into this folder.
- No extra libraries to install: NativeEthernet, FNET, FlexCAN_T4, Wire, EEPROM come with Teensyduino; the
  BNO085 library, ADS1115-Lite, the NMEA parser and FlasherX are copies inside this folder.
- Command line equivalent (Teensy core from `https://www.pjrc.com/teensy/package_teensy_index.json`):
  `arduino-cli compile --fqbn teensy:avr:teensy41:usb=serial,speed=450,opt=o2std,keys=en-us --export-binaries Firmware/v4.5_AiO_WEB`

**Claude's cloud sessions cannot compile this firmware**: pjrc.com, arduino.cc and the PlatformIO registry
are blocked there. GitHub can: the "Teensy firmware" workflow compiles every pull request with Teensyduino 1.58
and the IDE's settings (the "build" check), and after a merge to `main` that changed the sketch or its build
settings, its "publish" job puts that `.hex` in this folder (`v4.5_AiO_WEB.ino.hex`), pushed with the secret
`PUBLISH_TOKEN` of the environment `publish` (README).
Read the code carefully and wait for the "build" check; never commit a `.hex` yourself.

`Tests/Teensy_AiO/run.sh` does run there: it builds this firmware for the PC with a pretend Teensy core and plays
five kinds of user against it on a pretend tractor (the "Teensy harness" check; its README). Run it after a change.
Its `tools/prep.py` changes a few things in a copy (the `asm` interrupt entries, the RAM2 crash record addresses,
`FLASH_BASE_ADDR` in `FlashTxx.h`, `otaPutByte` in `zOTA.ino`): when one of them moves, prep.py stops with a message
or the harness fails at once, so the harness follows the change in the same pull request.

`Tests/XIAO_ESP32/run.sh` does the same for the XIAO program (`v4.5_XIAO_ESP32`; the "XIAO harness" check; its
README), with a pretend Teensy that follows `zXiao.ino`: a change to the link (`zXiao.ino`, `zXiao.h`, `xLink.h`)
goes into its `harness/teensy.cpp` in the same pull request.

`Tests/Teensy_AiO/fault/run.sh` runs the crash hook's assembly (`faultHook`, zSafety.ino) on a pretend Cortex-M7 (QEMU; the
"crash hook" check): it takes `faultStack` and `faultHook()` out of `zSafety.ino` by their first lines, so keep those.

There is no PlatformIO build (`platformio.ini`) and no `src/` folder: the Arduino IDE builds every `.ino`,
`.cpp` and `.c` in this folder, and ignores the XIAO subfolders.

## How the Arduino IDE builds the .ino files (important)

All the `.ino` files are **one C++ file**: the IDE puts `v4.5_AiO_WEB.ino` first, then the other `.ino`
files in alphabetical order, generates prototypes for the functions, and compiles the result. So:

- A global variable defined in one `.ino` is visible in the `.ino` files **after** it, not before. That is
  why most files start with `z` (they come after `Autosteer.ino`, `AutosteerPID.ino`, `KeyaCANBUS.ino`,
  `TM171.ino`).
- When an earlier file needs a name from a later one, declare it in the matching `z*.h` header (e.g.
  `keyaLost` is declared `extern` in `zSafety.h`, `wimuFrame` / `wimuJson` in `zWheelImu.h` for `KeyaCANBUS.ino` and
  `zWeb.ino`) and include that header at the top of `v4.5_AiO_WEB.ino`.
- The `.cpp` / `.c` files (`BNO08x_AOG.cpp`, `zADS1115.cpp`, `FlashTxx.c`) are compiled separately and see
  only what they include.
- Do not add a `.cpp` that uses globals from the `.ino` files without `extern` declarations in a header.

## Folder Structure

```
Firmware/
├── v4.5_AiO_WEB/                 # this firmware (folder name = main .ino name = FW_NAME)
│   ├── v4.5_AiO_WEB.ino          # globals, setup(), loop()
│   ├── *.ino / *.h / *.cpp / *.c # the modules below (flat: the Arduino IDE needs them here or in src/)
│   ├── v4.5_AiO_WEB.ino.hex      # compiled firmware (Teensyduino 1.58), put here by GitHub after each merge
│   ├── README.md                 # user documentation
│   ├── CLAUDE.md                 # this file
│   ├── COPYING                   # GPL v3
│   ├── v4.5_XIAO_ESP32/          # the XIAO ESP32C3 / S3 program (separate Arduino sketch)
│   └── v4.5_XIAO_ESP32_bin/      # the XIAO program compiled (.bin, also _USB.bin)
├── WheelImu_Node/                # the wheel IMU node (WheelImu_Board on the knuckle, CAN 0x300; zWheelImu.ino reads it)
├── WheelImu_Node_bin/            # the node compiled (WheelImu_Node.bin, install over USB-C at 0x0)
├── simulator/                    # the web pages with a pretend module (GitHub Pages)
└── *.png                         # screenshots of the web pages
```

## Module Organization

The files are flat, but they group into modules like the AiO 26 `lib/aio_*` folders.

### Main
| File | Purpose |
|------|---------|
| `v4.5_AiO_WEB.ino` | Serial ports, buffers, UDP sockets, Keya state, `setup()` (start-up order) and `loop()` (steps) |
| `zVersion.h` | `FW_VERSION`, `FW_NAME` |

### Steering (AiO 26: `aio_autosteer`)
| File | Purpose |
|------|---------|
| `Autosteer.ino` | Pins, steer settings / config (EEPROM 10 / 40 / 60), WAS (ADS1115) and WAS map, switches, min / max speed, UDP 8888 PGNs (`ReceiveUdp`), 40 / 100 Hz `autosteerLoop()` (`steerLoopApply`), PGN 253 / 250 |
| `AutosteerPID.ino` | PID and output: Cytron, IBT2, Danfoss, Keya; soft start |
| `KeyaCANBUS.ino` | Keya on CAN3 (250 kbit/s): heartbeat, enable / speed commands, its current smoothed (`keyaAmps`, the kickout sensor), slip; up to 4 frames a pass, the standard (11-bit) ones to `wimuFrame` |
| `zKeyaZero.ino` | a Keya without a WAS (`keyaWas` in Autosteer.ino): its wheel zero, found per GPS epoch while driving straight (`keyaZeroEpoch`, from `gnssProcess` after `wheelAngleFromHeading`), set by `/api/keya` act=zero, forgotten when the heartbeat is lost (`keyaZeroForget` in `keyaCheck`); until known `keyaZeroCheck` blocks autosteer like `keyaCheck` (`kzBlock`, `SO_KEYA_ZERO`); JSON `steer.keya.zero`, `steer.kzKnown` / `kzBlock` |
| `zCanMonitor.ino` | the CAN tab: every frame `KeyaBus_Receive()` reads counted by identifier (`canMonitorFrame`, table in DMAMEM, 64 identifiers) and kept one by one for the page's "Record its CAN bus" (`canLogText`, the last 4096 in DMAMEM; FlexCAN's `overrun` flag counted as lost), `/api/can` (GET the table, `?from=` the frames, POST act=clear), `steer.can` in the status; only listens |
| `zTractorCan.ino` / `.h` | a steer-ready tractor through its own CAN bus (CAN3), ported from the official `AIO_v4_CANBUS_Firmware` (GPL v3): the brand chosen in Settings (`tractorBrand`, EEPROM 292; `tractorSteer()` = chosen, no Keya, not an implement), off by default and then nothing is sent. Order: Keya, tractor brand, wheel IMU, WAS. `tcanFrame` from `KeyaBus_Receive()`, `tcanPid` instead of the PWM and `tcanDrive` instead of the motor output (AutosteerPID.ino), the loop at 25 Hz (`steerLoopApply`), `tcanPressed` = the tractor's button (Button mode). `tcanSteerCheck` / `tcanFollowBad` block autosteer (`tcBlock`, `SO_TRACTOR`, why = `TractorWhy`); JSON `steer.tractor`, only with a brand chosen. Never tried on a tractor |
| `zWheelImu.ino` / `.h` | the wheel IMU node on CAN3 (id 0x300 yaw, 0x301 health), or a TM171 on Serial3 in place of the radio (`port3`, EEPROM 300, `wheelOnPort3()`; its yaw is turned into the node's frame, so every check is the same code): shown as a test, or, chosen in Settings (`wasFrom`, EEPROM 288, `wasIsImu()`), the wheel angle autosteer steers by instead of the WAS. Wheel angle = the node's yaw changes minus the tractor IMU's (`imuYawUs` stamps each new tractor yaw in TM171.ino / zImu.ino), zero / scale / drift per turn learned from the GPS (bicycle model, `wheelbaseM`), 5-minute history in DMAMEM, JSON `steer.wimu`, `/api/wimu`. How it is fitted and set is checked in the first turn (`wimuTrackCheck`, `wimuFitCheck`, states `WS_*`); as the WAS, `wimuSteerCheck` blocks autosteer until the angle is known and cuts it when an IMU is lost or it does not match the GPS (`wimuOdd`, `SO_WHEEL_IMU`) |
| `zSafety.ino` / `.h` | WAS check, why autosteer went off, PGN 221 text to the program, watchdog, crash hook, boot reason, `loopStep` names, the chip's temperature (`cpuTempTick`) |
| `zADS1115.cpp` / `.h` | ADS1115-Lite (WAS on I2C, Wire1) |

### GNSS (AiO 26: `aio_navigation`)
| File | Purpose |
|------|---------|
| `zHandlers.ino` | GGA / VTG / HPR handlers, epoch assembly, IMU heading fusion, standard / classic output, PGN 247 vehicle geometry |
| `zNMEAParser.h` | NMEA parser (Glinnes Hulden, CC0) |
| `zDualF9P.ino` | Second F9P on Serial2: UBX-NAV-RELPOSNED → dual heading and roll; its flags (refPosMiss / refObsMiss, relPosHeadingValid) explain a missing heading |
| `zReceiver.ino` / `.h` | Receiver identification (VERSIONA / UBX-MON-VER), its temperature (UBX-MON-SYS; a UM982: HWSTATUSA), u-blox and UM982 settings from the web page, UBX frames taken out of the stream |
| `zRxCheck.ino` / `.h` | Receiver check: data at 460800, baud search, settings against the AgOpenGPS files |
| `zRxConfig.h` | AOGConfigOMatic settings (generated by a script, do not edit by hand) |
| `zRxPass.ino`, `zRfc2217.h` | The receiver bridge (README "Receiver firmware update over the network"): u-center on a PC talks to the receiver on Serial7 or Serial2 through TCP 2218 (plain) or 2217 (RFC 2217, `Rfc2217` follows the PC's speed changes); takes the loop over (`rxPassOn` / `rxPassLoop`, loop step 21) with the steering off; Stop or 15 min idle restarts the Teensy (`rxPassEnd`); a pause after a u-blox training sequence (`rxPassToReceiver`), the bytes after each speed change the PC asks in the Messages (`rxPassTrace*`), every UBX message both ways and the PC's purges, 16 lines for each exchange (`rxPassUbx*`). `zRfc2217.h` is plain C++ (no Arduino), also built by `Tests/Teensy_AiO/interop` against pyserial |
| `zUdpNtrip.ino`, `zRtcm.h` | NTRIP from the program (UDP 2233) to the receiver; RTCM message counter |

### IMU
| File | Purpose |
|------|---------|
| `zImu.ino` / `.h` | Which IMU is there (TM171, BNO085 RVC, BNO085 I2C, LSM6DSK320X I2C), BNO085 and LSM6DSK320X reading; frozen-IMU check (`imuFreezeCheck`: the same roll and heading for 3 s while driving → PGN 221 warning, `imuFrozen`) |
| `zRollCheck.ino` | The roll check (README "Roll check"): with a dual heading RTK fixed, the IMU's roll (`r` in `gnssProcess`) against the antennas' (`epochDualRoll`); learns which way it counts (correlation) and the normal difference (EEPROM 264), then a PGN 221 warning when it moves 1.5° for a minute; only a warning; JSON `dual.rck`, `act=rollrelearn` on `/api/imu` |
| `zStartDir.ino` | The start direction test (README "Start direction test"): it only MEASURES whether the IMU's accelerometer tells forward from reverse at a start from standstill, nothing is sent to the program. Samples from the TM171's object 41 (`startDirTm171Raw`, its raw output switched on for the session by `tm171RawLoop` in TM171.ino, never saved, never written with autosteer engaged, let go when the roll-pitch-yaw rate falls) or the LSM6DSK320X's registers (`lsmRawRead` in zImu.ino, 25 Hz); `startDirEpoch(now)` after `rollCheckEpoch` in zHandlers.ino; the choice at EEPROM 296; JSON `tm.sdir` (full status only), `act=startdir&on=1|0` on `/api/imu`. The method and its numbers are in the file's header; harness `user_start_dir.cpp` |
| `TM171.ino` | TM171 on Serial5: reading, and the gyro calibration from the web page (commands on TX5, pin 20: needs a wire to the TM171 RXD) |
| `BNO08x_AOG.cpp` / `.h` | SparkFun BNO080 library (MIT), AgOpenGPS version |

### Network and web (AiO 26: `aio_system`)
| File | Purpose |
|------|---------|
| `zEthernet.ino`, `zNet.h` | Ethernet start, IP, UDP sockets, mDNS (`aio.local`, `_http._tcp`: `mdnsStart`), the FNET stack polled from `loop()` (`netPoll`, `netDelay`) |
| `zWeb.ino` | Web server: one request at a time, `/api/*` endpoints, OTA upload, back to the previous firmware |
| `zWebPage.h` | The whole page (HTML / CSS / JS) as one `PROGMEM` string |
| `zWebJson.h` | Small JSON writer |
| `zOTA.ino`, `FlashTxx.c` / `.h` | Firmware update from the web page and from the XIAO link (FlasherX, `otaBegin` / `otaFeed` / `otaFinish` / `otaInstall`); the previous firmware kept at 2-4 MB (`otaPrevSave` inside `otaInstall`, `otaRevertInstall`, `otaSetup` validates the copy at boot) |
| `zStatus.ino`, `zStatusLog.h` | `[status]` messages, which program talks to the module (PGN 200 hello) |
| `zLeds.ino` | The three two-colour LEDs on the board: the AiO 26 meanings (link / program, fix quality + RTCM flick, steering state + button flick) or, with `ledMode` = `LED_MODE_OLD`, the old AiO v4 ones (link, dual / IMU heading, steering on / off; `ledsOld`) |
| `zSettings.ino` / `.h` | Web page settings block in the EEPROM (address 200); the installation note (address 1024, `cfgNote`, `noteLoad` / `noteSave`); the module's role (address 240, `roleNow` / `roleSaved`, `implementMode()`); the LEDs' meanings (address 256, `ledMode`, `ledModeLoad` / `ledModeSave`) |
| `zImplement.ino` | Implement mode (README "Implement mode"): the module as a GPS on an implement, its sentences to UDP 9990 (`implementSend`, from `sendLine`), the program's computer heard (`implementNoteProgram`), the WORK input read on every pass of `loop()` and taken when steady for 30 ms (`implementWorkPoll`), sent as the sentence's last field `W1` / `W0` (`implementWorkClosed`, from `sendClassic`), the page's `impl` object |

### Companion modules
| File | Purpose |
|------|---------|
| `zXiao.ino` / `.h` | XIAO ESP32 on Serial2 (460800): hello, PGN 141 / 142 / 143 / 144 / 145, frames to and from UDP; PGN 145 takes the loop over (`xiaoFwRun`, loop step 20) while a firmware comes over the link; the WiFi bridge (PGN 146-149: a program on the XIAO's own WiFi, `xiaoTakeNet` → `programPacket`, `xiaoNetOut`, `xiaoBridgeTick`); the page through the XIAO (PGN 150 / 151, `xiaoWeb`, `xiaoTakeWeb`, `xiaoWebPump`) |
| `zMachine.ino` | Machine module (IP .123: official Machine_UDP_v5, sprayer Nano / ESP32, seed drill ESP32) on UDP 9999: hello reply PGN 123, PGN 237, PGN 160, plus the program's PGN 229 (sections 1-64), for the Machine tab (read only) |

## Architecture Overview

### Communication flow
```
AgOpenWeb / AgOpenGPS (tablet)
   │  UDP 8888 in: PGN 254, 252, 251, 247, 229, 200, 201, 202  ──► ReceiveUdp() (Autosteer.ino)
   │  UDP 2233 in: NTRIP RTCM                              ──► udpNtrip() ──► receiver (Serial7)
   ◄── UDP 9999 out: NMEA per GGA epoch (zHandlers.ino), PGN 253 / 250 / 221 / 126 / 121 / 203
Receiver (Serial7, 460800) ──► parser (GGA, VTG, HPR) + ubxFeed() ──► gnssProcess() ──► UDP 9999
IMU (Serial5 or I2C) ──► imuProcess() ──► roll, heading
GPS2 port (Serial2, 460800) ──► dualF9pProcess() or xiaoProcess()
Keya (CAN3) ◄──► KeyaBus_Receive() / AutosteerPID.ino; every frame also ──► canMonitorFrame() (zCanMonitor.ino; CAN tab)
Tractor's steering controller (CAN3, a brand chosen) ◄──► tcanFrame() / tcanDrive() (zTractorCan.ino), 25 Hz
Wheel IMU node (CAN3, id 0x300) ──► KeyaBus_Receive() ──► wimuFrame() (zWheelImu.ino; the page, and the wheel angle when chosen)
  or a TM171 on Serial3 (`port3`) ──► wimuPort3Poll() ──► the same
Machine module .123 ──► UDP 9999 in ──► machineLoop() ──► web page Machine tab
Browser ──► port 80 ──► webLoop() (zWeb.ino)
```

### setup() order
`bootCapture` → `faultHookInstall` → LEDs → NMEA handlers → `settingsLoad` → serial ports → `xiaoSetup` →
`autosteerSetup` (ADS1115, EEPROM) → `EthernetStart` → `webSetup` → `netPollFromLoop` → `imuSetup` →
`CAN_Setup` → 2 s Keya heartbeat search (still polling IMU, GPS2, network; not in implement mode, which has no motor to
choose) → `gnssFlushAfterSetup` → `wdtStart` (2 s hardware watchdog).

### loop() steps
`loop()` sets `loopStep` before each part so a watchdog reset or crash can say where it was
(`stepName()` in `zSafety.ino`). A new part of the loop gets a new number **and** a name there.

| Step | Part |
|------|------|
| 14 | `netPoll()` network stack |
| 1 | `KeyaBus_Receive()` (Keya, wheel IMU frames) |
| 16 | `wimuLoop()`: the wheel's TM171 on Serial3 (`wheelOnPort3()`), the wheel IMU's tractor yaw, lost node, history (zWheelImu.ino) |
| 2 | USB serial (`!AOGR1` / `!AOGED`, bytes to the receiver) |
| 3 | receiver bytes → UBX / NMEA parser |
| 4 | `udpNtrip()` |
| 5 | radio (Serial3) → receiver |
| 6 | `imuProcess()` |
| 7 | `dualF9pProcess()`, `xiaoProcess()` |
| 8 | `gnssProcess()` output per epoch |
| 9 | `statusUpdate()` |
| 10 | `webLoop()` |
| 11 | `autosteerLoop()` (40 Hz inside) |
| 15 | `machineLoop()` |
| 13 | `receiverLoop()`, `rxCheckLoop()` |
| 12 | `ledsUpdate()`: the three board LEDs (zLeds.ino) |
| 20 | firmware update (zOTA.ino; from the XIAO link: zXiao.ino `xiaoFwRun`) |
| 21 | receiver bridge (zRxPass.ino `rxPassLoop`: the first thing in `loop()` while it is on; `netPoll`, `netDropUdp`, `webLoop` and the bytes, nothing else) |

There is no scheduler (AiO 26 has `SimpleScheduler`): every part runs each loop and keeps its own timers.

## Network

| Port | Direction | Use |
|------|-----------|-----|
| 8888 | in | PGNs from the program (`Eth_udpAutoSteer`) |
| 9999 | out | NMEA and PGNs to the program (`Eth_ipDestination`, x.x.x.255) |
| 9999 | in | Machine module PGNs (`Eth_udpModules`, zMachine.ino) |
| 2233 | in | NTRIP RTCM from the program |
| 5120 | out | source port of the GNSS output (`Eth_udpPAOGI`) |
| 9990 | out | implement mode only: the GNSS sentences (`$PANDA` / `$PAOGI` with one more field at the end, the WORK input: `W1` closed to ground, `W0` open), to the program's computer or x.x.x.255 (`IMPLEMENT_PORT`, zImplement.ino); then nothing goes to 9999 |
| 80 | TCP | web page |
| 2218 | TCP | receiver bridge, plain (only while it is on, zRxPass.ino): one PC, the bytes as they are, the speed set on the page or by `ubxfwupdate` (`/goform/setPortConfig`) |
| 2217 | TCP | receiver bridge, RFC 2217 (Telnet COM port control) for a COM port program on the PC: its speed changes reach the UART |

IP: `<networkAddress>.126` (`.120` when there is no ADS1115: GPS only, no autosteer; `.130` in implement mode); the first three numbers
are in EEPROM 60, default 192.168.5 (PGN 201 changes them and restarts).

## PGN Reference

PGN frame: `0x80 0x81 <source> <PGN> <length> <data...> <CRC>`, CRC = sum of bytes from index 2 to the
byte before it (low 8 bits).

### In (UDP 8888, source 0x7F)
| PGN | Name | Where |
|-----|------|-------|
| 254 (0xFE) | Steer data: speed, guidance status, set angle, sections; byte 10 the distance to the guidance line (the lightbar byte: 127 on the line, 2 cm per step, 255 none), `lineDist`, for the page only | Autosteer.ino |
| 252 (0xFC) | Steer settings: gains, PWM, WAS offset / counts | Autosteer.ino, EEPROM 10 |
| 251 (0xFB) | Steer config: invert, relay, motor driver, sensors; byte 7 the program's minimum steering speed (`aowMinKmhX10`, for the page only) | Autosteer.ino, EEPROM 40 |
| 247 (0xF7) | Vehicle geometry (AgOpenWeb): wheelbase; byte 23 the maximum wheel angle (`aowMaxSteerDeg`, for the page only, the firmware cuts at ±50°) | zHandlers.ino `vehicleGeometry()` |
| 229 (0xE5) | Sections 1-64 (bytes 5-12), with every 239 on a tool of 17+ sections; only for the Machine tab | zMachine.ino `machineNote229()` |
| 200 | Hello: answers 126 (steer) and 121 (IMU); tells AgOpenWeb from AgOpenGPS | Autosteer.ino, zStatus.ino |
| 201 | Subnet change → EEPROM 60, restart | Autosteer.ino |
| 202 | Scan request → 203 reply on 255.255.255.255:9999 | Autosteer.ino |

### Out (UDP 9999)
| PGN | Name |
|-----|------|
| 253 (0xFD) | Steer status: actual angle, switches, PWM |
| 250 (0xFA) | Sensor: pressure / current / a Keya's own current (amps x 32, `KEYA_AMPS_X`) |
| 221 | Text on the program's screen (autosteer off reason, restart) |
| 126 / 121 | Hello replies (steer, IMU) |
| 203 | Scan reply |

### XIAO link only (Serial2, never on the network)
141 status JSON (Teensy → XIAO), 142 log line (Teensy → XIAO), 143 XIAO info (XIAO → Teensy), 144 command
(XIAO → Teensy: 1 = the module's subnet a.b.c, saved and restart; `netSetSubnet`, zEthernet.ino), 145 firmware
update (both ways: XIAO → Teensy `[1 begin][flags][size LE32][name]`, `[2][seq LE16][≤252 bytes of .hex text]`,
`[3 end]`, `[4 cancel]`, `[5 revert]`; Teensy → XIAO `[cmd][seq LE16][0 ok / 1 refused][text]` for each one. Stop and
wait: the XIAO sends a piece only after the answer to the one before, because the Teensy writes flash sectors with
interrupts off and the LPUART FIFO is small; the Teensy answers a repeated `seq` again for a lost answer).
The WiFi bridge (22 Nov 2026, README "WiFi bridge"): 146 a datagram a program on the XIAO's own WiFi sent to UDP 8888
(XIAO → Teensy: `[its IP, 4 bytes][the datagram]`, taken by `programPacket(..., viaXiao = true)`), 147 its corrections
from UDP 2233 (XIAO → Teensy, to the receiver), 148 a datagram for that program's UDP 9999 (Teensy → XIAO, which sends it
to that address only), 149 the bridge's state (Teensy → XIAO, at 1 Hz and at each change: `[version 1][0 free /
1 a program on the cable has the module / 2 the program on the WiFi has it][0]`; a XIAO that does not hear it sends no 146;
version 2: it knows 150 / 151; version 3: 152 too). The module's page through the XIAO (XIAO README "The module's page through the XIAO"): 150 a
browser's request on the XIAO's port 8080 (XIAO → Teensy: `[1 open][session][window LE16]`, `[2][session][offset LE16][bytes]`,
`[3][session]` the browser went, `[4][session][count LE16]` answer bytes the browser took), 151 the answer (Teensy → XIAO:
`[2][session][offset LE16][≤240 bytes]`, `[3][session]` its end; never more than the window ahead of the count). `webLoop()`
serves it through `xiaoWeb` (a `Client`, zXiao.h) as one more connection; `/api/ota` and `/api/revert` are refused that way.
The section modules on the XIAO's WiFi (sprayer, seed drill; XIAO README "Section modules on the XIAO's WiFi"): the XIAO
itself passes the program's datagrams on to them and theirs on to the program, each to one address (`bridgeToModules()`,
`bridgeFromModules()`); their own hello reply and PGN 237 / 160 / 161 also come to the Teensy as PGN 152 (XIAO -> Teensy:
`[the module's IP, 4 bytes][the datagram]`, bridge version 3, `bridgeModToTeensy()`), for the Machine tab only
(`machineFromXiao`, zMachine.ino; never sent on).

### Machine module (UDP 9999 in)
123 the module's hello reply (sections on, 2 bytes; the official Machine_UDP_v5 leaves its checksum byte at 71, so it is taken without one), 237 the official module's periodic PGN (source 0x7F, a sign of life only) or, from 0x7B, the AiO v26 layout (sections 1-16 the module drives in bytes 5-6, lift, tramline, geo stop, status; Seeder_ESP32 adds sections 17-64 in bytes 13-18), 160 (0xA0) sprayer data from the Nano or ESP32 at .123; see `zMachine.ino` for the layouts. A module's sections come from its 237 when it sends one (the AiO v26 leaves them at 0 in its hello reply); up to 4 modules (IPs) are kept apart and their sections put together.

## Web Interface

One page (`/`) with tabs, drawn by JavaScript from JSON endpoints:

| Path | Method | Handler (zWeb.ino) |
|------|--------|-------------------|
| `/` | GET | the page (`WEB_PAGE`, zWebPage.h) |
| `/api/status` | GET | `apiStatus` (also sent to the XIAO as PGN 141) |
| `/api/log` | GET | `apiLog` |
| `/api/settings` | GET / POST | `apiSettingsGet` / `apiSettingsPost` |
| `/api/gps` | GET / POST | receiver check and u-blox settings |
| `/api/um982` | GET / POST | UM982 console |
| `/api/diag` | GET | diagnostic report |
| `/api/note` | GET / POST | `apiNoteGet` / `apiNotePost`: the installation note (POST body = the text itself, up to `NOTE_MAX` bytes) |
| `/api/revert` | POST | `apiRevert`: back to the previous firmware kept in the flash (zOTA.ino) |
| `/api/rxpass` | GET / POST | `apiRxPassGet` / `apiRxPassPost`: the receiver bridge (act=start port=0/1 baud=N, act=baud, act=stop = restart); while it is on every other POST but `/api/reboot` and `/goform/setPortConfig` (the bridge's speed, below) is refused (409), and `/api/ota` too |
| `/goform/setPortConfig` | GET / POST | `apiSetPortConfig`: u-blox's `ubxfwupdate` given `-p <address>:2218` takes the module for a u-blox network serial server and asks for each speed here (`portNum=17&baudRate=N`): the plain TCP speed, as act=baud; fields in the query or a POST form body; portNum missing or not 17 refused (400), the bridge off 409, another device than the bridge's PC 409 (`rxPassIsPc`, `webFrom`); a speed asked while the one before still waits for the PC's bytes is queued after it (`nextBaud`, `rxPassRawBaud`), a third one refused (409) |
| `/api/wimu` | GET | `apiWimu`: the wheel IMU's history as CSV rows from `?from=` (`wimuCsv`), first line `next,<10 digits>` = the row to ask from next (below `from`: the module restarted, the page says the file is cut short); 120 rows at most (`WIMU_CSV_ROWS`, written by hand: a page never holds the loop); a bad `from` 400 |
| `/api/can` | GET / POST | `apiCanGet` / `apiCanPost`: the CAN monitor's table (zCanMonitor.ino); act=clear empties it. GET `?from=N`: the frames from number N on as text, first line `<first>,<next>,<lost by the chip>` (10 digits each; `first` above N: let go of; `next` below N: the module restarted), then a line each: `micros()` hex, `x` / `s` (29 / 11-bit), identifier, data; a bad `from` 400 |
| `/api/keya` | POST | `apiKeyaPost`: act=zero, a Keya without a WAS: "The wheels are straight now" (zKeyaZero.ino); refused while autosteer is engaged (409) |
| `/api/reboot` | POST | restart |
| `/api/ota` | POST | firmware upload (zOTA.ino) |

The page never makes the loop wait for a browser for more than 3 s. The page itself (`WEB_PAGE`, about 120 KB) and the
JSON answers built in `webBuf` go out in pieces from `webLoop()` (`webTxStep`: up to 4 KB per call and never more than
the socket takes, so `client.write` never spins), so a page load does not hold the 40 Hz loop. The page carries an
ETag made of the build date and `Cache-Control: no-cache`: a browser that has this build's page sends `If-None-Match`
and gets a 304 (`webSendPage`). Short literal replies are written at once.

**Simulator** (`Firmware/simulator`, published at https://renatorgr.github.io/Boards/ by
`.github/workflows/simulator.yml`): the page above and the XIAO page with a pretend module answering these
endpoints (`sim-common.js`, `sim-xiao.js`). A field added to or renamed in a JSON reply here (or in the
XIAO's `apiState` / `apiTeensy` / `apiLog`) must be added to the simulator too, or the page shows a dash
there; the Action only checks that the pages open without errors. Its README says how to run it locally.

## Configuration and EEPROM

| Address | Content | Written by |
|---------|---------|-----------|
| 0 | `EEP_Ident` (2400) | first start |
| 10 | `steerSettings` | PGN 252 |
| 40 | `steerConfig` | PGN 251 |
| 60 | `networkAddress` (first three IP numbers) | PGN 201 |
| 200 | `WebSettings cfg` (magic 0x5A17, version 2, checksum) | web page |
| 240 | the module's role: magic 0x524C ("RL"), role (0 tractor, 1 implement), role ^ 0xA5; anything else reads as tractor (`roleLoad`, zSettings.ino). Not reset by the page's defaults; read once at start-up | web page (`role` in `/api/settings`) |
| 256 | the board LEDs' meanings: magic 0x4C44 ("LD"), mode (0 AiO 26, 1 old AiO v4), mode ^ 0xA5; anything else reads as AiO 26 (`ledModeLoad`, zSettings.ino). Reset by the page's defaults; used at once | web page (`ledMode` in `/api/settings`) |
| 264 | the roll check (zRollCheck.ino `RollCheckRecord`, 20 bytes): magic 0x5243 ("RC"), version 1, which way the IMU's roll counts, the IMU type and axis swap it was learned with, the normal difference antennas minus IMU and its spread, a check byte; anything else (0xFF after Learn again) reads as nothing learned. Not reset by the page's defaults | the firmware, once learned (`rckSave`); wiped by `act=rollrelearn` on `/api/imu` |
| 292 | the tractor steered through its own CAN bus: magic 0x4354 ("TC"), brand (`TractorBrand`, 0 none), brand ^ 0xA5; anything else reads as none (`tractorLoad`, zSettings.ino). Reset by the page's defaults; used at once, refused while autosteer is engaged | web page (`tractorBrand` in `/api/settings`) |
| 296 | the start direction test switched on (zStartDir.ino): magic 0x5344 ("SD"), on (0 or 1), on ^ 0xA5; anything else reads as off (`startDirLoad`, `choiceLoad`). Not reset by the page's defaults | web page (`act=startdir` on `/api/imu`) |
| 1024 | the installation note: magic 0x4E54, length (2 bytes), up to 1200 bytes of text (`cfgNote`, zSettings.ino) | web page (`/api/note`) |

The addresses must not move: settings must survive a firmware update.

### Adding a web page setting
1. Add the field to `WebSettings` in `zSettings.h` (use `reserved[]`; if the block grows, bump
   `SETTINGS_VERSION` and take over the older block in `settingsLoad()` like `settingsFromV1()`).
2. Default in `settingsDefaults()` and range check in `settingsSanitize()` (`zSettings.ino`).
3. Add it to the table in `apiSettingsPost()` and to `apiSettingsGet()` (`zWeb.ino`).
4. Add the control to the Settings tab in `zWebPage.h`.
5. Document it in the README settings table.

## Hardware Pin Reference

| Pin / port | Function |
|------------|----------|
| Serial7 (28 RX / 29 TX) | GNSS receiver, 460800 |
| Serial5 | TM171 or BNO085 RVC, 115200. TX5 (pin 20) is not wired on the board: the TM171 calibration needs a wire to the TM171 RXD |
| Wire (18 / 19) | BNO085 (0x4A / 0x4B) or LSM6DSK320X (0x6A / 0x6B) on I2C |
| Wire1 | ADS1115 (WAS) |
| Serial3 | correction radio (XBee), 115200 |
| Serial2 (7 RX / 8 TX) | GPS2 port: second F9P or XIAO, 460800 |
| CAN3 (30 / 31) | Keya and the wheel IMU node, 250 kbit/s |
| 2 / 3 / 4 | PWM1 (Cytron PWM, IBT2 LPWM) / PWM2 (IBT2 RPWM) / DIR1 (Cytron DIR, IBT2 enable) |
| 32 / 34 / 37 | steer switch / work switch / remote |
| A17 / A10 | current sensor / pressure sensor |
| 36 | speed pulse output |
| 5, 6, 9-13 | LEDs: PWR/ETH red / green, GPS red / green, STEER red / green (meanings in `zLeds.ino`), 13 = Teensy LED, GGA blink |

## Common Gotchas

1. **Safety first.** Anything that touches steering must fail safe: outputs off on doubt. Keep the WAS check,
   the angle / speed cut-offs, the Keya heartbeat timeout and the crash hook working.
2. **Never block the loop.** The steering runs from `loop()`. Use `netDelay()` instead of `delay()` after
   start-up, feed the watchdog (`wdtFeed()`) in any wait, and keep waits short.
3. **The network stack runs from `loop()`** (`zNet.h`): NativeEthernet's 1 ms timer is stopped on purpose.
   Do not start it again and do not call the network from an interrupt.
4. **.ino order** (see above): declare shared names in a `z*.h` header.
5. **Teensyduino 1.59+** split `HardwareSerial`: use the `TeensySerial` typedef from the main `.ino`.
6. **EEPROM**: addresses fixed, write only when a value changes.
7. **OTA marker**: `OTA_MARKER` in `zOTA.ino` (`AiO-WEB-OTA-1`) must stay the same, or modules in the field
   refuse the new firmware from the web page. The running firmware refuses a .hex without the marker it knows.
   Renamed on 22 Oct 2026 from `AOG-UM982-TM171-WEB-OTA-1`; the old name was carried in the image (and accepted)
   until 2 Nov 2026 and dropped on 3 Nov 2026 (both boards ran newer builds). A module still on a firmware from
   before 22 Oct 2026 takes a build from 22 Oct to 2 Nov 2026 first, or the new one over USB.
8. **GitHub update check**: the web page (and the XIAO page) fetch `https://renatorgr.github.io/Boards/firmware.json`
   (written by `Firmware/simulator/build.py`, published with the simulator on every change on `main`): the newest
   folder matching `^v(\d+(\.\d+)*)_AiO_WEB$`, its `.hex` and XIAO `.bin` files, and the `__DATE__ __TIME__`
   each was compiled at, read from the file. Newer = a higher version number, or the same number compiled later
   than the running program's `built`. Without firmware.json they list `Firmware/` on GitHub and compare the
   folder number only. The Teensy page downloads `<folder>.hex` or `<folder>.ino.hex` (the Arduino IDE's name);
   the XIAO `<folder>/vX.Y_XIAO_ESP32_bin/vX.Y_XIAO_ESP32C3.bin` or `S3`. Do not rename these, and keep the
   `built` field (`__DATE__ " " __TIME__`) in `/api/status` and the XIAO's `/api/state`.
9. **Debug switches** at the top of `zHandlers.ino` (`FUSION_DEBUG`, `RAW_NMEA_DEBUG`, `SEND_TO_USB`) must
   be 0 in a published build.
10. **Web page size**: `zWebPage.h` is one big string in flash; keep the JavaScript plain (no libraries). The string is
    closed and opened again once, around `__DATE__ " " __TIME__` (`PAGE_BUILT`, the page's own build date, compared with
    `built` of `/api/status`; the XIAO's `xPage.h` does the same): keep that line as it is, `Firmware/simulator/build.py`
    looks for it, and include the page header only from the `.ino` files (one build time).
11. **No `EthernetServer`**: the web server listens and accepts with FNET directly (`zWeb.ino`, `webListenStart`,
    `webAccept`). NativeEthernet's `EthernetServer::poll()` calls `fnet_socket_accept()` with an address length it
    never sets; FNET refuses the accept when that stack garbage is below 16, the one-place listen queue stays full
    and every later connection times out while UDP goes on (seen 2 Nov 2026 with the mDNS build). Any new TCP
    server in this firmware must accept the same way, with `fromLen = sizeof(from)`.
12. **Flash layout** (Teensy 4.1, 8 MB): 0-2 MB the firmware; 2-4 MB the previous firmware (`OTA_PREV_ADDR`,
    zOTA.ino: a header sector with magic, size, CRC-32, name and build date, then the image); 4-6 MB the update
    buffer (`OTA_BUFFER_ADDR`); the top 256 KB the EEPROM emulation (`FLASH_RESERVE`). FlasherX's `flash_move()`
    erases everything after the new firmware up to the EEPROM area, so `FlashTxx.c` has a keep window
    (`flash_keep_start` / `flash_keep_end`) that `otaInstall` sets to the previous-firmware area; `otaRevertInstall`
    sets it to 0 so the copy is consumed. A firmware larger than 2 MB would overlap the kept copy: `otaPrevSave`
    skips the copy then (no previous firmware), and the hex parser refuses any address at or past 2 MB
    (`OTA_BUFFER_SIZE`), so a firmware can never reach the kept copy.
    The copy itself (`flash_move_sector`, RAM) is read back sector by sector and written again until it is right, the
    watchdog fed from there; `Tests/Teensy_AiO/flash/run.sh` runs the real file on a pretend flash.
13. **RAM1 and the stack**: on the Teensy 4.1 all code runs from RAM1 (ITCM) unless marked `FLASHMEM`, and ITCM is
    taken in 32 KB blocks; variables (DTCM) share the same 512 KB and the stack gets the rest. Crossing a block costs
    32 KB of stack at once (4 Nov 2026: 1.4 KB of temperature code took the IDE's "code" from 261 576 B, 568 B of
    padding, to the next block; `diag.ram.stackFree` 46 KB -> 10 KB). New code that is not time-critical (web page
    answers, JSON, set-up, text) gets `FLASHMEM`; keep the steering, GNSS, IMU and anything that runs during a flash
    write (FlasherX, `FlashTxx.c` RAMFUNC) in RAM. The GitHub check fails under 32 KB "free for local variables".
    Variables count too, and `.data` (in RAM1) ends with the vector table, aligned to 1 KB: it grows in 1 KB jumps. String
    literals go there even in `FLASHMEM` functions, and so do gcc's tables for a `switch` that returns constants (`CSWTCH`):
    write new texts and JSON keys as `PSTR("...")` and name lists as a `PROGMEM` char table (21 Dec 2026, `zRollCheck.ino`,
    `zKeyaZero.ino`). Compare `.data` and the gap before `_VectorsRam` with main (`arm-none-eabi-nm -n`).
14. **XIAO web answers never hold up its loop** (13 Nov 2026): the XIAO program serves its page through
    `LinkWebServer`, a `WebServer` whose writes take what the connection takes and keep `linkPoll()` (the link to the
    Teensy and, since 22 Nov 2026, the WiFi bridge) going while
    the browser catches up (the core's own write waited up to 10 s on a weak WiFi link: no hello, "XIAO silent for
    10 s" in the Teensy log). Send every answer with `server.send` / `send_P` / `sendContent`, never
    `server.client().write()`; a handler that waits for something else calls `linkPoll()` itself (the module's
    firmware over the link keeps `teensy.poll()`: the bridge is down for it on both sides). The page has
    an ETag (build date, `Cache-Control: no-cache`, 304 when unchanged), as the Teensy page.
    Reading a request is the core's own code and waits too (22 Nov 2026): `LinkWebServer::handleClient()` hands the
    link to a second task (`linkTask`, the lock `linkLock`) for that time, and every handler takes it back
    (`LinkWebServer::on` / `onNotFound` wrap it in a `LinkTurn`). So: register handlers only through `server.on` /
    `server.onNotFound`; what the link task runs (`linkPoll()`: `teensy.poll`, `bridgePoll`) must never wait; and
    the watchdog is the program's own entry, answered with `stillHere()` in every wait of the loop's (not
    `feedLoopWDT()`), by the link task while the core waits for a browser. And a time read before
    `server.handleClient()` is older than the link task's time stamps: after it, read `millis()` again (`loop()`
    does), or `now - stamp` reads four billion.
15. **A timer where 0 means "not running"** is started with `msStamp(now)` (`zSafety.ino`), never `millis() | 1`
    (17 Nov 2026): on an even millisecond `| 1` is one millisecond ahead, the unsigned `now - timer` of the same loop
    pass reads four billion and `>= delay` is true at once (the kickout delay and the WAS check's two times were
    skipped that way, about every second time). Every stamp uses it since 21 Nov 2026 (about 40 were still `| 1`: a
    1 Hz job ran twice, "heard lately" read no, a page time read 49 days); the XIAO has its own (`xLink.h`).
    A stamp taken with `millis()` can still be a millisecond ahead of a `now` read earlier in the pass: compare those
    with `tmElapsed()` (`TM171.ino`, signed).
16. **Everything for the program goes through `progSend()` or `sendLine()`** (22 Nov 2026, the WiFi bridge): they
    send on the network cable, or to the XIAO (PGN 148) while the program is on the XIAO's WiFi (`xiaoBridgeWifi()`),
    never both. A new sender that calls `SendUdp` / `beginPacket` to `Eth_ipDestination` itself would be missing for
    a tablet on the WiFi. What a program sends arrives in `programPacket()` from either way; `viaXiao` marks the
    WiFi, where PGN 201 and 202 are not done. The cable always wins (`xiaoBridgeNoteCable`, 3 s).
    In implement mode (`implementMode()`, README "Implement mode") `progSend`, `SendUdp` to 9999 and the XIAO's frames send
    nothing, `sendLine` sends to UDP 9990 only, `programPacket` takes PGN 201 only (a hello is noted, not answered) and
    `Autosteer_running` is false: a new sender to the program must keep that, or the program gets a second GPS.

## Version and Publishing

- Version in `zVersion.h` (`FW_VERSION`). The XIAO program (`xVersion.h`) must have the same number.
- A new build of the same version needs nothing by hand for the Teensy: GitHub puts the `.hex` over the old one
  after the merge (the XIAO `.bin` files are still built and uploaded by hand); the build date in them makes it
  "new" for the pages (Common Gotchas, 8).
- A new version number is a new folder: copy `v4.5_AiO_WEB` to `vX.Y_AiO_WEB`, rename the main `.ino` to the same
  name, set `FW_VERSION`, put the XIAO `.bin` files in it. GitHub compiles the newest folder and puts its `.hex`
  there after the merge; never put or replace a Teensy `.hex` by hand (it would clash with that commit).
- Add a "Version X.Y" section to the README.
- README `## Changelog`: one row per day, newest first, a summary of at most 240 visible characters, with links to
  the sections that hold the details; the details themselves go in those sections (a new section when none fits),
  never in the row. `.github/scripts/check_changelog.py` runs on every pull request that touches a README
  (Actions, "Docs") and fails on a long row, a date out of order or a link to a heading that does not exist.

## Code Style

- Code, comments, web page and README in **English**.
- Each file starts with a short header: what it does, where it comes from (credits; the original notices stay whole),
  one line that points to the README changelog and the git log for the history, the GPL v3 licence line and
  `SPDX-License-Identifier: GPL-3.0-or-later`. No dated change lines in headers (they grew to 30 lines by November
  2026): the day's README changelog row and the commit message say what changed.
- Comments say why, in plain words; keep the existing density.
- Status messages: `[boot]` once per fact at start-up, `[status]` only on a change, `[web]` for page
  actions, `[xiao]` for the XIAO. In implement mode they say only what an implement's GPS does: no steering, WAS,
  Keya-search or operating-mode lines, UDP 9990 where a tractor's module names the program's 9999, and
  `classicReader()` (zStatus.ino) for who reads the classic sentence. A new line about steering or the program
  gets an `implementMode()` branch, and the same words in `Firmware/simulator/sim-common.js`.

## Third-Party Code (change only with a note in the file header)

| File | Origin | Licence |
|------|--------|---------|
| `BNO08x_AOG.*` | SparkFun BNO080 library, AgOpenGPS version | MIT |
| `zADS1115.*` | ADS1115-Lite, Terry Myers (from Adafruit's library) | BSD |
| `zNMEAParser.h` | NMEA parser, Glinnes Hulden | CC0 |
| `FlashTxx.*` | FlasherX, Joe Pasquariello | public domain |
| `zRxConfig.h` | AOGConfigOMatic, lansalot (generated) | as in the file |

## Comparison with the AiO 26 organization

AiO 26 uses PlatformIO (`platformio.ini`, `src/main.cpp`), one class per subsystem in `lib/aio_*/`
(`.h` + `.cpp`), a cooperative scheduler, a PGN router with callbacks, a GitHub Actions build, and design
notes in `docs/` and `knowledge/`. This firmware keeps the Arduino IDE sketch layout so Renato can build it
as he always has. The module tables above map each file to the AiO 26 module it matches. A move to `.cpp`
modules in `src/<module>/` is possible without leaving the Arduino IDE (it compiles a sketch's `src/` folder
too), one module at a time; see the project's plan before starting it.

## License

GPL v3 or later (file `COPYING`).
