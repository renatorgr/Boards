# v4.5_AiO_WEB

Teensy 4.1 firmware for the **AiO v4.5 boards** (Micro and Standard; both wire the Teensy the same way), for AgOpenWeb and AgOpenGPS.

It is the official AgOpenGPS AiO v4 Teensy firmware (`AIO_v4_Firmware_Keya_CANBUS_HPR_Dual_27.04.2025`) with the additions below.

> **Not tried on a tractor yet:** the dual F9P, the Keya motor, steering with a BNO085 or the LSM6DSK320X board. Check them on the bench first.

**Contents:** [What it adds](#what-it-adds-to-the-official-aio-v4-firmware) · [Changelog](#changelog) · [Compiling and first install](#compiling-and-first-install) · [Web page](#web-page) · [GPS receiver](#gps-receiver) · [IMU](#imu-tm171-or-bno085) · [Dual F9P](#dual-f9p-second-f9p-on-the-gps2-port) · [Steering](#steering) · [Autosteer safety](#autosteer-safety) · [Network stack](#network-stack) · [Main loop](#main-loop) · [Inputs](#inputs) · [Output to the program](#output-to-the-program-udp-9999) · [Setting up](#setting-up) · [Compile-time settings](#compile-time-settings-top-of-zhandlersino) · [Messages](#messages) · [LEDs](#leds) · [Files](#files) · [XIAO ESP32C3 / ESP32S3](#xiao-esp32c3--esp32s3) · [Credits and licence](#credits-and-licence)

## What it adds to the official AiO v4 firmware

| | Official AiO v4 | v4.5_AiO_WEB |
|---|---|---|
| **Web page on the module** | none | `http://192.168.5.126/`: status, messages, settings, GPS, IMU, Machine and Firmware tabs; refreshes at 1 Hz, never holds the Teensy up. |
| **Firmware update** | over USB | from the page: a `.hex` file, or straight from GitHub. The running firmware stays if anything fails. |
| **GPS receiver** | set up with AOGConfigOMatic on a PC | the Teensy finds the receiver's baud rate, identifies it (F9P, X20P, UM982, a second F9P), checks what it needs and loads the AgOpenGPS settings itself; u-blox and UM982 settings and a UM982 console on the page. |
| **IMU** | BNO085 | TM171, BNO085 (RVC or I2C) or LSM6DSK320X (I2C), found at start-up. TM171: gyro and new-install calibration, set-up check with one-click fix, and its settings, all from the page. |
| **Output to the program** | `$PAOGI` / `$PANDA` | the same, plus the standard sentence set AgOpenWeb reads (`GGA`, `VTG`, `THS`, `HPR`), chosen automatically from the program's hello. |
| **Autosteer safety** | kickouts | WAS voltage check (broken wire = autosteer blocked), a Keya cut by its own current when the wheel is held, Keya heartbeat lost = autosteer off, outputs off at once on a crash or a watchdog restart, and the reason autosteer went off on the program's screen. |
| **Steering settings** | fixed in the code | on the page: minimum and maximum speed, soft start, a Keya's soft step, kickout delay (pressure or current sensor). The wheelbase comes from AgOpenWeb; its maximum wheel angle and minimum steering speed are shown. |
| **Diagnostics** | serial prints | `[boot]` and `[status]` messages on the page, a diagnostic report file, why the Teensy last started (with the crash address), the longest loop time. |
| **Network** | NativeEthernet as it comes | the network stack runs from the loop (a browser could crash the Teensy); 8 KB buffers. |
| **XIAO ESP32 on the GPS2 port** | none | its own WiFi network and page: module status, messages, settings, update over WiFi; a [WiFi bridge](#wifi-bridge) for a tablet with no network cable. |
| **LEDs** | link, heading source | the AiO 26 meanings: program talking, fix quality with an RTCM flick, steering state and faults. The in-between state alternates red and green, readable through a panel window. |
| **Machine module** | none | a Machine tab that shows the machine module on UDP 9999: the official Machine_UDP_v5, the AiO v26's machine part, the sprayer module or the seed drill module (several at once), their sections, and the sprayer's pressure, flow, rate and alarms (PGN 160 and 161). |

The board accepts:

- **GPS**: UM982 (dual antenna), u-blox F9P / X20P (single antenna), or a second F9P on the GPS2 port
- **IMU**: TM171, BNO085 or LSM6DSK320X
- **wheel angle**: a WAS, a Keya's own position, or an IMU on the wheel ([wheel IMU](#wheel-imu))
- **steering**: hydraulic valve or motor through a Cytron or IBT2 driver, Danfoss valve, Keya motor on CAN, or a [tractor's own steering](#a-tractors-own-steering) through its CAN bus
- **optional**: a Seeed XIAO ESP32C3 / ESP32S3 on the GPS2 port (the port takes the XIAO or the second F9P, one at a time)

## Changelog

One row per day, in short; the details are in the sections of this file (the links). Older changes are in the git history.

| Date | What changed |
|---|---|
| 2 Jan 2027 | Autosteer waits [while a GPS receiver is set up](#while-autosteer-is-on); a slow one is [not lost](#receiver-check-gps-tab). [Save](#settings) sends only what changed. [Stopped or crashed](#watchdog-and-crash): off. An [update](#firmware-update-over-the-network)'s copy is read back. [Firmware tab](#the-tabs): the size. |
| 1 Jan 2027 | A Keya with Danfoss ticked steers right; [without a WAS](#keya-without-a-was) its zero stays in a bend. A failing [IMU](#imu-tm171-or-bno085) no longer holds the steering; one that starts late is found, one that froze is aligned again. [WAS converter](#was-check) late: autosteer waits for it. |
| 31 Dec 2026 | [Steer switch](#steering): after a kickout, switch off and on. [Keya without a WAS](#keya-without-a-was): zero kept after a power blip or backing out. AgIO's GPS tool waits with autosteer on. [TM171](#tm171-settings-from-the-page): *Recommended settings*. [CAN tab](#can-tab): clearer hint. [X20P](#receiver-check-gps-tab): HPG 2.12 fits too. |
| 28 Dec 2026 | The module tells AgOpenWeb which of its settings it takes, so that it unlocks them ([Left / right balance](#left--right-balance)). Off by default: [the wheel's TM171 wired to the Teensy](#without-a-node-a-tm171-on-the-radio-port), [a Keya that shakes on the line](#a-keya-that-shakes-on-the-line). |
| 25 Dec 2026 | The Messages go to [AgOpenWeb's day log](#the-messages-in-agopenwebs-day-log) as they are written (UDP 9991): a whole day is kept there, not the last 60 lines. Both roles. Rates in Hz on the page and in the log (CAN, IMU, start direction test). |
| 24 Dec 2026 | Page: no text leaves its card any more. A long value (RTCM corrections, Connections, Machine module, Sprayer) now goes on to the next line ([radio corrections](#radio-corrections-for-an-implements-gps)). |
| 23 Dec 2026 | [Start direction test](#start-direction-test): with a TM171 or an LSM6DSK320X, the IMU's accelerometer says at each start whether the tractor went forward or in reverse; two antennas say if it was right. It only measures, off by definition. |
| 22 Dec 2026 | [Wheel IMU](#wheel-imu) can [steer instead of the WAS](#steering-by-it), off by default. [A tractor's own steering](#a-tractors-own-steering) through its CAN bus, 8 brands, off by default. [CAN tab](#can-tab): a recording. Tabs and cards show [only with something on them](#the-tabs). One antenna: [backing out first](#steering-by-it) works. |
| 21 Dec 2026 | [Roll check](#roll-check) of the IMU against the two antennas (only a warning). [Keya without a WAS](#keya-without-a-was): autosteer waits until the wheel zero is found driving straight, or set on the page. New [CAN tab](#can-tab) that only listens. |
| 19 Dec 2026 | [Receiver firmware update](#receiver-firmware-update-over-the-network-gps-tab): a second X20P updated by the .bat; it stayed silent after Stop until a power cut, so the card and the .bat now say so. [Wheel IMU](#wheel-imu): the card says which IMU the node uses. |
| 18 Dec 2026 | [Wheel IMU](#wheel-imu): a TM171 on the knuckle (CAN 0x300) gives a second wheel angle, shown and logged, never used to steer. [LSM6DSK320X on I2C](#imu-tm171-or-bno085): the AiO_Micro45_IMU board in the BNO085 slot. |
| 16 Dec 2026 | [Receiver firmware update](#receiver-firmware-update-over-the-network-gps-tab): the card closed on the right firmware; program and file on their own lines; ubxfwupdate.exe and UBX113.bin from AOGConfigOMatic, no u-center 2; a .bat to double-click that checks the files and the bridge. |
| 13 Dec 2026 | [Receiver firmware update over the network](#receiver-firmware-update-over-the-network-gps-tab): u-blox's `ubxfwupdate` on a PC updates the receiver through the module (TCP 2218, safeboot: X20P 2.11 to 2.12 in 38 s); the card gives the command; UBX messages in the Messages. |
| 12 Dec 2026 | The tractor's module shares its radio's RTCM on the network (UDP 2233) for the implement's GPS, not while NTRIP arrives too ([radio corrections](#radio-corrections-for-an-implements-gps)). [Settings](#settings): Module role card just before Board LEDs. Title: Tractor or Implement ([Web page](#web-page)). |
| 10 Dec 2026 | [Implement mode](#implement-mode): the page and its question say renatorgr/AgOpenWeb reads the positions (Network IO > Implement GPS), not "for a logger, never to AgOpenWeb"; its Messages say nothing goes to the program's 9999. |
| 8 Dec 2026 | GitHub puts the compiled `.hex` here after a merge ([Compiling and first install](#compiling-and-first-install)). Board LEDs: AiO 26 or old AiO v4 meanings ([LEDs](#leds)). After a restart with an X20P, no UM982 card until the receiver is known ([The tabs](#the-tabs)); GNSS Setup row back. |
| 7 Dec 2026 | A firmware update with AgOpenWeb open stopped after 15 s on both boards: the program's packets filled the network stack's memory. They are now dropped while the file comes in ([Firmware update](#firmware-update-over-the-network)). Not compiled here. |
| 6 Dec 2026 | Sourcery, old PRs: a receiver settings file over 8 kB asked through the XIAO held the loop for 3 s and came cut; now in pieces, one over 16 kB refused there ([Receiver check](#receiver-check-gps-tab)). Not compiled here. |
| 5 Dec 2026 | Sourcery, old PRs: a WAS plug past 4.8 V is still a jump, none with a Keya as the angle ([WAS check](#was-check)); a closed program's speed dropped, counts 0 refused ([Steering](#steering)); notes off until read, a silent sprayer all orange ([tabs](#the-tabs)). Not compiled here. |
| 2 Dec 2026 | Own Teensy MAC: two AiO boards on one switch ([Network stack](#network-stack)). [Implement mode](#implement-mode): defaults, Keya fault, GGA with no time told right. Press note 40/100 Hz ([WiFi bridge](#wifi-bridge)). [Soft start](#soft-start) per side. Not compiled here. |
| 30 Nov 2026 | [Left / right balance](#left--right-balance) (PGN 251). AutoSteer press kept until read ([WiFi bridge](#wifi-bridge)). [Implement mode](#implement-mode): WORK input `W1` / `W0`; Messages without steering lines, no Keya wait. Not compiled here. |
| 27 Nov 2026 | The TM171's quality (QoS, 0 to 5) on the IMU card and tab ([IMU](#imu-tm171-or-bno085)). [Implement mode](#implement-mode): a spare module as a seed drill's GPS, to UDP 9990, never steers; role kept through a power cut; no steering cards on its page. Not compiled here. |
| 26 Nov 2026 | After a WAS jump, a gentle [test push](#test-push-after-a-jump): autosteer steers on only if the wheel angle follows it. A green dot on the Firmware button when [a newer firmware is on GitHub](#new-versions-from-github). Not compiled here. |
| 24 Nov 2026 | When the program asks to steer and two things block, its screen shows the fault still there (a silent Keya), not the one that is over (`WAS in range again`) ([Bench and messages](#bench-and-messages)). Not compiled here. |
| 23 Nov 2026 | The [dot at the top](#the-dot-at-the-top) has three colours, as on the XIAO, sprayer and seed drill pages: green = module and program talking, orange = no program, red = no answer. Not compiled here. |
| 22 Nov 2026 | [WiFi bridge](#wifi-bridge): a cable-less tablet steers, opens this page, sees section modules on the XIAO's WiFi. Refused update steers on ([Firmware update](#firmware-update-over-the-network)); short packets, bad PGN 201, damaged EEPROM, Min above Max checked ([Steering](#steering)). Not compiled here. |
| 21 Nov 2026 | Every timer that starts with the time now starts at the time itself: about 40 started a millisecond ahead half the time, so a message could be said twice or a time on the page read 49 days ([Main loop](#main-loop)). Not compiled in the cloud. |
| 19 Nov 2026 | A WAS plug out or a broken wire that reads inside 0.2-4.8 V is caught by the angle: a jump faster than wheels turn blocks autosteer, and wheels that do not follow at the Max Limit for 0.5 s turn it off ([WAS check](#was-check)). |
| 17 Nov 2026 | Changing the steer switch mode in the program with the module running no longer leaves autosteer off until a restart ([Steering](#steering)). The [kickout delay](#settings) and the [WAS check](#was-check)'s times always count: on an even millisecond they were skipped. |
| 13 Nov 2026 | A held Enter no longer answers the page's question too ([Web page](#web-page)). Firmware tab: one card for the firmware, and one box that says what a `.hex` holds before it is installed ([update](#firmware-update-over-the-network)). |
| 12 Nov 2026 | A WAS fault or a silent Keya is told on the program's screen again when its AutoSteer button goes on: on a bench with no WAS the button only went red, with no reason ([WAS check](#was-check)). |
| 11 Nov 2026 | **Keya**: holding the wheel cuts autosteer, by the motor's own current against the program's Current Turn limit ([Keya kickout](#keya-kickout)). After an update, an old page a browser kept fetches the new one by itself ([Web page](#web-page)). |
| 10 Nov 2026 | The UM982's temperature is read (`HWSTATUSA`); one a device does not give reads *not reported* ([Identification](#identification)). Tabs and light/dark button 44 px high, 8 px corners; network name `AiO-xxxx`, with a hyphen ([Web page](#web-page)). |
| 9 Nov 2026 | The page's questions (TM171, receiver set-up, settings, firmware, restart) in its own box: the browser's pop-ups show nothing inside an AgOpenWeb web card, so those buttons did nothing there ([Web page](#web-page)). |
| 7 Nov 2026 | Add-on card (`_aowcard._tcp`) under a unique name, on the Connections card. Status cards reordered, steering settings folded into Steering; Machine tab reads the sprayer's PGN 161 (rate, alarms) ([Web page](#web-page)). Shorter notes, short headers. |
| 4 Nov 2026 | Built at **450 MHz** (cooler; the loop has time to spare). Temperatures on the cards: the Teensy with its clock ([Firmware tab](#web-page)), the u-blox [receivers](#identification), the [TM171](#imu-tm171-or-bno085) and the [XIAO](#xiao-esp32c3--esp32s3). |
| 3 Nov 2026 | [Steering loop at 100 Hz](#settings) as a choice. [IMU frozen](#imu-tm171-or-bno085) warning. [Notes about this installation](#settings). [Main loop](#main-loop) fixes: GNSS data lost on the two-F9P board, page loads held the steering. [Dual F9P](#dual-f9p-second-f9p-on-the-gps2-port) says why there is no heading. Old [update marker](#firmware-update-over-the-network) gone. |
| 2 Nov 2026 | [Update from the XIAO page](#update-from-the-xiao-page). [Go back to the previous firmware](#going-back-to-the-previous-firmware), on both pages. The page is also at `http://aio.local/`. Fix: the page stopped answering seconds after start-up. |
| 1 Nov 2026 | Header and tabs stay at the top while the page scrolls. Plainer **On GitHub** row on the Firmware tab. |
| 31 Oct 2026 | GPS fix green whenever there is a position. **Install from GitHub** also sees a new build of the same version. |
| 27 Oct 2026 | A clearer reason when the program's screen button turns autosteer off. The WAS check flags a 3-wire sensor set to Differential. Machine tab: up to 64 sections, several machine modules together. |
| 26 Oct 2026 | Buttons greyed out while autosteer is on or the tractor moves. Machine tab fits a phone. The GPS2 port finds a XIAO or a second F9P by itself. |
| 25 Oct 2026 | Machine tab knows the official Machine_UDP_v5. LEDs: orange shown as red and green in turn. |
| 24 Oct 2026 | LEDs with the AiO 26 meanings. TM171 settings fixed. Receiver set up in one go. Module subnet changed from the XIAO page. The Firmware card shows what is inside a chosen `.hex`. |
| 23 Oct 2026 | TM171 calibrations, set-up check and settings on the IMU tab. Second F9P and both receivers set up automatically. |
| 22 Oct 2026 | Update marker renamed `AiO-WEB-OTA-1` (the old name is still accepted). Machine tab sections as coloured squares. |
| 21 Oct 2026 | Compiled on GitHub at every change. Machine tab (sprayer PGN 160). Wheelbase from AgOpenWeb (PGN 247). |
| 20 Oct 2026 | **Version 4.5**, from the AiO v4 firmware of 27 Apr 2025 and parts of the AiO 26 firmware: Keya, dual F9P, steering settings, the network crash fixed, pages in English. |

## Compiling and first install

- Arduino IDE 1.8 or 2.x with Teensyduino:
  - **1.58 recommended**: the `.hex` in this folder is built with it.
  - 1.57 also builds (older compiler).
  - 1.59 to 1.61 use the same compiler as 1.58 (1.59 and 1.60 checked: they build), but have not been tried on a tractor.
  - 1.62 brings a new compiler (gcc 15) and has not been checked.
- Board: Teensy 4.1, USB type Serial, **CPU 450 MHz**, Optimize "Faster".
  - 450 MHz since 4 Nov 2026: below 600 MHz the chip runs at a lower core voltage and stays cooler in a closed box, and the loop has time to spare (see Main loop).
  - 600 MHz works too.
  - The Firmware tab shows the clock the running build uses.
- Nothing else to install: the BNO085 library and the flash routines (`FlashTxx.c` / `.h`) are in the sketch folder, and FlexCAN_T4 comes with Teensyduino.
- Warnings do not stop the build; only an "error" does. The ones in NativeEthernet, FNET and mbedtls come with Teensyduino and are normal.
- `arm-none-eabi-g++ ... not found`: that Teensyduino's compiler did not install. Remove Teensy in the Boards Manager and install it again.

**Compiled on GitHub too:**

- Every pull request and every change on `main` that touches the firmware is compiled by GitHub (Actions, "Teensy firmware"), with Teensyduino 1.58 and the same board settings.
- A green tick on the pull request means it compiles; a red cross shows the error.
- The `.hex` (named `v4.5_AiO_WEB.hex`) is under **Artifacts** on the run's page, for 30 days.
- After a merge to `main` that changed the firmware or its build settings (this workflow), GitHub puts that `.hex` in this folder by itself (a "compiled by GitHub" commit), so nobody compiles and uploads it by hand. It is what "Install from GitHub" installs.
  - It needs, once, the secret `PUBLISH_TOKEN`: a fine-grained token of the repository owner (GitHub → Settings → Developer settings → Fine-grained tokens; only this repository; Contents read and write), saved in the repository's Settings → Environments → `publish` (Deployment branches: `main` only, so no pull request can read it) → Environment secrets. Without it, or once it expires, the publish job goes red and says so.
- It is a check, not a test: the bench test is still needed.

**Already compiled:** `v4.5_AiO_WEB.ino.hex` (Teensyduino 1.58, the name the Arduino IDE gives). The IDE ignores it and the XIAO folders.

- From a firmware that already has this web page: web page → Firmware → **Install from a file…** → the `.hex`.
- From any other firmware: over USB, Teensy Loader → File → Open HEX File → press the button on the Teensy.

## Web page

Open `http://<module IP>/`:

- normally `http://192.168.5.126/` (the third number follows the subnet set in AgOpenWeb)
- or **`http://aio.local/`**: the module announces its name and its page by mDNS (DNS-SD `_http._tcp`, and `_aowcard._tcp` for the official AgOpenWeb's add-on cards). That works on Windows, Mac, iPhone and Linux; on many Android phones use the IP.

In AgOpenWeb's web cards, ⚙ › **Search the network** lists the page within a second, next to the XIAO's, the sprayer's and the seed drill's. It is listed under the module's name on the network: **AiO** and four digits of the Teensy's own id (e.g. `AiO-3F2A`, shown on the Connections card).

There is no password: anyone on the module's network can open it.

**The page's title** says which board it is: **Teensy · Tractor** or **Teensy · Implement** (the [Module role](#settings)),
and the browser's tab adds the module's name on the network (`Teensy · Tractor · AiO-3F2A`). An implement's GPS also has
an orange band along the top of its page. With the tractor's module and the seed drill's GPS open side by side, or on a
phone (which hides the grey line with the version and the IP), the board is told at a glance. Until the module first
answers, the title and the tab read *Teensy · connecting…* (the role is only known from the module); if it goes silent
later they keep its role. Until 12 Dec 2026 both read *Teensy 4.1 Settings*, and only the grey line ended in "· implement".

### Another network

**Another network** (not 192.168.5.x): the module keeps its subnet in the EEPROM.

- AgOpenWeb / AgOpenGPS change it when their subnet is set (PGN 201, the module restarts).
- Since 22 Nov 2026 the module refuses, with a line in the messages (as the XIAO page's change does):
  - a subnet starting with 0, 127 or 224 and up (it would answer nobody)
  - the subnet it is on already (a restart for nothing)
  - any change while autosteer is engaged (a restart in the field)
- It can also be changed by hand on the **XIAO's WiFi page** (WiFi tab → Module network). That page is on WiFi whatever the module's IP is, and shows the module's IP. Type the first three numbers and the module restarts at the new IP.
- The module's own page only shows its IP (in the header). If you can open it you are on the right network already, and a wrong subnet typed there would leave the page unreachable.

### Look and buttons

Dark or light: the ☀ / ☾ button at the top (remembered by the browser), otherwise the device's setting.

**Guide**, beside it, opens [the guide with pictures](https://renatorgr.github.io/AgOpenWeb-Fork-Doc/modules/steer-module-page/) at the
section of the tab in view, in a new browser tab (needs internet).

Every question the page asks opens in a box of the page itself, not a browser pop-up: write to the TM171, load the receiver's settings, switch the WAS check off, install firmware, restart…

- Inside an AgOpenWeb web card the browser's pop-ups show nothing, so those buttons did nothing there (official `Docs/ADD_ON_CARDS.md`: the card's frame has no `allow-modals`).
- Enter is its OK, but a held Enter answers nothing: the key that pressed a button cannot also confirm it.
- The tabs and the light/dark button at the top are 44 px high, with the same 8 px corners as that box's buttons: a size a finger hits on the cab's screen.

### The dot at the top

The dot left of the title is checked at 1 Hz:

- **green**: the module answers the page, and a program (AgOpenWeb or AgOpenGPS) talks to it: a packet on UDP 8888 in the last 5 s
- **orange**: the module answers, but no program talks to it (closed, or on another network)
- **red**: no answer from the module (switched off, restarting, or this device is off its network)

With no answer the Status and Machine tabs go pale too: what they show is the last answer, not the tractor now. Until 2 Jan 2027 they stayed as they were, and with an answer that stopped half way the dot stayed green.

The mouse on the dot shows the same words. The Status tab's *Program* line says which program talks.

The XIAO, sprayer and seed drill pages use the same three colours since 23 Nov 2026. Before, this dot was green whenever the module answered, even with no program.

### An old page in the browser

The page carries the date its own firmware was compiled, and compares it with the one the module reports at 1 Hz.

- When they differ, the page on the screen is an old one. This was seen on 11 Nov 2026 in Firefox after an update: the cards showed the new firmware's data, the top bar was still the old one until a refresh.
- The page then fetches itself again at an address the browser has never seen (`/?b=<build date>`), so no kept copy can answer.
- If the page that comes is still old, a notice at the top says to reload it by hand (Ctrl+F5).

After an update or *Go back* asked from the page, the page takes the module as restarted when its time on went back, or is behind where it would be had it kept running. A *Go back* a few seconds after start-up used to leave the page waiting for ever.

**Without a module:** the [simulator](https://renatorgr.github.io/Boards/) shows this page and the XIAO's with a pretend module behind them (any GPS, IMU, steering and program; tractor driving or parked), rebuilt from the code on every change. See [`Firmware/simulator`](../simulator).

### The tabs

A tab or a card shows once it has something to show or to set, and it then stays: a part that goes silent is a fault to look at, never hidden. Seen from the module's last start:

| What | Shows |
|---|---|
| **CAN** tab | with the first frame heard on the CAN bus, or with a [tractor's own steering](#a-tractors-own-steering) or the [wheel IMU](#steering-by-it) chosen in Settings. Nothing heard yet, while wiring it: the **CAN tab** link in Settings, *Tractor's own steering*, opens it |
| **IMU** tab | with a TM171, the only IMU with something to set up there. Status shows any IMU, and says when none is found |
| **Machine** tab | with a machine module heard on the network; its Sprayer card with PGN 160 |
| XIAO card (Status) | with the XIAO's first hello. Settings, *GPS2 port*, says what the port has, and what to check when a XIAO is fitted and not found |
| Dual-antenna heading (Status, and its settings) | with two antennas |
| Wheel IMU (Status) | with its node heard, or with the radio port set for the wheel's TM171 |
| Rows on Status: the radio's details, the Keya's *Angle from the GPS* | once the radio has received something; with a Keya |
| *Keya: soft near the set point* (Settings, Steering) | with a Keya heard, or when it is set |

An implement's GPS shows less: [Implement mode](#implement-mode).

**Status**

- Warnings at the top: WAS blocking autosteer, a Keya without a WAS waiting for its [wheel zero](#keya-without-a-was), WAS check off, simulator mode on, no ADS1115, restarted after a fault, receiver at the wrong baud rate, IMU frozen, the IMU's roll away from the antennas' ([roll check](#roll-check)), Teensy hot.
- GNSS.
- Steering, with the distance to the guidance line the program sends. Folded under it, the steering settings received from the program: its maximum wheel angle and minimum steering speed are shown only, the firmware keeps its own limits.
- Dual heading (not with one antenna, nor while the receiver is not identified yet after a start, unless a second F9P or an HPR is there), with the [roll check](#roll-check) and its **Learn the roll check again** button; IMU.
- Connections: network, the sentences sent to the program, what the receiver sends.
- Corrections, the XIAO.
- The temperatures the parts report, each on its card: the u-blox receivers, the TM171, the XIAO (the Teensy's is on the Firmware tab).

**Messages**: the last 60 `[status]` lines.

**Settings**: the settings below, and **Notes about this installation**: a free-text box (wiring, calibration values, what was changed and when). It is saved in the Teensy, kept through firmware updates and put in the diagnostic report. The box and its Save button stay off until the page has read the notes from the module (open the tab again if it could not), so a page that read nothing cannot save an empty note over them.

**IMU**: only with a TM171: gyro calibration, new install calibration, set-up check with "Fix TM171 setup", and the TM171 settings (requires the TX5 wire).

**GPS**: the receiver (model, firmware), the receiver check, the u-blox or UM982 settings, and a UM982 console (a command and its replies for 5 s; `FRESET`, `UNLOG` and baud rate changes ask first). The UM982 settings and console show only once the receiver is identified as a Unicore: not with a u-blox, and not in the first seconds after a start, before the receiver has answered.

**Machine**: shown only once a machine module (IP .123) has been heard on UDP 9999: the official Machine_UDP_v5, the sprayer module, the seed drill module, or anything that talks like them.

- Its IP, last packet, checksum errors, hello replies.
- One square per section (up to 64) in the AgOpenWeb section colours:
  - green: open
  - red: closed
  - orange: asked on by the program (PGN 254, and PGN 229 above 16) but still closed on the module
  - cyan: asked off but still open
- The modules' side comes from their PGN 237 (the AiO v26 layout; our seed drill module adds sections 17-64), else the sprayer PGN 160 or the hello reply (1-16 only).
- With several machine modules on the network (each its own IP, up to 4), their sections are shown together and the IP row lists them.
- The official module reports its output levels, so with "Invert relay" on in the program its squares read reversed.
- The Sprayer card (pressure, flow, total litres, main switch) appears once PGN 160 arrives. With every machine module silent its last readings stay, all four in orange (before 5 Dec 2026 only the pressure was: the flow, the total and the main switch read as fresh).
- Only to look at.

**CAN** ([CAN tab](#can-tab)): the [tractor's own steering](#a-tractors-own-steering), what the module hears on the CAN bus, by identifier, and, for a tractor not on the list, a recording of all of it in one file. It only listens.

**Firmware**:

- **Teensy firmware**: installed (name and build date), on GitHub, the previous one kept, **Install from GitHub**, **Install from a file…**, **Go back to the previous firmware** ([update](#firmware-update-over-the-network)).
- **This Teensy**: the board, the firmware's size and the largest an update takes (2048 kB), the processor's clock and temperature (and the highest since start-up), why the Teensy last started, the watchdog, **Restart Teensy**.
- **Diagnostic report**: one `.json` file with everything the module can tell. Send it when something goes wrong. It holds the status, messages, settings, the installation notes, GPS, UM982 console, build, free RAM, longest loop time, loops per second and the time each part of the loop takes, web errors.

### While autosteer is on

- The buttons that change the receiver or the TM171, and the firmware install, are greyed out.
- The other way round, autosteer stays off while a GPS receiver is being set up (its baud rate looked for or changed, settings written or loaded) or AgIO's GPS tool has it: no position comes then, or it can jump. The program's screen says `GPS receiver being set up: autosteer waits`. With a steer switch, turn it off and on when it is done. With the GPS tool it says to close it; if the tool was cut off (the cable pulled, the program closed), restart the module. The second F9P set up after the start holds nothing up: the position is the first one's. Until 2 Jan 2027 autosteer switched on meanwhile steered with no position for as long as it took.
- The TM171 calibrations and the firmware install are also greyed out while the tractor is moving (not on a bench: simulator mode on, or no WAS).
- "Moving" is the receiver's speed, or the program's while its steering packets still arrive: a program closed while driving left its last speed in the module, and a parked tractor stayed "moving" (and its still IMU "frozen") until a restart.

### Refreshing

- The page refreshes at 1 Hz.
- When the Teensy restarts, the page reloads itself on the same tab.
- The module never waits for a browser for more than 3 s, so steering and GNSS keep running.
- Opening the page does not hold the steering either (since 3 Nov 2026; before, a page load held the loop for about 0.1 s). The browser keeps the page of each build and only asks whether it changed. When it has to be sent, the module sends it in small pieces between steering loops.

### Settings

Saved in the Teensy's EEPROM (address 200, away from the AgOpenGPS steer settings), applied at once, kept through firmware updates.

- Each setting has a short text under its name, here and on the GPS tab; this section and the guide (the **Guide** button at the top) say
  more. On the other tabs the long notes are behind a **?** on the card's title.
- *Save* sends only the settings changed on the page, and says so when there are none. Until 2 Jan 2027 it sent them all: a page left open on a phone put its old values back over those changed elsewhere, the WAS check and the top speed for autosteer too.
- The notes box at the bottom of the tab has its own place in the EEPROM (address 1024, up to 1200 bytes: an accented letter takes 2) and its own Save button.
- The defaults are the `#define`s at the top of `zHandlers.ino` (the Steering card's: at the top of `Autosteer.ino`).

| Setting | Default | |
|---|---|---|
| Operating mode | automatic | see [below](#operating-mode-and-simulator) |
| Simulator (Operating mode card) | off | **For the program's simulator only**; see [below](#operating-mode-and-simulator) |
| Accept a float heading (HPR QF 5) | yes | No = only QF 4 (fixed). UM982 only; the dual F9P always needs RTK fixed. |
| Longest wait for the heading (after the GGA) | 60 ms | 20-100 ms. With positions closer together than this and a heading that never has their time, every third one goes out as it is (until 2 Jan 2027 none did). |
| Swap roll and pitch (IMU) | no | IMU turned 90° on the board. |
| Yaw direction (IMU) | automatic | Learned in turns, or set to +1 / −1. Once you know it, set it: the IMU heading is then usable from start-up. |
| GPS2 port | automatic | automatic or off; 460800 baud; see [below](#gps2-port) |
| Check the WAS sensor | on | Off only on a bench without a WAS (see "WAS check"). Asks first. |
| Watchdog | on | Off from the next start. |
| UM982 antennas | two | Set on the GPS tab. One: no dual heading card, `ConfigUM982S.txt`; two: `ConfigUM982D.txt`. |
| Wheel angle from (Steering) | WAS | WAS (or a Keya without one) or Wheel IMU; its own place in the EEPROM (288), applied at once; see [Steering by it](#steering-by-it) |
| Radio port (Serial3) | correction radio | correction radio or wheel's TM171; its own place in the EEPROM (300), applied at once; see [Without a node](#without-a-node-a-tm171-on-the-radio-port) |
| Tractor's own steering (Steering) | none | none, or the brand of a tractor sold ready for autosteer; its own place in the EEPROM (292), applied at once. Asks first. See [A tractor's own steering](#a-tractors-own-steering) |
| Minimum speed (Steering) | 0.2 km/h | 0.1-3 km/h. Below it (the program's speed) the wheels are not turned. |
| Maximum speed (Steering) | 25 km/h | 10-40 km/h. Above it autosteer is cut. |
| Soft start (Steering) | off | 0.2-1 s; see [below](#soft-start) |
| Keya: soft near the set point (Steering) | off | 0.5°, 1°, 2° or 3°; only with a Keya; its own place in the EEPROM (304), applied at once; see [A Keya that shakes on the line](#a-keya-that-shakes-on-the-line) |
| Kickout delay (Steering) | 0.5 s | 0 (at once), 0.25, 0.5 or 1 s; see [below](#kickout-delay) |
| Steering loop (Steering) | 40 Hz | 40 or 100 Hz; see [below](#steering-loop) |
| Module role | Tractor | Tractor or Implement (a GPS on an implement); its own place in the EEPROM (240, 248), not changed by Restore defaults, taken at the next start; see [Implement mode](#implement-mode) |
| Board LEDs | AiO 26 | AiO 26 or Old (AiO v4): what the three LEDs mean; its own place in the EEPROM (256), applied at once; see [LEDs](#leds) |

#### Operating mode and simulator

**Operating mode**:

- **Automatic**: the standard set while AgOpenWeb sends its hello, classic otherwise.
- **AgOpenWeb**: always the standard set.
- **AgOpenGPS**: always classic (`$PAOGI` / `$PANDA`).

**Simulator**, for the program's simulator only:

- GPS data is not sent to the program (AgOpenWeb greys its simulator out while it gets GPS sentences).
- Steering still works.
- Switch it off before going to the field. Asks first.

#### GPS2 port

Automatic: a XIAO ESP32 (its hello) or a second F9P (its UBX or NMEA data) is found at every start, only with autosteer off.

- Settings shows what was found.
- A "second F9P" saved by an earlier build loads as automatic.

#### Soft start

When autosteer engages, the valve / motor output rises from 0 over this time (never below the program's minimum PWM,
or below a side's own Min To Move when the program sends one: [Left / right balance](#left--right-balance)).

- On a big step or a change of direction it rises again over half of it, as in the AiO 26 firmware.
- Try 0.5 s.

#### Kickout delay

For a pressure or current sensor, and a [Keya's own current](#keya-kickout) too (not its slip): the reading must stay above the program's limit this long before autosteer is cut.

- The pressure sensor since 3 Nov 2026 (before, it cut at once).
- Until 17 Nov 2026 the delay did not count when the reading first passed the limit on an even millisecond (about every second time): autosteer was cut at once.
- A sensor switched off and on again in the program starts its delay from the beginning.

#### Steering loop

How often the wheel angle is read and the valve / motor output updated: every 25 or 10 ms.

- 100 Hz is what the AiO 26 firmware runs, and what AgOpenWeb's steering packets come at.
- At 100 Hz the WAS (ADS1115) is read at 250 Hz (4 ms each, 128 Hz at 40 Hz).
- The program's gains are per degree, not per loop, so they stay the same.
- A Keya gets its command at 100 Hz (untested).
- Try it once the tractor steers well at 40 Hz.
- Applied at once. The [boot] / [web] Steering lines and the Steering card say the rate.

### Firmware update over the network

Web page → Firmware → **Install from a file…** → choose the `.hex` → **Install** in the box.

**The Teensy firmware card** has:

- the rows **Installed**, **On GitHub** (tagged *newer*, *installed* or *older*) and **Previous**
- the two ways to install: **Install from GitHub**, **Install from a file…**
- the progress bar and the messages
- **Go back to the previous firmware** at the bottom

**The box.** Once a file is chosen, the page reads it in the browser and opens one box:

- the file, and what is inside: the version and the build date and time, from the `[boot] … built …` line the firmware prints at start-up
- what runs now, and whether the file is newer, the same or older
- Nothing is sent until **Install**.
- A file that is not a `.hex`, or not a Teensy 4.1 firmware, is refused in that box with the reason.
- **Install from GitHub** and **Go back** are confirmed in the same box.

**When.** Only with **autosteer off and the tractor stopped** (program's speed, and the receiver's with RTK, below 1 km/h).

- On the bench the speed is not checked: simulator mode on, or a wheel angle a tractor does not give (no WAS, or beyond ±50°).

**A refused update** (autosteer engaged after **Install** was pressed, the tractor moving, a file that fails a check) is answered once the browser has sent the whole file, so the page can say why.

- Steering and GPS go on meanwhile: the rest of the file is read and dropped a piece at a time. The page's other requests wait until it is in.
- It is answered sooner, and the page may then only say that the connection failed: a file over 8 MB at once, one that stops coming after 5 s, one still coming after 60 s.
- Until 22 Nov 2026 the module read it in one go, and the steering loop stopped for the whole upload, with the outputs as they were.

**The checks.** The module receives the whole file into free flash and checks it: checksums, size, Teensy 4.1, this firmware family `AiO-WEB-OTA-1`, reading back every sector.

- Since 3 Nov 2026 the image carries only that name. A module still on a firmware from before 22 Oct 2026 (which looks for `AOG-UM982-TM171-WEB-OTA-1`) takes a build from 22 Oct to 2 Nov 2026 first, or this one over USB.
- **If anything fails, the running firmware stays** and the page says why.

**With the program open.** While the file comes in, the module drops what the program sends it (steering, hello, corrections, `netDropUdp` in `zEthernet.ino`), with one line in the messages: `[web] firmware update: N network packets dropped while the file came in`. Steering is off then, and a restart follows the update.

- Until 7 Dec 2026 those packets waited in the network stack, each holding far more of its 96 KB memory than its few bytes. With AgOpenWeb open, the memory most likely filled up and the file's own pieces were dropped: both boards gave up with `upload stopped (timeout)` after 15 s with nothing arriving. With AgOpenWeb closed the same file went in.

**The copy.** Then the new firmware is copied over the old one (a few seconds) and the Teensy restarts.

- **Do not cut the power during that copy**: the Teensy would need reprogramming over USB. It is not damaged, and the 15 s button restore also works.
- Each piece (4 KB) is read back and written again until it is right (since 2 Jan 2027). A write the flash did not take left a damaged program, and the Teensy might not start. The watchdog is fed during it: one that takes longer than 128 s was restarted in the middle.
- The copy is made by the firmware that is running: this counts from the next update on.
- An update broken off half way drops the positions that came meanwhile (since 2 Jan 2027): the first ones sent to the program were up to some seconds old.

**Another firmware.** A `.hex` without AiO_WEB build data, or without the family marker, is shown in the box with a warning.

- **Install** waits for **Install it anyway** to be ticked.
- The next update is then over USB.

### Going back to the previous firmware

Web page → Firmware → **Go back to the previous firmware** (also on the XIAO page's Firmware tab).

- **The copy.** At each update, before the new firmware is copied over the old one, the module copies the firmware it is running into free flash (from 2 MB to 4 MB, with its name, build date and a checksum).
  - The Firmware tab shows it in the **Previous firmware** row.
  - The Status JSON carries it as `prev`.
- **The button** puts that copy back (a few seconds, then a restart).
  - Same conditions as an update: autosteer off, tractor stopped.
  - The settings in the EEPROM are kept.
  - No file, no computer and no internet are needed: it is for a new build that misbehaves in the field.
- **Once only.** Going back uses the copy up: after it there is no previous firmware until the next update.
  - The copy exists only after the first update made with a firmware of 2 Nov 2026 or later. (The first install of that firmware is by USB or from the page, as any other.)
  - A copy whose checksum no longer matches is not offered.
- Firmware installed with **Install it anyway** is copied too, so such an update still has a way back to this firmware.

### Update from the XIAO page

For a module whose own page cannot be reached, while the XIAO on the GPS2 port still answers on WiFi. (Its network cable or network, a fault in the page, the box closed.)

**The card.** XIAO page → Firmware → **Module (Teensy) firmware**:

- the firmware the module runs, the one on GitHub, the previous one kept
- **Install from GitHub**, **Install from a file…** and **Go back to the previous firmware**
- each confirmed in one box that says what the file holds and asks the XIAO's network password

**How it travels.** The `.hex` goes to the XIAO as its own update does, and on to the Teensy over the serial link.

- In pieces of 252 bytes, each confirmed by the Teensy before the next one is sent (about a minute for the 2 MB file).
- The Teensy checks the file exactly as one from its own page: checksums, Teensy 4.1, the family marker unless **Install it anyway** was ticked.
- It refuses it with autosteer on or the tractor moving, and keeps autosteer off while it receives.
- The module does nothing else meanwhile: its own page waits, and what the program sends is dropped, so none of it steers once an update is given up.
- **If anything fails, the running firmware stays** and the XIAO page says why.
- Without an answer from the Teensy for 15 s, both sides give up.

**After it.** The XIAO page watches the module come back (its time on starts again, or another build runs) and says which firmware it runs.

**Needs** a Teensy firmware of 2 Nov 2026 or later (the first one with PGN 145), and the XIAO program compiled from the same date or later. An older Teensy does not answer, and the page says so.

### New versions from GitHub

The page looks in the `Firmware` folder of **github.com/renatorgr/Boards** when it opens, every 6 hours, and with **Check now**.

- **Each version is a folder** `vX.Y_AiO_WEB`, with the Teensy `.hex` in it (`vX.Y_AiO_WEB.ino.hex` as the Arduino IDE names it, or `vX.Y_AiO_WEB.hex`) and the XIAO folders. Other folders there are ignored.
- **A new build of the same version counts as new.**
  - The page compares when the `.hex` on GitHub was compiled with the running firmware's **Built** (Firmware tab).
  - That date is read from the file itself each time a file reaches `main`, and published with the simulator at `https://renatorgr.github.io/Boards/firmware.json` a few minutes later.
  - Nothing needs renaming or numbering by hand.
  - If that file cannot be reached, the page compares the folder names alone (the version number only).
- **A newer one** shows on Status and on the Firmware tab. **Install from GitHub** downloads it in the browser and installs it like a chosen file.
- **A green dot on the Firmware button** (the tab at the top) says a newer one is waiting, as on the sprayer and seed drill pages: it shows from any tab and goes once the new one runs.
- The device the page is open on needs internet; the Teensy never goes to the internet.
- **To publish a new build**: nothing by hand. After a merge that changed the firmware, GitHub compiles it and puts the `.hex` into the newest version folder over the old one (see [Compiling and first install](#compiling-and-first-install)); do not upload one yourself on top of it.
- A new version number (v4.6) is a new folder `vX.Y_AiO_WEB` in `Firmware/`.

## GPS receiver

### Identification

After the receiver's first second, the Teensy asks it what it is: `VERSIONA` (UM982) or `UBX-MON-VER` (u-blox).

- It asks again after 10 s of silence, and with **Ask again**.
- The queries go between RTCM messages, never in the middle of one.
- The result shows on Status, on the GPS tab and in Messages (`GPS receiver: u-blox ZED-F9P, firmware HPG 1.32 (protocol 27.31)`).

What goes to the program does not depend on this: a receiver that sends HPR is treated as dual antenna.

#### Temperature of a u-blox receiver

**Temperature** (since 4 Nov 2026): once a u-blox receiver is identified, the Teensy asks it for `UBX-MON-SYS` every 10 s.

- It shows its temperature in the GNSS card (a row under the receiver) and on the GPS tab (the second F9P: in the dual-antenna card and in its check).
- A firmware without that message never answers (after three tries).
- A receiver that answers 0 every time does not fill the field (Messages has the bytes of its first answer).
- In these cases the row reads just *not reported*, like the XIAO row when its program is older than 4 Nov 2026.
- A temperature that does arrive is always shown.

#### Temperature of a UM982

A **UM982** is asked `HWSTATUSA` (its hardware status) at the same pace, since 10 Nov 2026.

The answer, as Renato's receiver (R4.10Build13495) gave it:

`#HWSTATUSA,…;59493,0.914,1.025,1.805,1,-0.822,0.0,0x84,1,0x0377,0,0*6e81c92f`

- After the `;` come one number, then the 0.9 V, 1.0 V and 1.8 V supplies, the clock and the hardware flags.
- The firmware shows that first number, divided by 1000, as the temperature in °C (59 °C here, in the closed box after 40 minutes).
- What could be read of Unicore's manual does not name that field, so this is a deduction, not a documented fact. The manual's own example has 66807 there. A number that starts lower on a cold morning and climbs as the box warms confirms it.
- The first answer after start-up goes to Messages with the number as it came (`GPS receiver: temperature 59 C (UM982 HWSTATUSA, first field 59493, …)`), to compare a cold start with a warm one.
- A line with a wrong CRC is dropped, and a value outside -40 to 125 °C reads *not reported*.
- The poll waits while the page reads or writes the UM982's settings, and its answer stays out of the UM982 console.

Seen on the bench on 4 Nov 2026:

- the ZED-X20P (HPG 2.11) answers with 0
- the ZED-F9P on HPG 1.13 does not answer
- So of the receivers here only the UM982 shows a temperature; a newer u-blox firmware may.

### Receiver check (GPS tab)

**Data at 460800 baud**: valid, wrong baud rate (bytes but nothing valid; also a warning on Status), or nothing arriving. The GGA, VTG and HPR rates as they arrive (the Teensy wants 10 Hz).

**At start-up**, with no valid data at 460800 within 5 s (15 s for a silent receiver), the Teensy looks for the receiver's baud rate.

- Found at another one, **the port stays at that speed**: the receiver is identified and checked there.
- The AgOpenGPS settings (which include 460800 baud) are loaded in one go. The port switches to 460800 once the baud rate message is out.
  - Since 2 Jan 2027 the Teensy waits as long as that message takes at the receiver's speed (0.5 s at 9600 baud, where it was cut before and the receiver lost), and then for valid data at 460800. A receiver that refuses the change, or is not there, is listened to at its own speed.
  - A UM982 shows it followed by answering the next command. No answer, and the Teensy goes back to its speed and sends the command once more (since 2 Jan 2027: a command lost on the way lost the receiver until the next start).
  - A UM982 has three ports, and the one followed is the Teensy's own. Until 1 Jan 2027 another one that was at 460800 already was taken for it, and the receiver was lost until the next start.
- Only a receiver with nothing to load (an unknown one) gets just its baud rate changed and saved (u-blox: `CFG-UART1-BAUDRATE` in all layers; UM982: `CONFIG COM1/2/3 460800` and `SAVECONFIG`).
- The **Set to 460800 and save** button does that by hand at any time.

**Set up automatically**: a receiver that lacks what the Teensy needs after its check (a new module, for example) gets the AgOpenGPS settings loaded by the Teensy itself, then is checked again.

- F9P: `Single.txt` or `DualPosition.txt`; second F9P: `DualRelPos.txt`; X20P: `X20P.txt`; UM982: `ConfigUM982D.txt`, or `ConfigUM982S.txt` with "one antenna" in Settings.
- Once each per start-up, only with autosteer off and while nothing else has the receiver.
- Status shows it in the **Setup** row of the GNSS and dual-antenna cards, and in a warning at the top ("the Teensy is loading the AgOpenGPS settings…"). `[status]` records it.

**What the Teensy needs**:

- u-blox: keys read with `UBX-CFG-VALGET` against the AgOpenGPS files (`Single.txt`, `DualPosition.txt`, `DualRelPos.txt`, `X20P.txt`)
- UM982: GGA, VTG and HPR at 10 Hz on its Teensy port at 460800
- The wrong values first, in orange; the right ones in a collapsed list.

**Compare with AOGConfigOMatic** and **Load the AgOpenGPS settings**:

- F9P, X20P: compare every key of the file; load each line as one `UBX-CFG-VALSET` to RAM, BBR and flash.
- UM982: compare which commands it already has; load one command at a time, then `SAVECONFIG`.

**Firmware**:

- The AgOpenGPS F9P settings are for HPG 1.13. Another version shows in red, with links to `UBX113.bin` and AOGConfigOMatic (**Flash firmware**). Without opening the box: [over the network](#receiver-firmware-update-over-the-network-gps-tab).
- `X20P.txt` was read from an X20P with HPG 2.11 and fits HPG 2.12 too; another version shows in orange.
  - On 13 Dec 2026 an X20P on HPG 2.12 took all 32 settings.
  - On 31 Dec 2026 every one was found, with an allowed value, in [u-blox's list for HPG 2.12](https://github.com/u-blox/u-blox-X20-interface-description-json/tree/main/HPG/ZED-X20P).

**X20P**: AOGConfigOMatic has no file for it. So `X20P.txt` (in the sketch folder, and in `zRxConfig.h`) was read on 24 Oct 2026 from Renato's working ZED-X20P with **Read all settings**:

- the 25 settings that differ from the factory defaults: UART1 at 460800, 10 Hz, high-precision NMEA, RMC / GLL / GSA / GSV off, I2C off
- plus the keys the Teensy needs that stay at their factory values: UBX and RTCM3 in, UBX and NMEA out, GGA and VTG every fix
- One antenna only: an X20P with a second F9P has no file yet.

**Read all settings** (u-blox) is the way to make an AgOpenGPS file for a receiver AOGConfigOMatic has none for.

- The button was taken off the page on 24 Oct 2026, now that `X20P.txt` exists. The Teensy side (`GET /api/rxdump`) stays; the page code is in the git history before 7 Nov 2026.
- It reads every setting of the receiver from its RAM layer with `UBX-CFG-VALGET` (the all-items key, 64 items per answer), and compares it with its Default layer.
- The ones that differ from the factory defaults are kept (up to 512; `CFG-SEC-*` left out).
- They are downloaded as a u-center configuration file named after the model (`X20P.txt`): a comment line, then `CFG-VALGET - 06 8B …` lines of up to 64 key + value pairs. That is the form of the AOGConfigOMatic files that `zRxConfig.h` is made from.
- Reading does not change the receiver, and is allowed with autosteer on.
- An answer that comes after the Teensy has asked again is left out (since 2 Jan 2027): taken for the next one, it took settings out of the file.
- The file goes in pieces like the page, whatever its length, through the XIAO (port 8080) too. Until 1 Jan 2027 a browser slow to take it held the Teensy's loop, and the steering, for up to 3 s, and the file arrived cut.

One operation at a time, only with autosteer off. AgIO's GPS tool (`!AOGR1`) stops it, and what had not gone out to the receiver yet is dropped. With autosteer on that tool is told to wait: until 31 Dec 2026 it took the receiver from the steering. While it is open, what it sends goes to the receiver and the corrections wait: until 2 Jan 2027 the tool only heard the receiver, its settings never got there.

### u-blox settings (GPS tab)

- Read from the receiver when the tab opens.
- **Write to the receiver** sends only what changed, in one `UBX-CFG-VALSET` to RAM, BBR and flash (RAM and BBR only if flash is refused).
- Only with autosteer off.

| Setting | |
|---|---|
| Rate | 1-20 Hz (AgOpenGPS / AgOpenWeb: 10 Hz) |
| Dynamic model | portable, automotive, ... |
| High-precision NMEA | more decimals in position and altitude |
| UART1 | GGA and VTG (always on), RTCM3 in (off = no RTK) |
| Constellations | GPS, GLONASS, Galileo, BeiDou, QZSS, SBAS (changing them loses RTK for a few seconds) |

- The UART1 baud rate and a factory reset are not on the form: the Teensy would lose the receiver.
- Other NMEA sentences the receiver sends are named under the card.
- A receiver that answers nothing in UBX: the tab's button asks it to send UBX on its UART1 (`CFG-UART1OUTPROT-UBX`),
  again without the flash if the receiver refuses that. Until 1 Jan 2027 it
  sent an empty message and said it was done.

### UM982 settings (GPS tab)

- Read with `CONFIG`, `MASK`, `UNILOGLIST` and `MODE`.
- **Write to the receiver** sends only what changed, one command at a time, then `SAVECONFIG`.
- A refused command is shown with the UM982's reason; the others are still written.
- Only with autosteer off.
- The commands act on the UM982 port wired to the Teensy.

| Setting | Command |
|---|---|
| GGA, VTG and HPR rate | `GPGGA 0.1`, `GPVTG 0.1`, `GPHPR 0.1` (1-20 Hz together) |
| Working mode | `MODE ROVER UAV` / `AUTOMOTIVE` / `SURVEY` / `SURVEY MOW` |
| Maximum age of RTK corrections | `CONFIG RTK TIMEOUT 60` |
| SBAS | `CONFIG SBAS DISABLE` / `ENABLE AUTO` / `ENABLE EGNOS` |
| Heading mode | `CONFIG HEADING FIXLENGTH` / `VARIABLELENGTH` / `STATIC` / `LOWDYNAMIC` / `TRACTOR` |
| Distance between the antennas | `CONFIG HEADING LENGTH 120 3` (cm and tolerance; empty = automatic) |
| Heading and pitch correction | `CONFIG HEADING OFFSET 1.5 0` (use this or AgOpenWeb's `DualHeadingOffset`, not both) |
| KSXT | `KSXT 0.1` (10 Hz) or off |
| Constellations | `MASK` / `UNMASK` GPS, GLONASS, Galileo, BeiDou, QZSS |

- The NMEA version shows in the receiver card.
- Other sentences the UM982 sends are named under the card. Switch one off in the console (`UNLOG GPGSV`, then `SAVECONFIG`).

### Receiver firmware update over the network (GPS tab)

New firmware for the receiver without opening the box. A u-blox receiver takes it **only on its UART1** (the X20P's own USB cannot, and neither can its UART2; I2C and SPI can since HPG 2.02). UART1 is the port wired to the Teensy. So the Teensy passes u-center's bytes through (`zRxPass.ino`). It does not flash the receiver itself: u-blox keeps the update protocol to itself, so u-blox's own tool on the PC does it.

**Start** (card "Receiver firmware update over the network", GPS tab):

- Only parked, with autosteer off, on the network cable (not through the XIAO).
- **Port**: GPS (the receiver: X20P, F9P, UM982, or the first F9P of two) or GPS2 (the second F9P; not when a XIAO is there).
- While it is on, the bridge has the loop, as a firmware update does: the steering outputs are off, no GPS goes to the program, nothing else talks to the receiver (no corrections, no questions). The page goes on; its other changes and the Teensy's own update are refused. Status shows it at the top.
- **Stop** restarts the Teensy. At start-up the receiver check finds the receiver's speed again, and sets the AgOpenGPS settings up again when the new firmware came with the factory ones ([Receiver check](#receiver-check-gps-tab)).
- With nothing from the PC for 15 min, it ends by itself the same way.

**The PC** (on the tractor network) connects to the module's address, one PC at a time:

| Port | For | Speed |
|---|---|---|
| 2218 | plain TCP: a program that connects by itself, such as u-center 2's "TCP connection", or u-blox's `ubxfwupdate` with `-p 192.168.5.126:2218` (the address alone: `tcp://` in front is read as the host name) | the card's "Speed for port 2218" (460800 by definition: the Teensy's settings set it; 38400 is a u-blox receiver's factory speed). `ubxfwupdate` sets it itself: it takes the module for one of u-blox's network serial servers and asks for each speed of the update on its web page (`/goform/setPortConfig`) |
| 2217 | RFC 2217 (Telnet COM port control): a program on the PC that makes a COM port over the network, for u-center, AOGConfigOMatic or u-blox's `ubxfwupdate` | set by the PC: a u-blox update changes it (for example 460800, then 9600 for the receiver's safeboot, then 460800 for the image) and the Teensy's UART follows; 9600 to 921600 (another speed is refused: the answer gives the one kept) |

- **The card closed** when nothing needs it: every receiver already on the firmware the card would install (F9P: HPG 1.13; X20P: HPG 2.12 or newer) or a UM982. Its one line says so (`HPG 1.13 on the ZED-F9P: the right firmware, nothing to update.`); a tap opens it. It opens by itself for a receiver on another firmware (the line says which and what it should be), an unknown u-blox, or the bridge on, and only when that changes: a tap stays until then.
- **The update command** (on the card, for the receiver on the chosen port): the way that updated the X20P on 13 Dec 2026, to paste in the Windows Command Prompt (cmd: `%USERPROFILE%` is its own variable) while the bridge is on, with no u-center connected. The card shows the program and the firmware file on their own lines (name, and the folder they are in); the command itself is folded under "Copy the command" (the old way of copying, on the module's plain http, opens it to select it). Two buttons download the two files from AOGConfigOMatic's GitHub into Downloads, under their own names, where the command looks for them: `ubxfwupdate.exe` (u-blox's update program, version 24.11, one file, nothing to install; the same network code as u-center 2's 26.05, which updated the X20P; signed by u-blox AG) and, for an F9P, `UBX113.bin` (u-blox's HPG 1.13 file: its MD5 is in u-blox's name for it). Both links, and the GPS tab's UBX113.bin links, point to one commit of AOGConfigOMatic (`cd8800f`), so the files cannot change under the user, and they send no referrer. Nothing to install or open: a web page cannot open a folder of the PC, and it does not need to. "Another folder or another file" takes another place for either (u-center 2's copy is in `%LOCALAPPDATA%\Programs\u-center2\utilities`). A web page cannot start a program on the PC (Renato asked for a button that runs it, 16 Dec 2026): the nearest is **Download the update file (.bat)**, the same command in a small file (`aio-update-f9p-gps.bat`, ASCII with CRLF) to double-click in Downloads. It works from its own folder (`%~dp0`, where the browser saved the two files too), fetches `ubxfwupdate.exe` and `UBX113.bin` from AOGConfigOMatic's GitHub with Windows' `curl` when they are not there (20 s to connect, 10 min at most; an X20P's file is saved from u-blox's page), checks them (PowerShell's `Get-FileHash`: ubxfwupdate.exe, and for an F9P UBX113.bin in any folder, by their SHA-256, a file named the u-blox way by the MD5 in its name; a wrong one is refused; a program or a file of your own it has no hash for, such as u-center 2's copy, is run with the line "Not checked"), waits for a key, asks the module that the bridge is on for that port and speed (`GET /api/rxpass`, with PowerShell; if not, it says so and waits for another key), runs the update and keeps its window open with the result, told by ubxfwupdate's exit status (its help: 0 on success, 2 if the update failed). Windows' own tools are called by their whole path (`%SystemRoot%\System32`), never a copy lying in Downloads. A place with `& ^ < > |` makes no .bat (Copy the command still works); a `%NAME%` in a typed place is cmd's variable, as in the command. A browser that saves elsewhere: give that folder under "Another folder or another file" for the command; the .bat works from its own folder anyway. Stop while a program on the PC is still connected (an update running, from any page) says it would cut the update and waits for a tick on "Stop it anyway". The first time Windows may say it protected the PC ("More info", "Run anyway"). The command for an F9P, for the Command Prompt (for an X20P the file is u-blox's, from its ZED-X20P page):

  ```
  "%USERPROFILE%\Downloads\ubxfwupdate.exe" -p 192.168.5.126:2218 -b 460800:9600:460800 --no-fis 1 -s 1 -t 1 -C 1 -R 1 -v 2 "%USERPROFILE%\Downloads\UBX113.bin"
  ```

  `-p` the module on 2218 (the program asks it for each speed); `-b` the receiver's speed now (the card's "Speed for port 2218"), the safeboot speed and the image's; `-s 1 -t 1` safeboot and its training sequence (without them the X20P stops at "Failed flash retention"); `-C 1` chip erase; `-R 1` restart at the end. The file: X20P, the newest HPG from u-blox's ZED-X20P page; F9P, HPG 1.13 (`UBX113.bin`), also for a new F9P that came with a newer HPG (Renato, 16 Dec 2026: the newer firmware sends only 5 Hz); a whole path in the file box is used as it is. None for the UM982 (Unicore). After Stop the receiver is on its factory settings (38400) and the Teensy loads the AgOpenGPS ones itself. On 19 Dec 2026 Hz X20P (2.11 to 2.12 with the .bat and AOGConfigOMatic's ubxfwupdate 24.11, "SUCCESS") stayed silent after Stop (it answered at 460800 but sent no data and was not identified for a minute) until the board's power was cut for 10 s; then it came back at 38400 and the Teensy loaded X20P.txt by itself. So step 4 on the card and the .bat's last line say: no receiver data a minute after Stop, cut the board's power for 10 s.
- A speed change (the PC's on 2217, the card's or `ubxfwupdate`'s on 2218) waits until the bytes the PC sent before it have left at the old speed (at most 256 bytes wait in the UART: 0.27 s at 9600). Meanwhile the PC's next bytes wait; the loop and the page go on. On 2218 a speed asked while the one before still waits for the PC's bytes comes after it, in order, once the bytes between them have left too (a third one meanwhile is refused), so the receiver never misses one. While a PC is on the bridge, only that PC may ask `ubxfwupdate`'s speeds. A transmit purge from the PC drops what had not reached the UART yet.
- **Training sequence**: a u-blox receiver in safeboot (or in its boot ROM) wakes on `0x55 0x55` at 9600 and wants 2 ms of silence before the next message. Over the network the PC's pause can be lost (both come in one packet), so the bridge makes it again: after a run of two or more `0x55` the next bytes wait until those have left the UART, then 3 ms more (in an image a false one costs a few ms).
- **What passed, in the Messages**: for 3.5 s after each speed change the PC asks, up to 6 lines each way with the first 12 bytes (`to the receiver 2 bytes 55 55, then a pause`, `from the receiver 28 bytes B5 62 ...`), then a count (`the receiver said nothing` when it did not answer; bytes still waiting for the PC are named). The receiver's bytes thrown away (a new PC, a purge) count too, and a transmit purge that drops the PC's bytes says so. Make the report before Stop: Stop restarts the Teensy and the Messages start again.
- **Every UBX message, in the Messages**: each one through the bridge, both ways, with its class, id, length and first payload bytes (`PC to the receiver UBX 06 41, 0 bytes`, `the receiver to the PC UBX 05 00, 2 bytes: 06 41`: a NAK of that question), a bad checksum said, and the PC's purges. The receiver's NMEA is not in it. 16 lines for each exchange (one run of the PC's program: it starts when the PC connects, or speaks after 2 s quiet), then a count (`UBX messages in that exchange: 3 to the receiver, 0 back`). An update that stops shows its last question and whether the receiver answered it.
- While the bridge is on, the page's buttons the module refuses (the Teensy's install buttons on the Firmware tab, the receiver's, the IMU's and the settings' Save) are greyed out, with a note naming the bridge.
- Not while a receiver check, or a read or write of the receiver's settings, runs on that port, nor during a TM171 calibration (the bridge takes the loop it runs in), nor while AgIO's GPS tool has the receiver over USB; not on GPS2 once a XIAO said hello there, nor in the first 12 s after start-up (a XIAO says hello then).
- A cut in the middle (power, cable, the PC) does not harm a u-blox receiver: it switches to the new image only once it is whole and checked, and its safeboot is in ROM. Start the bridge and the update again; a receiver left in safeboot may need u-center's "training sequence".
- The F9P's AgOpenGPS firmware (HPG 1.13, `UBX113.bin`) is the same file for one F9P, the first and the second of two: the Teensy loads each one's settings itself.
- The RFC 2217 part is checked against pyserial's client on a real socket (`Tests/Teensy_AiO/interop`); the rest by the Teensy harness (`careful-receiver-bridge`).
- First tries (13 Dec 2026, X20P on HPG 2.11): u-center 2's own update over 2218 did not work (it runs u-blox's updater without safeboot, which the X20P needs, and changes speeds that a plain port cannot follow). u-blox's `ubxfwupdate` on the command line, through the free HW VSP3 (a COM port on 2217, "NVT" on), read the receiver and put it in safeboot, then got no answer at 9600: the training pause and the Messages above came from that. A receiver left in safeboot comes back on its old firmware after a power cycle of the board. Later the same day, without safeboot (`-s 0`), it reached the X20P's loader and stopped at "flash retention" (that wants `-C 1`), and HW VSP3 lost the answers after that; u-center 2 straight on 2218 read the X20P well. So `ubxfwupdate` straight on 2218, without a COM port program: its speed request is why the module answers `/goform/setPortConfig`. On 2218, without safeboot it still stopped at flash retention (also with `--flashret 1`; `--flashret 0` is refused); with safeboot (the command above) it updated the X20P from HPG 2.11 to 2.12 in 38 s, `flash retention success`, and the X20P came back on its factory settings, which the Teensy replaced with X20P.txt by itself.

## IMU: TM171 or BNO085

At start-up the firmware looks for:

1. **Serial5** at 115200 for 1.5 s: a **TM171** or a **BNO085 in RVC mode** (jumper SJ1).
2. Then a **BNO085 on I2C** (pins 18 / 19), at 0x4A or 0x4B; up to 3 tries.
   - When something answers there but not as a BNO085 (a BNO085 that kept running while the Teensy restarted by software): 3 more tries from the loop, 10 s apart, with autosteer off (since 3 Nov 2026).
3. Then an **LSM6DSK320X on I2C** at 0x6A or 0x6B: the `AiO_Micro45_IMU` board in the BNO085 slot (since 18 Dec 2026, see below).
4. Nothing: `[boot] IMU NOT detected`, and a second line: an I2C IMU in the slot needs SJ1 on I2C-SDA0 and SLC bridged. Serial5 is still listened to, so an IMU that starts later is picked up then.

**Axes**

- All give the same roll, pitch and yaw, with the AiO firmware's conventions.
- "Use Y axis" in the program, or "Swap roll and pitch" on the page, swaps roll and pitch. "Roll invert" / "Roll zero" in the program.
- RVC or I2C is chosen on the BNO085 module (its PS0 / PS1 pins).
- The yaw direction is learned in turns (or set on the page); yaw jumps over 25° are compensated.

**A silent BNO085** on I2C (3 s) is started again, only with autosteer off. An I2C IMU that does not answer three times in
a row (LSM6DSK320X) or for a second is asked at 4 Hz until it does: asked on every pass, a stuck bus held the loop up while steering.

- Counted from its own start since 3 Nov 2026.
- While it runs, the steering never waits for it: what does not come at once is left. Until 1 Jan 2027 a BNO085 on I2C that did not answer held the loop for 0.1 s at each try, and for a whole second with its data line stuck high.
- A report that came without its values is no report, and a BNO085 or LSM6DSK320X being started again gives no roll until its first new one: the old roll counted as new then.
- Before, it was started again once at every boot for nothing ("silent for 3 s" right after being found), which held the loop for up to 1.5 s.
- On a bus that does not answer (a wire on the frame) it is asked three times and then 4 times a second, as the LSM6DSK320X: until 2 Jan 2027 every loop pass waited for it for a second, the steering too.

**LSM6DSK320X on I2C** (since 18 Dec 2026): the small board [`AiO_Micro45_IMU`](../../AiO_Micro45_IMU/README.md) in the AiO v4.5 Micro's BNO085 slot.

- On the AiO, as for a BNO085 on I2C: SJ1 on I2C-SDA0 (not RVC-RX5) and SLC bridged. An AiO changed for a TM171 must be changed back.
- The chip does its own sensor fusion (ST's SFLP: gyro and accelerometer, a game rotation vector, no magnetometer). At start-up the Teensy resets it, sets the accelerometer and gyro to 240 Hz (8 g and 500 dps, for a tractor's shocks) and the fusion to 120 Hz, and reads its quaternion (four half-precision floats) every 10 ms.
- Roll, pitch and yaw as from a BNO085 on I2C: the board puts the chip's X and Y axes where the Adafruit BNO085 has its own (arrows on the board). Check the roll's sign once on the bench.
- Silent for 3 s (no answer, or zeros after a dip in its power) with autosteer off: set up again, at most every 10 s; the IMU card counts these restarts.
- The registers and steps follow ST's `lsm6dsk320x-pid` driver. **Not tried with a real chip yet**; the Teensy harness has a pretend one (`careful-lsm6dsk320x`, `lsm6dsk320x-unplugged`, `lsm6dsk320x-lost-steering`, `lsm6dsk320x-sj1-on-rvc`).

**Back from a silence** (since 1 Jan 2027): an IMU that lost its power starts its heading from another zero. Silent for more than 3 s, or back with a heading no turn gives in that time, its alignment is dropped and made again: from the two antennas at once, with one antenna after 5 m straight at 3 km/h or more. Until then `$PANDA` says it has no IMU heading, and `$INHPR` goes on from where it was. Before, the program was told the tractor had turned. Since 2 Jan 2027 also before its first alignment (the turn direction set on the page), and when it restarted while a slow browser held the loop up.

**A frozen IMU** (since 3 Nov 2026): roll and heading stay **exactly the same for 3 s while the tractor drives above 2 km/h**. That is a hung sensor that still sends packets, which the "no data" checks cannot see.

- A message on the program's screen every 8 s, a warning at the top of the Status tab, `FROZEN` on the IMU card and a `[status]` line.
- "IMU OK again" when the values move. Since 1 Jan 2027 its heading is then held against what the GPS track turned meanwhile. With the turns in it, in one step, it goes on as it is. Without them (15° or more apart) it is aligned again, as after a silence. Before, that step was taken for a glitch and left out: with one antenna, frozen for a U-turn, the module took forward for reverse from then on, and a wheel IMU's zero was never learned again.
- A speed counts only while it still arrives (a steering packet from the program, or a position from the receiver, in the last second): a parked tractor's IMU is not frozen.
- Nothing is cut: the program decides what it does with the roll.
- To test it: on a bench, with the program's simulator driving and the IMU lying still, the warning appears. Move the IMU and it clears.

**Temperature**: a TM171 sends its temperature in its Status Output, and the IMU card shows it (since 4 Nov 2026). The BNO085 has none to show.

**Its angles stopped**: only a whole roll-pitch-yaw message with real angles counts as the IMU. A TM171 that goes on sending its status and no angles is no IMU any more: no roll and no heading go to the program. Until 1 Jan 2027 the last roll went on as the tractor's.

**Quality (QoS)**: the same Status Output carries the TM171's own quality figure, 0 to 5, higher is better. The IMU card and the IMU tab show it (since 27 Nov 2026): green at 4 or 5, orange at 2 or lower.

- It needs "Status output" on in the TM171 settings, like the temperature (the AgOpenGPS set-up has it on).
- If it stays at 3 or lower with the tractor parked for a few minutes, run **Calibrate gyro** (below) and see if it rises.
- Nothing is cut or sent to the program because of it: it is only shown.

### Roll check

Since 21 Dec 2026. **With two antennas side by side** (a UM982, or a second F9P) and an IMU, the module compares the IMU's roll with the roll the two antennas measure (from their height difference: noisy, but it never drifts).

Why: on 10 Dec 2026 the AiO box had tipped about 6° in the cab. The roll sent to the program was 6° off, the tractor and the seed drill ran about 25 cm to one side, and only the drill's gaps and overlaps showed it.

**How it learns**, by itself, while driving or standing, after the first start:

1. **Which way the IMU's roll counts** (its mounting; the program's Roll invert is not sent to the module): from how the two move together on side slopes. At least 60 counted seconds, with both swinging (about 1° or more) and following each other.
2. **The normal difference** between the two (antennas minus IMU): averaged over 180 counted seconds. Saved in the module (EEPROM 264), so the check works right after the next start.

A second counts only with the dual heading RTK fixed, the IMU sending and not frozen, below 20 km/h and not turning (more than 2°/s): an IMU's roll leans in a turn and on a bumpy road. Without side slopes it simply waits; the page shows the seconds counted.

**Then it checks**: the difference, averaged over about a minute, against the normal one.

- More than **1.5° away for a minute**: "Roll check: IMU 4.0 deg off the antennas. Box moved?" on the program's screen, again every minute while it lasts; a warning at the top of the Status tab; `WARNING` in the Messages.
- Back within 1° for a minute: "Roll check OK again".
- What it learned is kept in the EEPROM once autosteer is off (since 2 Jan 2027: a write can hold everything up, the motor or the valve too). A receiver that has no number for the antennas' roll in a fix no longer spoils the check until the next start.
- 1.5° is about 8 cm sideways at 3 m of antenna height.

**Only a warning**: the roll sent to the program is never changed, and autosteer goes on. Put the box back where it was. After moving the box or an antenna **on purpose**: zero the roll in the program again, then press **Learn the roll check again** on the Dual-antenna heading card (Status tab). It forgets the saved values and learns again.

**Not possible**:

- Antennas one behind the other measure the pitch, not the roll: the two never follow each other, so the check keeps learning and never warns.
- If the two keep spreading apart while learning (three times), the card says "not possible" until Learn again or the next start.
- Another IMU, or another axis ("Use Y axis" in the program, "Swap roll and pitch" on the page): learned again.

The Teensy harness drives it (`careful-roll-check`, `careful-roll-check-lengthwise`, `roll-check-box-tipped`: a 4° tip is on the screen 90 s later, "OK again" 130 s after it is put back). The idea comes from DanielSGAB's TFF firmware ("Auto Roll Adjust", which corrects the roll by itself); here it only warns.

### TM171 gyro calibration from the page

A TM171's yaw drifts while the tractor sits with the engine running. SYD Dynamics' remedy is a gyro calibration taken with the vehicle parked ("run-time static calibration"; application note AN002 says the engine can stay running).

The **IMU tab** of the web page has a **Calibrate gyro** button for it. The IMU card on the Status page shows the result and links there.

- **How**: park the tractor and switch autosteer off (the page refuses otherwise).
  - The TM171 collects data for 20 s while the page counts down.
  - Then it reports **OK** or **failed** (the tractor moved, or there was too much vibration; the previous values are kept).
  - Engaging autosteer or driving off stops the calibration.
- **How long it lasts**: per SYD's user guide the result is held in the TM171's RAM, so it lasts **until the TM171 is powered off**. Run it after starting the tractor whenever the yaw drifts.
- **Wiring**: the board connects TM171 TX to Teensy RX5 (jumper SJ1), but nothing to TM171 RX.
  - The button needs a wire from **Teensy pin 20 (TX5) to the TM171 RX pin**.
  - Without it the page reports "no reply from the TM171" after 3 s.
  - It then also tells the TM171 to stop: only its answer may have been lost (since 1 Jan 2027).
- `[status]` lines: started, done, failed, stopped, no reply.
- Constants in `TM171.ino`: `TM171_CALIB_S` (20 s), `TM171_CALIB_LIMIT` (accepted gyro error, 0.5 °/s), `TM171_CALIB_CONF`.

#### New install calibration

A second button, **New install calibration**, is the "CalibB" of SYD's ImuAssistant. The TM171 collects about 20 s of data with the module still, and stores the result in its **flash memory**.

- Run it once after installing the TM171, or after a large temperature change, with the tractor parked and autosteer off.
- It cannot be stopped once started.
- **Power must not be cut while it runs**: SYD warns a power loss during those 20 s can damage the TM171.
- The page shows the TM171's reply: saved / failed / no result after 60 s.
- **Switch the whole module off and on afterwards**, as SYD requires (the TM171 has no power switch of its own on the AiO board).

The magnetometer is never calibrated: the firmware aligns the IMU yaw to the GPS heading, so it is unused.

### TM171 settings from the page

On the IMU tab, a **TM171 settings** fold-out shows what the TM171 reported when the firmware requested its settings at start-up (Setting object 21):

- magnetometer on/off
- GyroErrFilter with the accelerometer gain (the dial next to it in ImuAssistant)
- Self-Adapt filter with the magnetometer gain
- status output, boot mode
- output data rate: a list of 25, 50 or 100 Hz. The TM171's inhibit time (the shortest gap between two packets) is shown and left as read.

About the rate:

- 25 Hz is the AgOpenGPS forum set-up, and 100 Hz what the AiO v6 firmware uses.
- This firmware takes the newest TM171 sample at each GPS fix, so a higher rate only makes that sample fresher (at most 10 ms old instead of 40 ms).
- The set-up check accepts the three. A rate read that is not in the list is shown "as read".
- The measured output rate is shown next to the rate field.

The buttons:

- **Recommended settings** loads the values recommended on the AgOpenGPS forum, the same for AgOpenWeb and AgOpenGPS: magnetometer off, GyroErrFilter 3.50, Self-Adapt 1.00, RPY + Status, UART 115200, 25 Hz, Auto boot.
- **Write to TM171** sends the form, saved to flash unless you untick it. It waits for the TM171's acknowledgement and reads the settings back.
  - Not read back yet, nothing more is written, and it is read again until the TM171 answers (since 1 Jan 2027: the start direction test could write the old baud rate and gains back). Save pressed twice in a row too (since 2 Jan 2027): the page says to try again in a moment.

**Deliberately out of reach**:

- The gyro, the accelerometer, the roll-pitch-yaw output and the UART output are always left on.
- The UART baud rate is never changed: the Teensy would lose contact with the TM171. Use ImuAssistant over the TM171's USB-C port for that.

**Safety checks**: SYD's guide does not number the bits of the settings word.

- So before writing anything, the firmware checks the reserved bits of the word it read, and the baud rate word.
- If they do not match, the page reports "layout not recognised" with the raw bytes and refuses to write.
- The layout was confirmed on a real TM171 on 24 Oct 2026. The first guess took the rate for an inhibit time, and showed a "silent time" that does not exist. The words the firmware does not know are left as read.
- All of this needs the TX5 wire.

**Addressing**: commands are addressed to the TM171's own node ID, taken from the frames it sends (the `[status]` line "settings read from ID N").

- A real TM171 answered requests sent "to everyone" (ID 0), but ignored every settings write sent that way (24 Oct 2026).
- To see what happens on the wire, the log gets the write frame byte by byte ("frame sent"), every acknowledge the TM171 sends, and the first frame of each type the firmware does not handle.

### TM171 set-up check

If nothing answers at 115200 at start-up, the firmware looks for the TM171 at its other baud rates (460800, 230400, 921600, 57600, 38400, 9600). Found, Serial5 stays at that rate and the TM171 works as usual.

A baud rate other than 115200, or settings that differ from the recommended ones above, give:

- a warning at the top of the Status page and in the IMU card (and tab)
- a `[status]` line
- a message on the AgOpenWeb / AgOpenGPS screen once a minute ("TM171 not set up: module page, IMU tab, Fix TM171 setup")

**Fix TM171 setup**:

- writes 115200 baud and the recommended settings to the TM171's flash in one go
- switches Serial5 to 115200 and reads the settings back
- the tab then asks for a **New install calibration**
- Nothing is written without that click.
- The settings must have been read first, so the TX5 wire is needed. Without it the page can only warn.


### Start direction test

With one antenna, AgOpenWeb and AgOpenGPS take the first metres after a start as forward: a tractor that backs out of the
shed first is turned round on the map until it drives forward. This test checks whether the IMU's accelerometer can tell
forward from reverse at the start itself. **It only measures**: nothing is sent to the program, nothing changes in the
steering. A later step (AgOpenWeb) may use it once it is known to work on real tractors.

IMU tab › **Start direction test** › *Switch on* (off by definition; the choice is kept, EEPROM 296). It needs:

- a **TM171** with its RX wired to the Teensy TX5 (pin 20): the test switches on its raw data output (switch bit 6, the gyro
  and the accelerometer, 25 Hz) **for this session only**: never saved in the TM171, so a power-off puts it back
  as it was. Never written while autosteer is engaged (it waits). If the roll, pitch and yaw come at under 80 % of their
  rate for 5 s with it on, it is switched off again for the session and the card says why. *Switch off* switches the raw
  output off again, tried three times when the TM171 does not take it; then the card says it is still on, until its power is off.
- or an **LSM6DSK320X** on I2C (the AiO_Micro45_IMU board): its gyro and accelerometer registers, read at 25 Hz.
- The BNO085 sends no raw data here: the card does not show.

At each start from standstill (3 s under 0.1 m/s, then 0.1 m/s or more):

1. The zero: the mean of the samples from 3 to 2 s before the start (gravity, the sensor's bias, how the box sits).
2. Up is the zero's direction; forward is the IMU's X axis (Y with *Use Y axis* in the program or *Swap roll and pitch*
   on the page), made level.
3. The acceleration forward, minus the zero, plus g times the nose-down turn the gyro saw since the start (a tractor's
   rear squats as it pulls away: the accelerometer tips nose up and part of gravity would read as speeding up), is
   added up into a speed from 2 s before the start.
4. At 1.5 km/h (where AgOpenWeb takes its first heading) it is compared with the GPS speed: `k` = the accelerometer's
   speed over the GPS's. A size of 0.5 to 1.5: forward or reverse by its sign; else *can't tell*.

Which way the IMU's X axis points in the cab is not known: the card counts the answers **along** and **against** it. With
two antennas the card also counts the starts that were the **same way** as the antennas' answer (their course against
their heading) and those the **other way round**. All the same way, or all the other way round (the box turned round): it
works. Mixed: it does not. Each start is a `[status] Start direction test:` line in the Messages, with its numbers.

The gyro's unit (documented rad/s) is checked against the IMU's own yaw in each turn of 15 deg or more; the card says
which it found.

Tested on the harness's pretend tractor only (soft and brisk starts both ways, a 6 deg slope, the box turned round, the
engine shaking, a tractor that squats a lot). On a real tractor: open, see the hand test. Not known yet: whether the
TM171 keeps its 25 Hz roll, pitch and yaw with the raw output on (the card shows both rates), and how much engine
vibration it takes.

A patent (Leica Geosystems, US8798925B2 / EP2596380B1, until July 2031) covers aligning an IMU at start-up and turning its
heading round by 180 deg, and names this linear acceleration test. This firmware aligns nothing and sends nothing to
the program; a use in the program is a separate step and needs that patent looked at first.

## Dual F9P: second F9P on the GPS2 port

**The two receivers**

- **First F9P** (GPS1, Serial7, 460800): GGA + VTG at 10 Hz, and its corrections to the second F9P over UART2.
- **Second F9P** (GPS2, Serial2, pins 7 / 8, 460800): **UBX-NAV-RELPOSNED** every epoch.

**The heading** is used only with an RTK fixed carrier solution and the flags `gnssFixOK`, `diffSoln`, `relPosValid` and `relPosHeadingValid` set. When there is no heading, the dual-antenna card and `[status]` say why:

- no corrections from the first F9P (`refPosMiss` / `refObsMiss`: the RTCM over UART2, see both receiver checks on the GPS tab)
- or a heading the F9P flags as not valid (antennas too close)

The receiver check can load `DualPosition.txt` and `DualRelPos.txt` into them.

**Finding the second F9P.** Web page: Settings → **GPS2 port: automatic** (the default). The second F9P is found by itself at every start:

- by its valid UBX or NMEA data
- or, when only bytes with nothing valid arrive at 460800 and no XIAO says hello, by a search for its baud rate at start-up (a new F9P sends at 38400)
- No u-blox receiver found there: the port goes back to listening.
- A XIAO's hello gives the port back to the XIAO.
- The port only changes hands with autosteer off.

**Status tab**, dual-antenna heading card:

- the second F9P's model and firmware, its data at 460800 (valid, wrong baud rate, nothing arriving)
- its **Setup** (all good, or what the Teensy needs and it lacks), with a link to the GPS tab
- its temperature (`UBX-MON-SYS`, since 4 Nov 2026), also in its check on the GPS tab, as for the first receiver
- A warning at the top of Status when nothing arrives from it, when it is at the wrong baud rate, or when it lacks settings.

**GPS tab**, **Second F9P check**: the details and the buttons **Set to 460800 and save**, **Compare with AOGConfigOMatic**, **Load the AgOpenGPS settings**.

**A fresh F9P** sends NMEA, not the RELPOSNED. Its sentences count as valid data, so the Teensy identifies it and checks it. The cards say "NMEA 10 Hz, no RELPOSNED" meanwhile.

**Set up automatically**, like the first receiver (see the receiver check):

- found at another baud rate, the port stays there and `DualRelPos.txt` is loaded in one go (it sets 460800)
- lacking what the Teensy needs, it gets `DualRelPos.txt` loaded, then is checked again

**A GNSS receiver on the GPS2 port while the port is off** (valid NMEA or UBX arriving): Status says to set **GPS2 port** to automatic. While autosteer is on, Status says it becomes the second F9P once autosteer is off.

**The only receiver plugged into the GPS2 port by mistake** (NMEA there, nothing valid on the GPS port): 15 s after the start-up the program's screen says
`GPS receiver on the GPS2 port: move it to GPS`, and the Status tab warns of it.

**The heading sent**:

- `relPosHeading` **+ 90°** (antennas left and right, as in the AiO firmware), used only with RTK fixed between the antennas.
- The roll of the antennas goes into `$PAOGI` when there is no IMU.
- From there everything is as with the UM982.

In AgOpenWeb: **"Dual GPS" on**. In AgOpenGPS: heading source **"Dual"**.
## Steering

The output follows the program's steer settings ("Motor driver" and the rest):

| Driver | |
|---|---|
| **Cytron** | PWM + direction; the relay output switches the valve (or the motor's clutch) |
| **IBT2** | PWM on two pins, with the enable pin |
| **Danfoss** valve | PWM around 50 % (25 % full left, 75 % full right), "Danfoss" ticked in the program |
| **Keya** motor | CAN bus (CAN3, pins 30 / 31, 250 kbit/s), found by its heartbeat at start-up or later |

**Keya** (the AiO firmware's code):

- **Kickout**: with **Current Turn** on in the program, the motor's own current is compared with the program's limit, and a wheel turned by hand against the motor cuts at once ([Keya kickout](#keya-kickout)).
- **A motor fault** (over voltage, stall, hall failure, ...) turns autosteer off and is named in the messages.
- **No heartbeat for 0.5 s** (cable, plug, power) turns autosteer off and blocks it until the heartbeat is back, as in the AiO 26 firmware.
- Only a whole heartbeat (8 bytes) counts. Until 2 Jan 2027 a damaged one could make a module with no Keya take one for found, and its own output stayed off until a restart.
- **Without a WAS** (WAS set to "differential" in the program): the wheel angle comes from the Keya's position, with a zero found driving straight ([Keya without a WAS](#keya-without-a-was)).
- **Shakes on the line**: it can be set soft near the set point ([A Keya that shakes on the line](#a-keya-that-shakes-on-the-line)).

**For every driver, as in the AiO firmware:**

- Autosteer is cut beyond **±50°** of wheel angle, or above **25 km/h**.
- Below **0.2 km/h** the wheels are not turned.
- Both speeds can be changed on the web page, Settings > Steering.
- A **WAS map** (`inputWAS` / `outputWAS` in `Autosteer.ino`) can straighten a non-linear WAS (as delivered it changes nothing).

**Steer switch mode** (the program's None, Switch or Button):

- A change while the module runs turns autosteer off and leaves it ready, as at power-on, with a line in Messages.
- A steer switch left closed when the mode changes to Switch must be opened and closed again.
- After a kickout (the wheel held or turned by hand, a Keya fault, the angle out of range, too fast) a steer switch left closed must be opened and closed again too. The program's screen says why it went off and, 6 s later, what it waits for. Until 31 Dec 2026 autosteer came back on by itself 25 ms later.
- Until 17 Nov 2026 a change from Button to None left it off for good, Free Drive too, until the module restarted.

**Min To Move and the Max Limit**:

- The PWM never goes above the Max Limit.
- With Min To Move set above it, the PWM is kept at the Max Limit and the Messages say so once.
- Until 22 Nov 2026 the PWM then went up to Min To Move x 1.2 (215 with a Max Limit of 100).

**Stored settings**: the steer settings, the steer config and the subnet are kept in the EEPROM and checked at start-up.

- A value the program cannot send gives that part a new board's defaults, saved, with a line in the Messages. (An erased or damaged EEPROM reads 0xFF: every setting on, counts per degree not a number, subnet 255.255.255.)
- Counts per degree 0 is such a value: it would divide the WAS reading by zero. Stored, it gives the defaults; sent by a program, it is not taken, the counts stay as they were and the Messages say so once.
- The program's next settings put its own back.
- Until 22 Nov 2026 they were used as read: an IBT2 was then driven as a Cytron with the relay inverted, full lock, nobody asked.

**The program's own limits**: AgOpenWeb also sends the vehicle's maximum wheel angle (PGN 247, with the wheelbase) and the minimum speed for AutoSteer (PGN 251).

- The Steering card shows them (under «Settings received from the program») next to the firmware's.
- The firmware does not cut on them: its own limits above stay. This was chosen on 3 Nov 2026, so that a limit typed in the program never surprises on the tractor.

### A Keya that shakes on the line

A Keya turns at the speed it is told, so the program's Min To Move is a speed too: however small the error, the wheel turns
at least that fast, goes past the set point and comes back. A valve is another matter: below its Min To Move it does not open.

Settings, *Steering*, **Keya: soft near the set point** (off by default) brings Min To Move in little by little: none at the
set point, all of it from the error chosen on.

The choices: 0.5° (soft), 1°, 2° and 3° (very soft). With 2° and a Min To Move of 25, the motor gets 25 from 2° of error on,
about 12 at 1° and 6 at 0.5° (the gain adds its part, as always).

- The gain works as before, and past the error chosen nothing changes.
- Start with 0.5° and go up only while the wheel still shakes. Too soft, the wheels can stop a little short of the angle asked.
- It acts on the Keya only: with a valve, or a motor on a Cytron or IBT2 driver, the choice does nothing.
- **Set it to off before AgOpenWeb's steer wizard measures** (*Tune the Wheel Response*): the wizard reads Min To Move from what the
  module drives, and would read it too low. Put it back after.
- Taken at once, also with autosteer on. The Messages say it, and at every start when it is not off.
- Not tried with a real Keya yet.

### Left / right balance

Some steering does not answer the same way to each side: a single-rod cylinder turns the wheels faster one way (the
rod's side holds less oil), and a valve can need more PWM to start one way than the other. AgOpenWeb's steer wizard
(*Tune the Wheel Response*) measures each side and sends two numbers in PGN 251, bytes 10 and 11:

| Byte | Name | What it does |
|---|---|---|
| 10 | balance | +n: the drive to the **right** above its Min To Move is (100 - n) %; -n: the same for the **left**. So the faster side is slowed down to the other one's speed |
| 11 | Min To Move extra | +n: the **right** side's Min To Move is the setting + n; -n: the **left** side's |

- Both from -50 to 50 (a value beyond is held there, and the Messages say "limited to 50").
- The side is the way the wheels must turn, decided before *Invert Motor*, so the numbers mean the same whichever way
  the motor is wired.
- The balance only lowers the faster side: the PWM never goes above the Max Limit.
- With both at 0 the output is exactly as before. AgOpenGPS sends 0 there, so with AgOpenGPS nothing changes.
- The module says that it takes them: `"aow": ["steerSides"]` in the answer of `/api/status` (no password; through the
  XIAO's WiFi, in `/api/teensy`). AgOpenWeb asks for it when the module connects, and locks *Slow the Faster Side* and the
  two sides' *Minimum To Move* with a firmware that does not take them. AiO_WEB of 30 Nov 2026 or later without the code
  is known by its name and date. Any other firmware that reads the two bytes can send the same code. With a tractor steered
  through its own CAN bus the list is empty: that steering does not use the two values.
- They are not kept in the EEPROM: every PGN 251 carries them, so they are 0 until the program's first one after a
  restart (the program sends 251 when it connects).
- The safety checks use each side's own limits: the "wheels did not follow" check (90 % of that side's most) and the
  [test push after a jump](#test-push-after-a-jump).
- The [soft start](#soft-start) never drives a side below its own Min To Move. It took the setting's before (2 Dec 2026, a
  Sourcery review), so with a soft start the side that needs more held the wheels still for the start of the ramp.
- The web page, Steering card, shows them in «Settings received from the program» (Left / right), and the Messages
  get one line when they change.

### Keya without a WAS

With the program's WAS set to **Differential** and a Keya on the CAN bus, nothing is read from the WAS plug: the wheel angle
is the Keya's position ÷ counts per degree (`zKeyaZero.ino`). The Keya counts from where the motor was when it got its power,
so its count says nothing about where straight ahead is.

- **Until the zero is known, autosteer is blocked.** That is after every start of the module, and after the Keya's heartbeat
  was lost (it may have lost its power and started counting from 0 again).
  - When the program asks to steer, its screen says *Keya without WAS: drive straight 5 m to find the zero*.
  - The Status tab shows a warning, and the Steering card a **Wheel zero (no WAS)** row: what it waits for.
- **Found driving straight**: forward, above **2.5 km/h**, the steering wheel held still (the motor within 1°), for **5 m** (and at least 2 s): about 7 s at 2.5 km/h, 2 s at 9 km/h.
  - The wheel angle the GPS heading gives (the dual heading's turn, or the aligned IMU's, and the speed), averaged over those 5 m, must be within 2°.
  - That average is the wheelbase × the heading's change over the 5 m ÷ 5 m, so the noise of each epoch cancels and only the heading's error at the two ends is left: about 0.2° with two antennas, at any speed. A time instead (2 s) would give 0.3-0.6° at 2.5 km/h.
  - The Messages say *Keya wheel zero found driving straight*, and the program's screen that autosteer can be engaged (or, with a steer switch left on, to switch it off and on).
  - With one antenna, a zero found while the tractor was backing out of the shed first is let go of once forward and reverse are turned round, and found again driving on straight. The same with two antennas, when the tractor backed out before they gave a heading.
  - It is let go of too when the Keya was without its power for a moment, even less than its heartbeat check's 0.5 s: it counts from 0 again. Other counts per degree in the program leave it where the wheels are straight.
- **Then it follows** the GPS wheel angle slowly (20 s), forward, while the wheels are within 10°, for the motor's slow slip. Before 21 Dec 2026 this was all there was: the power-up position was taken as straight ahead, so with the wheels turned when the tractor was started autosteer could start several degrees wrong.
- **The wheels are straight now** (Status, Steering card) sets the zero at once, with autosteer off: for a yard, or a tractor standing still.
- **Invert WAS** on in the program, as in the AiO firmware: nothing is learned from the GPS. The screen then says to set the zero on the web page.
- The wheelbase comes from AgOpenWeb's vehicle settings (PGN 247, sent when the program starts, when the vehicle changes and when the Teensy restarts). Until it arrives, and with AgOpenGPS, the firmware uses `WHEELBASE_M` (main .ino, 3.20 m). The Steering settings card shows which one is in use.
- AgOpenWeb's **Smart WAS** learns a zero too: use one or the other, not both at once.

### Keya kickout

A Keya needs no kickout sensor: it reports its own current and speed in every heartbeat. With **Current Turn** on in the program (AutoSteer settings, Turn Sensors) the firmware uses both.

**Current** (since 11 Nov 2026). A driver who holds the wheel stalls the motor, and its current rises to the most it can draw.

- The Keya reports whole amps. The firmware smooths them (about 0.2 s).
- It puts them on the program's 0-255 scale as amps × 32, the scale of the AiO 26 firmware: 100 % is 8 A, 1 % is 0.08 A.
- When the value stays at or above the program's limit for the [kickout delay](#settings) (0.5 s by default), autosteer goes off: `Autosteer off: Keya current kickout (5.2 A, limit 4.5 A)`.

**Slip**. The wheel turned against the motor (by more than 10 rpm), or much faster than the motor was told, for 9 heartbeats in a row.

- Autosteer goes off at once, whatever the limit: `Autosteer off: Keya kickout: wheel turned by hand (26 rpm)`.
- Until 11 Nov 2026 the slip was the only kickout, and it was compared with the program's limit. A wheel held still never counted as slip, so the motor went on fighting the driver's hand.

**Choosing the limit.** The Status tab's Steering card shows the current next to the limit, in amps (row *Keya current*). The program shows the same value in %.

1. Watch it while autosteer steers normally.
2. Hold the wheel and watch it again.
3. Put the limit between the two.

The Keya reports whole amps (the smoothed value moves between them), so a limit half-way between two whole amps is the clear choice:

| Limit in the program | 31 % | 44 % | 56 % | 69 % | 81 % |
|---|---|---|---|---|---|
| In amps | 2.5 A | 3.5 A | 4.5 A | 5.5 A | 6.5 A |
| Cuts when the Keya reports | 3 A or more | 4 A or more | 5 A or more | 6 A or more | 7 A or more |

- AgOpenWeb reads the same value (PGN 250), and also switches its AutoSteer off by itself the moment the value reaches its limit. So with AgOpenWeb the kickout delay rarely gets to count. AgOpenGPS only shows the value.
- With Current Turn off there is no Keya kickout at all.
- At 0 % AgOpenWeb sends "no limit": the current then cuts only at 8 A (the slip still cuts).
- Keep **Pressure Turn** off with a Keya: with both on, AgOpenWeb sends the pressure's limit, not the current's.
- Coming from gunicsba's Keya firmware (`AOG-Keya-CANBUS_lazykickoff95`): it reads the same current from the Keya, but puts it on the scale as amps × 20, and smooths it longer instead of waiting for the delay. The same current is a lower % there: 5 A is 39 % there and 63 % here.

At the top of `Autosteer.ino`:

- `PWM_Frequency` 1 = **122 Hz** (0 = 490 Hz, 2 = 3921 Hz). On a proportional valve 122 Hz acts as dither; a DC motor runs smoother at 490 Hz.
- `LOW_HIGH_DEGREES` **1.5**: within 1.5° of the requested angle the highest PWM drops towards the program's "low PWM". If the steering snakes, lower Kp or the maximum PWM, or go back to 3.0.

### A tractor's own steering

For a tractor **sold ready for autosteer**: it has its own steering controller, and the module steers it through the tractor's
CAN bus (`zTractorCan.ino`, since 22 Dec 2026). No WAS, no valve, no Keya. Off by default: with no brand chosen nothing is
sent on that bus. **It has not been tried on a tractor yet.**

The messages are those of the AgOpenGPS CANBUS firmware (`AgOpenGPS-Official/Boards`, GPL v3), which has steered these tractors
for years, for the brands the AiO v4.5 can steer with its one CAN port:

| Brand | Engaged by |
|---|---|
| Claas | the tractor's button, or the program's screen |
| Valtra / Massey Ferguson / McCormick | the tractor's button, or the screen |
| Case IH / New Holland | the tractor's button, or the screen |
| Fendt (SCR, S4, Gen6), Fendt One | the screen: its button is on another CAN bus (the K-Bus) |
| JCB, Lindner | the tractor's button, or the screen |
| Cat MT, late and early | the tractor's button, or the screen |

**Before buying or wiring anything: the unlock and the plug.** Some newer tractors let another make's guidance steer them only
after their maker's unlock, and each model has its own plug. Ask the dealer about the tractor's exact model and year. What is published:

| Tractor | Unlock | Steering CAN bus (V-Bus) |
|---|---|---|
| Fendt (SCR, S4, Gen6, One) | Fendt's part ACP0595080, steering by others (1) | not known here |
| Claas Arion / Axion, MR models (Axion A44, A50, A51, A60, A61, A64; Arion A74 to A77, A94 to A97) | parameter 64007 of its steering controller (a Danfoss PVED-CL) changed from 27 to 30, saved, its power off and on; only tried on an Axion A60 (1) | not known here |
| Claas, before those (Arion A34 to A37, Axion A23, A40, A41) | not known here | at the ATP module, and the steer rocker switch has to power the controller (1) |
| Case IH | not known here | diagnostic plug behind the seat: pin H CAN H, pin J CAN L; or the guidance controller's 40-pin plug X-716: pin 3 CAN H, pin 13 CAN L (2) |
| Massey Ferguson 6718S, Valtra S4 | none was needed on the forum's Massey 6718S (4) | the diagnostic plug labelled X184: pin C CAN H, pin D CAN L (4) |
| JCB Fastrac 4220 | not known here | the Deutsch diagnostic plug labelled DS3 (4) |
| New Holland, the newest generation | a code that seems to be for that tractor on that day only; no way round it known (3) | not known here |
| Deutz-Fahr (not in this firmware's list of brands) | not known here | another plug in another place on nearly every model: three kinds on three tractors of 2022 to 2025 (3) |
| The other brands | not known here | not known here |

(1) the notes in the AgOpenGPS CANBUS firmware. For the Claas parameter they warn: it changes the tractor's own safety checks, the
driver has to keep the steering switched off when it is not in use, and the variable-ratio steering most likely stops working.
This firmware does not change it. (2) [MechanicTony/AOG_CAN_Teensy4.1](https://github.com/MechanicTony/AOG_CAN_Teensy4.1).
(3) an installer's experience. A tractor that stays locked can still have a Keya motor or a valve of its own.
(4) AgOpenGPS forum: [Massey 6718S](https://discourse.agopengps.com/t/steering-a-22-mf-6718s-over-canbus/11955), [Valtra S4](https://discourse.agopengps.com/t/canbus-for-beginners-super-simple/3814?page=59), [Fastrac](https://discourse.agopengps.com/t/canbus-for-beginners-super-simple/3814?page=41).
None of it has been checked on a tractor with this board: measure the pins before connecting.

**Finding the plug.** On most tractors the steering bus is on pins **C** (CAN H) and **D** (CAN L) of a round 9-pin diagnostic plug (3).
Two things go wrong, also on tractors straight from the factory (3):

- **the plugs are in each other's place**: often there are two or three that look the same (a JCB Fastrac and a Massey Ferguson had them
  swapped), so where a plug sits does not prove which one it is
- **pins C and D are swapped inside the plug** (a Valtra and two other tractors): the board then hears nothing at all, as if it were not
  connected

To check a plug: leave the brand on none, so that nothing is sent, connect the board with the ignition on, and open the
[CAN tab](#can-tab): it names the steering controller when it hears one. Frames but no controller: try the next plug. Nothing at all:
swap CAN H and CAN L, then try the next plug. Choose the brand only once the tab has heard the bus. Only on a bus of 250 kbit/s, the
speed the board uses: on another speed it disturbs what is there (Fendt One's K-Bus has 500).

**Setting it up**

1. Wire the tractor's steering CAN bus (the *V-Bus* above and in the AgOpenGPS CANBUS documents) to the AiO: AmpSeal 16 CAN H, 17 CAN L, and ground.
   The board needs its CAN chip (U17, with D5). Never a bus of another speed than 250 kbit/s. Take any other guidance system off that bus.
2. Turn the ignition and the tractor's own autosteer switch on. The [CAN tab](#can-tab) names the brand it hears.
3. **Settings, Steering, Tractor's own steering**: choose the brand, Save. It is taken at once, kept through restarts, refused while autosteer
   is engaged. The CAN tab's card then says *ready*, and the angle there follows the wheels.
4. In the program: Steer Switch on **Button**, Proportional Gain 15, Max Limit 254, Min To Move 5 (that firmware's own advice), and Zero WAS with the wheels straight. Set the
   Counts per Degree until the angle on the screen is the wheels' own, as with a WAS.
5. First standing with nobody near the wheels, then slowly in an open field, a hand near the wheel.

- The program's motor settings (driver, direction, Danfoss) and Invert WAS are not used. The steering loop runs at 25 Hz, as in that firmware.
- With a Keya on the bus the Keya steers, and nothing is sent to the tractor. A tractor told to steer before that is told once to let go, as soon as the bus takes it.
- Nothing is sent before the module hears something on the bus, and again after 2 s without a frame: on swapped wires, or at another speed, it would only disturb the tractor's own controllers.
- With the Steer Switch on None or Switch the tractor's button only turns autosteer off.
- Left out: the hitch, the work switch by CAN, and everything on the K-Bus and the ISOBUS (other CAN ports).

**Autosteer goes off**, and the program's screen and the CAN tab say why:

| On the screen, after `Autosteer off:` | What to look at |
|---|---|
| `tractor's steering not heard on the CAN bus` | nothing from it for 1 s (a Fendt: no curve of its wheels, also when it still says that it stopped): the ignition, CAN H and L not swapped, the plug, the brand, the maker's unlock (table above) |
| `another brand's steering is on the CAN bus` | the brand chosen; the CAN tab names the one heard |
| `tractor's steering not ready: switched on?` | the tractor's own autosteer switch, its seat and road-mode locks, the maker's unlock |
| `the tractor switched its steering off` | the same, while it steered: the driver turned the wheel, or a fault of the tractor |
| `the tractor's steer button` | pressed |
| `the tractor's wheels did not follow` | 5° or more from the command for 3 s: the tractor's steering valve, oil, its fuse |
| `another guidance system steers on the bus` | another display or steer module still connected |
| `a Keya answered: it steers, not the tractor` | set the brand to none, or take the Keya off the bus |

### CAN tab

The **CAN** tab shows what the module hears on its CAN bus (CAN3, AmpSeal 16 CAN H and 17 CAN L, 250 kbit/s,
`zCanMonitor.ino`). The tab only listens. It shows once something is heard there, or chosen in Settings ([the tabs](#the-tabs)). An implement's GPS ([Implement mode](#implement-mode)) steers nothing, so its page does not have it.

- **Tractor's own steering**: a tractor sold ready for autosteer has a steering controller on its CAN bus.
  - Nothing heard at all since start-up: the card says so, and what to try: the ignition, CAN H and CAN L swapped (some tractors have them the wrong way round inside the plug), the next plug.
  - No brand chosen: the card names the controller it hears and the brand to choose in Settings, by the identifiers in the AgOpenGPS CANBUS firmware (`AgOpenGPS-Official/Boards`, GPL v3) and in gunicsba's version of it (`gunicsba/AOG_CAN_Teensy4.1`: the Claas Xerion, the Massey Ferguson 5S). It also says when another guidance system on the tractor is talking to that controller.
  - A brand chosen ([A tractor's own steering](#a-tractors-own-steering)): ready, steering or blocked and why, the angle measured and the one commanded, the tractor's steer button, the commands sent.
- **CAN bus**: the frame rate (Hz), how many identifiers, the Keya, the [wheel IMU node](#wheel-imu).
- **CAN monitor**: every identifier heard since start-up or **Clear** (up to 64): how many frames, their rate (Hz), the last bytes (those that changed in the last second are marked), when it was last heard. A 29-bit identifier is read as J1939 (its PGN, the address it went to and the one that sent it). **Pause**, a filter, and **Save the table (CSV)**.
- **Tractor not on the list?**, folded at the end: a recording of the bus, only for a tractor that is not in the list of brands, or whose steer button does nothing here. Set the brand to none, open **Record its CAN bus**, write the tractor's make, model and year, press **Record** and do what each of its 6 steps says: wheels straight, full left, full right, straight again, the tractor's own autosteer button 3 times, and, when another guidance system is on the tractor, that one steering. A step ends by itself (10 to 30 s, 100 s in all) or with **Next step**; **Stop and save** ends it at any time. The browser saves one file, `can-recording-<date>-<time>.csv`:
  - every frame with the time the module read it (two that came together may be the other way round), in the format of [SavvyCAN](https://github.com/collin80/SavvyCAN), a free program to look into a CAN bus. At the file's end, its notes: the tractor, the firmware, each identifier with its name and number of frames, and the time each step began. SavvyCAN shows the notes and the steps from its version 243 on; an older one may refuse the file until the last lines, the ones starting with `#`, are deleted.
  - nothing is sent for it, and another guidance system can stay connected and steer: its commands and the steering controller's answers are then in the file too. A controller may stay silent until a guidance system talks to it, so that is the best recording.
  - the module keeps the last 4096 frames (4 s of a very busy bus) and the page asks for them at 5 Hz. Frames lost on the way, in the CAN chip or because the page could not keep up, are counted on the page and in the file. If there are any, use the network cable instead of the XIAO's WiFi.
- The board needs its CAN chip (U17, with D5): the official READ ME lists them as parts to leave out without CAN.
- On the bus the module is a node at 250 kbit/s, as always for the Keya (it acknowledges frames). Never connect it to a bus of another speed: a Fendt One's K-Bus runs at 500 kbit/s.

### Wheel IMU

A second wheel angle, from an IMU on the steered wheel's knuckle. By itself it is only **a test beside the WAS** (since 18 Dec
2026): shown on the page and kept for 5 minutes, never used to steer. Chosen on the Settings tab (since 22 Dec 2026), autosteer
**steers by it instead of the WAS**. It has not been tried on a tractor yet: compare it with the WAS first.

**The node** (`Firmware/WheelImu_Node`, its README has the parts and the wiring): the wheel IMU board (`WheelImu_Board`)
in a box on the knuckle, on the CAN bus with the Keya (CAN3, 250 kbit/s, AmpSeal 16 CAN H and 17 CAN L). It sends the yaw
of the board's own IMU (an LSM6DSK320X), or of a TM171 or a BNO085 wired to it,
at 100 Hz (id 0x300, the frame of NikName227's firmware) and its health at 1 Hz (id 0x301). Nothing to
set: the firmware finds it by its first frame and says so in the Messages. A TM171 can also be wired
[straight to the Teensy](#without-a-node-a-tm171-on-the-radio-port), with no node.

**How the angle is found** (`zWheelImu.ino`): the wheel IMU turns with the tractor and with the wheels, the tractor's own
IMU (TM171 or BNO085) only with the tractor. Their changes are added up: the difference is the wheel angle plus a constant
(the zero) plus the two gyros' drift. It needs, after every start:

1. **The tractor IMU's direction** against the heading, the one the IMU card already learns in the first turn (or set on
   the Settings page). Without a tractor IMU it waits for one.
2. **Which way the node turns** (it may be fitted upside down): learned in the first turn (60° of it).
3. **The zero**, from the GPS: driving steadily forward above 2 km/h, the tractor's turn rate at its speed gives the
   wheel angle (wheelbase × turn rate / speed, the wheelbase from AgOpenWeb's vehicle, PGN 247,
   3.20 m until it arrives). Driving straight (under
   3°) that is the zero: learned quickly in the first 20 s, then slowly. After 5 s and 5 m, and once the turn before showed
   it fitted right (below), the angle is shown as ready.
4. **Each side's scale**, from the same reference in gentle curves (4° to 15°, the wheels steady): the IMU is on one
   wheel, which turns more inside a turn than the middle of the axle (Ackermann). Sharp U-turns do not teach it.
5. **The drift per turn**: the two gyros never agree exactly, and a U-turn moves the zero. After each turn of 90° or
   more, the zero's change on the next straight pass gives the drift per 360° turned, each way; it is then put in as
   the tractor turns.

Standing (GPS under 0.5 km/h) the changes are drift and are left out, unless the wheels are being turned. A frame lost
for 0.2 s (cable, power), the node's IMU silent, or a jump of its yaw: the wheels may have turned meanwhile, so the
zero is learned again before the angle counts. A U-turn's 25 Hz chassis lag is made up from the turn rate; set the
tractor's TM171 to 100 Hz (IMU tab) for the best result.

**On the page** (Status tab, card *Wheel IMU*, only when a node is heard): its angle, the WAS beside it and the
difference, what it is learning (with the reason it waits), the GPS angle, the zero, each side's scale and the drift,
the node's frame rate (Hz) and **its IMU**: the board's chip (LSM6DSK320X), a TM171 or a BNO085 (byte 7 of the node's frames),
its rate, and a TM171's quality. **Save the last 5 minutes (CSV)** downloads 10 rows a
second (`GET /api/wimu`, in pieces): time, WAS, IMU, GPS angle, the set angle, speed, zero and flags (1 the IMU angle
counts, 2 learning the zero, 4 learning the scale, 8 autosteer on, 16 standing, 32 node lost, 64 GPS angle known, 128 it steers).
Drive a few passes and U-turns, save it, and send it: that is the test.

**Another IMU after a restart** (the node takes the board's chip when nothing sends on its J5 at power-up, and what is there when it
does): it may be fitted another way up, and its scale and drift are its own, so the firmware says so in the Messages and
learns all of it again, which way it turns too.

An implement's GPS (implement mode) notes the node and does nothing with it.

#### Without a node: a TM171 on the radio port

A TM171 on the knuckle can be wired straight to the Teensy, on **Serial3**, the port of the correction radio (the XBee's
socket on the Micro, the radio header on the Standard). One or the other: with the TM171 there the radio comes out of its
socket, and the corrections must come from the program (NTRIP). Not tried on a tractor yet.

| Wire | Where |
|---|---|
| TM171 TX | Teensy pin 15 (RX3), the pin where the radio sends |
| TM171 GND | GND of the board |
| TM171 supply | 5 V, as the tractor's TM171 |

- Before the TX goes on, power the TM171 alone and measure TX to GND with a multimeter: it must idle at about 3.3 V, the most a Teensy
  pin takes.
- Its settings are the tractor TM171's, better at 100 Hz: they are [written](#tm171-settings-from-the-page) with it plugged in
  place of the tractor's, or by its USB cable, **before** it goes on the wheel. From the radio port it is only read.
- A serial wire that long next to a motor is less sure than the CAN bus: shielded, away from the motor's wires. A frame damaged on
  the way is thrown away and counted (*damaged* on the card).

**Settings, Radio port (Serial3), Wired there: wheel's TM171**, Save. It is taken at once, kept through restarts, refused while
autosteer is on, and Restore defaults goes back to the radio. From then on everything of this section holds as with the node: a test
beside the WAS, and [the wheel angle](#steering-by-it) once *Wheel angle from* says Wheel IMU. It goes off for the same reasons, a
broken wire within 0.2 s.

- The port still on the radio: the Messages say that a TM171 sends there, and nothing steers by it.
- A radio still in its socket: no angle comes, and the card says so.
- A node on the CAN bus at the same time is not used; the Messages say so.
- An implement's GPS keeps the port for the radio, whatever is chosen.

#### Steering by it

**It needs** the node (or the [TM171 on the radio port](#without-a-node-a-tm171-on-the-radio-port)), the tractor's own IMU (TM171, BNO085 or LSM6DSK320X) and the GPS. A WAS is not needed; one still fitted
is only shown for comparison.

1. With the WAS still steering, drive a few passes and look at the Status tab, card *Wheel IMU*: the **Difference** should stay
   under about 0.5° driving straight and 1° in turns.
2. **Settings, Steering, Wheel angle from: Wheel IMU**, Save. It is taken at once, kept through restarts, refused while autosteer
   is on, and Restore defaults goes back to the WAS.
3. **After every start** drive a turn of about 90° and then 5 m straight, above 3 km/h. Until then autosteer is blocked, and the
   card shows the four steps with the one it waits for. The program's screen says *Wheel IMU ready: autosteer can be engaged*.
4. **With one antenna, start off forwards if you can.** The module takes the first movement for forward. If the tractor backs out
   of the shed first, it takes a turn, about 50 m driven on above 5 km/h (the way to the field), then step 3; the Messages say
   *Forward and reverse turned round*. With two antennas it knows from the start, and with one after 100 m driven off forwards:
   from then on it is never turned round, however far the tractor backs up. Reversing teaches it nothing either way.

Nothing of the program's WAS settings is used (counts per degree, Invert WAS, Ackermann, WAS offset): the angle comes in real
degrees and the zero from the GPS. So **Zero WAS** and **Smart WAS** in the program do nothing here; pressing them only shows
*WAS offset not used*. The motor's settings (driver, direction, gains, PWM) count as always.

**Autosteer goes off** and stays blocked until the zero is learned again (5 m straight) when:

- no frame comes from the node for 0.2 s, its IMU stops, or the tractor's IMU stops or freezes;
- one of the two yaws jumps (the tractor IMU's by more than 2° and 60° a second, in one step or in several small ones: until 1 Jan 2027 a step of up to 45° was taken as a turn, and
  the wheel angle was that much out until the check against the GPS stopped autosteer). The wheel IMU's by more than 2° and 120° a second, in small steps too since 2 Jan 2027: each
  frame had the whole allowance to itself, and a yaw put 40° right in 0.2 s turned the wheels up to 24° the wrong way;
- the angle stays more than 8° (in sharp turns 70 %) from the one the GPS heading gives, for 1.5 s above 3 km/h: an IMU loose on
  its bracket;
- the wheels do not follow at the Max Limit for 0.5 s (as with a WAS, here also with the WAS check off).

With a steer switch left on it stays off until the switch has been off once.

**Fitted or set wrong** it never becomes ready, and the card and the program's screen say what is wrong:

| On the screen | What to look at |
|---|---|
| `wheel IMU not on the CAN bus (cable, power?)` | the node's 12 V, CAN H and L not swapped |
| `no yaw from the wheel's TM171 (wire, power?)` | on the radio port: its TX wire, GND and 5 V |
| `wheel TM171: no yaw (a radio on its port?)` | on the radio port: bytes come and they are no angles. The radio is still in its socket, or the TM171 sends other outputs |
| `no yaw from the tractor IMU (wire, power?)` | the tractor's IMU was there and stopped |
| `the wheel IMU needs the tractor's own IMU: none found` | a tractor with two antennas and no IMU cannot use it |
| `wheel IMU does not see the turns: fit it lying flat` | the box stands on its side; upside down is fine |
| `wheel IMU does not turn with the wheels: on the knuckle?` | the box is on the axle or the frame, not on the part that turns with the wheel |
| `the wheel IMU and the tractor's IMU are swapped` | the tractor's IMU is on the wheel and the node in the cab |
| `tractor IMU against the GPS: wrong yaw direction set` | Settings, IMU, Yaw direction: put it on automatic |
| `GPS says the tractor drives backwards: antennas swapped?` | the two antenna cables of the UM982 |
| `wheel IMU: waits for the GPS (no position)` | the antenna, the sky; once ready it keeps its angle without a position |
| `Wheel IMU and GPS do not agree: check the wheelbase` | the vehicle's wheelbase in AgOpenWeb (only said; it steers) |
| `WAS and wheel IMU do not agree: is the WAS unplugged?` | the WAS steers and reads more than 12° from the wheel IMU (only said) |

Other firmwares steer by a wheel IMU too (NikName227's and MarekJarczewwski's, with a drift typed in by hand). The official AiO 26
firmware has only a design paper for it; what it has is a "virtual WAS" from the Keya's encoder and the GPS.

## Autosteer safety

Everything here acts only on the module's own outputs (valve, Danfoss, Keya), like the steer switch. The tractor's own steering is never touched.

### WAS check

The WAS voltage (single input) must stay between **0.2 and 4.8 V**. A broken wire, a loose plug or a dead sensor gives a reading at one end, which would drive the valve hard.

- **Out of range for 75 ms** (4 readings in a row at 40 Hz, 8 at 100 Hz): autosteer off at once and blocked (`WAS: 0.05 V, out of the 0.2-4.8 V range ... - autosteer blocked`, and on the program's screen). Shorter glitches are ignored.
- **The converter on the board (ADS1115) does not answer**: the same, and said so (since 1 Jan 2027). It was read as 0 V. On the differential input that is a wheel angle like any other: steering a tight turn, it could pass for the angle the wheels had, and the steering went on by it. The same when it answers but did not take the request for a new reading (since 2 Jan 2027): what it gives then is the one before.
- **It did not answer as the module started** (a bad contact, a dip of its supply in that moment): the module starts as GPS only, IP .120, as without one. Since 1 Jan 2027 it is looked for again at 1 Hz; once it answers three times in a row autosteer starts, with no restart (the address stays .120 until the next one). With the program's AutoSteer button left on meanwhile, the screen says to turn it off and on (`WAS converter found: AutoSteer off and on`): nothing steers by itself, also after the network cable was out for a while.
- **Back in range for 1 s**: the block ends, and autosteer must be engaged again by hand.
- Until 17 Nov 2026 both times were skipped when they started on an even millisecond (about every second time): one reading out of range blocked autosteer, and one reading back in range ended the fault.

**Differential input** (A/D converter "Differential" in the program): −0.5 to 4.8 V.

- A negative reading means WAS_H is under WAS_L: nothing is wired to WAS_L (AmpSeal pin 3).
- That is the usual case of a 3-wire sensor (signal on pin 2, ground on pin 4) with the program set to Differential.
- The reading would be a large angle to one side (−98° for −3.67 V).
- The message, the Status page and the program's screen say to choose Single (AutoSteer, Hardware, A/D converter), or to wire the sensor's ground to pin 3 too.
- A wire that floats mid-range is not seen by the voltage: see the next point.
- A Keya with no WAS uses this setting for "no WAS" ([Steering](#steering)): once the Keya is heard the WAS input is not read, and a fault it gave before that (the open input, read until the Keya's first heartbeat when the motor gets its power after the module) is over.

#### Plug out or broken wire inside the range

**Plug out or broken wire inside the range** (since 19 Nov 2026): an open input floats and can settle anywhere inside 0.2-4.8 V. A Puma read 3.93 V with the WAS plug out, as 29°, and no fault. Two checks of the angle catch it.

**Jump**: the angle changes 20° or more within 0.15 s (133°/s), and stays changed for 50 ms. Wheels turn 25-40°/s under autosteer, about 80°/s with a fast hand on a quick steering.

- Autosteer is blocked at once, also standing still with autosteer off:
  - `WAS: the angle jumped 29.4 deg, more than 20 in 0.15 s (2.47 V to 3.93 V): faster than wheels turn - WAS plug, wire or sensor? - autosteer blocked`
  - on the program's screen `WAS jumped 29 deg: plug or wire? Autosteer blocked`
  - and the STEER LED red
- One bad reading that comes back is not a jump.
- A plug coming out can pass the top of the range for a reading or two before the open input settles inside it. Those readings are not looked at, and the ones before them are kept, so the jump is still seen (until 5 Dec 2026 they were forgotten, the jump was missed and autosteer pushed until *wheels that do not follow*: Teensy harness, 0.6 s; now 0.15 s).
- The block ends 3 s after the last jump (with a steer switch, once it is off). The plug going back in is a jump too.
- The plug may still be out then, so the next engage starts with a [test push](#test-push-after-a-jump).
- A reading that drifts slowly is not seen. The Status line *WAS sensor* shows the fastest change within 0.15 s of the last 10-20 s, so a test shows how fast the reading moved.

#### Test push after a jump

**Test push after a jump** (since 26 Nov 2026): until then the block ended 3 s after the last jump even with the plug still out (a Puma, 25 Nov 2026: 11 s at a fake 23°), and engaging again pushed the wheels by a fake angle until *wheels that do not follow* turned autosteer off.

Now, after a jump, autosteer can be engaged again after the 3 s, but its first push is a test:

- gentle: Min To Move plus a third of the way to the Max Limit (Puma, Min 34 / Max 99: PWM 55)
- the way the program asks
- for at most 0.7 s; the angle must move 1° that way, two readings in a row while it pushes
- standing still (below the minimum steering speed) there is no push: the test waits until the tractor drives; a pause like that does not count, so it never pushes more than 0.7 s in all
- when the program asks past its maximum wheel angle and the wheels are already well over to that side (10° short of it, and at least half of it: they may be at the stop), it pushes towards straight ahead instead
- a jump during the test starts it again: the movement of a plug going in does not count

The wheels follow (plug back in):

- the module steers on at once, as usual
- `WAS: the wheel angle followed the test push (PWM 55: 1.2 deg in 0.25 s) - the WAS reads the wheels again, autosteer steers on`
- on the program's screen `WAS OK: the wheels followed the test push` (not a warning)

The angle does not follow (plug still out, wire broken, no oil pressure):

- autosteer off: `Autosteer off: WAS did not follow the test push: plug?`, with a `[status]` line that gives the PWM and how far the angle moved
- the real wheels moved a few degrees for 0.7 s at most (Teensy harness: 4-8°)
- the next engage tests again; with a steer switch, turn it off first
- only the wheels answering a push ends it (or a restart, or the WAS check switched off): a reading that sits still or drifts does not

While a test is still needed, the STEER LED stays red, the Status line *WAS sensor* says `test push at the next engage`, and an alert on the Status tab explains it.

**Wheels that do not follow**: autosteer pushes at 90 % of the Max Limit or more for 0.5 s, and the angle moves less than 1° towards the set point, or moves away. (0.8 s from the start of a push: a valve or motor takes up to 0.3 s to react.) With *Soft start* on, a push counts from when the rising output gets to 90 % of the Max Limit, so after engaging the cut-off comes up to nine tenths of the soft start later: under that the wheels may only creep, and judged there a slow valve would be taken for a WAS that does not answer.

- Autosteer off, with a `[status]` line that gives the PWM and the angles. The program's screen says how they did not follow:

| What the angle did | Program's screen | Look at |
|---|---|---|
| went 3° or more the **other way** | `Autosteer off: wrong way: check Invert WAS, Motor direction` | the program's steer settings: one of the two is the wrong way round (with the [wheel IMU steering](#steering-by-it), only Motor direction) |
| **did not move** (less than 0.5°) | `Autosteer off: wheels did not move: WAS plug, motor driver?` | the motor driver in the program's steer settings (Cytron, IBT2, Danfoss), its power, the WAS plug; with a Keya, its power and the WAS plug |
| moved a little | `Autosteer off: wheels did not follow: WAS plug?` | the WAS plug or wire |

- A hand that holds the steering wheel against autosteer, or wheels against a stop, turn it off the same way.
- With a steer switch, autosteer stays off until the switch is turned off.
- Not judged:
  - a set point past the program's maximum wheel angle plus 2° (35° when the program does not send it: AgOpenGPS), because the steer wizard's Maximum Steering Angle step drives the wheels to the stops on purpose
  - a Max Limit less than 10 above Min To Move
  - below the minimum steering speed (no push then)

Both checks are off with the WAS check (bench) and with a Keya as the WAS.

Not caught:

- a sensor arm that slips (the angle moves with the wheels, but wrong)
- with no jump seen (the plug already out at power-on, or a slow drift), a floating reading that sits near the set point while autosteer drives gently: the line error then grows until the module pushes at its Max Limit
- a floating reading that happens to move 1° the pushed way during a test push

#### Bench and messages

**Bench without a WAS**: switch the check off on the page. While off:

- a warning on Status, a `[boot]` line, a note on the program's screen
- an out-of-range angle goes to the program as 0°
- Switch it back on before using the tractor.

**The fault is told on the program's screen** when it starts, and again each time the program's AutoSteer button goes on while it blocks (at most every 3 s; since 12 Nov 2026).

- A bench board with no WAS reads about 4.9 V from power-on, before the program runs. Until then, pressing AutoSteer only showed the button red, with no reason.
- The same for a Keya that does not answer.
- Since 17 Nov 2026, when the fault is over and only a steer switch left on still blocks, it says so (`WAS in range again: steer switch off and on`).
- With a WAS fault and a silent Keya together, Messages gets a line for each (the program's screen shows the WAS).
- Since 24 Nov 2026 a fault still there wins the screen's one line over one that is over: a Keya still silent is shown, not `WAS in range again` (found by Sourcery on #148).

### Why autosteer went off

Autosteer stops at the next steering loop (25 ms; 10 ms with the loop at 100 Hz).

The reason goes to Messages, to the web page and to the program's screen:

- AgOpenWeb: "AiO Board Msgs", on by default
- AgOpenGPS: "Hardware Messages", off by default

| Cause | Program's screen |
|---|---|
| steer switch / button | `Autosteer off: steer switch` |
| pressure / current kickout | `Autosteer off: pressure kickout (40 %, limit 36 %)` |
| wheel encoder | `Autosteer off: wheel encoder kickout (5 pulses)` |
| Keya current / slip / fault | `Autosteer off: Keya current kickout (5.2 A, limit 4.5 A)` / `Keya kickout: wheel turned by hand (26 rpm)` / `Keya motor fault (0x0002)` |
| Keya not responding (no heartbeat for 0.5 s; also each time the program's AutoSteer button goes on while it blocks) | `Keya not responding (CAN cable?): autosteer off` |
| wheel angle / speed beyond the limits | `Autosteer off: wheel angle 63 deg, beyond +-50` / `speed 27 km/h, above 25` (the maximum set on the web page) |
| WAS out of range (also each time the program's AutoSteer button goes on while it blocks) | `WAS fault (0.03 V): autosteer blocked` |
| WAS angle jump (also each time the program's AutoSteer button goes on while it blocks) | `WAS jumped 29 deg: plug or wire? Autosteer blocked` |
| wheels did not follow at the Max Limit for 0.5 s | `Autosteer off: wheels did not follow: WAS plug?`, `wrong way: check Invert WAS, Motor direction` or `wheels did not move: WAS plug, motor driver?` |
| pressure / current sensor above its limit for 3 s with autosteer off: it can never come on (each time the program's AutoSteer button goes on) | `current sensor at 100 % at rest: is one fitted?` |
| the wheel IMU, when it [steers](#steering-by-it) (also each time the program's AutoSteer button goes on while it blocks) | `Autosteer off: wheel IMU not on the CAN bus (cable, power?)`, or its other reasons |
| the [tractor's own steering](#a-tractors-own-steering) (also each time the program's AutoSteer button goes on while it blocks) | `Autosteer off: tractor's steering not heard on the CAN bus`, or its other reasons |
| after a WAS jump, the angle did not follow the test push | `Autosteer off: WAS did not follow the test push: plug?` |
| no steering data for 2.5 s | `Autosteer off: no steering data from the program for 2.5 s` |

**When the program itself turns autosteer off** (its button, the tractor outside the field boundary, its speed limits, RTK lost, the steer wizard), the module only sees the program's bit go to zero:

- Messages and the web page say `by the program (its screen says why)`.
- Nothing goes to the program's screen (it knows).
- With Button as the steer switch, the physical button alone reads `steer button`. (Until 27 Oct 2026 the program's button read `steer button` too.)

### Watchdog and crash

- The hardware watchdog restarts the Teensy if the firmware stops for **2 s**. Half a second before, the autosteer outputs are switched off, and a Keya or a tractor's own steering is told to stop.
  - Until 2 Jan 2027 those two were not told: they went on by the last command until their own timeout, which Keya does not document.
- On a crash (a processor fault), the outputs go off at once (a Keya gets speed 0), then the Teensy restarts.
  - A crash because the memory for running programs ran out too, since 2 Jan 2027: the part that switches off has memory of its own. Before, the outputs stayed on until the watchdog's restart, up to 2 s.

### Why the Teensy started

Shown in a `[boot]` line, on the Firmware tab, and after a watchdog or crash restart on the program's screen:

- power on
- restart by software
- **WATCHDOG** (the line gives where the loop was)
- **CRASH**:

`[boot] Start: CRASH at 0x0001D542, called from 0x0001EC86 (fault 0x00000082, address 0x2007A01C), restarted by the watchdog (v4.5_AiO_WEB, Teensyduino 1.58). Please send this line`

The addresses only mean something with that build. Send the `.elf` too: Arduino IDE → Sketch → Export Compiled Binary, then `build/teensy.avr.teensy41/v4.5_AiO_WEB.ino.elf` in the sketch folder.

## Network stack

NativeEthernet runs the network stack (FNET) from a 1 ms timer interrupt. That could change the stack's memory in the middle of a network call from the loop (the crash at `0x0001D542`).

- The firmware stops that timer after `Ethernet.begin()`, and runs the stack itself from the loop and in every wait for the network (`zNet.h`).
- NativeEthernet itself is not changed.

**Short packets.** A steering, steer settings or steer config packet from the program (PGN 254, 252, 251) shorter than its length byte says (8 data bytes) is dropped, with a line in the messages at most every 10 s.

- Until 22 Nov 2026 the bytes it lacked came from the packet before: a short steer settings packet saved counts per degree 1 instead of 120.

**mDNS** (`aio.local`): FNET's own responder, started after the IP is set (`mdnsStart` in `zEthernet.ino`) and run by the same polling.

- The page is announced as `_http._tcp`, for the fork's **Search the network**.
- And as `_aowcard._tcp` with TXT `v=1` and `path=/`, for the official AgOpenWeb's add-on cards (`Docs/ADD_ON_CARDS.md`).
- Both under the instance name `AiO-xxxx`. The four digits are the last four of the board's Ethernet MAC.

**Ethernet MAC.** Each board uses its Teensy's own MAC, the one PJRC writes into every Teensy 4.1 (`EthernetStart` in `zEthernet.ino`). The `[boot]` messages show it (`Ethernet: MAC 04:E9:E5:...`).

- Until 2 Dec 2026 every AiO board had the same MAC, `00:00:56:00:00:78`, from the AiO v4 firmware.
- With two AiO boards on one switch or router (the tractor's module and a seed drill's GPS in [Implement mode](#implement-mode)), the switch sent the traffic for both to one board. The other one's page and name could not be found.
- A Teensy with no MAC in its fuses keeps the old one.

## Main loop

Nothing in `loop()` waits. On the two-F9P + BNO085 board (measured):

- about 38 000 passes at 600 MHz: 38 kHz
- about 31 000 at the 450 MHz the firmware is built with since 4 Nov 2026
- longest pass 3.5 ms, the same as at 600 MHz: it waits on the BNO085's I2C, not on the processor
- 850 before 3 Nov 2026

The Firmware tab shows the longest pass. The diagnostic report has the pass rate (Hz) and the time each step takes (`diag.loop`): that is how a slow step is found.

**GNSS receiver**: each pass reads everything the receiver has sent (up to 512 bytes, about one GGA).

- Until 3 Nov 2026 it read one byte per pass. With an RTK fix an F9P at 10 Hz sends about 1300 bytes/s, more than a slow loop took.
- So the 2 KB serial buffer overflowed, GGA sentences were cut, the position came and went, and the dual heading was never used.

**Receiver set-up check** (both F9Ps): at 1 Hz. Before 3 Nov 2026 it walked the whole settings file at every pass (1 ms each time, most of the loop on that board).

**Steering**: on its own timer, 40 or 100 Hz (Settings), whatever else the loop does.

**Web page**: never waits for a browser for more than 3 s, and the page goes out in small pieces between steering loops (see Web page).

**Memory for the stack**: RAM1 (512 KB) holds the code that runs from RAM (counted in 32 KB blocks) and the variables; the rest is the stack.

- The report shows what is left of it when the report is made (`diag.ram.stackFree`).
- On 4 Nov 2026 the temperatures took that code just over 256 KB, and the stack lost a whole block (10 KB left).
- The web page's answers and JSON now run from flash (`FLASHMEM`), and the GitHub check fails when a build leaves less than 32 KB.

**Timers**: a timer that starts with the time (0 = not running) is started with `msStamp`: the time itself, never 0, never ahead of the loop's time.

- Until 21 Nov 2026 about 40 of them (the receiver, the dual F9P, the IMU, the LEDs, the XIAO, a message held 3 s) started one millisecond ahead half the time.
- In that millisecond a 1 Hz job could run twice, a message be said twice, "heard lately" read no, or a time on the page read 49 days.
- The steering's own timers had it fixed on 17 Nov 2026 (see WAS check).

**BNO085 on I2C**: found at start-up (up to 1.5 s of waiting, before the loop starts); with no IMU found, its address and the LSM6DSK320X's are asked again every 5 s with autosteer off (since 1 Jan 2027). An IMU on I2C is set up only after the steering outputs have been off for a second: it holds the loop up. From then on it is started again only after 3 s of silence, with autosteer off (see IMU). The LSM6DSK320X the same way (its start takes about 35 ms; each read about 0.4 ms).

## Inputs

- **GNSS receiver**: Serial7, 460800, 10 Hz.
  - UM982: GGA + VTG + HPR.
  - F9P / X20P: GGA + VTG (the HPR is not waited for).
  - Dual F9P: GGA + VTG, and the second F9P's RELPOSNED.
- **IMU**: Serial5 (TM171, BNO085 RVC) or I2C (BNO085, LSM6DSK320X).
- **GPS2 port**: Serial2, 460800: the XIAO or the second F9P.
- **Keya**: CAN3.
- **Correction radio**: Serial3 RX, 115200 (XBee on the Micro, radio header on the Standard), passed to the receiver. Or, chosen in Settings, [the wheel's TM171](#without-a-node-a-tm171-on-the-radio-port).
  - The RTCM messages from the radio and from NTRIP (UDP 2233) are counted: good, bad checksum, types.
  - They go to the receiver as fast as its port takes them (46 kB/s), and up to 8 KB wait. Until 1 Jan 2027 the steering waited too: up to 0.09 s with a program that sends 4 KB at once.
  - The tractor's module also shares the radio's on the network for an implement's GPS
    ([Radio corrections for an implement's GPS](#radio-corrections-for-an-implements-gps)).

## Output to the program (UDP 9999)

### Standard set (AgOpenWeb)

Four lines per epoch, one per datagram:

| Line | Content |
|---|---|
| `$GNGGA` | the receiver's GGA (a UM982 GGA with `00` satellites / HDOP `9999.0` gets the last good values, up to 2 s) |
| `$GNVTG` | speed and track (computed from the positions if the VTG is empty) |
| `$GNTHS` | the dual-antenna heading; `V` = none |
| `$INHPR` | the IMU: heading, roll (in the pitch field, HPR convention), pitch; QF 4 = OK, 0 = IMU lost |

- The dual heading goes out as `$GNTHS`, not `$GNHPR`: AgOpenWeb starts a new epoch when a sentence type repeats, so two HPR lines cannot share one.
- AgOpenWeb shows the family `GGA+VTG+HPR+THS`.
- Without two antennas, AgOpenWeb fuses the IMU heading with fix-to-fix itself.

### Classic (AgOpenGPS)

**UM982 or dual F9P: `$PAOGI`**, heading source **"Dual"**.

- The antenna heading when valid (5 epochs in a row).
- Without it, the IMU heading (aligned to the antennas, then corrected by the GPS course when driving straight), or the GPS course.
- Faded back over 1 s.
- No `$PANDA` here: with "Dual", AgOpenGPS ignores its heading.

**F9P / X20P: `$PANDA`**, heading source **"Fix"**.

- The IMU heading once its yaw direction is known (AgOpenGPS fuses it with fix-to-fix).
- `65535` until then, or without an IMU.

### Automatic

AgOpenWeb and AgIO both send a hello (PGN 200) at 1 Hz. They differ in the last byte: AgIO `0x47`, AgOpenWeb the real checksum.

- In automatic mode the module sends the standard set to AgOpenWeb, and classic to AgOpenGPS (and before the first hello).
- The other program needs 3 hellos in a row to take over.
- If a future AgIO computes that checksum, choose AgOpenGPS by hand.

## Implement mode

A spare AiO board on an implement (a trailed seed drill), on the tractor's network, to measure where the implement really
goes while the program steers with the tractor's module. On the Settings tab choose **Module role: Implement**, Save, then
restart the module (the page asks first and shows **Restart now**). renatorgr/AgOpenWeb reads its positions in
**Network IO > Implement GPS** (UDP 9990); the official AgOpenWeb and AgOpenGPS do not read that port.

As an implement's GPS the module:

- sends its positions to **UDP 9990**, one sentence per fix, 10 Hz: `$PANDA` with an F9P / X20P, `$PAOGI` with a
  UM982 or a dual F9P (heading and roll in it);
- sends them to the computer the program runs on (the address its hello comes from, or with no hello its corrections,
  heard in the last 5 s), or to everyone on the subnet (x.x.x.255) while no program is heard. Only the hello of the
  program the module follows counts (a second program's hello does not move them, nor the same program's on a second
  computer while the first is heard, since 1 Jan 2027), and only an address on the module's own subnet;
- keeps sending them with the **Simulator** setting on (that setting holds a tractor's GPS back from the program; an
  implement's positions never go to it);
- sends **nothing** to the program's UDP 9999: no GPS, no hello reply, no scan reply, no PGN 253. The program sees only the
  tractor's module;
- **never steers**, whatever the program asks (no outputs, the STEER LED off);
- still takes the program's subnet (PGN 201);
- reads its own **WORK input** and sends it at the end of each position (*The WORK input* below);
- is at **x.x.x.130**, its page at `http://aio-implement.local/`. The page's title is **Teensy · Implement**, with an
  orange band along the top (*The page's title* in [Web page](#web-page)), and a note at the top of the Status tab says
  where the positions go;
- shows on its page only what an implement's GPS uses. Not shown: the [CAN tab](#can-tab), the **Steering** card on Status, and on Settings the
  **Operating mode** and **Steering** cards and the WAS check (the *Autosteer safety* card is then called **Watchdog**,
  the one setting of it that still works). No warning about the WAS, the ADS1115 or the Simulator setting. What is not
  shown is not sent by a Save there, so it keeps the value it had, and back in the Tractor role it is all as before. Only
  **Restore defaults** puts it back to the defaults too (the question says so first).

**Its Messages say only what it does.** In this role the start-up lines leave out the steering the module does not have:
no *Steering: minimum ...* line, no WAS check line, and the output line reads *one $PAOGI / $PANDA per fix (implement mode:
the operating mode is not used)*. The ports line reads *5120 positions out (to 9990), 2233 NTRIP in, 8888 the program's
hello and subnet in, 9999 machine module in*, and *Ethernet: link up* ends in *positions to UDP 9990*, not in the program's
9999, and a Save on its page is told without the operating mode and the WAS check. **Restore defaults** (or a change
from another page) says nothing of the WAS check, the simulator mode or the steering settings it resets. The module does
not wait 2 s for a Keya's heartbeat at start-up (no motor to choose), so it is ready 2 s sooner; a Keya on its CAN bus is
told once as *heard, not used*, and a fault it reports is not told as *autosteer off*. Lines about the heading name *the
program (UDP 9990)* as the reader, not AgOpenGPS. In both roles, a dual receiver whose GGA has no time (most often no
satellites since it started: no antenna on a bench) says so, where it said that the heading's time does not match the
GGA's and asked to send the line.

The role has its own place in the EEPROM (two records at 240 and 248, written in turn): **Restore defaults** does not
change it, and an empty or damaged place reads as Tractor (a new board is always a tractor's module). A save cut short by
the power keeps the role saved before: the record being written counts only once its last byte is in. The page sends the
role only when it is changed there, so a page left open from before another change does not put the old role back.
The page has no password, as every setting on it (anyone on the tractor's network can open it).

**Corrections.** AgOpenWeb sends the RTK corrections (UDP 2233) to the address its GPS comes from. For the implement's
receiver to get them too, switch on **Network IO > Broadcast corrections** in AgOpenWeb (to the subnet's .255). With a
radio base on the tractor's XBee instead, the tractor's module shares them
([Radio corrections for an implement's GPS](#radio-corrections-for-an-implements-gps)).

**A dual F9P on the implement.** The two antennas across the implement, at the same height, about 3 m apart. Looking
forward, the first F9P's antenna (GPS port, the position) on the **right**, the second F9P's (GPS2 port) on the **left**:
swapped, the heading reads 180° off ([Dual F9P](#dual-f9p-second-f9p-on-the-gps2-port)).

**The WORK input: in work or lifted.** A trailed seed drill does not follow the tractor the same way in work (its wheels
off the ground, the discs holding it sideways) and lifted (rolling on its wheels), so the program needs to know which.
A sensor on the implement tells it, wired to the implement module's own WORK input, AmpSeal **pin 9** (the board's WORK
LED and button are on the same input):

- a 3-wire inductive proximity sensor, **NPN, normally open**, 10 to 30 V (M18, IP67): brown to +12 V through a fuse, blue
  to GND (AmpSeal 23), black to pin 9. A plain switch between pin 9 and GND works too. A **PNP** sensor does not: the input
  is on when it is pulled to ground;
- on the frame, facing the wheel arm, so that it sees metal only with the wheels fully off the ground, in work. Then the
  sensor on means in work, and a broken wire reads as lifted.

The module adds one field at the end of each sentence, after the yaw rate: `W1` closed to ground, `W0` open
(`$PAOGI,...,0,W1*hh`). A program that does not know the field never reads that far. A new level is taken only when the
input has read the same for 30 ms, so a switch's bounce or a spike on the cable never goes out as a change (at the start too: a
position in the first 30 ms has no such field). The note at the top
of the Status tab shows the input and how many times it changed since start-up, with or without an antenna: hold a piece of
metal in front of the sensor on the bench and watch it. The first change also goes to the Messages. What the input means
(closed = in work, or the other way round) is the program's setting, not the module's. In the Tractor role nothing
changes: the work switch goes to the program in PGN 253 and the sentences have no such field.

### Radio corrections for an implement's GPS

With your own RTK base and an XBee radio (no mobile network in the field), the radio is on the **tractor's** module. The
implement's module takes corrections only from the network (UDP 2233), so the tractor's module also puts the radio's on
the network: each whole RTCM message from the radio, as it came, one per datagram, to everyone on the subnet (x.x.x.255),
UDP 2233, from its own port 2233. The implement's module passes them to its receiver as it does AgOpenWeb's NTRIP. No
setting, no fourth radio on the implement. Nothing changes for the tractor's own receiver: it gets everything from the
radio, as before.

- Only **whole messages with a good checksum** (and at least a message number) go on the network: bytes that are not
  RTCM 3 and messages damaged on a weak radio link are not passed on. After a damaged message the module looks again from the next message start it holds, so
  one lost byte costs that message only. A damaged byte that looks like the start of a long message does not hold back
  the good messages behind it: two of them, back to back or with some noise between, go on at once (one alone waits until that length is in, or
  until the radio talks again after 2 s of silence, since it could be bytes inside a real long message, which then goes
  on whole). A message the network stack takes only in
  part is not sent; such messages are counted (*not sent* on the page, a line in the Messages).
- **Not while RTCM messages from the network arrive too** (AgOpenWeb's NTRIP left on): the receivers would get two bases.
  Datagrams to UDP 2233 with no RTCM message in them do not count, nor noise on the radio with no good message; a good
  message behind a damaged start in the same datagram does count.
  The tractor's module then holds the radio's back, its Messages say *Corrections from the radio AND from the network
  (UDP 2233) at once: the receiver gets two bases - switch NTRIP off in AgOpenWeb while the radio base works*, and its
  page shows a warning. Switch **NTRIP active** off in AgOpenWeb (Network IO > NTRIP Settings) while the radio base works;
  5 s after the last NTRIP datagram the radio's are shared again.
- An implement's module shares nothing, even with a radio of its own.
- The module's own datagrams, if the network gives them back, are dropped: never twice to its receiver, never counted
  as NTRIP.
- The implement's module knows the tractor's module by its port 2233 and its address (.126 or .120, a module's, never
  the program's): such corrections never make it send its positions to the tractor's module as if it were the program.

On the page, card **RTCM corrections**:

- the tractor's module: **Shared on the network**: *yes*, the messages and B/s; *no: NTRIP arrives too (two bases)*;
  or *stopped* with the count; *not sent (network)* with its count, in orange only while one was not taken in the last 5 s;
- the implement's module: the first row reads **Radio, via the tractor**, and **From** gives its module's address (with
  AgOpenWeb's NTRIP: *NTRIP (program)* and the program's address, *on the XIAO's WiFi* through the XIAO). Only a whole
  good RTCM message names the sender, the one whose datagram held its start, even when the message comes in two
  datagrams (junk sent to UDP 2233 does not), and only while its messages arrive.

The Messages: *Radio (XBee): corrections shared on the network for an implement's GPS (UDP 2233 to x.x.x.255)* on the
tractor's module, *RTCM corrections arriving from the tractor's module at x.x.x.126 (its radio's, shared on the
network)* on the implement's; *RTCM corrections now coming from ...* when the sender changes while they go on arriving
(once in 5 s at most).

Install this firmware on the implement's module first, then on the tractor's: for the **From** row, its Messages, and so
that the tractor's module never decides where its positions go. An older implement firmware passes the corrections on
as well, and while the program runs its positions still go to the program's computer (the program's hello, once a
second, decides that over corrections); with no program running it would send them to the tractor's module instead
of to everyone, where no program listens either.

The radio link: whatever comes in on the tractor's radio with a good checksum goes to its own receiver, as before,
and now to the implement's too. Anyone with a radio on the same channel could send corrections; the XBee SX radios can
encrypt their link (AES: EE on and the same KY key on every radio, in Digi's XCTU), so they take nothing else. The base itself (an X20P sending RTCM 3 at 1 Hz on its radio port) is set up outside this firmware.

> **Never run the implement's module as Tractor on the tractor's network.** Its positions would go to the program's
> UDP 9999 and the program would get two GPS. Set the role to Implement on the bench, before its cable goes into the
> tractor's network. A firmware from before 27 Nov 2026 does not know the role and runs as Tractor: do not go back to one
> (Firmware tab, previous firmware) while the module is on the implement.

## Setting up

**F9P / X20P (single antenna)**

- UART1 at 460800, GGA + VTG at 10 Hz, high-precision NMEA, RTCM3 in, saved in the receiver.
  - Or from the web page alone: receiver check → **Set to 460800 and save** → **Load the AgOpenGPS settings** (`Single.txt`).
- AgOpenWeb: **"Dual GPS" off**. AgOpenGPS: heading source **"Fix"**.
- The IMU yaw direction is learned in the first turns (about 30°); set it on the page afterwards.
- The IMU heading is aligned to the GPS course once (2.5 s / 5 m straight above 3 km/h).

**UM982 (dual antenna)**

- On its Teensy port at 10 Hz: `GPGGA 0.1`, `GPVTG 0.1`, `GPHPR 0.1`, `SAVECONFIG`.
  - Or receiver check → **Load the AgOpenGPS settings** (two antennas or one).
- AgOpenWeb: **"Dual GPS" on**.
  - With `AutoDualFix` on, above `DualSwitchSpeed` it steers on fix-to-fix corrected by the antennas.
  - Turn it off to steer on the antenna heading.
- Antenna orientation: `CONFIG HEADING OFFSET` in the UM982 **or** `DualHeadingOffset` in AgOpenWeb, not both.
- `MinFixQuality` (default 4, RTK fixed): set 1 or 2 on the bench.
- NTRIP (ReNEP) ports 2101 and 2102 both give RTK fixed.
- **Antenna cables swapped**: the heading is 180° off and driving forward shows as reverse. Swap them back.

## Compile-time settings (top of `zHandlers.ino`)

- Defaults of the page settings: `HPR_ACCEPT_FLOAT`, `EPOCH_WAIT_MS` (60), `TM171_SWAP_ROLL_PITCH`, `TM171_YAW_SIGN`.
- `TM171_JUMP_DEG` 25: a larger yaw step in one epoch is compensated.
- `DUAL_ENTER_EPOCHS` 5, `DUAL_BLEND_EPOCHS` 10, `DUAL_BLEND_MAX_DEG` 5: classic `$PAOGI`, dual heading back.
- `COURSE_*`: the IMU heading and the GPS course (first alignment: `COURSE_SEED_*`).
- `GGA_HOLD_MS` 2000: the UM982's `00` / `9999.0` GGA.
- Elsewhere: `WHEELBASE_M` (main .ino), `DUALF9P_*` (`zDualF9P.ino`), `inputWAS` / `outputWAS`, `PWM_Frequency`, `LOW_HIGH_DEGREES` (`Autosteer.ino`).
- Diagnostics (0 on the tractor): `FUSION_DEBUG`, `RAW_NMEA_DEBUG`, `SEND_TO_USB`.

## Messages

On the USB serial monitor and the Messages tab. Since 2 Jan 2027 a line goes to the USB port only with room for it: a laptop with the monitor open that had gone to sleep held one pass of the steering up for 0.12 s. Messages has every line.

- `[boot]`: one line per fact at start-up: firmware and build, why it started, settings, WAS check off, simulator mode, autosteer, Ethernet, IMU, Keya, watchdog, setup time.
- `[status]`: written **only when something changes** (a new state must last 1 s):
  - Ethernet link and the page's address
  - the program talking and the output mode
  - corrections
  - autosteer off and why, WAS
  - GPS fix, the receiver, its sentences and rates, the receiver check
  - the dual heading (or why there is none, and what the program gets meanwhile)
  - the IMU, the Keya
- `[web]`: what is done from the page (settings, commands, updates, restarts).
- `[xiao]`: the XIAO's hello, silence, first PGN, bad frames, its text lines.

### The Messages in AgOpenWeb's day log

The module keeps its last 60 lines, and a restart clears them. So every line also goes to renatorgr/AgOpenWeb, which writes it in its own log: a whole day is kept there, and a bug report has it.

- Nothing to set. It works with the module as *Tractor* and as *Implement*.
- Each line is one UDP datagram to port **9991** of the computer AgOpenWeb runs on (the address its hello comes from). Nothing goes with no AgOpenWeb, nor to AgOpenGPS.
- When AgOpenWeb comes (back), the lines still kept here go again from the oldest. AgOpenWeb leaves out the ones it has.
- One line every 25 ms at most, so the loop never waits for them.
- Not with the tablet on the XIAO's WiFi: the bridge passes the program's own data only.

The datagram is text, its fields parted by tabs:

| Field | Example |
|---|---|
| Mark and version | `AOWLOG`, `1` |
| The module | `AiO tractor` or `AiO implement` |
| The line's number since the start | `42` |
| Time now and time of the line, ms since the start | `61050`, `61024` |
| The line | `[status] GPS: RTK fixed` |

The program only writes it down: no line changes anything there.

## LEDs

The three two-colour LEDs on the board have two sets of meanings, chosen on the Settings tab ("Board LEDs"):

- **AiO 26** (the default): the AiO 26 firmware's LED guide, [below](#aio-26-meanings).
- **Old (AiO v4)**: what they meant in the AiO v4 firmware this one started from, as this firmware had them until 24 Oct 2026, [below](#old-meanings-aio-v4).

The choice is applied at once, without a restart.

- It has its own place in the EEPROM (address 256), so a firmware that goes back to an older one forgets it: the older one has only the AiO 26 meanings.
- Restore defaults sets it back to AiO 26.
- The old ones show a `[boot]` line in Messages, so a report says which meanings the LEDs had.

### AiO 26 meanings

The AiO 26 firmware's LED guide, as far as red and green allow.

- Both on = orange. The AiO 26 blue pulse is a short dark flick here.
- Orange is hard to tell from red through the diffused light window of an enclosure panel. So the in-between (orange) state is shown as red and green in turn, changing at 2 Hz (`LED_MID_MS` in `zLeds.ino`; 0 gives steady orange).
- The IMU state has no LED: see the IMU card on the page and the message on the program's screen.

| LED | Red | Orange (shown as red and green in turn) | Green | Flick |
|---|---|---|---|---|
| PWR/ETH | no Ethernet link | link, but no program talking (5 s without UDP) | AgOpenWeb or AgOpenGPS talking | |
| GPS | GGA without a fix | fix, not RTK fixed (GPS, DGPS, RTK float) | RTK fixed | corrections arriving (NTRIP or radio): at 1 Hz |
| STEER | fault: no ADS1115 (WAS), WAS voltage out of range or a jump of its angle (until the wheels have followed a test push), Keya heartbeat lost, the wheel IMU's node or its IMU silent when it steers, the tractor's own steering chosen and not heard | ready, autosteer off | autosteer on | steer button or switch used |

- The GPS LED is off when no GGA has arrived for 10 s.
- The Teensy's own LED (pin 13) blinks with every GGA.

### Old meanings (AiO v4)

No steady orange and no flicks. The GPS LED says where the heading comes from, not how good the fix is.

| LED | Off | Red | Blinking red | Green |
|---|---|---|---|---|
| PWR/ETH | | no Ethernet link | | Ethernet link (a program talking or not) |
| GPS | no GGA for 10 s | one antenna, the IMU (TM171) sending | one antenna and no IMU (lost or not fitted): on and off with each GGA | heading from two antennas (UM982, or the dual F9P); with no IMU the red blinks over it (orange and green in turn) |
| STEER | no ADS1115 (WAS): GPS only | autosteer off | | autosteer on |

- A WAS or Keya fault does not show on its own: autosteer is off, so STEER is red, as when it is simply off. The page and the message on the program's screen say why.
- An implement's GPS ([Implement mode](#implement-mode)) never steers: STEER is off, in both sets of meanings.
- The Teensy's own LED (pin 13) blinks with every GGA, as with the AiO 26 meanings.

## Files

| File | |
|---|---|
| `v4.5_AiO_WEB.ino` | setup and loop |
| `zVersion.h` | version number and firmware name |
| `zHandlers.ino` | receiver sentences, epochs, standard / classic output |
| `zReceiver.ino` / `.h` | receiver identification, u-blox and UM982 settings |
| `zRxCheck.ino` / `.h`, `zRxConfig.h` | receiver check; the AgOpenGPS settings of AOGConfigOMatic |
| `zRxPass.ino`, `zRfc2217.h` | the receiver bridge: u-center on a PC talks to the receiver over the network (firmware update) |
| `zDualF9P.ino` | GPS2 port, second F9P |
| `zImu.ino` / `.h`, `TM171.ino`, `BNO08x_AOG.*` | IMU detection and reading |
| `zRollCheck.ino` | the [roll check](#roll-check): the IMU's roll against the antennas' |
| `zStartDir.ino` | the [start direction test](#start-direction-test): forward or reverse at a start, from the IMU's accelerometer |
| `KeyaCANBUS.ino` | Keya motor; hands the wheel IMU's frames on (CAN3) |
| `zKeyaZero.ino` | a [Keya without a WAS](#keya-without-a-was): its wheel zero |
| `zCanMonitor.ino` | the [CAN tab](#can-tab): what is heard on the CAN bus |
| `zTractorCan.ino` / `.h` | [a tractor's own steering](#a-tractors-own-steering) through its CAN bus |
| `zWheelImu.ino` / `.h` | [wheel IMU](#wheel-imu): the wheel angle from a node on the knuckle or a TM171 on the radio port, a test or instead of the WAS |
| `zSafety.ino` / `.h` | WAS check, autosteer off, program's screen messages, watchdog, crash, start reason, the chip's temperature |
| `zNet.h`, `zEthernet.ino` | Ethernet, network stack run from the loop, mDNS (`aio.local`) |
| `zRtcm.h` | RTCM counter |
| `zStatus.ino`, `zStatusLog.h` | messages |
| `zLeds.ino` | the three board LEDs |
| `zSettings.ino` / `.h` | settings (EEPROM) |
| `zWeb.ino`, `zWebPage.h`, `zWebJson.h` | web server and page |
| `zOTA.ino`, `FlashTxx.*` | firmware update |
| `zXiao.ino` / `.h` | XIAO link |
| `zImplement.ino` | [implement mode](#implement-mode): the positions to UDP 9990 |
| `Autosteer.ino`, `AutosteerPID.ino`, `zUdpNtrip.ino`, `zADS1115.*`, `zNMEAParser.h` | from the AgOpenGPS / Gunics firmware, changed (each file says how) |
| `v4.5_AiO_WEB.ino.hex` | compiled firmware (Teensyduino 1.58) |
| `v4.5_XIAO_ESP32/`, `v4.5_XIAO_ESP32_bin/` | the XIAO program, and compiled for the C3 and S3 |
| `COPYING` | GNU GPL v3 |

## XIAO ESP32C3 / ESP32S3

**Wiring**

- **AiO v4.5 Micro:** in the GPS2 socket (U11), through the adapter board or the 3D-printed holder:
  - pin 1 = 3V3
  - pin 2 = Teensy RX2 ← XIAO D6
  - pin 3 = Teensy TX2 → XIAO D7
  - pins 10 / 11 = GND
- **AiO v4.5 Standard:** header P8 (pin 1 = RX2 ← D6, pin 2 = TX2 → D7), 3.3 V and GND from another header.
- Web page: Settings → GPS2 port: automatic (the default): the XIAO is found by its hello.
- The XIAO card shows on Status with its first hello (one every 2 s), and says "no hello" when they stop. It also says when the XIAO runs another program version than this firmware (update it on the XIAO's page, or over USB-C).
- No XIAO card, with a XIAO fitted: Settings → GPS2 port, **A XIAO is fitted and nothing is found?** (20 s after a start). A new XIAO has to be programmed first (`v4.5_XIAO_ESP32C3_USB.bin` / `S3_USB.bin`, see `v4.5_XIAO_ESP32_bin/README.md`): it links to the files, and says which wires to check.
- Powered from the board's 3.3 V: **a USB cable to the XIAO must not carry 5 V** while it is on the board. Program it off the board, or over WiFi from its own page.
- The box is aluminium: use an external antenna on the XIAO's U.FL connector.
- Bench without the board: XIAO on USB-C, and D6 → Teensy pin 7, D7 → pin 8, GND → GND.

**Link**: the official firmware v26 protocol, 460800 baud.

- `XIAO_BAUD` in `zXiao.h` and `LINK_BAUD` in the XIAO program must match. So a XIAO program older than 4.5, at 230400, needs updating too.
- At 460800, AgOpenWeb's 100 Hz steering packets use 6-10 % of the link.

What goes over the link:

- **XIAO → Teensy**: `ESP32-hello` at least every 5 s (present for 10 s after each), AgOpenGPS frames sent on to UDP 9999, and text lines shown as `[xiao] > ...`.
- **Teensy → XIAO**, while it is present: every UDP 8888 packet starting with `80 81`; PGN 141 (the module status, at 1 Hz) and PGN 142 (each log line).
- **XIAO → Teensy**: PGN 143 (the XIAO's state, for its card); PGN 144 (a command: 1 = the module's subnet, which the Teensy saves and restarts with).
- **Both ways**: PGN 145, the module's firmware from the XIAO page.
  - The XIAO sends begin (size, name, "other firmware"), the `.hex` text in numbered pieces of 252 bytes, end, cancel, or "go back to the previous firmware".
  - The Teensy answers each one (ok, or the reason it refused) before the XIAO sends the next piece. So nothing arrives while a flash sector is written with interrupts off.
- **XIAO → Teensy**: PGN 146 (a datagram the program on the XIAO's WiFi sent to UDP 8888: its IP, then the datagram) and PGN 147 (the corrections it sent to UDP 2233).
- **Teensy → XIAO**: PGN 148 (a datagram for that program's UDP 9999) and PGN 149 (the bridge's state, at 1 Hz and at each change). See [WiFi bridge](#wifi-bridge).
- PGN 141-149 never go on the network.

Differences from v26, on the safe side:

- the checksum is checked (bad frames dropped and counted)
- frames only while the XIAO is present
- the Teensy never waits: a packet for the XIAO is dropped if the buffer is full, and counted

The XIAO program (`v4.5_XIAO_ESP32`) has its own WiFi network and page: module status and messages, what the program sends to the module, WiFi settings, update over WiFi. See its README, or try the page in the [simulator](https://renatorgr.github.io/Boards/xiao/).

### WiFi bridge

For a tablet with **no network cable to the module** (no USB-Ethernet adapter).

- The tablet joins the XIAO's own WiFi.
- The XIAO hands the program's datagrams to the Teensy over the link, and sends the Teensy's answers to that tablet only.
- Switched on on the XIAO's page (WiFi tab, off from new). The Teensy has no setting for it.
- How to set it up, and its limits: the XIAO program's README, [WiFi bridge](v4.5_XIAO_ESP32/README.md#wifi-bridge).

**Why not the router's WiFi**: there the module's packets are broadcasts, which a router holds for its beacon.

- Measured on a tractor (22 Nov 2026): 8 at a time every 0.2 s, each 1.5 s late, half of them lost.
- To one address they are not held.

What the Teensy does (`zXiao.ino`, "the WiFi bridge"; `programPacket` and `progSend` in `Autosteer.ino`):

- **A packet from the WiFi (PGN 146)** is taken as a packet on UDP 8888: hello, steering (254), settings (252, 251), machine (239, 229). The program's IP in Messages and on the page is the tablet's on the XIAO's network, with "on the XIAO's WiFi".
- **What goes to the program** (GPS sentences, PGN 253, 250, the hello replies and the texts for its screen) goes to the XIAO (PGN 148), and **not** on the network cable. A tablet on both would get everything twice, from two addresses.
- **The cable comes first**: a program packet on the network cable in the last 3 s keeps the module the cable's. Packets from the WiFi are then not taken (counted, and said in Messages once per 30 s).
- **The module is free again** after 3 s with nothing from the WiFi, or when the XIAO is gone. GPS then goes out on the network cable as before.
- **Corrections (PGN 147)** are written to the receiver as those from UDP 2233, only while the program on the WiFi has the module.
- **Subnet (PGN 201) and scan (PGN 202)** are not done from the WiFi: the subnet is for the network cable, and a change would restart the module under the tablet. Messages says so.
- **A link that stops**: no steering data, so the steering watchdog turns the outputs off, as with a pulled cable.
- **A press of the program's AutoSteer button is kept** until the steering loop (40 or 100 Hz, [Steering loop](#steering-loop)) has read it (since 30 Nov 2026). The program waits 30 ms after a press for that, but WiFi can deliver the press and the next packet together. Before, the second one hid the press.
- **The Teensy's own frames** (status, log lines) wait for a nearly empty transmit buffer while the program is on the WiFi. So a GPS sentence never waits behind more than one of them.

**This page through the XIAO**: a phone or tablet on the XIAO's own WiFi opens this page at the XIAO's address, port 8080 (http://192.168.5.1:8080/ with the bridge on).

- The XIAO passes the browser's request over the link (PGN 150).
- The Teensy serves it as one more connection, one request at a time like the cable's.
- Its answer goes back (PGN 151) as the link has room for the Teensy's own frames, never more than the XIAO says it can hold.
- A firmware update and going back to the previous firmware are refused that way (the XIAO page's Firmware tab does both).
- Details: the XIAO program's README, [The module's page through the XIAO](v4.5_XIAO_ESP32/README.md#the-modules-page-through-the-xiao).

**Section modules on the XIAO's WiFi** (a sprayer or seed drill module on a tractor with no router):

- The XIAO passes their own packets to the Teensy too (PGN 152: the module's address and its packet).
- So the **Machine tab** shows them as one on the network cable, with "on the XIAO's WiFi" in Messages, also before the program is open.
- Only the hello reply and PGN 237, 160, 161; nothing of it goes on.
- Needs this firmware of 22 Nov 2026 evening and a XIAO `.bin` of the same day (bridge version 3).

The XIAO card (Status) has a **WiFi bridge** row: off, on with no program, standing by (a program is on the cable), or the program on the XIAO's WiFi with the datagrams in / out and those lost at the link.

## Credits and licence

This firmware is built on other people's work:

| Part | From |
|---|---|
| Structure of the main file, steering (`Autosteer.ino`, `AutosteerPID.ino`), Ethernet, NTRIP | the AgOpenGPS AiO v4 Teensy firmware (AgOpenGPS project) |
| The soft start, the Keya heartbeat timeout (0.5 s), the current kickout delay, the steering speeds as settings, the Keya's current as the kickout sensor on the 0-255 scale (ideas, rewritten for this board) | the AgOpenGPS AiO 26 firmware (`AgOpenGPS-Official/Firmware_Teensy_AiO_26`, GPL v3) |
| Keya CAN (`KeyaCANBUS.ino`), dual F9P RELPOSNED (heading + 90°, roll, the flags), wheel angle from the GPS heading for the Keya without a WAS, the cut beyond ±50° or above 25 km/h, no steering below 0.2 km/h, the WAS map | the AgOpenGPS AiO v4 Teensy firmware `AIO_v4_Firmware_Keya_CANBUS_HPR_Dual_27.04.2025` (AgOpenGPS project, GPL v3) |
| UM982 dual heading from HPR, the first `zHandlers.ino` | chriskinal, AOG_Teensy_UM982 (github.com/chriskinal/AOG_Teensy_UM982), Copyright 2024 chriskinal, GPL v3 |
| TM171, Danfoss and IBT2 output, the version of the AgOpenGPS files used here | Balázs Gunics, fork of the AgOpenGPS boards (github.com/gunicsba/agopengps_boards, firmware V4.1) |
| Reading the TM171 (origin) | Paulius a.k.a. babtai |
| A tractor's own steering: each brand's messages, the set curve and its steps, a Fendt's angle map (`zTractorCan.ino`), and the identifiers by which the CAN tab names a tractor | the AgOpenGPS CANBUS firmware `AIO_v4_CANBUS_Firmware` (github.com/AgOpenGPS-Official/Boards, GPL v3) by Brian Tischler, MechanicTony (CommonRail), Ryan and others; the Claas Xerion, the Massey Ferguson 5S and the cab buses' buttons: Balázs Gunics (github.com/gunicsba/AOG_CAN_Teensy4.1 and CAN-Autosteer-Activation) |
| BNO085 reading, RVC on Serial5 and I2C, with their roll / pitch / heading conventions | the AgOpenGPS AiO v4 Teensy firmware (`AIO_v4_Firmware_Keya_CANBUS_HPR_Dual_27.04.2025`, its `BNO_RVC.cpp` from the Adafruit BNO08x RVC library) |
| LSM6DSK320X registers, set-up steps and half-precision quaternion (written anew in `zImu.ino`) | ST's `lsm6dsk320x-pid` driver (github.com/STMicroelectronics/lsm6dsk320x-pid, Copyright 2019 / 2025 STMicroelectronics, BSD 3-Clause) |
| The wheel angle from an IMU on the steered wheel (`zWheelImu.ino`): the method, the wheel's yaw less the tractor's (ideas only, no code: neither project has a licence) | MarekJarczewwski's dual-IMU WAS for AgOpenGPS, and its port in NikName227's AOG_v4_Firmware_WebConfig (github.com/NikName227/AOG_v4_Firmware_WebConfig), whose CAN frame 0x300 the wheel IMU node sends |
| The TM171's frames and commands | SYD Dynamics, TransducerM user guide (EasyProtocol) |
| The WAS map's sum (`wasMapTo` in `Autosteer.ino`) | MultiMap by Rob Tillaart (github.com/RobTillaart/MultiMap, Copyright (c) 2011-2026 Rob Tillaart, MIT), by way of the AgOpenGPS AiO firmware |
| BNO080 / BNO085 I2C library (`BNO08x_AOG.*`) | Nathan Seidle, SparkFun Electronics (github.com/sparkfun/SparkFun_BNO080_Arduino_Library, MIT License), in the AgOpenGPS version |
| u-blox messages and configuration keys, UBX-NAV-RELPOSNED | the u-blox ZED-F9P / ZED-X20P interface descriptions (key IDs checked against the list of SparkFun's u-blox GNSS library v3, the X20P's also against u-blox's own list, github.com/u-blox/u-blox-X20-interface-description-json) |
| UM982 commands (`VERSIONA`, `CONFIG`, `MASK`, `UNMASK`, `UNILOGLIST`, `MODE`, `UNLOG`, `SAVECONFIG`, the log commands) | the Unicore N4 high precision commands and logs reference |
| NMEA parser (`zNMEAParser.h`) | Glinnes Hulden (CC0) |
| ADS1115 (`zADS1115.*`) | ADS1115-Lite by Terry Myers (github.com/terryjmyers/ADS1115-Lite), from the Adafruit library |
| Flash routines for the update (`FlashTxx.*`) | FlasherX by Joe Pasquariello (github.com/joepasquariello/FlasherX), from Niels A. Moseley and Frank Boesing (public domain) |
| Protocol of the XIAO link | the ESP32 bridge of the official AgOpenGPS Teensy firmware v26 "AiO New Dawn" (AgOpenGPS-Official) |
| Format of the messages on the program's screen (PGN 221) | AgOpenGPS (`UDPComm`, case 221), read the same way by AgOpenWeb |
| Crash record and reset reason used at start-up | the Teensy core (`CrashReport`, PJRC) |
| CAN library (used as it is) | FlexCAN_T4 (github.com/tonton81/FlexCAN_T4, Copyright (c) 2019 Antonio Brewer, MIT), as it comes with Teensyduino |
| Ethernet library and network stack (used as they are, run from the loop) | NativeEthernet (github.com/vjmuzik/NativeEthernet, Copyright (c) 2020 Tino Hernandez, MIT) and FNET (github.com/vjmuzik/FNET, Copyright 2008-2018 Andrey Butok, Apache 2.0), as they come with Teensyduino |
| What the program runs on: the Teensy core and its libraries | PJRC, Paul Stoffregen (Teensyduino) |
| Pin comparison of the AiO v4.5 Micro and Standard | the AgOpenGPS board design files (EasyEDA, 2024-02-05) |
| The AgOpenGPS receiver settings (`zRxConfig.h`) and how they are sent: the F9P files `Single.txt`, `DualPosition.txt`, `DualRelPos.txt` (firmware HPG 1.13), the UM982 commands `ConfigUM982D.txt`, `ConfigUM982S.txt` | AOGConfigOMatic by lansalot (github.com/lansalot/AOGConfigOMatic, GPL v3); the F9P configuration by Jaap van den Handel. `X20P.txt` (HPG 2.11) was read from Renato's X20P with this firmware |

The rest was written in 2026 by Claude (Anthropic) for renatorgr:

- the web page, settings, messages, update from the page
- the XIAO link and the XIAO program
- the standard / classic / automatic output, the rewritten `zHandlers.ino`
- the autosteer safety, watchdog and crash hook (`zSafety.ino`)
- the network stack run from the loop (`zNet.h`), the RTCM counter (`zRtcm.h`)
- the receiver identification and settings (`zReceiver.ino`), the receiver check (`zRxCheck.ino`)
- the IMU detection (`zImu.ino`)
- the GPS2 port setting, the second F9P (`zDualF9P.ino`)
- the Keya and steering changes around the AiO firmware's code

Every file says at the top where it comes from and what was changed.

**Licence:** GNU General Public License v3 or later (file `COPYING`), like chriskinal's AOG_Teensy_UM982 and the AgOpenGPS firmware it comes from.

- It comes WITHOUT ANY WARRANTY: check it on the bench before trusting it to steer a tractor.
- The files from other authors keep their own notes too (CC0, public domain, Adafruit, MIT for the BNO080 library).
