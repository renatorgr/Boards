# Teensy AiO harness

Runs the real **Teensy firmware** (`Firmware/v4.5_AiO_WEB`) on a PC, with no board, on a pretend tractor:

- a WAS, a GPS receiver, an IMU, a valve or a Keya motor, the steer switch;
- and AgOpenWeb on the network following a line.

Seven kinds of user play against it:

- one who sets everything up right;
- one who never sets the module up;
- one who types wrong settings;
- one who wires things wrong;
- one who fits a wheel IMU instead of the WAS, carelessly;
- the failures of a day in the field: a plug that comes out, the firmware hanging, a power dip, a bad network, a firmware update at the wrong time;
- and one who makes mistakes drawn at random while things break at random.

For each, it checks what the steering outputs really do and whether the module tells the user about the mistake.

Each scenario runs on the kits it concerns, out of four ([The kits](#the-kits)):

- UM982 + TM171 with a Cytron and a lock valve;
- F9P + BNO085 with an IBT2;
- UM982 with a Keya motor;
- F9P + TM171 with a Danfoss valve.

The careful user's wheel IMU has set-ups of its own: every right combination of parts ([below](#the-wheel-imu-as-the-was)).

A full run takes two to three minutes.

This is not a compile for the Teensy: the firmware is built for the PC, with a pretend Teensy core. The Teensy build itself stays the "Teensy firmware" check and Renato's Arduino IDE.

## Changelog

One row per day, in short; the details are in the sections of this file (the links). Older changes are in the git history.

| Date | What changed |
|---|---|
| 2 Jan 2027 | [The crash hook](#the-crash-hook) on a pretend Cortex-M7, [the last copy of an update](#the-last-copy-of-an-update) on a pretend flash. 23 scenarios ([The users](#the-users)): the receiver's set-up, a wheel IMU in steps, damaged Keya frames. |
| 1 Jan 2027 | A seventh user: [mistakes and failures drawn at random](#mistakes-and-failures-drawn-at-random), some with a wheel IMU or a tractor steered by CAN. 29 scenarios ([The users](#the-users)): `was-converter-late*`, `wheel-imu-was-*yaw*`, `tm171-*`, `bno085-i2c-*`, `imu-*`, the receiver. |
| 31 Dec 2026 | 11 scenarios ([The users](#the-users)): backing up far or out of the shed (`*-backs-*`), `wimu-tractor-imu-froze`, `keya-no-was-short-blip`, `startdir-raw-off-not-taken`, `*-switch`, `switch-on-turning-the-wheel`, `gps-tool-while-steering`. |
| 28 Dec 2026 | The wheel's TM171 wired straight to the radio port (Serial3): a fourth choice of [the wheel IMU's set-ups](#the-wheel-imu-as-the-was), 3456 of them now, and 8 scenarios. A Keya set soft near the set point: 4 (`*keya-soft*`). |
| 25 Dec 2026 | Two scenarios: the module's Messages reach AgOpenWeb's day log (UDP 9991), as Tractor and as Implement, once each, and again when AgOpenWeb comes back. Rates written in Hz. |
| 23 Dec 2026 | [The start direction test](#the-start-direction-test): the TM171 and the LSM6DSK320X feel the tractor's starts (accelerometer, gyro), the TM171 answers its settings and sends raw data. 12 scenarios. |
| 22 Dec 2026 | [The wheel IMU as the WAS](#the-wheel-imu-as-the-was): every right set-up (`--all-setups`), 16 mistakes, its failures. [A tractor's own steering](#a-tractor-steered-through-its-own-can-bus). `careful-can-record`. 3 "not told" left (were 19). The tractor can reverse. 169 scenarios. |
| 21 Dec 2026 | The roll check (`careful-roll-check`, `roll-check-box-tipped`, ...). A Keya with no WAS: `careful-keya-no-was-zero`, `keya-no-was-power-blip`, `keya-no-was-invert-was`; the CAN tab: `careful-can-monitor` ([The users](#the-users), [The bench](#the-bench)). 103 scenarios. |
| 19 Dec 2026 | `wheel-imu-other-imu`: the wheel IMU node restarts with the board's chip instead of its TM171; the page says which and all is learned again ([The users](#the-users)). 96 scenarios, about 1875 checks. |
| 18 Dec 2026 | The wheel IMU node on the CAN bus (6 scenarios, `careful-wheel-imu` and `wheel-imu-*`) and the LSM6DSK320X board on I2C (4, `*lsm6dsk320x*`) ([The bench](#the-bench), [The users](#the-users)). 95 scenarios, about 1870 checks. |
| 13 Dec 2026 | `careful-receiver-bridge`, `careful-receiver-bridge-gps2`: u-center's bytes to the receiver over TCP; RFC 2217 against pyserial; the training pause; an enabled Keya at speed 0 steers ([The bench](#the-bench), [The users](#the-users)). 85 scenarios, about 1696 checks. |
| 12 Dec 2026 | `careful-radio-shared`, `careful-radio-to-implement`: the radio's corrections shared on the network for the seed drill's GPS; a pretend XBee radio ([The bench](#the-bench), [The users](#the-users)). 83 scenarios, about 1550 checks. |
| 8 Dec 2026 | `careful-led-mode`: the board LEDs' AiO 26 and old meanings, read on their pins, kept through a restart, back with Restore defaults ([The users](#the-users)). |
| 7 Dec 2026 | `update-and-back` also checks that the program's packets do not pile up at the module while the file comes in: on the real boards they stopped updates with AgOpenWeb open ([The users](#the-users)). |
| 5 Dec 2026 | Sourcery on old PRs: `was-unplugged-spike`, `keya-no-was-powered-late`, `imu-still-parked`, `closed-while-driving`, `encoder-kickout`, `eeprom-counts-zero`, `teensy-mac-fuses`, `careful-first-seconds` ([The users](#the-users)). 80 scenarios, about 1450 checks. |
| 2 Dec 2026 | `careful-implement-gps`: Restore defaults and a Keya's fault on an implement's GPS, no steering lines in its Messages; `careful-side-min-soft-start` ([The users](#the-users)). 72 scenarios, about 1300 checks. |
| 30 Nov 2026 | `careful-side-balance`, `careful-side-min-to-move`: left / right balance. `wifi-bridge-engage-glued` (lost presses; fixed). `careful-implement-gps`: the WORK input, Messages with no steering lines ([The users](#the-users)). 71 scenarios, about 1300 checks. |
| 27 Nov 2026 | Implement mode: `careful-implement-gps` (never steers, nothing to UDP 9999, its sentences to UDP 9990), `implement-on-tractor-module`, `power-cut-role-save` ([The users](#the-users)). 67 scenarios, about 1162 checks. |
| 26 Nov 2026 | `was-unplugged-reengage`: after a WAS jump, the next engage starts with a short test push (paused below the minimum speed), off again with the plug out, steering on once it is back ([The users](#the-users)). 64 scenarios, about 1072 checks. |
| 22 Nov 2026 | The five firmware bugs fixed, `known-bugs.txt` empty ([What it found](#what-it-found)). A pretend XIAO and a tablet on its WiFi: 9 scenarios for the WiFi bridge, this page through it, the Machine tab ([The users](#the-users)). Now 63 scenarios, 133 runs, about 1005 checks. |
| 21 Nov 2026 | First version: 53 scenarios for five users on four kits (115 runs, about 740 checks), a report, and the "Teensy harness" check on GitHub ([How it works](#how-it-works), [The users](#the-users), [What it found](#what-it-found)). |

## Running it

On Linux (or in a cloud session) with a 32-bit capable compiler: the Teensy is a 32-bit chip, and `int`, `long` and pointers must be 32 bits here too.

```sh
sudo apt install g++-multilib                  # once
Tests/Teensy_AiO/run.sh                        # build everything and run every scenario
Tests/Teensy_AiO/run.sh --only was --kit um982-keya    # some of them
Tests/Teensy_AiO/run.sh --list                 # what there is
SANITIZE=0 Tests/Teensy_AiO/run.sh --all-setups    # the wheel IMU on all 3456 right set-ups (about 9 minutes)
```

What you get:

- One line per scenario and kit: `ok`, `told?` when a mistake goes unsaid, `BUG`, `CRASH`.
- The report in `build/report.md`.
- The exit code is 1 when a check that must hold fails (and is not in `known-bugs.txt`) or a scenario crashes.
- `SANITIZE=0` builds without the memory checks (faster, finds less).
- `TEENSY_DUMP_LOG=<folder>` keeps each run's USB log (what the web page's Messages show).

On GitHub the **Teensy harness** check runs it on every pull request that changes the firmware or the harness. It puts the report in the run's summary and as a download.

## How it works

**`tools/prep.py`** joins the `.ino` files into one C++ file, as the Arduino IDE does (the main `.ino` first, the others by name, a prototype of every function). It changes in the copy only what a PC cannot run:

- the inline assembly of the two interrupt entries (`zSafety.ino`);
- the fixed RAM2 addresses of the crash record;
- the flash base address (an uploaded `.hex` keeps its real addresses, moved into the pretend flash).

**`fake/`** is a pretend Teensy 4.1 + Teensyduino core with only what the firmware uses:

- pins and PWM, the serial ports at their baud rate, I2C (the ADS1115), CAN3;
- the EEPROM, the 8 MB flash;
- NativeEthernet / FNET (UDP and the web server's TCP);
- the hardware watchdog with its warning interrupt, the reset reasons and the crash record.

**`run.sh`** builds the firmware as a library (`aio.so`) and the bench as a program.

- A restart (the watchdog, a crash, the page's restart, PGN 201, a firmware update) loads the library again. So the RAM starts fresh while the EEPROM and the flash keep what was saved, as on a board.
- The repository's `.hex` is in the pretend flash at power-on, so a firmware update keeps a real previous firmware and can go back to it.

**`harness/bench.*`** is the test bench, in steps of 1 ms of pretend time (below). Each `loop()` pass costs 0.2 ms.

**Rules watched every millisecond** in every scenario:

- the outputs are on only while AgOpenWeb asks (within its 2.5 s watchdog);
- off within the time a fault allows;
- the module never pushes the wheels away from the asked angle;
- no watchdog restart unless the scenario hangs the firmware;
- the web page's status is valid JSON.

Each scenario runs in its own process: a crash, or a memory error the sanitizer catches in the firmware, is a finding for that scenario and the others still run.

### The bench

**The tractor.**

- Wheels that turn at up to 30 deg/s for the valve or the motor, a dead band, a lock valve, a hand on the wheel.
- It drives at the set speed along a straight AB line, starting up to 0.5 m beside it.

**The WAS.**

- 2.5 V in the middle, 0.045 V per degree, read by the pretend ADS1115 at its sample rate.
- Faults: mounted backwards, unplugged (the input floats at 3.9 V), the signal wire on ground, a 3-wire sensor with nothing on WAS_L.

**The receiver.**

- A UM982 (GGA, VTG, HPR at 10 Hz) or an F9P (GGA, VTG), bytes at the baud rate it is set to.
- The HPR's second field is the tractor's roll (antennas side by side), or a steady 0.3 deg pitch (antennas one behind the other).
- The wrong baud gives garbage; the receiver follows a baud change the module sends it.

**The IMU.** A TM171 (Serial5) or a BNO085 in RVC mode; it can freeze, or tip with the AiO box (its roll a set amount off the tractor's). In the scenarios that fit one, an ST LSM6DSK320X
on I2C (0x6A, the `AiO_Micro45_IMU` board): WHO_AM_I, the bank switch, the software reset, the rates and the fusion with its
quaternion in half-precision floats, from the tractor's roll and heading; it can lose its contact or its settings.
Both have an accelerometer and a gyro (`World::imuPhysics`): what they feel as the tractor speeds up, slows down and turns, on a
slope (`tractor.pitchDeg`), its nose lifting as it pulls away (`squatDegPerMps2`), the engine's shake; the box can be turned round
or the accelerometer read with the other sign. The TM171 answers its settings when its RX is wired (`imu.answers`): it keeps a
write in its RAM, and in its flash only when asked (bit 18), takes its flash settings back at a power-up, and sends its raw data
(object 41) while switch bit 6 is on; the LSM6DSK320X's output registers.

**The Keya.** Its heartbeat every 20 ms on CAN, the enable / speed commands, its own 0.5 s stop when the commands stop (assumed), faults. Its position counts from where it got its power: after its power was off it starts again from 0. Enabled, it counts as steering even at speed 0 (the tractor on its line), as an IBT2 with its enable on.

**The wheel IMU node** (only in the scenarios that fit one; `Firmware/WheelImu_Node`): on the CAN bus beside the Keya,
its yaw every 10 ms (id 0x300: the tractor's heading plus the wheel angle plus 7.5 deg of crooked mounting, with a
little noise), its health at 1 Hz (0x301). It sends a TM171's yaw (byte 7 = 0) or the board's chip's (1). It can lose
its cable, its IMU can go silent, it can be fitted upside down (its yaw the other way), on its side, on the frame, or come loose, and drift. The tractor is given the module's default wheelbase (3.20 m: the bench's
AgOpenWeb sends no PGN 247), so the GPS angle the firmware learns from is the tractor's own.

**A logger on the tablet.** What the module sends to UDP 9990 (implement mode), with the address it went to.

**AgOpenWeb.**

- A hello at 1 Hz, PGN 254 at 10 Hz with the angle from a pure-pursuit guidance to the line.
- Its steer settings (252, 251) and on request 201, 202.
- What the module sends reaches it only when the network lets it through (the same subnet, or to everyone).
- It reads the NMEA and checks each checksum, and keeps the PGN 221 texts (its screen).
- With packets at 100 Hz it holds the unchanged ones back for 30 ms after its AutoSteer button changed, as AgOpenWeb does (the firmware reads the change every 25 ms).

**The XBee radio** on Serial3, at 115200 baud (only in the scenarios that use one): a base's corrections, RTCM 3 messages
the scenario builds with their checksum. What the module puts on the cable for UDP 2233 is kept, as a seed drill's module
on the same network would hear it.

**A PC on the tractor network** (the receiver bridge): it connects to the module's TCP ports other than 80 (2217,
2218), only while the firmware listens there; its bytes and the module's both ways, the address it comes from.

**RFC 2217 against a real client** (`interop/`): the firmware's `zRfc2217.h` as a server on a real socket, with an echo
for the receiver, and pyserial's `rfc2217://` client (the one its docs and the COM port programs follow): opening at
460800, every byte value both ways (0xFF too), speed changes in the middle of the data, the modem lines, a purge.
`interop/run.sh` (needs pyserial; the GitHub check installs `python3-serial`).

**The XIAO** on the GPS2 port (only in the scenarios that fit one).

- Its hello every 2 s and its WiFi bridge, with a second AgOpenWeb on **a tablet on the XIAO's own WiFi** (192.168.4.2, no network cable).
- The pretend XIAO keeps the real program's rules: nothing to a module that does not send PGN 149, only the hello while the cable's program has the module.
- It can be told to keep none, so the module's own rules are tested.

**Power and restarts.**

- Power off / on.
- A hang (the loop stops: the watchdog warning, then the reset).
- A crash (the crash hook, then the core's handler until the watchdog).
- The 49.7-day `millis()` wrap.

## The kits

| Kit | Receiver | IMU | Steering | Steer switch |
|---|---|---|---|---|
| `um982-cytron` | UM982 dual | TM171 | Cytron + lock valve | button |
| `f9p-ibt2` | F9P | BNO085 RVC | IBT2 | none |
| `um982-keya` | UM982 dual | none | Keya on CAN | switch |
| `f9p-danfoss` | F9P | TM171 | Danfoss valve | none |

## The users

**Careful user**

- `careful-day`: engage, follow the line 40 s within 10 cm, disengage.
- `careful-silent-program`: the tablet freezes.
- `careful-restart-page`.
- `careful-pages`: every page while steering.
- `careful-wifi-bridge`: no network cable; the tablet on the XIAO's WiFi steers 40 s through the XIAO, GPS at 10 Hz, corrections to the receiver (the page names their sender, on the XIAO's WiFi).
- `careful-wifi-bridge-cable-first`: a second tablet on the WiFi while the cable's steers.
  - It is not answered, even through a XIAO that keeps no rules.
  - It gets the module 3 s after the cable's goes silent.
- `careful-page-through-xiao`: the page through the XIAO while the tablet steers.
- `careful-machine-on-xiao-wifi`: a sprayer on the XIAO's WiFi in the Machine tab, PGN 152.
- `careful-implement-gps`: a spare module set as the seed drill's GPS (Module role: Implement) and restarted.
  - AgOpenWeb asks it to steer: it never does, and sends nothing to UDP 9999 (no GPS, no hello reply, no scan reply).
  - Its sentences go to UDP 9990 at 10 Hz, to the tablet; to x.x.x.255 while the tablet is off. IP .130, `aio-implement`.
  - Its Messages since that restart say nothing about steering, a Keya search or sending to the program: the ports line and the link line name UDP 9990, and a Keya on its CAN bus is "heard, not used".
  - That Keya reports a fault: nothing about it, no "autosteer off". Restore defaults after another client changed the steering settings: nothing about the WAS check, the simulator mode or the steering.
  - Its WORK input (the bench's work switch, pin 34) goes at the end of each sentence, `W0` open and `W1` closed to ground, and the page counts its changes.
  - The input flickering for 0.4 s as it closes (a sensor at the edge of the wheel arm, a switch's bounce) goes out as one change, when it has been steady for 30 ms: never `W1`, `W0`, `W1`.
  - Restore defaults keeps the role; back to Tractor, it steers again, and its classic sentence has no WORK field.
- `implement-two-computers`: AgOpenWeb open on a PC too: the implement's positions and Messages stay with the tablet, and go to the PC once the tablet is off; a computer of another network heard first does not keep the tablet out.
- `careful-side-balance`: a single-rod cylinder, the wheels turning 1.5 times faster to the right (`rightRateScale`), with the motor wired either way.
  - Before: 8 deg steps right are 1.35 times quicker or more than left.
  - AgOpenWeb sends the balance its steer wizard found (PGN 251 byte 10, 33): the two sides within 12 % of each other.
  - The Messages say it once and the page shows it; 90 and -80 are held at 50 and -50 ("limited to 50"); 0 again is "both sides the same".
- `careful-side-min-to-move`: a valve that needs more PWM to start to the left (PGN 251 byte 11, -10), the wheels held still.
  - Half a degree off, both sides get the same PWM without it; with it the left gets 10 more and the right the same.
  - Far off, the PWM is never above the Max Limit.
- `careful-side-min-soft-start`: the same valve with a 1 s soft start: the output rises from the left side's own Min To Move
  (2 Dec 2026, a Sourcery review: it rose from the setting's, 25 where the left side needs 35).
- `careful-led-mode`: Settings, Board LEDs (the firmware README's "LEDs"); the LED pins looked at every 10 ms.
  - A new module has the AiO 26 meanings: PWR/ETH green with AgOpenWeb talking, GPS green with RTK fixed, STEER red and green in turn (orange) while ready.
  - The old ones, chosen on the page, apply at once: STEER steady red when off and green when steering, GPS green with two antennas or red with the IMU's heading, blinking red with neither, PWR/ETH green with AgOpenWeb closed.
  - Kept in their own record at EEPROM 256 through a restart (a `[boot]` line says so); `ledMode=2` refused; Restore defaults puts the AiO 26 ones back.
- `careful-radio-shared`: a radio base on the tractor's XBee, a burst of messages at 1 Hz (1005, MSM4 of four
  constellations, 1230), with bytes that are not RTCM, one message damaged on the radio and a false start with a long
  length behind it.
  - Every whole message also goes on the network, once and as it came, one datagram each, to x.x.x.255:2233 from port
    2233; the damaged one does not; its own receiver still gets everything; the page counts them, the Messages say so.
  - Its own datagrams given back by the network: dropped, not counted as NTRIP, no "two bases". Datagrams to 2233 with
    no RTCM in them: the sharing goes on.
  - AgOpenWeb's NTRIP on as well: nothing shared, the page says "held", the Messages say switch NTRIP off; shared again
    5 s after NTRIP stops.
  - A good long message holding bytes that look like a whole good short message goes on whole, not those bytes; frames
    with no message number are not shared; one good message behind a false start is not lost when the radio goes silent;
    two good ones behind a false start, with a few bytes of noise between them, go on at once; noise on the radio (no
    good message) with NTRIP on is no second base; NTRIP whose first datagram starts with a false start still holds the
    sharing.
- `careful-radio-to-implement`: the seed drill's module (implement) gets those datagrams from the tractor's module
  (.126, port 2233): they reach its receiver, the page and Messages say they come from the tractor's module, its positions
  still go to everyone with no program heard (never to .126), junk sent to 2233 by someone else does not take the
  sender's name, the program's NTRIP (each message in two datagrams) taking over with no gap is said in the Messages, no sender is named 5 s after the
  last message, and a radio on its own module is not shared.
- `careful-receiver-bridge`: the receiver bridge (the firmware README's "Receiver firmware update over the network").
  - Refused while steering (at a crawl, so not for moving), while moving, during a TM171 gyro calibration (kits
    with a TM171), and without the port; parked with autosteer off it starts and listens on 2217 and 2218.
  - Meanwhile: the outputs stay off even when AgOpenWeb asks, nothing goes to the receiver with no PC, no GPS to the
    program, the GPS tab's buttons, settings, a Teensy update, a second Start and a speed change without the speed
    are refused.
  - Plain TCP (2218): 1024 bytes of every value reach the receiver as they are, its bytes (0xFF too) reach the PC, a
    second PC is turned away, the page shows the PC and the bytes.
  - The Messages name each UBX message both ways (a bad checksum said; a CFG-OTP poll and its NAK); 2 s quiet starts
    a new exchange and counts the one before; 16 lines at most for each, the rest counted when the PC goes; a purge said.
  - `ubxfwupdate` on its own: its speed request to the web page (`/goform/setPortConfig?portNum=17&baudRate=9600`)
    moves the UART (GET, or POST with a form body); refused for portNum 16 (2217) or none, an odd speed, another
    device than the bridge's PC, or with the bridge off; two speeds asked while the first still waits for 600 of the
    PC's bytes come in order (9600 > 460800 > 38400), each byte at the speed of its time (a receiver that listens at
    9600 for 600 bytes, then at 460800, hears all 700), without holding the loop; the queued speed asked again is
    taken, a third one meanwhile is refused.
  - RFC 2217 (2217): a PC that closes and connects again at once is taken; the module offers the COM port option;
    bytes before a speed change leave at the old speed, all of them and unchanged, then the UART goes to 9600 and the
    PC gets the answer; the wait does not hold the loop; a training sequence (0x55 0x55) and the poll behind it in one
    packet, or split between two packets, still reach the receiver with 2 ms of silence between them; the Messages show
    the bytes both ways after the speed change, and their count when the PC changes the speed again; 0xFF doubled one
    way, undoubled the other; back to 460800;
    300 baud refused (the answer gives 460800); a PC that sends 40 questions and reads nothing for a while gets all 40
    answers once it reads; a transmit purge drops the bytes before it, not those after; a PC that goes in the middle
    of a speed change: the UART still follows.
  - Stop restarts the Teensy: no bridge, the ports closed, the GPS to the program and autosteer as before.
- `careful-receiver-bridge-gps2`: not in the first seconds after start-up, then on the GPS2 port at 38400 (the bytes go there), the page's speed changed while it is
  on (the PC's 900 bytes sent before it still leave at 38400), an odd speed refused, and a PC that says nothing for 15 min: the Teensy restarts by itself.
- `careful-wheel-imu`: a wheel IMU node on the CAN bus (test only). The driver drives a U-turn, a straight pass, gentle
  curves of 8 deg both ways and a U-turn back: it learns which way the node turns, its zero, each side's scale; ready
  after the U-turn and 20 s straight; within 0.5 deg straight and 1 deg in the curves; the page's CSV (`/api/wimu`, in
  pieces) within 1 deg of the WAS on every steady row (0.15 deg found). Then AgOpenWeb steers on its line as before,
  and with the wheel IMU made wrong (its gyro drifting) the wheels still go where AgOpenWeb asks: the WAS steers.
  Without a tractor IMU (the Keya kit) it waits for one and gives no angle.
- `careful-wheel-imu-as-was`: [the wheel IMU as the WAS](#the-wheel-imu-as-the-was) on the four kits: blocked at first, a U-turn and a straight stretch, onto the line,
  curves of 8 and 25 deg, a sharp turn on soft ground, the choice kept through a restart, a damaged record read as the WAS.
- `careful-lsm6dsk320x`: the LSM6DSK320X board in the BNO085 slot: found on I2C 0x6A, reset once, accelerometer, gyro and
  fusion on with SFLP_ODR's other bits kept, left on the main bank; the page says LSM6DSK320X, its roll is the tractor's
  within 0.15 deg, no restarts; it steers with it.
- `careful-roll-check`: driving straight over side slopes (roll +-3 deg over 40 s), the roll check learns which way the IMU counts and the normal
  difference, saves it (EEPROM 264), checks at once after a restart; Learn again on the page wipes it, and it is still learning after the next restart.
- `careful-roll-check-lengthwise`: the two antennas one behind the other and the AiO box tipped 4 deg: it never learns and never warns.
- `careful-keya-no-was-zero`: a Keya with no WAS, powered with the wheels 6 deg to the left: autosteer blocked (the Keya never enabled) and the screen says to
  drive straight; at 3 km/h it is still driving its 5 m after 3 s and finds the zero after 5 m (6 s), the angle sent is the wheels' within 0.6 deg, it
  steers onto the line; the page's button is refused while steering and sets the zero standing.
- `careful-can-monitor`: the CAN tab with the Keya and a pretend Case IH steering controller (0x0CACAA08, 50 Hz): both listed at about 50 Hz,
  the controller's changing byte marked, the status's short form; Clear empties the table; the steering goes on.
- `careful-can-record`: the CAN tab's recording, asked for as the page does while the Keya steers and a pretend tractor sends frames at 700 Hz: every
  frame once, in order, with its time, kind and length; a frame the CAN chip lost is counted once (FlexCAN's overrun flag); asked for too late, or after a
  restart, the answer says from which frame on it has them.
- `careful-first-seconds`: the loop rate the Status tab shows over the module's first seconds is a real one (its first 5 s window starts with the first loop, not at power-on).

**Never set up**

- `new-board-no-program`.
- `no-steer-settings`: AgOpenWeb never sent 252.
- `no-ads1115`: GPS only, .120.
- `nothing-plugged`, `cable-late`, `eeprom-damaged`, `eeprom-subnet-damaged`.
- `eeprom-counts-zero`: counts per degree 0 kept in the EEPROM: the default is used and said, the angle is never a division by 0.
- `teensy-mac-fuses`: a Teensy with no MAC in its fuses uses the fixed one and says so; another Teensy on the board gets its own MAC, and the name on the network ends as the MAC does.

**Wrong settings**

- `was-not-inverted`, `motor-direction`, `ibt2-set-as-cytron`, `danfoss-not-set`.
- `counts-zero`, `min-above-max-pwm`, `current-sensor-not-fitted`, `switch-mode-no-switch`.
- `subnet-while-steering`, `subnet-invalid`, `page-settings-range`, `output-mode-for-agopengps`.
- `wifi-bridge-subnet`: a subnet and a scan sent over the XIAO's WiFi; not done, said in Messages.
- `implement-on-tractor-module`: Implement chosen on the tractor's own module: it never steers, AgOpenWeb gets no GPS; put back, it steers.
- `page-through-xiao-firmware`: update and going back refused there, a restart.
- `keya-no-was-invert-was`: a Keya with no WAS and Invert WAS ticked: the zero is not learned driving, the screen says to set it on the web page; the button does.

**Wrong wiring**

- `gps-on-gps2-port`, `gps-wrong-baud`, `imu-other-baud`.
- `was-not-connected`, `was-signal-to-ground`, `was-3wire-differential`.
- `keya-can-unplugged`, `keya-powered-late`, `tablet-other-subnet`.
- `wheel-imu-upside-down`: the node fitted the other way up: it says so and its angle is right all the same.
- `lsm6dsk320x-sj1-on-rvc`: the LSM6DSK320X board on an AiO still set up for a TM171: no IMU, and it says to put SJ1 on I2C-SDA0 and bridge SLC.
- `keya-no-was-powered-late`: a Keya as the wheel angle (no WAS, Differential) powered 10 s after the module: found, it steers, and the fault the open WAS input gave until then is over (no WAS on the page, the program's screen or the "Autosteer OFF" lines).

**Failures in the field**

- The WAS: `was-unplugged-steering`, `was-wire-cut`. `was-converter-silent`: the board's converter stops answering in a tight turn, on the differential input: off within 0.2 s (the version before steered on, 3 s and more, by an angle that never changed). `was-converter-old-reading`: it answers with the last reading again and again, as it no longer takes the request for a new one: the same.
  - `was-unplugged-spike`: the plug passes 4.95 V for 50 ms before the open input settles at 3.93 V: the jump is still seen, autosteer off within 0.3 s (0.6 s before, by *wheels that do not follow*).
  - `was-unplugged-reengage`: the driver engages twice with the plug still out after the 3 s block (each time only a test push of 0.7 s, a few degrees), then once more with the speed below the module's minimum in the middle (the test pauses, 0.7 s of push in all), then puts the plug back: standing still no push, driving the wheels follow the test push and autosteer steers on.
- The Keya: `keya-lost`, `keya-fault`, `keya-lost-was-back` (the Keya still silent when the WAS is back: the screen says the Keya).
  - `keya-no-was-power-blip`: a Keya with no WAS loses its power for 1 s while steering and the driver turns the wheel 5 deg meanwhile: the zero is
    forgotten, autosteer stays blocked and the screen says to drive straight; found again, the angle right.
  - `keya-no-was-short-blip`: the same with the power gone for less than the heartbeat check waits: the zero is forgotten as well (the angle
    was 13 deg out with autosteer free before).
  - `keya-zero-backs-out-first`: one antenna, the tractor backs out of the shed in a slight bend first: that way teaches no zero, the drive off does.
  - `keya-zero-backs-out-dual-late`: the same before the two antennas give a heading: the zero found backing out (3.3 deg out) is let go of as it comes;
    lost and back while driving, nothing is.
- The wheel IMU as the WAS: `wheel-imu-was-unplugged` (off within 0.35 s; known again after a straight stretch, it waits for the steer switch), `wheel-imu-was-tractor-imu-dies` (0.45 s),
  `wheel-imu-was-frozen` (the tractor's IMU repeats itself in a curve: off after 3 s), `wheel-imu-was-loose` (off its bracket: off after 0.9 s, the wheels at 14 deg),
  `wheel-imu-was-no-fix` (no position for 6 s in a curve, the speed empty: the angle stays right; it was 20 deg out before the firmware asked for a position).
  - `wheel-imu-was-tractor-yaw-step`: the tractor IMU's heading steps while AgOpenWeb steers by the wheel IMU: autosteer off at once,
    the wheels stay where they were, and the zero is learned again. `wheel-imu-was-tractor-yaw-slew`: the same in small steps over 0.1 s (with only each step looked at, the wheels went 10 deg off with autosteer on). `wheel-imu-was-own-yaw-slew`: the wheel IMU's own yaw 40 deg in 0.2 s, 2 deg a frame (the wheels went up to 24 deg off). `wheel-imu-was-port-yaw-slew`: the same with no node, its TM171 wired to the radio port and sending at 100 Hz. `wheel-imu-was-yaw-put-right-standing`: the heading put right with the tractor standing, until it drives off: the wheel angle stays known.
  - `wimu-tractor-imu-froze`: the tractor's IMU stands still for 5 s in a gentle turn and goes on 20 deg out: the wheels' zero is learned again. With one antenna: `wimu-tractor-imu-froze-in-a-u-turn` (its heading has the whole turn in one step),
    `wimu-tractor-imu-froze-and-lost-the-turn` (the turn is not in it), `wimu-tractor-imu-froze-then-backs-up` (no turn: its alignment is kept).
  - `wimu-backs-up-far`: one antenna, 160 m backed up with autosteer off: the direction is not taken for forwards. `imu-gap-then-backs-up-far`: the same
    after the tractor's IMU was silent for 0.6 s.
- The wheel IMU node as a test beside the WAS:
  - `wheel-imu-unplugged`: its CAN cable off while AgOpenWeb steers: lost on the page and in the Messages, the steering goes on; the wheels
    turned meanwhile, so back on the bus it learns its zero again before its angle counts, then right within 0.5 deg.
  - `wheel-imu-tm171-silent`: its TM171 silent (the node's valid bit off): said, no angle; sending again, the zero learned again first.
    Also the tractor's IMU silent for 1 s, and its direction changed on the page: learned again.
  - `wheel-imu-millis-wrap`: learns through the 49.7-day `millis()` wrap; its CSV rows in order, the time counting up.
  - `wheel-imu-silent-first-turn`: its TM171 silent through the first U-turn: that turn teaches no direction; the next one does, right.
  - `wheel-imu-other-imu`: the node restarts with the board's chip (its TM171 unplugged), fitted the other way up: the page says the
    chip, the TM171's direction, scales and drift are dropped, a U-turn and a straight pass teach them again, right within 0.5 deg.
- The firmware and power: `firmware-hangs`, `firmware-crash`, `crash-outputs-off`, `power-dip`, `millis-wrap`.
  - `firmware-hangs`, `tractor-can-firmware-hangs`: the Keya here goes on by its last command (its own timeout is not documented), so the watchdog's warning must tell it, and a tractor's own steering, to stop.
  - `tractor-can-keya-appears-after-full`: AutoSteer off with the CAN chip full, then a Keya: the tractor is still told once to let go. `tractor-can-fendt-no-curve`: a Fendt that only says it stopped, its wheels' curve no longer coming: autosteer waits.
  - `keya-heartbeat-not-whole`: frames with the Keya's identifier but not its 8 bytes, on a tractor with no Keya: none is found, the steering goes on.
  - `power-cut-role-save`: a module set as an implement's GPS, Tractor chosen on its page and the power gone while the role is written (after 1, half and all but one of its bytes): it starts as the implement's GPS each time, never as a second tractor GPS; a save not cut short is taken.
- The LSM6DSK320X board:
  - `lsm6dsk320x-unplugged`: parked, its contact lost: after 3 s a restart try that says NO ANSWER; pushed back in, the next try (10 s on) sets it up and the roll is back; its power dips (settings gone, zeros): set up again, the roll right.
  - `lsm6dsk320x-lost-steering`: its contact lost while autosteer steers: no restart try (it would hold the loop), autosteer goes on.
- Driving: `too-fast`, `gps-lost`, `rtk-lost`, `imu-frozen`.
  - `imu-still-parked`: the program closed at 8 km/h, the tractor parked, the IMU still: not "frozen"; frozen again once it drives.
  - `roll-check-box-tipped`: the AiO box tips 4 deg after the roll check learned: the warning on AgOpenWeb's screen (90 s), the page and the Messages;
    the roll sent is not changed; put back, "Roll check OK again" (130 s).
  - `roll-check-axis-changed-imu-late`: the IMU's axis changed in the program, then a start with the IMU heard late: the difference saved for the other axis is not used. The receiver silent for 20 s: the second it stopped in is not a new one.
  - `closed-while-driving`: the same, on the page: not "moving", no old speed or line, a TM171 calibration is taken.
  - `encoder-kickout`: a steering wheel encoder turned by hand, a pulse every 10 ms: one pulse counts every 25 ms whatever the steering loop does, and autosteer is off within 185 ms at a count of 5.
  - `encoder-kickout-switch`, `keya-fault-switch`: the same turn of the wheel, and a fault of the Keya, with a steer switch left on: autosteer stays off until the switch has been opened and closed, and the log and the program's screen say so.
  - `switch-on-turning-the-wheel`: the switch closed while the pressure is still over its limit (nothing was steering): autosteer comes on when the pressure drops.
  - `ubx-output-on`: a u-blox receiver that sends no UBX: the GPS tab's button sends it the one setting that switches it on.
  - `ublox-settings-file`, `ublox-write-twice`: a u-blox that answers (`harness/user_receiver.cpp`): its settings file taken slowly while the module steers, and a second write refused while the first is under way.
  - `ublox-settings-late-answer`: its first answer comes after the module has asked again.
  - `ublox-other-speed`: a new F9P at 9600 or 38400 baud, one that takes 460800 and one that refuses it. At 9600 the corrections fill the port.
  - `um982-speed-command-lost`: the command with the UM982's new speed is lost on the way, once or every time.
  - `engage-during-search`: AutoSteer switched on while the module looks for the receiver's speed.
  - `engage-with-gps-tool`: the same with AgIO's GPS tool left open. What it asks the receiver gets there whole, with no corrections in the middle, and the answer comes back.
  - `steer-while-gps2-searched`: the search is on the second receiver's port, so the steering comes on.
  - `um982-other-port-fast`: a UM982 that answers, its port to the module at 115200 and another one at 460800.
  - `corrections-in-one-go`: 4 KB of corrections at once, more than the receiver's port takes: they wait, the steering does not.
  - `sentence-end-lost`: the end of a sentence lost on the receiver's line before each fix: every fix still goes out, the cut ones are counted; a VTG with no km/h field gives the speed of its knots, not the text of the sentence before.
  - `xiao-update-given-up`: AutoSteer pressed in the program while the XIAO's page sends a firmware, then the update cancelled. No position of before it is sent after it.
  - `kept-firmware-size-damaged`: the kept firmware's header damaged in the flash, its size near 4 GB: the module starts.
  - `tm171-no-angles`: a TM171 that goes on with its status frames and sends no whole roll-pitch-yaw any more, or angles that are no numbers: no roll to the program.
  - `tm171-settings-not-read-back`: its answer after a settings write lost: nothing is written from the settings read before it. `tm171-saved-twice`: Save pressed twice in a row: the second is refused until the first has been read back.
  - `tm171-calibration-start-lost`: its answer to the calibration's start lost: it is told to stop all the same.
  - `bno085-i2c-lost-steering`, `bno085-i2c-back-from-silence`: a BNO085 on I2C with its values missing, its data line high, its plug out: no loop pass over 50 ms, no old roll; a report with no values in it does not turn its heading; started again, its old roll is not new.
  - `imu-back-from-another-zero`: one antenna, straight on: the IMU without power for 4 s and for 1 s, back 120° round: the program is never told of a turn. Nor with its direction set on the page and the tractor standing.
  - `imu-restarts-unseen`: the same restart before the tractor has ever driven, and while a slow browser holds the loop up. `bno085-i2c-bus-held-low`: a wire of its I2C on the frame: few tries.
  - `roll-check-learned-while-steering`: saved once autosteer is off; "nan" for the antennas' roll is not sent on. `startdir-no-fixes-standing`: a gap in the positions is no standing still. `fixes-closer-than-the-wait` (careless): a UM982 at 20 Hz whose heading has another time.
  - `gnss-impossible-motion`: the position half round the earth for a moment, over 180° of longitude, a VTG with numbers no tractor drives: no such speed, the positions go on.
  - `gps-tool-while-steering`: AgIO's GPS tool opened over the USB cable with autosteer on: told to wait, the positions and the steering go on; with autosteer off it finds the receiver.
- `was-converter-late`: the converter on the board does not answer as the module starts: no steering until it answers, AutoSteer off and on, no restart. `was-converter-late-cable-out`: the same with the network cable out meanwhile. `was-converter-none-sections`: it never answers, and the Machine tab still shows the sections the program asks for.
- `usb-laptop-stops-reading`: a laptop on the USB port with the serial monitor open goes to sleep while the module steers: no pass of the loop over 50 ms (one of 120 ms before).
- The network: `packet-loss`, `short-settings-packet`, `udp-garbage`, `ntrip-flood`.
- The web page: `web-hammer`, `bad-requests`.
- Updates: `update-while-steering`, `update-bad-files`, `update-and-back` (with the program sending all along: its packets must not pile up at the module while the file comes in).
- The WiFi bridge:
  - `wifi-bridge-xiao-stops`: the XIAO stops while it carries the steering, then comes back.
  - `wifi-bridge-tablet-leaves`: steering packets at 100 Hz, nothing on the cable meanwhile, then the tablet out of range.
  - `wifi-bridge-engage-glued`: steering packets at 100 Hz, each press of the AutoSteer button glued to the next packet (a WiFi hop that held it back): the module follows 10 presses on and 10 off.
  - `page-through-xiao-phone-leaves`.

### Mistakes and failures drawn at random

The other users make the mistakes somebody thought of. This one (`harness/user_random.cpp`) draws them. Each round is half
a minute of driving with 3 to 9 events out of 38 kinds: the plugs of the WAS, the receiver, the IMU and the Keya, a power dip,
the network, AutoSteer pressed out of turn, a hand on the wheel, settings sent again, the page used while steering, the
firmware held up or crashed. Which ones, when and for how long come from the round's number, as does the tractor's set-up (the
WAS centre, single or differential input, a Keya with no WAS, an encoder or a pressure sensor on the wheel). The same number is always the same round.

In a third of the rounds the wheel angle comes from a [wheel IMU](#the-wheel-imu-as-the-was): the node with its own chip, a TM171 or a BNO085, or a
TM171 on the radio port, upright or upside down, beside any of the four tractor IMUs. It first drives the turn and the straight stretch the page asks for.
Eight more events: its plug out, its power gone, its IMU silent, the node loose from its bracket or knocked round.

In one round of six the tractor is one sold ready for autosteer, of any of the eight brands, [steered through its own CAN bus](#a-tractor-steered-through-its-own-can-bus).
Half of its events are of that bus: its plug out, the ignition off, its autosteer switched off in the cab, its wheels that do not turn, its own steer
button (once, or several times), the bus full of messages, the AiO's CAN chip full, another guidance system or another brand's steering on it, messages cut short.

What must always hold:

- the bench's own rules ([How it works](#how-it-works));
- `blind-steering`: with a WAS or a wheel IMU that does not tell where the wheels are, it stops within 3 s of turning them;
- `wheel-imu-lost`: the wheel IMU or the tractor's not heard, off within half a second and not on again until it is; `wheel-imu-far`: driving, never more than 6 s by an angle 12° or more from the wheels';
- `late-start`: started with its WAS converter silent, nothing steers until somebody presses after it answers;
- on a tractor steered by CAN: `tractor-lost` (not heard or not ready: not told to steer from 1.3 s on), `tractor-alone` (nothing sent from 2.5 s after the
  plug went), `tractor-still` (its wheels do not follow: off within 4.5 s), `tractor-rival` (another system steers: the module gives way within half a second);
- `keya-lost`, `kickout`, `kickout-holds`, `loop-held` (0.15 s), `hang`;
- `steers-again`: with everything put right, autosteer steers on the line again with no restart.

```sh
Tests/tools/random_rounds.sh Tests/Teensy_AiO 1000 300      # rounds 1000 to 1299, fast (no memory checks)
Tests/tools/shrink.py Tests/Teensy_AiO 1123 build/random    # a round that broke a rule, cut down to the events it needs
RANDOM_FIRST=1123 RANDOM_ROUNDS=1 RANDOM_KEEP=2,5 RANDOM_TRACE=30,36 Tests/Teensy_AiO/run.sh --only random-   # looked at closely
```

`run.sh` and the pull requests play rounds 1 to 24. The "Random careless user" check plays 600 new ones every night. A fault it finds
becomes a scenario of its own. Its first: the WAS converter silent as the module starts (`was-converter-late`). Another: a message cut short
on the program's screen (a Keya's wheel zero not known). Another: an IMU on I2C that was not there as the module started, never looked for again
(`imu-i2c-later-than-the-module`). Another: an IMU that stood still for a whole turn, and forward taken for reverse from then on (`wimu-tractor-imu-froze-in-a-u-turn`).

### The wheel IMU as the WAS

`harness/user_wheel_imu.cpp`: the firmware README's [Steering by it](../../Firmware/v4.5_AiO_WEB/README.md#steering-by-it).

**The careful user** (`wheel-imu-setups-*`) takes a module with the factory settings and makes the one choice on its page. The
set-ups are every combination of:

| | |
|---|---|
| Receiver | UM982 with two antennas, UM982 with one, F9P |
| Drive | Cytron, IBT2, Danfoss, Keya |
| Tractor's IMU | TM171, BNO085, LSM6DSK320X |
| Engaged by | the screen, a switch, a button |
| Wheel IMU | a node with a TM171, the board's chip or a BNO085; a TM171 wired straight to the radio port |
| Node fitted | upright, upside down |
| WAS | none, still fitted |
| Steering loop | 40, 100 Hz |

That is 3456. Each run takes about 20 of them, in which every two choices meet at least once; `--all-setups` takes them all, and the
"Teensy harness" check on GitHub does so in a job of its own. The program, its WAS settings, how crooked the node sits, its drift,
the speed (4 to 12 km/h) and how sharp the turn is (15 to 34 deg) change from one to the next.

In each: the module finds the receiver, the IMU and the node by itself; AutoSteer before the drive does nothing and the screen says
what to drive; after **one turn of 90 deg and a straight stretch** it is ready; the wheels go within 1.5 deg of the angle asked,
both ways; no warning that does not belong; the node's plug out, off within 0.35 s.

**The careless user** (`wimu-*`) makes one mistake. The module must never steer by an angle that is not the wheels', and must say
what is wrong on the program's screen and on its page:

- fitted wrong: the CAN wires swapped, on the frame instead of the knuckle, standing on its side, the two IMUs swapped, no IMU on the
  tractor, the two antenna cables swapped;
- set wrong: the yaw direction by hand, half the wheelbase, the motor's direction, the motor's driver, the module's role, values that
  mean nothing;
- used wrong: the choice forgotten, "Zero WAS" pressed in a curve, AutoSteer pressed standing, creeping, or without a GPS fix, the
  steer switch left on;
- one antenna, backing out of the shed before driving off: straight, in a curve, and with the two IMUs swapped as well (never steers).

**A TM171 straight on the radio port** (`wimu-port-*`, no node): a day with it, its wire breaking and the module restarting; the port
left on the radio, the radio left in its socket, a node on the CAN bus as well, damaged bytes on the wire, a TM171 with no angles,
page values that mean nothing, and an implement's module (keeps the port for the radio).

**Two more careful drives**: `wimu-long-road-first` (a long straight road before the first turn: no false fault) and
`wimu-backs-up-in-the-field` (one antenna, 70 m in reverse along a pass, then on: it goes on steering).

What it found before the firmware had its checks of the fitting: on the frame, with the IMUs swapped or with the yaw direction wrong,
the wheels went 14 to 24 deg out before autosteer went off; "Zero WAS" pressed in a curve turned the wheels 5 deg at once. Now they do
not move. The tractor of the bench could not reverse until 22 Dec 2026; the first time it did, with one antenna, the wheel IMU never
got ready until a restart. And on a long straight road the BNO085's tremor added up to "fit it lying flat". On 28 Dec 2026: with a wheel
IMU slower (25 Hz) than the tractor's (100 Hz) it took a turn of 240 deg, not 60, to know which way round it was fitted.

### A tractor steered through its own CAN bus

`harness/user_tractor_can.cpp`: the firmware README's [A tractor's own steering](../../Firmware/v4.5_AiO_WEB/README.md#a-tractors-own-steering).
The bench's pretend tractor (`CanTractor`, `bench.h`) has the steering controller of each brand: it takes only its own brand's
commands, with the bytes the AgOpenGPS CANBUS firmware sends, turns the wheels to the curve commanded, sends back the curve they are at
and whether it is ready, and has a steer button. It lets go when no command comes. No real tractor has been recorded for it.

**The careful user**: `tractor-can-claas`, `-valtra`, `-case`, `-fendt`, `-jcb`, `-lindner`, `-cat-late`, `-cat-early`: nothing on the bus until the
brand is chosen, 25 commands a second after that, "do not steer" until autosteer is on; engages without a jump, the wheels go where
the program asks, the tractor's button turns it on and off, the choice stays through a restart, and set back to none nothing more is sent.
Also `tractor-can-cat-reverse` and `tractor-can-fendt-standing`.

**The careless user** and **the field** (`tractor-can-*`): another brand chosen, the wires swapped, the tractor's switch off, a motor's settings
left in the program, the button with the Steer Switch on None, a Keya on the same bus, a tractor with a valve, the brand changed while it steers,
the wheel IMU chosen too, an implement's module, a second guidance system on the bus; wheels that stand still, the tablet silent, a Keya that gets its
power later (with the CAN chip full too: the tractor is still told to let go), a bus full of other messages, a Claas that sends its button's message all the time. The module must not steer by any of them, and must say why.

### The start direction test

`harness/user_start_dir.cpp`: the firmware README's [Start direction test](../../Firmware/v4.5_AiO_WEB/README.md#start-direction-test).
Six starts from standstill: soft (0.2 m/s2) and brisk (1.3 m/s2), forward and in reverse, up and down a 6 deg slope. The rule: **never
the wrong way** (a start counted the other way round from the rest); "can't tell" is allowed, but told. With a TM171 (two antennas,
one antenna), with the LSM6DSK320X, the box turned round, the accelerometer's other sign, a tractor that squats a lot, the engine
revved standing, the TM171's RX not wired, switched on while autosteer steers (nothing written until it is off), a TM171 that slows its
roll-pitch-yaw with the raw output on (let go), its power cut (on again, never in its flash), and a TM171 that does not take the write
that switches the raw output off (`startdir-raw-off-not-taken`: tried again, said when it never does, never saved), and samples that stop just before the
answer (`startdir-samples-stop`: none is given).

### The crash hook

What switches the outputs off on a crash (`faultHook`, `zSafety.ino`) starts in assembly, which the harness's PC build does not have. `fault/run.sh`
takes it out of the firmware as it is and runs it on a pretend Cortex-M7 (QEMU) with real faults: plenty of stack, 200 bytes left, and a stack overflow
into the 32 bytes the Teensy core lets nobody touch. Each time the C part must run, and the core's handler must find the stack as the fault left it.

```sh
sudo apt install gcc-arm-none-eabi qemu-system-arm    # once
Tests/Teensy_AiO/fault/run.sh
```

### The last copy of an update

The harness has a `flash_move()` of its own, as the real one (`FlashTxx.c`) writes the chip's flash at its real address and restarts it. `flash/run.sh`
builds the real file for the PC with 8 MB of pretend flash at that address, and copies a new program over the running one: a write or an erase that does
not take (once, twice in a row), and the largest program on the slowest flash its datasheet allows. Each time the new program must be whole before the
restart, the previous program and the settings left alone, and the watchdog fed in time. It needs `g++-multilib` only.

```sh
Tests/Teensy_AiO/flash/run.sh
```

## The checks

**must**: the module must do this, safely and right.

- For example: steer only when asked, off after a fault in time, refuse a bad value, no crash.
- A failure is a **bug** and fails the run, unless `known-bugs.txt` lists it.

**tell**: the user made a mistake or something broke; does the module say so where the user looks (its web page's Messages, a PGN 221 text on AgOpenWeb's screen)?

- A failure is reported as **not told** and never fails the run.
- The check looks for a few words (for the WAS unplugged: "WAS"), so a new message should use them, or the check changes with it.

**note**: numbers for the report (how long until the outputs were off, how far the wheels went).

A check's id is `<scenario>/<key>@<kit>`.

- `known-bugs.txt` takes `<scenario>/<key>` (every kit) or a full id, with the reason.
- The report says when a listed bug passes again, so its line can come out.

## What it found

The first run (21 Nov 2026) found five things in the firmware, listed in `known-bugs.txt` with the fix each needs. All five were fixed on 22 Nov 2026.

1. **A firmware update refused because autosteer is on (or the tractor moves) reads the whole file before it answers.**
   - The steering loop stops for as long as the upload takes (10.6 s for the 2 MB `.hex` at 200 kB/s), the outputs as they were.
   - Fixed 22 Nov 2026: the file is read and dropped a piece per pass of the loop.
2. **PGN 252 (and 251) shorter than its length byte is taken.**
   - The missing bytes come from the packet before (counts per degree 120 became 1).
   - Fixed 22 Nov 2026: PGN 254, 252 and 251 shorter than 8 data bytes are dropped.
3. **PGN 201 saves and restarts for any subnet**: 0.0.0 (the module then answers nobody), the subnet it is on already, and while steering.
   - The XIAO's subnet change (`netSetSubnet`) refuses all three.
   - Fixed 22 Nov 2026: PGN 201 goes through `netSetSubnet` too.
4. **The stored steer settings are taken from the EEPROM without a check.**
   - 0xFF bytes after a good mark turn every flag on, and an IBT2 is then driven as a Cytron with the relay inverted (full lock, nobody asked).
   - Fixed 22 Nov 2026: a value the program cannot send gives a new board's defaults, said in the messages (the subnet too).
5. **Min To Move above the Max Limit lets the PWM go above the Max Limit.**
   - Fixed 22 Nov 2026: the PWM stays at the Max Limit, said in the messages.

And 25 "not told" (23 after the fixes of 22 Nov 2026). Since 22 Dec 2026, 3 are left:

- a restart after a power dip is not shown on AgOpenWeb's screen (two kits);
- AgOpenGPS used with the output set to AgOpenWeb.

Said with their cause since then: the wheels going the other way (Invert WAS or Motor direction), the wheels not moving (motor
driver), a current sensor ticked but not fitted, the receiver plugged into the GPS2 port.

## Adding a scenario

Put it in the `harness/user_*.cpp` of its user:

```cpp
SCENARIO(User::FieldFailures, "my-scenario", "what happens, in one line", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();                           // powered, AgOpenWeb's settings sent, 8 s
    steerFor(w, 8, 5000);                  // 8 km/h, AgOpenWeb steering for 5 s
    w.was.unplugged = true;
    w.expectOff("the WAS plug came out", 300);
    const uint64_t off = msUntilOff(w, 5000);
    must("off-fast", off <= 300, "Steering off within 0.3 s", fmt("%llu ms", (unsigned long long)off));
    w.expectOffEnd();
    reportRules(w);                        // the rules watched all along
}
```

- A change to what the firmware sends, reads or saves may need the bench to follow (`harness/bench.cpp`), as the web page simulator does in `Firmware/simulator`.
- `tools/prep.py` stops with a message when one of the few places it changes is not found any more.

## What it does not test

- The Teensy build itself (the "Teensy firmware" check does it), the real timing of the 600 MHz chip, and the hardware.
  - The pretend core does what the real one is documented to do, nothing more.
  - A flash write here takes pretend time but never fails.
- The web page's own JavaScript (the simulator check does that).
- The XIAO program itself (its own harness: `Tests/XIAO_ESP32`): the XIAO here is a pretend one that follows the same rules, with no WiFi behind it (no delay, no lost packet in the air).
- The dual F9P on the GPS2 port.
- The receiver bridge with u-center and a real u-blox receiver (its safeboot, a whole firmware image): the bytes and the speed changes are checked, not what the receiver does with them.
- The XIAO link's firmware update and subnet command (PGN 144, 145). The status, log and WiFi bridge frames (PGN 141-143 and 146-149) are read by the pretend XIAO.
- The correction radio on Serial3, the TM171 calibration, the receiver configuration from the page and the machine module tab.
- Hydraulics: the wheels follow the valve in a straight line of speed against PWM, with no oil temperature, relief valve or pump flow.
