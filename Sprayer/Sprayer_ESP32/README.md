# Sprayer_ESP32

Section control for an 8 m sprayer boom with 8 sections of 1 m:

- driven by **AgOpenWeb** or **AgOpenGPS** over Wi-Fi
- on an **ESP32 8-relay board**, or a plain ESP32 with relay modules ([A separate ESP32 with relay modules](#a-separate-esp32-with-relay-modules))
- it also measures boom pressure and flow
- it has its own web page

Version 0.10.49, the successor of [Sprayer_Nano](../Sprayer_Nano) v0.3. Tested on the bench; first used on the sprayer on 22 Nov 2026.

## Changelog

One row per day, in short; the details are in the sections of this file (the links). Older changes are in the git history.

| Date | What changed |
|---|---|
| 2 Jan 2027 | **0.10.48**, **0.10.49**: a long message, or a Wi-Fi that refuses it for a while, no longer leaves the module deaf; other nozzles typed in do not stop the [rate control](#rate-control). A save sends only what was changed ([Notes](#notes)). |
| 1 Jan 2027 | **0.10.46**: the [rate control](#rate-control) stands still with the pressure sensor unplugged and after a short close; the lift's times hold with the module busy; the page says when the memory did not keep the settings ([Notes](#notes)). |
| 31 Dec 2026 | **0.10.44**: messages that waited while the module was busy open no section, nor does a module left on for 50 days ([Safety](#safety)); the first L/ha after that is the new one. |
| 25 Dec 2026 | **0.10.43**: the module's events go to [AgOpenWeb's day log](#the-events-in-agopenwebs-day-log) as they happen (UDP 9991): a whole day is kept there, not the last 12 lines. Rates written in Hz. |
| 6 Dec 2026 | **0.10.41**: fixes from Sourcery's reviews of older pull requests: relays at power on and before a restart, subnets, network names, long [no relay](#sections-with-no-relay) lists ([Notes](#notes)). **0.10.42**: the sections close after 2 s also with the module busy ([Safety](#safety)). |
| 5 Dec 2026 | **0.10.28-36**: password and review fixes, *power dip or crash*, L/ha steady, alarm numbers, highest pressure ([Rate and alarms](#rate-and-alarms)), [flow meter test](#calibrating-the-flow-meter). **0.10.39**: [rate control](#rate-control), off as it comes. **0.10.40**: the flow test's saves ([Notes](#notes)). |
| 4 Dec 2026 | **0.10.25-26**: password kept follows the answers; another module's warning ends after the program was away too ([Other modules](#other-modules-on-the-network)). **0.10.27**: a stuck restart says *power dip* or *crash*; resting is not *the web page* ([Why the module started](#why-the-module-started)). |
| 2 Dec 2026 | **0.10.24**: the modules tell each other they are there: a second module at the sprayer's IP (.123, as every module comes) is said on both pages and on the program's screen ([Other modules on the network](#other-modules-on-the-network)). |
| 27 Nov 2026 | A wiring drawing with a 1N4007 diode across each valve, valves on NO (*Invert relay* off) so a module with no power closes them, the diodes in the parts list, a numbered photo of a built box ([Wiring](#wiring), [The box](#the-box)). |
| 24 Nov 2026 | **0.10.22**: an install checks the password before the file is sent ([The Firmware tab](#the-firmware-tab)). **0.10.23**: flow through the meter with every section closed is not counted as applied ([The litres applied](#the-litres-applied)). |
| 23 Nov 2026 | **0.10.18-20**: after a restart nobody asked for, the module says which watchdog, what it was doing, the last relay change, the crash record ([Why the module started](#why-the-module-started)). **0.10.21**: [dot at the top](#the-dot-at-the-top) orange when the program is silent. |
| 22 Nov 2026 | **0.10.15**, **0.10.17**: works on the AiO's XIAO WiFi with no router, subnet kept ([No router on the tractor](#no-router-on-the-tractor)). **0.10.16**: litres applied kept through a restart or a power cut; why it started is said ([How it works](#how-it-works)). |
| 21 Nov 2026 | **0.10.10-0.10.14**: names shown as text; a section with no relay is said ([How it works](#how-it-works)); three harness fixes; Wi-Fi reason, name and program checked; sensor unplugged, outputs inverted on screen ([Notes](#notes)). |
| 20 Nov 2026 | **0.10.9**: the own network's password is typed once: every box that asks for it and the *Network settings* field offer it again, also when the page is opened again in the same browser tab ([How it works](#how-it-works)). |
| 13 Nov 2026 | **0.10.7**: Enter in the *Network settings* password saves; an empty password or a held Enter answers no question. **0.10.8**: the Firmware tab in one card, and one box that says what a `.bin` holds before it is installed ([How it works](#how-it-works)). |
| 10 Nov 2026 | **0.10.6**: the tabs at the top of the page are 44 px high with 8 px corners, like the buttons of the page's question box: easier to hit on the cab's screen ([How it works](#how-it-works)). |
| 9 Nov 2026 | **0.10.5**: the page's questions (save and restart, install, password) in its own box: the browser's pop-ups show nothing inside an AgOpenWeb web card, so those buttons did nothing there ([How it works](#how-it-works)). |
| 7 Nov 2026 | **0.10.2**: add-on card (`_aowcard._tcp`) under its Wi-Fi name; `_aow-ui` and `/aow/status` gone. **0.10.3**: alarms also as PGN 221 ([Messages](#messages)). **0.10.4**: Module tab: Module card, one Network settings card. Code shared with the seed drill marked ([Notes](#notes)). |
| 2 Nov 2026 | **0.10**: rate (L/ha), target pressure and alarms worked out on the module and sent to the program (PGN 161); the page gets Spraying, [Settings](#setup), Module and Firmware tabs, with Install from GitHub. **0.10.1**: Wi-Fi settings as on the XIAO page. |
| 27 Oct 2026 | **0.7.1** sensor dividers from a common resistor kit. **0.7.2** the page says which sensors there are. **0.8** up to 64 sections, relays from any section. **0.9** sprayer boards only (the seed drill got its own folder). **0.9.1** PGN 237 in the AiO v26 layout. |
| 26 Oct 2026 | **0.6**: all 8 relays are sections by default. **0.7**: also a plain ESP32 with [relay modules](#a-separate-esp32-with-relay-modules), up to 16 relays. The relay number above its function on the page. |
| 25 Oct 2026 | **0.4**, first version on the ESP32 8-relay board (after Sprayer_Nano 0.3): sections from the program, pressure and flow, readings to the program (PGN 160), [its own page](#how-it-works). **0.5**: program subnet set on the page. The page in the simulator. |

## How it works

```
Tablet (AgOpenWeb / AgOpenGPS)
   │  Wi-Fi (the tractor's router), UDP
   ▼
ESP32_Relay_X8 board ──► 8 relays ──► 8 solenoid valves (NC), one per section
   ▲
   ├── pressure sensor (GPIO 34) + flow meter (GPIO 35)
   └── own Wi-Fi network "Sprayer-xxxx" + web page (phone)
```

### On the network

- The ESP32 is the standard AgOpenGPS **machine module**, IP `<subnet>.123` on the tractor's Wi-Fi network. That is 192.168.5.123 until the program, or the page, says otherwise.
  - A subnet no module can be on (the first number 0, 127, or 224 and above) is refused on the page and not taken from the program; the page also refuses the last numbers 126 and 130, the AiO boards' own (0.10.41).
- It speaks the same messages as the official `Machine_UDP_v5` module:
  - sections (PGN 239 / 229)
  - machine config (238: relay polarity, lift times)
  - pin functions (236: what each relay does)
  - subnet (201)
  - hello (200 → 123) and scan (202 → 203)
- Everything the program sends is kept in flash, so it survives a power cut.

### Rate and alarms

The module works out:

- the **application rate (L/ha)**, from the flow, the speed (PGN 239) and the widths of the open sections (PGN 235, which AgOpenWeb sends; kept in flash)
- the pressure that gives the **target rate** at this speed
- the **alarms**: low or high pressure, flow outside the tolerance, flow with every section closed

The target rate, nozzles, pressure limits and flow tolerance are set on the module's page (*Settings*). The section widths stay in AgOpenWeb.

An alarm comes on once it has lasted 3 s. The flow is not checked for 3 s after the sections change (the valves moving, the flow meter catching up), so a flow alarm comes 5 to 6 s after a change. With the nozzle spacing or one nozzle's flow at 0 there is no *flow too low* or *too high* alarm.

The pressure is set by hand. With a motorised regulating valve the module can set it, so the L/ha follows the target: see [Rate control](#rate-control) (0.10.39, off as it comes).

**How the L/ha is worked out** (0.10.30, 0.10.34, 0.10.36):

- It is the litres through the flow meter over the area the open sections covered in the same moments.
- Both are added up at 20 Hz: the area with the width that was open and the speed of that moment, the litres from the pulses that came in it.
- Moments below 1 km/h or with every section closed count neither litres nor area.
- The value shown covers the last two seconds, so a section opening or closing in the middle of a second does not move it.
- Below 1 km/h, with no section open, or without the section widths, there is no L/ha. Nor in a second with a section open for less than a quarter of it: too few litres to tell.
- A module that was busy for a while (a page being sent over a weak Wi-Fi) gives that time its own litres, width and speed when it is back.
  - Busy for more than 2 s: that long time is in the rate shown first, and not in the next one, which is of the new second alone.
  - Busy for more than 2.1 s with the program silent: the sections were closed in it ([Safety](#safety)), so its litres and area end where they closed (0.10.42).
- A moment that began or ended below 1 km/h counts as stopped, whole.
- With the flow meter not ticked nothing is added up: ticked again while spraying, the L/ha starts from that moment.

Until 0.10.29 it was the flow of the last second over the width open at the end of it. Closing half the boom showed twice the rate for a second, and opening it showed half. The real rate had not changed.

**Noise on the flow wire** (0.10.30):

- Two pulses of the flow meter never come less than a few ms apart. Pulses closer than 0.5 ms are noise on the wire: a valve coil switching, a dip of the supply.
- They are left out of the flow, the litres and *Flow pulses*.
- *Flow pulses* on the Settings tab says how many were left out, and the events say it once a minute while it happens.
- A count that grows while valves switch points at the wiring: the flow wire beside coil wires, a missing diode on a valve.
- For a flow meter with many pulses per litre the 0.5 ms shortens by itself, so no real pulse is left out.

**The highest pressure** (0.10.31):

- The pressure on the page and in the alarms is smoothed over half a second, so it does not jump. The short rise as the valves close does not show in it.
- For the highest pressure the sensor is read at 200 Hz, each read as it is. A rise has to last 10 ms to count, so one read of noise on the wire is left out.
  - A timer of the chip does these reads (0.10.36), not the module's loop: a module busy for a moment (a page being sent) still reads them. Until 0.10.34 a rise that fell in such a moment was missed.
  - A read that finds the loop in the middle of a read of its own waits for it (a tenth of a millisecond; 2 ms at most), so no read is dropped.
- The Spraying tab shows it under the sections: *Highest pressure: 7.9 bar, 40 s ago, sections closed*. **Forget** starts it again; so does a start of the module.
- When a high pressure alarm is over, the events say how long it lasted and how high the pressure went, and the program's screen says *alarms over (pressure reached 7.9 bar)*. The program's log keeps that line.
  - With another alarm still on the screen says *high pressure over, it reached 7.9 bar*, and the other alarm goes on being said (0.10.36).
  - If the program was away as the alarm ended (the tractor network down, the tablet asleep), it is told when the program is back.
  - That highest goes back two seconds before the alarm's pressure went over the maximum. The alarm's pressure is the smoothed one: after the rise of the valves closing it takes up to a second and a half to go over.
- A new sensor range or divider saved on the page starts the highest pressure again (0.10.36): one read with the old values is not kept beside reads with the new.
  - If that ends a high pressure alarm (the sensor unticked, another range), the events say *high pressure over after 8 s: the pressure sensor's settings were changed*, and nothing is told about how high it went.
- Use it to see how close the pressure comes to the limit of the section valves when every section closes: spray at the working pressure and engine speed, close all the sections, read the line.

**Alarms with their numbers** (0.10.31):

- *Flow too low* and *flow too high* say the flow against the flow the open nozzles should give: `flow too low 11.2/14.8 L/min` on the program's screen, *11.2 of 14.8 L/min* on the page and in the events.
- *Flow with the sections off* says the flow.
- The program's text takes 60 characters. Two alarms at once that do not fit with the flow's numbers go without them, as before; the events always have them.

### What it sends to the program

At 1 Hz it sends all of it to the program:

- PGN 160: pressure, flow, litres, master switch, sections open (as before).
- PGN 161: the same readings plus the rate, target, pressure for the target, pressure limits and alarms, as **ISOBUS process data** (DDIs, see *Messages*).
- With no sensor ticked it sends none of them: see *Sensors fitted* below.

The [AgOpenWeb fork with the sprayer readout](https://github.com/renatorgr/AgOpenWeb) shows them above the section buttons and sounds the alarms.

An alarm also goes to the program as PGN 221, the text message it shows on its screen. So the official AgOpenWeb (which reads no PGN 161) shows the alarm too:

- when it comes on or goes off
- every 10 s while it lasts

### Safety

- The valves are normally closed: no power = valve closed.
- No message from the program for **2 seconds** (Wi-Fi gone, tablet frozen): every section closes.
  - Also while the module is busy (0.10.42). The loop closed them, and a page sent over a weak Wi-Fi can hold the loop for seconds. A timer of the chip now looks every 50 ms: with a section still open 2.1 s after the program's last message, it closes them all itself. When the loop is back the events say so: *loop held: the timer switched the relays off 3.9 s ago, 2.1 s after the last message*.
  - What the program sent while the module was busy counts from when it can have come, not from when the module gets to it (0.10.44). Taken as new, with the program already gone, it opened the sections again for up to 2 s.
  - A module left powered for 50 days with the program off switches nothing when its clock starts again from 0 (0.10.44): it took the last message for a new one.
  - A chip that gives no timer for it says so in the events at the start (*no timer for the relays' cut-off*): the loop alone closes them then, as before 0.10.42.
- The master switch cuts the 12 V to the relay COM terminals in the wiring. So it works even if the ESP32 or the tablet freezes.

### The litres applied

**The litres applied** are *Applied* on the Settings tab, and the total in PGN 160 and 161.

- They are kept in flash, saved:
  - every 10 s while they change
  - when they are set to 0
  - before a restart that is asked for
- So a restart or a power cut loses 10 s of spraying at most.
- Only **Total back to 0** (Settings, Sensors card) or the serial `total-reset` clears them: at a new tank or a new job.
- They count only what goes out of the nozzles: while a section is open, and for 3 s after the last one closes (the valves closing).
  - With every section closed the flow meter can still turn: water running back through it to the tank when the pump slows with the hoses under pressure, a tap left open, a leak.
  - That flow is not counted as applied (it was until 0.10.22). The alarm *flow with the sections off* tells about it, and *Flow pulses* still counts every pulse of the meter (noise on its wire apart, see [Rate and alarms](#rate-and-alarms)).

### Why the module started

**Why the module started** shows as *Last start* on the Module tab, the first line of the events, and in the report. The reasons:

- power on
- restart asked (the page, an update, the program's subnet, serial)
- supply voltage dropped (brownout)
- program crash
- watchdog, in three kinds:
  - *watchdog: interrupts stuck*: interrupts ran for too long, for example a flood of pulses on the flow input (GPIO 35) from electrical noise
  - *watchdog: a task stuck*: the half of the chip that runs the Wi-Fi had no time for its own work for 5 s (0.10.19 names the task that held it)
  - *watchdog (other)*: the RTC watchdog. 0.10.27 names the usual case (below, *The chip's code*):
    - *power dip (restart stuck)*: the supply dipped, the chip began a restart and could not start again within 1 s
    - *crash (restart stuck)*: the same after a crash (a new crash record says which)
    - *power dip or crash (restart stuck)* (0.10.29): the same with the crash record of before still there: a crash just like it writes the same record, so it can't tell
    - *restart asked (then stuck)*: the same after a restart asked for

Shown in red, and on the program's screen for 30 s (*Sprayer module restarted: …*, PGN 221):

- a start nobody asked for
- a power on while the program is already asking for sections: the power cut in the middle of the work (a loose wire, a fuse)

While the module starts again every valve is closed for a few seconds.

Not shown there: a power on with every section off (the start of the day), and a restart asked for.

On the ESP32 the EN button reads as a power on.

**What it was doing before** (0.10.18). After a start nobody asked for (a crash, a watchdog, a voltage drop), the module also says what it was doing just before. It keeps a small record in a part of its memory that a restart does not clear (a power cut does). It shows:

- after *Last start* on the Module tab: *(before: up 1234 s, at the web page)*
- in the events, as the line after *start:*: `before: up 1234 s, at resting, flow 85/s +0, heap min 120 kB, -61 dBm`
- in the report, as `before` in the status: `up`, `at`, `flowPerS`, `flowAfter`, `flowAfterMs`, `heapMin`, `rssi`, `apCl` (phones on its own network), `relays` (one bit per relay), `alarms`, `task0`, `task1`, `relaysMs`, `core0Ms`

How to read it:

- **at**: the step of the module's loop that was running: *program messages*, *the web page*, *own network DNS*, *serial monitor*, *IO0 button*, *sensors and relays*, *hydraulics*, *flow and rate*, *messages out*, *Wi-Fi watch*, *litres to flash*, *a restart*, *resting*, or *between passes* (in the ESP32's own code, after a pass of the loop).
  - *resting* (0.10.27) is where the loop spends nearly all its time: it sleeps 1 ms after each pass, so the other tasks get time. It says nothing about the cause.
  - Up to 0.10.26 that rest was inside the web server, so a restart said *at the web page* while no page was being served.
- **flow N/s +M in T ms**: N flow pulses in the last whole second, and M pulses counted after the loop's last pass, the last of them T ms after its start (0.10.27).
  - A huge M with *interrupts stuck* means a flood of pulses on the flow wire: noise from a valve or the pump, a flow cable next to a valve cable, a missing 1N4007.
  - Tens of pulses in a ms or two, with the pulses at only a few Hz before, are a burst of noise on the wire as the chip stopped: an electrical cause.
- **heap min**: the least free memory since the start. Under about 20 kB points at memory.
- **dBm**: the tractor network's signal (0 when the module was on its own network only).
- **task0, task1** (0.10.19, *a task stuck* only): the task each half of the chip was running when the watchdog fired. Also in the events (`before: the watchdog found core 0 (Wi-Fi) on 'wifi', core 1 (loop) on 'loopTask'`) and after *Last start* (*Wi-Fi core on wifi*).
  - The watchdog watches core 0 only, the half that runs the Wi-Fi. The module's own loop runs on core 1, so *at* names where the loop happened to be, not the cause; a small *+M* after the flow pulses shows the loop was still running.
  - `task0` is the task found on core 0 when the watchdog fired, nearly always the one that held it: *wifi* (the radio), *tiT* (the network: TCP/IP), *async_udp* (the DNS of its own network), *mdns* (its name on the network), *ipc0* (a flash write from the other half), *sys_evt* (Wi-Fi events).
- **relaysMs** (0.10.20): how many ms before the loop's last pass the relays last changed (`null`: not since the start). A few tens of ms points at the supply: the valve coils letting go, or the pump. Also in the events: `before: last relay change 30 ms, core 0 idle +0 ms (from the loop's last pass)`.
- **core0Ms** (0.10.20): when core 0, the Wi-Fi half, was last idle, from the loop's last pass.
  - About 0: the whole chip stopped at once (the supply, a crash).
  - Positive, a second or more: the loop stood still while the Wi-Fi half went on.
  - About −5000: the Wi-Fi half had no idle moment for 5 s (*a task stuck*).

After a power on, or a restart asked for, there is nothing to say: `before` is `null`.

**The chip's code** (0.10.27). The chip keeps its own reset code. It shows in the events (`start: watchdog (other) (chip code 16); …`) and in the report (`startCode`). It matters for *watchdog (other)*, the RTC watchdog, which ESP-IDF arms only at two moments:

- **9**: a restart began and the chip did not start again within 1 s.
  - A restart begins after a crash (a new crash record), when one was asked for (*at* *a restart*, also by the program before an update), or by the brownout detector when the supply falls under 2.43 V.
  - With neither of the first two it was the supply, still too low to start again: *power dip (restart stuck)*.
  - With a crash record that is not new (an old one, or a crash just like it) it can't tell: *power dip or crash (restart stuck)*.
- **16**: the crash handler was stuck for 10 s, or the start for 9 s. It stays *watchdog (other)*.

Other codes: 1 a power on (or the EN button), 12 a restart that went well (asked for, after a crash, a watchdog or a brownout).

**The crash record** (0.10.20). After a crash, the task watchdog's too, the chip writes in a flash area of its own the task that crashed, where in the program, and the calls that led there (ESP-IDF's core dump). A restart, a power cut and a program update keep it; the next crash writes over it. The module reads it at each start:

- the *Crash record* row on the Module tab: *none*, or *new, task async_udp, Task watchdog got triggered… (this program)*
- in the events, at the start after the crash only: `crash record, new: task 'async_udp' (this program), …` and `crash record: at 0x400d1234, from 0x400d5678 …`
- in the report, as `crash` in the status: `new`, `damaged`, `task`, `why` (the chip's words), `pc` (where), `bt` (the calls, the latest first), `prog` (the fingerprint of the program that crashed), `same` (this program or an older one); `null` when there is none

How to read it:

- **pc** and **bt** are addresses in the program. The `.elf` file of that version's compile turns them into the file and the line (`xtensa-esp32-elf-addr2line -pfiaC -e Sprayer_ESP32.ino.elf 0x400d1234`): send the report, Claude keeps the `.elf` of each version.
- **same** `false`: an older program wrote it, before an update.
- **damaged**: the chip stopped while writing it, as when the supply goes right after a crash. It is new once, and known again by its bytes (0.10.35; by its size alone before, so a second damaged record of the same size read as the one before and the start said *power dip or crash*).
- *watchdog (other)* writes no record of its own. It is the chip's own watchdog, which ESP-IDF arms only while the chip restarts or starts, so that restart did not finish. A new record at that start says a crash came first; none points at the supply.

### Sections with no relay

**Sections with no relay** never spray, while the program paints them as sprayed. That is a section of the boom (the tool's sections from PGN 235), or one the program asks for, that no relay follows.

The module says so:

- the page shows the sections in red (*Sections 7-8 have no relay*), with red dashes around them
- the log has a line
- the program's screen shows *Sprayer: sections 7-8 have no relay* (PGN 221): when it starts, when it changes, and every 60 s while the program asks for one of them
  - The screen takes 60 characters. A text that does not fit goes without the place to put it right, then with fewer sections and *...* after the last whole one: *Sprayer: sections 2, 4, 6, 8, 10, 12, ... have no relay* (0.10.41). The page shows them all.
- another tool with another number of sections (PGN 235) starts the count again: the sections of the tool before are not kept (0.10.41)

The usual causes:

- AgOpenWeb's pin config as it comes (pins 7–8 empty, see *Setup*)
- two relays on one section
- more sections than relays

### Other modules on the network

**Other modules on the network.** A module hears the program, but never the other modules: they all send to the program. So a second module left at IP .123 too, as every module comes (a front sprayer with a seed drill module, say), went unsaid: the program, the AiO page and a web card reach only one of the two at that address.

Now every module says "I am here" at 1 Hz to the other modules (PGN 180, on its own UDP port 8890, so the program, AgIO, the AiO module and the XIAO's WiFi bridge never see it; the layout is in the [seed drill's README](../../Seeder/Seeder_ESP32/README.md#pgn-180-i-am-here)). With another module heard:

- the Module tab lists it under *Other modules*: its name, what it is and its IP;
- the same IP: the Spraying tab says so in red, the log has a line, and the program's screen shows *Sprayer: same IP .123, change one: Seeder-91D0*: when it starts, when it ends, when the program comes back, and every 60 s while it lasts. The end is said once the screen was shown the warning, also when it came while the program was away (a tablet asleep). The screen's message is cut at 60 characters, so what to do comes first and the names last: the Module tab lists every module whole.
- the screen shows one message at a time, each in place of the one before. When another of the module's messages (a [section with no relay](#sections-with-no-relay), an alarm, the note at the start) takes the screen from the warning before its 10 s are up, the warning is sent again once that message has had its seconds (0.10.35; it waited for its next repeat, up to a minute). Under an alarm that lasts, which is itself sent again every 10 s, the warning keeps its 60 s and does not take the screen from the alarm.

**Every module on the tractor needs this firmware** (0.10.24 or later on the sprayer, and the other modules' firmware of the same day). A module with an older one sends no "I am here": it is not listed, and nothing is said about it, even at the same IP. If the module cannot open its UDP port 8890 when it starts, its log says so and it tries again every second.

A module silent for 5 s is forgotten. A sprayer and a seed drill module on the same sections is no mistake: only the IP is compared.

On the [XIAO's WiFi](#no-router-on-the-tractor) (no router) the message reaches the other modules only if the XIAO passes it on between them. If it does not, nothing is said there, never a false alarm.

### The events in AgOpenWeb's day log

The page shows the module's last 12 events. Every event also goes to renatorgr/AgOpenWeb, which writes it in its own log, so a whole day is kept there and a bug report has it.

- Nothing to set.
- Each event is one UDP datagram to port **9991** of the computer AgOpenWeb runs on (the address its hello comes from).
- When AgOpenWeb comes (back), the events still kept here go again, the start of the module included. AgOpenWeb leaves out the ones it has.
- Not on the WiFi of the AiO board's XIAO: it passes the program's own messages only.

The datagram is text, its fields parted by tabs: `AOWLOG`, `1`, `Sprayer`, the event's number since the start, the time now and the time of the event (ms since the start), the event.

### The web page

Its **own Wi-Fi network** is always on:

- Join `Sprayer-xxxx` (password `agopengps`) with a phone and the page opens by itself.
- Or go to `http://192.168.4.1/`. With the program subnet 192.168.4 it is `http://192.168.40.1/` ([No router on the tractor](#no-router-on-the-tractor)).

On the tractor network the same page is at `http://192.168.5.123/` or `http://sprayer.local/`. The module announces it by mDNS, so AgOpenWeb's web cards (⚙ › **Search the network**) list it by name in a second.

It has four tabs:

- **Spraying**:
  - the rate in L/ha against the target: green within 10 %, orange outside
  - the pressure, and the pressure that gives the target (or "slow down / speed up to … km/h" when the target needs a pressure outside the limits)
  - the sections and the alarms, the flow alarms with their numbers
  - the highest pressure read, when, and whether the sections were closed, with **Forget** to start it again
  - with a regulating valve set, what the rate control is doing
- **Settings**:
  - target rate, nozzles, pressure limits, flow tolerance
  - [rate control](#rate-control): the regulating valve, automatic on or off, **+** and **−** to move it by hand
  - the section widths received from AgOpenWeb
  - the sensors fitted and their calibration
  - the flow meter test ([Calibrating the flow meter](#calibrating-the-flow-meter))
  - Saving needs the own network's password, so nothing changes by a touch while driving.
- **Module**:
  - the link to AgOpenWeb, the relays, the events
  - the Wi-Fi settings, laid out as on the XIAO page, with *Search for networks*
  - Network names and the module's answers go into the page as text, never as markup: a network name may hold `<` and `>`.
- **Firmware**, as on the Teensy and XIAO pages. See [below](#the-firmware-tab).

Without the board, the page can be tried in the [simulator](https://renatorgr.github.io/Boards/sprayer/), rebuilt from this code on every change.

#### The dot at the top

The dot left of the title is checked at 1 Hz:

- **green**: the module answers the page, and the program talks to it: a PGN 239 in the last 2 s (*program talking*)
- **orange**: the module answers, but the program is silent, so the sections stay closed (*program silent*)
- **red**: no answer from the module (*no answer from the module*). The *Spraying* tab also goes pale: what it shows is the last answer, not the sprayer now (0.10.47)

The same three colours as the Teensy, XIAO and seed drill pages since 0.10.21. Before, red stood for both a silent program and no answer.

### The Firmware tab

One card with:

- the program installed (version, build date)
- the **version on GitHub** (the `Sprayer_ESP32.ino.bin` in this folder), tagged *newer*, *installed* or *older*. It is checked when the page opens, every 6 hours and with *Check now*.
- the two ways to install: **Install from GitHub** and **Install from a file…**
- the progress bar
- **Restart module**, at the bottom of the card

A second card, **Download the report**: the module's state, settings, flow meter tests and events in one `.json` file, to send when something goes wrong. No passwords in it.

The phone or tablet asks GitHub, so it needs internet: open the page over the tractor network, not over the module's own Wi-Fi.

Each install and the restart are confirmed in one box. The box:

- says what the file holds (version, build date, board) against what runs now: newer, the same or older
- asks the own network's password, and checks it with the module **before** the file is downloaded or sent. A wrong one is said at once under the field (*Wrong password: nothing was sent*), and the box stays open to type it again. Before, it was only refused after the whole file had gone up.
- refuses, as soon as it is chosen, a `.bin` for another board, another module's program or the `.merged.bin`, with the reason

### The page's questions and the password

Every question the page asks (save and restart, install a program, the password) opens in a box of the page itself, not a browser pop-up. Inside an AgOpenWeb web card the browser's pop-ups show nothing, so those buttons did nothing there.

- Enter is its OK, but not in an empty password field.
- A held Enter answers nothing: the key that pressed a button cannot also confirm it.
- Enter in the password at the end of *Network settings* saves, as its button does.

The own network's password is typed once:

- Every box that asks for it (Save, *Total back to 0*, *Forget*, **+** and **−** of the rate control, *Restart module*, an install) and the field at the end of *Network settings* offer it again.
- That lasts while the browser tab stays open, also after a reload or a web card closed and opened again.
- It is forgotten when the module refuses it. A new one saved in *Network settings* takes its place.
- A refusal forgets it only when it is the password that request carried: a refusal of an older one (an answer that came after another password was typed) leaves the newer one.
- A password box open when the password kept changes (the other card, a refusal) shows the new one, unless something was typed in the box. One that changed while the box was checking its own is taken when that check ends with no answer, and a box a refusal emptied takes the one the other card keeps after it (0.10.35).
- A box answered with the password the page put in it leaves the one kept as it is; only one typed in the box takes its place (0.10.35: a newer one kept by the other card while the box checked its own was put back to the old one).
- A Save with a new own-network password whose answer is lost (none in 10 s) forgets it: the module may have the new one or the old one, so the next box asks.
- The page open in two web cards of the same tab shares it: each box offers the one typed last in either.

The tabs at the top are 44 px high, with the same 8 px corners as that box's buttons: a size a finger hits on the cab's screen.

## Hardware

| Part | Notes |
|---|---|
| ESP32_Relay_X8 board (303E32DC810) | ESP32-WROOM-32E, 8 × SRD-05VDC relays (10 A), LM2596 on board, **5–30 V DC in** |
| 8 × solenoid valve FPD-270A, one per section | 12 V, 0.3 A, NC, 0.2–8 bar, G1/2 |
| Pressure sensor 0–10 bar | 0.5–4.5 V output, powered at 5 V |
| YF-S201 flow meter | 5 V, about 450 pulses per litre, 1–30 L/min |
| USB-serial adapter (CH340 or FTDI), 3.3 V | Only for the first upload; later updates go over Wi-Fi |
| 3 × 10 kΩ + 1 × 22 kΩ resistors (¼ W) | Dividers for the two sensor signals |
| 8 × 1N4007 diodes | One across each valve ([Wiring](#wiring)) |
| Optional: a motorised regulating valve and a motor driver module | For the module to hold the L/ha by itself ([Rate control](#rate-control)) |

The relays switch **on when the pin is HIGH** (checked with `ESP32_Relay_Test`):
relay 1 = GPIO 32, 2 = 33, 3 = 25, 4 = 26, 5 = 27, 6 = 14, 7 = 12, 8 = 13.

## Pins to solder

Only two pin headers are needed (2.54 mm male pins, soldered from the back):

| Header | Pins | Used for |
|---|---|---|
| 6-pin row `IO0 GND GND RX TX 5V` | all 6 | first upload with the USB-serial adapter, 5 V for the sensors |
| 2 × 10 row from `GND 3V3` to `5V GND` | G34, G35, 3V3, GND, EN | sensors (G34 pressure, G35 flow), reset |

The other 2 × 10 row (G23, G22, G21 …) stays empty, unless a regulating valve's motor driver goes on G21 and G22 ([Rate control](#rate-control)).

## Wiring

[![Wiring of the sprayer module: battery, fuses, master switch, relays, the valves with their diodes, the sensors and their dividers](images/wiring.png)](images/wiring.png)

The ESP32 pins take **3.3 V at most**. Both sensors run on 5 V, so each signal goes
through a divider, **10 kΩ in series** and then a resistor to GND:

- pressure: **10 kΩ to GND** (0.5). 0.5–4.5 V from the sensor becomes 0.25–2.25 V, where
  the ESP32 measures best. The page's calibration has this 0.5 as the divider.
- flow: **22 kΩ to GND** (0.69). A 5 V pulse becomes about 3.4 V, well above the 2.5 V
  the ESP32 needs to see a pulse, even if the meter has its own pull-up resistor.

Both values come in the usual ¼ W resistor kits. With other resistors, put the pressure
divider (to-GND ÷ total) in the page's calibration.

| Connection | Wire |
|---|---|
| Board `DC+` / `GND` (3-pin green terminal) | 12 V from the battery through a **1 A fuse**. Separate feed, not through the master switch |
| Pressure sensor red / black | 5V pin / GND |
| Pressure sensor green (signal) | 10 kΩ → **G34**, and 10 kΩ from G34 to GND |
| YF-S201 red / black | 5V pin / GND |
| YF-S201 yellow (signal) | 10 kΩ → **G35**, and 22 kΩ from G35 to GND |
| Valves | 12 V from the battery, 5 A fuse → master switch → relay COM. Relay NO (open with the relay off) → valve +. Valve − → GND. 1N4007 diode across each valve (stripe to +) |

- Use a separate shielded cable for the sensors, with its own GND wire back to the board.
- All grounds (battery, board, valves) joined together.
- On the tractor, solder the sensor wires or use a latching connector: Dupont jumpers
  come loose with the vibration.
- **The valves go on NO**, with *Invert relay* off in AgOpenWeb (*Machine → Module*; [Setup](#setup), step 5).
  - Relay off, multimeter on beep: COM beeps with NC, not with NO.
  - Then a module with no power, starting or restarting closes every valve.
  - Valves on NC with *Invert relay* on switch the same way with the sections, but every valve opens when the module has no power or restarts.
  - Check: every section off, every valve shut. Then pull the board's 1 A fuse with the master switch on: no valve may open.
- One **1N4007 diode across each valve**, the band (stripe) on the + side, the wire from NO.
  - Fit it at the valve, or in the box from each NO terminal to GND.
  - Without it, a valve gives a voltage spike each time its relay opens. The spikes wear the relay contacts and can restart the module.
  - Reversed, it shorts the 12 V when the relay closes, and the fuse blows.

## The box

<img src="images/box.jpg" width="420" alt="The sprayer module in its box on the sprayer, with numbered parts">

A box as built on the sprayer (photo of 25 Nov 2026). The diodes are not in this photo: the [wiring drawing](#wiring) shows where they go.

1. ESP32_Relay_X8 board, screwed to the box's mounting plate.
2. Power terminal: 12 V in (red) and GND (blue).
3. Brown wire loops carry the 12 V for the valves from relay to relay.
4. Valve wires, with ferrules.
5. The sensor dividers on a small perfboard, with screw terminals for the sensor cable.
6. WAGO 221 lever connectors join the common wires.
7. In-line fuse holder.
8. Clamps at the bottom hold each cable (strain relief).

- A plastic box: Wi-Fi does not get through a metal one.
- The cables come in from the bottom, so water runs off them.

## First upload (USB-serial adapter)

1. Arduino IDE → *File → Preferences → Additional boards manager URLs*:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`.
   *Tools → Board → Boards Manager*: install **esp32 by Espressif Systems**.
2. Board **ESP32 Dev Module**, default partition scheme. No libraries to install.
3. Power the board with 12 V. Adapter jumper on **3.3 V**. Three wires to the 6-pin header:
   - adapter TX → board **RX**
   - adapter RX → board **TX**
   - GND → **GND**
   - Leave the adapter's 5V/VCC unconnected.
4. *Tools → Port*: the adapter's COM port.
5. Hold **IO0**, press and release **EN**, release IO0. Click *Upload*. When it says
   "Hard resetting", press **EN** once.
6. Serial Monitor at **115200**: it prints `Sprayer_ESP32 v0.10.26` and `ready`.

"Failed to connect": TX and RX are probably swapped, or step 5 was skipped.

## Setup

1. **Join the module.** On a phone, join the Wi-Fi network **Sprayer-xxxx**, password **agopengps**. The page opens by itself (or open `http://192.168.4.1/`).
2. **Tractor Wi-Fi.** **Module** tab, card *Network settings*, under *Tractor Wi-Fi network*:
   - Tap *Search for networks*, then the router the tablet uses. That ticks *Join the tractor network*.
   - Type its password.
   - At the end of that card type the own network's password (**agopengps**), then *Save and restart the module*.
   - The header then shows `on <network> as 192.168.5.123`.
3. **Program subnet.** The module and the tablet must be on the same subnet: the first three numbers of the tablet's IP on that network (Wi-Fi settings on the tablet; a Starlink router gives 192.168.1.x, for example).
   - If it is not 192.168.5, type it under *Program network* in the *Network settings* card, then *Save and restart the module*. The header then shows `as 192.168.1.123`.
   - In AgOpenWeb set the module subnet to the same three numbers.
   - AgOpenWeb can also send its subnet to the module (PGN 201) once it sees it.
4. **Open AgOpenWeb.** The machine module shows up at `<subnet>.123`, and the page's dot turns green (*program talking*).
5. **Relay polarity.** In AgOpenWeb, *Machine → Module*, leave **Invert relay** off for this board (not *Invert relays* in the AutoSteer settings: that is the steering relay). The page's *Module* tab, *AgOpenWeb* card, shows *Output polarity: normal*. If it says *inverted*, switch *Invert relay* off.
6. **Sections.**
   - On the module, relays 1–8 are sections 1–8 by default, so the board is ready for an 8-section boom.
   - But AgOpenWeb sends its own pin config to the module at start and on profile load. Its default is pins 1–6 = sections 1–6, pins 7–8 = none.
   - So in AgOpenWeb set *Tool → sections* to the number of sections on the boom (8, each 1 m wide).
   - And set *Machine → Pin config* pins 7 and 8 to *Section 7* and *Section 8*. Without that, relays 7 and 8 never open.
   - A relay that is not a section can be the hydraulic lift or the tramline instead.
   - The page's *Relays* card shows what each relay does.
7. **Sensors fitted.** In *Settings → Sensors*, tick *Pressure sensor fitted* and *Flow meter fitted* for the sensors on the machine (both on the sprayer, ticked by default), then *Save*.
   - The page only shows the readings and calibration fields of the sensors ticked.
   - An unticked sensor reads 0 (its pin floats without it).
   - With **neither ticked** the rate and pressure go away, and the module stops sending PGN 160 and 161. Then AgOpenWeb's sprayer strip and the AiO module page's *Sprayer (PGN 160)* card do not show. The sections still reach them in the hello reply.
8. **Section widths.** *Settings → Sections from AgOpenWeb* should say *8 sections of 1.00 m*.
   - AgOpenWeb sends them (PGN 235) when it starts and when a tool profile is saved or loaded. The module keeps them.
   - If it says *not received yet*, save the tool profile in AgOpenWeb with the module on the network.
   - Without them there is no L/ha.
9. **Spraying settings.** In *Settings → Spraying*, type:
   - the target rate (L/ha)
   - the nozzle spacing (0.5 m: 2 nozzles per 1 m section)
   - one nozzle's flow at a pressure, from the nozzle chart
   - the minimum and maximum pressure and the flow tolerance
   - then *Save*.

   These used to be in AgOpenWeb (*Machine → Sprayer*). With this module AgOpenWeb hides them and shows what the module sends.

### Later program updates

On the page's **Firmware** tab:

- **Install from GitHub** when the version there is tagged *newer*: the page downloads `Sprayer_ESP32.ino.bin` from this folder on GitHub and sends it to the module.
- Or *Sketch → Export compiled binary* in the Arduino IDE, then **Install from a file…** (`Sprayer_ESP32.ino.bin` in the sketch folder, not the `.merged.bin`), and *Install* in the box that says what the file holds.

The page knows which version is on GitHub from the `.bin` itself: its version, board and build date, published in `firmware.json` with the simulator. So after a code change, export the binary again and put the new `.bin` files on GitHub with the code. Otherwise the page keeps offering the older program.

## No router on the tractor

Since 0.10.15 the module also works on a tractor with no router. The tablet is then on the Wi-Fi of the AiO board's XIAO, with its WiFi bridge on (the XIAO program's README, *Section modules on the XIAO's WiFi*).

**Not tried on a real module yet.** The harness (`Tests/ESP32_Modules`) plays it with a pretend XIAO, late and lost packets included.

1. On the module's page, *Network settings*, under *Tractor Wi-Fi network*:
   - Join the **XIAO's network** (`XIAO-xxxx`) with its password.
   - Keep the *Program subnet* as it is (**192.168.5**). With its bridge on, the XIAO's network has the AiO module's numbers (the XIAO program's README, *The XIAO's network numbers*).
   - *Save and restart the module*.
2. Open AgOpenWeb on the tablet.
   - The XIAO sends the module a copy of each packet of the program, to the module's own address.
   - It passes the module's packets on to the tablet.
   - The Module tab's *Program* row then says *talking · through the access point (192.168.5.1)*. The events say it too.

The first XIAO program with the bridge (22 Nov 2026, 16:03 UTC) had its network at 192.168.4.x, and the module was set to the subnet 192.168.4. Set it back to 192.168.5.

With the subnet 192.168.4, the module's own network moves from 192.168.4.1 to 192.168.40.1: two networks with the same numbers on one module leave neither working. The page shows the address in use (*Module* card, *Network settings*).

While the XIAO's copies come:

- The module sends to the XIAO only, not to everyone on the network.
- The program's own packets "to everyone" are left alone. A Wi-Fi access point holds those back, and they arrive late beside the copies: an old section state after a newer one would switch a relay back for a moment. The *Messages* row counts them (*late broadcasts left alone*).
- When the copies stop (the XIAO restarts, its bridge is switched off), every section closes within 2 s, as with any lost link. A second later the module listens to everyone again.

The same goes for a tablet whose **own hotspot** is the tractor network. The program is then at `<subnet>.1`, and the module answers that address only.

From the tablet, on the XIAO's network, the page is at its usual address, `http://192.168.5.123/`.

## Bench test (before the tractor, no water)

1. Only the board, valves disconnected. With the program closed the relay LEDs must be
   **off**.
2. Join the tractor network (Setup above). In AgOpenWeb turn sections on from the screen:
   each relay should click and its LED light up, and the page shows them green.
3. Switch the tablet's Wi-Fi off: all relays switch off within 2 seconds, the page says
   *program silent, sections closed*.
4. Blow through the flow meter: the flow on the page goes above 0.
5. Press on the pressure sensor's connector pins with nothing attached: the sensor
   voltage shown should sit near 0.5 V (0 bar).

## Calibrating the flow meter

The page does the test: *Settings → Flow meter test* (shown with the flow meter ticked as fitted). **Start** asks for the own network's password; Stop, Cancel and the two saves go with that one, so Stop stops when it is pressed.

1. Press **Start**. The module notes the time (the phone's clock) and counts every pulse the meter gives from then on, with the sections open or closed.
2. Let a volume you can measure go through the meter. The card shows the pulses, the time, the flow and the average pressure while it runs.
3. Press **Stop** and type the litres measured.
4. The card shows the new pulses per litre (pulses ÷ litres), how far that is from the value in use, and the average flow and pressure.
5. **Use this value** puts it in use. **Keep the test only** leaves the value in use as it is.

A YF-S201 gives a different number of pulses per litre at each flow, so a value is right near the flow it was measured at:

- **Tank test** (the one to use): the tractor parked on level ground, the tank filled with water to a mark. Spray about 100 L with every section open at the working pressure, then fill the tank to the mark again from 20 L cans and count the litres.
- **Bucket test** (quick, to compare): one section into a 10 to 20 L bucket. It is far below the working flow, so its value is not the one for the field.

The card warns when a test is poor: under 1 L/min on average (less than the meter measures well), under 5 L measured, or a result more than 25 % away from the value in use (check the litres typed).

While a test runs, the pulses per litre can't be changed in the *Sensors* card (a test counts under one value); the card's other settings can. The card sends the pulses per litre only when that field was changed: a page left open with an older value does not put it back over a test's value, and its field follows the value in use.

**Use this value** is written to the module's memory (flash) in four steps, each checked: the test as kept, the value in use, that value marked as a test's, the test marked as used. If flash refuses a write the card says so in red, with what was kept, and never *done*. A power cut between two steps leaves at worst a test listed as *not used* whose value is in use: never a test listed as used with another value in use.

Every test saved is kept in flash, used or not: its time, pulses, seconds, litres, average pressure, result and the value in use before it. The ten newest are listed on the card, and are in the report file (*Firmware* tab, **Download the report**: `flowtests`). The events say each result. A test that is running is lost at a restart; *Cancel* drops it. *Total back to 0* during a test does not change what the test counts.

For other programs: `POST /api/flowtest` with `do=start` (`at=` the time as text), `stop`, `cancel` or `save` (`litres=`, `use=1` to put the result in use); `GET /api/flowtests` lists the tests kept; `/api/status` has the test running in `ft` (`tested`: the value in use is the one a test put there; any value typed since is not, the same number typed back too). `POST /api/calib` takes `ppl` only when it is to change: with none the value in use stays, and a change is refused while a test runs.

## Rate control

From 0.10.39 the module can hold the L/ha at the target by itself, by moving a **motorised regulating valve**.

- It is **off, with no valve, as the module comes**. A sprayer whose pressure is set by hand works as before.
- Not yet run on a sprayer: tested in `Tests/ESP32_Modules` (a pretend sprayer with a pretend valve) and in the page's simulator.

### The valve and what drives it

The valve is a motorised regulating valve with a two-wire 12 V motor. Check these in its leaflet before wiring:

- 12 V one way round turns it one way, the other way round turns it back.
- With no voltage it stays where it is.
- At each end it stops by itself.
- Its travel time, end to end (often 7 or 14 s). It goes on the page.

It sets the pressure by letting part of the pump's flow go back to the tank. The sprayer's own spring relief valve stays where it is: an electric valve is not a safety valve.

The motor is switched by two outputs of the module. There are two ways:

| | A motor driver on the board's two valve pins | Two spare relays |
|---|---|---|
| For | a boom that uses all 8 relays | a board with two relays to spare |
| Part | an H-bridge motor driver module: 12 V, 1 A or more, inputs that work at 3.3 V and are held at GND when nothing drives them (a DRV8871 module, for one) | none |
| Signal | **G21** → 1 kΩ → `IN1`, **G22** → 1 kΩ → `IN2`, GND → GND | none |
| Power | the valves' 12 V (after the master switch and the 5 A fuse) → the driver's power input | relay A: COM → motor wire 1, NO → that same 12 V, NC → GND. Relay B: the same, with motor wire 2 |
| Motor | the driver's two outputs → the motor's two wires | see above |
| On the page | *Raises the rate*: `pin G21`, *Lowers it*: `pin G22` | the two relays |
| Wear | none | every pulse is a relay switching |

- G21 and G22 are on the board's second 2 × 10 header (the row with G23, G22, G21). They are LOW from the module's start, with or without a valve.
- The 12 V for the valve comes **after the master switch**: with the switch off the valve cannot move, whatever the module does.
- A driver whose inputs float (an L298N module, for one) can turn the motor while the module starts: add 10 kΩ from each input to GND.
- With relays: both off, or both on, and both motor wires are at the same level, so the motor stands still. No state shorts the 12 V.
  - Fit a two-way suppressor across the motor's two wires (a bidirectional TVS diode such as P6KE22CA). A plain diode will not do here: the voltage changes round.
  - A relay that is the valve's is the valve's alone: it is no longer a section, and *Invert relay* does not change it.
  - Relays are fine for a trial. For seasons of spraying use the driver: the control can send a pulse every second or two while the speed changes.
- A plain ESP32 with relay modules has no valve pins: use two of its relays (or see `VALVE_PIN` at the top of `Sprayer_ESP32.ino`).

### Setting it up

1. **Calibrate the flow meter** first ([Calibrating the flow meter](#calibrating-the-flow-meter)): the control holds what the flow meter says.
2. *Settings → Spraying*: the target rate, the nozzle values, and the **minimum and maximum pressure**. The control never goes past them. Keep the maximum well below what the section valves and the hoses take.
3. *Settings → Rate control*: choose what raises and what lowers, type the valve's travel time, **Save**. Leave *Automatic* unticked.
4. **The direction test.** Pump on, at the working engine speed. Press **+ Raise 0.3 s** a few times: the pressure must go up. **− Lower** must bring it down.
   - If + lowers it, swap the two choices and save.
   - + does nothing at the maximum pressure.
   - **+** and **−** are for setting up: they work with the sections closed and without the program. Only a restart or a program update stops one, and the pressure limits. With the valve on relays, the Relays card shows its relay on for that moment.
5. Tick **Automatic**, **Save**. The Spraying tab now has a line under the sections: *Rate control: on target (rate +1 %)*.

*Automatic* is refused, with the reason, without a valve, without a target rate, or without the sensor it follows.

### How it works

At 1 Hz, while spraying:

- needed L/min = target (L/ha) × km/h × open width (m) ÷ 600
- that is compared with the flow meter. With *Follow the pressure and the nozzle chart* ticked it is compared with what the open nozzles give at the pressure read: for a sprayer with no flow meter.
- Within *Hold within* (3 % as it comes): nothing moves.
- Outside it: one pulse towards the target, longer for a bigger error, from 0.08 to 1 s. After a pulse shorter than a second it looks again a second later, when the flow has settled.
- *Response* (5 as it comes) makes the pulses longer or shorter. Lower it if the rate swings round the target; raise it if it takes long to get there.

**The valve stands still** (and a pulse under way is cut within 50 ms) while:

- the program is silent, the master switch is off, or every section is closed
- the module is restarting or a program update is running (cut by the chip's timer: an upload holds the module's loop)
- the sections changed less than 2 s ago or since the pulse began (closed and open again within a second too, 0.10.45), or the tractor is below 1 km/h
- there is no target rate, no section widths, or the sensor it follows is missing or unplugged
- it follows the flow meter and its pulses per litre were just changed, until the first flow by them (up to a second, 0.10.48)
- it follows the flow meter, a maximum pressure is set and the pressure sensor is ticked but unplugged (0.10.45): nothing would stop the valve at the maximum. With no pressure sensor on the sprayer, untick it in Settings
- there is no pressure (under 0.3 bar) or no flow (under 0.5 L/min) with a section open: the pump is off, and winding the valve up would give a burst when it starts
- the chip gave no timer for the valve's pulses or for the pressure reads (it should never happen): the page says *no timer from the chip (restart the module)*

The Spraying tab says which: *Rate control: waiting, every section is closed*.

**Limits:**

- Never a pulse up within 3 % of the maximum pressure, never down that near the minimum. A pulse under way is cut the moment the pressure gets there (the pressure as read at 200 Hz, not the smoothed one). The same timer of the chip that reads [the highest pressure](#the-highest-pressure) does it, so a module busy sending a page still cuts it.
- Above the maximum pressure it lowers, whatever the rate says.
  - If the pressure goes **up** 0.3 bar while it lowers there, that pulse is cut; twice in a row and the control stops as for the wrong way (below). With the two outputs the wrong way round, the flow alone would only tell a bar or two later.
- A pulse is ended by a timer of the chip, not by the module's loop: a module busy sending a page cannot leave the motor running. The loop looks as well: a pulse still on 0.1 s after its end is ended there, with a line in the events (it should never be seen).
- Without a pressure sensor there are no pressure limits: only the valve's own ends and the relief valve.

**What it says when it cannot do it:**

| On the page | When | What it does |
|---|---|---|
| *at the maximum pressure: slow down* | the rate is low and the pressure is at the maximum | waits; in the events and on the program's screen (*rate low at the maximum pressure, slow down*), once a minute at most |
| *at the minimum pressure: speed up* | the rate is high and the pressure is at the minimum | the same (*rate high at the minimum pressure, speed up*) |
| *the valve is at its end* | its motor ran one way for one and a half travel times (pulses cut short count only what they ran, 0.10.45; also those cut at a pressure limit, 0.10.48) and the rate is still off | stops pushing that way; a message on the program's screen |
| *the flow falls while the valve raises* | raising, and the flow went down 15 % | stops raising until the sections close and open again; a message. Tank empty, pump slower, or the valve wired the other way round |
| *stopped, the valve moves the wrong way* | lowering, and the flow went **up** 15 %, or the pressure went up twice above the maximum | stops for good, until its settings are saved again, also through a restart (kept in flash); a message. Swap the two choices |

For other programs: `POST /api/rc` with `on`, `up`, `down` (0 none, 1–8 a relay, 9 and 10 the valve pins), `by` (0 flow, 1 pressure), `band`, `gain`, `travel`; `POST /api/rc/move` with `dir=up` or `down`; `/api/status` has it in `rc` (`state` 0 no valve, 1 off, 2 waiting with `why`, 3 on target, 4 raising, 5 lowering, 6 and 7 at a pressure limit, 8 at its end, 9 flow falling, 10 wrong way).

## Forgotten Wi-Fi password

Hold the **IO0** button for 5 seconds while the board is running:

- The Wi-Fi settings go back to the defaults (`Sprayer-xxxx`, `agopengps`, no tractor network) and the board restarts.
- The program's config and the calibration stay.

The same from the Serial Monitor: `wifi-reset`.

## Messages

| PGN | Direction | What |
|---|---|---|
| 239 | program → module | sections 1–16 (bytes 11–12), hydraulic lift (7), tramline (8), geo stop (9), speed (6, km/h × 10) |
| 229 | program → module | sections 1–64 (bytes 5–12, 8 per byte, section 1 = byte 5 bit 0), sent with every 239 when the tool has more than 16 sections. The relays here follow sections 1–16 only (the program's pin config) |
| 238 | program → module | machine config: raise / lower time, lift enable, byte 8 bit 0 = outputs inverted. Saved |
| 235 | program → module | section dimensions: widths of sections 1–16 in cm (uint16, bytes 5–36), number of sections (37). For the L/ha. Saved |
| 236 | program → module | 24 output functions: 1–16 section, 17 lift lower, 18 lift raise, 19 tramline right, 20 tramline left, 21 geo stop. Saved |
| 201 | program → module | subnet; the module restarts as `<subnet>.123` (or the last number set on the page). Saved. Not taken, with a line in the events: a subnet that starts with 0, 127 or 224 and above, and any subnet while the module is restarting |
| 200 → 123 | hello / reply | reply carries the sections 1–16 really open (bytes 5–6) |
| 202 → 203 | scan / reply | the module's IP |
| 237 | module → program | every 200 ms, in the layout of the AgOpenGPS AiO v26 firmware: sections 1–16 open (5–6), lift (7: 0 off, 1 down, 2 up), tramline (8), geo stop (9), status (10: bit 0 = the program's PGN 239 still arrives) |
| 160 | module → program | at 1 Hz, only with a sensor ticked: pressure (bar × 100), flow (L/min × 100), total (L × 10, uint32), master switch, sections open 1–8 (byte 14) and 9–16 (byte 15). See `Docs/PGN.md` of the AgOpenWeb fork, which reads byte 14 |
| 161 | module → program | right after each 160: ISOBUS process data, 8 bytes per value (table below) |
| 221 | module → program | the text message the program shows on its screen, as the AiO Teensy sends it. When it is sent: [below](#pgn-221-the-text-message) |
| 180 | module → other modules | at 1 Hz, on UDP 8890 only: "I am here" ([Other modules on the network](#other-modules-on-the-network)) |

All messages:

- header `0x80 0x81`
- source `0x7B` from the module
- checksum = sum of the bytes from the source byte to the one before the checksum

The module only accepts messages with a right checksum from source `0x7F` (the program), and on UDP 8890 the other modules' PGN 180 (source `0x7B`).

### PGN 221, the text message

Byte 5 is the seconds to show, byte 6 the colour (0 warning, 1 normal), the text from byte 7 (60 bytes at most).

The module sends it:

- when a section has no relay (*Sections with no relay* in [How it works](#how-it-works))
- when another module has the sprayer's IP (*Other modules on the network* in [How it works](#how-it-works))
- when an alarm comes on or goes off, and every 10 s while one is on; the flow alarms with their numbers when they fit, and how high the pressure went once a high pressure alarm is over ([Rate and alarms](#rate-and-alarms))
- once after a start nobody asked for (*Why the module started* in [How it works](#how-it-works))
- when the rate control cannot do it: the valve at its end, the flow falling while it raises, the valve moving the wrong way ([Rate control](#rate-control))

The official AgOpenWeb shows it. The fork has the alarms from 161 as well.

### PGN 161, ISOBUS process data

As the Process Data Message of ISO 11783-10, which the AgOpenGPS ISOBUS group proposes for modules ("ISOBUS Data Everywhere").

Each value is 8 bytes, little-endian:

- byte 0: command 3 (*value*) in bits 0–3, and the element number's bits 0–3 in bits 4–7
- byte 1: the element number's bits 4–11
- bytes 2–3: the DDI
- bytes 4–7: the value (int32)

Element 0 = the sprayer, element 1 = its boom.

A value that is not known (sensor not fitted, tractor stopped, no target) is left out of that message.

| DDI | What | Unit (value = ) | Element | Sent |
|---|---|---|---|---|
| 194 | actual pressure | 0.1 Pa (bar × 1 000 000) | 1 | pressure sensor fitted |
| 37 | actual flow | mm³/s (L/min × 16 667) | 1 | flow meter fitted |
| 351 | total volume | ml | 0 | flow meter fitted |
| 141 | actual work state (master switch) | 1 on, 0 off | 1 | always |
| 161 | actual condensed work state, sections 1–16 | 2 bits per section: 01 open, 00 closed, 11 not there | 1 | always |
| 2 | actual rate | 0.01 mm³/m² (L/ha × 10 000) | 1 | while there is an L/ha ([Rate and alarms](#rate-and-alarms)): moving, widths known, flow meter fitted, a section open for a quarter of the second or more |
| 1 | target rate | 0.01 mm³/m² (L/ha × 10 000) | 1 | target set |
| 193 | pressure that gives the target now | 0.1 Pa | 1 | moving with a target |
| 195 / 196 | minimum / maximum pressure | 0.1 Pa | 1 | when set |
| 57344 | sprayer alarms (proprietary DDI): 1 low pressure, 2 high pressure, 4 flow too low, 8 flow too high, 16 flow with the sections off | bits | 1 | always |

## A separate ESP32 with relay modules

The same program runs on a plain ESP32 dev module (30 or 38 pins) with one or two relay modules, for up to **16 relays**.

At the top of `Sprayer_ESP32.ino` set `#define BOARD BOARD_DEVKIT`. Then:

| | ESP32_Relay_X8 board | ESP32 dev module + relay modules |
|---|---|---|
| Relay pins | 32, 33, 25, 26, 27, 14, 12, 13 | 4, 5, 13, 14, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33 (relay 1 first; shorten the list to the relays you have) |
| Relay closes when the pin is | HIGH (`RELAY_ON_HIGH 1`) | LOW on the usual optocoupled modules (`RELAY_ON_HIGH 0`); set 1 for a module with high-trigger jumpers |
| LED | GPIO 23 | GPIO 2 (the blue LED) |
| Sensors | G34 pressure (10k / 10k), G35 flow (10k / 22k) | the same pins and dividers |
| Power | 5–30 V DC on the board | 5 V to the dev module's `5V`/`VIN` pin from an LM2596; the relay module's `JD-VCC` from the same 5 V (jumper off), its `VCC` from the ESP32's 3V3, GND to GND |

Wiring the relay module:

- `IN1`…`IN16` to the pins above, in order
- one common GND
- the 12 V for the valves goes through the master switch to the relays' COM, as on the X8 board

**Which relays are sections** is decided by the program, not by the module:

- In its pin config, every pin marked *Section n* makes relay n open with section n.
  - AgOpenGPS: *Machine → Pin config*, default pins 1–16 = sections 1–16.
  - AgOpenWeb: *Machine → Pin config*, default pins 1–6 = sections 1–6.
- The page's *Relays* card shows the result ("16 relays, 8 of them sections").
- A relay that is not a section can be the hydraulic lift or the tramline, or one of the regulating valve's two ([Rate control](#rate-control)).
- The AgOpenWeb sprayer strip shows the first 8 sections. The module reports all 16 (PGN 160 byte 15, PGN 161 DDI 161).

If a relay module closes on HIGH instead of LOW, either set `RELAY_ON_HIGH 1` or switch on *Invert relay* in the program (AgOpenWeb: *Machine → Module*). The page's *Output polarity* line says which pin level the module is using.

## Notes

- **0.10.42**: from Sourcery's review of an older pull request (#47), done as Renato chose on 6 Dec 2026: the sections close 2 s after the program's last message also while the loop is held ([Safety](#safety)).
  - Only the loop closed them. A page sent over a weak Wi-Fi can hold the loop for seconds, and the sections stayed open that long with the program silent.
  - A timer of the chip (`esp_timer`, every 50 ms) closes them 2.1 s after the last message when the loop has not. The loop and the timer take turns at the relays (a lock): the timer never waits for it, and tries again 50 ms later.
  - The litres and the area of that held time end where the sections closed, so its L/ha is the real one.
  - Tested in `Tests/ESP32_Modules`: new scenarios *loop-held-relays-off*, *loop-held-lock-busy*, *no-cut-off-timer*; *sprayer-rate-steady* checks that every section is closed at the end of its 6 s hold, and the flow of that time. Each of them fails on the program without the timer.
  - Not yet tried on the sprayer.
- **0.10.41**: from Sourcery's reviews of older pull requests, each point checked against today's program first.
  - **Relays at power on.** The relay pins were driven before the saved settings were read. With the program's *relay active high* kept from before (a dev module whose relay boards close on HIGH), every relay stayed closed from power on until the Wi-Fi and the page had started. The settings are read first now.
  - **Relays before a restart.** With a restart on its way (a program installed, *Restart module*, the network settings saved, a subnet from the program) no relay is switched on any more. An install opens every relay as it starts; the program's next message closed them again for the half second before the restart.
  - **Subnet and IP** ([On the network](#on-the-network)). A subnet no module can be on is refused on the page and not taken from the program (PGN 201), with a line in the events: saved, the module started at an address nothing reaches. A subnet from the program is not taken either while the module is restarting with what the page just saved. The page refuses the last numbers 126 and 130.
  - **Tractor network.** Its name may hold letters with accents and other alphabets (1 to 32 bytes): a name picked from *Search for networks* was refused. *Not joined* says *that network asks for a password*, or *that network takes no password, or another kind*, when the name was heard but its security does not fit what was typed (it said *no network of that name in range*).
  - **[Sections with no relay](#sections-with-no-relay).** A long list ends in *...* after a whole number, on the screen and in the events: it was cut in the middle of a number, and the screen's text lost its end. Another number of sections from the program starts the highest section asked for again: the sections of the tool before stayed *no relay* until a restart.
  - **What it was doing before** ([Why the module started](#why-the-module-started)). A restart within the module's first second no longer reads *heap min 0 kB*. The last relay change is noted where the relays are written: noted at the loop's next look, up to 50 ms later, a reset in between said *none*.
  - **The litres applied.** *Total back to 0* first counts the flow pulses that came since the last second: they went into the new total a second later (*0.0 L* read *0.2 L* while spraying). The litres kept in flash are rounded into an unsigned number (the old rounding did not fit above 21 million litres).
  - **The page.**
    - The Network card's subnet and last number follow a value changed elsewhere (the program, another page) unless they were edited here: a page left open sent the old subnet back with its next Save.
    - *Search for networks*, *Check now* and an install's two downloads give up after a time and say so (8 s, 20 s, 3 min). A connection that stopped answering left *searching…* or the busy state until the page was opened again.
    - With the whole file sent and no answer from the module, the page says the module may be restarting with the new program. It said *The current firmware keeps running*, which it cannot know then.
    - The first tab keeps what follows the `?` in the address.
    - A number field holding only a dot is refused (it read as 0). The Spraying card says that a nozzle spacing of 0 means no flow alarm, and when a flow alarm comes after the sections change.
  - Tested in `Tests/ESP32_Modules`: new scenarios *devkit-active-high-start*, *no-relay-closes-before-restart*, *subnet-from-program-no-network*, *wifi-password-left-out*, *wifi-name-with-accents*, *no-relay-list-too-long*, *fewer-sections-after-more*, *sprayer-restart-record-right-away*, *sprayer-total-reset-while-spraying*; *page-typos* types the new refusals; the *no relay* and Wi-Fi reason checks look at the events and at the screen (or the status) apart.
  - Not yet tried on the sprayer.
- **0.10.40**: from Sourcery's review of the flow meter test ([Calibrating the flow meter](#calibrating-the-flow-meter)).
  - *Use this value* wrote the list of tests first and the value in use after, and looked at neither write: a power cut between the two left a test listed as used with the old value in use. Now four checked writes in an order that never leaves that, and a refused write is told on the card.
  - A page left open since before a test still had the old pulses per litre in its field, and saving its *Sensors* card put that back. The card now sends the value only when the field was changed, and the field follows the value in use.
  - The pulses per litre could be changed in the *Sensors* card while a test ran, which also moved the gap that tells noise from water in the middle of the count. Refused now.
  - A value typed within 0.1 of a test's was still told as the test's (`tested` in `/api/status`). Now only the very value the test saved, and not after any change by hand.
  - A status answer asked before Start or Stop was answered could put the older test state back on the card for a second.
  - Tested in `Tests/ESP32_Modules`: *sprayer-flow-test* types litres of its own (the rig's flow and time) and holds the result to pulses ÷ litres; new scenario *sprayer-flow-test-flash* (flash that takes none, one, two or three of the four writes, then a restart).
- **0.10.39**: [rate control](#rate-control), for when a motorised regulating valve is fitted. Off, with no valve, as the module comes.
  - New file `zRateControl.ino`; a *Rate control* card on the Settings tab; `rc` in the status; relays 106 *Rate +* and 107 *Rate −* on the Relays card when the valve is on relays.
  - The sprayer it was written for uses all 8 relays, so the board's spare pins G21 and G22 can drive a motor driver for the valve.
  - Tested in `Tests/ESP32_Modules`: *sprayer-rate-control* (it reaches the target and stays, other speeds, sections closing, the program silent), *-all-relays*, *-limits* (the maximum pressure, the pump off, the module busy in the middle of a pulse, also with a valve quicker than the page was told: 6.9 bar was reached for a 6 bar maximum before the timer cut it), *-tank-empty*, *sprayer-rate-valve-swapped*, *sprayer-rate-control-wrong-set-up*.
  - From Sourcery's review of it, before it was merged:
    - A pulse is cut in its middle by everything that makes the control wait: half the boom closing, the tractor stopping, the pump stopping (the motor ran 0.8 s to 1.2 s on before).
    - A stop for the wrong way is kept in flash: after a restart the control does not start again on the same wiring (it pushed 3 s more). Wired the wrong way round near the maximum pressure it stops within two pulses (6.8 bar at most for a 6 bar maximum; it went to the valve's 8 bar).
    - A program update that begins in the middle of a pulse stops the valve at once. The valve's outputs, *Automatic* and what it follows are saved as one value. Without the chip's timer for the pressure reads the valve is left alone.
    - The program's screen says *slow down* or *speed up* at a pressure limit. The Relays card shows the valve's relay on during a pulse.
  - Not yet run on a sprayer. The valve's wiring (two wires, stops by itself at its ends) is from the usual valves of this kind: check the leaflet of the one fitted.
- **0.10.36**: from Sourcery's reviews of 0.10.31 and 0.10.34 ([Rate and alarms](#rate-and-alarms)).
  - The highest pressure is read by a timer of the chip, so a module held for a moment does not miss a short rise (it read 3.0 bar for a 60 ms rise to 6.8 in a 300 ms hold). The loop's own reads and the timer's take turns.
  - How high the pressure went is told when its alarm is over with another alarm still on, and it is kept until the program is there to hear it. Two alarms' results waiting: the higher.
  - A new pressure calibration starts the highest pressure again. A high pressure alarm it ends says so (it said *it reached 0.0 bar*).
  - The timer's read waits for a read of the loop's to end (it was dropped: a rise of 40 ms with every read colliding read 3.0 bar for 6.6). The page gets the highest pressure, its time and *sections closed* of one moment.
  - After the module was held for seconds, the next L/ha is the new second's (331 L/ha was shown for a real 480 after the speed halved in a 6 s hold).
  - The flow meter ticked again while spraying: the L/ha starts from that moment (it showed 24 L/ha for a real 240 for two seconds).
  - New pulses per litre saved: the L/ha's litres up to that moment are worked out with the old value too. A moment that began or ended below 1 km/h counts as stopped.
  - Tested in `Tests/ESP32_Modules`: more cases in *sprayer-pressure-peak* and *sprayer-rate-steady*, scenario *sprayer-pressure-result-told*.
- **0.10.35**: from Sourcery's reviews of 0.10.28 and 0.10.29, and of the warning about another module.
  - The page ([The page's questions and the password](#the-pages-questions-and-the-password)). A password box answered with the password the page put in it no longer puts it back as the one kept: a newer one saved in the other card while the box checked its own was lost. A box whose check ended with no answer, or whose password was refused, takes the one the other card kept meanwhile; one typed in the box stays.
  - The program's screen ([Other modules on the network](#other-modules-on-the-network)). The *same IP* warning that another message of the module took the screen from before its 10 s were up goes again once that message has had its seconds, where it waited for its next repeat.
  - A damaged crash record is known by its bytes, not by its size alone ([Why the module started](#why-the-module-started)): a second one of the same size is new, and that start says *crash (restart stuck)*. A damaged one kept by an older program is not told as new after the update.
  - Tested in `Tests/ESP32_Modules` (*sprayer-power-dip*: a second damaged record, and one kept by the program before; the screen's lines in *two-seeders-sections-after-ip* and *two-seeders-no-relay-after-ip*), the password box in a browser. Not yet run on the sprayer.
- **0.10.34**: from Sourcery's review of 0.10.30 ([Rate and alarms](#rate-and-alarms)).
  - The litres are those of the same moments as the area. Litres that came while the tractor was nearly stopped, or while the module was busy, went on the area of the other moments (282 L/ha shown for a real 240).
  - The time the module was busy has the width the relays had then, not the one set when it is back; and the flow is right after any wait, also one over 5 s.
  - New pulses per litre saved on the page: the pulses that came before count with the old value, and the noise gap follows at once.
  - Tested in `Tests/ESP32_Modules`: more cases in *sprayer-rate-steady*, the noise pulses of *sprayer-flow-noise* 300 µs apart (and 600 µs: counted), scenario *sprayer-calibration-while-spraying*.
- **0.10.33**: the flow meter test ([Calibrating the flow meter](#calibrating-the-flow-meter)). The page counts the pulses for litres measured by hand and works out the pulses per litre, where the page only told how to do the sum by hand; the value in use (424) came from estimates of the tank. Every test is kept in flash. Tested in `Tests/ESP32_Modules` (scenario *sprayer-flow-test*). Not yet run on the sprayer.
- **0.10.31**: from the field reports of 4 Dec 2026 ([Rate and alarms](#rate-and-alarms)).
  - The pressure with the sections closed read 7.0-7.6 bar, on section valves made for 8 bar. That is the smoothed pressure; the page now keeps the highest read as well.
  - *Flow too low* came on 72 times in the afternoon and nothing said by how much. The alarms now carry the flow and the flow expected.
  - Nothing changes in when an alarm comes on.
  - Tested in `Tests/ESP32_Modules` (scenarios *sprayer-pressure-peak* and *sprayer-alarm-numbers*).
- **0.10.30**: from the field reports of 4 Dec 2026 ([Rate and alarms](#rate-and-alarms)).
  - The L/ha jumped for a second or two after each section change. It is now the litres over the area covered in the same time.
  - A loop that came late (the page being sent over a weak Wi-Fi) read too much flow for that second: the flow is now the litres over the time really passed.
  - 44 pulses came on the flow wire within 1-2 ms as the module restarted: such bursts are left out and counted as noise.
  - Tested in `Tests/ESP32_Modules` (scenarios *sprayer-rate-steady* and *sprayer-flow-noise*; both fail on 0.10.29).
- **0.10.29**: from Sourcery's review of 0.10.27 ([Why the module started](#why-the-module-started)).
  - A stuck restart (code 9) with no new crash record and no restart asked for said *power dip* also when a crash record was kept. A crash just like the one before (the same task, place and calls) writes the same record, which does not read as new, so it now says *power dip or crash (restart stuck)*; with no crash record at all it is still *power dip*.
  - A restart asked for by the program before an update (0.10.20-0.10.26, the record's older layout) that got stuck said *power dip*: the step *a restart* is read from that layout too, so it says *restart asked (then stuck)*.
  - A new crash record, a damaged one too, still says *crash*: only the crash handler writes one. Code 16 stays *watchdog (other)*.
  - Tested in `Tests/ESP32_Modules` (scenario *sprayer-power-dip*).
- **0.10.28**: only the page, from Sourcery's review of 0.10.25-27 ([The web page](#the-web-page)). A refusal is compared with the password the refused request carried, not with the one kept when it went: a newer one kept meanwhile stays. A password box left open while the other card changes the password, or a refusal forgets it, shows the new one (not if something was typed in it). A Save, or any other setting sent, with no answer in 10 s is *no answer*: a request that never ended kept the page waiting.
- **0.10.27**: on 4 Dec 2026 at 16:33 and 17:53 the module restarted by *watchdog (other)*, *at the web page*.
  - Both times the tractor was turning by hand at full lock at the end of a pass, the sections closed 4 s and 16 s before.
  - There was no crash record. The whole chip stopped at once (*core 0 idle +2 ms*), with 44 flow pulses after the loop's last pass where they came at 2 Hz before: a burst of noise on the wire. It was back on the network in about 3 s.
  - *at the web page* was the loop's rest: the web server slept 1 ms there while no page was asked for. The loop now rests in a step of its own, *resting*.
  - A restart by the RTC watchdog now says which moment it was, from the chip's own code (*The chip's code* in [Why the module started](#why-the-module-started)): *power dip (restart stuck)* when the supply was the cause.
  - The last flow pulse's time is kept too (*+44 in 1.0 ms*).
  - Tested in `Tests/ESP32_Modules` (scenario *sprayer-power-dip*).
- **0.10.26**: from Sourcery's review of 0.10.24 ([Other modules on the network](#other-modules-on-the-network)). The end of the same-IP warning is sent once the screen was shown it, also when it came while the program was away: it was lost then, and the screen kept the warning. The screen's text puts what to do before the names (*same IP .123, change one: ...*), as a long name cut the end. The UDP port for the other modules is opened again every second if it could not be at the start, with a line in the log.
- **0.10.25**: only the page, from Sourcery's review of the same code on the seed drill page. The password is forgotten on a refusal only while it is still the one sent; a Save with a new own-network password and no answer forgets it; each box reads it again from the tab (another card of the page may have changed it); the settings read is given up after 8 s and asked again at the next status answer (it was never asked again after a failed first try).
- **0.10.24**: the sprayer and the seed drill modules hear each other: a second module at the same IP is said ([Other modules on the network](#other-modules-on-the-network)). Tested in `Tests/ESP32_Modules` (scenario *sprayer-and-seeder-same-ip*). Not yet run on the sprayer.
- **0.10.23**: on 22 Nov 2026 the litres applied went up at the end of a job with every section closed.
  - No tap was open: the water ran back through the flow meter to the tank when the pump slowed, with the hoses at 6-7 bar, and the module counted it as applied.
  - Now the litres count only while a section is open and for 3 s after (*The litres applied* in [How it works](#how-it-works)).
  - Tested in `Tests/ESP32_Modules` (scenario *sprayer-litres-sections-closed*): a minute of water running back adds no litres; the alarm comes on and the pulses still count.
- **0.10.21**: only the page. Its [dot at the top](#the-dot-at-the-top) is orange when the module answers but the program is silent (it was red, as with no answer), as on the Teensy, XIAO and seed drill pages.
- **0.10.19**: on 23 Nov 2026 at 15:17, 16:22 and 16:28 the module restarted with *watchdog: a task stuck*.
  - At 16:28 it was *at the web page* with *flow 262/s +1*: the loop was running, so the half of the chip that runs the Wi-Fi was the one stuck for 5 s.
  - Now the watchdog keeps the task each half was running (`task0`, `task1` in *What it was doing before*), so the next restart names the part of the Wi-Fi that held it.
  - Tested in `Tests/ESP32_Modules` (scenario *sprayer-restart-says-before*): the bench calls the program's watchdog hook with the Wi-Fi task on core 0.
- **0.10.18**: on 23 Nov 2026 at 11:58 the module restarted by itself in the middle of a job, the third time in two days. *watchdog* was all it could say.
  - The litres were kept (0.10.16), so the job went on.
  - Now it names the watchdog and keeps what it was doing (*What it was doing before* in [Why the module started](#why-the-module-started)), to find the cause the next time.
  - Tested in `Tests/ESP32_Modules` (scenario *sprayer-restart-says-before*): the bench keeps that memory through a restart and clears it at a power cut.
- **0.10.17**: only words on the page. On the XIAO's WiFi the subnet stays as it is (192.168.5), since the XIAO's network takes the AiO module's numbers with its bridge on.
- **0.10.16**: on 22 Nov 2026 the litres applied went back to 0 in the middle of a job.
  - The sections were put On by hand in some turns, and nothing was restarted by hand.
  - The count lived in RAM only, and nothing but a start of the module (or *Total back to 0*) clears it. So the module had started again by itself, and did not say why.
  - Now the litres are kept (*The litres applied* in [How it works](#how-it-works)) and the module says why it started.
  - A restart by itself while many valves switch points at the supply: a drop of the 12 V (a thin or long cable, a bad crimp or fuse holder), or the valves' spikes (a 1N4007 missing or reversed).
- **0.10.15**: a tractor with no router ([No router on the tractor](#no-router-on-the-tractor)).
  - With the program subnet 192.168.4 the own network is at 192.168.40.1.
  - Packets of the program that come from the network's own address (`<subnet>.1`: the XIAO's WiFi bridge, or a tablet's hotspot) are answered to that address only.
  - The same packets arriving late "to everyone" are left alone and counted.
- **0.10.14**:
  - A pressure sensor ticked on the page that reads under 0.3 V for 3 s is not there (a 0.5–4.5 V sensor gives 0.5 V at 0 bar). The page, the log and the program's screen say *pressure sensor unplugged?* instead of *low pressure 0.0 bar*, which read like a pump problem.
  - On the ESP32_Relay_X8, whose relays close one way only, *relay active high* ticked in the program (every valve open with no section asked) is said on the program's screen every 10 s. Not on a dev module, where some relay modules do close on HIGH.
- **0.10.13**:
  - The page says why the tractor network was not joined (*the password looks wrong*, *no network of that name in range*, *the signal was lost*), and the log says it once.
  - The module's name takes only letters, digits and `-` (a space made `http://my sprayer.local/` unreachable).
  - A program update that holds the other module's program is refused by the module itself, not only by the page.
  - A program update that breaks off half way (the phone's Wi-Fi lost) is let go, and the events say so (0.10.45). It was left open: the rate control waited for it until a restart, and the next update failed once.
  - The hydraulic lift's raise and lower times go by the clock (0.10.45): a page that held the module's loop made them longer by that time (2 s was 2.9 s).
  - After a silence of the program the lift, the tramline and the geo stop wait for its next whole message (PGN 239). The sections' own message (PGN 229) coming first put the old ones on again.
  - Rate control stopped for the wrong way and the flash did not take it: the events say that it holds only until a restart (0.10.45).
  - The lift's relay also opens at its time while a page holds the module's loop: the chip's own timer ends it (0.10.45). It stayed closed until the module was free, or 2 s after the program's last message.
  - The regulating valve's two relays are off from the first moment of a start (0.10.45). With the outputs inverted in the program both were on until the rate control started.
  - The two pressure limits are kept as a pair (0.10.45): the power cut in the middle of a save could leave a new minimum (8 bar) over an old maximum (6 bar), and both alarms on.
  - *Total back to 0* says so when the module's memory does not take it, and it is tried again (0.10.45). The old litres came back at the next start, with nothing said.
  - The page says so when the memory does not keep what was saved (network, sensors, rate settings, rate control), and the events too (0.10.46). It said *saved*, and the old values came back at the next start. Every value is looked at: a nearly full memory can keep the numbers and refuse a name. Found by the harness's random user.
  - Network settings not kept whole are put back as they were, and a new subnet from the program that was not kept no longer restarts the module (0.10.46).
  - Each card's save sends only what was changed on it, and the module keeps the rest (0.10.47). A page left open on a phone since before a change put its old values back with the next Save: the maximum pressure, the automatic rate control switched on again.
  - The litres of a flow meter test go to the test the page showed (0.10.47). With that one cancelled and another run from a second page while the question was open, they were divided into the other test's pulses.
  - An answer of the module that stops half way counts as none after 5 s (0.10.47). The page waited for it, with the last pressure and rate still shown as if they were now.
  - A message longer than 300 bytes on the module's port, or than 128 on the one for the other modules, has what is past them dropped (0.10.48). Nothing was heard on that port after one: the sections closed 2 s later and stayed closed until the module was started again. None of AgOpenWeb's is that long.
  - The lift, the tramline and the geo stop go off 2 s after the program's last whole message (PGN 239), also while the sections' own message (PGN 229) still comes (0.10.48).
  - A change to a network with no password counts as kept only when the memory took the empty password too (0.10.48). The module restarted with the new name and the old password.
  - The rate control (0.10.48): other nozzles, pulses per litre or section widths set while the valve moves start its judging again. Bigger nozzles typed in while it lowered read as the valve going the wrong way, and it stopped for good. After new pulses per litre it waits for the first flow by them, up to a second.
  - A press of + or − lasts its 0.3 s: the rate control no longer moves the valve its own way in the middle of it (0.10.48).
  - Refused by the tractor's Wi-Fi, or hearing it too weakly (a router that is starting, the edge of its reach), the module tries again every 30 s (0.10.49). The ESP32's own code gives up after some of those, and the module stayed off the network until it was started again. Found by CodeRabbit.
  - Water that runs back through the flow meter is no longer counted as applied while a page holds the module up (0.10.49): the litres end 3 s after the sections close, as with the module free.
  - The regulating valve's two relays, moved to others, are off before the save is written (0.10.49). A relay given to the valve that had a section open stayed on while the memory was written.
- **Fixed in 0.10.12**, found by the module harness (`Tests/ESP32_Modules`):
  - A raise or lower time over 51 s ran short (60 s gave 8.6 s; now up to the 255 s AgOpenWeb allows).
  - The calibration save takes only digits for *Sensors fitted* (`abc` used to save "no sensors").
  - An "outputs inverted" byte in flash other than 0 or 1 reads as normal (7 used to close every relay).
- `USE_MASTER_SWITCH` (top of `Sprayer_ESP32.ino`): set to 1 to read the master switch on **G39** (12 V through 47 kΩ, then 10 kΩ to GND). Off by default: the switch cuts the valves' 12 V in the wiring.
- `LED_PIN` is 23 on the X8 board. If its LED does not blink, that is not the right pin: set it to the right one or to −1.
- The FPD-270A valves and the YF-S201 are plastic and made for water.
  - Rinse with clean water after each job.
  - Fit a filter before the flow meter.
- The seed drill module (`Seeder/Seeder_ESP32`) grew out of this program.
  - The Wi-Fi, the web helpers, the network settings, the PGN handling and the relay driving are the same code in both. They are marked in the sources as `// ==== shared "name"` … `// ==== end shared "name"`.
  - A change to one of those blocks goes in both programs. The "Shared code" check (`.github/scripts/check_shared_blocks.py`) compares them on every pull request.
  - The sensors, the rate and the alarms are this program's own.
- The ISOBUS group of AgOpenGPS is working on a standard way for modules to send such readings (ISOBUS DDIs).
  - PGN 161 follows that proposal. The PGN number itself is this project's choice until the group picks one.
  - The module keeps sending PGN 160 for the AiO module page and older AgOpenWeb builds.
- The page is announced over mDNS in two ways, both under the module's own Wi-Fi name (`Sprayer-xxxx`, "Name on the network" on the Firmware tab), unique to each module:
  - as `_http._tcp`, for the AgOpenWeb fork's **Search the network**
  - as `_aowcard._tcp` with TXT `v=1` and `path=/`, the official AgOpenWeb add-on card announcement (`Docs/ADD_ON_CARDS.md`)
  - The earlier `_aow-ui._tcp` and `GET /aow/status` (0.10.0 and 0.10.1) are gone.

## Credits and licence

| Part | From |
|---|---|
| The machine module's messages: the hello, the scan, the sections, the pin functions, the lift | the AgOpenGPS `Machine_UDP_v5` module by Brian Tee ([AgOpenGPS-Official/Boards](https://github.com/AgOpenGPS-Official/Boards), GPL v3) |
| The layout of PGN 237 | the AgOpenGPS AiO 26 firmware (`MachineProcessor`, [Firmware_Teensy_AiO_26](https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26), GPL v3) |
| The idea of PGN 161 | the proposal of the AgOpenGPS ISOBUS group |
| The add-on card's announcement (`_aowcard._tcp`) | AgOpenWeb ([AgOpenGPS-Official/AgOpenWeb](https://github.com/AgOpenGPS-Official/AgOpenWeb), `Docs/ADD_ON_CARDS.md`) |
| What it runs on: the Arduino core for the ESP32, its libraries and ESP-IDF, inside the compiled `.bin` too | Espressif Systems and contributors ([arduino-esp32](https://github.com/espressif/arduino-esp32), LGPL 2.1; [ESP-IDF](https://github.com/espressif/esp-idf), Apache 2.0, and [what it is made from](https://github.com/espressif/esp-idf/blob/master/docs/en/COPYRIGHT.rst)) |

The rest was written in 2026 by Claude (Anthropic) for renatorgr.

**Licence:** GNU General Public License v3 or later ([`COPYING`](../../Firmware/v4.5_AiO_WEB/COPYING)), WITHOUT ANY WARRANTY.
