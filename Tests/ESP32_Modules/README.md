# ESP32 module harness

Runs the real **Sprayer_ESP32** and **Seeder_ESP32** programs on a PC, with no board.

It plays six kinds of user against them:

- one who sets everything up right;
- one who never sets the module up;
- one who types wrong values;
- one who puts modules, relays or sensors in the wrong place;
- a network that misbehaves;
- and mistakes drawn at random while things break at random.

For each, it checks what the relays really do and whether the module tells the user about the mistake.

It covers all four boards:

- the sprayer on the ESP32_Relay_X8 and on a dev module with relay modules;
- the seed drill on the Relay24_ESP32 and on the KC868-A32.

A full run takes about a minute.

## Changelog

One row per day, in short; the details are in the sections of this file (the links). Older changes are in the git history.

| Date | What changed |
|---|---|
| 2 Jan 2027 | Scenarios: `long-messages`, `network-refuses-a-while`, `open-network-not-kept`, `sprayer-rate-control-by-hand`, `sprayer-litres-*`, `sprayer-calibration-*` ([The users](#the-users)). The pretend network refuses and keeps a message's rest, as real. |
| 1 Jan 2027 | A sixth user: mistakes and failures drawn at random, new ones every night ([The users](#the-users)). Seven scenarios: `settings-not-kept`, `sprayer-rate-control-*`, `sprayer-valve-*`, `sprayer-limits-*`, `lift-with-slow-page`, `program-upload-broken-off`. |
| 31 Dec 2026 | Three scenarios: `loop-held-tablet-off`, `left-on-for-50-days`, `kc868-chip-misses-the-cut-off`; each socket keeps 6 packets, as the chip ([The users](#the-users)). |
| 25 Dec 2026 | Two scenarios: each module's events reach AgOpenWeb's day log (UDP 9991), once each, and again when AgOpenWeb comes back. Rates written in Hz. |
| 6 Dec 2026 | New ([users](#the-users)): relays at power on with *active high*, none closing before a restart, the restart record, the total reset, a silent relay chip, subnets, Wi-Fi password, long *no relay* lists; 4 with the loop held and sections open. 78 in all. |
| 5 Dec 2026 | More in `two-seeders-ip-fixed-first`, `sprayer-power-dip`. New ([users](#the-users)): the sprayer's rate, flow noise, calibration, pressure peak and its result, alarm numbers, 2 on the flow test, 6 on rate control; two seeders after an IP change. 64 in all. |
| 4 Dec 2026 | `sprayer-and-seeder-same-ip`: the warning's end after the program was away, the other module named. `peer-port-busy`. `sprayer-power-dip`: the chip's reset code, a restart stuck 1 s ([The users](#the-users)). 47 scenarios. |
| 2 Dec 2026 | The modules hear each other's "I am here" on UDP 8890, each socket on its own port ([How it works](#how-it-works)). `two-seeders-same-first`, `two-seeders-same-ip`: now a must. `sprayer-and-seeder-same-ip`. 45 scenarios ([The users](#the-users)). |
| 24 Nov 2026 | `install-wrong-password`: a wrong password before an install is refused at once ([The users](#the-users)). `sprayer-litres-sections-closed`: water running back through the meter adds no litres applied. 44 scenarios. |
| 23 Nov 2026 | RTC memory kept through a restart, the crash record in flash, core 0 or the loop held ([How it works](#how-it-works)). `sprayer-restart-says-before`, `sprayer-crash-record`: which watchdog, what the sprayer did before. 42 scenarios. |
| 22 Nov 2026 | No router: a pretend XIAO with its WiFi bridge, and a tablet's hotspot ([How it works](#how-it-works), [The users](#the-users)). `sprayer-litres-kept`: litres kept through a brownout, a power cut and the night. 40 scenarios. |
| 21 Nov 2026 | First version: 33 scenarios for five users on the four boards (87 runs, about 350 checks), a report, and the "Module harness" check on GitHub ([How it works](#how-it-works), [The users](#the-users)). A section with no relay: now a must. |

## Running it

On Linux (or in a cloud session) with a 32-bit capable compiler: the ESP32 is a 32-bit chip, and `int` and `long` must be 32 bits here too.

```sh
sudo apt install g++-multilib        # once
Tests/ESP32_Modules/run.sh           # build everything and run every scenario
Tests/ESP32_Modules/run.sh --only seeder --board seeder-kc868    # some of them
Tests/ESP32_Modules/run.sh --list    # what there is
```

What you get:

- One line per scenario and board: `ok`, `told?` when a mistake goes unsaid, `BUG`, `CRASH`.
- The report in `build/report.md`.
- The exit code is 1 when a check that must hold fails (and is not in `known-bugs.txt`) or a scenario crashes.
- `SANITIZE=0` builds without the memory checks (faster, finds less).

On GitHub the **Module harness** check runs it on every pull request that changes either program. It puts the report in the run's summary and as a download.

## How it works

- `run.sh` joins each program's `.ino` files into one C++ file, as the Arduino IDE does.
  - It builds it once per board (`-DBOARD=1` / `2`) as a library, with the address and undefined-behaviour sanitizers on.
- `fake/` is a pretend ESP32 + Arduino core with only what the two programs use:
  - pins, Wi-Fi, the network cable, UDP, the web server, the flash (Preferences), program updates and the I2C chips;
  - every call lands in a `fake::Device`, so the harness can look at it.
- `harness/bench.*` is the test bench, in steps of 1 ms of pretend time (below).
- Each scenario runs in its own process: a crash, or a memory error the sanitizer catches in the firmware, is a finding for that scenario and the others still run.

### The bench

**The board.** The relays are read from the board itself, never from the program's variables:

- the X8's pins (HIGH closes);
- the dev module's (LOW closes);
- the Relay24's 74HC595 chain bit by bit (with OE held off by its pull-up until the program pulls it low);
- the KC868-A32's four PCF8574 chips (a LOW pin closes).

**AgOpenWeb.**

- PGN 239 at 10 Hz, 229 with it on a tool of more than 16 sections, a hello at 1 Hz.
- On request: 238, 236, 235, 201, 202.
- What the modules send reaches it only when the network lets it through (the same subnet, or to everyone).

**The sprayer.**

- 8 valves of 6 nozzles (1.6 L/min at 3 bar), a pump at 3 bar.
- A 0-10 bar sensor behind the 10k / 10k divider and a 450 pulses/L flow meter.
- Wiring faults: valves on NC contacts, a valve stuck open, sensors missing or swapped.
- Water running back through the flow meter with every valve closed (`backflowLpm`).
- A motorised regulating valve (`regFitted`): its motor on two relays (`regUpRelay`, `regDownRelay`) or on a motor driver on two pins (`regUpPin`, `regDownPin`), 7 s from end to end, the pump's pressure going with it from `regMinBar` to `regMaxBar`. It can be wired the wrong way round (`regSwapped`), and the pump can give part of its pressure (`pumpPart`: a tank running empty). The bench counts how long the motor ran, with the sections closed too, its longest run, its turns, and any moment with both outputs on.

**The network.** The tractor's router (it can be switched off), the cable (it can be pulled out), a static IP or one from the router.

**The modules among themselves.** Each socket of a program listens on its own port (`WiFiUDP::begin`), as on the chip. A module's "I am here" to the other modules (UDP 8890) reaches every module on the router's network, the sender too (an access point may send a broadcast back), and none on the XIAO's WiFi: whether the XIAO passes a broadcast on between its stations is not known.

**The AiO board's XIAO as the tractor network** (`w.useXiao()`, `onXiaoWifi()`): no router, the tablet on the XIAO's WiFi with its WiFi bridge on.

- As the XIAO program does, it sends each packet of AgOpenWeb to every module it has heard in the last 3 s, at once and to that module's own address.
- It passes on to the tablet what a module sends to it.
- The same packet also arrives "to everyone" from the tablet itself, as on a real WiFi access point: late (`w.xiao.lateMs`) and sometimes never (`w.xiao.loseOneIn`).
- The bridge can be off, or stop.
- An own network and a tractor network with the same first three numbers leave the module sending nowhere, as two such networks do on the chip.

**Power and restarts.**

- A restart (asked by the page, by PGN 201, by `ESP.restart()`) loads the program again. So everything in RAM starts fresh while the flash keeps what was saved, as on a board.
- A reset by itself (a brownout, a crash, the watchdog: `Module::resetBy`) does the same. It also sets the chip's own reset code (`esp_rom_get_reset_reason`): a software restart for a crash or the task and interrupt watchdogs, 16 for the RTC watchdog, or the code a scenario gives (9: a restart stuck 1 s). `Device::restartStuck` makes `ESP.restart()` get stuck that way.
- The chip's timers (`esp_timer_create`, `esp_timer_start_once`, `esp_timer_start_periodic`, `esp_timer_stop`) fire at their time at each step, also while `loop()` is held (`Module::loopStuck`), as on the chip, where they run in a task of their own. `Device::timersFail` has none created, `Device::timerFailName` only the one of that name. A lock between tasks (`xSemaphoreTake`) is always free here: there is one thread. `Device::lockBusy` pretends the other task holds it for a moment: a take that does not wait fails, one that waits gets it.
- The loop's 1 ms rest (`vTaskDelay`) and the web server's own (`enableDelay`) are nothing here: a step of the world is one pass of `loop()` and that ms.
- `esp_reset_reason()` gives the program the reason, as the chip does.
- A program's `RTC_NOINIT_ATTR` variable (the sprayer's `lastRun`) is kept through a restart or a reset by itself, and filled with noise at a power cut (`Module::powerOff`), as the chip's RTC memory. The bench finds it by its name in the program. `Device::rtcOlderLayout` has the next start find it written by an older program (a program update): its first 4 bytes, the record's layout number, as given.
- A reset by the task watchdog (`Module::resetBy(ESP_RST_TASK_WDT)`) first calls the program's `esp_task_wdt_isr_user_handler`, as the chip's watchdog interrupt does, with the tasks in `Device::coreTask` (`xTaskGetCurrentTaskHandleForCore`, `pcTaskGetName`).
- The program's idle hook on core 0 (`esp_register_freertos_idle_hook_for_cpu`) is called at each step, before `loop()`. `Module::core0Stuck` stops it (the Wi-Fi half held); `Module::loopStuck` stops `loop()` while core 0 goes on. A start clears both.
- The crash record in flash (`Device::crash`: none, kept or damaged; the task, the chip's words, the program counter, the calls, the program's fingerprint) answers `esp_core_dump_image_check`, `esp_core_dump_get_summary` and `esp_core_dump_get_panic_reason`. It is kept through every start, a power cut too. `esp_app_get_elf_sha256` gives the running program's fingerprint (`Device::appSha`).

## The users

**Careful user**

- `careful-sprayer`, `careful-seeder`: set up right, a field sprayed / sown, the L/ha and the pressure for the target checked against the sprayer, the program going silent, the cable pulled out, a power cycle.
- `careful-on-xiao-wifi`: no router, through the XIAO's WiFi bridge; the subnet kept, sections switched 20 times, a power cycle.
- `careful-on-xiao-wifi-192-168-4`: the AiO itself on 192.168.4; the own network moves to 192.168.40.1.
- `careful-tablet-hotspot`.
- `sprayer-litres-kept`: the module restarts by itself, a brownout, and loses its power mid-job; a new tank; the next morning.
- `sprayer-flow-test`: 424 pulses per litre from an estimate on a meter that gives 450; the flow meter test with every section open, "Total back to 0" in the middle and water running back with the sections closed; the result kept but not used, then used; a test cancelled; a power cut with a test running; ten tests kept; the flow meter unticked. The litres typed are the rig's own (its flow and time), so the result is held to pulses ÷ litres; the *Sensors* card while a test runs (another pulses per litre refused), saved with no pulses per litre (the test's value stays), and a value typed by hand (not a test's, however near).
- `sprayer-flow-test-flash`: *Use this value* while flash takes none, one, two or three of its four writes (`flashWritesLeft` of the pretend chip), then a restart: the page is told, the test is kept from the first write on, and it is never listed as used with another value in use.
- `sprayer-litres-sections-closed`: every section closed and water running back through the flow meter for a minute (the bench's `backflowLpm`): no litres applied, the alarm on the screen, the pulses still counted; then spraying again counts.
- `sprayer-rate-steady`: sections open and close at odd moments while the pump holds its pressure, the loop is held 300 ms, 700 ms and 6 s, the sections change while it is held, and the tractor nearly stops for 400 ms: every L/ha the page shows is within 10 % of the real 240, and the flow is the real one. At the end of the 6 s hold every section is closed (the relays' timer), and the flow of that held time is that of the 2.1 s it sprayed. After a 6 s hold in which the speed halved the next L/ha is the new one; the flow meter unticked and ticked again while spraying.
- `sprayer-flow-noise`: bursts of 44 edges on the flow wire at 1 Hz, 300 µs apart (`isr[35]` called with `Device::usExtra` saying where in the ms), spraying and then with every section closed: the litres, the flow and the L/ha stay the real ones, no *flow with the sections off*, and the page and the events say how many were left out. Both sides of the gap: 20 edges 300 µs apart are one pulse, 600 µs apart are 20; and right after 4500 pulses per litre is saved, 300 µs apart are 20.
- `sprayer-calibration-while-spraying`: new pulses per litre saved three times while water flows: the litres counted are those of each value while it was the saved one.
- `sprayer-pressure-peak`: the regulator holds 7.2 bar with every section closed and the pressure goes to 7.9 bar for 60 ms as the last valve closes (`SprayerRig::closedBar`, `closingBar`, `closingMs`): the alarm says 7.2, the page keeps 7.9 with *sections closed*, the screen and the events say it reached 7.9 once the alarm is over. *Forget* needs the password. One read of noise (`SprayerRig::spike`, 3 ms) is not a pressure; a rise of 40 ms is. A rise of 60 ms while the loop is held for 300 ms is read (a timer of the chip reads it); with no timer the loop reads; a new sensor range starts the highest again. A rise of 40 ms whose every timer read finds the loop reading (`Device::lockBusy`) is read too.
- `sprayer-pressure-result-told`: a high pressure alarm ends while *flow too low* is still on: the screen says it is over and how high it went, and goes on saying the flow alarm. Another ends with the tractor network down: it is told once, when the network is back. Another is ended by unticking the pressure sensor: the events say the settings were changed, not *it reached 0.0 bar*.
- `sprayer-rate-control`: a regulating valve on relays 7 and 8 of a 6-section boom. Nothing moves until it is set up; **+** and **−** on the page; automatic on: from 196 L/ha the rate comes within 5 % of the 240 wanted and stays, at 10 and at 6 km/h too, with two turns of the valve at most; half the boom closed; every section closed and the program silent: the valve stands still. A pulse whose timer is lost (the scenario switches the pretend chip's one-shot timer off in the middle) is ended by the loop 0.1 s late. A stop 200 ms into a pulse of a second (half the boom closing, the tractor stopping, the pump stopping, the tablet off): the motor's time from there is counted. **+** with every section closed and the tablet off moves the valve, the Relays card shows its relay, and a program update beginning in the middle of a press stops it with the loop held.
- `sprayer-rate-control-all-relays` (the X8 board): all 8 relays are the boom's and the valve is on a motor driver on the board's two valve pins. The pins are LOW from the start, the page is told of them, one pin with one relay is refused, the 8 sections still switch, a power cut in the middle of a pulse.
- `sprayer-rate-control-cut-short`: the sections closed for half a second again and again (the valve waits 2 s after each), and twenty pulses the speed, then a knock of the pressure, cuts after 50 ms (not the valve at its end).
- `sprayer-rate-control-by-hand`: − pressed twenty times while the rate control raises (each press lowers for its 0.3 s), and bigger nozzles typed in while it lowers (not the valve going the wrong way).
- `sprayer-valve-on-a-section-s-relay`: the regulating valve moved onto two relays that have sections open (both off before the save is written).
- `sprayer-litres-with-the-loop-held`: every section closed while a slow browser holds the module up and water runs back through the meter (the same litres as a module not held up).
- `sprayer-calibration-while-lowering`: the flow meter's new pulses per litre typed in while it lowers by that flow, at twenty moments of two seconds: not the valve going the wrong way either.
- `sprayer-valve-relays-inverted`: the regulating valve on relays 7 and 8, the outputs inverted in the program, off and on: neither relay comes on in the start.
- `open-network-not-kept`: the tractor network changed to an open one and the empty password refused by the memory: said, no restart.
- `sprayer-limits-cut-short`: other pressure limits saved with the power cut at each of the save's writes in turn: always a pair. Then the litres to 0 with the memory refusing: said, and tried again; and after a save that was only half taken: kept.
- `lift-with-slow-page`: a lower time of 2 s with the loop held for 1.3 s of it, then held over its end; then ended by the timer in the moment the loop writes the relays (`Device::timersAtLock`): not put back on; then the program silent, and only its PGN 229 back: the tramline and the geo stop stay off until a whole PGN 239.
- `sprayer-rate-control-pressure-sensor-off`: the rate followed by the flow meter and the pressure sensor's plug off: the valve stands still, the page says why, and it goes on by itself with the sensor back (before 0.10.45 it went to 8 bar with a 6 bar maximum).
- `sprayer-rate-control-limits`: a target the pump cannot give (it stops at the maximum pressure and says *slow down*, on the program's screen too; a valve at its end is said once), the pump off (the valve is not wound up), and the loop held for 3 s in the middle of a pulse (the pulse still ends on time; with a valve that takes 2 s end to end, not the 7 on the page, the pulse up is cut at the maximum, where it went to 6.9 bar when only the loop looked). Last, the chip gives no timer for the pressure reads (`Device::timerFailName`): the valve is not moved, and the page says why.
- `sprayer-rate-control-tank-empty`: the tank runs empty with the control on: it stops raising and says so; tank filled, sections closed and opened: it carries on.
- `sprayer-alarm-numbers`: nozzles that give less than the chart, then the pump failing too, then every section closed with water running back: the flow alarms carry the flow and the flow expected on the screen and in the events, every message is whole in the 60 characters, and two alarms that do not fit with the numbers are said as before.
- `sprayer-restart-says-before`: the watchdog restarts the module twice (once after a flood of flow pulses), then a power cut: the module names the watchdog and says what it was doing, and says nothing after a power on.
- `sprayer-power-dip`: the sections closed 16 s before, a burst of 44 pulses on the flow wire, then the chip restarts and is stuck 1 s (the chip's code 9): the module says *power dip (restart stuck)*, the burst's time, and not *the web page*. Then the same after a crash (*crash*), after a restart asked for (*restart asked*), with the crash record of before kept (*power dip or crash*), with a damaged record (new once; a second one of the same size is new too; one a program before 0.10.35 kept by its size alone is not), after a restart asked for by the program before an update (`Device::rtcOlderLayout`, *restart asked*), and the crash handler stuck (code 16, *watchdog (other)*).
- `sprayer-crash-record`: the chip resets 30 ms after the relays let go, then with the Wi-Fi half held, then with the loop held: the module says when the relays last changed and when core 0 was last idle. Then the crash records of a crash, of an older program and a damaged one: told once, kept through a restart and a power cut.
- `devkit-active-high-start` (the dev module): relay boards that close on HIGH, and *relay active high* kept from the program before: with the program running and no section asked, no relay closes in any ms of a power cycle, a watchdog reset or *Restart module*, and the sections are followed before and after.
- `sprayer-restart-record-right-away`: the watchdog restarts the module 0.3 s after a start (the record of before has the lowest free memory, not 0 kB), then in the very ms the relays close, with the program's message at five moments of the module's 50 ms round (`Aow::last239`): the record has the relays closed, and that it was just then.
- `sprayer-total-reset-while-spraying`: *Total back to 0* pressed 0.9 s after the module last counted the flow: the total is 0 at once and 0.2 s on it has only the litres since the press.
- `no-relay-closes-before-restart`: with every section asked for, the module's own `.bin` installed from the page, then *Restart module*: from the page's answer to the restart no relay closes again, and after each restart the relays follow the sections.
- `loop-held-relays-off`: every section open and the loop held 6 s (`Module::loopStuck`): the chip's timer closes them all 1.9 to 2.2 s into it, they stay closed, the events say so when the loop is back, and the sections follow the program again. A hold of 1.5 s opens nothing, nor does a loop that looks at the messages only every 0.7 s; the tablet silent and the loop held: closed within 2.2 s.
- `loop-held-lock-busy`: the same with the relays' lock taken (`Device::lockBusy`): the timer does not wait for it, and closes them within 60 ms of the lock being free.
- `no-cut-off-timer`: the chip gives no timer for the cut-off (`Device::timerFailName`): the events say so at the start, the module works, the loop closes the sections 2 s after the tablet goes silent; on the sprayer the flow after a 6 s hold is the real one.
- `kc868-chip-silent-in-held-loop` (the KC868-A32): the loop held and one relay chip stops answering meanwhile: the others are dropped by the timer, the loop says the hold first and the silent chip after, and again when it answers.
- `kc868-chip-misses-the-cut-off` (the KC868-A32): the chip does not answer at the one moment the timer opens the relays, and answers a second later, the loop still held: its relays open within 100 ms.
- `loop-held-tablet-off`: the loop held and the tablet switched off a second later: the messages that waited in the module close no relay when the loop is back. Each socket keeps 6 packets, as the chip does, and drops the later ones (`Device::receive`).
- `left-on-for-50-days`: the module's clock starts again from 0 with the program silent since the first day: no relay closes.
- `kc868-relay-chip-silent-from-start` (the KC868-A32): powered on with one of its four relay chips not answering (`i2cPresent` of the pretend chip): the events say which relays; it answers again, the events say so and the relays follow the sections.

**Module never set up**

- `power-on-quiet`: no relay closes at power-on or across a restart.
- `sprayer-never-set-up`, `seeder-never-set-up`.
- `aow-default-pins`: 8-section boom, AgOpenWeb's pin config as it comes.
- `sensors-ticked-none-fitted`, `no-section-widths`.

**Wrong settings**

- `relay-active-high-ticked`.
- `page-typos`: impossible values on the page.
- `flash-garbage`, `long-lift-times`, `wrong-wifi-password`, `wrong-subnet-from-program`.
- `subnet-from-program-no-network`: the program sends 127.0.0, 0.168.5 and 224.0.1 as the subnet (PGN 201): not taken, the events say so, the module goes on working; then the network settings saved on the page and another subnet from the program 100 ms later, before the restart: the page's save is what the module starts with, and the program's subnet is taken once it is up.
- `wifi-password-left-out`: a tractor network with a password and none typed (the pretend chip's Wi-Fi reason 210): the page says the network asks for one, not *no network of that name*; joined once it is typed; then a password typed for an open network (211).
- `wifi-name-with-accents`: a tractor network named *Trator São João*: saved, joined, and the sections work.
- `sprayer-rate-valve-swapped`: the regulating valve wired the wrong way round and the direction test skipped: the control stops within seconds, below the maximum pressure, and says to swap the two; the stop is kept through a power cut; swapped on the page, it reaches the target. The wrong way round again at 5.6 bar, near the 6 bar maximum: it stops within two pulses over it.
- `sprayer-rate-control-wrong-set-up`: automatic with no valve, the same relay twice, a relay the board has not, no target, no sensor to follow, relays of the boom (those sections are said to have no relay), and *relay active high* ticked (the valve's relays do not follow it).
- `nozzle-flow-typo` (as on 20 Nov), `flow-meter-calibration-typo`, `first-section-past-drill`.
- `xiao-wifi-subnet-forgotten`: on the XIAO's WiFi with the subnet 192.168.4 the first version of the bridge asked for.

**Wrong slots**

- `two-relays-one-section`, `relay-on-missing-section`, `more-sections-than-relays`.
- `no-relay-list-too-long`: 20 sections and a pin config that leaves twelve of them without a relay, in eight pieces: the page has them all, the events' line too, and every text on the screen is whole in its 60 characters, ends in *have no relay* and holds the list whole or whole numbers and *...*.
- `fewer-sections-after-more` (the X8 board): a 12-section boom, then the 8-section tool loaded in the program: sections 9-12 are said to have no relay, then every section has one again, on the page, in the events and on the screen.
- `two-seeders-right`, `two-seeders-same-first`, `two-seeders-same-ip`: two seed drill modules for one wide drill. They must list each other on their pages; a second one left at IP .123 or at "relay 1 = section 1" must be said on both pages and on the screen; set up right, nothing is said, not even when one is switched off.
- `two-seeders-ip-fixed-first`: the second one left at both, then moved to .124: the first module must say its IP is its own again, then, within seconds, that its sections are still on the other one (the screen shows one message at a time).
- `two-seeders-sections-after-ip`, `two-seeders-no-relay-after-ip`: two modules at the same IP, the warning 3 s on the screen when another message takes its place (the second module moved onto the first one's sections; or moved so that a section has no relay): the IP warning must come back once that message has had its 10 s, not a minute later.
- `sprayer-and-seeder-same-ip`: a sprayer and a seed drill module both at .123: both say so, each naming the other; the seed drill moved to .124, the sprayer says its IP is its own again, also when the seed drill moved while AgOpenWeb was away (said when it is back).
- `seeder-fewer-sections`, `seeder-pin-config-19`, `sensors-swapped`.
- `program-upload-broken-off`: the Wi-Fi lost half way through a program update: nothing is left running, the events say so, and the program sent again is taken whole.
- `other-modules-program`: the other module's .bin, a .merged.bin.

**Bad network**

- `network-drops`.
- `network-refuses-a-while`: the router starts again and lets nobody in for 20 s (the ESP32's core stops trying then).
- `garbage-packets`: random bytes, bad checksums, other senders, cut messages.
- `silent-as-it-writes`: the program silent and the loop held up just before it writes the relays: they stay off, as the timer left them.
- `long-messages`: messages of 301 and 1400 bytes on the module's port, 129 and 1400 on the one for the other modules, and empty ones: it works on, and still hears the other module.
- `flood`: PGN 239 at 5000 Hz.
- `uptime-49-days`: the clock wraps round.
- `stale-229`, `program-restarts`.
- `xiao-wifi-late-broadcasts`: the tablet's own packets 1.2 s late, one in three lost, beside the XIAO's copies.
- `xiao-wifi-bridge-stops`.
- `peer-port-busy`: the seed drill module's UDP port for the other modules cannot be opened at its start (`udpBusy` in the pretend chip); its log says so, and it hears the other module once the port opens.

**Mistakes and failures drawn at random** (`random-<n>-`, `harness/user_random.cpp`)

Half a minute of work with 3 to 9 events out of 35 kinds: the network, the power, a held loop, a restart, sections and master, nonsense
and wrong files on the page, a sensor's plug, a relay chip, flash that takes no writes or is nearly full. Which ones, when and for how long come from
the round's number: the same number is always the same round. One sprayer in three has the rate control on.

- Always: a relay is closed only for a section asked for in the last 2.3 s; with nothing wrong the relays follow whatever is done on
  the page; no restart by itself; what the page says is saved is saved; a regulating valve is never turned both ways.
- At the end, with everything put right: the sections work and close, the litres are right, the page's answers are whole.

`run.sh` and the pull requests play rounds 1 to 24, the "Random careless user" check 20000 new ones every night. Many at once, and one
looked at closely: `Tests/tools/random_rounds.sh Tests/ESP32_Modules 1 20000`, `Tests/tools/shrink.py Tests/ESP32_Modules <n> build/random`,
`RANDOM_FIRST=<n> RANDOM_ROUNDS=1 RANDOM_KEEP=2,5 RANDOM_TRACE=30,36`. Its first find: the page said "saved" for settings flash had not taken (`settings-not-kept`).

## The checks

**must**: the module must do this, safely and right.

- For example: the relays follow the sections, everything closes 2 s after the program goes silent, a bad value is refused, no crash.
- A failure is a **bug** and fails the run, unless `known-bugs.txt` lists it.

**tell**: the user made a mistake; does the module say so where the user looks (its page, its log, a PGN 221 text on AgOpenWeb's screen)?

- A failure is reported as **not told** and never fails the run.
- The check looks for a few words (for a section nobody drives: "no relay"), so a new warning should use them, or the check changes with it.

**note**: numbers for the report (the L/ha the module works out, what AgOpenWeb hears).

A check's id is `<scenario>/<key>@<board>`.

- `known-bugs.txt` takes `<scenario>/<key>` (every board) or a full id, with the reason.
- The report says when a listed bug passes again, so its line can come out.

## Adding a scenario

Put it in the `harness/user_*.cpp` of its user:

```cpp
SCENARIO(User::WrongSlots, "my-scenario", "what the user does, in one line", sprayerBoards())
{
    World w;
    Module& m = readyModule(w, board);          // on the tractor network, set up as the careful user does
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    std::string bad;
    const int n = driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 5000, &bad);
    must("relays-follow", n == 0, "relays 1-8 follow sections 1-8", bad);
}
```

A change to what a program sends or saves may need the bench to follow (`harness/bench.cpp`), as the web page simulator does in `Firmware/simulator`.

## What it does not test

- The Teensy firmware (its own harness: `Tests/Teensy_AiO`) and the XIAO program (its own: `Tests/XIAO_ESP32`, with pretend modules).
  - The XIAO here is a pretend one that follows the same rules.
  - The real programs are not run against each other.
  - How late a real WiFi delivers a packet "to everyone" is a chosen number.
- The web pages' own JavaScript (the simulator check does that).
- The radio, the real timing and the ESP32 core itself: the pretend core does what the real one is documented to do, nothing more.
- A message with the right header whose 8-bit checksum matches by chance (once in 256): the AgOpenGPS protocol takes it as real, so the garbage test only sends messages the protocol rejects.
