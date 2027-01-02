# Seeder_ESP32

Section control for the **19-section no-till seed drill**, driven by **AgOpenWeb** or **AgOpenGPS** over the tractor's network.

Each section is one linear actuator, switched by a 12 V DPDT relay. Two boards:

- the **[Relay24_ESP32](../../Relay24_ESP32)** board of this repository (the default): an ESP32 DevKitC on a board with 24 DPDT relays and a network socket, the actuators wired straight to it
- a **KinCony KC868-A32** (ESP32, 32 relays, network socket), each relay switching an external DPDT relay

Version 0.2.34, made from [Sprayer_ESP32](../../Sprayer/Sprayer_ESP32) v0.8 when the seed drill got its own folder. Written from the Relay24_ESP32 design and KinCony's pin list: it has not run on either board yet.

## Changelog

One row per day, in short; the details are in the sections of this file (the links). Older changes are in the git history.

| Date | What changed |
|---|---|
| 2 Jan 2027 | **0.2.33**, **0.2.34**: a long message, or a Wi-Fi that refuses it for a while, no longer leaves the module deaf until a restart. A save of the relays sends only what was changed; the readings go pale with the module silent ([Notes](#notes)). |
| 1 Jan 2027 | **0.2.31**: a program update broken off half way is let go, and the next one goes in at the first try; the lift's times hold with the module busy; the page says when the memory did not keep the settings ([Notes](#notes)). |
| 31 Dec 2026 | **0.2.29**: messages that waited while the module was busy open no row, nor does a module left on for 50 days; a KC868 relay chip that misses the switch-off is tried again ([Safety](#safety)). |
| 25 Dec 2026 | **0.2.28**: the module's events go to [AgOpenWeb's day log](#the-events-in-agopenwebs-day-log) as they happen (UDP 9991): a whole day is kept there, not the last 12 lines. Rates written in Hz. |
| 6 Dec 2026 | **0.2.26**: fixes from Sourcery's reviews of older pull requests: outputs at power on and before a restart, subnets, network names, long [no relay](#sections-with-no-relay) lists ([Notes](#notes)). **0.2.27**: the rows close after 2 s also with the module busy ([Safety](#safety)). |
| 5 Dec 2026 | **0.2.23**-**0.2.25**: a warning about another module that any other message hid comes back seconds after it ([Other modules](#other-modules-on-the-network)); the password kept follows refusals and the other card ([The web page](#the-web-page)). |
| 4 Dec 2026 | **0.2.21**, **0.2.22**: the password kept follows the module's answers ([The web page](#the-web-page)); a warning about another module ends on the screen after the program was away too, and names the module last ([Other modules](#other-modules-on-the-network)). |
| 2 Dec 2026 | **0.2.19**, **0.2.20**: the own network's password is typed once ([The web page](#the-web-page)); a second module at the same IP, or a second seed drill module on the same sections, is said on both pages and on the program's screen ([Other modules on the network](#other-modules-on-the-network)). |
| 24 Nov 2026 | **0.2.18**: an install asks the module for the password before the file is downloaded or sent: a wrong one is said at once in the box, which stays open to type it again ([The web page](#the-web-page)). |
| 23 Nov 2026 | **0.2.17**: the page's [dot at the top](#the-dot-at-the-top) has three colours, as on the sprayer, Teensy and XIAO pages: green = program talking, orange = module answers but the program is silent, red = no answer. |
| 22 Nov 2026 | **0.2.15**, **0.2.16**: on a tractor with no router the module joins the Wi-Fi of the AiO board's XIAO and works through its WiFi bridge, with the subnet it has (192.168.5) ([No router on the tractor](#no-router-on-the-tractor)). |
| 21 Nov 2026 | **0.2.10-0.2.14**: names shown as text; a section with no relay is said ([How it works](#how-it-works)); two harness fixes; Wi-Fi reason, name and program checked; outputs inverted said on screen ([Notes](#notes)). |
| 13 Nov 2026 | **0.2.8**: Enter in the *Network settings* password saves; an empty password or a held Enter answers no question. **0.2.9**: the Firmware tab in one card, and one box that says what a `.bin` holds before it is installed ([How it works](#how-it-works)). |
| 10 Nov 2026 | **0.2.7**: the tabs at the top of the page are 44 px high with 8 px corners, like the buttons of the page's question box: easier to hit on the cab's screen ([How it works](#how-it-works)). |
| 9 Nov 2026 | **0.2.5**: *Sections on the seed drill* (Settings): the Sowing tab shows all before the program asks, relays past them idle. **0.2.6**: questions in the page's own box: the browser's pop-ups show nothing in an AgOpenWeb web card ([How it works](#how-it-works)). |
| 7 Nov 2026 | **0.2.2**: add-on card (`_aowcard._tcp`) under its Wi-Fi name; `_aow-ui` and `/aow/status` gone. **0.2.3**: four tabs as the sprayer's ([How it works](#how-it-works)). **0.2.4**: Module tab: Module card, one Network settings card. Code shared with the sprayer marked ([Notes](#notes)). |
| 2 Nov 2026 | **0.2.1**: the Wi-Fi settings on the page as on the XIAO page, with a search for networks ([Setup](#setup)). |
| 28 Oct 2026 | **0.2**: runs on the [Relay24_ESP32](#hardware-relay24_esp32) board of this repository, now the default; the [KC868-A32](#hardware-kc868-a32) stays as a choice. |
| 27 Oct 2026 | **0.1**: the seed drill part of Sprayer_ESP32 0.8 in its own folder: KC868-A32, 19 sections, no sensors, no PGN 160. **0.1.1**: PGN 237 in the AiO v26 layout, the sections above 16 after it, so the [AiO module page](#what-the-aio-module-page-shows) shows them all. |

## How it works

```
Tablet (AgOpenWeb) ── Wi-Fi ── RUT901 router ── LAN1: AiO v4.5 (192.168.5.126)
                                   └─────────── LAN2: network cable to the seed drill
Relay24_ESP32 (192.168.5.123) ──► DPDT relays 1–19 ──► 19 actuators
   └── own Wi-Fi network "Seeder-xxxx" + web page (phone)
```

### On the network

- The board is the standard AgOpenGPS **machine module**, IP `<subnet>.123`, on the **network cable**. That is 192.168.5.123 until the program, or the page, says otherwise.
  - A subnet no module can be on (the first number 0, 127, or 224 and above) is refused on the page and not taken from the program; the page also refuses the last numbers 126 and 130, the AiO boards' own (0.2.26).
- No Wi-Fi to set up. The page can switch it to the tractor's Wi-Fi instead (with *Search for networks*, as on the XIAO page).
- The page shows network names and the module's answers as text, never as markup: a network name may hold `<` and `>`.
- It speaks the same messages as the official `Machine_UDP_v5` module:
  - sections (PGN 239 for 1–16, PGN 229 for 1–64)
  - machine config (238), pin functions (236), subnet (201)
  - hello (200 → 123) and scan (202 → 203)
- Everything the program sends is kept in flash, so it survives a power cut.

### Relays and sections

- **Relay 1 = section 1, relay 2 = section 2** and so on, up to relay 24 (32 on the KC868-A32).
- The page's *Relay 1 follows section* setting can start the row at another section.
- 0 there gives the relays back to the program's pin config, which only knows sections 1–16.

**Sections on the seed drill** (Settings tab, 19 for this one):

- The Sowing tab draws that many sections from the start, before the program has asked for any. (It used to draw 16 until section 19 was asked for.)
- A relay past the last section does nothing.
- 0 = as many as the program asks for.

### Sections with no relay

**Sections with no relay.** A section that no relay follows never sows, while the program paints it as sown.

The module says so:

- the Sowing tab shows the sections in red, with red dashes around them
- the log has a line
- the program's screen shows *Seed drill: sections 17-19 have no relay* (PGN 221): when it starts, when it changes, and every 60 s while the program asks for one of them
  - The screen takes 60 characters. A text that does not fit goes without the place to put it right, then with fewer sections and *...* after the last whole one: *Seed drill: sections 2, 4, 6, 8, 10, 12, ... have no relay* (0.2.26). The page shows them all.

Which sections count:

- With *Relay 1 follows section* at 0 (the pin config), the module drives the whole drill. So every section of the drill, or asked for, counts (the pin config only knows 1–16).
- With the relays in a row, a second module may drive the other sections. So only a section asked for past *Sections on the seed drill* counts.
- *Relay 1 follows section* past the drill's last section is refused.

### Other modules on the network

**Other modules on the network.** A module hears the program, but never the other modules: they all send to the program. So a second module left as it came went unsaid:

- at IP .123 too: the program, the AiO page and a web card reach only one of the two at that address;
- or a second seed drill module at *Relay 1 follows section* 1: its rows sow with the first module's sections, and the sections after them have no relay.

Now every module says "I am here" at 1 Hz to the other modules ([PGN 180](#pgn-180-i-am-here), on its own UDP port 8890, so the program, AgIO, the AiO module and the XIAO's WiFi bridge never see it). With another module heard:

- the Module tab lists it under *Other modules*: its name, what it is, its IP and, for a seed drill module, the sections its relays follow;
- the same IP: the Sowing tab says so in red, the log has a line, and the program's screen shows *Seed drill: same IP .123, change one: Seeder-91D0*;
- the same sections on two seed drill modules: the Sowing tab, the log, and *Seed drill: see Settings, sections 1-24 also on Seeder-91D0*;
- the sections no relay follows on any of the seed drill modules heard count as [sections with no relay](#sections-with-no-relay), and are said the same way.

On the screen: when it starts, when it ends, when the program comes back, and every 60 s while it lasts. The end is said once the screen was shown the warning, also when it came while the program was away (a tablet asleep). The screen shows one message at a time, each for its seconds (10 for a warning, 3 for its end), each in place of the one before. A warning still in force that another message took the screen from before its 10 s were up (the other warning, an end, a [section with no relay](#sections-with-no-relay), any other message of the module) is shown again once that message has had its seconds, and of two due in the same second the second waits for the first (0.2.23, 0.2.25). Under a message that is itself sent again before its seconds are up, the warning keeps its 60 s. The screen's message is cut at 60 characters, so what to do comes first and the names last: the Module tab lists every module whole. A module silent for 5 s is forgotten, and nothing new is said then: a module switched off is no mistake.

**Every module on the tractor needs this firmware** (seed drill 0.2.20 or later, sprayer 0.10.24 or later). A module with an older one sends no "I am here": it is not listed, and nothing is said about it, even at the same IP. If the module cannot open its UDP port 8890 when it starts, its log says so and it tries again every second.

A sprayer and a seed drill module on the same sections is no mistake: only the IP is compared between them.

On the [XIAO's WiFi](#no-router-on-the-tractor) (no router) the message reaches the other modules only if the XIAO passes it on between them. If it does not, nothing is said there, never a false alarm.

### The events in AgOpenWeb's day log

The page shows the module's last 12 events. Every event also goes to renatorgr/AgOpenWeb, which writes it in its own log, so a whole day is kept there and a bug report has it.

- Nothing to set.
- Each event is one UDP datagram to port **9991** of the computer AgOpenWeb runs on (the address its hello comes from).
- When AgOpenWeb comes (back), the events still kept here go again, the start of the module included. AgOpenWeb leaves out the ones it has.
- Not on the WiFi of the AiO board's XIAO: it passes the program's own messages only.

The datagram is text, its fields parted by tabs: `AOWLOG`, `1`, `Seed drill`, the event's number since the start, the time now and the time of the event (ms since the start), the event.

### Safety

- No message from the program for **2 seconds** (cable pulled, tablet frozen): every relay drops and every row closes.
  - Also while the module is busy (0.2.27). The loop dropped them, and a page sent to a slow browser can hold the loop for seconds. A timer of the chip now looks every 50 ms: with a relay still on 2.1 s after the program's last message, it drops them all itself. When the loop is back the events say so: *loop held: the timer switched the relays off 3.9 s ago, 2.1 s after the last message*.
  - A chip that gives no timer for it says so in the events at the start (*no timer for the relays' cut-off*): the loop alone drops them then, as before 0.2.27.
  - What the program sent while the module was busy counts from when it can have come, not from when the module gets to it (0.2.29). Taken as new, with the program already gone, it lowered the rows again for up to 2 s.
  - KC868-A32: a relay chip that does not answer at that moment is tried again every 50 ms while the module is busy (0.2.29). Its relays stayed as they were until the module was free.
  - A module left powered for 50 days with the program off switches nothing when its clock starts again from 0 (0.2.29): it took the last message for a new one.
- No pressure or flow sensor: no PGN 160 (that is the sprayer's).

### The web page

Its **own Wi-Fi network** is always on:

- Join `Seeder-xxxx` (password `agopengps`) with a phone and the page opens by itself.
- Or go to `http://192.168.4.1/`. With the program subnet 192.168.4 it is `http://192.168.40.1/` ([No router on the tractor](#no-router-on-the-tractor)).

On the tractor network the same page is at `http://192.168.5.123/` or `http://seeder.local/`. The module announces it by mDNS, so AgOpenWeb's web cards (⚙ › **Search the network**) list it by name in a second.

It has four tabs, as the sprayer page:

- **Sowing**: the sections, big enough for the cab
- **Settings**: which section each relay follows
- **Module**: AgOpenWeb, the network and its settings, the events
- **Firmware**:
  - one card with the program installed, the version on GitHub tagged *newer*, *installed* or *older*, *Install from GitHub*, *Install from a file…* and *Restart module*
  - then *Download the report*, a `.json` file to send when something goes wrong

Each install and the restart are confirmed in one box:

- what the file holds against what runs now
- the own network's password. For an install it is checked with the module **before** the file is downloaded or sent: a wrong one is said at once under the field (*Wrong password: nothing was sent*), and the box stays open to type it again.

Every question the page asks (save and restart, install a program, the password) opens in a box of the page itself, not a browser pop-up. Inside an AgOpenWeb web card the browser's pop-ups show nothing, so those buttons did nothing there.

- Enter is its OK, but not in an empty password field.
- A held Enter answers nothing: the key that pressed a button cannot also confirm it.
- Enter in the password at the end of *Network settings* saves, as its button does.

The own network's password is typed once, as on the sprayer page:

- every box that asks for it (*Save* on the Settings tab, *Restart module*, an install) and the field at the end of *Network settings* offer it again;
- while the browser tab stays open, also after a reload or a web card closed and opened again;
- it is forgotten when the module refuses it, and a new one saved in *Network settings* takes its place;
- a refusal forgets it only when it is the password that request carried: a refusal of an older one (an answer that came after another password was typed) leaves the newer one;
- a password box open when the password kept changes (the other card, a refusal) shows the new one, unless something was typed in the box; one that changed while the box was checking its own is taken when that check ends with no answer, and a box a refusal emptied takes the one the other card keeps after it (0.2.25);
- a box answered with the password the page put in it leaves the one kept as it is; only one typed in the box takes its place (0.2.25: a newer one kept by the other card while the box checked its own was put back to the old one);
- a Save with a new own-network password whose answer is lost (none in 10 s) forgets it: the module may have the new one or the old one, so the next box asks;
- the page open in two web cards of the same tab shares it: each box offers the one typed last in either.

The tabs at the top are 44 px high, with the same 8 px corners as that box's buttons: a size a finger hits on the cab's screen.

Without the board, the page can be tried in the [simulator](https://renatorgr.github.io/Boards/seeder/), rebuilt from this code on every change.

#### The dot at the top

The dot left of the title is checked at 1 Hz:

- **green**: the module answers the page, and the program talks to it: a PGN 239 in the last 2 s (*program talking*)
- **orange**: the module answers, but the program is silent, so the sections stay closed (*program silent*)
- **red**: no answer from the module (*no answer from the module*). The first tab also goes pale: what it shows is the last answer, not the seed drill now (0.2.32)

The same three colours as the sprayer, Teensy and XIAO pages since 0.2.17. Before, red stood for both a silent program and no answer.

## Choosing the board

`BOARD` near the top of `Seeder_ESP32.ino`:

| `BOARD` | Board |
|---|---|
| `BOARD_RELAY24` (default) | Relay24_ESP32: 24 relays through 74HC595 shift registers, RTL8201F network chip |
| `BOARD_KC868_A32` | KinCony KC868-A32: 32 relays through PCF8574 chips, LAN8720 network chip |

The page shows the board on the *Module* tab (*Module* card), with the module's name on the network, its uptime and its free memory.

## Hardware: Relay24_ESP32

| Part | Notes |
|---|---|
| [Relay24_ESP32](../../Relay24_ESP32) board | 24 DPDT relays (one per section, they reverse the actuator), RJ45 network socket, 12 V in |
| ESP32 DevKitC V4 (38 pins) | plugged into the board's two sockets |
| 19 × 12 V linear actuator | with end switches inside, or two external end switches each (below) |
| Network cable | from the RUT901's `LAN2` to the board's RJ45 |

How the program drives it (pins in `Seeder_ESP32.ino`, more in the board's README):

**Relays**: three 74HC595 chips in a chain (data GPIO 13, clock GPIO 16, latch GPIO 32).

- The program shifts 24 bits in, relay 24 first, then latches them.
- A high output closes the relay (`RELAY_ON_HIGH 1`).
- The outputs stay off (pull-up on GPIO 4) until the program has cleared the chips at start-up. So no relay clicks while the ESP32 boots.

**Network**: RTL8201F, address 0, MDC GPIO 23, MDIO GPIO 18, reset GPIO 33.

- The chip sends the 50 MHz network clock into **GPIO 0**.
- So once the cable is in use, the DevKitC's **BOOT** button is not read by the program, and it should not be pressed (the network stops while it is held).
- The chip is held in reset before every restart.

## Hardware: KC868-A32

| Part | Notes |
|---|---|
| KinCony KC868-A32 | ESP32, 32 relays (10 A, COM / NO / NC) through four PCF8574 chips (I2C 0x24, 0x25, 0x21, 0x22 on GPIO 15 / 13), LAN8720 network chip, 32 inputs, 4 analog inputs, 12 V in |
| 19 × 12 V DPDT relay (8 pins, with socket) | one per section, to turn the actuator's polarity round |
| 19 × 12 V linear actuator | with end switches inside, or two external end switches each (below) |
| Network cable | from the RUT901's `LAN2` to the KC868-A32 |

The relays close when their PCF8574 pin is **LOW** (`RELAY_ON_HIGH 0`).

## First upload

1. Arduino IDE → *File → Preferences → Additional boards manager URLs*:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`.
   *Tools → Board → Boards Manager*: install **esp32 by Espressif Systems**.
2. Board **ESP32 Dev Module**, default partition scheme. No libraries to install.
3. Open `Seeder_ESP32.ino` (this folder: the Arduino IDE needs the folder and the `.ino` to have the same name). Check the `BOARD` line.
4. Plug it in:
   - Relay24_ESP32: plug the DevKitC's USB socket into the computer (the board can be powered or not).
   - KC868-A32: power it with 12 V and plug its USB socket in, as in KinCony's guide.
   - *Tools → Port*: its COM port. Click *Upload*.
5. Serial Monitor at **115200**: it prints `Seeder_ESP32 v0.2.34` and `ready`.

### Later program updates

Two ways, on the page's *Firmware* tab:

- *Sketch → Export compiled binary* in the Arduino IDE. Then **Install from a file…** (`Seeder_ESP32.ino.bin` from this folder, not the `.merged.bin`) and *Install* in the box that says what the file holds.
- **Install from GitHub**: the phone fetches `Seeder_ESP32.ino.bin` from this folder on `main` and sends it to the module. That works once the file is committed there: the simulator's `build.py` then lists its version, board and build date in `firmware.json`, as it does for the sprayer.

The page refuses a `.bin` of another program, or for the other board, in that box as soon as it is chosen.

## Setup

1. **Network cable.** Plug the network cable into the RUT901's `LAN2` and the board. The page's *Network* card shows *Network cable: connected*.
2. **Program subnet.** The module and the tablet must be on the same subnet (the first three numbers of the tablet's IP). If it is not 192.168.5:
   - set it under *Program network* in the *Network settings* card on the page, then *Save and restart the module*
   - or let AgOpenWeb send it (PGN 201)
3. **Open AgOpenWeb.** The page's dot turns green (*program talking*). Leave **"relay active high" unticked** in its machine settings: the page shows *Output polarity: normal*.
4. **AgOpenWeb**: *Tool Configuration → Tool → Sections*: 19 individual sections with their widths.
   - With more than 16 sections AgOpenWeb sends PGN 229 by itself, and the page shows *Sections 17-64 (PGN 229): now*.
   - The actuators take a few seconds for their stroke, so set *Tool → Timing → Look ahead on / off* to that time.
5. **Page, Settings tab**: *Sections on the seed drill* = 19 (and *Relay 1 follows section* = 1), then *Save*. The Sowing tab shows the 19 sections even before AgOpenWeb has opened one.

## No router on the tractor

Since 0.2.15 the module also works on a tractor with no router. The tablet is then on the Wi-Fi of the AiO board's XIAO, with its WiFi bridge on (the XIAO program's README, *Section modules on the XIAO's WiFi*).

- **Not tried on a real module yet.** The harness (`Tests/ESP32_Modules`) plays it with a pretend XIAO, late and lost packets included.
- With no router there is no network cable to plug in: the module uses the Wi-Fi.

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

## Wiring: Relay24_ESP32

| Connection | Wire |
|---|---|
| `J25` (12 V IN) | 12 V from the tractor through a **2 A fuse**: the board, the ESP32 and the relay coils |
| `J26` / `J27` (12 V ACT A, + and −) | the actuator supply for sections 1–12, fused for the actuators (both ends when several move at once) |
| `J28` / `J29` (12 V ACT B, + and −) | the same for sections 13–24 |
| `J1` … `J24`, pin 1 / pin 2 | actuator *n* red / black (`J1` = section 1) |
| RJ45 | network cable to the RUT901's `LAN2` |

- Relay off = black at +12 V, red at GND = the actuator pulls in = section **closed**.
- Relay on = red at +12 V, black at GND = the actuator pushes out = section **open**.
- So a module that loses power, or hears nothing from the program for 2 s, closes every row.
- An actuator that moves the wrong way: swap its two wires.

## Wiring: KC868-A32, one section

Repeat for sections 1–19 on relays 1–19.

| Connection | Wire |
|---|---|
| KC868-A32 `12V` / `GND` | 12 V from the tractor through a **2 A fuse** |
| KC868 relay *n* `COM` | +12 V (fused) |
| KC868 relay *n* `NO` | coil + of DPDT relay *n*; coil − to GND; a 1N4007 across the coil (stripe to +) |
| DPDT relay *n* `COM1` / `COM2` | actuator *n* red / black |
| DPDT relay *n* `NO1` and `NC2` | +12 V (actuator supply) |
| DPDT relay *n* `NC1` and `NO2` | GND |
| KC868 network socket | network cable to the RUT901's `LAN2` |

- KC868 relay off = DPDT relay off = black at +12 V, red at GND = the actuator pulls in = section **closed**.
- Relay on = red at +12 V, black at GND = the actuator pushes out = section **open**, as on the Relay24_ESP32.

The actuators need their own fused 12 V feed: 19 actuators moving at once draw about 12 A (check the label: some draw 2–3 A each while moving).

## Stopping the actuator at each end

The DPDT relay keeps 12 V on the actuator all the time, in one direction or the other. Something must cut it at each end of the stroke.

**Actuators with end switches inside** (most 12 V linear actuators):

- They stop by themselves at each end. Nothing else to wire.
- The stroke has to suit the seed drill's mechanism, or be matched to it with the lever.
- Fix the actuator to the lever at the point where its whole stroke gives the movement needed (further from the pivot for a longer stroke).

**External end switches**, for an actuator with a longer stroke than needed (say 100 mm instead of 60 mm), or one without switches inside:

- Two roller-lever microswitches per actuator, fixed on the frame and pressed by the moving part at each end.
- Use their **NC** contacts (closed until pressed).
- Rated for direct current above the actuator's current: look for a 30 V DC rating, 5 A or more.

### Wiring the external switches

Both switches go **in series in the red wire**, between the relay (the Relay24_ESP32's terminal pin 1, or the DPDT relay's `COM1`) and the actuator.

Each has a **1N5408 diode across it** (3 A; a 6A10 for actuators over 3 A). The diodes face opposite ways:

```
relay red ──┬── switch OUT (NC) ──┬──┬── switch IN (NC) ──┬── actuator red
            │                     │  │                    │
            └──|<|── diode OUT ───┘  └───|>|── diode IN ──┘
```

| Switch | Opens when | Its diode | Stripe (cathode) towards |
|---|---|---|---|
| OUT | the actuator is fully out (section open) | lets the current through only to pull back in | the relay |
| IN | the actuator is fully in (section closed) | lets the current through only to push out | the actuator |

How it works:

1. Pushing out, the current flows in the red wire from the relay to the actuator.
2. At the far end switch OUT opens, and its diode blocks that direction: the actuator stops.
3. When the relay drops, the current turns round and flows through the diode of switch OUT: the actuator pulls back.
4. A few millimetres later switch OUT closes again.
5. Pulling in, it is the same with switch IN and its diode.

The program, the board and the relays do not change.

Check each actuator on the bench before the field:

- section on from AgOpenWeb: it must push out and stop at switch OUT
- section off: it must pull in and stop at switch IN
- If it does not move away from an end, that diode is the wrong way round.

## Bench test (before the tractor)

1. The board alone, no actuators connected. With the program closed every relay LED must
   be **off** (also while the ESP32 starts).
2. With AgOpenWeb running, turn sections on from the screen: relays 1–19 click, their
   LEDs light, and the page's *Sections* card shows 19 green cells.
3. Pull the network cable: every relay drops within 2 seconds, the page says *program
   silent, sections closed* and *Network cable: no link*.
4. Then one actuator (on the KC868-A32 with its DPDT relay): check the direction
   (on = out = open) and the stops at each end.

## What the AiO module page shows

The AiO v4.5 page's *Machine* tab shows:

- every section the program asks for (PGN 254 for 1–16, PGN 229 above)
- every section the machine modules report open: their PGN 237 (below), as any module in the AiO v26 layout sends it; several modules together

So here it shows the 19 of the seed drill.

The XIAO page reads PGN 254 only, so it shows sections 1–16.

## Forgotten Wi-Fi password

From the Serial Monitor (USB cable, 115200): type `wifi-reset`.

- The Wi-Fi settings go back to the defaults (`Seeder-xxxx`, `agopengps`, network cable) and the board restarts.
- The program's config stays.

The same with the **IO0 / BOOT** button held for 5 seconds while the board runs:

- on the KC868-A32: always
- on the Relay24_ESP32: only while it uses the tractor's Wi-Fi, because with the network cable in use GPIO 0 carries the network clock

## Messages

| PGN | Direction | What |
|---|---|---|
| 239 | program → module | sections 1–16 (bytes 11–12), hydraulic lift (7), tramline (8), geo stop (9), speed (6, km/h × 10) |
| 229 | program → module | sections 1–64 (bytes 5–12, 8 per byte, section 1 = byte 5 bit 0), sent with every 239 when the tool has more than 16 sections |
| 238 | program → module | machine config: raise / lower time, lift enable, byte 8 bit 0 = outputs inverted. Saved |
| 236 | program → module | 24 output functions: 1–16 section, 17 lift lower, 18 lift raise, 19 tramline right, 20 tramline left, 21 geo stop. Saved; used only with *Relay 1 follows section* at 0 |
| 201 | program → module | subnet; the module restarts as `<subnet>.123` (or the last number set on the page). Saved. Not taken, with a line in the events: a subnet that starts with 0, 127 or 224 and above, and any subnet while the module is restarting |
| 200 → 123 | hello / reply | reply carries the sections 1–16 really open (bytes 5–6) |
| 202 → 203 | scan / reply | the module's IP |
| 221 | module → program | the text message the program shows on its screen, as the AiO Teensy sends it: [below](#pgn-221-the-text-message) |
| 237 | module → network | every 200 ms, 14 data bytes in the layout of the AgOpenGPS AiO v26 firmware: [below](#pgn-237-the-sections-open) |
| 180 | module → other modules | at 1 Hz, on UDP 8890 only: "I am here", [below](#pgn-180-i-am-here) |


### PGN 221, the text message

The module sends it when a section has no relay (*Sections with no relay* in [How it works](#how-it-works)).

Byte 5 is the seconds to show, byte 6 the colour (0 warning, 1 normal), the text from byte 7 (60 bytes at most).

### PGN 237, the sections open

Every 200 ms, 14 data bytes, in the layout of the AgOpenGPS AiO v26 firmware:

- sections 1–16 open (5–6)
- lift (7: 0 off, 1 down, 2 up)
- tramline (8)
- geo stop (9)
- status (10: bit 0 = the program's PGN 239 still arrives)
- 0, 0
- then sections 17–64 open (13–18)

The official Machine_UDP_v5 sends 8 bytes of fixed content here. The AiO Teensy reads the sections from it.

### PGN 180, I am here

At 1 Hz, to `<subnet>.255`, UDP port **8890** (the modules' own port: nothing else listens there), from every sprayer and seed drill module of this repository:

- 5: the layout (1)
- 6: what it is (1 sprayer, 2 seed drill)
- 7–12: its chip id (the ESP32's MAC): a module knows its own message, which an access point may send back
- 13–16: its IP
- 17–24: the sections its relays follow (section 1 = byte 17 bit 0)
- 25: n, the length of its name; 26 on: the name (its own Wi-Fi network's, 32 bytes at most)

What a module does with it: [Other modules on the network](#other-modules-on-the-network).

### All messages

All messages:

- header `0x80 0x81`
- source `0x7B` from the module
- checksum = sum of the bytes from the source byte to the one before the checksum

The module only accepts messages with a right checksum from source `0x7F` (the program), and on UDP 8890 the other modules' PGN 180 (source `0x7B`).

## Notes

- **0.2.27**: from Sourcery's review of an older pull request (#47), done as Renato chose on 6 Dec 2026: the relays drop 2 s after the program's last message also while the loop is held ([Safety](#safety)).
  - Only the loop dropped them. A page sent to a slow browser can hold the loop for seconds, and the rows stayed open that long with the program silent.
  - A timer of the chip (`esp_timer`, every 50 ms) drops them 2.1 s after the last message when the loop has not. The loop and the timer take turns at the relays (a lock): the timer never waits for it, and tries again 50 ms later.
  - KC868-A32: the timer writes the relay chips without a line in the events (that task must not write them); a chip that did not answer it is said by the loop once it is back.
  - Tested in `Tests/ESP32_Modules`: new scenarios *loop-held-relays-off*, *loop-held-lock-busy*, *no-cut-off-timer*, *kc868-chip-silent-in-held-loop*. Each of them fails on the program without the timer.
  - Not yet run on a board.
- **0.2.26**: from Sourcery's reviews of older pull requests, each point checked against today's program first.
  - **Outputs at power on.** The outputs were driven before the saved settings were read. With the program's *relay active high* kept from before, every relay stayed closed from power on until the network and the page had started. The settings are read first now.
  - **Outputs before a restart.** With a restart on its way (a program installed, *Restart module*, the network settings saved, a subnet from the program) no relay is switched on any more. An install opens every relay as it starts; the program's next message closed them again for the half second before the restart.
  - **Subnet and IP** ([On the network](#on-the-network)). A subnet no module can be on is refused on the page and not taken from the program (PGN 201), with a line in the events: saved, the module started at an address nothing reaches. A subnet from the program is not taken either while the module is restarting with what the page just saved. The page refuses the last numbers 126 and 130.
  - **Tractor Wi-Fi.** Its name may hold letters with accents and other alphabets (1 to 32 bytes): a name picked from *Search for networks* was refused. *Not joined* says *that network asks for a password*, or *that network takes no password, or another kind*, when the name was heard but its security does not fit what was typed (it said *no network of that name in range*).
  - **[Sections with no relay](#sections-with-no-relay).** A long list ends in *...* after a whole number, on the screen and in the events: it was cut in the middle of a number, and the screen's text lost its end (*Seed drill: sections 17-19 have no relay (AgOpenWeb Pin config)* is 63 characters).
  - **KC868-A32.** A relay chip that does not answer from the very start is said in the events at the first write. Noted quietly at the start, it was never said.
  - **The page.**
    - The Network card's subnet and last number follow a value changed elsewhere (the program, another page) unless they were edited here: a page left open sent the old subnet back with its next Save.
    - *Search for networks*, *Check now* and an install's two downloads give up after a time and say so (8 s, 20 s, 3 min). A connection that stopped answering left *searching…* or the busy state until the page was opened again.
    - With the whole file sent and no answer from the module, the page says the module may be restarting with the new program. It said *The current firmware keeps running*, which it cannot know then.
    - The first tab keeps what follows the `?` in the address.
  - Tested in `Tests/ESP32_Modules`: new scenarios *no-relay-closes-before-restart*, *subnet-from-program-no-network*, *no-relay-list-too-long*, *kc868-relay-chip-silent-from-start*; *page-typos* types the new refusals; the *no relay* checks look at the events and at the screen apart.
  - Not yet run on a board.
- **0.2.25**: from Sourcery's reviews of 0.2.23 and 0.2.24.
  - The program's screen ([Other modules on the network](#other-modules-on-the-network)). 0.2.23 sent a warning again only after the message the same pass sent with it. With the *same IP* warning 3 s old, *see Settings, sections ... also on ...* took its place and the IP warning came back only at its next repeat, up to a minute later; so did either warning after *section 25 has no relay*. Each warning now notes any message sent after it before its 10 s were up, and goes again once that message has had its seconds. The harness checks it (scenarios *two-seeders-sections-after-ip* and *two-seeders-no-relay-after-ip*, which fail on 0.2.24).
  - The page ([The web page](#the-web-page)). A password box answered with the password the page put in it no longer puts it back as the one kept: a newer one saved in the other card while the box checked its own was lost. A box whose check ended with no answer, or whose password was refused, takes the one the other card kept meanwhile; one typed in the box stays. Tried in a browser.
  - Not yet run on a board.

- **0.2.24**: only the page, from Sourcery's review of 0.2.21-22 ([The web page](#the-web-page)). A refusal is compared with the password the refused request carried, not with the one kept when it went: a newer one kept meanwhile stays. A password box left open while the other card changes the password, or a refusal forgets it, shows the new one (not if something was typed in it). A Save, or any other setting sent, with no answer in 10 s is *no answer*: a request that never ended kept the page waiting.

- **0.2.23**: from Sourcery's review of 0.2.22 ([Other modules on the network](#other-modules-on-the-network)). The screen shows one message at a time, each in place of the one before. With a second seed drill module left as it came (the same IP and the same sections), its IP changed: *IP .123 is its own again* took the place of *see Settings, sections ... also on ...*, which came back only at its next repeat, up to a minute later. A warning still in force now goes again once the other message has been seen (3 s after an end, 10 s after a warning), and two warnings due at once go one after the other. The harness checks it (scenario *two-seeders-ip-fixed-first*, which fails on 0.2.22). The sprayer's program has the same lines (shared code) and works as before: only seed drill modules send the sections warning, so its version stays.

- **0.2.22**: from Sourcery's review of 0.2.20 ([Other modules on the network](#other-modules-on-the-network)). The end of a warning (the IP is its own again, no section on two modules) is sent once the screen was shown it, also when it came while the program was away: it was lost then, and the screen kept the warning. A warning names the other module again when another module takes the first one's place on the same sections. The screen's texts put what to do before the names (*same IP .123, change one: ...*, *see Settings, sections ... also on ...*), as a long name cut the end. The UDP port for the other modules is opened again every second if it could not be at the start, with a line in the log. The harness checks the names, the end after the program was away and the port (scenario *peer-port-busy*).

- **0.2.21**: only the page, from Sourcery's review of 0.2.19 ([The web page](#the-web-page)). The password is forgotten on a refusal only while it is still the one sent; a Save with a new own-network password and no answer forgets it; each box reads it again from the tab (another card of the page may have changed it); the settings read is given up after 8 s, so the next status answer asks again.

- **0.2.20**: the module harness had four mistakes the modules did not tell: a second seed drill module at the same IP, or at the same first section (on both boards). The modules now hear each other ([Other modules on the network](#other-modules-on-the-network)); the harness requires it (scenarios *two-seeders-same-ip*, *two-seeders-same-first*, *sprayer-and-seeder-same-ip*). Not yet run on a board.

- **0.2.19**: only the page. The own network's password is kept in the browser tab (sessionStorage, key `seederPw`) and offered in every box and in *Network settings*, as on the sprayer page since its 0.10.9 ([The web page](#the-web-page)). Also: after a restart the page reads the module's settings again when its first try fell while the module was going down (they stayed unread until the page was opened again).
- **0.2.17**: only the page. Its [dot at the top](#the-dot-at-the-top) is orange when the module answers but the program is silent (it was red, as with no answer), as on the sprayer, Teensy and XIAO pages.
- **0.2.16**: only words on the page. On the XIAO's WiFi the subnet stays as it is (192.168.5), since the XIAO's network takes the AiO module's numbers with its bridge on.
- **0.2.15**: a tractor with no router ([No router on the tractor](#no-router-on-the-tractor)).
  - With the program subnet 192.168.4 the own network is at 192.168.40.1.
  - Packets of the program that come over the Wi-Fi from the network's own address (`<subnet>.1`: the XIAO's WiFi bridge, or a tablet's hotspot) are answered to that address only.
  - The same packets arriving late "to everyone" are left alone and counted.
- **0.2.14**: *relay active high* ticked in the program is said on the program's screen every 10 s: *Seed drill: outputs inverted, untick 'relay active high'*.
  - With it ticked, every row sows with no section asked, and the seed drill has no sensor that would notice.
  - Both boards close their relays one way only.
- **0.2.13**:
  - On the tractor's Wi-Fi (instead of the cable) the page says why it was not joined (*the password looks wrong*, *no network of that name in range*, *the signal was lost*), and the log says it once.
  - The module's name takes only letters, digits and `-`.
  - A program update that holds the other module's program is refused by the module itself, not only by the page.
  - A program update that breaks off half way (the phone's Wi-Fi lost) is let go, and the events say so (0.2.30). It was left open, and the next update failed once.
  - The hydraulic lift's raise and lower times go by the clock (0.2.30): a page that held the module's loop made them longer by that time (2 s was 2.9 s).
  - The lift's relay also opens at its time while a page holds the module's loop: the chip's own timer ends it (0.2.30).
  - The page says so when the memory does not keep what was saved (network, sections, relays), and the events too (0.2.31). It said *saved*, and the old values came back at the next start. Every value is looked at: a nearly full memory can keep the numbers and refuse a name. Found by the harness's random user.
  - Network settings not kept whole are put back as they were, and a new subnet from the program that was not kept no longer restarts the module (0.2.31).
  - The relays' save sends only what was changed on the page, and the module keeps the rest (0.2.32). A page left open since before a change put its old section or number of sections back with the next Save.
  - An answer of the module that stops half way counts as none after 5 s (0.2.32). The page waited for it, with the last sections still shown as if they were now.
  - A message longer than 300 bytes on the module's port, or than 128 on the one for the other modules, has what is past them dropped (0.2.33). Nothing was heard on that port after one: the sections closed 2 s later and stayed closed until the module was started again. None of AgOpenWeb's is that long.
  - The lift, the tramline and the geo stop go off 2 s after the program's last whole message (PGN 239), also while the sections' own message (PGN 229) still comes (0.2.33).
  - A change to a network with no password counts as kept only when the memory took the empty password too (0.2.33). The module restarted with the new name and the old password.
  - Refused by the tractor's Wi-Fi, or hearing it too weakly (a router that is starting, the edge of its reach), the module tries again every 30 s (0.2.34). The ESP32's own code gives up after some of those, and the module stayed off the network until it was started again. Found by CodeRabbit.
  - After a silence of the program the lift, the tramline and the geo stop wait for its next whole message (PGN 239). The sections' own message (PGN 229) coming first put the old ones on again.
- **Fixed in 0.2.12**, found by the module harness (`Tests/ESP32_Modules`):
  - A raise or lower time over 51 s ran short (60 s gave 8.6 s; now up to the 255 s AgOpenWeb allows).
  - An "outputs inverted" byte in flash other than 0 or 1 reads as normal (7 used to close every relay).
- The page is announced over mDNS in two ways, both under the module's own Wi-Fi name (`Seeder-xxxx`, "Name on the network" on the page), unique to each module:
  - as `_http._tcp`, for the AgOpenWeb fork's **Search the network**
  - as `_aowcard._tcp` with TXT `v=1` and `path=/`, the official AgOpenWeb add-on card announcement (`Docs/ADD_ON_CARDS.md`)
  - The earlier `_aow-ui._tcp` and `GET /aow/status` (0.1 to 0.2.1) are gone.
- This program grew out of the sprayer module (`Sprayer/Sprayer_ESP32`).
  - The Wi-Fi, the web helpers, the network settings, the PGN handling and the relay driving are the same code in both. They are marked in the sources as `// ==== shared "name"` … `// ==== end shared "name"`.
  - A change to one of those blocks goes in both programs. The "Shared code" check (`.github/scripts/check_shared_blocks.py`) compares them on every pull request.
  - The network cable, the sections above 16 and the relays setting are this program's own.

## Credits and licence

| Part | From |
|---|---|
| The machine module's messages: the hello, the scan, the sections, the pin functions, the lift | the AgOpenGPS `Machine_UDP_v5` module by Brian Tee ([AgOpenGPS-Official/Boards](https://github.com/AgOpenGPS-Official/Boards), GPL v3) |
| The layout of PGN 237 | the AgOpenGPS AiO 26 firmware (`MachineProcessor`, [Firmware_Teensy_AiO_26](https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26), GPL v3) |
| The add-on card's announcement (`_aowcard._tcp`) | AgOpenWeb ([AgOpenGPS-Official/AgOpenWeb](https://github.com/AgOpenGPS-Official/AgOpenWeb), `Docs/ADD_ON_CARDS.md`) |
| The KC868-A32's pins | KinCony's pin list |
| What it runs on: the Arduino core for the ESP32, its libraries and ESP-IDF, inside the compiled `.bin` too | Espressif Systems and contributors ([arduino-esp32](https://github.com/espressif/arduino-esp32), LGPL 2.1; [ESP-IDF](https://github.com/espressif/esp-idf), Apache 2.0, and [what it is made from](https://github.com/espressif/esp-idf/blob/master/docs/en/COPYRIGHT.rst)) |

The rest was written in 2026 by Claude (Anthropic) for renatorgr.

**Licence:** GNU General Public License v3 or later ([`COPYING`](../../Firmware/v4.5_AiO_WEB/COPYING)), WITHOUT ANY WARRANTY.
