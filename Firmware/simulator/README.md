# Web page simulator

Try the module's web pages without a module: **https://renatorgr.github.io/Boards/**

These are the real pages of the firmware. Pretend modules answer them instead of the boards:

- the Teensy page (`zWebPage.h`)
- the XIAO Wi-Fi page (`xPage.h`)
- the seed drill module's page (`Seeder/Seeder_ESP32/dPage.h`)
- the sprayer module's page (`Sprayer/Sprayer_ESP32/sPage.h`)

What you see:

- A tractor drives up and down a field with autosteer on.
- The GPS gets its RTK fix and the IMU aligns.
- The machine module opens the 19 sections of the no-till seed drill.
- With the sprayer chosen, it opens its 8 sections, measures the boom's pressure and flow, and works out the L/ha.

Nothing is real, but the pages show and behave as they do on the tractor.

### Choosing the set-up

A strip at the top of each page chooses the set-up:

| Choice | Options |
|---|---|
| GPS | UM982 with two antennas, X20P, F9P, dual F9P |
| IMU | TM171, BNO085 on I2C, BNO085 in RVC mode, LSM6DSK320X on I2C (the `AiO_Micro45_IMU` board), none |
| Steering | Cytron, IBT2, Danfoss, Keya motor, Keya motor with no WAS (its wheel zero: found 5 m after moving off, or the page's button), the tractor's own through its CAN bus (the tractor of the choice CAN bus, a Case IH / New Holland when none is chosen there) |
| CAN bus | Teensy page only: nothing else, or a pretend steer-ready tractor too, one of each kind the firmware knows (Claas, Claas Xerion with its own guidance steering it, Valtra, Massey Ferguson, McCormick, Case IH / New Holland, Fendt, JCB, Lindner, Cat MT late and early): its steering controller and its other messages, which the CAN tab names; the Settings tab's *Tractor's own steering* then steers it (park the tractor to change it) |
| Program | AgOpenWeb, AgOpenGPS |
| XIAO | on the GPS2 port, or not (a dual F9P takes that port, so no XIAO then) |
| Wheel IMU | Teensy page only: a wheel IMU node on the CAN bus, as a test beside the WAS or steering instead of it, a TM171 straight on the radio port, steering, or none (the default); see below |
| Machine module | see the list below |
| Implement | Teensy page only: the seed drill or the sprayer, see below |
| Tractor | driving with autosteer on, or parked |
| XIAO chip | ESP32-C3 or ESP32-S3 (XIAO page only) |
| Wi-Fi | module pages only, see below |
| Other modules | module pages only, see below |

**Wheel IMU** ([firmware README](../v4.5_AiO_WEB/README.md#wheel-imu)): the node is heard 2 s after the
start and its card shows on the Status tab. As on the tractor, it waits for a turn (the first U-turn, about 110 s after
the start, gives it both IMUs' directions), then for its zero on the next straight pass: ready about 125 s after the start.
Parked, or with no IMU, it waits and says for what. Its angle is the pretend WAS's plus a small error; the pretend field has no gentle
curves, so the scale stays "not learned", and a drift is shown after each later U-turn. **Save the last 5 minutes
(CSV)** gets the pretend history in pieces, as from the module. When it steers instead of the WAS (the choice here, or Settings,
Steering, Wheel angle from), autosteer waits until it is ready.

**Machine module**:

- Seeder_ESP32 on the seed drill: our module program. It sends the hello reply and PGN 237 with every open section.
- Sprayer_ESP32 on the sprayer: the hello reply, PGN 237 and PGN 160 with the readings.
- With either of these two, the Machine tab links to the module's page.
- Two of our modules: .123 with sections 1-16, .124 with the rest. The Machine tab shows them together and lists both IPs.
- The machine part of the AgOpenGPS AiO v26 firmware: PGN 237 with sections 1-16, its hello reply with none.
- The official AgOpenGPS Machine_UDP_v5: hello reply only, sections 1-16.
- None.

**Implement** (Teensy page only):

- The no-till seed drill: it sows 3 m in 19 rows 15.8 cm apart, a section per row.
  - It runs on the Relay24_ESP32 board, on the network cable: 24 relays, relay 1 = section 1 and so on.
  - It has no pressure or flow sensor, so the Teensy page shows no Sprayer card.
  - The Machine tab shows all 19 sections, from the program's PGN 229 and the module's PGN 237.
- The 8 m sprayer: 8 sections of 1 m on the ESP32_Relay_X8 board (8 relays, pressure, flow and litres), 16 red nozzles of 1.6 L/min at 3 bar: 240 L/ha at 8 km/h.
  - The Teensy page's Machine tab shows the target set on the sprayer page, whatever choices it was set with (240 L/ha until it is changed there; none when it is 0, as the module then sends none).
  - A tab that had the sprayer page open before the red nozzles takes them when either page opens: a target of 120 L/ha and a nozzle flow of 0.8 L/min (the old defaults) become 240 and 1.6, saved at once. A target deliberately set to exactly 120 looks the same and is changed too.
  - A tab that had the sprayer page open before 3 Dec 2026 takes the new target and nozzle flow, unless they were changed there.
- The 2.44 m between a GPS's two antennas is the seed drill's handrail: a module in the Implement role with the sprayer chosen keeps the tractor's 121.4 cm.

The seed drill page is always the seed drill, and the sprayer page the sprayer.

**Wi-Fi** (module pages only):

- on the tractor network
- the tractor network lost: every section closed, the program's request outlined
- not set yet

On the seed drill's Relay24_ESP32 this choice is the network cable: plugged in, unplugged, or never plugged in.

**Other modules** (module pages only), the other modules the page's module hears on the tractor network:

- none
- another of ours at .124: a sprayer on the seed drill page, a seed drill module on the sprayer page. The Module tab lists it.
- a second seed drill module left as it came: IP .123, relay 1 = section 1. The page says in red that it has the same IP, and on the seed drill page that sections 1-19 are on both. Change *Module IP, last number* on the page and the first warning goes; change *Relay 1 follows section* and the second one goes. The log says each change when it happens, as the module's does, and the sections the other module's relays follow are not counted as having no relay.

### With the tractor parked

The module refuses some things while autosteer is on. With the tractor **parked** you can try them:

- the firmware update: choose any `.hex` from this repository, or any other file to see it refused. As a real Teensy, the
  module runs the new firmware from its restart on, and reports its build as the firmware does (`__DATE__ __TIME__`: on
  the 1st to the 9th of a month, two spaces before the day)
- after the update, **Go back to the previous firmware** the module keeps
- the TM171 calibrations
- writing the receiver settings
- the restart

On the XIAO page, the **Module (Teensy) firmware** card sends a `.hex` to the pretend module over the link. It also puts the previous firmware back, as on the tractor.

The pretend module goes away for a few seconds and the page reloads itself, as on the tractor.

### The module pages

On the XIAO page and the module pages the password is the default, `agopengps`.

Everything on the module pages works:

- the seed drill page: network settings, relay setting, restart and program update
- the sprayer page: calibration, the flow meter test (the pretend meter gives 450 pulses a litre whatever value is in use), the rate control card (the valve on the board's two valve pins or on two relays, **+** and **−**, automatic; the pretend pump does not follow the valve, so its pressure and flow stay the pretend tractor's), Wi-Fi settings, total reset, restart and program update (any `.bin`, or another file to see it refused)

### Links

- The choices are in the page address, for example `teensy/?gps=f9p&imu=bno&motor=keya&prog=aog`. So a link opens a given set-up.
- The pretend module's state lives in the browser tab. It is forgotten when the tab closes.

## Changelog

One row per day, in short; the details are in the sections of this file (the links) and in the git history.

| Date | What changed |
|---|---|
| 31 Dec 2026 | [Set up AgOpenGPS from your measures](#set-up-agopengps-from-your-measures) 2.1: the Maxxum's real rear tyres, 540/65 R38, not the guessed 650/65 R38. |
| 28 Dec 2026 | Choice [Wheel IMU](#choosing-the-set-up): a TM171 straight on the radio port; the check opens it. A Keya's soft step in Settings, checked too. |
| 24 Dec 2026 | The check: on the Teensy page's Status and Machine tabs no value leaves its card, with the longest ones, in three columns and on a phone. A question box may take up to 5 s to open or close on a busy runner. |
| 23 Dec 2026 | The IMU tab's start direction test: once switched on, a pretend start from standstill every minute (one in three in reverse), checked against the antennas with two of them. |
| 22 Dec 2026 | Choice [CAN bus](#choosing-the-set-up): every steer-ready tractor the firmware knows; and [Steering](#choosing-the-set-up) by the tractor's own. Choice [Wheel IMU](#choosing-the-set-up): it can steer instead of the WAS. The check runs its two halves side by side. |
| 21 Dec 2026 | The roll check's row and button. Steering choice Keya motor with no WAS (its wheel zero, the button); choice [CAN bus](#choosing-the-set-up) and the CAN tab (`/api/can`, `/api/keya`). |
| 19 Dec 2026 | The check: the .bat's last line, a receiver silent a minute after Stop needs a power cut. The pretend wheel IMU node is a v2 with the board's chip: its card says so. |
| 18 Dec 2026 | The choice [Wheel IMU](#choosing-the-set-up): a pretend wheel IMU node with its card, its learning, its messages and the CSV (`/api/wimu`); the check reads its state. IMU choice LSM6DSK320X (I2C). |
| 16 Dec 2026 | The check: the bridge card closed on the right firmware (two F9P on HPG 1.13, a UM982), open on the X20P's HPG 2.11 and with the bridge on; program and file lines; the downloads from AOGConfigOMatic; the .bat (ASCII, CRLF, command, checks). |
| 15 Dec 2026 | **Set up AgOpenGPS from your measures** 2.0: AgOpenWeb's planner makes its own turns now, so the page follows AgOpenGPS: its fields in cm and order, Omega / Wide / K-turn, the K-turn backing up past the turn line ([the page](#set-up-agopengps-from-your-measures)). |
| 13 Dec 2026 | The check starts the receiver bridge on the Teensy page (GPS tab): the install buttons are then greyed out. It reads the bridge card's update command for an X20P, a second F9P (GPS2) and none for the UM982. |
| 12 Dec 2026 | The RTCM card's new From row: the program, or for a pretend implement's GPS the tractor's module (its radio's). The pretend tractor has no radio, so Shared on the network shows a dash ([implement](#choosing-the-set-up)). |
| 8 Dec 2026 | The pretend Teensy answers no page until its setup is done (3.8 s; 2.2 with a Keya) and names the receiver as the firmware does. Checked: after a restart with an X20P, no UM982 card before the receiver is known ([Action](#the-github-action)). |
| 5 Dec 2026 | Sourcery: the Machine tab shows the sprayer's target, no Sprayer card with no sensor ticked; the implement keeps 121.4 cm ([implement](#choosing-the-set-up)). Checks: password, flow test, rate, notes ([Action](#the-github-action)). **Set up AgOpenWeb** 1.15: Max Steer Angle ([machines](#renatos-machines)). |
| 4 Dec 2026 | Check of the pages' password in a web card: not the default, another tab, a late refusal, a lost Save answer, a second card ([Action](#the-github-action)). [Other modules](#choosing-the-set-up): the log follows changes, no-relay as the module. |
| 3 Dec 2026 | Renato's real numbers ([implement](#choosing-the-set-up)): the seed drill sows 3 m, the sprayer's red nozzles give 1.6 L/min (240 L/ha), a drill GPS's dual F9P 2.44 m apart. **Set up AgOpenWeb** 1.14: drill pivot 1.7 m. |
| 2 Dec 2026 | Implement GPS: no steering words after Restore defaults; a Keya told after setup ([implement mode](../v4.5_AiO_WEB/README.md#implement-mode)). [Other modules](#choosing-the-set-up). [Update](#with-the-tractor-parked): new build from the restart. |
| 30 Nov 2026 | The pretend implement's GPS has a WORK input, open 10 s in every 30: `W0` / `W1` ends its sentence and shows in the page's note; its Messages have no steering lines ([implement mode](../v4.5_AiO_WEB/README.md#implement-mode)); the check looks. |
| 27 Nov 2026 | The pretend TM171 sends its quality (QoS): 3 for 20 s, then 4 ([the page](../v4.5_AiO_WEB/README.md#imu-tm171-or-bno085)). Settings > Module role: Implement, after a restart a pretend implement's GPS, its page without the steering cards ([implement mode](../v4.5_AiO_WEB/README.md#implement-mode)); the check looks. |
| 26 Nov 2026 | The check looks for the green dot on the Firmware button of the Teensy and XIAO pages: there with a newer build on GitHub (on the XIAO page also for the module's), gone with nothing newer. |
| 24 Nov 2026 | The pretend XIAO sends `memLow` (never short of memory), for the XIAO page's lowest point of free memory. The pretend XIAO, sprayer and seed drill answer `/api/update-check`; the check tries an install with a wrong password on each. |
| 22 Nov 2026 | The XIAO page's WiFi bridge: its switch (refused with the XIAO's starting password), its rows on both pages; the pretend program is on the network cable, so a bridge switched on stands by. Module pages: the own network's address. |
| 21 Nov 2026 | **Set up AgOpenWeb from your measures** (version 1.13): settings in AgOpenWeb's order; Smoothing row; a hard field edge gives the margin as distance from boundary ([the page](#set-up-agopengps-from-your-measures)). |
| 15 Nov 2026 | **Set up AgOpenWeb from your measures** (version 1.11): Renato's centre-pivot mower with his measures, onto the next pass (the tractor on the cut strip), swung across to the other side as the pass ends: a 4 m turn ([the page](#set-up-agopengps-from-your-measures)). |
| 13 Nov 2026 | **Set up AgOpenWeb from your measures** (version 1.8): measured noses (Maxxum 1 m, Farmall 0.85 m, Puma 1.1 m), the boom 2.1 m ahead, Renato's one-axle manure spreader, his centre-pivot mower ([the page](#set-up-agopengps-from-your-measures)). |
| 12 Nov 2026 | **Set up AgOpenWeb from your measures** (version 1.5): buttons for Renato's Farmall 115C, Maxxum 135 and Puma 180; a drawbar implement takes the tractor's pin ([the page](#set-up-agopengps-from-your-measures)). [Action](#how-it-is-built) on `ubuntu-26.04`. |
| 11 Nov 2026 | `build.py` leaves the pages' own build date (`PAGE_BUILT`) empty, so the pages' new "is this the running firmware's page" check stays off here. The pretend Keya reports its current in amps, the kickout sensor. |
| 10 Nov 2026 | Teensy page: the pretend UM982 reports its temperature (59 °C, from `HWSTATUSA`) and the module's name on the network reads `AiO-3F2A`, as the firmware now does. |
| 9 Nov 2026 | **Set up AgOpenWeb from your measures** 1.3: front corner, drawbar at the tyre, turns by headland, reasons ([the page](#set-up-agopengps-from-your-measures)). Seed drill: 19 sections offline; short start page. [Action](#how-it-is-built) on Node 24. Check: pages in a web card's frame ([How it is built](#how-it-is-built)). |
| 8 Nov 2026 | **Set up AgOpenWeb from your measures**: a calculator that turns the tractor and implement measures into the U-turn, headland and tramline settings, with the reasons, a drawing, examples and drawbars kept off the rear tyres ([the page](#set-up-agopengps-from-your-measures)). |
| 7 Nov 2026 | The seed drill page's four tabs and Firmware tab checked, with a made-up newer `.bin` "on GitHub"; `firmware.json` lists the seed drill `.bin` once it is on `main`; the modules' names on the network ([How it is built](#how-it-is-built)). |
| 4 Nov 2026 | The Teensy's clock and temperature, the receivers' and the TM171's temperatures and the XIAO's in the pretend modules' answers. |
| 3 Nov 2026 | The pretend Teensy answers the new fields: the distance to the line and the program's steering limits, the RELPOSNED flags, the loop times in the report, the steering loop rate, the frozen-IMU flag, the installation note. |
| 2 Nov 2026 | The sprayer page's tabs, Firmware tab and report checked end to end; the previous firmware the Teensy keeps, put back from its page and from the XIAO page; "Search for networks"; the check waits for the module's answers. |
| 1 Nov 2026 | The sprayer boom is 8 sections of 1 m; the "On GitHub" wording. |
| 31 Oct 2026 | The update check reads the site's own `firmware.json`: a newer build of the same version shows as new (Teensy, XIAO C3 and S3). |
| 28 Oct 2026 | The seed drill's board is the Relay24_ESP32 (24 relays). |
| 27 Oct 2026 | The seed drill module (Seeder_ESP32, 19 sections) with its own page; the AiO v26's machine part and two of our modules on the Machine tab; the sprayer's readings only with its sensors. |

## How it is built

`build.py` makes the site:

1. It cuts the pages out of the newest `Firmware/vX.Y_AiO_WEB` folder, `Seeder/Seeder_ESP32` and `Sprayer/Sprayer_ESP32`, exactly as the firmware serves them.
2. It puts the simulator scripts in each page's `<head>`. A module page also gets its implement (`window.SIM_IMPL`).
3. The scripts answer the page's `/api/...` requests (and the firmware upload) instead of the module.

The page's own JavaScript is not changed: what you see is the page as it is in the firmware.

### The GitHub Action

The Action `.github/workflows/simulator.yml`:

- runs on every change under `Firmware/`, `Seeder/Seeder_ESP32/` or `Sprayer/Sprayer_ESP32/`
- opens every tab in a browser as a check (`smoke-test.js`), the Teensy's pages and the modules' side by side
  - on the Teensy page, for each set-up: the tabs and cards that show, and those left out with nothing on them
  - on the sprayer page, a flow meter test from Start to *Use this value*: the pulses counted, the result (the pulses divided by litres of the check's own) and its warning, the value in the field, the test in the list kept; then the *Sensors* card saved from a page with an older value (not sent, the test's value stays) and with a value typed (sent)
  - on the sprayer page, the rate control card: the lists offer the two valve pins and the 8 relays, automatic without a valve and one pin with one relay are refused, the valve saved on the pins, **+** counted, automatic on and off
  - in a web card, the module pages' own-network password: the pretend module's is changed first, so a box that offered the default by itself fails; another tab of the same browser must not have it; a refusal that comes after a newer one was typed keeps the newer; a Save whose answer is lost offers none; one typed in another card of the page is offered, also by a box already open (not over one typed in it); a wrong one typed over the kept one in the install box leaves the kept one
  - on the Teensy page, the notes: on a page whose read of them fails the box and Save stay off with "could not be read", and come on once the read answers
  - on the Teensy page's Machine tab, the Sprayer card is there, shows with our sprayer module, goes with no sensor ticked on the sprayer page (no PGN 160) and comes back
  - on the Teensy page, a restart with an X20P and with a UM982: until the receiver is identified again, neither the UM982 console (GPS tab) nor, with the X20P, the dual heading card (Status) shows; with the UM982 both are back once it is known
- publishes the result on GitHub Pages when the change reaches `main`

A pull request only builds and checks. The simulator shows the merged firmware.

Its versions:

- Since 9 Nov 2026 it uses the versions of GitHub's own actions that run on Node 24: `checkout@v7`, `setup-node@v7`, `upload-artifact@v7`, `upload-pages-artifact@v5`, `deploy-pages@v5`. The runners now run every action on Node 24 and warn about one built for Node 20.
- Since 12 Nov 2026 every job of the repository's Actions names its runner, `ubuntu-26.04`, instead of `ubuntu-latest`. GitHub moved `ubuntu-latest` to Ubuntu 26.04 that autumn, with a notice on every run.

### firmware.json

`build.py` also writes `firmware.json` at the top of the site. It lists:

- The Teensy `.hex` and the two XIAO `.bin` files of the newest version folder, each with the date and time it was compiled. The date is read from the file itself (the `__DATE__ __TIME__` text every program carries).
- The sprayer module's `Sprayer/Sprayer_ESP32/Sprayer_ESP32.ino.bin` (`"sprayer"`): its version, board and build date, read from the text its `/api/status` answer starts with. It is for the sprayer page's **Firmware** tab.
- The seed drill module's `Seeder/Seeder_ESP32/Seeder_ESP32.ino.bin` (`"seeder"`), the same way, once that file is on `main`.

The Teensy page and the XIAO page fetch it from `https://renatorgr.github.io/Boards/firmware.json` for **Install from GitHub**. So a new build of the same version shows as new once its file is on `main` and the site is published again.

The pretend Teensy, XIAO and sprayer module run those same builds.

### The files

| File | What it does |
|---|---|
| `build.py` | builds the site: `python3 Firmware/simulator/build.py [folder]` (default `_site`) |
| `index.html` | the start page |
| `sim-common.js` | the pretend module: the tractor, the GNSS, the IMU, the steering, the receiver settings, the log, the firmware update, and the strip with the choices |
| `sim-teensy.js` | the Teensy page's requests (zWeb.ino `webDispatch()`) answered by the pretend module |
| `sim-xiao.js` | the XIAO page's requests (v4.5_XIAO_ESP32.ino) answered by a pretend XIAO, with the module behind it |
| `sim-seeder.js` | the seed drill module page's requests (Seeder_ESP32 zNet.ino) answered by a pretend Relay24_ESP32, sowing what the tractor sows |
| `sim-sprayer.js` | the sprayer module page's requests (Sprayer_ESP32 zNet.ino) answered by a pretend ESP32, spraying what the tractor sprays |
| `smoke-test.js` | the check: `node Firmware/simulator/smoke-test.js _site [screenshots]` (needs the `playwright` package) |

`smoke-test.js` also opens the sprayer and Teensy pages inside a frame with the sandbox of an AgOpenWeb web card (`/Boards/_card`, served by the check only). There the browser's own pop-ups show nothing, so:

- the pages' own question box must open, fit 480 × 320 and answer
- a browser pop-up on any page fails the check

### Running it on your own computer

1. Run `python3 Firmware/simulator/build.py`.
2. Open `_site/index.html` in a browser (a `file://` page works).

The check needs Node and `npm install playwright && npx playwright install chromium`.

## Set up AgOpenGPS from your measures

**https://renatorgr.github.io/Boards/aow-settings/** is not a module page: it is a calculator for AgOpenGPS.

Since December 2026 AgOpenWeb plans its U-turns itself (its U-turn planner) and reads only the Radius, the Distance from
boundary and the Settling distance. So from version 2.0 (15 Dec 2026) the page follows AgOpenGPS: its U-turn code, its
field names, its order and its units. The AgOpenWeb version (1.15) is in the git history; the address stays the same.

### What you type

The fields have AgOpenGPS's names and units (centimetres), each with where it is in AgOpenGPS:

1. Vehicle: Type (tractor, harvester or articulated), Wheelbase, Track, the Hitch Length of a trailed implement (rear axle
   to the drawbar pin), and AutoSteer › Max Steer Angle (AgOpenGPS never steers further, in a U-turn too; the wheels' stop
   if that is less).
2. Tool: Type (front fixed, rear fixed, TBT or trailing), Hitch Length of a fixed implement (from the pivot, the rear axle,
   to the working line: for a front sprayer the wheelbase plus the front axle to the boom), Tank Hitch Length, Trailing
   Hitch Length, Pivot Distance, Tool Offset, Overlap / Gap, the sections and the width, and the Tram Width.
3. Measures AgOpenGPS does not ask for, under "Not in AgOpenGPS": the front overhang, the rear tyres, the drawbar's height
   and width, how far it may turn, the implement length and the safety margin to the field edge (in metres).

### What you get

The values come in AgOpenGPS's order, so you can type them in from top to bottom:

1. the settings' U-Turn page, left to right: Extension length, Smoothing, U-Turn Radius, Distance from boundary
2. the Tram page: Tram Width (the sprayer's width, in cm) and whether it lands on whole passes
3. the main screen: the U-turn button (U or K) and the rows to skip
4. the headland: Create and Edit Headland, in metres and tool widths

Each value has its reason behind an arrow, and a drawing shows the turn from above. In AgOpenGPS 6.8.6 the U-Turn settings
are the same for every tool; in its newer versions each tool keeps its own.

### Renato's machines

Three tractor buttons, by power:

| Tractor | Wheelbase | Max Steer Angle on the button | Other measures |
|---|---|---|---|
| Case IH Farmall 115C | 230 cm | about 45° (the wheels' stop, by eye) | 540/65 R34 tyres; the drawbar pin 0.74 m behind the rear axle |
| Maxxum 135 | 270 cm | 23°, the Max Steer Angle its AutoSteer uses (its wheels' stop is 42°: not the angle to type) | |
| Puma 180 CVX | 288 cm | 33° (the wheels' stop, from its manual's turning circle) | 2 m track; 650/65 R42 tyres; the pin 0.9 m back; the front quick hitch 1.1 m ahead of the front axle |

The angle to type is the lower of two: AutoSteer's Max Steer Angle and the wheels' stop. AutoSteer never steers past its
setting, so a turn worked out from a larger angle cannot be driven: with the Maxxum's 42° the page gave a 4.3 m turn,
AutoSteer held 23° (a 6.4 m radius) and the tractor ran 2.8 m wide of it, towards the fence (5 Dec 2026). The Farmall's and
the Puma's buttons have the wheels' stop: type their Max Steer Angle if it is less.

An implement on the drawbar moves to the chosen tractor's pin, and the front sprayer's Hitch Length follows the tractor's
wheelbase.

Implement buttons:

- **8 m sprayer** on the front linkage, the boom 2.1 m ahead of the front axle. The page opens with it on the Maxxum.
- **3 m no-till drill**, semi-mounted: its pivot behind the lower links, its wheels behind the discs.
- **Manure spreader**: one axle 4.2 m behind the drawbar pin. Its body ends 1.5 m past the axle.
- **3.2 m centre-pivot mower conditioner** ([below](#the-mower-conditioner)).
- **Quick disc harrow** on the 3-point linkage and **semi-mounted roller** (120° of swing in all). Their measures are guessed until Renato takes them.

Two more buttons have typical measures:

- a trailed disc harrow
- a 4-furrow reversible plough on the 3-point linkage, drawn with a K-turn, since a plough skips no rows

### The mower conditioner

- It is on the lower links, its swivel 1.55 m behind the Farmall's rear axle (0.5 m behind the balls).
- It mows 25° to one side, just outside the rear tyre, and the other side every pass.
- Its button also presses the Farmall it works with.
- The tractor drives on the strip it has just mown. So the turn is drawn as an Omega turn onto the next pass, no skipped rows, and the tool offset stays 0.
- As the pass ends it is lifted and put straight away on the other side, outside the turn. So the page follows it through the turn instead of round a steady circle.
- Its tongue stays off the tyres at 3.5 m. Held in line, it would touch one.

### Long implements and drawbars

A long implement's rear corner (its length) is followed through the turn too. A K-turn backs it towards the edge first.

A trailed implement's drawbar must stay off the rear tyres:

- From the hitch pin, the drawbar's width, the rear track and the tyres' width and height, the page finds the angle where the drawbar touches a tyre.
- It keeps the turn 5° under that angle.
- The tyre counts at the drawbar's height (a field of the page, 50 cm by default). There the tyre is shorter than at its axle, so the drawbar touches it later than the whole wheel would say.
- A drawbar pin inside the tyres' back edge touches them long before 90°. Then the drawbar sets the radius.
- A semi-mounted implement's pivot is further back and does not touch them. But its own stop may: a field takes the most the drawbar may turn to each side, from its stop or from what the farmer knows.

### Measuring a rigid implement

- AgOpenGPS's Hitch Length of a fixed implement is from the pivot: the rear axle on a tractor, the front axle on a harvester.
- So for a front sprayer on a tractor, type the wheelbase plus the front axle to the boom. The page refuses a boom behind the tractor's nose.

### The rules

The rules are AgOpenGPS's own (its `CYouTurn`, `CDubins` and `CBoundary`, read in 6.8.6 and in develop of December 2026).

**The turn**

- The turn is drawn by the tractor's pivot. AgOpenGPS moves it until its deepest point touches the turn line: the field
  boundary pulled in by the distance from boundary. It checks nothing else, not the machine nor the implement.
- The U button: a pass closer than twice the radius gets an Omega turn (a counter-arc, a loop and a counter-arc, the
  shortest Dubins path); a pass at twice the radius or more gets a Wide turn (two quarter circles and a straight). AgOpenGPS
  chooses which by the distance; skipping rows makes it further. Its skip rows list goes from 0 to 9, so does the page's.
- The Extension length is the straight in and out of a U-turn: each leg is 2 × the value points, the radius ÷ 10 apart on an
  AB line. The legs lie on the passes, but AgOpenGPS gives up the turn ("too close") when its lead-in reaches back to the
  tractor. The page suggests AgOpenGPS's own tip, 2 × the radius in whole metres.
- The Smoothing is not read by AgOpenGPS's U-turn: it always smooths with 6. The page says to leave it at 14.

**The K-turn**

- The K button. AgOpenGPS drives a 126° arc, its top on the turn line, and a straight tail of 1.5 × the distance to the next pass.
- As soon as the tractor reverses, the turn is over for AgOpenGPS. Its guidance is then on the next pass, backing up too.
- So the tractor backs up until it is on that pass and straight: past the turn line (AgOpenGPS puts only the forward arc on
  it), the rear tyres and a rear implement first. Its distance from boundary covers that.
- It takes the same skip rows as the U button. A pass further away backs up less past the turn line, but its longer tail
  takes the implement further back into the field: the list shows each one.
- A trailed implement that would jackknife backing up gets no K-turn.

**The radius**

- It is 1.2 × the tightest the machine can do, never under 2 m (AgOpenGPS's box goes no lower).
- The tightest is the wheelbase ÷ tan of the steering angle.
- For an articulated machine it is (wheelbase ÷ 2) ÷ tan of half the articulation angle.

**The distance from boundary**

- It keeps whatever sweeps the widest in the turn a safety margin inside the edge. That is either:
  - the outer corner of the tractor's nose (half the machine's width, from its rear track and tyres, out from the centre line), or
  - the implement's outer end.
- The safety margin is a field of the page, 1 m by default. Give more where the edge is irregular.

**The headland**

- Each turn is followed step by step every 10 cm, with the implement and the machine's far end. A trailed implement follows its hitch without side slip.
- The headland is, in whole tool widths:
  - the turn's depth,
  - plus the distance from boundary,
  - plus how far back into the field anything not yet straight on a pass reaches: the implement finishing its pass, a front or trailed implement until it is straight on the next pass, a K-turn's tail.

**The drawing** shows the pivot's path, both ends of the implement and the outer corner of the machine's far end.

**Not suggested**: what is not geometry (the section timing, the steering gains, the antenna position).

### Its files

| File | What it does |
|---|---|
| `aow-settings/settings.js` | the arithmetic, with no page: runs in the browser and in Node, in metres (but the section width, in centimetres as AgOpenGPS's Sections page has it) |
| `aow-settings/index.html` | the form in AgOpenGPS's names and centimetres, the table of suggestions, the list of turns, the drawing and its legend |
| `aow-settings/test.js` | the check of the arithmetic with known machines: `node Firmware/simulator/aow-settings/test.js`, a step of the Action |

The version under the page's title is `VERSION` at the top of `settings.js`:

- Raise it with every change, together with the `settings.js?v=` address in the page.
- Then a browser fetches the new file with the new page.
- `test.js` checks the two agree.

## When the firmware changes

The pages are always current: they come from the firmware's own files.

The pretend module is not. A firmware change may add or change a field in the JSON of:

- `/api/status`, `/api/gps`, `/api/settings`, `/api/log`, `/api/diag` or `/api/um982`
- the XIAO's `/api/state`, `/api/teensy` or `/api/log`
- the seed drill or sprayer module's `/api/status` or `/api/settings`

Then add the same field in `sim-common.js` (or `sim-xiao.js`, `sim-seeder.js`, `sim-sprayer.js`). Otherwise the page shows a dash there.

The check in the Action catches a page that breaks, not a value that is missing.

## Licence

GNU General Public License v3 or later, as the firmware (`Firmware/v4.5_AiO_WEB/COPYING`). Written 2026 by Claude (Anthropic) for renatorgr.
