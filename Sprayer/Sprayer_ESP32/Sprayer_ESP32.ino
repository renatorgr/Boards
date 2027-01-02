/* Sprayer_ESP32.ino - sprayer section control for AgOpenWeb / AgOpenGPS on an ESP32 8-relay board.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   Successor of Sprayer_Nano v0.3 (same folder). The machine-module messages follow the official
   AgOpenGPS Machine_UDP_v5 module by Brian Tee (AgOpenGPS-Official/Boards, GPL v3).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Board: "ESP32_Relay_X8" (303E32DC810): ESP32-WROOM-32E, 8 relays, 5-30 V DC in, LM2596 on board.
//   Or any ESP32 dev module with relay modules, up to 16 relays (BOARD_DEVKIT below).
// The ESP32 is the standard AgOpenGPS "machine module" on the tractor's Wi-Fi network, IP <subnet>.123,
// and it has its own Wi-Fi network and web page for setup and for watching the sprayer.
//
// What it does:
//   - listens on UDP port 8888 for the program (AgOpenWeb or AgOpenGPS + AgIO):
//       239 machine data (sections 1-16, hydraulic lift, tramline, speed), 229 sections 1-64 (sent by
//       AgOpenWeb when the tool has more than 16 sections),
//       238 machine config (relay polarity, lift times), 236 pin functions (which relay does what),
//       201 subnet, 200 hello, 202 scan. The config, pin functions and subnet are kept in flash.
//       235 section widths (kept in flash, for the L/ha).
//   - answers on port 9999 (broadcast) like the official module: 123 to the hello, 203 to the scan,
//       237 every 200 ms (what the outputs do, as the AiO v26 sends it), plus at 1 Hz
//       160 with the sprayer readings (pressure, flow, litres, master switch, sections open) for the AgOpenWeb
//       fork's sprayer strip and the AiO module page, and 161 with ISOBUS process data (DDIs: pressure, flow, total,
//       sections, actual and target L/ha, the pressure for the target, pressure limits, alarms);
//       with no sensor ticked on the page it sends neither. 221 (the text message the program shows on its
//       screen) when an alarm comes on or goes off, and every 10 s while one is on; also when a section of the
//       boom (or one the program asks for) has no relay following it (a hole in the pin config, more sections than
//       relays), again every 60 s while the program asks for it. The log and the page say it too.
//   - no message from the program for 2 s (Wi-Fi gone, tablet frozen): every section closes.
//   - at 1 Hz "I am here" to the other sprayer and seed drill modules (UDP 8890, zPgnPeers.ino): another module
//       with its IP is said on the page, in the log and on the program's screen.
//   - the litres applied are kept in flash (every 10 s while they change, and before a restart it is asked for), so a
//       restart or a power cut does not lose them; only "Total back to 0" on the page (or "total-reset") clears them.
//   - why the chip started (power on, a drop of the supply voltage, a crash, a watchdog) is in the events and on the
//       Module tab; a start nobody asked for while the program was spraying is also said on the program's screen.
//   - own Wi-Fi network "Sprayer-xxxx" (password "agopengps" until changed), always on: the page at
//       http://192.168.4.1/ (192.168.40.1 when the tractor network is 192.168.4.x: the "xiao-network" notes
//       below). On the tractor network, the AiO board's XIAO's too: http://<subnet>.123/ or http://sprayer.local/
//   - the page: Spraying tab with the L/ha (actual and target), the pressure (and what gives the target) and the
//       sections; Settings tab with the target rate, nozzles, pressure limits, flow tolerance, the sensors fitted,
//       their calibration and the flow meter test (zSensorTest.ino: its tests are kept in flash); Module tab with the link to the program, the relays, the Wi-Fi settings and program subnet
//       and the events; Firmware tab with the program installed, the newest on GitHub (Install from GitHub, when the
//       phone has internet), a program update (.bin), a restart and "Download the report" (a .json file to send when
//       something goes wrong).
//   - IO0 button held 5 s while running: Wi-Fi settings back to the defaults (forgotten password).
//   - serial monitor (115200): "status", "wifi-reset", "total-reset", "restart".
//
// Arduino IDE: board package "esp32" by Espressif Systems, board "ESP32 Dev Module", default partition
// scheme (it has room for updates over Wi-Fi). No other libraries needed.
// First upload over the 6-pin header with a USB-serial adapter (3.3 V): see README.md.

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include "esp_system.h"
#include "esp_core_dump.h"        // the crash record the chip keeps in flash (crashRead)
#include "esp_partition.h"        // and its bytes, when it is damaged
#include "esp_app_desc.h"         // this program's fingerprint, to tell its crash record from an earlier program's
#include "esp_freertos_hooks.h"   // core 0's idle time (core0Idle)
#include "esp_rom_sys.h"           // the chip's own reset code (startRead): which watchdog, at which moment
#include "esp_timer.h"             // the chip's timers: the pressure read for its highest value (zSensors.ino), the end of each pulse of the regulating valve (zRateControl.ino), the relays' cut-off with the loop held (zOutputs.ino)
#include "sPage.h"

#define FW_NAME             "Sprayer_ESP32"
#define FW_VERSION          "0.10.48"

// ---------------------------------------------------------------- board and pins
// BOARD says which board this is (change the line below, or compile with -DBOARD=...):
//   BOARD_RELAY_X8   the ESP32_Relay_X8 board: 8 relays on it, Wi-Fi
//   BOARD_DEVKIT     any ESP32 dev module (30 or 38 pins) with one or two relay modules wired to the pins in
//                    RELAY_PIN below: relay 1 is the first pin. Keep the list as long as the relays you have
//                    (8 or 16)
#define BOARD_RELAY_X8      1
#define BOARD_DEVKIT        2
#ifndef BOARD
#define BOARD               BOARD_RELAY_X8
#endif

#if BOARD == BOARD_RELAY_X8
#define BOARD_NAME          "ESP32_Relay_X8"
const uint8_t RELAY_PIN[] = { 32, 33, 25, 26, 27, 14, 12, 13 };   // relays 1..8 (checked 2026-10-25)
#define NUM_RELAYS          8
#define RELAY_ON_HIGH       1       // this board's relays close when the pin is HIGH
#define POLARITY_FIXED      1       // its relays close one way only: "relay active high" ticked is a mistake (invertTick)
#define LED_PIN             23      // the board's programmable LED (set to -1 if it is not on this pin)
// Two spare pins of the board's header for the regulating valve (zRateControl.ino), for a boom that uses all 8 relays:
// they go to the two inputs of a motor driver (an H-bridge module). HIGH on one turns the motor one way, HIGH on the
// other turns it back, both LOW and it stands still. Plain pins: no part in the boot mode, nothing else on them.
const uint8_t VALVE_PIN[] = { 21, 22 };
#define NUM_VALVE_PINS      2
#elif BOARD == BOARD_DEVKIT
#define BOARD_NAME          "ESP32 dev module"
// Free at boot and safe as outputs on a dev module (0, 2, 12, 15 are left out: they set the boot mode, and
// 6-11 go to the flash). The sensors stay on 34, 35 and 39, which are input-only pins.
const uint8_t RELAY_PIN[] = { 4, 5, 13, 14, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33 };   // relays 1..16
#define NUM_RELAYS          ((uint8_t)(sizeof(RELAY_PIN) / sizeof(RELAY_PIN[0])))
#define RELAY_ON_HIGH       0       // the usual relay modules (optocoupler inputs) close when the pin is LOW
#define POLARITY_FIXED      0       // some relay modules close on HIGH: "relay active high" may be right here
#define LED_PIN             2       // the dev module's blue LED
// No pins set apart for the regulating valve: it goes on two of the relays. (For a motor driver instead, take two
// pins off the end of RELAY_PIN and give them here, as on the other board.)
#define NUM_VALVE_PINS      0
#else
#error "BOARD: choose BOARD_RELAY_X8 or BOARD_DEVKIT"
#endif

#define PRESSURE_PIN        34      // ADC1, input only: pressure sensor signal through the 10k / 10k divider
#define FLOW_PIN            35      // input only: flow meter signal through the 10k / 22k divider
#define MASTER_PIN          39      // "SVN", input only: optional master switch sense (12 V through 47k / 10k)
#define BUTTON_PIN          0       // the IO0 button: held 5 s = Wi-Fi settings back to the defaults

// Sensors fitted (cfg.sensors, set on the page): the sprayer has both
#define SENSOR_PRESSURE     1
#define SENSOR_FLOW         2

// Sprayer alarms (sprayAlarms, PGN 161 DDI 57344): the same bits as SprayerAlarms in the AgOpenWeb fork
#define ALARM_PRESSURE_LOW  1       // a section sprays and the pressure is below the minimum
#define ALARM_PRESSURE_HIGH 2       // the pressure is above the maximum
#define ALARM_FLOW_LOW      4       // less flow than the open nozzles should give at this pressure
#define ALARM_FLOW_HIGH     8       // more flow than that
#define ALARM_FLOW_CLOSED   16      // flow while every section is closed (valve stuck open)
#define ALARM_CONFIRM_S     3       // seconds in a row before an alarm comes on, and after the sections change
#define FLOW_AFTER_CLOSE_S  3       // seconds the flow still counts as applied after the last section closes (the valves closing)
#define FLOW_MIN_GAP_US     500     // an edge on the flow wire this soon after the one before is noise, not water...
#define FLOW_MAX_LPM        150     // ...or sooner, for a meter whose pulses come closer than that at this flow (zSensors.ino flowGap)
#define PEAK_EVERY_MS       5       // the pressure is read this often for its highest value (zSensors.ino pressurePeakTick)
#define PEAK_LOCK_WAIT_MS   2       // that read waits this long at most for a read of the loop's to end, then is left out

// ---------------------------------------------------------------- settings you may want to change
#define USE_MASTER_SWITCH   0       // 1 = MASTER_PIN reads the master switch. 0 = the switch cuts the valves' 12 V in the wiring
#define NO_DATA_TIMEOUT_MS  2000    // no message from the program for this long: close every section
#define DEFAULT_AP_PASS     "agopengps"
#define DEFAULT_HOST        "sprayer"
#define MAX_SECTIONS        64      // AgOpenWeb has up to 64 sections (PGN 229)
#define LISTEN_PORT         8888
#define SEND_PORT           9999
#define SPRAYER_PGN         0xA0    // 160: sprayer readings for the AgOpenWeb fork (Docs/PGN.md there)
#define PROCESS_DATA_PGN    0xA1    // 161: ISOBUS process data (DDI values) for the AgOpenWeb fork (Docs/PGN.md there)
#define HARDWARE_MESSAGE_PGN 0xDD   // 221: a text the program shows on its screen (the alarms), AgOpenGPS layout
#define ALARM_REPEAT_S      10      // while an alarm is on, the PGN 221 message is sent again this often
#define INVERT_REPEAT_S     10      // while the outputs are inverted on a POLARITY_FIXED board, that warning comes again this often
#define NO_RELAY_REPEAT_S   60      // while the program asks for a section no relay follows, that warning comes again this often
#define TOTAL_SAVE_S        10      // the litres applied go to flash this often while they change (zSensors.ino)
#define FLOW_TESTS_KEPT     10      // the flow meter tests kept in flash, the newest first (zSensorTest.ino)
#define START_WARNING_S     30      // how long the program's screen shows a restart nobody asked for (zPgn.ino)
#define SCREEN_NAME         "Sprayer"   // how the module's messages start on the program's screen
#define MODULE_KIND         KIND_SPRAYER   // what it tells the other modules it is (zPgnPeers.ino)
#define MAX_TOOL_SECTIONS   16      // PGN 235 has the widths of sections 1-16

// Output functions in the program's pin config (PGN 236), as the official Machine_UDP_v5 maps them:
//   0 nothing, 1-16 section 1-16, 17 hydraulic lower, 18 hydraulic raise, 19 tramline right,
//   20 tramline left, 21 geo stop
#define PIN_HYD_LOWER       17
#define PIN_GEO_STOP        21
// What a relay does inside the module (relayFn(), the page): 0 nothing, 1-64 that section, FN_OTHER + 1-5 the
// program's other functions (hydraulic lower, hydraulic raise, tramline right, tramline left, geo stop), and the
// two relays of the regulating valve (zRateControl.ino), which no section and no other function ever drives
#define FN_OTHER            100
#define FN_RATE_UP          (FN_OTHER + 6)
#define FN_RATE_DOWN        (FN_OTHER + 7)

// Rate control (zRateControl.ino): what it follows (cfg.rcBy) and what it is doing (rcState)
#define RC_OUTPUTS          (NUM_RELAYS + NUM_VALVE_PINS)   // what a regulating valve can be on: the relays, then the valve pins
#define RC_BY_FLOW          0       // the flow meter
#define RC_BY_PRESSURE      1       // the pressure and the nozzle chart
enum { RC_NO_VALVE, RC_OFF, RC_WAIT, RC_HOLD, RC_UP, RC_DOWN, RC_MAX_BAR, RC_MIN_BAR, RC_AT_END, RC_FALLING, RC_WRONG_WAY };

// ---------------------------------------------------------------- settings kept in flash
struct Settings
{
    uint8_t subnet[3] = { 192, 168, 5 };    // the program's subnet (PGN 201); the module is <subnet>.<ipLast>
    uint8_t ipLast = 123;                   // 123 = the machine module; another number for a second module
    String  apSsid, apPass;                 // the module's own Wi-Fi network
    bool    staOn = false;                  // also join the tractor's Wi-Fi network (where AgOpenWeb is)
    String  staSsid, staPass;
    String  host;                           // http://<host>.local/ on the tractor network
    // machine config from the program (PGN 238)
    uint8_t raiseTime = 2, lowerTime = 4, hydEnable = 0, invertOutputs = 0;
    uint8_t user1 = 0, user2 = 0, user3 = 0, user4 = 0;
    // output functions from the program (PGN 236): relays 1-8 = sections 1-8 until the program says otherwise.
    // AgOpenWeb sends its own pin config at start (its default is pins 1-6 = sections 1-6, 7-8 = none), so
    // for 8 sections set pins 7 and 8 to Section 7 and Section 8 in AgOpenWeb (Machine, Pin config).
    uint8_t pin[24] = { 1, 2, 3, 4, 5, 6, 7, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    // sensors fitted and their calibration
    uint8_t sensors = SENSOR_PRESSURE | SENSOR_FLOW;   // none: no PGN 160, no readings on the page
    float   pulsesPerLitre = 450.0f;        // YF-S201: about 450. The flow meter test finds it (zSensorTest.ino)
    float   pressureMaxBar = 10.0f;         // 0-10 bar sensor, 0.5 V = 0 bar, 4.5 V = full scale
    float   pressureDivider = 0.5f;         // the divider on the pressure signal: 10k / (10k + 10k)
    // the spraying, set on the page (Settings tab): the defaults are AgOpenWeb's
    float   targetRate = 0;                 // L/ha, 0 = no target
    float   nozzleSpacing = 0.5f;           // m between nozzles: a section's nozzles = its width / spacing
    float   nozzleFlow = 1.6f;              // L/min of one nozzle at nozzleBar, from the nozzle chart; 0 = no flow check
    float   nozzleBar = 3.0f;               // bar of that chart value
    float   minBar = 1.0f;                  // alarm below this while spraying, 0 = off
    float   maxBar = 6.0f;                  // alarm above this, 0 = off
    uint8_t flowTolerance = 20;             // %: flow alarm outside expected +- this
    // rate control (zRateControl.ino), set on the page: off, with no valve, until it is set up there
    uint8_t rcOn = 0;                       // 1 = the module moves the regulating valve by itself
    uint8_t rcWrong = 0;                    // 1 = the control stopped: the valve moved the wrong way (until the card is saved again)
    uint8_t rcUp = 0, rcDown = 0;           // the relays (1-NUM_RELAYS) that raise and lower the rate; 0 and 0 = no valve
    uint8_t rcBy = RC_BY_FLOW;              // what it follows: the flow meter, or the pressure and the nozzle chart
    uint8_t rcBand = 3;                     // %: nothing is corrected while the rate is this near the target
    uint8_t rcGain = 5;                     // 1-10: how long a pulse is for an error (10 = the whole error at once)
    float   rcTravel = 7.0f;                // s the valve takes from one end to the other (on its plate)
    // the tool's sections from the program (PGN 235): how many, and the widths of 1-16 in cm
    uint8_t  toolSections = 0;              // 0 = not heard yet
    uint16_t sectionCm[MAX_TOOL_SECTIONS] = {};
} cfg;

// ---------------------------------------------------------------- state
WiFiUDP     udp;
WebServer   server(80);
DNSServer   dns;
Preferences prefs;

uint64_t sectionsReq = 0;       // sections the program asks for, section 1 = bit 0 (PGN 239, 17-64 from PGN 229)
uint64_t sectionsOn  = 0;       // sections the relays really have open
uint64_t noRelay     = 0;       // sections the boom has or the program asks for that no relay follows (noRelayTick)
uint32_t relayBits   = 0;       // outputs on, relay 1 = bit 0
uint16_t sections239 = 0;       // sections 1-16 as the last PGN 239 (or 229) gave them
uint64_t sections229 = 0;       // sections 1-64 as the last PGN 229 gave them
uint8_t  secTop = 0;            // the highest section asked for since the start (the page shows that many)
uint8_t  uTurn = 0, hydLift = 0, tramline = 0, geoStop = 0;
float    gpsKmh = 0;
bool     isRaise = false, isLower = false;
uint32_t last239Ms = 0, last229Ms = 0, lastHelloMs = 0;     // last239Ms: a 229 counts too
uint32_t lastOtherMs = 0;   // the last PGN 239 itself: the lift, the tramline and the geo stop come in no other
bool     have239 = false, have229 = false, haveHello = false;
bool     linkOk = false;        // a PGN 239 arrived in the last NO_DATA_TIMEOUT_MS
bool     masterOn = true;
uint32_t count239 = 0, count229 = 0, countHello = 0, countCrcErr = 0, countOther = 0;

float    pressureBar = 0, sensorVolts = 0;
float    pressureFastBar = 0;       // the pressure now, hardly smoothed (the middle of the last three reads: zSensors.ino, peakFeed)
float    pressurePeakBar = 0;       // the highest pressure read since the start, or since the page forgot it (pressurePeakTick)
uint32_t pressurePeakAtMs = 0;      // when that was
bool     pressurePeakOpen = false;  // and whether a section was open then
float    pressureReached = 0;       // the highest of a high pressure alarm that is over, until the program is told (0: nothing to tell)
bool     pressureUnplugged = false; // the pressure sensor reads under 0.3 V (sensorsTick): a 0.5-4.5 V sensor never does
float    flowLpm = 0, totalLitres = 0;   // the litres applied: kept in flash (totalLoad / totalSave in zSensors.ino)
uint32_t totalPulses = 0;
uint32_t flowNoiseTotal = 0;        // edges on the flow wire left out as noise since the start (zSensors.ino flowIsr)

const char* startWhy = "";      // why the chip started (startRead), for the events, the page and the program's screen
uint8_t  startCode = 0;         // the chip's own reset code (esp_rom_get_reset_reason): tells the "other" watchdogs apart
bool     startUnexpected = false;   // a start nobody asked for: a voltage drop, a crash, a watchdog, power back while spraying

// What the module was doing, kept through a reset: a start nobody asked for (the watchdog, a crash, a voltage drop)
// says what it was doing just before (lastRunRead). On 23 Nov 2026 the module restarted by the watchdog on the
// tractor, with nothing to tell where it had stopped. RTC memory keeps this through a reset; a power off leaves
// anything in it (LAST_RUN_MAGIC tells). The flow meter's interrupt counts in it too: interrupts that went on after
// the last pass of loop() point at a flood of pulses (electrical noise on the meter's wire) that stopped the chip.
// The task watchdog (0.10.19) also writes in it the task each core was running when it fired: on the tractor the
// loop was running (flow pulses +1) and the Wi-Fi core was the one stuck, so its task is the cause.
// 0.10.20: the time of the loop's last pass, of the last relay change and of core 0's last idle moment. The same
// evening the module restarted by "watchdog (other)", with the relays just off: a relay change a few ms before the
// last pass points at the supply (the coils letting go), core 0 idle long after it at the loop stuck alone.
// 0.10.27: the time of the last flow pulse in us. On 4 Dec 2026 it restarted twice by "watchdog (other)", "at the web
// page" with 44 flow pulses after the loop's last pass, where they came at 2 Hz: the loop rested in the web server's 1 ms
// wait, and a burst of pulses in the last ms is noise on the wire as the chip stopped. The rest is a step of its own now.
#define LAST_RUN_MAGIC 0x53505234u  // "SPR4": the layout with the flow pulse's time
#define LAST_RUN_MAGIC_SPR3 0x53505233u // the layout before (0.10.20-0.10.26): step at the same place, the same numbers
struct LastRun
{
    uint32_t magic;             // LAST_RUN_MAGIC when the rest is a run of this program
    uint32_t upS;               // seconds up, at 1 Hz
    uint32_t isr;               // flow meter interrupts, counted in the interrupt itself
    uint32_t isrAtPass;         // isr at the last pass of loop()
    uint32_t pulsesLastS;       // flow meter pulses in the last whole second
    uint32_t heapMin;           // the least free heap since the start
    uint32_t relays;            // relayBits
    int8_t   rssi;              // the tractor network's signal, 0 = not joined
    uint8_t  apClients;         // devices on the own network
    uint8_t  step;              // the part of loop() it was in (STEP_*)
    uint8_t  alarms;            // sprayAlarms
    char     task0[16];         // the task core 0 (Wi-Fi, network) was running when the task watchdog fired, "" none
    char     task1[16];         // and core 1 (loop(), the web page)
    uint32_t passMs;            // millis() at the start of the loop's last pass
    uint32_t relayMs;           // millis() at the last relay change, 0 = none since the start
    uint32_t core0Ms;           // millis() when core 0 was last idle (core0Idle), 0 = never
    uint32_t passUs;            // micros() at the start of the loop's last pass
    uint32_t isrUs;             // micros() at the last flow meter pulse (flowIsr)
};
RTC_NOINIT_ATTR LastRun lastRun;    // not static: the test harness keeps it through a reset by this name

// The parts of loop(), for lastRun.step
enum : uint8_t
{
    STEP_START, STEP_UDP, STEP_WEB, STEP_DNS, STEP_SERIAL, STEP_BUTTON, STEP_SENSORS, STEP_HYD, STEP_FLOW,
    STEP_SEND, STEP_WIFI, STEP_TOTAL, STEP_RESTART, STEP_CORE, STEP_REST, STEP_COUNT
};
static const char* const STEP_NAME[STEP_COUNT] = {
    "the start", "program messages", "the web page", "own network DNS", "serial monitor", "IO0 button",
    "sensors and relays", "hydraulics", "flow and rate", "messages out", "Wi-Fi watch", "litres to flash",
    "a restart", "between passes", "resting"
};
bool     beforeKept = false;    // lastRunRead found what the module was doing before a start nobody asked for
bool     restartBefore = false; // and the loop was at "a restart", in this layout or the one before (a program update)
LastRun  lastRunBefore = {};    // that, for the events and /api/status

// The crash record (crashRead): after a crash the chip writes in a flash area of its own (ESP-IDF core dump) the
// task that crashed, where in the program and the calls that led there. A start and a program update keep it; the
// next crash writes over it.
enum : uint8_t { CRASH_NONE, CRASH_KEPT, CRASH_DAMAGED };
struct CrashInfo
{
    uint8_t  state;             // CRASH_*
    bool     isNew;             // not there, or another one, at the start before
    bool     same;              // written by this program (its fingerprint)
    char     task[16];          // the task that crashed
    char     why[120];          // the chip's reason (the panic's words, one line)
    uint32_t pc;                // where in the program
    uint32_t bt[8];             // the calls that led there, the latest first
    uint8_t  depth;
    char     prog[APP_ELF_SHA256_SZ];   // the fingerprint of the program that crashed (9 hex digits)
};
CrashInfo crash = {};

// worked out at 1 Hz from the readings (zRate.ino); -1 = none
float    openWidthM = 0;        // width of the open sections, m (from PGN 235)
uint8_t  openNozzles = 0;       // nozzles on the open sections
float    expectedLpm = -1;      // the flow the open nozzles should give at this pressure
float    rateLha = -1;          // actual application rate, L/ha (not while stopped or without the widths)
float    needBar = -1;          // the pressure that gives the target rate at this speed
float    hintKmh = -1;          // the speed that gives the target at the pressure limit, when the target needs more / less
uint8_t  sprayAlarms = 0;       // ALARM_* bits, on once they have lasted ALARM_CONFIRM_S
uint8_t  rcState = RC_NO_VALVE; // what the rate control is doing (RC_*, zRateControl.ino)
const char* rcWhy = "";         // why it waits (RC_WAIT)
float    rcError = 0;           // %: the rate against the target, as the control sees it (+ too much)
uint32_t rcPulses = 0;          // pulses given to the valve since the start
uint32_t rcUpMs = 0, rcDownMs = 0;  // and for how long each way, ms
uint32_t count235 = 0;

bool     staWasUp = false;
uint32_t restartAtMs = 0;       // the web page asked for a restart
#define  EVENT_LINES 12
char     eventLog[EVENT_LINES][96];     // the last events, for the page, the serial monitor and the program's day log
uint8_t  eventNext = 0;
uint32_t eventCount = 0;                // the lines written since the start: the number of the last one
uint32_t eventMs[EVENT_LINES];          // when each was written

// ---------------------------------------------------------------- prototypes (functions in the z*.ino files)
void settingsLoad();
bool settingsSave();
bool settingsSavePpl(float pulsesPerLitre);
void settingsResetWifi();
void wifiStart();
void wifiWatch();
IPAddress moduleIp();
void webStart();
void udpStart();
void udpPoll();
void sendSignOfLife();
void sendReadings();
void sendProcessData();
void sendAlarmMessage();
void noRelayTick();
void invertTick();
void logShareTick();
void sensorsTick();
void pressurePeakTick();
void pressureCalibChanged();
void pressurePeakRead(float* bar, uint32_t* atMs, bool* open);
void ratePeakForget();
float pressurePeakTake();
void pressurePeakForget();
uint64_t noRelaySections();
void totalLoad();
bool totalSave();
bool totalReset();
void totalTick();
uint32_t flowPulsesSoFar();
void flowTestLoad();
void flowTestTick();
String flowTestJson();
void apiFlowTestPost();
void apiFlowTestsGet();
bool flowMeterTested();
void flowTestValueTyped();
bool flowTestRunning();
void startNoteTick();
const char* noRelayWhere();
void peersStart();
void peersPoll();
void peersTick();
uint64_t relaySections();
uint64_t peerSections(bool* heard);
String peersJson();
void rateTick();
void rateArea();
void flowCalibSet(float pulsesPerLitre);
void outputsInit();
void outputsAllOff();
void hydTick();
void applyOutputs();
void cutOffInit();
void rateCutOff(uint32_t ms);
uint8_t relayFn(uint8_t i);
bool rcRelay(uint8_t i);
int  rcLevel(uint8_t n, bool on);       // the pin level of a valve output that is on or off (zRateControl.ino)
bool rcOutputsOk(uint8_t up, uint8_t down);
void rcInit();
void rcStop();
void rcGuard();
void rcPressureNow();
uint32_t rcRelayBits();
bool pressureTimed();
bool settingsSaveRc();
void rcTick();
int8_t rcMoving();
const char* rcJog(int8_t dir);
void rcSaved();
void rcFlowChanged();
extern bool flowOld;                     // zSensors.ino
void sensorsInit();
void readSensors();
void updateFlow();
void noteSectionsOpen();
void logEvent(const char* fmt, ...);
String defaultApSsid();
String moduleName();

// ---------------------------------------------------------------- small helpers
// ==== shared "pgn-checksum": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// AgOpenGPS checksum: sum of the bytes from the 3rd up to the one before the checksum
uint8_t pgnChecksum(const uint8_t* msg, size_t length)
{
    uint8_t sum = 0;
    for (size_t i = 2; i + 1 < length; i++) sum += msg[i];
    return sum;
}

bool staUp() { return cfg.staOn && WiFi.status() == WL_CONNECTED; }
// ==== end shared "pgn-checksum"
bool netUp() { return staUp(); }                  // on the tractor network (the sprayer has no network cable)

// ==== shared "xiao-network": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// A tractor with no router (22 Nov 2026): the tablet and this module join the WiFi of the AiO board's XIAO, with
// its WiFi bridge on (tractor Wi-Fi = the XIAO's network). That network has the module's numbers then (the AiO's,
// 192.168.5.x by default): the subnet stays as it is.
//   - The own network is at 192.168.4.1, as every ESP32 has it. A tractor network with those numbers too (the
//     subnet 192.168.4, as the first version of the XIAO's bridge had it) would leave neither working: two
//     networks with the same numbers on one module. With the subnet 192.168.4 the own network moves to 192.168.40.1.
//   - The XIAO sends this module its copy of each packet of the program, to its address only (a broadcast waits at
//     a WiFi access point for the next beacon, and may be lost). Such a copy comes from the network's own address,
//     <subnet>.1. While they come (viaGateway, GATEWAY_HOLD_MS after the last one) what this module sends goes to
//     that address only, and the XIAO passes it on to the program; the program's own broadcasts, which may arrive
//     late beside the copies, are left alone (an old section state after a newer one would switch a relay back for
//     a moment). The hold is longer than a broadcast is late, and than NO_DATA_TIMEOUT_MS: when the copies stop,
//     the sections close first, and only then do the broadcasts count again.
//   - The same holds with the program itself at <subnet>.1 (a tablet whose own hotspot is the tractor network): the
//     answers then go straight to it.
#define GATEWAY_HOLD_MS 3000
bool     viaGateway = false;
uint32_t viaGatewayMs = 0;      // the last packet of the program from the network's own address
uint32_t countBeside = 0;       // the program's own broadcasts left alone meanwhile

IPAddress apIp()
{
    const bool same = cfg.subnet[0] == 192 && cfg.subnet[1] == 168 && cfg.subnet[2] == 4;
    return IPAddress(192, 168, same ? 40 : 4, 1);
}

IPAddress gatewayIp() { return IPAddress(cfg.subnet[0], cfg.subnet[1], cfg.subnet[2], 1); }
// ==== end shared "xiao-network"

// ==== shared "log-event": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
void logEvent(const char* fmt, ...)
{
    char* b = eventLog[eventNext];
    const uint32_t s = millis() / 1000;
    eventMs[eventNext] = millis();
    int n = snprintf(b, sizeof(eventLog[0]), "%lu:%02lu ", (unsigned long)(s / 60), (unsigned long)(s % 60));
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b + n, sizeof(eventLog[0]) - n, fmt, ap);
    va_end(ap);
    Serial.println(b);
    eventNext = (eventNext + 1) % EVENT_LINES;
    eventCount++;
}
// ==== end shared "log-event"

static void ledSet(bool on)
{
#if LED_PIN >= 0
    digitalWrite(LED_PIN, on ? HIGH : LOW);
#endif
}

// LED: steady = on the tractor network and talking to the program; slow blink = on the network,
// no program; fast blink = not on the tractor network
static void ledTick()
{
    const uint32_t ms = millis();
    if (staUp() && linkOk)      ledSet(true);
    else if (staUp())           ledSet((ms / 500) % 2);
    else                        ledSet((ms / 125) % 2);
}

static void printStatus()
{
    Serial.printf("%s v%s  up %lu s  heap %u\n", FW_NAME, FW_VERSION, (unsigned long)(millis() / 1000), (unsigned)ESP.getFreeHeap());
    Serial.printf("Own network %s at %s, %d device(s)\n", cfg.apSsid.c_str(), apIp().toString().c_str(), WiFi.softAPgetStationNum());
    if (cfg.staOn) Serial.printf("Tractor network %s: %s, IP %s\n", cfg.staSsid.c_str(), staUp() ? "joined" : "not joined", WiFi.localIP().toString().c_str());
    else Serial.println("Tractor network: not set (web page > Wi-Fi)");
    Serial.printf("Program: %s | sections asked %08lX%08lX open %08lX%08lX | %.1f bar | %.1f L/min | %.1f L | master %s\n",
                  linkOk ? "talking" : "silent", (unsigned long)(sectionsReq >> 32), (unsigned long)sectionsReq,
                  (unsigned long)(sectionsOn >> 32), (unsigned long)sectionsOn, pressureBar, flowLpm, totalLitres, masterOn ? "on" : "off");
}

static void serialCommands()
{
    static char line[32];
    static uint8_t n = 0;
    while (Serial.available())
    {
        const char c = Serial.read();
        if (c == '\r') continue;
        if (c != '\n') { if (n < sizeof(line) - 1) line[n++] = c; continue; }
        line[n] = 0; n = 0;
        if      (!strcmp(line, "status"))      printStatus();
        else if (!strcmp(line, "restart"))     { logEvent("restart (serial)"); restartAtMs = millis() + 200; }
        else if (!strcmp(line, "wifi-reset"))  { settingsResetWifi(); logEvent("Wi-Fi settings back to the defaults (serial)"); restartAtMs = millis() + 200; }
        else if (!strcmp(line, "total-reset")) { logEvent(totalReset() ? "total set to 0 (serial)" : "total set to 0 (serial), but the module's memory did not take it"); }
        else if (line[0]) Serial.println("commands: status, wifi-reset, total-reset, restart");
    }
}

// The IO0 button held for 5 s while running: Wi-Fi settings back to the defaults
static void buttonTick()
{
    static uint32_t downSince = 0;
    if (digitalRead(BUTTON_PIN) == HIGH) { downSince = 0; return; }
    if (downSince == 0) { downSince = millis(); return; }
    if (millis() - downSince > 5000 && restartAtMs == 0)
    {
        settingsResetWifi();
        logEvent("IO0 held 5 s: Wi-Fi settings back to the defaults, restarting");
        for (int i = 0; i < 10; i++) { ledSet(i % 2); delay(100); }
        restartAtMs = millis() + 200;
    }
}

// Why the chip started, read once at the start: the events, the Module tab and the report say it, so a module that
// restarted by itself in the field (the supply voltage dropped, a crash, the watchdog) shows why. On the ESP32 the EN
// button reads as a power on. A power on while the program is already spraying is told apart in startNoteTick().
static void startRead()
{
    static char other[24];
    const esp_reset_reason_t r = esp_reset_reason();
    startCode = (uint8_t)esp_rom_get_reset_reason(0);
    startUnexpected = true;
    switch (r)
    {
    case ESP_RST_POWERON:   startWhy = "power on"; startUnexpected = false; break;
    case ESP_RST_SW:        startWhy = "restart asked"; startUnexpected = false; break;   // the page, an update, PGN 201, serial
    case ESP_RST_DEEPSLEEP: startWhy = "woke from sleep"; startUnexpected = false; break;
    case ESP_RST_BROWNOUT:  startWhy = "supply voltage dropped (brownout)"; break;
    case ESP_RST_PANIC:     startWhy = "program crash"; break;
    // three watchdogs (README, "Why the module started"): interrupts held 0.3 s, a task with no time for 5 s, the chip's own
    case ESP_RST_INT_WDT:   startWhy = "watchdog: interrupts stuck"; break;
    case ESP_RST_TASK_WDT:  startWhy = "watchdog: a task stuck"; break;
    case ESP_RST_WDT:       startWhy = "watchdog (other)"; break;
    default:
        snprintf(other, sizeof(other), "other (code %d)", (int)r);
        startWhy = other;
        break;
    }
}

// From lastRun: how long before the loop's last pass the relays last changed (a change in that pass counts as 0),
// and when core 0 was last idle from it (+ after it: core 0 went on while the loop stood still)
long relaysBeforePass(const LastRun& b) { const int32_t d = (int32_t)(b.passMs - b.relayMs); return d < 0 ? 0 : d; }
long core0FromPass(const LastRun& b) { return (int32_t)(b.core0Ms - b.passMs); }

// What the module was doing before this start (lastRun), kept when nobody asked for the start; then a new record.
static void lastRunRead()
{
    beforeKept = startUnexpected && lastRun.magic == LAST_RUN_MAGIC && lastRun.step < STEP_COUNT;
    // A restart asked for by the program before an update (SPR3) is told from its step alone: the update restarts the
    // module, and a restart that got stuck then is not a power dip (Sourcery on #217).
    restartBefore = startUnexpected && (lastRun.magic == LAST_RUN_MAGIC || lastRun.magic == LAST_RUN_MAGIC_SPR3) &&
                    lastRun.step == STEP_RESTART;
    if (beforeKept)
    {
        lastRunBefore = lastRun;
        lastRunBefore.task0[15] = lastRunBefore.task1[15] = 0;     // whatever the reset left, a string
    }
    memset(&lastRun, 0, sizeof(lastRun));
    lastRun.magic = LAST_RUN_MAGIC;
    lastRun.step = STEP_START;
    lastRun.heapMin = ESP.getMinFreeHeap();    // lastRunTick() fills it a second on: a restart before that read "0 kB"
}

// The flow pulses that came after the loop's last pass, and how many us after its start the last of them came
// (-1: none). Many in a ms or two, with the flow of the second before far lower, is a burst of noise on the wire.
long flowAfterUs(const LastRun& b)
{
    if (b.isr == b.isrAtPass) return -1;
    const int32_t d = (int32_t)(b.isrUs - b.passUs);   // a pulse just before passUs was taken counts as 0
    return d < 0 ? 0 : d;
}

// The events' lines about before (lastRunRead), after the start line
static void lastRunLog()
{
    if (!beforeKept) return;
    const LastRun& b = lastRunBefore;
    char burst[24] = "";
    const long us = flowAfterUs(b);
    if (us >= 0) snprintf(burst, sizeof(burst), " in %ld.%ld ms", us / 1000, (us % 1000) / 100);
    logEvent("before: up %lu s, at %s, flow %lu/s +%lu%s, heap min %lu kB, %d dBm", (unsigned long)b.upS, STEP_NAME[b.step],
             (unsigned long)b.pulsesLastS, (unsigned long)(b.isr - b.isrAtPass), burst, (unsigned long)(b.heapMin / 1024),
             (int)b.rssi);
    if (b.task0[0] || b.task1[0])
        logEvent("before: the watchdog found core 0 (Wi-Fi) on '%s', core 1 (loop) on '%s'", b.task0, b.task1);
    char relay[16] = "none", core0[16] = "never";
    if (b.relayMs) snprintf(relay, sizeof(relay), "%ld ms", (long)relaysBeforePass(b));
    if (b.core0Ms) snprintf(core0, sizeof(core0), "%+ld ms", (long)core0FromPass(b));
    logEvent("before: last relay change %s, core 0 idle %s (from the loop's last pass)", relay, core0);
}

// Core 0's idle task calls this each time it runs (ESP-IDF idle hook, the one the task watchdog uses): core 0 had time
// for nothing else then. Kept in lastRun, so a restart says whether core 0 was still idling after the loop's last pass.
static bool core0Idle()
{
    lastRun.core0Ms = millis();
    return true;                    // the core may wait for the next interrupt, as usual
}

// The crash record the chip keeps in flash (ESP-IDF core dump; the Arduino core writes it on a crash, the task watchdog
// too, and checks it at the start): read once at the start, for the events, the Firmware tab and the report. A record
// whose check fails was not written to the end: the chip stopped while writing it. Whether it is new is kept in flash
// as a small sum of it (namespace "crash"), so the events say a record once, the start after the crash. A damaged
// record's sum is of its size and of every byte the area holds of it: by its size alone, a second damaged record as
// long as the one before was not new, and that crash was told as "power dip or crash" (Sourcery on #221).
static uint32_t crashSum(const void* p, size_t n, uint32_t h)
{
    for (size_t i = 0; i < n; i++) h = (h ^ ((const uint8_t*)p)[i]) * 16777619u;
    return h;
}

static void crashRead()
{
    const esp_err_t check = esp_core_dump_image_check();
    uint32_t sum = 2166136261u, bySize = 0;
    if (check == ESP_ERR_INVALID_CRC)
    {
        size_t addr = 0, size = 0;
        esp_core_dump_image_get(&addr, &size);
        crash.state = CRASH_DAMAGED;
        sum = bySize = crashSum(&size, sizeof(size), sum ^ 0xDA);       // bySize: all its sum was before 0.10.35
        const esp_partition_t* area = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, NULL);
        static uint8_t piece[256];          // not on the stack
        if (area && size > area->size) size = area->size;
        for (size_t at = 0; area && at < size; at += sizeof(piece))
        {
            const size_t n = size - at < sizeof(piece) ? size - at : sizeof(piece);
            if (esp_partition_read(area, at, piece, n) != ESP_OK) break;
            sum = crashSum(piece, n, sum);
        }
    }
    else if (check == ESP_OK)
    {
        static esp_core_dump_summary_t cd;  // about 250 bytes: not on the stack
        if (esp_core_dump_get_summary(&cd) != ESP_OK) return;
        crash.state = CRASH_KEPT;
        memcpy(crash.task, cd.exc_task, sizeof(crash.task) - 1);
        crash.pc = cd.exc_pc;
        crash.depth = cd.exc_bt_info.depth < 8 ? cd.exc_bt_info.depth : 8;
        for (uint8_t i = 0; i < crash.depth; i++) crash.bt[i] = cd.exc_bt_info.bt[i];
        memcpy(crash.prog, cd.app_elf_sha256, sizeof(crash.prog) - 1);
        char mine[APP_ELF_SHA256_SZ] = "";
        esp_app_get_elf_sha256(mine, sizeof(mine));
        crash.same = !strcmp(mine, crash.prog);
        static char reason[200];
        if (esp_core_dump_get_panic_reason(reason, sizeof(reason)) != ESP_OK)
            snprintf(reason, sizeof(reason), "exception %lu at address 0x%08lx", (unsigned long)cd.ex_info.exc_cause,
                     (unsigned long)cd.ex_info.exc_vaddr);
        size_t n = 0;                   // one line: the line breaks of the panic's words as spaces
        for (size_t i = 0; reason[i] && n + 1 < sizeof(crash.why); i++)
        {
            const char c = reason[i] == '\n' || reason[i] == '\r' || reason[i] == '\t' ? ' ' : reason[i];
            if (c == ' ' && (n == 0 || crash.why[n - 1] == ' ')) continue;
            crash.why[n++] = c;
        }
        crash.why[n] = 0;
        sum = crashSum(crash.task, sizeof(crash.task), sum);
        sum = crashSum(&crash.pc, sizeof(crash.pc), sum);
        sum = crashSum(crash.bt, sizeof(crash.bt), sum);
        sum = crashSum(crash.prog, sizeof(crash.prog), sum);
    }
    else return;                        // no record (a blank area), or no area for it

    prefs.begin("crash", true);
    const uint32_t seen = prefs.getUInt("seen", 0);
    prefs.end();
    if (seen == sum) return;
    // a damaged record kept by its size alone (a program before 0.10.35) is the one seen then: not new, its sum kept anew
    crash.isNew = !(crash.state == CRASH_DAMAGED && seen == bySize);
    prefs.begin("crash", false);
    prefs.putUInt("seen", sum);
    prefs.end();
}

// The events' lines about a new crash record (crashRead), after the start line
static void crashLog()
{
    if (!crash.isNew) return;
    if (crash.state == CRASH_DAMAGED)
    {
        logEvent("crash record, new: damaged, the chip stopped while writing it");
        return;
    }
    logEvent("crash record, new: task '%s' (%s), %.28s", crash.task, crash.same ? "this program" : "older program", crash.why);
    char calls[48] = "";            // the first calls back (the latest is where it crashed); 4 fit in the line
    size_t n = 0;
    for (uint8_t i = 1; i < crash.depth && i < 5 && n < sizeof(calls); i++)
        n += snprintf(calls + n, sizeof(calls) - n, " 0x%08lx", (unsigned long)crash.bt[i]);
    logEvent("crash record: at 0x%08lx, from%s", (unsigned long)crash.pc, crash.depth > 1 ? calls : " -");
}

// The task watchdog's interrupt calls this (ESP-IDF esp_task_wdt_isr_user_handler) just before the restart, when a core
// has given its idle task no time for 5 s: the task each core is running then is the one that held it. Only core 0's
// idle task is watched (Arduino), so core 0's task is the cause: wifi (the radio), tiT (the network stack), async_udp
// (own network DNS), mdns, ipc0 (a flash write from the other core), sys_evt (Wi-Fi events). In an interrupt: no
// logging, no allocation, a plain copy into RTC memory.
static void copyTaskName(char* to, TaskHandle_t task)
{
    const char* name = task ? pcTaskGetName(task) : nullptr;
    size_t i = 0;
    if (name) for (; i < 15 && name[i]; i++) to[i] = name[i];
    to[i] = 0;
}

extern "C" void esp_task_wdt_isr_user_handler(void)
{
    copyTaskName(lastRun.task0, xTaskGetCurrentTaskHandleForCore(0));
    copyTaskName(lastRun.task1, xTaskGetCurrentTaskHandleForCore(1));
}

// At 1 Hz: what lastRun keeps besides the part of loop()
static void lastRunTick()
{
    lastRun.upS = millis() / 1000;
    const uint32_t heap = ESP.getMinFreeHeap();
    lastRun.heapMin = heap;
    lastRun.rssi = staUp() ? (int8_t)WiFi.RSSI() : 0;
    lastRun.apClients = (uint8_t)WiFi.softAPgetStationNum();
    lastRun.alarms = sprayAlarms;
}

// "watchdog (other)" is the RTC watchdog. ESP-IDF arms it only while the chip restarts (1 s, until the start takes
// over) and in its crash handler (10 s); the chip's own code tells which. 9: a restart did not get going within 1 s. A
// restart begins with a crash (a new crash record then), one asked for (the loop was at "a restart"), or the brownout
// detector (the supply under 2.43 V); with neither of the first two it was the supply, still too low to start again.
// 16: the crash handler stuck for 10 s, or the start for 9 s. On 4 Dec 2026 the module stopped twice with no crash
// record, the whole chip at once (core 0 idle +2 ms), with a burst of flow pulses on the wire and back on the network
// within a few seconds: a power dip, not the web page its loop was resting in.
// A crash record that is not new does not rule a crash out: a crash just like the one before (the same task, place and
// calls, a damaged record the same to the byte) writes the same record, so with one kept the start says both, in the 34
// characters the screen has after "Sprayer module restarted: " (Sourcery on #217). A new record, a damaged one too, is
// a crash: only the crash handler writes one. Code 16 keeps "watchdog (other)".
static void startWatchdogWhy()
{
    if (esp_reset_reason() != ESP_RST_WDT || startCode != RESET_REASON_CORE_RTC_WDT) return;
    if (crash.isNew && crash.state != CRASH_NONE) startWhy = "crash (restart stuck)";
    else if (restartBefore) startWhy = "restart asked (then stuck)";
    else if (crash.state != CRASH_NONE) startWhy = "power dip or crash (restart stuck)";
    else startWhy = "power dip (restart stuck)";
}

// ---------------------------------------------------------------- setup and loop
void setup()
{
    // The saved settings first: "off" is a level of the pin that depends on the program's "relay active high" setting
    // (relayLevel), so with it ticked the pins driven before it was read held every relay closed until the first
    // applyOutputs(), seconds later.
    settingsLoad();
    outputsInit();                  // relays off straight away (valves closed)
    pinMode(BUTTON_PIN, INPUT_PULLUP);
#if LED_PIN >= 0
    pinMode(LED_PIN, OUTPUT);
#endif
    Serial.begin(115200);
    delay(100);
    Serial.printf("\n%s v%s\n", FW_NAME, FW_VERSION);

    startRead();                    // why the chip started
    totalLoad();                    // the litres applied so far, from flash
    flowTestLoad();                 // the flow meter tests kept
    lastRunRead();                  // what it was doing before a start nobody asked for
    crashRead();                    // the crash record the chip keeps in flash
    startWatchdogWhy();             // which "other" watchdog: a power dip, a crash, a restart asked for
    logEvent("start: %s (chip code %u); %.1f L applied so far", startWhy, startCode, totalLitres);
    lastRunLog();
    crashLog();
    esp_register_freertos_idle_hook_for_cpu(core0Idle, 0);
    sensorsInit();
    rcInit();                       // the timer that ends the regulating valve's pulses
    wifiStart();
    udpStart();
    peersStart();
    webStart();
    cutOffInit();                   // the timer that switches the relays off when the loop is held
    logEvent("ready: module IP %u.%u.%u.%u on the tractor network, page at %s", cfg.subnet[0], cfg.subnet[1], cfg.subnet[2], cfg.ipLast, apIp().toString().c_str());
}

void loop()
{
    static uint32_t last50 = 0, last200 = 0, last1000 = 0;
    const uint32_t now = millis();

    lastRun.isrAtPass = lastRun.isr;    // the flow meter's interrupts so far (lastRun: what it was doing)
    lastRun.passMs = now;
    lastRun.passUs = micros();
    lastRun.step = STEP_UDP;
    udpPoll();                      // messages from the program
    peersPoll();                    // the other modules' "I am here"
    logShareTick();                 // the events to the program's day log, UDP 9991
    lastRun.step = STEP_WEB;
    server.handleClient();          // the web page
    lastRun.step = STEP_DNS;
    dns.processNextRequest();       // captive page on the own network
    lastRun.step = STEP_SERIAL;
    serialCommands();
    lastRun.step = STEP_BUTTON;
    buttonTick();
    lastRun.step = STEP_SENSORS;
    pressurePeakTick();             // the highest pressure, read every PEAK_EVERY_MS

    if (now - last50 >= 50)         // at 20 Hz
    {
        last50 = now;
        lastRun.step = STEP_SENSORS;
        readSensors();
        applyOutputs();
        noteSectionsOpen();         // the litres applied count while a section is open
        rateArea();                 // the area the open sections cover, for the L/ha
        rcGuard();                  // the regulating valve stands still when it must
        ledTick();
    }

    if (now - last200 >= 200)       // at 5 Hz, like the official module
    {
        last200 = now;
        lastRun.step = STEP_HYD;
        hydTick();
        sendSignOfLife();
    }

    if (now - last1000 >= 1000)     // at 1 Hz
    {
        last1000 = now;
        lastRun.step = STEP_FLOW;
        updateFlow();
        sensorsTick();              // a pressure sensor that is not there
        flowTestTick();             // a flow meter test running: its pressure
        rateTick();                 // L/ha, pressure for the target, alarms
        rcTick();                   // rate control: a pulse to the regulating valve when the rate is off the target
        lastRun.step = STEP_SEND;
        sendReadings();
        sendProcessData();
        sendAlarmMessage();
        startNoteTick();            // a restart nobody asked for, on the program's screen
        noRelayTick();              // a section with no relay: the log, the page, the program's screen
        invertTick();               // outputs inverted on a board that closes one way only
        peersTick();                // "I am here" to the other modules; the same IP as another one
        lastRun.step = STEP_WIFI;
        wifiWatch();
        lastRun.step = STEP_TOTAL;
        totalTick();                // the litres applied to flash while they change
        lastRunTick();
    }

    if (restartAtMs && (int32_t)(now - restartAtMs) >= 0)
    {
        lastRun.step = STEP_RESTART;
        totalSave();                // the last litres, so the restart keeps them
        rcStop();                   // the regulating valve stands still
        outputsAllOff();
        delay(100);
        ESP.restart();
    }
    // Rest 1 ms (one tick), so the other tasks get time. The web server did it in handleClient() while no browser was
    // connected (webStart turns that off): a restart then said "at the web page" when the module was only resting.
    lastRun.step = STEP_REST;
    vTaskDelay(1);
    lastRun.step = STEP_CORE;
}
