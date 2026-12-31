/* zSettings.h - the settings block saved in the EEPROM.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zSettings.h
// The runtime settings block (see zSettings.ino). Included at the top of the main .ino so every
// .ino file can read "cfg".
#ifndef ZSETTINGS_H
#define ZSETTINGS_H

#include <stdint.h>

#define SETTINGS_EEPROM_ADDR  200
#define SETTINGS_MAGIC        0x5A17
#define SETTINGS_VERSION      2         // 2: steering speeds, soft start, current kickout delay (a version 1 block is
                                        //    taken over with their defaults, settingsLoad)

// The GPS2 port (cfg.xiaoOff)
#define GPS2_AUTO 0     // automatic: the XIAO's or the second F9P's, found while running (zDualF9P.ino); "XIAO" before 26 Oct 2026
#define GPS2_OFF  1
#define GPS2_F9P  2     // "second F9P", chosen by hand before 26 Oct 2026: loaded as automatic (settingsLoad)

enum OutputMode : uint8_t
{
    OUT_STANDARD = 0,   // $GNGGA $GNVTG $GNTHS $INHPR per epoch (AgOpenWeb with PR #300)
    OUT_CLASSIC  = 1,   // one sentence per epoch (AgOpenGPS / AgIO, AgOpenWeb): UM982 $PAOGI, F9P / X20P $PANDA
    OUT_AUTO     = 2    // default: standard while AgOpenWeb sends the hello, classic otherwise (zStatus.ino)
};

// the program that talks to the module, told apart by its hello (PGN 200), see zStatus.ino
enum HostProgram : uint8_t
{
    HOST_NONE      = 0, // no hello yet
    HOST_AGOPENWEB = 1,
    HOST_AGOPENGPS = 2, // AgIO
    HOST_OTHER     = 3  // a hello that is neither
};
bool    outClassicNow();  // zStatus.ino: classic sentences now? (the setting, or in automatic mode the program)
uint8_t hostProgram();    // zStatus.ino: HostProgram of the last hellos

struct WebSettings
{
    uint16_t magic;
    uint8_t  version;
    uint8_t  outputMode;          // OutputMode
    uint8_t  classicNoDual;       // not used any more (classic: UM982 always $PAOGI, F9P / X20P $PANDA); kept for the block layout
    uint8_t  hprAcceptFloat;      // 1 = dual heading also with HPR QF 5 (float)
    uint8_t  epochWaitMs;         // max wait after a GGA for its VTG / HPR (20..100 ms)
    uint8_t  tm171SwapRollPitch;  // 1 = TM171 rotated 90 deg on the board
    int8_t   tm171YawSign;        // 0 = learn from the dual heading, +1 / -1 = forced
    uint8_t  xiaoOff;             // the GPS2 port (Serial2): GPS2_AUTO (0, default) = the XIAO's or the second F9P's,
                                  //     whichever is found (zDualF9P.ino, zXiao.ino); GPS2_OFF (1) = ignored.
                                  //     GPS2_F9P (2), saved by builds before 26 Oct 2026, is loaded as automatic
    uint8_t  autoSet;             // 1 = the automatic output mode was offered once (an older block: 0, see
                                  //       settingsLoad); was reserved[0] = 0
    uint8_t  wasCheckOff;         // 1 = WAS voltage check off (bench without a WAS). 0 = on (default; was
                                  //       reserved = 0, so settings saved by older versions get the check on), zSafety.ino
    uint8_t  wdtOff;              // 1 = hardware watchdog off (from the next start). 0 = on (default), zSafety.ino
    uint8_t  umSingle;            // 1 = UM982 with one antenna (no dual-antenna heading on the page; the receiver
                                  //       check loads ConfigUM982S.txt). 0 = two antennas (default; was reserved = 0)
    uint8_t  simMode;             // 1 = simulator mode, for the program's simulator only: GPS data is not sent to the
                                  //       program (AgOpenWeb stops its simulator while it gets GPS sentences, with or
                                  //       without a fix), zHandlers.ino. 0 = off (default; was reserved = 0)
    // AiO_WEB version 2 (from the AiO 26 firmware's ideas), Autosteer.ino / AutosteerPID.ino:
    uint8_t  steerMinKmhX10;      // below this speed (x 0.1 km/h, the program's speed) the wheels are not turned (default 2 = 0.2)
    uint8_t  steerMaxKmh;         // above this speed (km/h) autosteer is cut (default 25)
    uint8_t  softStartX10ms;      // soft start of the valve / motor (x 10 ms; 0 = off, the default): the output rises over
                                  //       this time when autosteer engages, and over half of it on a hard step or a reversal
    uint8_t  currentKickX10ms;    // pressure / current sensor (a Keya: its current) kickout only after the reading is high this long (x 10 ms;
                                  //       0 = at once; default 50 = 0.5 s), so a short peak does not switch autosteer off
                                  //       (the pressure sensor since 3 Nov 2026; the name stays, it is the EEPROM field)
    uint8_t  steerLoop100;        // 1 = steering loop at 100 Hz (10 ms, the WAS read at 250 Hz), 0 = 40 Hz (25 ms,
                                  //       the default; was reserved = 0, so settings saved by older builds keep 40 Hz),
                                  //       Autosteer.ino steerLoopApply
    uint8_t  checksum;
};

extern WebSettings cfg;          // defined in zSettings.ino
extern bool        cfgFromEeprom; // true: cfg came from the EEPROM (else defaults)
extern bool        settingsAutoSetNow; // this start switched older settings to the automatic mode
void settingsSave();             // zSettings.ino

// The module's role (README "Implement mode"), in an EEPROM block of its own: a steer module on the tractor (ROLE_TRACTOR,
// the default) or a GPS on an implement (ROLE_IMPLEMENT: its positions to UDP 9990 for renatorgr/AgOpenWeb's Implement GPS, nothing to the program's 9999, no
// steering, IP .130; zImplement.ino). Kept apart from the settings block, which has no room left: a version 3 block would
// be lost by a firmware that goes back to version 2 (the page's "Go back"), and this way "Restore defaults" or a damaged
// settings block never turns an implement's module into a second tractor GPS. Two records, written in turn, each
// [magic, 2 bytes][sequence][role][role ^ sequence ^ 0xA5], the first magic byte written last: a save cut short by the
// power leaves the record before it, so an implement's module never starts as a tractor's (zSettings.ino, roleSave).
// Read once at start-up (settingsLoad): a change takes effect at the next start.
#define ROLE_EEPROM_ADDR  240         // the two records at 240 and 248 (ROLE_RECORD_GAP)
#define ROLE_RECORD_GAP   8
#define ROLE_MAGIC        0x524C      // "RL"
#define ROLE_TRACTOR      0
#define ROLE_IMPLEMENT    1
#define IMPLEMENT_PORT    9990        // where an implement's positions go (AgOpenWeb uses 9999, 8888, 2233, 5174, 15555)
extern uint8_t roleNow;               // the role this start runs (zSettings.ino, roleLoad)
extern uint8_t roleSaved;             // the role saved: the page's choice, taken at the next start
inline bool implementMode() { return roleNow == ROLE_IMPLEMENT; }
void roleLoad();                      // from settingsLoad()
void roleSave(uint8_t role);          // the page (zWeb.ino): saved now, taken at the next start
void implementSend(const char* line, size_t n);                // zImplement.ino: one sentence to UDP 9990
void implementNoteProgram(const uint8_t* ip, bool hello);       // ...the program's computer heard (its hello, or corrections)
void implementWorkPoll();                                      // ...the WORK input read, from loop(): a level is taken when steady
bool implementWorkClosed();                                    // ...the level taken: closed to ground (sent as W1 / W0)

// What the three board LEDs mean (README "LEDs", zLeds.ino): the AiO 26 meanings (LED_MODE_V26, the default) or the old ones
// of the AiO v4 firmware this one started from (LED_MODE_OLD), chosen on the page's Settings tab and applied at once. In a
// record of its own, as the role: a bigger settings block would be lost by a firmware that goes back to version 2.
// [magic, 2 bytes][mode][mode ^ 0xA5]; a blank, damaged or half-written record (a power cut) reads as LED_MODE_V26. An older
// firmware never reads it. "Restore defaults" sets it back to LED_MODE_V26.
#define LEDMODE_EEPROM_ADDR 256
#define LEDMODE_MAGIC       0x4C44      // "LD"
#define LED_MODE_V26        0
#define LED_MODE_OLD        1
extern uint8_t ledMode;               // the LED meanings in use (zSettings.ino, ledModeLoad)
void ledModeLoad();                   // from settingsLoad()
void ledModeSave(uint8_t mode);       // the page (zWeb.ino): saved and used at once

// Where autosteer's wheel angle comes from (README "Wheel IMU"), chosen on the page's Settings tab and used at once: the
// WAS (WAS_FROM_SENSOR, the default; a Keya without a WAS gives it as before), or the wheel IMU node on the CAN bus
// (WAS_FROM_IMU, zWheelImu.ino). A record of its own, as the LEDs': one that is blank, damaged or cut short by the power
// reads as the WAS, and the WAS check stops autosteer when there is none. "Restore defaults" sets it back to the WAS.
#define WASFROM_EEPROM_ADDR 288       // after the roll check's record (264-283, zRollCheck.ino)
#define WASFROM_MAGIC       0x4157      // "WA"
#define WAS_FROM_SENSOR     0
#define WAS_FROM_IMU        1
extern uint8_t wasFrom;               // the choice in use (zSettings.ino, wasFromLoad)
void wasFromLoad();                   // from settingsLoad()
void wasFromSave(uint8_t from);       // the page (zWeb.ino): saved and used at once

// What is wired to the radio port (Serial3, the XBee socket's data pin), chosen on the page's Settings tab and used at once:
// the correction radio (PORT3_RADIO, the default), or the TM171 on the steered wheel (PORT3_WHEEL_TM171, README "Wheel IMU",
// zWheelImu.ino), with no node and no CAN bus. A record of its own, as the ones above: one that is blank, damaged or cut
// short reads as the radio. "Restore defaults" sets it back to the radio. An implement's module always has the radio there.
#define PORT3_EEPROM_ADDR 300         // after the start direction's record (296-299, zStartDir.ino)
#define PORT3_MAGIC       0x5033        // "P3"
#define PORT3_RADIO       0
#define PORT3_WHEEL_TM171 1
extern uint8_t port3;                 // the choice in use (zSettings.ino, port3Load)
void port3Load();                     // from settingsLoad()
void port3Save(uint8_t what);         // the page (zWeb.ino): saved and used at once

// A Keya soft near the set point (README "A Keya that shakes on the line", AutosteerPID.ino keyaSoftMin), chosen on the page's
// Settings tab and used at once: 0 off (the default), else over how much error its Min To Move comes in: 1 0.5, 2 1, 3 2,
// 4 3 deg. A record of its own, as the ones above: one that is blank, damaged or cut short reads as off. "Restore defaults"
// sets it back to off. Only a Keya reads it: a valve below its Min To Move does not turn the wheels at all.
#define KEYASOFT_EEPROM_ADDR 304      // after the radio port's record (300-303)
#define KEYASOFT_MAGIC       0x534B     // "KS"
#define KEYASOFT_MOST        4
extern uint8_t keyaSoft;              // the choice in use (zSettings.ino, keyaSoftLoad)
void keyaSoftLoad();                  // from settingsLoad()
void keyaSoftSave(uint8_t step);      // the page (zWeb.ino): saved and used at once
unsigned keyaSoftX10();               // the error it works over in tenths of a deg, 0 = off (AutosteerPID.ino)

// A tractor sold ready for autosteer, steered through its own CAN bus (README "Steer-ready tractors", zTractorCan.ino): its
// brand, chosen on the page's Settings tab and used at once; none (the default) sends nothing on the bus. A record of its
// own, as the two above. "Restore defaults" sets it back to none. The numbers are saved: never change one, add at the end.
// Not used while a Keya answers on the bus (it steers then), nor on an implement's module.
#define TRACTOR_EEPROM_ADDR 292
#define TRACTOR_MAGIC       0x4354      // "TC"
enum TractorBrand : uint8_t { TB_NONE = 0, TB_CLAAS, TB_VALTRA, TB_CASE, TB_FENDT, TB_JCB, TB_LINDNER, TB_CAT_LATE, TB_CAT_EARLY, TB_COUNT };
extern uint8_t tractorBrand;          // the choice in use (zSettings.ino, tractorLoad)
extern bool    isKeya;                // main .ino: a Keya heard on the CAN bus since the start
inline bool tractorSteer() { return tractorBrand != TB_NONE && !isKeya && !implementMode(); }   // the tractor's own steering is used
inline bool wheelOnPort3() { return port3 == PORT3_WHEEL_TM171 && !implementMode(); }   // the radio port is the wheel's TM171's, not the radio's
inline bool wasIsImu() { return wasFrom == WAS_FROM_IMU && !implementMode() && !tractorSteer(); }   // (an implement's GPS steers nothing; such a tractor gives its own angle)
void tractorLoad();                   // from settingsLoad()
void tractorSave(uint8_t brand);      // the page (zWeb.ino): saved and used at once

// AiO_WEB, 3 Nov 2026: a free-text note about this installation (wiring, calibration values, what was changed and when),
// typed on the web page (Settings tab) and kept in the EEPROM away from the settings block:
// [magic, 2 bytes][length, 2 bytes][the text]. Shown on the page and in the diagnostic report (/api/note, zWeb.ino).
#define NOTE_EEPROM_ADDR  1024
#define NOTE_MAGIC        0x4E54      // "NT"
#define NOTE_MAX          1200        // bytes of text (UTF-8: an accented letter takes 2); the page allows 1000 characters
extern char cfgNote[NOTE_MAX + 1];    // the note, '\0' ended (zSettings.ino)
void noteLoad();                      // from settingsLoad()
bool noteSave(const char* text, size_t n);   // false: too long, or characters that cannot be kept (nothing written)

#endif
