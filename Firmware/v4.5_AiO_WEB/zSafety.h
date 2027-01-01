/* zSafety.h - shared names for the autosteer safety code (zSafety.ino).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zSafety.h
// Included at the top of the main .ino, so every .ino file (and the automatic function
// prototypes) can use these names.
#ifndef ZSAFETY_H
#define ZSAFETY_H

#include <stdint.h>

// Why autosteer went off (zSafety.ino). The first ones come from the module itself: they go to
// the program's screen (PGN 221) and to the [status] messages. The last ones come from the
// program, which knows them already: they are shown on the web page, and SO_PROGRAM also writes
// one [status] line (the module only sees the program's bit go to 0).
enum SteerOff : uint8_t
{
    SO_NONE = 0,
    SO_SWITCH,      // steer switch turned off
    SO_BUTTON,      // steer button pressed
    SO_PRESSURE,    // pressure sensor kickout
    SO_CURRENT,     // current sensor kickout (motor current, Keya or analog)
    SO_ENCODER,     // steering wheel encoder kickout
    SO_WAS,         // WAS voltage out of range
    SO_SILENT,      // no steering data (PGN 254) from the program for 2.5 s
    SO_PROGRAM,     // the program turned it off (its button, end of the line, ...)
    SO_SPEED,       // the program sends a speed below 0.1 km/h
    SO_OTHER,
    SO_KEYA,        // AiO_WEB: Keya motor slip kickout (the driver turns the wheel against the motor)
    SO_KEYA_FAULT,  // AiO_WEB: the Keya reports a fault
    SO_ANGLE,       // AiO_WEB: wheel angle beyond the WAS map (+-50 deg)
    SO_FAST,        // AiO_WEB: the program's speed above the maximum (web page, default 25 km/h)
    SO_KEYA_LOST,   // AiO_WEB: no Keya heartbeat for 0.5 s (KeyaCANBUS.ino)
    SO_WAS_JUMP,    // AiO_WEB: the WAS angle jumped faster than wheels turn (plug out, broken wire)
    SO_STUCK,       // AiO_WEB: pushed at the Max Limit and the WAS angle did not follow (WAS unplugged, wheels held)
    SO_WAS_TEST,    // AiO_WEB: after a WAS jump, the angle did not follow the test push of the next engage (plug still out?)
    SO_KEYA_ZERO,   // AiO_WEB: a Keya without a WAS, its wheel zero not known (zKeyaZero.ino)
    SO_WHEEL_IMU,   // AiO_WEB: the wheel IMU is the WAS and its angle is not known (zWheelImu.ino; the value: WimuState)
    SO_TRACTOR      // AiO_WEB: a tractor steered through its own CAN bus (zTractorCan.ino; the value: TractorWhy)
};
#define SO_FROM_MODULE(c) (((c) >= SO_SWITCH && (c) <= SO_SILENT) || (c) >= SO_KEYA)

// zSafety.ino, used by the other files (declared here because some are one-line functions and
// the main .ino comes first)
extern volatile uint8_t loopStep;     // which part of loop() runs (for the watchdog report)
void  wdtFeed();
void  loopTick();                     // top of loop(): how long the loops take (the report, web page Firmware tab)
extern uint32_t loopCount, loopMaxUs, loopMax5Us;
#define LOOP_STEPS 17                 // buckets 0..16 for the parts of loop() (stepName; 20 firmware update, 21 receiver bridge: in 0)
void  loopAt(uint8_t step);           // loop(): the part that starts now (the time of each part, for the report)
extern uint32_t loopHz, loopStepAvgUs[LOOP_STEPS], loopStepMaxUs[LOOP_STEPS];
extern uint32_t steerLoopHz;          // steering loop rate, Hz (40 or 100, Autosteer.ino), last whole 5 s window
// AiO_WEB 4 Nov 2026: the Teensy's own temperature (its tempmon sensor), read at 1 Hz in loopTick()
extern float cpuTemp, cpuTempMax;     // degrees C now, and the highest since start-up (Firmware tab, report)
extern bool  cpuHot;                  // at or above CPU_HOT_C: a warning on the Status tab and on the program's screen
void  wdtStart();
// C linkage declared here, before the prototypes the Arduino IDE adds. The IDE writes its own
// prototype of wdtWarnC without extern "C" (it only sees extern "C" { } blocks), and a C++ declaration
// before the extern "C" definition stopped an earlier build in the IDE ("conflicting declaration of
// 'void wdtWarnC(const uint32_t*)' with 'C' linkage"). A C declaration first, then the IDE's, is allowed.
extern "C" void wdtWarnC(const uint32_t* frame);
extern "C" void faultHookC(const uint32_t* frame);    // the same for the crash hook
void  faultHookInstall();
void  wdtLongTimeout();
void  bootCapture();
void  bootReport();
bool  wasCheck(int16_t raw, bool read);
bool  wasBenchZero();
bool  wasVoltsOk();
bool  wasJumpCheck(int16_t raw);      // after wasCheck(): an angle change faster than wheels turn blocks autosteer
void  wasChecksIdle();                // a Keya or the wheel IMU is the wheel angle: what the two checks of the WAS found is let go
bool  steerStuckCheck(bool on, int16_t pwm, float angle, float setPoint);   // after the PID: the wheels must answer
bool  steerStuckBlocked();            // a steer switch left on after steerStuckCheck() turned autosteer off
int16_t wasTestPush(int16_t pwm, float angle, float setPoint);   // the PID: after a WAS jump, the first push is a short test
void  wasTestIdle();                  // steering off: a test push under way is dropped (the next engage starts it again)
bool  wasTestFailed();                // after the PID: the angle did not follow the test push, autosteer off (once)
extern bool wasTestNeed;              // zSafety.ino: a jump seen, the wheels not yet seen to answer a test push (zLeds.ino)
extern int16_t pwmAsk;                // Autosteer.ino: the PID's output before the motor direction (AutosteerPID.ino)
void    steerSideTake(int8_t balance, int8_t minExtra);   // AutosteerPID.ino: PGN 251's left / right balance (Autosteer.ino)
int16_t steerSideMin(bool toRight);   // AutosteerPID.ino: that side's Min To Move
int16_t steerSideMax(bool toRight);   // AutosteerPID.ino: the most that side is driven (Max Limit less the balance)
void  blockedAskNote();
uint32_t msStamp(uint32_t now);       // the start of a timer where 0 means "not running": never 0, never ahead of now
bool  keyaCheck();                    // KeyaCANBUS.ino
extern bool keyaBlock;                 // KeyaCANBUS.ino: autosteer blocked by a lost Keya heartbeat
extern bool keyaLost;                  // KeyaCANBUS.ino: no Keya heartbeat now (zWeb.ino)
extern bool wasOut;                    // zSafety.ino: WAS voltage out of range now (zLeds.ino)
extern bool wasJumpBlock;              // zSafety.ino: autosteer blocked by a jump of the WAS angle (zLeds.ino)
void  steerKick(uint8_t cause, int value);
void  steerNote254();
void  steerNote252();
void  steerNote251();
void  steerOnNote(bool on);
float pressureFiltered(float sample);
void  sensorViewNote(float v);
void  kickRestNote(bool high);         // the pressure / current sensor is at its limit now: with autosteer off = never on
extern bool kickAtRest;                // zSafety.ino: ...and has been for 3 s (the page's warning, zWeb.ino)
const char* steerStuckText();          // why the wheels did not follow, short (the page, zWeb.ino)
float sensorPeakNow();
void  safetyNoteHello();
void  hwMessage(const char* text, uint8_t seconds, bool warning);
const char* offName(uint8_t c);
const char* bootName(uint8_t w);
const char* stepName(uint8_t s);

// Why the Teensy started this time (zSafety.ino, from the i.MX RT reset status)
enum BootWhy : uint8_t
{
    BOOT_UNKNOWN = 0,
    BOOT_POWER,     // power on, or a reset from the Teensy's own chip (button, USB upload)
    BOOT_UPLOAD,    // JTAG reset (programming)
    BOOT_RESTART,   // software restart: web page, firmware update, the program's subnet change
    BOOT_WATCHDOG,  // the hardware watchdog: the firmware got stuck
    BOOT_CRASH,     // the firmware crashed (fault), the core restarted it
    BOOT_CRASH_WDT, // the firmware crashed and the watchdog restarted it
    BOOT_TEMP,      // the chip's temperature monitor
    BOOT_OTHER
};

#endif
