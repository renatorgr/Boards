/* zTractorCan.h - shared names for a tractor steered through its own CAN bus (zTractorCan.ino).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zTractorCan.h
// Included at the top of the main .ino: Autosteer.ino, AutosteerPID.ino, KeyaCANBUS.ino and zSafety.ino come before
// zTractorCan.ino in the Arduino IDE's order, and call these. The choice itself (tractorBrand, tractorSteer()) is in zSettings.h.
#ifndef ZTRACTORCAN_H
#define ZTRACTORCAN_H

#include <stddef.h>
#include <stdint.h>

struct Json;

// Why the tractor's steering blocks autosteer, or why it last went off by it (the value of SO_TRACTOR, zSafety.h)
enum TractorWhy : uint8_t
{
    TW_NONE = 0,
    TW_SILENT,        // the steering controller is not heard
    TW_BRAND,         // another brand's is
    TW_NOT_READY,     // it says it is not ready (its switch off, a fault, the wheel turned by hand)
    TW_STOPPED,       // the same, while it steered
    TW_BUTTON,        // the tractor's steer button
    TW_FOLLOW,        // the wheels did not follow the commands
    TW_RIVAL,         // another guidance system steers on the same bus
    TW_KEYA,          // a Keya answered on the bus: it steers
    TW_COUNT
};

void    tcanBegin();                       // start-up and a change of the choice: starts again: listens, then claims the module's address
void    tcanFrame(uint32_t id, const uint8_t* b, uint8_t len, uint32_t now);   // a 29-bit frame (KeyaCANBUS.ino)
bool    tcanPressed(uint32_t now);         // the tractor's steer button was pressed (once per press)
void    tcanButtonOff();                   // ...in another steer switch mode than Button: it only turns autosteer off
bool    tcanSteerCheck(uint32_t now);      // every steering loop: true: autosteer must stay off
float   tcanSteerAngle();                  // the wheel angle, + = to the right, before Ackermann and the map
float   tcanMap(float angle);              // that angle through the brand's map
int16_t tcanPid(float error);              // the step of the commanded curve, instead of a PWM
void    tcanDrive(int16_t step, bool steer);   // the command, sent every steering loop, steering or not
bool    tcanFollowBad(bool on, float setPoint, uint32_t now);   // after it: true: the wheels do not follow, off now
bool    tcanReverse();                     // a Cat MT drives backwards: the set point is turned round
bool    tcanAtRest();                      // a Fendt: engaged at a standstill too
bool    tcanFault();                       // chosen, and not heard (the STEER LED, zLeds.ino)
void    tcanJson(Json& j, uint32_t now);   // the web page: "tractor" in the steering object
extern bool    tcBlock;                    // autosteer blocked by it
extern uint8_t tcBlockWhy;                 // why it last went off by it (TractorWhy)
const char* tcanWhyText(uint8_t why);      // that, for the program's screen and the Messages
const char* tcanBlockText();               // why it blocks now ("": ready again, only the steer switch is waited for)
const char* tcanBrandName(uint8_t brand);

#endif
