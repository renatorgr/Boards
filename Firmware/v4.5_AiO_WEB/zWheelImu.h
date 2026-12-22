/* zWheelImu.h - shared names for the wheel IMU (zWheelImu.ino).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zWheelImu.h
// Included at the top of the main .ino: KeyaCANBUS.ino (the CAN bus) and zWeb.ino (the page) come before
// zWheelImu.ino in the Arduino IDE's order, and call these.
#ifndef ZWHEELIMU_H
#define ZWHEELIMU_H

#include <stddef.h>
#include <stdint.h>

#define WIMU_CAN_YAW  0x300     // the node's yaw, 100 a second (standard 11-bit id; NikName227's wheel IMU node)
#define WIMU_CAN_INFO 0x301     // the node's own figures, once a second

struct Json;

// A standard (11-bit) CAN frame with one of the ids above (KeyaCANBUS.ino). True when it was the wheel IMU's.
bool   wimuFrame(uint32_t id, const uint8_t* buf, uint8_t len, uint32_t now);
// Every pass of loop(): the tractor IMU's new yaw, a lost node, the history (zWheelImu.ino)
void   wimuLoop(uint32_t now);
// The wheel IMU as the wheel angle sensor (wasIsImu(), zSettings.h), called by the steering loop (Autosteer.ino):
bool   wimuSteerCheck(bool used);     // true: autosteer must stay off, its angle is not known
float  wimuSteerAngle();              // the wheel angle, + = to the right (0 while not known)
void   wimuWasNote(int16_t raw);      // a WAS still fitted: its reading, for the page and the history only
void   wimuFromChanged();             // the choice was changed on the page (zWeb.ino)
extern bool    wimuBlock;             // autosteer blocked by it
extern uint8_t wimuBlockWhy;          // why it last went off by it (WimuState)
bool   wimuFault();                   // chosen, and the node or its IMU silent (the STEER LED, zLeds.ino)
const char* wimuStateText(uint8_t why);   // that, for the program's screen and the Messages
const char* wimuBlockText();          // why it blocks now ("": known again, only the steer switch is waited for)
// The web page: "wimu" in the steering object (/api/status), and the history as CSV rows from row number `from`
// on (/api/wimu); *next = the row number to ask next. Returns the bytes written (0 = no more rows).
void   wimuJson(Json& j, uint32_t now);
size_t wimuCsv(uint32_t from, char* out, size_t cap, uint32_t* next);

#endif
