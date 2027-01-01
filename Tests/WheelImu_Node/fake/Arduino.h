/* fake/Arduino.h - as much of the ESP32's Arduino core as WheelImu_Node.ino uses, on the PC
   Part of the wheel IMU node's test harness (folder Tests/WheelImu_Node of the Boards repository).
   Written 2027 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#define CONFIG_IDF_TARGET_ESP32C3 1
#define HIGH 1
#define LOW 0
#define INPUT 1
#define OUTPUT 3
#define SERIAL_8N1 0x800001c
#define RAD_TO_DEG 57.295779513082320876798154814105
using std::isfinite;

// Time is the bench's: it only passes when the bench (or delay) lets it
uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
void enableLoopWDT();

// The USB port (what the node prints) and J5 (the TM171's or BNO085's wire)
struct UsbSerial
{
    void begin(unsigned long) {}
    void println(const char* s) { printf("%s\n", s); }
    __attribute__((format(printf, 2, 3))) void printf(const char* format, ...);
};
struct Uart
{
    void begin(unsigned long baud, uint32_t config, int rx, int tx);
    int  available();
    int  read();
};
extern UsbSerial Serial;
extern Uart Serial1;
