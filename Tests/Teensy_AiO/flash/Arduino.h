// Arduino.h - what FlashTxx.c needs of a Teensy 4.1, for flash.cpp. README of Tests/Teensy_AiO, "The last copy of an update".
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
volatile uint16_t* fake_wsr(void);      // the watchdog's service register: each touch is a feed
#ifdef __cplusplus
}
#endif
#define WDOG1_WSR (*fake_wsr())
#define __disable_irq()
#define __enable_irq()
