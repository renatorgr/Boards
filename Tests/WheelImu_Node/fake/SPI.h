/* fake/SPI.h - the SPI bus, with the bench's LSM6DSK320X on it
   Part of the wheel IMU node's test harness (folder Tests/WheelImu_Node of the Boards repository).
   Written 2027 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once
#include <cstdint>
#define MSBFIRST 1
#define SPI_MODE3 3
struct SPISettings { SPISettings(uint32_t, uint8_t, uint8_t) {} };
struct SpiBus
{
    void    begin(int sck, int miso, int mosi, int cs);
    void    end();
    void    beginTransaction(const SPISettings&) {}
    void    endTransaction() {}
    uint8_t transfer(uint8_t out);
};
extern SpiBus SPI;
