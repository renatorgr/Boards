/* harness/bench.h - the bench: the board's IMU, one on J5, the CAN bus and the AiO board that listens
   Part of the wheel IMU node's test harness (folder Tests/WheelImu_Node of the Boards repository).
   Written 2027 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace bench
{
std::string fmt(const char* format, ...) __attribute__((format(printf, 1, 2)));

enum class J5 { Nothing, TM171, Bno085 };           // what sends on J5
struct Frame { uint32_t id; uint8_t d[8]; double at; };

// The LSM6DSK320X on the board: its two banks of registers, its fusion (a yaw of its own zero), its gyro
struct Chip
{
    bool    powered = true, answers = true;         // (answers: false - a broken track, every read gives 0xFF)
    bool    upsideDown = false;
    uint8_t main[128], emb[128];
    bool    cs = true, first = true, reading = false;
    uint8_t reg = 0;
    double  resetUntil = 0;                         // after a software reset it takes this long
    double  zero = 0;                               // the knuckle's yaw when the fusion started
    bool    fusion = false;
    float   biasDps[3] = { 0.4f, -0.3f, 0.25f };
    Chip() { powerOn(); }
    void    powerOn();
    uint8_t transfer(uint8_t out);
    uint8_t read(uint8_t r);
    void    write(uint8_t r, uint8_t v);
};

struct World
{
    // ---- what is fitted
    J5      j5 = J5::Nothing;
    double  j5Hz = 25;
    bool    j5UpsideDown = false;
    Chip    chip;
    // ---- what goes wrong
    int     j5Off = 0, j5Noise = 0, j5Errors = 0;   // the plug out (or no power: then another zero); rubbish; a byte in 50 wrong
    bool    j5Restarted = false;
    double  j5Zero = 0;
    int     aioOff = 0, canShort = 0, installRefused = 0;   // nobody on the bus to take the frames; CAN H on L; the controller does not start
    // ---- the knuckle: the tractor's heading and the wheel's angle together
    double  yaw = 0, rate = 0;
    double  now = 0;                                // seconds
    double  steadySince = 0;                        // the rate the same since then
    std::vector<double> past;                       // the yaw each ms
    std::function<double(double)> drive;            // the rate, deg/s, at each moment
    uint32_t seed = 1;
    uint32_t rnd() { seed = seed * 1664525u + 1013904223u; return seed >> 8; }

    // ---- the node
    bool    up = false;
    double  upAt = 0;
    bool    led = false, wdt = false;
    std::deque<uint8_t> rx;                         // J5's bytes waiting
    std::string said;                               // what it printed
    std::vector<std::pair<double, bool>> ledLog;
    void    power(bool on);                         // the program loaded again at each start: its variables fresh
    void    run(double seconds);
    void    j5Start();                              // the one on J5 has its power again
    void    tick();                                 // one ms of everything but the program

    // ---- the CAN controller
    enum Can { NotInstalled, Stopped, Running, BusOff, Recovering } can = NotInstalled;
    std::deque<Frame> tx;
    uint32_t alerts = 0;
    double  errSince = -1, recoverSince = -1;
    int     queueLen = 8;
    std::function<void(const Frame&)> heard;        // a frame on the bus, taken by the AiO board
    double  longestLoop = 0;

    World();
    ~World();
private:
    void*   lib_ = nullptr;
    void  (*setup_)() = nullptr;
    void  (*loop_)() = nullptr;
    double  nextJ5_ = 0, lastQos_ = 0;
    void    j5Send(const std::vector<uint8_t>& b);
};
extern World* W;
}
