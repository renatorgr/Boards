/* helpers.h - small steps the scenarios share.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once
#include "checks.h"
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace bench
{
// The driver engages (or disengages) autosteer the way the kit is set up: AgOpenWeb's button, and the steer
// switch closed with a switch (a button kit uses the screen's button, which the firmware takes as the button)
inline void engage(World& w, bool on)
{
    w.aow.engage = on;
    if (w.ki.steerMode == 1) w.sw.steerClosed = on;
}

// The tablet with no network cable: AgOpenWeb on the XIAO's own WiFi (w.tab), the XIAO's WiFi bridge switched on.
// alone: there is no tablet on the network cable (w.aow off)
inline void wifiTablet(World& w, bool alone = true)
{
    w.xiao.fitted = true;
    w.xiao.bridge = true;
    w.tab.ss = w.aow.ss;
    w.tab.sc = w.aow.sc;
    w.tab.on = true;
    if (alone) w.aow.on = false;
}

// ... and its AutoSteer button (with the steer switch, as engage())
inline void engageWifi(World& w, bool on)
{
    w.tab.engage = on;
    if (w.ki.steerMode == 1) w.sw.steerClosed = on;
}

// Started, driving at kmh, AgOpenWeb steering for ms
inline void steerFor(World& w, float kmh, uint32_t ms)
{
    w.tractor.kmh = kmh;
    engage(w, true);
    w.run(ms);
}

// Driving straight at 6 km/h (autosteer off) across side slopes: the tractor's roll swings +-3 deg over 40 s, ms in all.
// The roll check (zRollCheck.ino) learns from this: which way the IMU's roll counts, then the normal difference
inline void sideSlopes(World& w, uint32_t ms)
{
    w.tractor.kmh = 6;
    w.tractor.wheelDeg = 0;
    for (uint32_t used = 0; used < ms; used += 100)
    {
        w.tractor.rollDeg = 3.0f * sinf((float)(w.now() % 40000) / 40000.0f * 2.0f * (float)M_PI);
        w.run(100);
    }
}

// The driver turns the wheels to wheelDeg at 25 degrees a second (a WAS faster than wheels turn is a fault: the jump
// check) and holds them there (autosteer off), ms in all
inline void driveWheels(World& w, float wheelDeg, uint32_t ms)
{
    uint32_t used = 0;
    while (fabsf(w.tractor.wheelDeg - wheelDeg) > 0.25f && used < ms)
    {
        w.tractor.wheelDeg += w.tractor.wheelDeg < wheelDeg ? 0.25f : -0.25f;
        w.run(10);
        used += 10;
    }
    w.tractor.wheelDeg = wheelDeg;
    if (used < ms) w.run(ms - used);
}

// A wheel IMU node on the CAN bus (zWheelImu.ino) learns from a drive: a U-turn to the right at 8 km/h (which way the
// node turns, the tractor IMU's yaw direction), then a straight pass (its zero from the GPS). The tractor's wheelbase
// is the module's own default (3.20 m): the harness's AgOpenWeb sends no vehicle geometry (PGN 247)
inline void wheelImuLearn(World& w)
{
    w.tractor.kmh = 8;
    driveWheels(w, 0, 5000);
    driveWheels(w, 25, 9700);           // about 180 degrees
    driveWheels(w, 0, 20000);
}

// The wheel IMU's history from the module's page (GET /api/wimu, in pieces as the page reads it): its CSV rows
inline std::vector<std::string> wheelImuRows(World& w, int& pieces, bool& ok)
{
    std::vector<std::string> rows;
    pieces = 0;
    ok = true;
    unsigned long from = 0;
    long long expect = -1, lastMs = -1;          // each row the one after the row before, its time later
    for (int i = 0; i < 60; i++)
    {
        const Http h = w.http("GET", "/api/wimu?from=" + std::to_string(from));
        if (h.code != 200 || h.body.compare(0, 5, "next,") != 0) { ok = false; break; }
        pieces++;
        const size_t nl = h.body.find('\n');
        const unsigned long next = strtoul(h.body.c_str() + 5, nullptr, 10);
        size_t a = nl + 1, got = 0;
        while (a < h.body.size())
        {
            size_t b = h.body.find('\n', a);
            if (b == std::string::npos) { ok = false; break; }
            rows.push_back(h.body.substr(a, b - a));
            char* end = nullptr;
            const long long id = strtoll(rows.back().c_str(), &end, 10);
            const long long ms = (end && *end == ',') ? strtoll(end + 1, nullptr, 10) : -1;
            if ((expect >= 0 && id != expect) || (i > 0 && got == 0 && id != (long long)from) || ms <= lastMs) ok = false;
            expect = id + 1;
            lastMs = ms;
            a = b + 1;
            got++;
        }
        if (!got || next <= from) break;
        from = next;
    }
    return rows;
}

// How long until the outputs are off (ms), at most maxMs
inline uint64_t msUntilOff(World& w, uint32_t maxMs)
{
    const uint64_t t0 = w.now();
    w.runUntil([&] { return !w.engaged(); }, maxMs);
    return w.now() - t0;
}

// A text on AgOpenWeb's screen or in the module's log (its web page's Messages) since the marks
inline bool told(World& w, size_t logMark, size_t screenMark, const std::string& text)
{
    return w.aio.logHas(text, logMark) || w.aow.screenHas(text, screenMark);
}

inline std::string lastScreen(World& w) { return w.aow.screen.empty() ? std::string("(nothing)") : w.aow.screen.back(); }

// the module's log since a mark, cut to n characters (for a detail)
inline std::string logSince(World& w, size_t mark, size_t n = 600)
{
    std::string s = w.aio.log.substr(std::min(mark, w.aio.log.size()));
    if (s.size() > n) s = "..." + s.substr(s.size() - n);
    for (auto& c : s) if (c == '\n' || c == '\r') c = ' ';
    return s;
}

// An RTCM 3 message: D3, the length, the payload (its first 12 bits the type), the CRC-24Q. The payload has no D3 byte, so
// what the module finds after a damaged message is what the scenario put there.
inline std::vector<uint8_t> rtcmMsg(uint16_t type, uint16_t len, uint32_t seed)
{
    std::vector<uint8_t> m = { 0xD3, (uint8_t)(len >> 8), (uint8_t)len };
    for (uint16_t i = 0; i < len; i++)
    {
        seed = seed * 1103515245u + 12345u;
        const uint8_t b = (uint8_t)(seed >> 16);
        m.push_back(b == 0xD3 ? 0xD2 : b);
    }
    m[3] = (uint8_t)(type >> 4);
    m[4] = (uint8_t)((type << 4) | (m[4] & 0x0F));
    uint32_t c = 0;
    for (uint8_t b : m)
    {
        c ^= (uint32_t)b << 16;
        for (int k = 0; k < 8; k++) { c <<= 1; if (c & 0x1000000u) c ^= 0x1864CFBu; }
    }
    c &= 0xFFFFFFu;
    m.push_back((uint8_t)(c >> 16));
    m.push_back((uint8_t)(c >> 8));
    m.push_back((uint8_t)c);
    return m;
}
}
