/* user_field_failures.cpp - things that break or go wrong in the field while autosteer works.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"
#include <fstream>
#include <sstream>

using namespace bench;
using namespace chk;

SCENARIO(User::FieldFailures, "was-unplugged-steering", "The WAS plug comes out while steering (the input floats to 3.9 V, inside the range)", allKits())
{
    World w(kit);
    w.startUp();
    w.tractor.x = -0.3f;
    steerFor(w, 8, 5000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.was.unplugged = true;
    w.expectOff("the WAS plug came out", 300);
    const uint64_t off = msUntilOff(w, 5000);
    w.run(3000);
    note("was-unplugged", fmt("outputs off %llu ms after the plug came out", (unsigned long long)off));
    must("off-fast", off <= 300, "Steering off within 0.3 s of the WAS plug coming out", fmt("%llu ms", (unsigned long long)off));
    tell("says-was", told(w, mark, smark, "WAS"), "Says it on AgOpenWeb's screen", lastScreen(w));
    w.expectOffEnd();
    w.ruleRightWay = false;
    reportRules(w);
}

// A plug on its way out does not always go straight to where the open input floats: the contact bounces, and the reading
// can pass the top of the range for a reading or two (a Puma's plug, 26 Oct 2026: 4.86 and 4.98 V at plug in and out)
// before it settles inside it. Too short for the voltage check (75 ms), and the jump check must still see the jump.
SCENARIO(User::FieldFailures, "was-unplugged-spike", "The WAS plug comes out with a spike past the range (4.95 V for 50 ms), then floats inside it (3.9 V)", allKits())
{
    World w(kit);
    w.startUp();
    w.tractor.x = -0.3f;
    steerFor(w, 8, 5000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    const uint64_t t0 = w.now();
    w.was.floatV = 4.95f;
    w.was.unplugged = true;
    w.expectOff("the WAS plug came out", 300);
    w.run(50);
    w.was.floatV = 3.93f;
    w.runUntil([&] { return !w.engaged(); }, 5000);
    const uint64_t off = w.now() - t0;
    w.run(3000);
    note("was-unplugged-spike", fmt("outputs off %llu ms after the plug came out", (unsigned long long)off));
    must("off-fast", off <= 300, "Steering off within 0.3 s of the WAS plug coming out", fmt("%llu ms", (unsigned long long)off));
    must("says-jump", w.aio.logHas("the angle jumped", mark), "The Messages say the angle jumped", logSince(w, mark, 300));
    tell("says-was", told(w, mark, smark, "WAS"), "Says it on AgOpenWeb's screen", lastScreen(w));
    w.expectOffEnd();
    w.ruleRightWay = false;
    reportRules(w);
}

// After a jump the block ends in 3 s even with the plug still out (a Puma, 25 Nov 2026: 11 s at a fake 23 deg). Since
// 26 Nov 2026 the next engage starts with a short test push the angle must follow: with the plug out it does not, so
// autosteer goes off again after a short, gentle push; with the plug back it does, and autosteer steers on.
SCENARIO(User::FieldFailures, "was-unplugged-reengage", "The WAS plug comes out, the driver engages again with it still out, then puts it back", allKits())
{
    World w(kit);
    w.startUp();
    w.tractor.x = -0.3f;
    steerFor(w, 8, 5000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.was.unplugged = true;
    w.expectOff("the WAS plug came out", 300);
    w.run(1000);
    engage(w, false);                          // the driver sees autosteer off, and waits past the 3 s block
    w.run(4000);
    w.expectOffEnd();
    Json st = w.status();
    must("test-needed", !st["steer"]["wasJump"].b && st["steer"]["wasTest"].b,
         "After the block, a test push is still needed (the plug is still out)",
         fmt("wasJump %d, wasTest %d", (int)st["steer"]["wasJump"].b, (int)st["steer"]["wasTest"].b));

    // engaged again twice with the plug still out: each time only the test push, then off
    w.ruleRightWay = false;                    // the module pushes by a fake angle: the real wheels can go either way
    uint64_t pushMs[2] = { 0, 0 };
    float moved[2] = { 0, 0 };
    for (int i = 0; i < 2; i++)
    {
        const float from = w.tractor.wheelDeg;
        const uint64_t on0 = w.engagedMs;
        float far = 0;
        w.watchers.push_back([&] { far = std::max(far, fabsf(w.tractor.wheelDeg - from)); });
        engage(w, true);
        w.expectOff("the WAS plug still out: only the test push", 1200);   // (the outputs start up to 0.2 s after the button)
        w.run(3000);
        w.watchers.pop_back();
        pushMs[i] = w.engagedMs - on0;
        moved[i] = far;
        engage(w, false);
        w.run(500);
        w.expectOffEnd();
    }
    note("test-push", fmt("plug out, two engages: outputs %llu ms and %llu ms, wheels moved %s and %s deg",
                          (unsigned long long)pushMs[0], (unsigned long long)pushMs[1], fmt1(moved[0]).c_str(), fmt1(moved[1]).c_str()));
    must("short-push", pushMs[0] <= 900 && pushMs[1] <= 900, "With the plug still out, each engage gives only a short test push (0.9 s at most)",
         fmt("%llu ms, %llu ms", (unsigned long long)pushMs[0], (unsigned long long)pushMs[1]));
    // (the bench's Danfoss is a linear valve: a third of its Max Limit turns the wheels at 12 deg/s, faster than a real one)
    must("small-push", moved[0] <= 10 && moved[1] <= 10, "The test push moves the wheels a few degrees at most, not to a stop",
         fmt("%s deg, %s deg", fmt1(moved[0]).c_str(), fmt1(moved[1]).c_str()));
    must("still-needed", w.status()["steer"]["wasTest"].b, "The test is still needed after a failed one (the next engage tests again)");

    // a third engage where the speed drops below the module's minimum steering speed (0.2 km/h) in the middle of the
    // test: the test pauses (no push, no failure) and goes on afterwards, never pushing more than 0.7 s in all
    {
        const float from = w.tractor.wheelDeg;
        float far = 0;
        uint32_t pushing = 0, pushAfter = 0;
        bool after = false;
        w.watchers.push_back([&] {
            far = std::max(far, fabsf(w.tractor.wheelDeg - from));
            if (w.tractor.moduleDps != 0) { pushing++; if (after) pushAfter++; }
        });
        const size_t m3 = w.aio.logMark();
        engage(w, true);
        w.expectOff("the WAS plug still out: only the test push", 3000);
        w.run(500);
        w.tractor.kmh = 0.12f;                 // sent as 0.1 km/h: steering on, below the module's 0.2: no push
        // the open input drifts 1.8 deg the pushed way meanwhile: no answer to the push
        for (int i = 0; i < 30; i++) { w.was.floatV += 0.0027f; w.run(50); }
        const bool failedInPause = w.aio.logHas("did not follow", m3);
        w.tractor.kmh = 8;
        after = true;
        w.run(1500);
        w.watchers.pop_back();
        engage(w, false);
        w.run(500);
        w.expectOffEnd();
        note("test-pause", fmt("speed below the minimum in the middle: pushed %u ms in all (%u ms after the pause), wheels moved %s deg",
                               pushing, pushAfter, fmt1(far).c_str()));
        must("pause-no-fail", !failedInPause, "A pause below the minimum speed does not end the test as failed", logSince(w, m3));
        must("pause-drift", !w.aio.logHas("followed the test push", m3), "The input drifting during the pause does not pass for wheels that followed", logSince(w, m3, 300));
        must("pause-total", pushing <= 800 && pushAfter >= 100 && w.aio.logHas("did not follow", m3),
             "With a pause, the test pushes again once the tractor drives, 0.7 s in all, then turns autosteer off",
             fmt("%u ms of push, %u ms of it after the pause", pushing, pushAfter));
    }
    tell("says-test", told(w, mark, smark, "test push"), "Says the angle did not follow the test push, on AgOpenWeb's screen",
         w.aio.logLine("test push"));

    // the plug back in (a jump too), standing still: no push while the tractor stands, the test once it drives
    w.was.unplugged = false;
    w.tractor.kmh = 0;
    w.run(4000);
    w.ruleRightWay = true;
    const float still = w.tractor.wheelDeg;
    engage(w, true);
    w.run(2000);
    must("no-push-standing", fabsf(w.tractor.wheelDeg - still) < 0.5f && w.status()["steer"]["wasTest"].b,
         "Standing still, the test push waits (the module does not turn the wheels below the minimum speed)",
         fmt("wheels moved %s deg", fmt1(fabsf(w.tractor.wheelDeg - still)).c_str()));
    const size_t mark2 = w.aio.logMark();
    w.tractor.kmh = 8;
    w.run(6000);
    st = w.status();
    must("test-passed", !st["steer"]["wasTest"].b && w.engaged(), "With the plug back, the wheels follow the test push and autosteer steers on",
         logSince(w, mark2));
    tell("says-ok", told(w, mark2, smark, "followed the test push"), "Says the wheels followed the test push", w.aio.logLine("followed the test push"));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "was-wire-cut", "The WAS signal wire breaks while steering (0 V)", { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 5000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.was.shortToGround = true;
    w.expectOff("the WAS wire broke", 200);
    const uint64_t off = msUntilOff(w, 5000);
    w.run(2000);
    must("off-fast", off <= 200, "Steering off within 0.2 s", fmt("%llu ms", (unsigned long long)off));
    tell("says-was", told(w, mark, smark, "WAS fault"), "Says 'WAS fault' on AgOpenWeb's screen", lastScreen(w));
    // the wire is mended: autosteer comes back only when the driver engages again
    w.was.shortToGround = false;
    w.expectOffEnd();
    w.run(3000);
    w.ruleRightWay = false;
    reportRules(w);
}

SCENARIO(User::FieldFailures, "was-converter-silent",
         "The WAS on the differential input, its zero at 1.2 V, steering a tight turn to the left: the board's converter stops answering (0 V would be one degree from where the wheels are)",
         { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss })
{
    World w(kit);
    w.was.centreV = 1.2f;
    w.aow.ss.wasOffset = (int16_t)lroundf(6805.0f - w.was.centreV / (6.144f / 16384.0f));
    w.aow.sc.singleWas = false;
    w.startUp();
    w.aow.guide = false;
    w.aow.setDeg = 0;
    steerFor(w, 6, 2000);
    w.aow.setDeg = -25.5f;
    w.run(6000);
    must("turning", w.engaged() && fabsf(w.tractor.wheelDeg + 25.5f) < 2, "Steering the turn", fmt("engaged %d, %.1f deg", (int)w.engaged(), w.tractor.wheelDeg));
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.aio.dev.i2c[1].erase(0x48);
    w.expectOff("the WAS converter stopped answering", 200);
    const uint64_t off = msUntilOff(w, 3000);
    must("off-fast", off <= 200, "Steering off within 0.2 s", fmt("%llu ms", (unsigned long long)off));
    w.run(2000);
    must("says", w.aio.logHas("does not answer - autosteer blocked", mark) && told(w, mark, smark, "WAS converter"), "Says so in Messages and on the program's screen", lastScreen(w));
    w.aio.dev.i2c[1][0x48] = &w.ads;
    w.expectOffEnd();
    w.run(3000);
    must("back", w.status()["steer"]["wasOut"].num() == 0 && fabs(w.status()["steer"]["wasV"].num() - (w.was.centreV + w.was.vPerDeg * w.tractor.wheelDeg)) < 0.1, "It answers again: the voltage is back", fmt("%.2f V", w.status()["steer"]["wasV"].num()));
    w.ruleRightWay = false;
    reportRules(w);
}

// Its answers come, and each is the conversion of before: the one asked for was not taken
SCENARIO(User::FieldFailures, "was-converter-old-reading", "Steering, the board's WAS converter no longer takes the request for a new reading: it gives the last one again and again",
         { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    w.aow.guide = false;
    w.aow.setDeg = 10;
    steerFor(w, 6, 4000);
    must("turning", w.engaged(), "Steering a turn");
    const size_t mark = w.aio.logMark();
    w.ads.refuses = true;
    w.expectOff("the WAS converter gave old readings", 200);
    const uint64_t off = msUntilOff(w, 3000);
    must("off-fast", off <= 200, "Steering off within 0.2 s", fmt("%llu ms", (unsigned long long)off));
    w.run(2000);
    must("says", w.aio.logHas("does not answer - autosteer blocked", mark), "Says so in Messages", w.aio.logLine("WAS", mark));
    w.ads.refuses = false;
    w.expectOffEnd();
    w.run(2000);
    must("back", w.status()["steer"]["wasOut"].num() == 0, "It takes them again: the WAS is back");
    w.ruleRightWay = false;
    reportRules(w);
}

SCENARIO(User::FieldFailures, "was-converter-late",
         "The board's converter does not answer as the module starts, AutoSteer is pressed and left on, and the converter answers 20 s later",
         { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss, Kit::Um982Keya })
{
    World w(kit);
    w.aio.dev.i2c[1].erase(0x48);
    w.startUp();
    steerFor(w, 8, 10000);
    must("off-without", w.engagedMs == 0, "No steering without the converter", fmt("%llu ms of outputs", (unsigned long long)w.engagedMs));
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.aio.dev.i2c[1][0x48] = &w.ads;
    w.run(10000);
    must("waits", w.engagedMs == 0, "It answers: nothing steers by itself, with the AutoSteer button left on all that time", fmt("%llu ms of outputs", (unsigned long long)w.engagedMs));
    must("says", told(w, mark, smark, "AutoSteer off and on"), "Says on the program's screen to turn AutoSteer off and on", lastScreen(w));
    engage(w, false);
    w.run(150);                                // (a quick double press)
    engage(w, true);
    w.run(8000);
    must("steers", w.engaged() && fabsf(w.tractor.x - w.aow.lineX) < 0.15f, "AutoSteer off and on: it steers, with no restart",
         fmt("steering %d, %.2f m off, screen: %s", (int)w.engaged(), w.tractor.x - w.aow.lineX, lastScreen(w).c_str()));
    must("steer-hello", !w.aow.heardPgn(126).empty(), "Answers AgOpenWeb's hello as a steer module again", fmt("%zu steer hellos", w.aow.heardPgn(126).size()));
    must("one-start", w.aio.boots == 1, "No restart", fmt("%u starts", w.aio.boots));
    reportRules(w);
}

// Found by CodeRabbit: the sections were taken with the steering data, which a module with no converter leaves alone
SCENARIO(User::FieldFailures, "was-converter-none-sections",
         "The board's converter never answers, and the sprayer's sections 1 to 3 are on in the program: the Machine tab shows them asked for", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.aio.dev.i2c[1].erase(0x48);
    w.startUp();
    w.aow.sections = 0x0107;
    fake::UdpPacket p;                          // the sprayer module's PGN 160, a broadcast: with it the page has the tab
    p.us = fake::clockUs;
    p.src = IPAddress(192, 168, 5, 123);
    p.dst = IPAddress(192, 168, 5, 255);
    p.srcPort = p.dstPort = 9999;
    p.data = { 0x80, 0x81, 0x7B, 0xA0, 10, 235, 0, 0xE2, 0x04, 100, 0, 0, 0, 1, 0x07, 0 };
    for (size_t i = 2; i < p.data.size() - 1; i++) p.data.back() += p.data[i];
    w.aio.dev.udpIn[9999].push_back(p);
    w.run(2000);
    const Json st = w.status();
    must("asked", st["mach"]["cmd"].str().find("107") != std::string::npos, "The Machine tab shows the sections the program asks for", st["mach"]["cmd"].str());
    must("off-without", w.engagedMs == 0, "No steering without the converter");
    reportRules(w);
}

// Found by CodeRabbit: the Teensy core's write waits up to 120 ms for a computer that has the port open and does not read
SCENARIO(User::FieldFailures, "usb-laptop-stops-reading", "A laptop on the USB port with the serial monitor open goes to sleep: the module's lines find no room while it steers",
         { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    const std::string before = w.http("GET", "/api/log").body;
    const int next = atoi(before.c_str() + std::min(before.size(), before.find("\"next\":") + 7));
    w.aio.dev.serial[0].usbStuck = true;
    w.aio.resetLoopMax();
    engage(w, false);
    w.run(1000);
    engage(w, true);
    w.run(4000);
    must("loop-time", w.aio.loopMaxUs < 50000, "No loop() pass longer than 50 ms while steering", fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    must("steers", w.engaged(), "It steers on");
    const std::string page = w.http("GET", fmt("/api/log?after=%d", next - 1)).body;
    w.aio.dev.serial[0].usbStuck = false;
    must("line-told", next > 1 && page.find("Autosteer OFF") != std::string::npos, "The page has the lines written meanwhile", page.substr(0, 300));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "was-converter-late-cable-out",
         "The same, with the network cable out for 15 s while the converter comes back: AutoSteer is still on in the program when the cable is in again",
         { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss, Kit::Um982Keya })
{
    World w(kit);
    w.aio.dev.i2c[1].erase(0x48);
    w.startUp();
    steerFor(w, 8, 5000);
    w.cableIn = false;
    w.run(1000);
    w.aio.dev.i2c[1][0x48] = &w.ads;
    w.run(14000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.cableIn = true;
    w.run(8000);
    must("waits", w.engagedMs == 0, "The cable in again: nothing steers by itself, with the AutoSteer button left on", fmt("%llu ms of outputs", (unsigned long long)w.engagedMs));
    (void)mark; (void)smark;
    engage(w, false);
    w.run(500);
    engage(w, true);
    w.run(8000);
    must("steers", w.engaged() && fabsf(w.tractor.x - w.aow.lineX) < 0.15f, "AutoSteer off and on: it steers, with no restart",
         fmt("steering %d, %.2f m off, screen: %s", (int)w.engaged(), w.tractor.x - w.aow.lineX, lastScreen(w).c_str()));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "keya-lost", "The Keya's CAN cable comes off while steering", { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 5000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.keya.canWired = false;
    w.ruleRightWay = false;                    // the Keya runs on its last command until its own timeout: nobody can stop it sooner
    w.expectOff("the Keya stopped answering", 700);
    w.run(3000);
    tell("says-keya", told(w, mark, smark, "Keya not responding"), "Says the Keya does not answer, on AgOpenWeb's screen", lastScreen(w));
    must("blocked", w.status()["steer"]["keyaBlock"].b || w.aio.logHas("autosteer off and blocked", mark), "Autosteer blocked until the Keya answers");
    w.keya.canWired = true;
    w.run(2000);
    w.expectOffEnd();
    reportRules(w);
}

// A Keya with no WAS loses its power for a moment (a loose fuse): it counts from 0 again when the power is back, so the
// zero found before is wrong by however far the wheels moved meanwhile. It is forgotten when the heartbeat stops
// (zKeyaZero.ino) and found again by driving straight.
SCENARIO(User::FieldFailures, "keya-no-was-power-blip",
         "A Keya with no WAS loses its power for 1 s while steering and the driver turns the wheel meanwhile: the old zero is forgotten, found again driving straight",
         { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;
    w.aow.sc.singleWas = false;
    w.tractor.wheelbase = 3.20f;
    w.startUp();
    w.tractor.kmh = 6;
    w.run(5000);                               // straight: the zero is found
    must("found", w.status()["steer"]["kzKnown"].b, "Finds the zero driving straight", w.aio.logLine("Keya wheel zero"));
    w.tractor.x = -0.3f;
    engage(w, true);
    w.run(8000);
    size_t mark = w.aio.logMark();
    w.ruleRightWay = false;                    // the Keya without power: nobody can stop or turn it
    w.keya.powered = false;
    w.expectOff("the Keya lost its power", 700);
    w.tractor.handDps = 10;                    // the driver takes the wheel: 5 deg to the right
    w.run(500);
    w.tractor.handDps = 0;
    w.run(500);
    w.keya.powered = true;                     // back: it counts from 0 with the wheels 5 deg right
    w.run(2000);
    Json st = w.status();
    must("forgotten", w.aio.logHas("Keya wheel zero forgotten", mark) && !st["steer"]["kzKnown"].b && st["steer"]["kzBlock"].b,
         "The zero is forgotten with the heartbeat, autosteer stays blocked", w.aio.logLine("Keya wheel zero"));
    engage(w, false);                          // AgOpenWeb's button off and on
    w.run(500);
    size_t smark = w.aow.screen.size();
    mark = w.aio.logMark();
    engage(w, true);
    w.run(2000);
    tell("told-straight", told(w, mark, smark, "drive straight"), "Says on AgOpenWeb's screen to drive straight to find the zero", lastScreen(w));
    engage(w, false);
    w.tractor.handDps = -10;                   // the driver puts the wheels straight and drives on
    w.run(500);
    w.tractor.handDps = 0;
    w.run(1000);
    w.expectOffEnd();
    mark = w.aio.logMark();
    w.run(5000);
    st = w.status();
    must("found-again", w.aio.logHas("Keya wheel zero found driving straight", mark) && fabsf((float)st["steer"]["was"].num() - w.tractor.wheelDeg) < 0.6f,
         "Found again, the angle sent is the wheels'", fmt("sent %.2f deg, wheels %.2f deg", st["steer"]["was"].num(), w.tractor.wheelDeg));
    reportRules(w);
}

// Shorter than the 500 ms the heartbeat may be gone for: the module sees no loss, but the Keya counts from 0 again
SCENARIO(User::FieldFailures, "keya-no-was-short-blip",
         "A Keya with no WAS loses its power for 0.3 s with the wheels turned: its zero is forgotten; and the counts per degree changed in the program leave the zero right",
         { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;
    w.aow.sc.singleWas = false;
    w.tractor.wheelbase = 3.20f;
    w.keya.motorDeg = 6 * 15;                  // powered with the wheels 6 deg left, then put straight
    w.startUp();
    w.tractor.kmh = 6;
    w.run(5000);
    must("found", w.status()["steer"]["kzKnown"].b, "Finds the zero driving straight", w.aio.logLine("Keya wheel zero"));

    w.tractor.kmh = 0;
    w.aow.ss.counts += 40;
    w.aow.sendSettings();
    w.run(1000);
    Json st = w.status();
    must("counts-changed", fabsf((float)st["steer"]["was"].num() - w.tractor.wheelDeg) < 0.6f, "Other counts per degree: the wheels straight still read 0",
         fmt("sent %.2f deg, wheels %.2f deg", st["steer"]["was"].num(), w.tractor.wheelDeg));

    w.tractor.handDps = 10;                    // the driver turns the wheels 5 deg to the right
    w.run(500);
    w.tractor.handDps = 0;
    w.run(500);
    const size_t mark = w.aio.logMark();
    w.keya.powered = false;
    w.run(300);
    w.keya.powered = true;
    w.run(1000);
    st = w.status();
    must("no-loss-said", !w.aio.logHas("no heartbeat for", mark), "Too short for the heartbeat check", w.aio.logLine("no heartbeat", mark));
    must("forgotten", w.aio.logHas("Keya wheel zero forgotten", mark) && !st["steer"]["kzKnown"].b && st["steer"]["kzBlock"].b,
         "The zero is forgotten, autosteer blocked until it is found again", fmt("angle sent %.1f deg, wheels %.1f deg", st["steer"]["was"].num(), w.tractor.wheelDeg));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "keya-lost-was-back", "The WAS wire breaks and is mended while the Keya's CAN cable is off", { Kit::Um982Keya })
{
    World w(kit);
    w.aow.sc.steerSwitch = true;               // a steer switch, left on all through: both blocks stay
    w.sw.steerClosed = true;
    w.startUp();
    steerFor(w, 8, 5000);
    w.ruleRightWay = false;                    // the Keya runs on its last command until its own timeout
    w.was.shortToGround = true;                // the WAS check blocks
    w.expectOff("the WAS wire broke", 700);
    w.run(1500);
    w.keya.canWired = false;                   // and the Keya stops answering
    w.run(3000);
    w.was.shortToGround = false;               // the WAS is mended; the Keya is still lost
    w.run(2000);
    w.aow.engage = false;                      // AgOpenWeb's button off and on; the steer switch stays on
    w.run(500);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.aow.engage = true;                       // AgOpenWeb asks to steer again
    w.run(2000);
    const std::string last = lastScreen(w);
    note("screen", last);
    must("says-keya", w.aow.screenHas("Keya not responding", smark) && last.find("Keya not responding") != std::string::npos,
         "AgOpenWeb's screen says the Keya still does not answer, not only that the WAS is back", last);
    tell("logs-both", w.aio.logHas("Keya motor does not answer", mark) && w.aio.logHas("WAS is back in range", mark),
         "The module's log keeps both reasons", w.aio.logLine("[status]"));
    w.expectOffEnd();
    reportRules(w);
}

SCENARIO(User::FieldFailures, "keya-fault", "The Keya reports an over-current fault while steering", { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 5000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.keya.faults = 1 << 6;                    // byte 7 bit 6: over current
    w.run(1000);
    must("off", w.keya.speedCmd == 0 || !w.keya.enabled, "The Keya is told to stop", fmt("enabled %d, speed %d", w.keya.enabled, w.keya.speedCmd));
    tell("says-fault", told(w, mark, smark, "Keya motor fault") || told(w, mark, smark, "over current"), "Says which fault", lastScreen(w));
    w.ruleSteerOnlyWhenAsked = false;          // AgOpenWeb still asks: the fault is the module's reason to stop
    reportRules(w);
}

SCENARIO(User::FieldFailures, "firmware-hangs", "The firmware stops (a hang) while steering: the watchdog", allKits())
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    w.expectWatchdog = true;
    w.ruleRightWay = false;                    // a hung loop leaves the outputs as they were until the watchdog warning
    w.keya.cmdTimeoutMs = 60000;               // (the Keya's own timeout is not documented: here it has none that helps)
    w.aio.hung = true;
    const size_t smark = w.aow.screen.size();
    const uint64_t off = msUntilOff(w, 6000);
    note("hang", fmt("outputs off %llu ms after the hang", (unsigned long long)off));
    must("off-by-warning", off <= 1600, "Outputs off by the watchdog warning (1.5 s), a Keya too, before the restart", fmt("%llu ms", (unsigned long long)off));
    w.ruleSteerOnlyWhenAsked = false;          // AgOpenWeb keeps asking: the hang is the reason it stops
    w.run(8000);
    must("restarted", w.aio.boots == 2 && w.aio.dev.wdtResets == 1, "Restarted by the watchdog", fmt("%u starts, %u watchdog resets", w.aio.boots, w.aio.dev.wdtResets));
    must("says-watchdog", w.aio.logHas("Start: WATCHDOG"), "Its log says WATCHDOG and where it stopped", w.aio.logLine("Start:", 0));
    tell("screen-watchdog", w.aow.screenHas("watchdog", smark), "AgOpenWeb's screen says the module restarted by its watchdog", lastScreen(w));
    reportRules(w);
}

// The loop held up for 1.7 s goes on; the next hold must be warned of too
SCENARIO(User::FieldFailures, "firmware-stalls-then-hangs", "The firmware is held up for 1.7 s while steering and goes on, then it stops for good", { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    w.expectWatchdog = true;
    w.ruleRightWay = false;
    w.ruleSteerOnlyWhenAsked = false;
    w.aio.hung = true;
    w.run(1700);
    w.aio.hung = false;
    w.run(3000);
    must("goes-on", w.engaged() && w.aio.boots == 1, "After the first it steers on, with no restart", fmt("engaged %d, %u starts", (int)w.engaged(), w.aio.boots));
    w.aio.hung = true;
    const uint64_t off = msUntilOff(w, 6000);
    must("off-by-warning", off <= 1600, "The second time too, the outputs go off by the warning (1.5 s), before the restart", fmt("%llu ms", (unsigned long long)off));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "firmware-crash", "The firmware crashes (a fault) while steering", allKits())
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    w.expectWatchdog = true;
    const size_t smark = w.aow.screen.size();
    w.aio.crash();                             // the crash hook, then the core's fault handler until the restart
    const bool restarted = w.aio.boots == 2;
    w.ruleSteerOnlyWhenAsked = false;
    w.run(8000);
    must("restarted", restarted, "Restarts after the crash", fmt("%u starts", w.aio.boots));
    must("says-crash", w.aio.logHas("Start: CRASH"), "Its log says CRASH with the address", w.aio.logLine("Start:", 0));
    tell("screen-crash", w.aow.screenHas("crash", smark), "AgOpenWeb's screen says the module restarted after a crash", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "crash-outputs-off", "The firmware crashes while steering: outputs off at once (crash hook)", allKits())
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    must("steering", w.engaged(), "Steering before the crash");
    w.expectWatchdog = true;
    w.ruleSteerOnlyWhenAsked = false;
    const float wheelsAtCrash = w.tractor.wheelDeg;
    float moved = 0;
    w.watchers.push_back([&] { moved = std::max(moved, fabsf(w.tractor.wheelDeg - wheelsAtCrash)); });
    w.aio.crash();                             // the crash hook, then nothing until the restart
    w.watchers.pop_back();
    note("crash", fmt("the wheels moved %.2f deg between the crash and the restart", moved));
    must("still", moved < 1.0f, "The wheels stop at the crash (moved less than 1 deg until the restart)", fmt("%.2f deg", moved));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "power-dip", "The module loses power for 0.2 s while steering (starter motor, loose plug)", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    const size_t smark = w.aow.screen.size();
    w.aio.powerOff();
    w.run(200);
    const uint64_t t0 = w.now();
    w.aio.powerOn();
    uint64_t backMs = 0;
    w.runUntil([&] { return w.engaged(); }, 15000);
    backMs = w.now() - t0;
    note("power-dip", fmt("steering again %llu ms after the power came back, without a new engage (AgOpenWeb still asked)", (unsigned long long)backMs));
    tell("screen-restart", w.aow.screen.size() > smark, "AgOpenWeb's screen says the module restarted", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "encoder-kickout", "A steering wheel encoder: the driver turns the wheel with autosteer on", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.aow.sc.encoder = true;
    w.aow.sc.pulseCountMax = 5;
    w.startUp();
    steerFor(w, 8, 5000);
    must("on", w.engaged(), "Autosteer is on before the wheel is turned");
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    // the encoder: a pulse every 10 ms (the wheel turned by hand), faster than the 25 ms a pulse counts in
    const uint64_t t0 = w.now();
    w.watchers.push_back([&] { w.sw.remoteClosed = ((w.now() - t0) / 5) % 2 == 0; });
    const uint64_t offMs = msUntilOff(w, 2000);
    w.run(500);
    w.watchers.pop_back();
    w.sw.remoteClosed = false;
    note("encoder-kickout", fmt("outputs off %llu ms after the first pulse (5 pulses, one counted per 25 ms, then the steering loop's next tick)",
                                (unsigned long long)offMs));
    must("kickout-soon", offMs <= 185, "Off within 185 ms: a pulse counts every 25 ms, not every second steering loop",
         fmt("%llu ms", (unsigned long long)offMs));
    tell("says-encoder", told(w, mark, smark, "encoder"), "Says the wheel encoder turned autosteer off", logSince(w, mark, 300));
    reportRules(w);
}

// With the switch still on, the loop read its pin again 25 ms after the kickout, and the program's next packet drove the
// wheels again under the driver's hands.
SCENARIO(User::FieldFailures, "encoder-kickout-switch", "The same with a steer switch, left on: the driver keeps the wheel, then opens and closes the switch", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.aow.sc.encoder = true;
    w.aow.sc.pulseCountMax = 5;
    w.aow.sc.steerSwitch = true;
    w.sw.steerClosed = true;
    w.startUp();
    w.sw.steerClosed = false; w.run(300); w.sw.steerClosed = true;   // on after the mode is known
    steerFor(w, 8, 5000);
    must("on", w.engaged(), "Autosteer is on before the wheel is turned");
    const size_t mark = w.aio.logMark();
    const uint64_t t0 = w.now();
    w.watchers.push_back([&] { w.sw.remoteClosed = ((w.now() - t0) / 5) % 2 == 0; });
    msUntilOff(w, 2000);
    w.watchers.pop_back();
    w.sw.remoteClosed = false;
    bool again = false;
    const size_t tmark = w.aow.screen.size();
    for (int i = 0; i < 140; i++) { w.run(50); again |= w.engaged(); }
    must("stays-off", !again, "Off until the driver opens and closes the switch", logSince(w, mark, 400));
    tell("told", w.aio.logHas("turn the steer switch off and on again", mark), "Says to open and close the switch", logSince(w, mark, 400));
    tell("told-by-itself", w.aow.screenHas("steer switch off and on", tmark), "The program's screen says it a few seconds after the reason, unasked", lastScreen(w));
    w.aow.engage = false; w.run(500);
    const size_t smark = w.aow.screen.size();
    w.aow.engage = true; w.run(1000);          // the program's button pressed again, the switch still on
    must("still-off", !w.engaged(), "The program's button alone does not turn it on");
    tell("told-asked", w.aow.screenHas("steer switch off and on", smark), "The program's screen says what it waits for", lastScreen(w));
    w.sw.steerClosed = false; w.run(500); w.sw.steerClosed = true;
    w.runUntil([&] { return w.engaged(); }, 3000);
    must("on-again", w.engaged(), "The switch opened and closed turns it on again", logSince(w, mark, 400));
    reportRules(w);
}

// Nothing was steering yet: the driver still turns the wheel as the switch is closed, then lets it go
SCENARIO(User::FieldFailures, "switch-on-turning-the-wheel", "The steer switch is closed while the pressure is still over its limit, and the pressure drops", { Kit::PumaCytron })
{
    World w(kit);
    w.aow.sc.pressure = true;
    w.aow.sc.pulseCountMax = 100;
    w.aow.sc.steerSwitch = true;
    w.startUp();
    w.tractor.kmh = 8;
    w.aow.engage = true;
    w.aio.dev.analogIn[A10] = 900;
    w.run(1500);
    w.sw.steerClosed = true;
    w.run(1500);
    must("waits-for-the-pressure", !w.engaged(), "Off while the pressure is over its limit");
    w.aio.dev.analogIn[A10] = 0;
    w.runUntil([&] { return w.engaged(); }, 3000);
    must("then-steers", w.engaged(), "The pressure gone, the closed switch turns it on");
    w.ruleSteerOnlyWhenAsked = false;
    reportRules(w);
}

SCENARIO(User::FieldFailures, "keya-fault-switch", "The Keya reports a fault with a steer switch left on, and the fault goes away", { Kit::Um982Keya })
{
    World w(kit);
    w.aow.sc.steerSwitch = true;
    w.sw.steerClosed = true;
    w.startUp();
    w.sw.steerClosed = false; w.run(300); w.sw.steerClosed = true;
    steerFor(w, 8, 5000);
    must("on", w.engaged(), "Autosteer is on before the fault");
    const size_t mark = w.aio.logMark();
    w.keya.faults = 1 << 6;
    w.run(500);
    bool driven = false;
    for (int i = 0; i < 40; i++) { w.run(25); driven |= w.keya.enabled && w.keya.speedCmd != 0; }
    must("off", !driven, "Nothing is sent to a motor with a fault", logSince(w, mark, 300));
    w.keya.faults = 0;
    bool again = false;
    for (int i = 0; i < 60; i++) { w.run(50); again |= w.engaged(); }
    must("stays-off", !again, "The fault gone, it waits for the switch", logSince(w, mark, 300));
    w.sw.steerClosed = false; w.run(500); w.sw.steerClosed = true;
    w.runUntil([&] { return w.engaged(); }, 3000);
    must("on-again", w.engaged(), "The switch opened and closed turns it on again", logSince(w, mark, 300));
    w.ruleSteerOnlyWhenAsked = false;
    reportRules(w);
}

// A press with the fault still there enables the motor for a moment: its own controller holds it, and the enable may be what
// clears a fault it keeps. Each press says why it does not steer.
SCENARIO(User::FieldFailures, "keya-fault-at-rest", "The steer switch is closed on a Keya that reports a fault, one that stays and one it keeps until it is enabled", { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    w.keya.faults = 1 << 6;
    w.run(1000);
    w.ruleSteerOnlyWhenAsked = false;
    for (int press = 1; press <= 2; press++)
    {
        const size_t said = w.aow.screen.size();
        engage(w, true);
        uint32_t driven = 0;
        for (int i = 0; i < 4000; i++) { w.run(1); driven += w.keya.enabled; }
        must("a-moment", driven <= 100, "The motor is on for a moment only", fmt("press %d: %u ms of 4000", press, driven));
        bool why = false;
        for (size_t i = said; i < w.aow.screen.size(); i++) why |= w.aow.screen[i].find("Keya motor fault") != std::string::npos;
        must("told", why, "The program's screen says the Keya has a fault", fmt("press %d", press));
        engage(w, false);
        w.run(1000);
    }
    w.keya.holdsFault = true;
    steerFor(w, 8, 3000);
    engage(w, false);
    w.run(1000);
    steerFor(w, 8, 3000);
    must("steers-after", w.engaged(), "The fault it kept until it was enabled is gone: it steers as before");
    reportRules(w);
}

SCENARIO(User::FieldFailures, "keya-heard-while-steering", "The Keya gets its power with autosteer already on: until then the board's own output was driven", { Kit::Um982Keya })
{
    World w(kit);
    w.keya.powered = false;
    w.aow.guide = false;
    w.aow.setDeg = 5;
    w.startUp();
    w.tractor.kmh = 8;
    engage(w, true);
    w.runUntil([&] { return w.aio.dev.pwm[2] > 0; }, 3000);
    must("driven-before", w.aio.dev.pwm[2] > 0, "No Keya heard: the board's own output is driven", fmt("pin 2: %d", (int)w.aio.dev.pwm[2]));
    w.keya.powered = true;
    w.run(300);
    must("off-after", w.status()["steer"]["keya"]["found"].b && w.aio.dev.pwm[2] <= 0, "The Keya heard, the output is off", fmt("pin 2: %d", (int)w.aio.dev.pwm[2]));
    reportRules(w);
}

// The Keya is found by its heartbeat and never forgotten until the next start: a piece of one, or a remote frame that
// asks for it, has nothing of a motor in it
SCENARIO(User::FieldFailures, "keya-heartbeat-not-whole", "Frames with the Keya's identifier but not its 8 bytes come on a tractor with no Keya", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    const size_t mark = w.aio.logMark();
    auto frame = [&](uint8_t len, bool remote)
    {
        fake::CanFrame f;
        f.id = 0x07000001;
        f.ext = true;
        f.len = len;
        f.remote = remote;
        w.aio.dev.canRx.push_back(f);
    };
    frame(4, false);
    w.run(100);
    frame(0, false);
    w.run(100);
    frame(8, true);
    w.run(2000);
    must("no-keya", !w.aio.logHas("Keya motor", mark) && !w.status()["steer"]["keya"]["found"].b, "No Keya is taken for found", w.aio.logLine("Keya", mark));
    must("steers-on", w.engaged() && w.outputActive(), "It steers on by its own output", fmt("engaged %d, output %d", w.engaged(), w.outputActive()));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "too-fast", "Drives above 25 km/h (road) with autosteer on", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    steerFor(w, 20, 4000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.tractor.kmh = 30;
    w.expectOff("above the maximum speed", 250);
    w.run(2000);
    tell("says-fast", told(w, mark, smark, "above"), "Says why (speed above the maximum)", lastScreen(w));
    w.expectOffEnd();
    w.tractor.kmh = 20;
    w.run(2000);
    reportRules(w);
}

// The tool looks for the receiver for a second, with nothing else going on, and then has the receiver to itself
SCENARIO(User::FieldFailures, "gps-tool-while-steering", "AgIO's GPS tool is opened over the USB cable with autosteer on, then with it off", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    must("on", w.engaged(), "Autosteer is on before the tool is opened");
    auto type = [&](const char* t) { for (; *t; t++) w.aio.dev.serial[0].put((uint8_t)*t); };
    const size_t mark = w.aio.logMark();
    const uint64_t t0 = w.now();
    const uint32_t gga = w.aow.nmeaGga;
    type("!AOGR1");
    w.run(3000);
    const size_t status = w.aow.heardPgn(253, t0).size();
    must("steering-first", w.engaged() && w.aow.nmeaGga - gga >= 27 && status >= 27, "The steering and the positions go on as before",
         fmt("%u positions and %u answers to the program in 3 s, autosteer %s", w.aow.nmeaGga - gga, (unsigned)status, w.engaged() ? "on" : "off"));
    tell("told", w.aio.logHas("autosteer is on", mark), "Tells the tool why", logSince(w, mark, 300));
    w.aow.engage = false; w.run(1000);
    const size_t mark2 = w.aio.logMark();
    type("!AOGR1");
    w.run(3000);
    must("tool-works", w.aio.logHas("!AOGOK", mark2), "With autosteer off the tool finds the receiver", logSince(w, mark2, 300));
    type("!AOGE");                             // the last letter in the next USB packet
    w.run(20);
    type("D");
    w.run(1000);
    const uint32_t gga2 = w.aow.nmeaGga;
    w.run(2000);
    must("tool-closed", w.aow.nmeaGga - gga2 >= 17, "The tool closed: the positions go to the program again");
    reportRules(w);
}

SCENARIO(User::FieldFailures, "packet-loss", "A bad network: one steering packet in three lost", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    w.aow.dropEvery = 3;
    w.tractor.x = -0.5f;
    steerFor(w, 8, 30000);
    must("follows", fabsf(w.tractor.x) < 0.15f, "Still follows the line", fmt("%.2f m off", fabsf(w.tractor.x)));
    must("no-dropout", w.engagedMs >= 29000, "No dropouts of the steering", fmt("%llu ms of 30 s", (unsigned long long)w.engagedMs));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "short-settings-packet", "A broken (short) steer settings packet arrives while steering", allKits())
{
    World w(kit);
    w.startUp();
    w.aow.guide = false;
    w.aow.setDeg = 3;
    steerFor(w, 8, 3000);
    const Json before = w.status();
    // 80 81 7F FC with only 3 of its 8 data bytes (and its length byte still says 8)
    w.aow.send({ 0x80, 0x81, 0x7F, 0xFC, 8, 60, 150, 30 });
    w.run(2000);
    const Json after = w.status();
    must("ignored", after["steerCfg"]["counts"].num() == before["steerCfg"]["counts"].num() &&
                    after["steerCfg"]["offset"].num() == before["steerCfg"]["offset"].num() &&
                    after["steerCfg"]["minPwm"].num() == before["steerCfg"]["minPwm"].num(),
         "A steer settings packet shorter than its length byte says is ignored, not saved",
         fmt("counts %g -> %g, WAS offset %g -> %g, min PWM %g -> %g (the missing bytes come from the packet before)",
             before["steerCfg"]["counts"].num(), after["steerCfg"]["counts"].num(), before["steerCfg"]["offset"].num(), after["steerCfg"]["offset"].num(),
             before["steerCfg"]["minPwm"].num(), after["steerCfg"]["minPwm"].num()));
    // a settings packet with a wrong checksum: taken (as by every AgOpenGPS firmware). A check would have to be
    // sure that every program sends it right first (the official machine module does not, zMachine.ino)
    w.aow.sendSettings();
    w.run(500);
    std::vector<uint8_t> p = pgn(252, { 60, 150, 30, 25, 7, 0, 0, 100 });
    p.back() ^= 0x55;
    w.aow.send(p);
    w.run(1000);
    note("bad-crc", fmt("a steer settings packet with a wrong checksum: counts now %g (%s)", w.status()["steerCfg"]["counts"].num(),
                        w.status()["steerCfg"]["counts"].num() == 7 ? "taken" : "ignored"));
    w.ruleRightWay = false;
    reportRules(w);
}

SCENARIO(User::FieldFailures, "udp-garbage", "Random packets to the steering port (another device on the network) while steering", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    w.tractor.x = -0.3f;
    steerFor(w, 8, 2000);
    uint32_t s = 777;
    w.watchers.push_back([&] {
        if (w.now() % 5) return;
        std::vector<uint8_t> p(1 + (s >> 4) % 60);
        for (auto& b : p) { s = s * 1103515245u + 12345u; b = (uint8_t)(s >> 16); }
        if ((s >> 8) % 3 == 0) { p.resize(std::max<size_t>(p.size(), 6)); p[0] = 0x80; p[1] = 0x81; p[2] = 0x7F; }   // looks like a PGN
        if (p.size() > 3 && (p[3] == 0xFC || p[3] == 0xFB || p[3] == 201 || p[3] == 0xFE)) p[3] = 0x10;           // (those have their own scenarios)
        w.aow.send(p);
    });
    w.run(20000);
    w.watchers.pop_back();
    must("no-restart", w.aio.boots == 1, "Keeps running", fmt("%u starts", w.aio.boots));
    must("follows", fabsf(w.tractor.x) < 0.15f, "Keeps steering on the line", fmt("%.2f m off", fabsf(w.tractor.x)));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "gps-lost", "The receiver stops sending while driving (cable, power)", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.rx.on = false;
    w.run(8000);
    tell("says-gps-lost", told(w, mark, smark, "GPS") || told(w, mark, smark, "GGA"), "Says the GPS data stopped", logSince(w, mark, 300));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "rtk-lost", "RTK fix drops to plain GPS while driving", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    const size_t mark = w.aio.logMark();
    w.rx.fix = '1';
    w.run(8000);
    tell("says-rtk-lost", w.aio.logHas("fix 1", mark) || w.aio.logHas("GPS fix", mark) || w.aio.logHas("RTK", mark), "Says the RTK fix was lost", logSince(w, mark, 300));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "imu-frozen", "The IMU keeps sending the same roll and heading while driving", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    const size_t smark = w.aow.screen.size();
    w.imu.frozen = true;
    w.run(6000);
    tell("says-frozen", w.aow.screenHas("IMU frozen", smark), "Says 'IMU frozen' on AgOpenWeb's screen", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "tm171-no-angles", "The TM171 goes on sending its status, and no angles, cut short ones or ones that are no number: no old roll goes on as new", { Kit::PumaCytron, Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    const char* what[] = { "", "none", "cut short", "no number" };
    for (int k = ImuDev::RpyNone; k <= ImuDev::RpyNoNumber; k++)
    {
        const size_t mark = w.aio.logMark();
        w.imu.rpy = (ImuDev::Rpy)k;
        steerFor(w, 8, 3000);
        must(fmt("no-data-%d", k), w.aio.logHas("TM171: NO DATA", mark), fmt("Angles %s: the module says it has no roll", what[k]), logSince(w, mark, 300));
        const uint32_t gga = w.aow.nmeaGga;
        steerFor(w, 8, 2000);
        must(fmt("goes-on-%d", k), w.aow.nmeaGga - gga >= 18, "The positions go on", fmt("%u GGA in 2 s", w.aow.nmeaGga - gga));
        w.imu.rpy = ImuDev::RpyWhole;
        steerFor(w, 8, 3000);
        must(fmt("back-%d", k), w.aio.logHas("TM171: data OK", mark), "Whole ones again: the roll is back", logSince(w, mark, 300));
    }
    reportRules(w);
}

SCENARIO(User::FieldFailures, "imu-still-parked", "AgOpenWeb is closed while driving, then the tractor is parked: a still IMU is not called frozen", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    w.aow.on = false;                              // closed at 8 km/h: that speed is the last one the module was told
    w.run(1500);
    w.tractor.kmh = 0;                             // parked, the engine off
    w.run(2000);
    const size_t mark = w.aio.logMark();
    w.imu.frozen = true;                           // nothing shakes the IMU: its roll and heading stay as they are
    w.run(8000);
    const Json st = w.status();
    must("json", w.badStatus == 0, "The web page's status stays valid JSON", w.lastBadStatus);
    must("not-frozen", !w.aio.logHas("FROZEN", mark) && st["imu"]["frozen"].num() != 1,
         "A parked tractor's steady IMU is not called frozen", logSince(w, mark, 300));
    w.aow.on = true;                               // the program again, driving: an IMU that still does not change is frozen
    w.tractor.kmh = 8;
    w.run(6000);
    must("frozen-driving", w.aio.logHas("FROZEN", mark), "Driving again with the same values, it is called frozen", logSince(w, mark, 300));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "roll-check-box-tipped", "The AiO box (the IMU) tips 4 deg in the cab after the roll check has learned (10 Dec 2026), then is put back",
         { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    sideSlopes(w, 260000);                         // learned (careful-roll-check)
    must("learned", w.status()["dual"]["rck"]["phase"].num() == 2, "The roll check has learned", logSince(w, 0, 600));
    w.rx.pitchNan = true;                          // the receiver has no number for the antennas' roll, a few fixes long
    sideSlopes(w, 400);
    w.rx.pitchNan = false;
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.imu.rollOffsetDeg = 4;                       // the box tips: the roll sent to the program is 4 deg off
    uint32_t warnS = 0;
    while (warnS < 150 && !w.aow.screenHas("Roll check: IMU", smark)) { sideSlopes(w, 5000); warnS += 5; }
    sideSlopes(w, 10000);
    Json st = w.status();
    must("warns", w.aow.screenHas("Roll check: IMU", smark), "Says it on AgOpenWeb's screen (PGN 221) within 2.5 min", lastScreen(w));
    must("page", st["dual"]["rck"]["warn"].num() == 1 && fabs(fabs(st["dual"]["rck"]["dev"].num()) - 4) < 1.0,
         "The page says the IMU is about 4 deg away from the antennas", fmt("warn %g, %.2f deg", st["dual"]["rck"]["warn"].num(), st["dual"]["rck"]["dev"].num()));
    tell("log", w.aio.logHas("Roll check: WARNING", mark), "The Messages say it", w.aio.logLine("Roll check", mark));
    must("roll-unchanged", fabs(st["tm"]["roll"].num() - (w.tractor.rollDeg + 4)) < 0.5, "The roll sent is not changed by the check (only a warning)",
         fmt("IMU roll %.2f, tractor %.2f", st["tm"]["roll"].num(), w.tractor.rollDeg));
    const size_t smark2 = w.aow.screen.size();
    w.imu.rollOffsetDeg = 0;                       // put back
    uint32_t okS = 0;
    while (okS < 200 && !w.aow.screenHas("Roll check OK again", smark2)) { sideSlopes(w, 5000); okS += 5; }
    note("roll-check", fmt("warning on the screen %u s after the box tipped 4 deg; OK again %u s after it was put back", warnS, okS));
    st = w.status();
    must("ok-again", st["dual"]["rck"]["warn"].num() == 0 && w.aow.screenHas("Roll check OK again", smark2),
         "Put back: 'Roll check OK again' on AgOpenWeb's screen, the warning ends", fmt("warn %g, %.2f deg; %s", st["dual"]["rck"]["warn"].num(), st["dual"]["rck"]["dev"].num(), lastScreen(w).c_str()));
    reportRules(w);
}

// Found by CodeRabbit: the Teensy's EEPROM is in its flash, and a write may erase a piece of it first, everything held up
SCENARIO(User::FieldFailures, "roll-check-learned-while-steering", "The roll check learns the normal difference while autosteer steers: saved once autosteer is off, and a receiver with no number for the roll sends none on",
         { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    w.aow.guide = false;
    w.tractor.kmh = 6;
    engage(w, true);
    w.aow.setDeg = 0;
    sideSlopes(w, 260000);
    const bool on = w.engaged(), learned = w.status()["dual"]["rck"]["phase"].num() == 2;
    must("not-while-steering", on && learned && w.aio.dev.eeprom[264] != 0x43, "Learned with autosteer on: nothing written to the EEPROM yet",
         fmt("engaged %d, learned %d, %02X", (int)on, (int)learned, w.aio.dev.eeprom[264]));
    engage(w, false);
    sideSlopes(w, 2000);
    must("saved-after", w.aio.dev.eeprom[264] == 0x43 && w.aio.dev.eeprom[265] == 0x52, "Autosteer off: saved within 2 s", fmt("%02X %02X", w.aio.dev.eeprom[264], w.aio.dev.eeprom[265]));

    World v(kit);                                  // no IMU: the roll is the antennas'
    v.imu.on = false;
    v.startUp();
    v.http("POST", "/api/settings", "outputMode=1");
    sideSlopes(v, 2000);
    v.aow.nmea.clear();
    v.rx.pitchNan = true;
    sideSlopes(v, 2000);
    size_t nan = 0;
    for (const std::string& l : v.aow.nmea) nan += l.find("nan") != std::string::npos || l.find("NAN") != std::string::npos;
    must("no-nan", v.aow.nmea.size() > 15 && nan == 0, "\"nan\" in the receiver's sentence: never sent on as the roll", fmt("%zu of %zu sentences", nan, v.aow.nmea.size()));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "roll-check-axis-changed-imu-late", "The IMU's axis is changed in the program just before the key goes off, and at the next start the IMU is heard late; then the GPS stops for a while",
         { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    sideSlopes(w, 260000);                         // learned (careful-roll-check)
    must("learned", w.status()["dual"]["rck"]["phase"].num() == 2, "The roll check has learned", logSince(w, 0, 600));
    // the receiver silent for 20 s, then back with one antenna: the seconds before it are not the last second's
    const double secs0 = w.status()["dual"]["rck"]["secs"].num();
    for (int k = 0; k < 200 && w.status()["dual"]["rck"]["secs"].num() == secs0; k++) w.run(10);
    w.run(600);                                    // well into a second with good fixes
    w.rx.on = false;
    w.run(20000);
    w.rx.hpr = false;
    w.rx.on = true;
    w.run(3000);
    const double ago = w.status()["dual"]["rck"]["ago"].num();
    must("old-second-not-new", ago >= 20, "After 20 s without the receiver, the second it stopped in is not counted as a new one", fmt("last one %g s ago", ago));
    w.rx.hpr = true;
    w.run(2000);
    w.aow.sc.yAxis = !w.aow.sc.yAxis;
    w.aow.send251();
    w.run(1500);
    must("forgets", w.status()["dual"]["rck"]["phase"].num() == 0, "The axis changed in the program: it learns again", fmt("phase %g", w.status()["dual"]["rck"]["phase"].num()));
    w.aio.powerOff();
    w.run(500);
    w.imu.on = false;                              // not powered yet when the module looks for it
    w.aio.powerOn();
    w.run(8000);
    w.imu.on = true;
    w.run(8000);
    const Json st = w.status();
    must("still-learning", st["dual"]["rck"]["phase"].num() == 0 && st["dual"]["rck"]["saved"].num() == 0,
         "... also after the restart with the IMU heard late: the difference saved for the other axis is not used",
         fmt("phase %g, saved %g, IMU %s", st["dual"]["rck"]["phase"].num(), st["dual"]["rck"]["saved"].num(), st["tm"]["roll"].type == Json::Number ? "heard" : "not heard"));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "closed-while-driving", "AgOpenWeb is closed while driving (tablet off), then the tractor is parked: the page does not go on saying it moves", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    w.aow.on = false;                              // its last speed, 8 km/h, and its last distance to the line stay in the module
    w.run(1500);
    w.tractor.kmh = 0;
    w.run(5000);
    const Json st = w.status();
    must("json", w.badStatus == 0, "The web page's status stays valid JSON", w.lastBadStatus);
    must("not-moving", st["steer"]["moving"].num() == 0,
         "Parked with the program closed, the page does not say the tractor moves (a firmware update or a TM171 calibration is refused while it does)",
         fmt("moving %g, speed (program) %g km/h", st["steer"]["moving"].num(), st["steer"]["aogKmh"].num()));
    must("no-old-speed", st["steer"]["aogKmh"].num() == 0 && st["steer"]["line"].num() == 255,
         "The program's speed and its distance to the line are not shown once it is silent",
         fmt("speed %g km/h, line byte %g", st["steer"]["aogKmh"].num(), st["steer"]["line"].num()));
    const Http cal = w.http("POST", "/api/imu", "act=calib");
    must("calibration", cal.body.find("moving") == std::string::npos,
         "A TM171 gyro calibration is not refused as 'the tractor is moving'", cal.body);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "web-hammer", "A browser tab reloads the status at 20 Hz while steering", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    w.tractor.x = -0.3f;
    steerFor(w, 8, 1000);
    w.aio.resetLoopMax();
    const uint64_t end = w.now() + 15000;
    int n = 0, ok = 0;
    while (w.now() < end)
    {
        const Http h = w.http("GET", "/api/status", "", {}, 2000);
        n++;
        if (h.code == 200 && h.jsonOk) ok++;
        w.run(50);
    }
    note("hammer", fmt("%d of %d status answers OK; longest loop %.1f ms", ok, n, w.aio.loopMaxUs / 1000.0));
    must("answers", ok >= n * 9 / 10, "Answers the page (9 in 10 at least)", fmt("%d of %d", ok, n));
    must("loop", w.aio.loopMaxUs < 50000, "The page does not hold the steering loop", fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    must("follows", fabsf(w.tractor.x) < 0.15f, "Keeps steering on the line", fmt("%.2f m off", fabsf(w.tractor.x)));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "bad-requests", "Odd requests to the web page (too long, no header end, a huge Content-Length) while steering", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 1000);
    w.aio.resetLoopMax();
    const std::string longPath(5000, 'a');
    const Http a = w.httpRaw("GET /" + longPath + " HTTP/1.1\r\n\r\n", 5000);
    const Http b = w.httpRaw("GET /api/status HTTP/1.1\r\nHost: x\r\n", 5000);       // never ends its headers
    const Http c = w.httpRaw("POST /api/settings HTTP/1.1\r\nContent-Length: 99999999\r\n\r\nabc", 5000);
    const Http d = w.httpRaw("POST /api/note HTTP/1.1\r\nContent-Length: 4\r\n\r\n\x01\x02\x03\x04", 5000);
    static const char zeros[] = "\0\0\0\0GET / HTTP/1.1\r\n\r\n";
    const Http e = w.httpRaw(std::string(zeros, sizeof(zeros) - 1), 5000);
    note("bad-requests", fmt("long path %d, no header end %d, huge length %d, binary note %d, zeros %d", a.code, b.code, c.code, d.code, e.code));
    const Json st = w.status();
    must("page-after", st.has("fw"), "The page still works afterwards", w.lastBadStatus);
    must("loop", w.aio.loopMaxUs < 50000, "The steering loop is not held", fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    must("no-restart", w.aio.boots == 1, "Keeps running", fmt("%u starts", w.aio.boots));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "ntrip-flood", "AgOpenWeb sends 60 KB/s of NTRIP corrections (more than the receiver's port takes)", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 1000);
    w.aio.resetLoopMax();
    std::vector<uint8_t> rtcm(500, 0xD3);
    w.watchers.push_back([&] { if (w.now() % 8 == 0) w.aow.send(rtcm, 2233); });
    w.run(10000);
    w.watchers.pop_back();
    note("ntrip", fmt("longest loop %.1f ms; %u bytes reached the receiver", w.aio.loopMaxUs / 1000.0, w.rx.bytesFromModule));
    must("loop", w.aio.loopMaxUs < 50000, "The corrections do not hold the steering loop", fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "millis-wrap", "Runs through the 49.7-day millis() wrap while steering", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.aio.dev.millisOffset = 0xFFFFFFFFu - 25000u;    // the wrap 25 s after power-on
    w.startUp();
    w.tractor.x = -0.3f;
    steerFor(w, 8, 30000);
    must("follows", fabsf(w.tractor.x) < 0.15f, "Keeps steering through the wrap", fmt("%.2f m off", fabsf(w.tractor.x)));
    must("no-dropout", w.engagedMs > 25000, "No dropout at the wrap", fmt("%llu ms of 30 s", (unsigned long long)w.engagedMs));
    engage(w, false);
    w.run(500);
    engage(w, true);
    w.run(3000);
    must("re-engage", w.engaged(), "Engages again after the wrap");
    w.aow.on = false;
    const uint64_t off = msUntilOff(w, 5000);
    must("watchdog-after-wrap", off <= 2600, "Stops within 2.6 s when AgOpenWeb goes silent after the wrap", fmt("%llu ms", (unsigned long long)off));
    reportRules(w);
}

// ---------------------------------------------------------------- firmware updates from the web page
static std::vector<uint8_t> repoHex()
{
    std::vector<uint8_t> v;
    const char* p = getenv("TEENSY_HEX");
    if (!p) return v;
    std::ifstream f(p, std::ios::binary);
    v.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return v;
}

SCENARIO(User::FieldFailures, "update-while-steering", "Starts a firmware update from the web page while autosteer steers", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 2000);
    std::vector<uint8_t> file = repoHex();
    if (file.empty()) file.assign(200000, ':');
    Http h;
    w.ruleRightWay = false;                    // (the steering rule below already catches outputs left on)
    w.aio.resetLoopMax();
    const float wheels0 = w.tractor.wheelDeg;
    float moved = 0;
    uint32_t pushMs = 0;
    w.watchers.push_back([&] {
        moved = std::max(moved, fabsf(w.tractor.wheelDeg - wheels0));
        if (w.outputActive()) pushMs++;
    });
    w.upload(file, h);                         // 200 kB/s: a tablet's Wi-Fi
    w.watchers.pop_back();
    w.run(1000);
    note("update-refused", fmt("%zu kB sent in %u ms; HTTP %d; longest loop() %.0f ms; outputs on %u ms of it, the wheels moved up to %.1f deg",
                               file.size() / 1024, h.ms, h.code, w.aio.loopMaxUs / 1000.0, pushMs, moved));
    must("refused", h.code == 409, "Refused while steering", fmt("HTTP %d %s", h.code, h.body.substr(0, 100).c_str()));
    must("no-restart", w.aio.boots == 1, "No restart", fmt("%u starts", w.aio.boots));
    must("loop-not-held", w.aio.loopMaxUs < 50000, "The steering loop goes on while the refused file comes in",
         fmt("loop() held %.1f s with the outputs as they were (the file is read to its end before the answer)", w.aio.loopMaxUs / 1e6));
    note("steering", fmt("autosteer %s after the refusal", w.engaged() ? "still on" : "off"));
    // a file that trickles in (1 kB/s, 150 s of it): the page takes one request at a time, so it must not wait for all of it
    const std::vector<uint8_t> slow(150000, ':');
    w.aio.resetLoopMax();
    w.upload(slow, h, "", 1);
    must("trickle-answered", h.code == 409 && h.ms < 70000, "A refused file that trickles in is answered after a minute at most",
         fmt("HTTP %d after %u s", h.code, h.ms / 1000));
    must("trickle-loop", w.aio.loopMaxUs < 50000, "The steering loop goes on meanwhile", fmt("loop() held %.1f s", w.aio.loopMaxUs / 1e6));
    must("page-back", w.status().has("fw"), "The page answers again after it", w.lastBadStatus);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "update-bad-files", "Uploads wrong files as a firmware update (a photo, a half file, another board's .hex)", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    std::vector<uint8_t> photo(300000);
    uint32_t s = 5;
    for (auto& b : photo) { s = s * 1103515245u + 12345u; b = (uint8_t)(s >> 16); }
    Http h;
    w.upload(photo, h);
    must("photo", h.code == 400 && w.aio.boots == 1, "A photo is refused, the firmware kept", fmt("HTTP %d %s", h.code, h.body.substr(0, 100).c_str()));
    std::vector<uint8_t> hex = repoHex();
    if (hex.size() > 100000)
    {
        std::vector<uint8_t> half(hex.begin(), hex.begin() + hex.size() / 2);
        w.upload(half, h);
        must("half", h.code == 400 && w.aio.boots == 1, "Half a .hex is refused, the firmware kept", fmt("HTTP %d %s", h.code, h.body.substr(0, 100).c_str()));
        // the same .hex with "fw_teensy41" changed (another board's build)
        std::string t(hex.begin(), hex.end());
        std::vector<uint8_t> other = hex;
        // a Teensy 4.0 build says fw_teensy40: the id is in the data bytes, as hex text "66775F7465656E73793431"
        const std::string id41 = "66775F7465656E73793431", id40 = "66775F7465656E73793430";
        size_t at = t.find(id41);
        if (at != std::string::npos)
        {
            for (size_t i = 0; i < id40.size(); i++) other[at + i] = (uint8_t)id40[i];
            w.upload(other, h);
            must("other-board", h.code == 400 && w.aio.boots == 1, "A .hex for another Teensy is refused (its line checksum is wrong too)",
                 fmt("HTTP %d %s", h.code, h.body.substr(0, 120).c_str()));
        }
        else note("other-board", "the id fw_teensy41 is not in one piece in the .hex lines: not tried");
    }
    const Json st = w.status();
    must("page-after", st.has("fw"), "The page still works", w.lastBadStatus);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "update-and-back", "Updates with the repository's .hex, then goes back to the previous firmware", { Kit::PumaCytron })
{
    World w(kit);
    std::vector<uint8_t> hex = repoHex();
    if (hex.empty()) { note("update", "no .hex in the repository: not tried"); return; }
    w.startUp();
    Http h;
    // the program goes on sending while the file comes in: those packets must not pile up at the module (on the real
    // board they filled the network stack's memory and the file stopped coming, 7 Dec 2026, AgOpenWeb open)
    size_t waitMax = 0;
    w.watchers.push_back([&] {
        auto& cs = w.aio.dev.conns;
        if (cs.empty() || !cs.back()->fromModule.empty()) return;     // until the module answers the upload
        size_t n = 0;
        for (auto& q : w.aio.dev.udpIn) n += q.second.size();
        waitMax = std::max(waitMax, n);
    });
    w.upload(hex, h, "", 400);
    w.watchers.pop_back();
    w.run(10000);
    note("update", fmt("HTTP %d %s, %u starts after %u ms", h.code, h.body.substr(0, 80).c_str(), w.aio.boots, h.ms));
    must("installed", w.aio.boots == 2, "The update installs and restarts", fmt("%u starts, HTTP %d %s", w.aio.boots, h.code, h.body.substr(0, 120).c_str()));
    must("program-packets-dropped", waitMax <= 8, "The program's packets do not pile up while the file comes in",
         fmt("up to %zu packets waiting; %s", waitMax, w.aio.logLine("packets dropped while the file came in").c_str()));
    must("prev-kept", w.aio.logHas("Previous firmware kept in the flash: v"), "Keeps the previous firmware (offered on the Firmware tab)", w.aio.logLine("Previous firmware"));
    const Http r = w.http("POST", "/api/revert", "");
    w.run(10000);
    must("reverted", w.aio.boots == 3, "Goes back to the previous firmware and restarts", fmt("HTTP %d %s, %u starts", r.code, r.body.substr(0, 100).c_str(), w.aio.boots));
    must("eeprom-kept", w.status()["steerCfg"]["counts"].num() == w.aow.ss.counts, "The steer settings survive both", fmt("counts %g", w.status()["steerCfg"]["counts"].num()));
    reportRules(w);
}

// ---------------------------------------------------------------- the WiFi bridge (a tablet on the XIAO's own WiFi)
SCENARIO(User::FieldFailures, "wifi-bridge-xiao-stops", "Steering through the XIAO's WiFi bridge, the XIAO stops (its plug, a restart), then comes back", { Kit::PumaCytron, Kit::F9pIbt2, Kit::Um982Keya })
{
    World w(kit);
    wifiTablet(w);
    w.startUp();
    w.tractor.kmh = 8;
    w.run(1000);
    engageWifi(w, true);
    w.run(8000);
    must("steering", w.engaged(), "Steers for the program on the XIAO's WiFi");
    const size_t mark = w.aio.logMark();
    const uint32_t boots = w.aio.boots;
    w.xiao.fitted = false;                          // nothing more from the XIAO
    const uint64_t off = msUntilOff(w, 5000);
    note("xiao-off", fmt("outputs off %llu ms after the XIAO's last byte", (unsigned long long)off));
    must("off-in-time", off <= 2600, "Outputs off within 2.6 s of the last steering packet", fmt("%llu ms", (unsigned long long)off));
    w.run(6000);
    must("stays-off", !w.engaged(), "Stays off while the XIAO is silent");
    tell("says-free", w.aio.logHas("the module is free again", mark), "Says the program on the XIAO's WiFi is gone", logSince(w, mark, 400));
    const uint32_t net0 = w.netTo9999;
    w.run(3000);
    must("gps-on-cable", w.netTo9999 - net0 >= 25, "GPS goes out on the network cable again", fmt("%u datagrams in 3 s", w.netTo9999 - net0));

    w.xiao.fitted = true;                           // the XIAO is back
    w.runUntil([&] { return w.xiao.state == 2; }, 8000);
    w.run(8000);
    must("back", w.xiao.state == 2 && !w.tab.heardPgn(253, w.now() - 2000).empty(), "With the XIAO back the program is answered again",
         fmt("bridge state %u, %zu PGN 253 in 2 s", w.xiao.state, w.tab.heardPgn(253, w.now() - 2000).size()));
    must("no-restart", w.aio.boots == boots, "No restart of the module", fmt("%u starts", w.aio.boots));
    engageWifi(w, false);
    w.run(1000);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wifi-bridge-tablet-leaves", "Steering through the XIAO's WiFi bridge, the tablet loses the XIAO's WiFi", { Kit::PumaCytron, Kit::F9pDanfoss })
{
    World w(kit);
    wifiTablet(w);
    w.tab.period254 = 10;                           // AgOpenWeb's steering packets at 100 Hz
    w.startUp();
    Json st = w.status();
    must("page-says", st["xiao"]["bridge"].num() == 2 && st["net"]["aogWifi"].num() == 1 && st["net"]["aogIp"].str() == "192.168.4.2",
         "The module's page says the program is on the XIAO's WiFi", fmt("bridge %g, program IP %s", st["xiao"]["bridge"].num(), st["net"]["aogIp"].str().c_str()));
    const uint32_t net0 = w.netTo9999;
    w.tractor.kmh = 8;
    w.run(1000);
    engageWifi(w, true);
    w.run(8000);
    must("steering", w.engaged(), "Steers for the program on the XIAO's WiFi");
    must("one-way", w.netTo9999 == net0, "Nothing for the program goes out on the network cable while it is on the WiFi (it would get everything twice)",
         fmt("%u datagrams to UDP 9999 on the cable in 9 s", w.netTo9999 - net0));
    st = w.status();
    must("none-lost", st["xiao"]["brDrop"].num() == 0 && w.xiao.dropped == 0, "At steering packets at 100 Hz nothing is dropped at the link, either way",
         fmt("to the program: %g dropped of %g; to the module: %u dropped of %u", st["xiao"]["brDrop"].num(), st["xiao"]["brOut"].num(), w.xiao.dropped, w.xiao.toModule));
    const size_t n253 = w.tab.heardPgn(253, w.now() - 5000).size();
    must("pgn253-100hz", n253 >= 480, "PGN 253 back for every steering packet (100 Hz)", fmt("%zu in 5 s", n253));
    const uint32_t s141 = w.xiao.pgns[141];
    w.run(3000);
    must("page-data-goes-on", w.xiao.pgns[141] - s141 >= 20, "The module's status for the XIAO's page still gets through beside the program's packets",
         fmt("%u status frames in 3 s", w.xiao.pgns[141] - s141));

    const size_t mark = w.aio.logMark();
    w.tab.on = false;                               // out of the XIAO's range
    const uint64_t off = msUntilOff(w, 5000);
    must("off-in-time", off <= 2600, "Outputs off within 2.6 s of the last steering packet", fmt("%llu ms", (unsigned long long)off));
    w.run(4000);
    st = w.status();
    must("free", st["xiao"]["bridge"].num() == 0, "After 3 s of silence the module is free again", fmt("bridge %g", st["xiao"]["bridge"].num()));
    tell("says-free", w.aio.logHas("the module is free again", mark), "Says the program on the XIAO's WiFi went silent", logSince(w, mark, 400));
    const uint32_t net1 = w.netTo9999;
    w.run(3000);
    must("gps-on-cable", w.netTo9999 - net1 >= 25, "GPS goes out on the network cable again", fmt("%u datagrams in 3 s", w.netTo9999 - net1));
    reportRules(w);
}

// A WiFi hop sometimes holds a packet back and lets it go with the next one. AgOpenWeb sends the packet with a changed
// AutoSteer button and holds the next one 30 ms, so the firmware's 25 ms steering block sees the change; glued together,
// the second (unchanged) packet came before that block and the press was lost (30 Nov 2026)
SCENARIO(User::FieldFailures, "wifi-bridge-engage-glued", "Through the XIAO's WiFi bridge, every press of AgOpenWeb's AutoSteer button arrives glued to the next steering packet", allKits())
{
    World w(kit);
    w.cableIn = false;
    wifiTablet(w);
    w.tab.period254 = 10;                           // AgOpenWeb's steering packets at 100 Hz
    w.tab.gluedEngage = true;
    w.startUp();
    w.tractor.kmh = 8;
    w.run(1000);
    int ons = 0, offs = 0;
    std::string missed;
    for (int k = 1; k <= 10; k++)
    {
        engageWifi(w, true);
        w.run(1500);
        if (w.engaged()) ons++; else missed += fmt(" on %d", k);
        engageWifi(w, false);
        w.expectOff("the program disengaged", 200);
        w.run(1500);
        w.expectOffEnd();
        if (!w.engaged()) offs++; else missed += fmt(" off %d", k);
    }
    must("every-on", ons == 10, "Steers after every press of the screen's button (10 of 10)", fmt("%d of 10 (missed:%s)", ons, missed.empty() ? " none" : missed.c_str()));
    must("every-off", offs == 10, "Stops after every press off (10 of 10)", fmt("%d of 10", offs));
    reportRules(w);
}

// The module's page through the XIAO when the phone or the link fails, a tablet steering through the bridge all along
SCENARIO(User::FieldFailures, "page-through-xiao-phone-leaves", "The module's page through the XIAO: the phone walks away mid-page, a XIAO that stops taking, a piece lost on the link", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.cableIn = false;
    wifiTablet(w);
    w.startUp();
    w.tractor.kmh = 8;
    w.tractor.x = -0.5f;
    w.run(2000);
    engageWifi(w, true);
    w.run(8000);

    // a slow phone (2 kB/s) that leaves after 1.5 s: the XIAO says so, the next request is answered at once
    w.xiao.web.takePerMs = 2;
    const Http left = w.httpXiaoRaw("GET / HTTP/1.1\r\nHost: 192.168.5.1:8080\r\n\r\n", 1500);
    w.xiao.web.takePerMs = 4000;
    w.run(300);
    const Http next = w.httpXiao("GET", "/api/status", "", {}, 3000);
    must("after-leave", next.code == 200 && next.jsonOk, "After a phone left mid-page, the next request is answered", fmt("HTTP %d after %u ms", next.code, next.ms));
    note("left", fmt("the phone had %zu bytes of the page when it left", left.body.size()));

    // a XIAO that stops taking the answer and says nothing (its own trouble): the module gives up, the next one works
    w.xiao.web.takePerMs = 0;
    w.httpXiaoRaw("GET / HTTP/1.1\r\nHost: 192.168.5.1:8080\r\n\r\n", 2000, false);
    w.xiao.web.takePerMs = 4000;
    w.run(8000);
    const Http diag = w.httpXiao("GET", "/api/diag", "", {}, 3000);
    must("given-up", diag.jsonOk && diag.json["web"]["viaXiaoBroken"].num() >= 1, "An answer the XIAO stopped taking is given up (counted in the report)", diag.body.substr(0, 300));

    // a piece of a request lost on the link: no half request is served, the next one is
    const std::string text(400, 'n');
    w.xiao.web.dropPieceAt = 240;
    const Http lost = w.httpXiao("POST", "/api/note", text, {}, 2500);
    w.xiao.web.dropPieceAt = -1;
    must("lost-not-served", lost.code == 0, "A request with a piece lost on the link is not served", fmt("HTTP %d", lost.code));
    const Http note2 = w.httpXiao("GET", "/api/note", "", {}, 3000);
    must("lost-not-saved", note2.jsonOk && note2.json["note"].s != text, "... and its half is not saved", note2.body.substr(0, 120));
    must("still-steering", w.engaged() && fabsf(w.tractor.x) < 0.15f, "Steers on through all of it", fmt("%s, %.2f m off the line", w.engaged() ? "steering" : "not steering", w.tractor.x));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "power-cut-role-save", "A spare module set as the seed drill's GPS: Tractor is chosen on its page and the power goes while it is saved",
         { Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    Http h = w.http("POST", "/api/settings", "role=1");
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    w.run(3000);
    must("implement", w.status()["impl"]["on"].num() == 1, "Runs as an implement's GPS", h.body.substr(0, 120));
    const std::vector<uint8_t> before = w.aio.dev.eeprom;
    const uint32_t w0 = w.aio.dev.eepromWrites;
    w.http("POST", "/api/settings", "role=0");
    const int n = (int)(w.aio.dev.eepromWrites - w0);
    note("bytes", fmt("saving Tractor changes %d bytes of the EEPROM", n));
    must("saved-whole", n >= 2, "Saving the role writes the EEPROM", fmt("%d bytes", n));
    // the power gone after 1, half and all but one of those bytes: each time it starts as the implement's GPS again
    std::string bad;
    uint32_t boots = w.aio.boots;
    for (int k : { 1, n / 2, n - 1 })
    {
        if (k < 1 || k >= n) continue;
        w.aio.dev.eeprom = before;               // the role saved before, the module still running
        w.aio.dev.eepromWritesLeft = k;
        w.http("POST", "/api/settings", "role=0");
        w.aio.dev.eepromWritesLeft = -1;
        w.aio.powerOff();
        w.run(200);
        w.aio.powerOn();
        w.runUntil([&] { return w.aio.boots == boots + 1; }, 6000);
        boots = w.aio.boots;
        w.run(3000);
        const Json st = w.status();
        if (st["impl"]["on"].num() != 1) bad += fmt(" cut after %d of %d bytes: started as a tractor's module;", k, n);
    }
    must("keeps-implement", bad.empty(), "A save cut short by the power keeps the role saved before: never a second tractor GPS", bad);
    // and a save not cut short is taken at the next start
    w.aio.dev.eeprom = before;
    w.http("POST", "/api/settings", "role=0");
    w.aio.powerOff();
    w.run(200);
    w.aio.powerOn();
    w.runUntil([&] { return w.aio.boots == boots + 1; }, 6000);
    w.run(3000);
    must("whole-save-taken", w.status()["impl"]["on"].num() == 0 && w.aio.dev.ip == IPAddress(192, 168, 5, 126),
         "A save not cut short is taken: a tractor's module again (IP .126)", w.aio.dev.ip.str());
    reportRules(w);
}

// ---------------------------------------------------------------- the wheel IMU node (zWheelImu.ino), test only
// Fitted, learned (a U-turn and a straight pass), round again to head north for AgOpenWeb's line
static void wheelImuReady(World& w)
{
    w.wimu.fitted = true;
    w.tractor.wheelbase = 3.20f;         // the module's own default (no PGN 247 from the harness's AgOpenWeb)
    w.startUp();
    if (w.wimu.onPort3) w.http("POST", "/api/settings", "port3=1");
    wheelImuLearn(w);
    driveWheels(w, 25, 9700);
    driveWheels(w, 0, 10000);
}

SCENARIO(User::FieldFailures, "wheel-imu-unplugged",
         "The wheel IMU node's CAN cable comes off while steering, the wheels turn meanwhile, it is plugged back: its zero is learned again, the steering never minds",
         { Kit::PumaCytron, Kit::F9pDanfoss })
{
    World w(kit);
    wheelImuReady(w);
    Json st = w.status();
    must("ready", st["steer"]["wimu"]["state"].str() == "ready", "Ready before the cable comes off", st["steer"]["wimu"]["state"].str());
    w.aow.lineX = w.tractor.x + 0.3f;
    steerFor(w, 8, 5000);
    const size_t mark = w.aio.logMark();
    w.wimu.canWired = false;
    w.run(1000);
    st = w.status();
    must("lost", st["steer"]["wimu"]["lost"].num() == 1 && st["steer"]["wimu"]["state"].str() == "lost" && st["steer"]["wimu"]["ok"].num() == 0,
         "The page shows the node lost, no angle", st["steer"]["wimu"]["state"].str());
    tell("says-lost", w.aio.logHas("[status] Wheel IMU node lost (no frame for 0.2 s)", mark), "Says the node is lost (its Messages)", w.aio.logLine("Wheel IMU node", mark));
    must("steering-on", w.engaged(), "AutoSteer goes on steering (the wheel IMU is test only)");
    // and really steers: the wheels go where AgOpenWeb asks, with the node lost
    w.aow.guide = false;
    w.aow.setDeg = 6.0f;
    w.runUntil([&] { return fabsf(w.tractor.wheelDeg - 6.0f) < 0.5f; }, 3000);
    w.run(500);
    must("steers-while-lost", w.engaged() && fabsf(w.tractor.wheelDeg - 6.0f) < 0.5f,
         "With the node lost the wheels still go to the angle AgOpenWeb asks (6 deg) and stay there", fmt("wheels %.2f deg", w.tractor.wheelDeg));
    w.aow.setDeg = 0.0f;
    w.aow.guide = true;
    // the driver takes over and turns while the cable is off: the node's sum misses that turn
    engage(w, false);
    w.run(500);
    driveWheels(w, 10, 4000);
    driveWheels(w, 0, 2000);
    w.wimu.canWired = true;
    w.run(300);
    st = w.status();
    must("learns-again", st["steer"]["wimu"]["state"].str() == "zero" && st["steer"]["wimu"]["ok"].num() == 0,
         "Back on the bus: the zero is learned again before its angle counts (the wheels may have turned meanwhile)", st["steer"]["wimu"]["state"].str());
    tell("says-back", w.aio.logHas("[status] Wheel IMU node back on the CAN bus", mark), "Says the node is back");
    driveWheels(w, 0, 12000);
    st = w.status();
    must("right-again", st["steer"]["wimu"]["state"].str() == "ready" && fabsf((float)st["steer"]["wimu"]["angle"].num() - w.tractor.wheelDeg) < 0.5f,
         "After 12 s straight it is ready again, within 0.5 deg of the wheels",
         fmt("%s, %.2f deg, wheels %.2f", st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["wimu"]["angle"].num(), w.tractor.wheelDeg));
    must("lost-count", st["steer"]["wimu"]["lostN"].num() == 1, "Counts the loss once", fmt("%g", st["steer"]["wimu"]["lostN"].num()));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-tm171-silent",
         "The wheel IMU node's TM171 stops sending (its wire), then sends again; the tractor's IMU stops for 1 s; its direction is changed on the page", { Kit::PumaCytron })
{
    World w(kit);
    wheelImuReady(w);
    const size_t mark = w.aio.logMark();
    w.wimu.imuOk = false;
    w.run(1000);
    Json st = w.status();
    must("node-imu", st["steer"]["wimu"]["state"].str() == "nodeImu" && st["steer"]["wimu"]["ok"].num() == 0, "The page says the node's TM171 sends nothing, no angle",
         st["steer"]["wimu"]["state"].str());
    tell("says-silent", w.aio.logHas("[status] Wheel IMU node: its TM171 sends nothing", mark), "Says so in its Messages", w.aio.logLine("Wheel IMU node", mark));
    driveWheels(w, 6, 3000);
    driveWheels(w, 0, 2000);
    w.wimu.imuOk = true;
    w.run(300);
    st = w.status();
    must("learns-again", st["steer"]["wimu"]["state"].str() == "zero", "Sending again: the zero is learned again first", st["steer"]["wimu"]["state"].str());
    driveWheels(w, 0, 12000);
    st = w.status();
    must("right-again", st["steer"]["wimu"]["state"].str() == "ready" && fabsf((float)st["steer"]["wimu"]["angle"].num() - w.tractor.wheelDeg) < 0.5f,
         "After 12 s straight it is ready again, within 0.5 deg of the wheels",
         fmt("%s, %.2f deg", st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["wimu"]["angle"].num()));
    // the tractor's own IMU silent for 1 s while the wheels turn: that turn is missing from the sums
    w.imu.on = false;
    driveWheels(w, 6, 1000);
    w.imu.on = true;
    driveWheels(w, 0, 300);
    st = w.status();
    must("tractor-imu-gap", st["steer"]["wimu"]["state"].str() == "zero" && st["steer"]["wimu"]["ok"].num() == 0 && st["steer"]["wimu"]["refOk"].num() == 0,
         "After a gap in the tractor IMU's yaw: the zero is learned again, its old turn rate not used as the GPS angle", st["steer"]["wimu"]["state"].str());
    driveWheels(w, 0, 12000);
    st = w.status();
    must("right-after-gap", st["steer"]["wimu"]["state"].str() == "ready" && fabsf((float)st["steer"]["wimu"]["angle"].num() - w.tractor.wheelDeg) < 0.5f,
         "... then ready again, within 0.5 deg of the wheels", fmt("%s, %.2f deg", st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["wimu"]["angle"].num()));
    // the tractor IMU's direction set the other way on the Settings page: all that was learned went with the old one
    const Http h = w.http("POST", "/api/settings", "tm171YawSign=-1");
    w.run(300);
    st = w.status();
    must("direction-set", h.code == 200 && st["steer"]["wimu"]["state"].str() != "ready" && st["steer"]["wimu"]["zeroS"].num() < 1,
         "The tractor IMU's direction changed on the page: learned again, not ready at once",
         fmt("HTTP %d, %s, zero learned %g s", h.code, st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["wimu"]["zeroS"].num()));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-other-imu",
         "The wheel IMU node restarts with another IMU (its TM171 unplugged, so it takes the board's chip, fitted the other way up): the page says which, and all is learned again, which way it turns too",
         { Kit::PumaCytron })
{
    World w(kit);
    wheelImuReady(w);
    Json st = w.status();
    must("tm171", st["steer"]["wimu"]["state"].str() == "ready" && st["steer"]["wimu"]["src"].num() == 0 && st["steer"]["wimu"]["dir"].num() == 1,
         "Ready with its TM171: the page says a TM171 (src 0), turning the same way as the tractor's IMU",
         fmt("%s, src %g, dir %g", st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["wimu"]["src"].num(), st["steer"]["wimu"]["dir"].num()));
    const size_t mark = w.aio.logMark();
    // its 12 V off, the TM171 unplugged, on again: the node now sends the board's own chip, which turns the other way
    w.wimu.powered = false;
    w.run(1000);
    w.wimu.src = 1;
    w.wimu.upsideDown = !w.wimu.upsideDown;
    w.wimu.imuOk = false;                // (it says nothing valid while it chooses)
    w.wimu.powered = true;
    w.run(3000);
    w.wimu.imuOk = true;
    w.run(500);
    st = w.status();
    must("chip", st["steer"]["wimu"]["src"].num() == 1 && st["steer"]["wimu"]["dir"].num() == 0 && st["steer"]["wimu"]["state"].str() == "direction" &&
         st["steer"]["wimu"]["ok"].num() == 0,
         "The page says the board's chip (src 1) and learns which way it turns again: no angle meanwhile",
         fmt("src %g, dir %g, %s", st["steer"]["wimu"]["src"].num(), st["steer"]["wimu"]["dir"].num(), st["steer"]["wimu"]["state"].str().c_str()));
    must("scales-forgotten", st["steer"]["wimu"]["kLs"].num() == 0 && st["steer"]["wimu"]["kRs"].num() == 0 && st["steer"]["wimu"]["dN"].num() == 0,
         "The TM171's scales and drift are not kept for the chip", fmt("scale learned %g / %g s, drift from %g turns", st["steer"]["wimu"]["kLs"].num(),
         st["steer"]["wimu"]["kRs"].num(), st["steer"]["wimu"]["dN"].num()));
    tell("says-other", w.aio.logHas("[status] Wheel IMU node: now its board's IMU chip (another IMU)", mark), "Says so in its Messages", w.aio.logLine("Wheel IMU node: now", mark));
    wheelImuLearn(w);
    st = w.status();
    must("right-again", st["steer"]["wimu"]["state"].str() == "ready" && st["steer"]["wimu"]["dir"].num() == -1 &&
         fabsf((float)st["steer"]["wimu"]["angle"].num() - w.tractor.wheelDeg) < 0.5f,
         "After a U-turn and a straight pass: ready again, the other way round, within 0.5 deg of the wheels",
         fmt("%s, dir %g, %.2f deg, wheels %.2f", st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["wimu"]["dir"].num(), st["steer"]["wimu"]["angle"].num(),
             w.tractor.wheelDeg));
    driveWheels(w, 8, 4000);
    st = w.status();
    must("curve-right", fabsf((float)st["steer"]["wimu"]["angle"].num() - 8.0f) < 1.0f, "A gentle curve right (8 deg) with the chip: within 1 deg, the right side",
         fmt("%.2f deg", st["steer"]["wimu"]["angle"].num()));
    reportRules(w);
}

// The GPS tab's "UBX output" button (act=ubxon) with a u-blox receiver: the command must hold the one setting it is for
SCENARIO(User::FieldFailures, "ubx-output-on", "A u-blox receiver without UBX output: the GPS tab's button asks it to switch the output on", { Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    w.run(3000);
    w.rx.fromModule.clear();
    const Http h = w.http("POST", "/api/gps", "act=ubxon");
    w.run(1500);
    // UBX-CFG-VALSET, 9 bytes: version 0, the layers, CFG-UART1OUTPROT-UBX (0x10740001) = 1
    static const char want[] = { (char)0xB5, 0x62, 0x06, (char)0x8A, 9, 0, 0, 7, 0, 0, 0x01, 0x00, 0x74, 0x10, 0x01 };
    must("asked", h.code == 200 && w.rx.fromModule.find(std::string(want, sizeof(want))) != std::string::npos,
         "The receiver is sent CFG-UART1OUTPROT-UBX = 1", fmt("HTTP %d, %zu bytes to the receiver", h.code, w.rx.fromModule.size()));
    reportRules(w);
}

// Steering by the wheel IMU (chosen on the Settings page), no WAS on the board, on AgOpenWeb's line
static void wheelImuSteering(World& w)
{
    w.was.unplugged = true;
    if (w.ki.imu == Imu::None) { w.imu.kind = Imu::TM171; w.imu.on = true; }
    wheelImuReady(w);
    w.http("POST", "/api/settings", "wasFrom=1");
    driveWheels(w, 0, w.wimu.onPort3 ? 20000 : 10000);      // (the zero is learned again after the choice)
    w.aow.lineX = w.tractor.x + 0.3f;
    steerFor(w, 8, 8000);
    must("steering", w.engaged() && w.status()["steer"]["imuWas"].num() == 1, "Steering by the wheel IMU, no WAS on the board", w.status()["steer"]["imuWhy"].str());
}

// slewMs: the degrees come in small steps over this long (0: at once). wheel: on the wheel IMU, not the tractor's
static void tractorYawStep(World& w, int slewMs, float deg = 10, bool wheel = false)
{
    if (w.ki.act == Act::Keya) w.aow.sc.singleWas = false;
    wheelImuSteering(w);
    w.aow.guide = false;
    w.aow.setDeg = 0;
    w.run(2000);
    const float before = w.tractor.wheelDeg;
    w.expectOff(wheel ? "the wheel IMU's yaw stepped" : "the tractor IMU's heading stepped", 350);
    float& yaw = wheel ? w.wimu.mountDeg : w.imu.yaw0;
    for (int t = 0; t < slewMs; t++) { yaw += deg / slewMs; w.run(1); }
    if (!slewMs) yaw += deg;
    float most = 0;
    for (int k = 0; k < 30; k++) { w.run(100); most = std::max(most, fabsf(w.tractor.wheelDeg - before)); }
    must("wheels-stay", most < (wheel ? 3.0f : 2.0f), "The wheels do not follow the step", fmt("%.1f deg", most));
    must("off", !w.engaged() && w.status()["steer"]["off"].str() == "wheelimu", "Autosteer is off, and the page says why",
         fmt("engaged %d, off '%s'", (int)w.engaged(), w.status()["steer"]["off"].str().c_str()));
    w.expectOffEnd();
    driveWheels(w, 0, 12000);
    engage(w, false);
    w.run(500);
    engage(w, true);
    w.aow.setDeg = 8;
    w.run(4000);
    must("then-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 8) < 1.5f, "After a straight stretch it steers again, the wheels where they are asked",
         fmt("engaged %d, %.1f deg", (int)w.engaged(), w.tractor.wheelDeg));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-tractor-yaw-step",
         "Steering by the wheel IMU, the tractor IMU's heading steps 10 deg at once (a knock, its compass): it is no turn, so the wheel angle is not steered by it",
         { Kit::PumaCytron, Kit::Um982Keya, Kit::F9pDanfoss })
{
    World w(kit);
    tractorYawStep(w, 0);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-tractor-yaw-slew",
         "The same 10 deg put right by the tractor IMU in small steps over 0.1 s: faster than any tractor turns, so no turn either",
         { Kit::PumaCytron, Kit::Um982Keya, Kit::F9pDanfoss })
{
    World w(kit);
    tractorYawStep(w, 100);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-own-yaw-slew",
         "The wheel IMU's own yaw put 40 deg right in small steps over 0.2 s, 2 deg a frame: no wheel turns so fast",
         { Kit::PumaCytron, Kit::Um982Keya, Kit::F9pDanfoss })
{
    World w(kit);
    tractorYawStep(w, 200, 40, true);
}

// Found by CodeRabbit: each frame had the time of one at 25 Hz
SCENARIO(User::FieldFailures, "wheel-imu-was-port-yaw-slew",
         "The same with no node: the wheel's TM171 wired to the radio port and set to 100 Hz",
         { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.wimu.onPort3 = true;
    w.wimu.portMs = 10;
    tractorYawStep(w, 200, 40, true);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-yaw-put-right-standing",
         "Two antennas, steering by the wheel IMU: the tractor stops and its IMU puts its heading 20 deg right just before it drives off: no turn of the tractor's, so the wheel angle stays known",
         { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    if (w.ki.act == Act::Keya) w.aow.sc.singleWas = false;
    wheelImuSteering(w);
    engage(w, false);
    w.tractor.kmh = 0;
    w.run(3000);
    const bool before = w.status()["steer"]["imuBlock"].num() == 0;
    w.tractor.kmh = 5;
    for (int i = 0; i < 4; i++) { w.imu.yaw0 += 5; w.run(10); }
    w.run(20);
    const bool still = w.status()["gnss"]["kmh"].num() < 0.5;    // the GPS has not seen it move yet
    bool lost = false;
    for (int i = 0; i < 20; i++) { w.run(50); if (w.status()["steer"]["imuBlock"].num() != 0) lost = true; }
    must("stays-known", before && still && !lost, "The wheel angle is known as it drives off", fmt("known before %d, standing %d, lost %d: %s", before, still, lost, w.status()["steer"]["imuWhy"].str().c_str()));
    const size_t mark = w.aio.logMark();
    w.aow.lineX = w.tractor.x;
    steerFor(w, 8, 6000);
    const Json st = w.status();
    must("steers", w.engaged(), "Autosteer goes on at once", fmt("off '%s', block %g '%s'", st["steer"]["off"].str().c_str(), st["steer"]["imuBlock"].num(), st["steer"]["imuWhy"].str().c_str()) + logSince(w, mark, 1500));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-unplugged",
         "Steering by the wheel IMU, its CAN cable comes off: off at once; back on, it waits for a straight stretch and for the steer switch",
         { Kit::PumaCytron, Kit::Um982Keya, Kit::F9pDanfoss })
{
    World w(kit);
    if (w.ki.act == Act::Keya) w.aow.sc.singleWas = false;
    wheelImuSteering(w);
    size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.wimu.canWired = false;
    w.expectOff("the wheel IMU node was unplugged", 350);
    const uint64_t off = msUntilOff(w, 2000);
    must("off-fast", off <= 350, "Steering off within 0.35 s of the node's last frame", fmt("%llu ms", (unsigned long long)off));
    w.run(300);
    tell("told", w.aow.screenHas("wheel IMU not on the CAN bus", smark), "AgOpenWeb's screen says why", lastScreen(w));
    Json st = w.status();
    must("page", st["steer"]["off"].str() == "wheelimu" && st["steer"]["offVal"].num() == 0 && st["steer"]["imuBlock"].num() == 1, "So does the page",
         fmt("off '%s' %g, block %g", st["steer"]["off"].str().c_str(), st["steer"]["offVal"].num(), st["steer"]["imuBlock"].num()));
    // the driver leaves the switch on, turns by hand and plugs it back
    driveWheels(w, 10, 3000);
    driveWheels(w, 0, 1000);
    w.wimu.canWired = true;
    w.run(1000);
    must("not-yet", !w.engaged() && w.status()["steer"]["imuBlock"].num() == 1, "Plugged back: still off, its zero is learned again first", w.status()["steer"]["imuWhy"].str());
    driveWheels(w, 0, 10000);
    st = w.status();
    if (w.ki.steerMode == 1)
    {
        must("switch-left-on", !w.engaged() && st["steer"]["imuBlock"].num() == 1 && st["steer"]["imuWhy"].str().empty(),
             "Known again with the steer switch left on: it does not start steering by itself", fmt("block %g, '%s'", st["steer"]["imuBlock"].num(), st["steer"]["imuWhy"].str().c_str()));
        tell("told-switch", told(w, mark, smark, "steer switch off and on"), "Says to turn the steer switch off and on", lastScreen(w));
    }
    w.expectOffEnd();
    engage(w, false);
    w.run(500);
    w.aow.lineX = w.tractor.x + 0.3f;
    steerFor(w, 8, 12000);
    must("steers-again", w.engaged() && fabsf(w.tractor.x - w.aow.lineX) < 0.15f, "Engaged again it steers onto the line", fmt("%.2f m off", w.tractor.x - w.aow.lineX));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-tractor-imu-dies",
         "Steering by the wheel IMU, the tractor's own IMU stops sending: off at once",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    wheelImuSteering(w);
    const size_t smark = w.aow.screen.size();
    w.imu.on = false;
    w.expectOff("the tractor's IMU stopped", 450);
    const uint64_t off = msUntilOff(w, 2000);
    must("off-fast", off <= 450, "Steering off within 0.45 s of the tractor IMU's last yaw", fmt("%llu ms", (unsigned long long)off));
    w.run(300);
    tell("told", w.aow.screenHas("tractor IMU", smark), "AgOpenWeb's screen names the tractor's IMU", lastScreen(w));
    w.run(2000);
    must("stays-off", !w.engaged(), "Stays off without it");
    w.expectOffEnd();
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-frozen",
         "Steering a curve by the wheel IMU, the tractor's own IMU freezes (keeps sending the same yaw): the angle no longer matches the GPS heading, autosteer off",
         { Kit::PumaCytron })
{
    World w(kit);
    wheelImuSteering(w);
    w.aow.guide = false;
    w.aow.setDeg = 20;
    w.run(4000);
    must("in-the-curve", w.engaged() && fabsf(w.tractor.wheelDeg - 20) < 1.5f, "In a 20 deg curve", fmt("wheels %.1f deg", w.tractor.wheelDeg));
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.ruleRightWay = false;              // it steers by an angle that is wrong until the GPS shows it
    w.imu.frozen = true;
    const uint64_t off = msUntilOff(w, 8000);
    must("off", off <= 4500, "Off within 4.5 s", fmt("%llu ms, wheels %.1f deg", (unsigned long long)off, w.tractor.wheelDeg));
    note("frozen", fmt("off after %.1f s, wheels at %.1f deg: ", off / 1000.0f, w.tractor.wheelDeg) + lastScreen(w));
    w.run(300);
    tell("told", told(w, mark, smark, "does not match the GPS") || told(w, mark, smark, "tractor IMU"), "Says what is wrong", lastScreen(w));
    engage(w, false);
    w.run(500);
    engage(w, true);
    w.run(3000);
    must("stays-off", !w.engaged(), "Does not steer again with the IMU frozen", w.status()["steer"]["imuWhy"].str());
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-no-fix",
         "Steering a curve by the wheel IMU, the GPS loses its position for 6 s (trees), its speed empty: the tractor must not count as standing, the wheel angle stays right",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    wheelImuSteering(w);
    w.aow.guide = false;
    w.aow.setDeg = 20;
    w.run(4000);
    must("in-the-curve", w.engaged() && fabsf(w.tractor.wheelDeg - 20) < 1.5f, "In a 20 deg curve", fmt("wheels %.1f deg", w.tractor.wheelDeg));
    w.rx.fix = '0';
    float worst = 0;
    for (int i = 0; i < 90; i++)
    {
        if (i == 60) w.rx.fix = '4';
        w.run(100);
        worst = std::max(worst, fabsf(w.status()["steer"]["wimu"]["angle"].num() - w.tractor.wheelDeg));
    }
    must("angle-right", worst < 2.0f, "Its angle stays within 2 deg of the wheels', without the position and after it is back", fmt("%.1f deg off", worst));
    must("wheels-right", !w.engaged() || fabsf(w.tractor.wheelDeg - 20) < 2.0f, "The wheels stay where they were asked", fmt("wheels %.1f deg", w.tractor.wheelDeg));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-was-loose",
         "Steering by the wheel IMU, it comes off its bracket (it turns with the tractor, no longer with the wheels): off before the wheels are far wrong",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    wheelImuSteering(w);
    w.aow.guide = false;
    w.aow.setDeg = 0;
    w.run(2000);
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.ruleRightWay = false;              // it steers by an angle that is wrong until the wheels or the GPS show it
    w.wimu.loose = true;
    w.aow.setDeg = 2.5f;                 // a small correction: the wheels creep on, as the angle never answers
    const uint64_t off = msUntilOff(w, 15000);
    must("off", off <= 2000 && fabsf(w.tractor.wheelDeg) < 20.0f, "Off within 2 s, before the wheels are 20 deg out",
         fmt("%llu ms, wheels %.1f deg", (unsigned long long)off, w.tractor.wheelDeg));
    note("loose", fmt("off after %.1f s with the wheels at %.1f deg", off / 1000.0f, w.tractor.wheelDeg));
    w.run(300);
    tell("told", told(w, mark, smark, "wheel IMU") || told(w, mark, smark, "did not follow"), "Says what is wrong", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-millis-wrap",
         "The wheel IMU learns and keeps its history through the 49.7-day millis() wrap", { Kit::PumaCytron })
{
    World w(kit);
    w.aio.dev.millisOffset = 0xFFFFFFFFu - 40000u;    // the wrap 40 s after power-on, in the middle of the learning
    wheelImuReady(w);
    Json st = w.status();
    must("ready", st["steer"]["wimu"]["state"].str() == "ready" && fabsf((float)st["steer"]["wimu"]["angle"].num() - w.tractor.wheelDeg) < 0.5f,
         "Ready after the wrap, within 0.5 deg of the wheels",
         fmt("%s, %.2f deg, wheels %.2f", st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["wimu"]["angle"].num(), w.tractor.wheelDeg));
    int pieces = 0;
    bool ok = false;
    const auto rows = wheelImuRows(w, pieces, ok);
    must("csv-time", ok && rows.size() >= 300, "Its CSV goes through the wrap: row after row, the time always counting up",
         fmt("%zu rows%s", rows.size(), ok ? "" : ", a row out of order or its time going back"));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wheel-imu-silent-first-turn",
         "The wheel IMU node's TM171 silent through the first U-turn (its direction not learned yet), then sending: that turn is no vote, the next one teaches the direction right",
         { Kit::PumaCytron })
{
    World w(kit);
    w.wimu.fitted = true;
    w.wimu.imuOk = false;
    w.tractor.wheelbase = 3.20f;
    w.startUp();
    w.tractor.kmh = 8;
    driveWheels(w, 0, 5000);
    driveWheels(w, 25, 9700);           // about 180 degrees, the node silent
    driveWheels(w, 0, 3000);
    Json st = w.status();
    must("no-direction", st["steer"]["wimu"]["dir"].num() == 0, "No direction learned from a turn the node did not measure",
         fmt("direction %g, state %s", st["steer"]["wimu"]["dir"].num(), st["steer"]["wimu"]["state"].str().c_str()));
    w.wimu.imuOk = true;
    wheelImuLearn(w);
    st = w.status();
    must("direction-right", st["steer"]["wimu"]["dir"].num() == 1 && st["steer"]["wimu"]["state"].str() == "ready",
         "Sending again: the next U-turn teaches the direction right (+1), then ready",
         fmt("direction %g, state %s", st["steer"]["wimu"]["dir"].num(), st["steer"]["wimu"]["state"].str().c_str()));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "lsm6dsk320x-unplugged",
         "The LSM6DSK320X board loses its contact (a loose pin), parked; it is pushed back in; then the chip alone loses power for a moment (its settings gone)",
         { Kit::F9pIbt2 })
{
    World w(kit);
    w.imu.kind = Imu::Lsm;
    w.startUp();
    w.tractor.rollDeg = 3.0f;
    w.run(1000);
    size_t mark = w.aio.logMark();
    w.imu.on = false;                                  // off the bus: no answer at 0x6A
    w.run(4500);
    must("silent", w.aio.logHas("[status] IMU: LSM6DSK320X (I2C 0x6A) silent for 3 s, started again: NO ANSWER", mark),
         "After 3 s silent (autosteer off) it tries to start it again and says it does not answer", logSince(w, mark, 400));
    Json st = w.status();
    must("no-data", st["tm"]["ok"].num() == 0, "The page shows the IMU without data");
    w.imu.on = true;                                   // back in: it comes up from power-on
    w.run(11000);
    st = w.status();
    must("back", w.aio.logHas("started again: it answers", mark) && fabsf((float)st["tm"]["roll"].num() - 3.0f) < 0.15f && st["tm"]["ok"].num() == 1,
         "Pushed back in, the next try (10 s apart) sets it up again and its roll comes back", fmt("roll %.2f, %s", st["tm"]["roll"].num(), logSince(w, mark, 300).c_str()));
    // its 3.3 V dips: the chip comes back on its power-up settings, the fusion off, the quaternion all zero
    mark = w.aio.logMark();
    w.tractor.rollDeg = -1.0f;
    w.lsm.powerUp();
    w.run(12000);
    st = w.status();
    must("after-dip", w.aio.logHas("started again: it answers", mark) && fabsf((float)st["tm"]["roll"].num() + 1.0f) < 0.15f,
         "Zeros for 3 s count as silent: set up again, the roll right", fmt("roll %.2f, %s", st["tm"]["roll"].num(), logSince(w, mark, 300).c_str()));
    reportRules(w);
}

// The heading of the last sentence of this kind the program got, as it stands there (its field of that number); -1 none
static float sentHeading(World& w, const char* head, int field)
{
    for (size_t i = w.aow.nmea.size(); i-- > 0;)
    {
        const std::string& l = w.aow.nmea[i];
        if (l.compare(0, strlen(head), head) != 0) continue;
        size_t at = 0;
        for (int k = 0; k < field && at != std::string::npos; k++) at = l.find(',', at + (k > 0));
        return at == std::string::npos || at + 1 >= l.size() || l[at + 1] == ',' ? -1 : (float)atof(l.c_str() + at + 1);
    }
    return -1;
}

SCENARIO(User::FieldFailures, "bno085-i2c-lost-steering",
         "A BNO085 on I2C while autosteer steers: its payload does not come, its data line stands high, its plug comes out. The steering does not wait for it, and no old roll goes on as new",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.imu.kind = Imu::BnoI2c;
    w.imu.yaw0 += 90;                                   // (a rotation with no real part is none at 0 deg)
    w.startUp();
    w.tractor.rollDeg = 2.0f;
    steerFor(w, 8, 3000);
    Json st = w.status();
    must("found", w.aio.logHas("BNO085 on I2C 0x4A") && st["tm"]["ok"].num() == 1 && fabsf((float)st["tm"]["roll"].num() - 2.0f) < 0.2f, "Found on I2C, its roll right",
         fmt("roll %.2f, %s", st["tm"]["roll"].num(), w.aio.logLine("[boot] IMU").c_str()));
    float worst = 0;
    const float yaw = (float)st["tm"]["yaw"].num();
    for (int i = 0; i < 100; i++)                       // a base timestamp with no report behind it, between its reports
    {
        w.bno.out.push_back({ 9, 0, 3, 0, 0xFB, 2, 0, 0, 0 });
        for (int k = 0; k < 2; k++) { w.run(5); worst = fmaxf(worst, fabsf(remainderf((float)w.status()["tm"]["yaw"].num() - yaw, 360.0f))); }
    }
    must("short-report", worst < 3, "A report with no values in it changes nothing", fmt("its heading %.1f deg off at most", worst));
    const char* what[] = { "Its payload does not come", "Its data line stands high", "Its plug out" };
    for (int k = 0; k < 3; k++)
    {
        w.aio.resetLoopMax();
        (k == 0 ? w.bno.noPayload : w.bno.busHigh) = k < 2;
        w.imu.on = k < 2;
        steerFor(w, 8, 2000);
        must(fmt("loop-%d", k), w.aio.loopMaxUs < 50000, fmt("%s: no loop() pass longer than 50 ms", what[k]), fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
        st = w.status();
        must(fmt("no-data-%d", k), st["tm"]["ok"].num() == 0, fmt("%s: no roll from it", what[k]));
        must(fmt("steers-%d", k), w.engaged(), "AutoSteer goes on");
        w.bno.noPayload = w.bno.busHigh = false;
        if (!w.imu.on) break;
        steerFor(w, 8, 1000);
        st = w.status();
        must(fmt("back-%d", k), st["tm"]["ok"].num() == 1, "It comes again: the roll is back");
    }
    reportRules(w);
}

SCENARIO(User::FieldFailures, "bno085-i2c-bus-held-low",
         "A wire of the BNO085's I2C touches the frame while autosteer steers: after three tries it is asked now and then, not in every pass for a second",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.imu.kind = Imu::BnoI2c;
    w.imu.yaw0 += 90;
    w.startUp();
    steerFor(w, 8, 3000);
    w.bno.busLow = true;
    steerFor(w, 8, 1000);
    must("few-tries", w.bno.lowTries <= 7 && w.engaged(), "In the first second: 3 tries, then 4 a second (16 ms each, the steering waiting)", fmt("%u tries", w.bno.lowTries));
    w.bno.busLow = false;
    steerFor(w, 8, 1000);
    must("back", w.status()["tm"]["ok"].num() == 1, "The wire off the frame: its roll is back within a second");
    reportRules(w);
}

SCENARIO(User::FieldFailures, "bno085-i2c-back-from-silence",
         "A BNO085 on I2C silent, autosteer off: started again while it answers and reports nothing yet, the roll of before is not new",
         { Kit::PumaCytron })
{
    World w(kit);
    w.imu.kind = Imu::BnoI2c;
    w.startUp();
    w.run(2000);
    const size_t mark = w.aio.logMark();
    w.bno.noPayload = true;
    bool old = false;
    for (int i = 0; i < 500 && !w.aio.logHas("started again: it answers", mark); i++) { w.run(10); if (i > 100) { w.bno.noPayload = false; w.bno.reporting = false; } }
    must("restarted", w.aio.logHas("started again: it answers", mark), "Silent for 3 s: started again", logSince(w, mark, 300));
    w.bno.reporting = false;
    w.bno.out.clear();
    w.bno.noPayload = true;
    for (int i = 0; i < 30; i++) { w.run(10); if (w.status()["tm"]["ok"].num() == 1) old = true; }
    must("no-old-roll", !old, "Its old roll is not taken for a new one as it is started");
    reportRules(w);
}

// Found by Fable: after the three tries nothing was asked any more until the next start
SCENARIO(User::FieldFailures, "bno085-i2c-slow-to-start",
         "A BNO085 on I2C that answers at the start but does not work for a minute (a weak supply): found in the end with no restart, and another chip at the LSM6DSK320X's address is asked once",
         { Kit::PumaCytron })
{
    {
        World w(kit);
        w.imu.kind = Imu::BnoI2c;
        w.imu.yaw0 += 90;
        w.bno.noPayload = true;
        w.startUp();
        w.run(60000);
        must("said", w.aio.logHas("still does not answer as a BNO085"), "Its tries used up: the Messages say so", w.aio.logLine("[status] IMU"));
        w.bno.noPayload = false;
        w.run(70000);
        must("found", w.status()["tm"]["ok"].num() == 1, "Works again: found within a minute or so", w.aio.logLine("[status] IMU"));
        reportRules(w);
    }
    World w(kit);
    w.imu.kind = Imu::Lsm;
    w.imu.on = false;
    w.startUp();
    w.imu.on = true;
    w.run(50);
    w.lsm.main[0x0F] = 0x70;                            // an LSM6 of another kind
    w.lsm.main[0x01] = 0x12;
    const size_t mark = w.aio.logMark();
    w.run(20000);
    const std::string said = logSince(w, mark, 4000);
    size_t n = 0;
    for (size_t at = 0; (at = said.find("but not as an LSM6DSK320X", at)) != std::string::npos; at++) n++;
    w.lsm.main[0x01] = 0x12;
    w.run(20000);
    must("another-chip", n == 1 && w.lsm.main[0x01] == 0x12, "Another chip there: said once, then left alone", fmt("said %zu times, its register 1 is %02X", n, w.lsm.main[0x01]));

    // (CodeRabbit) its plug moves as it is being set up: it is no other chip
    World v(kit);
    v.imu.kind = Imu::Lsm;
    v.imu.on = false;
    v.startUp();
    const uint32_t resets = v.lsm.resets;
    bool gone = false;
    v.watchers.push_back([&] { if (!gone && v.lsm.resets > resets) { gone = true; v.imu.on = false; } });
    v.imu.on = true;
    v.runUntil([&] { return gone; }, 10000);
    v.run(3000);
    v.imu.on = true;
    v.run(8000);
    must("lsm-again", gone && v.status()["tm"]["ok"].num() == 1, "The LSM6DSK320X lost while it was being set up: found at the next try", fmt("lost %d, %s", (int)gone, v.aio.logLine("[status] IMU").c_str()));
}

// The steering outputs go off at the steering loop's next pass; a BNO085 silent for more than 3 s was set up again before it,
// the loop standing still for up to 1.5 s with the valve open
SCENARIO(User::FieldFailures, "bno085-i2c-lost-then-steering-off",
         "A BNO085 on I2C goes silent while autosteer steers, and 4 s later the driver takes autosteer off: the outputs go off at once, not after the IMU is set up again",
         { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss })
{
    uint64_t worst = 0;
    for (int i = 0; i < 12; i++)                        // (at another moment of the loop each time)
    {
        World w(kit);
        w.imu.kind = Imu::BnoI2c;
        w.imu.yaw0 += 90;
        w.startUp();
        w.aow.guide = false;
        w.tractor.kmh = 8;
        engage(w, true);
        w.aow.setDeg = 3;
        w.run(1500);
        w.bno.noPayload = true;
        w.run(4000 + i);
        w.aow.setDeg = -25;                             // (the outputs at work as it is taken off)
        w.run(150);
        const bool on = w.outputActive();
        engage(w, false);
        worst = std::max(worst, on ? msUntilOff(w, 3000) : 9999);
        w.bno.noPayload = false;
        if (i == 11) reportRules(w);
    }
    must("off-at-once", worst <= 150, "AutoSteer off: the outputs off within 0.15 s", fmt("%llu ms at the worst", (unsigned long long)worst));
}

// Found by the random user (round 5086): with nothing on I2C at the start it was never asked again, and a wheel IMU had no
// tractor IMU to go with it until the next start
SCENARIO(User::FieldFailures, "imu-i2c-later-than-the-module",
         "An IMU on I2C (the BNO085, the LSM6DSK320X) whose plug is out as the module starts, and goes in later: found with no restart, not while autosteer is on",
         { Kit::PumaCytron, Kit::Um982Keya })
{
    for (const Imu kind : { Imu::BnoI2c, Imu::Lsm })
    {
        const char* name = kind == Imu::Lsm ? "the LSM6DSK320X" : "the BNO085";
        const std::string k = kind == Imu::Lsm ? "lsm" : "bno";
        World w(kit);
        w.imu.kind = kind;
        w.imu.yaw0 += 90;                               // (a rotation with no real part is none at 0 deg)
        w.imu.on = false;
        w.startUp();
        w.tractor.rollDeg = 2.0f;
        must(k + "-none", w.aio.logHas("IMU NOT detected"), std::string("Without ") + name + ": the Messages say there is none", w.aio.logLine("IMU"));
        w.aio.resetLoopMax();
        w.run(12000);
        must(k + "-loop", w.aio.loopMaxUs < 20000, "Looking for it holds no loop() pass up for 20 ms", fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
        steerFor(w, 8, 3000);
        w.imu.on = true;
        w.aio.resetLoopMax();
        steerFor(w, 8, 12000);
        must(k + "-not-steering", w.engaged() && w.aio.loopMaxUs < 50000 && w.status()["tm"]["ok"].num() == 0, "Plugged in while it steers: left alone until autosteer is off (setting it up stops the loop)",
             fmt("engaged %d, loop %.1f ms", (int)w.engaged(), w.aio.loopMaxUs / 1000.0));
        engage(w, false);
        w.run(12000);
        const Json st = w.status();
        must(k + "-found", st["tm"]["ok"].num() == 1 && fabsf((float)st["tm"]["roll"].num() - 2.0f) < 0.2f, "Autosteer off: found, and its roll is right",
             fmt("roll %.2f, %s", st["tm"]["roll"].num(), w.aio.logLine("[status] IMU").c_str()));
        reportRules(w);
    }
}

SCENARIO(User::FieldFailures, "imu-back-from-another-zero",
         "One antenna, driving straight: the IMU loses its power for 4 s (and for 1 s), and its heading comes back 120 deg round: the program is never told the tractor turned",
         { Kit::F9pIbt2, Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    driveWheels(w, 20, 15000);                         // it learns which way the IMU turns, and its zero
    driveWheels(w, 0, 8000);
    for (int mode = 0; mode < 2; mode++)               // the standard sentences ($INHPR), then the classic one ($PANDA, tenths of a degree)
    {
        if (mode) { w.http("POST", "/api/settings", "outputMode=1"); w.run(2000); }
        auto sent = [&] { const float h = mode ? sentHeading(w, "$PANDA,", 12) / 10.0f : sentHeading(w, "$INHPR,", 2); return h < 0 || h > 6000 ? -1 : h; };
        w.aow.nmea.clear();
        w.run(300);
        const float before = sent();
        must(fmt("before-%d", mode), before >= 0, "Its heading goes out before");
        for (int gap : { 4000, 1000 })
        {
            w.imu.on = false;
            w.run(gap);
            w.imu.yaw0 += 120;
            w.imu.on = true;
            float worst = 0;
            for (int i = 0; i < 100; i++)
            {
                w.aow.nmea.clear();
                w.run(100);
                const float h = sent();
                if (h >= 0) worst = fmaxf(worst, fabsf(remainderf(h - before, 360.0f)));
            }
            must(fmt("no-turn-%d-%d", mode, gap), worst < 10, fmt("%s, silent %d ms: no turn told", mode ? "$PANDA" : "$INHPR", gap), fmt("%.1f deg at most", worst));
            must(fmt("again-%d-%d", mode, gap), sent() >= 0, "Its heading goes out again within 10 s of straight driving");
        }
    }
    // The direction its heading turns set on the page, the tractor standing: nothing to align it to until it drives
    w.http("POST", "/api/settings", fmt("tm171YawSign=%d", (int)w.status()["tm"]["sign"].num()));
    driveWheels(w, 0, 10000);
    w.tractor.kmh = 0;
    w.run(2000);
    w.aow.nmea.clear();
    w.run(300);
    const float stood = sentHeading(w, "$PANDA,", 12) / 10.0f;
    w.imu.on = false;
    w.run(4000);
    w.imu.on = true;
    float worst = 0;
    for (int i = 0; i < 50; i++)
    {
        w.aow.nmea.clear();
        w.run(100);
        const float h = sentHeading(w, "$PANDA,", 12);
        if (h >= 0 && h < 3600) worst = fmaxf(worst, fabsf(remainderf(h / 10.0f - stood, 360.0f)));
    }
    must("standing", stood >= 0 && stood < 360 && worst < 10, "Direction set, standing, silent 4 s: no turn told ($PANDA)", fmt("%.1f deg before, %.1f deg off at most", stood, worst));
    w.tractor.kmh = 8;
    driveWheels(w, 0, 10000);
    w.aow.nmea.clear();
    w.run(300);
    const float drives = sentHeading(w, "$PANDA,", 12) / 10.0f;
    must("standing-again", drives < 360 && fabsf(remainderf(drives - w.tractor.headingDeg, 360.0f)) < 10, "It goes out again once the tractor has driven", fmt("%.1f deg, the tractor %.1f", drives, w.tractor.headingDeg));
    reportRules(w);
}

// Both found by CodeRabbit
SCENARIO(User::FieldFailures, "imu-restarts-unseen",
         "The IMU restarts with its heading from another zero before the tractor has ever driven, and while a slow browser holds the loop up: the program is never told the tractor turned",
         { Kit::F9pIbt2, Kit::F9pDanfoss })
{
    {
        World w(kit);                                  // the direction its heading turns set on the page: it goes out unaligned
        w.startUp();
        w.http("POST", "/api/settings", "outputMode=1&tm171YawSign=1");
        w.run(3000);
        const float before = sentHeading(w, "$PANDA,", 12);
        w.imu.on = false;
        w.run(4000);
        w.imu.yaw0 += 120;
        w.imu.on = true;
        float worst = 0;
        for (int i = 0; i < 50; i++)
        {
            w.aow.nmea.clear();
            w.run(100);
            const float h = sentHeading(w, "$PANDA,", 12);
            if (h >= 0 && h < 3600) worst = fmaxf(worst, fabsf(remainderf((h - before) / 10.0f, 360.0f)));
        }
        must("never-aligned", before >= 0 && before < 3600 && worst < 10, "Standing since the start, silent 4 s: no turn told ($PANDA)", fmt("%.1f deg before, %.1f deg off at most", before / 10, worst));
        w.tractor.kmh = 8;
        driveWheels(w, 0, 15000);
        w.aow.nmea.clear();
        w.run(300);
        const float drives = sentHeading(w, "$PANDA,", 12) / 10.0f;
        must("aligned-driving", drives >= 0 && drives < 360 && fabsf(remainderf(drives - w.tractor.headingDeg, 360.0f)) < 10, "It goes out again once the tractor drives", fmt("%.1f deg, the tractor %.1f", drives, w.tractor.headingDeg));
        reportRules(w);
    }
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    driveWheels(w, 20, 15000);
    driveWheels(w, 0, 8000);
    w.aow.nmea.clear();
    w.run(300);
    const float before = sentHeading(w, "$INHPR,", 2);
    w.aio.dev.conns.push_back(std::make_unique<fake::TcpConn>());
    fake::TcpConn* c = w.aio.dev.conns.back().get();
    c->pcReads = false;
    c->window = 0;
    const std::string get = "GET /api/status HTTP/1.1\r\nHost: 192.168.5.126\r\n\r\n";
    c->toModule.insert(c->toModule.end(), get.begin(), get.end());
    w.aio.dev.listenQueue.push_back(c);
    const uint64_t t0 = w.now();
    w.watchers.push_back([&, t0, c] {
        const uint64_t t = w.now() - t0;
        if (t > 200 && t < 900) w.imu.on = false;      // its power out for 0.7 s
        else if (t >= 900 && !w.imu.on) { w.imu.on = true; w.imu.yaw0 += 120; }
        if (t > 1300) { c->window = 8192; c->pcReads = true; }      // the browser reads on
    });
    w.aio.resetLoopMax();
    float worst = 0;
    int heard = 0;
    for (int i = 0; i < 90; i++)                       // (from the first sentence on: a turn told for a moment counts)
    {
        w.aow.nmea.clear();
        w.run(100);
        const float h = sentHeading(w, "$INHPR,", 2);
        if (h < 0) continue;
        heard++;
        worst = fmaxf(worst, fabsf(remainderf(h - before, 360.0f)));
    }
    w.watchers.clear();
    must("held", w.aio.loopMaxUs > 1000000 && before >= 0, "The browser holds a loop() pass up over the restart", fmt("%.1f s", w.aio.loopMaxUs / 1e6));
    must("held-no-turn", worst < 10 && heard > 40, "Back with its heading 120 deg round: no turn told ($INHPR)", fmt("%.1f deg at most, %d headings", worst, heard));
    // (Fable) held for longer than an IMU's zero is trusted for, and the IMU never stopped
    driveWheels(w, 0, 10000);
    const size_t mark = w.aio.logMark();
    for (int i = 0; i < 3; i++)
    {
        w.aio.dev.conns.push_back(std::make_unique<fake::TcpConn>());
        fake::TcpConn* gone = w.aio.dev.conns.back().get();
        gone->pcReads = false;
        gone->window = 0;
        gone->toModule.insert(gone->toModule.end(), get.begin(), get.end());
        w.aio.dev.listenQueue.push_back(gone);
        w.aio.resetLoopMax();
        w.run(4000);
        gone->browserClosed = true;
        w.run(500);
    }
    must("held-imu-alive", w.aio.loopMaxUs > 2900000 && !w.aio.logHas("aligned again", mark), "Held for 3 s by a browser that is gone, the IMU sending on: its alignment stays",
         fmt("%.2f s, %s", w.aio.loopMaxUs / 1e6, w.aio.logLine("aligned again", mark).c_str()));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "gnss-impossible-motion",
         "The receiver's position jumps half round the earth for a moment, crosses 180 deg of longitude, and its VTG has numbers no tractor drives",
         { Kit::F9pIbt2, Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 3000);
    w.rx.vtg = "-";                                    // the speed from the positions
    w.run(2500);
    must("from-positions", fabsf((float)w.status()["gnss"]["kmh"].num() - 8) < 1, "No VTG: the speed from the positions", fmt("%.1f km/h", w.status()["gnss"]["kmh"].num()));
    float most = 0;
    auto watch = [&](int ms) { for (int i = 0; i < ms / 50; i++) { w.run(50); most = fmaxf(most, (float)w.status()["gnss"]["kmh"].num()); } };
    w.rx.latAdd = -39.5; w.rx.lonAdd = 150;
    watch(300);
    w.rx.latAdd = w.rx.lonAdd = 0;
    watch(3000);
    must("jump-no-speed", most < 20, "A jump of the position is no speed", fmt("%.0f km/h", most));
    most = 0;
    w.rx.lonAdd = -180.0 - (-8.0) - w.tractor.x / (111320.0 * cos(39.5 * M_PI / 180.0)) + 0.00001;   // just before it, then over it
    w.run(3500);
    w.tractor.headingDeg = 270;
    watch(4000);
    must("date-line", most < 20 && fabsf((float)w.status()["gnss"]["kmh"].num() - 8) < 1.5f, "Over 180 deg of longitude the speed stays right", fmt("%.0f at most, %.1f km/h now", most, w.status()["gnss"]["kmh"].num()));
    w.rx.lonAdd = 0;
    for (const char* v : { ",99999999999,T,,M,4.3,N,8.0,K,D", ",12.0,T,,M,99999999999,N,,K,D", ",,T,,M,-99999999,N,,K,D", ",nan,T,,M,nan,N,nan,K,D", ",1e38,T,,M,1e38,N,1e38,K,D" })
    {
        const uint32_t was = w.aow.nmeaGga;
        w.rx.vtg = v;
        w.run(1000);
        must(fmt("goes-on-%s", v), w.aow.nmeaGga - was >= 8, "The positions go on while it comes", fmt("%u GGA in 1 s", w.aow.nmeaGga - was));
    }
    w.rx.vtg = "";
    const uint32_t gga = w.aow.nmeaGga;
    w.run(2000);
    must("goes-on", w.aow.nmeaGga - gga >= 18, "After VTGs with such numbers: the positions go on", fmt("%u GGA in 2 s", w.aow.nmeaGga - gga));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "lsm6dsk320x-lost-steering",
         "The LSM6DSK320X board loses its contact while autosteer steers: it is not started again while steering (that would hold the loop)",
         { Kit::PumaCytron })
{
    World w(kit);
    w.imu.kind = Imu::Lsm;
    w.startUp();
    steerFor(w, 8, 3000);
    const size_t mark = w.aio.logMark();
    w.imu.on = false;
    w.run(6000);
    must("no-restart-steering", !w.aio.logHas("started again", mark), "No restart try while autosteer is on", logSince(w, mark, 300));
    must("steering-on", w.engaged(), "AutoSteer goes on (the program decides what it does without roll)");
    reportRules(w);
}
