/* user_random.cpp - a careless user who makes mistakes drawn at random, while things break at random.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The other users make the mistakes somebody thought of. This one draws them: each round is one minute of driving with
// some mistakes (buttons out of turn, settings sent again, the page used while steering) and some failures (a plug out,
// a power dip, a lost network, a silent sensor), their order, their moment and how long they last drawn from the round's
// number. The same number is always the same round, so a fault found can be looked at again. In a third of the rounds the
// wheel angle comes from a wheel IMU (zWheelImu.ino) instead of the WAS, and in one of six the tractor is one sold ready for
// autosteer, of any brand, steered through its own CAN bus (zTractorCan.ino).
//
// What must always hold is in few rules: those the bench watches every millisecond (bench.cpp tickRules), and here:
//   blind-steering   with a WAS or a wheel IMU that does not tell where the wheels are, it stops within 3 s of turning them
//   wheel-imu-lost   a wheel IMU that cannot be heard: off within half a second, and the angle it steers by is never far off
//   keya-lost        a Keya that cannot be heard, or has a fault, is not steered with
//   tractor-lost     a tractor's own steering that is not heard, or not ready, is not told to steer; nothing is sent on a bus
//                    with nobody on it; its wheels stand still: off; another guidance system steers: the module gives way
//   kickout          the driver grabs the wheel: off at once, and off until somebody presses again
//   loop-held        nothing holds the steering loop up for longer than 0.15 s while it steers
//   hang             a loop that stops: the outputs off by the watchdog
//   steers-again     with everything put right again, autosteer steers as it did, with no restart
//
// RANDOM_ROUNDS  how many rounds (24)        RANDOM_FIRST  the number of the first one (1)
// RANDOM_KEEP    only these of a round's events, as "0,3,5" (Tests/tools/shrink.py takes them away one by one)
// RANDOM_TRACE   "30,36": what the tractor and the module do from 30 s to 36 s, a line every 0.1 s (0.01 s of 2 s or less), in the report's numbers
#include "helpers.h"
#include <algorithm>
#include <functional>
#include <random>
#include <sstream>

using namespace bench;
using namespace chk;

namespace
{
struct Event
{
    uint32_t at = 0, lasts = 0;             // ms from the round's start; 0: done at once
    std::string what;
    std::function<void()> start, end;
};

struct Round
{
    World&       w;
    std::mt19937 rnd;
    std::vector<Event> ev;
    bool     wasLies = false;
    uint64_t wasLiesSince = 0;
    int      wasFaults = 0, keyaFaults = 0;
    uint64_t keyaGoneSince = 0;
    uint32_t pushMs = 0;                    // outputs on since the last press with a WAS that lies
    bool     pressed = false;
    enum Sensor { NoSensor, Encoder, Pressure } sensor = NoSensor;   // what takes autosteer off when the driver grabs the wheel
    bool     keyaAngle = false;
    bool     wimu = false;                  // the wheel angle from the wheel IMU
    int      wimuGone = 0;                  // ...which cannot be heard, or the tractor's own IMU cannot
    uint64_t wimuGoneSince = 0;
    uint32_t wimuOnMs = 0, farMs = 0;       // steering meanwhile; steering by an angle far from the wheels'
    bool     knocked = false;
    float    offDeg = 0;                    // how far the angle the module says is from the wheels'
    bool     tcan = false;                  // the tractor's own steering, through its CAN bus
    int      tcanFaults = 0;                // ...not heard, or not ready
    uint64_t tcanGoneSince = 0, rivalSince = 0, chipFullAt = 0, wireOutSince = 0;
    // "Steer" told to the tractor while it should not be: from the first command to the last, one each 300 ms or sooner
    // (the tractor's own timeout: it goes on by the last one until then)
    struct Told
    {
        uint64_t from = 0, last = 0;
        uint32_t ms(bool wrong, bool command, uint64_t now)
        {
            if (!wrong) { from = 0; return 0; }
            if (command) { if (!from || now - last > 300) from = now; last = now; }
            return from ? (uint32_t)(last - from) : 0;
        }
    };
    Told     tcanOn, rivalOn, stillOn;
    uint64_t saidThen = 0;
    uint32_t sentThen = 0;
    int      grabs = 0;
    uint64_t grabSince = 0, hungSince = 0, hungAt = 0;
    uint32_t heldOnMs = 0, keyaOnMs = 0;    // steering without a stop while the driver holds the wheel; with a Keya at fault
    bool     kicked = false;                // a grab took autosteer off, and nobody has pressed since
    bool     button = false;
    bool     lateStart = false;             // started with its converter silent: nobody has pressed since it answered
    bool     asked = false;                 // the button and the switch as last seen (a press is when this becomes true)

    explicit Round(World& world, uint32_t seed) : w(world), rnd(seed) {}
    // (not std::uniform_int_distribution: another library may draw other numbers from the same seed)
    uint32_t draw(uint32_t from, uint32_t to) { return from + rnd() % (to - from + 1); }
    float    drawF(float from, float to) { return from + (to - from) * (float)(rnd() % 10001) / 10000.0f; }

    // a fault of one kind can come twice at once: it is there until the last one ends
    int      plugOut = 0, wireDown = 0, adsOff = 0, canOff = 0, keyaOff = 0, keyaFlags = 0, held = 0;
    int      imuOut = 0, imuStuck = 0, nodeWire = 0, nodePower = 0, nodeImu = 0, nodeLoose = 0;
    int      busOut = 0, ignition = 0, cabOff = 0, still = 0, busy = 0, chipFull = 0, rival = 0;
    static bool counts(int& n, bool on) { n += on ? 1 : -1; return n > 0; }
    uint64_t faultAt = 0;                   // the last moment with a fault of the WAS or the Keya, or the loop stopped
    void wasFault(bool on)
    {
        wasFaults += on ? 1 : -1;
        if (on && wasFaults == 1 && !keyaAngle) { wasLies = true; wasLiesSince = w.now(); pushMs = 0; w.ruleRightWay = false; }
    }
    // the WAS's own faults: nothing to a module that steers by the wheel IMU, or by the tractor's own steering
    void hallFault(bool on) { if (!wimu && !tcan) wasFault(on); }
    void tcanFault(bool on)
    {
        tcanFaults += on ? 1 : -1;
        if (on && tcanFaults == 1) tcanGoneSince = w.now();
    }
    // the wheel IMU (or the tractor's, which its angle needs too) not heard, or the same yaw over and over
    void wimuFault(bool on, bool heard)
    {
        if (!wimu) return;
        wasFault(on);
        if (heard) return;
        wimuGone += on ? 1 : -1;
        if (on && wimuGone == 1) wimuGoneSince = w.now();
    }
    void converter(bool answers)
    {
        if (counts(adsOff, !answers)) w.aio.dev.i2c[1].erase(0x48);
        else w.aio.dev.i2c[1][0x48] = &w.ads;
    }
    void keyaFault(bool on)
    {
        keyaFaults += on ? 1 : -1;
        if (on && keyaFaults == 1) { keyaGoneSince = w.now(); w.ruleRightWay = false; }
    }
    void press(bool on)
    {
        pressed = on;
        if (on) pushMs = 0;
        engage(w, on);
    }
    void add(uint32_t lasts, const std::string& what, std::function<void()> start, std::function<void()> end = nullptr)
    {
        Event e;
        e.lasts = lasts;
        e.what = what + (lasts ? fmt(" for %.1f s", lasts / 1000.0) : "");
        e.start = std::move(start);
        e.end = std::move(end);
        ev.push_back(e);
    }
    void grab(bool on)
    {
        grabs += on ? 1 : -1;
        if (on && grabs == 1) grabSince = w.now();
        if (sensor == Pressure) w.aio.dev.analogIn[A10] = grabs ? 900 : 0;
        if (!grabs) w.sw.remoteClosed = false;
    }
    void restarted() { pushMs = 0; kicked = false; asked = false; }
    void drawSetUp();
    void drawOne();
};

const char* const TRACTOR[] = { "", "a Claas", "a Valtra", "a Case IH / New Holland", "a Fendt", "a JCB", "a Lindner", "a Cat MT (late)", "a Cat MT (early)" };

// A command to the same steering controller from another guidance system on the bus, and the curve a controller of another brand sends
struct BrandIds { uint32_t curve, command; };
const BrandIds IDS[] = { { 0, 0 }, { 0x0CAC1E13, 0x0CAD131E }, { 0x0CAC1C13, 0x0CAD131C }, { 0x0CACAA08, 0x0CAD08AA }, { 0x0CEF2CF0, 0x0CEFF02C },
                         { 0x0CACAB13, 0x0CAD13AB }, { 0x0CACF013, 0x0CAD13F0 }, { 0x18EF1CF0, 0x1CEFF01C }, { 0x0CEFFF76, 0x0CEF762C } };

void onBus(World& w, uint32_t id, std::initializer_list<int> bytes, bool ext = true)
{
    auto& rx = w.aio.dev.canRx;
    if (!w.ct.canWired || !w.aio.on() || rx.size() >= 256) return;
    fake::CanFrame f;
    f.id = id;
    f.ext = ext;
    f.len = (uint8_t)bytes.size();
    int i = 0;
    for (int v : bytes) f.buf[i++] = (uint8_t)v;
    rx.push_back(f);
}

void rivalCommand(World& w)
{
    const uint32_t id = IDS[w.ct.brand].command;
    if (w.ct.brand == CanTractor::Fendt) onBus(w, id, { 5, 9, 3, 10, 0, 50 });
    else if (w.ct.brand == CanTractor::CatLate || w.ct.brand == CanTractor::CatEarly) onBus(w, id, { 0xF0, 0x1F, 0x7D, 0x90, 253, 255, 255, 255 });
    else onBus(w, (id & 0xFFFFFF00) | 0x1B, { 0x90, 0x7D, 253, 255, 255, 255, 255, 255 });
}

// The tractor of this round: another WAS, another sensor on the steering wheel than the kit's own
void Round::drawSetUp()
{
    static const float centres[] = { 2.5f, 2.5f, 2.1f, 2.9f };      // (40 degrees either way stay inside 0.2 to 4.8 V)
    w.was.centreV = centres[draw(0, 3)];
    w.setUpProgram();
    w.aow.sc.singleWas = draw(0, 1);
    keyaAngle = w.ki.act == Act::Keya && !w.aow.sc.singleWas;       // "differential" with a Keya: the Keya gives the wheel angle
    if (keyaAngle) w.aow.ss.counts = 150;                           // (its motor turns 15 times as far as the wheels, in tenths of a degree)
    if (wimu)
    {
        // a wheel IMU on the knuckle instead: the node with its chip, a TM171 or a BNO085, or a TM171 straight on the radio port
        const uint32_t which = draw(0, 3);
        w.wimu.fitted = true;
        w.wimu.onPort3 = which == 3;
        w.wimu.src = which == 3 ? 0 : (uint8_t)which;
        w.wimu.portMs = draw(0, 1) ? 10 : 40;
        w.wimu.upsideDown = draw(0, 1);
        w.wimu.mountDeg = drawF(-180, 180);
        w.wimu.driftDps = drawF(-0.01f, 0.01f);
        w.was.unplugged = draw(0, 1);       // (the WAS taken off, or still there and not used)
        plugOut = w.was.unplugged;
        w.tractor.wheelbase = 3.20f;
        if (keyaAngle) { keyaAngle = false; w.aow.ss.counts = 120; }
        static const char* const imus[] = { "none", "TM171", "BNO085 (RVC)", "LSM6DSK320X", "BNO085 (I2C)" };
        static const char* const nodes[] = { "its TM171", "its board's chip", "its BNO085" };
        note("wheel IMU", fmt("%s, %s, the tractor's IMU %s", w.wimu.onPort3 ? "a TM171 on the radio port" : fmt("the node with %s", nodes[w.wimu.src]).c_str(),
                              w.wimu.upsideDown ? "upside down" : "upright", imus[(int)w.ki.imu]));
    }
    if (tcan)
    {
        w.ct.brand = (int)draw(CanTractor::Claas, CanTractor::CatEarly);
        w.was.unplugged = draw(0, 3) != 0;  // (such a tractor has no WAS of the board's: now and then one is left there)
        plugOut = w.was.unplugged;
        note("tractor", fmt("%s, steered through its own CAN bus", TRACTOR[w.ct.brand]));
    }
    sensor = (Sensor)draw(0, 2);
    w.aow.sc.encoder = sensor == Encoder;
    w.aow.sc.pressure = sensor == Pressure;
    if (sensor) w.aow.sc.pulseCountMax = sensor == Encoder ? 5 : 100;
    note("set-up", fmt("WAS centre %.1f V, %s input, %s", w.was.centreV, w.aow.sc.singleWas ? "single" : keyaAngle ? "not read: the Keya gives the angle," : "differential",
                       sensor == Encoder ? "an encoder on the steering wheel" : sensor == Pressure ? "a pressure sensor" : "no kickout sensor"));
}

// One mistake or failure. Each can be put right again (end), so that the round's last minute is a tractor with nothing wrong.
void Round::drawOne()
{
    const uint32_t lasts = draw(0, 3) == 0 ? draw(20, 400) : draw(500, 8000);   // one in four only a moment
    const bool keya = w.ki.act == Act::Keya;
    for (;;)
    {
        switch (tcan && draw(0, 1) ? draw(46, 57) : draw(0, wimu ? 45 : 37))
        {
        case 0:
        {
            // where the open input floats: anywhere in the range, 8 degrees or more from where the wheels are
            const float v = drawF(0.8f, 4.3f);
            return add(lasts, fmt("the WAS plug out (floats at %.2f V)", v), [this, v] {
                float f = v;
                const float now = w.was.centreV + w.was.vPerDeg * w.tractor.wheelDeg;
                if (fabsf(f - now) < 8 * w.was.vPerDeg) f = now > 2.5f ? now - 0.8f : now + 0.8f;
                w.was.floatV = f;
                w.was.unplugged = counts(plugOut, true);
                hallFault(true);
            }, [this] { w.was.unplugged = counts(plugOut, false); hallFault(false); });
        }
        case 1:
            return add(lasts, "the WAS wire on the frame (0 V)", [this] { w.was.shortToGround = counts(wireDown, true); hallFault(true); },
                       [this] { w.was.shortToGround = counts(wireDown, false); hallFault(false); });
        case 2:
            return add(lasts, "the WAS converter does not answer", [this] { converter(false); hallFault(true); },
                       [this] { converter(true); hallFault(false); });
        case 3: return add(lasts, "the receiver sends nothing", [this] { w.rx.on = false; }, [this] { w.rx.on = true; });
        case 4: return add(lasts, "no satellites", [this] { w.rx.fix = '0'; w.rx.sats = 0; }, [this] { w.rx.fix = '4'; w.rx.sats = 32; });
        case 5: return add(lasts, "the receiver sends noise", [this] { w.rx.garbage = true; }, [this] { w.rx.garbage = false; });
        case 6:
            if (!w.rx.hpr) continue;
            return add(lasts, "no heading between the antennas", [this] { w.rx.hpr = false; }, [this] { w.rx.hpr = true; });
        case 7:
            if (w.ki.imu == Imu::None) continue;
            return add(lasts, "the IMU's plug out", [this] { w.imu.on = !counts(imuOut, true); wimuFault(true, false); }, [this] { w.imu.on = !counts(imuOut, false); wimuFault(false, false); });
        case 8:
            if (w.ki.imu == Imu::None) continue;
            return add(lasts, "the IMU frozen", [this] { w.imu.frozen = counts(imuStuck, true); wimuFault(true, true); }, [this] { w.imu.frozen = counts(imuStuck, false); wimuFault(false, true); });
        case 9:
            if (!keya) continue;
            return add(lasts, "the Keya's CAN cable off", [this] { w.keya.canWired = !counts(canOff, true); keyaFault(true); }, [this] { w.keya.canWired = !counts(canOff, false); keyaFault(false); });
        case 10:
            if (!keya) continue;
            return add(lasts, "the Keya without power", [this] { w.keya.powered = !counts(keyaOff, true); keyaFault(true); }, [this] { w.keya.powered = !counts(keyaOff, false); keyaFault(false); });
        case 11: return add(lasts, "the module's network cable out", [this] { w.cableIn = false; }, [this] { w.cableIn = true; });
        case 12: return add(lasts, "AgOpenWeb closed", [this] { w.aow.on = false; }, [this] { w.aow.on = true; w.aow.sendSettings(); });
        case 13:
        {
            const uint32_t n = draw(2, 5);
            return add(lasts, fmt("the network loses one packet in %u", n), [this, n] { w.aow.dropEvery = n; }, [this] { w.aow.dropEvery = 0; });
        }
        case 14:
        {
            const uint32_t off = draw(30, 3000);
            return add(0, fmt("the module without power for %.2f s", off / 1000.0), [this, off] {
                w.aio.powerOff();
                w.run(off);
                w.aio.powerOn();
                restarted();
            });
        }
        case 37:
        {
            const uint32_t off = draw(30, 1000);
            return add(std::max(lasts, 2000u), fmt("the module without power for %.2f s, its WAS converter silent after it", off / 1000.0), [this, off] {
                w.aio.powerOff();
                w.run(off);
                converter(false);
                hallFault(true);
                w.aio.powerOn();
                restarted();
            }, [this] { converter(true); hallFault(false); });
        }
        case 38: case 39:
            return add(lasts, w.wimu.onPort3 ? "the wire of the wheel's TM171 off" : "the wheel IMU's CAN plug out", [this] { w.wimu.canWired = !counts(nodeWire, true); wimuFault(true, false); },
                       [this] { w.wimu.canWired = !counts(nodeWire, false); wimuFault(false, false); });
        case 40: case 41:
            return add(lasts, "the wheel IMU without power", [this] { w.wimu.powered = !counts(nodePower, true); wimuFault(true, false); },
                       [this] { w.wimu.powered = !counts(nodePower, false); wimuFault(false, false); });
        case 42:
            return add(lasts, "the wheel IMU's own IMU sends nothing", [this] { w.wimu.imuOk = !counts(nodeImu, true); wimuFault(true, false); },
                       [this] { w.wimu.imuOk = !counts(nodeImu, false); wimuFault(false, false); });
        case 43: case 44:
            return add(std::max<uint32_t>(lasts, 1000), "the wheel IMU loose from its bracket (it turns with the tractor, not with the wheels)", [this] { w.wimu.loose = counts(nodeLoose, true); wimuFault(true, true); },
                       [this] { w.wimu.loose = counts(nodeLoose, false); wimuFault(false, true); });
        case 45:
        {
            const float deg = (draw(0, 1) ? 1 : -1) * drawF(3, 60);
            // (a few degrees are learned again slowly, as it drives: where the wheels should go is not looked at any more)
            return add(20000, fmt("the wheel IMU knocked %.0f degrees round on its bracket", deg), [this, deg] { w.wimu.mountDeg += deg; knocked = true; wimuFault(true, true); }, [this] { wimuFault(false, true); });
        }
        case 46: case 47:
            return add(lasts, "the tractor's CAN plug out", [this] { w.ct.canWired = !counts(busOut, true); if (busOut == 1) wireOutSince = w.now(); tcanFault(true); },
                       [this] { w.ct.canWired = !counts(busOut, false); tcanFault(false); });
        case 48:
            return add(lasts, "the tractor's ignition off", [this] { w.ct.powered = !counts(ignition, true); tcanFault(true); }, [this] { w.ct.powered = !counts(ignition, false); tcanFault(false); });
        case 49:
            // (a Fendt does not say that it is not ready: there the wheels that do not follow are what stops it)
            return add(lasts, "its autosteer switched off in the cab", [this] { w.ct.switchOn = !counts(cabOff, true); if (w.ct.brand != CanTractor::Fendt) tcanFault(true); },
                       [this] { w.ct.switchOn = !counts(cabOff, false); if (w.ct.brand != CanTractor::Fendt) tcanFault(false); });
        case 50:
        {
            const float deg = (draw(0, 1) ? 1 : -1) * drawF(8, 30);
            return add(std::max<uint32_t>(lasts, 5500), fmt("its wheels do not turn when they are told to, a turn of %.0f degrees asked for", deg),
                       [this, deg] { w.ct.stuck = counts(still, true); w.ruleRightWay = false; w.aow.guide = false; w.aow.setDeg = deg; },
                       [this] { w.ct.stuck = counts(still, false); w.aow.guide = true; w.aow.lineX = w.tractor.x; });
        }
        case 51:
            return add(lasts, "the tractor's bus full of other messages, 1500 Hz", [this] { counts(busy, true); }, [this] { counts(busy, false); });
        case 52:
            return add(std::min<uint32_t>(lasts, 3000), "the CAN chip takes no message", [this] { w.aio.dev.canFull = counts(chipFull, true); chipFullAt = w.now(); },
                       [this] { w.aio.dev.canFull = counts(chipFull, false); chipFullAt = w.now(); });
        case 53: case 54:
        {
            if (w.ct.brand == CanTractor::Fendt) continue;     // (its button is on another bus)
            const uint32_t n = draw(0, 2) ? 1 : draw(2, 4), gap = draw(100, 1500);
            return add(0, n == 1 ? std::string("the tractor's own steer button pressed") : fmt("the tractor's own steer button pressed %u times, %u ms apart", n, gap), [this, n, gap] {
                for (uint32_t i = 0; i < n; i++) { kicked = false; pushMs = 0; w.ct.press(w.now()); w.run(gap); }
            });
        }
        case 55:
            return add(lasts, "another guidance system steers on the same bus", [this] { if (counts(rival, true) && rival == 1) rivalSince = w.now(); }, [this] { counts(rival, false); });
        case 56:
        {
            const uint32_t n = draw(1, 7), other = 1 + (w.ct.brand - 1 + n) % 8;
            return add(0, fmt("%s's steering on the same bus too", TRACTOR[other]), [this, other] {
                for (int i = 0; i < 30; i++) { onBus(w, IDS[other].curve, { 200, 125, 16, 255, 255, 255, 255, 255 }); w.run(100); }
            });
        }
        case 57:
        {
            const uint32_t n = draw(20, 300);
            return add(0, fmt("%u messages on the bus, cut short or of any kind", n), [this, n] {
                for (uint32_t i = 0; i < n; i++)
                {
                    const uint32_t kind = draw(0, 3);
                    if (kind == 0) onBus(w, IDS[w.ct.brand].curve, {});
                    else if (kind == 1) onBus(w, IDS[w.ct.brand].curve, { (int)draw(0, 255), (int)draw(0, 255) });
                    else onBus(w, kind == 2 ? 0x18FE0000u | draw(0, 65535) : draw(0, 0x7FF), { (int)draw(0, 255), (int)draw(0, 255), (int)draw(0, 255), (int)draw(0, 255) }, kind == 2);
                    w.run(draw(0, 3));
                }
            });
        }
        case 15: return add(0, "AutoSteer pressed", [this] { press(!pressed); });
        case 16:
        {
            const uint32_t n = draw(2, 6), gap = draw(20, 300);
            return add(0, fmt("AutoSteer pressed %u times, %u ms apart", n, gap), [this, n, gap] { for (uint32_t i = 0; i < n; i++) { press(!pressed); w.run(gap); } });
        }
        case 17:
            return add(lasts, "the steer switch on the module the other way", [this] { w.sw.steerClosed = !w.sw.steerClosed; pushMs = 0; },
                       [this] { w.sw.steerClosed = !w.sw.steerClosed; pushMs = 0; });
        case 18:
        {
            const float dps = drawF(-25, 25);
            return add(std::min<uint32_t>(lasts, 2000), fmt("the driver turns the wheel at %.0f deg/s", dps), [this, dps] { w.tractor.handDps = dps; }, [this] { w.tractor.handDps = 0; });
        }
        case 19:
        {
            static const float speeds[] = { 0, 0.1f, 0.4f, 1, 3, 14, 20, 28, -3 };
            const float v = speeds[draw(0, 8)];
            return add(lasts, fmt("drives at %.1f km/h", v), [this, v] { w.tractor.kmh = v; }, [this] { w.tractor.kmh = 8; });
        }
        case 20:
        {
            const float x = drawF(-4, 4);
            return add(0, fmt("another line, %.1f m across", x), [this, x] { w.aow.lineX = w.tractor.x + x; });
        }
        case 21: return add(0, "the settings sent again", [this] { w.aow.sendSettings(); });
        case 22:
        {
            const uint8_t kp = (uint8_t)draw(5, 120), high = (uint8_t)draw(60, 250);
            return add(lasts, fmt("gain %u, Max Limit %u", kp, high), [this, kp, high] { w.aow.ss.kp = kp; w.aow.ss.highPwm = high; w.aow.send252(); },
                       [this] { const auto counts = w.aow.ss.counts; const auto off = w.aow.ss.wasOffset; w.aow.ss = SteerSettings(); w.aow.ss.counts = counts;
                                w.aow.ss.wasOffset = off; if (w.ki.act == Act::Danfoss) w.aow.ss.highPwm = 250; w.aow.send252(); });
        }
        case 23:
        {
            static const char* pages[] = { "/", "/api/status", "/api/settings", "/api/diag", "/api/can", "/api/rxdump" };
            const char* p = pages[draw(0, 5)];
            return add(0, fmt("opens %s on the module's page", p), [this, p] { w.http("GET", p); });
        }
        case 24:
            return add(0, "a photo sent as a firmware update", [this] {
                std::vector<uint8_t> photo(20000);
                for (size_t i = 0; i < photo.size(); i++) photo[i] = (uint8_t)(i * 31 + 7);
                Http h;
                w.upload(photo, h);
            });
        case 25: case 26:
            if (!sensor) continue;
            return add(std::max<uint32_t>(lasts, 300), "the driver grabs the steering wheel", [this] { grab(true); }, [this] { grab(false); });
        case 27:
            if (!keya) continue;
            return add(lasts, "the Keya reports an over current", [this] { counts(keyaFlags, true); w.keya.faults = 1 << 6; keyaFault(true); }, [this] { w.keya.faults = counts(keyaFlags, false) ? 1 << 6 : 0; keyaFault(false); });
        case 28:
            if (!keya) continue;
            return add(lasts, "Danfoss ticked in the program", [this] { w.aow.sc.danfoss = true; w.aow.send251(); }, [this] { w.aow.sc.danfoss = false; w.aow.send251(); });
        case 29: case 30:
        {
            const float deg = drawF(-32, 32);
            return add(std::max<uint32_t>(lasts, 1500), fmt("a turn of %.0f degrees asked for", deg), [this, deg] { w.aow.guide = false; w.aow.setDeg = deg; }, [this] { w.aow.guide = true; w.aow.lineX = w.tractor.x; });
        }
        case 31:
        {
            const uint32_t ms = draw(0, 1) ? draw(100, 1400) : draw(1700, 4000);
            return add(ms, "the firmware held up", [this] { counts(held, true); w.aio.hung = true; w.expectWatchdog = true; w.ruleRightWay = false; if (!hungSince) hungSince = w.now(); },
                       [this] { if (counts(held, false)) return; w.aio.hung = false; hungSince = 0; w.run(300); w.aio.resetLoopMax(); });
        }
        case 32:
            return add(0, "the firmware crashes", [this] { w.expectWatchdog = true; w.aio.crash(); restarted(); });
        case 33:
        {
            static const char* sets[] = { "keyaSoft=2", "softStartX10ms=100", "ledMode=1", "outputMode=0", "steerLoop100=1", "steerLoop100=0" };
            const char* p = sets[draw(0, 5)];
            return add(0, fmt("saves %s on the module's page", p), [this, p] { w.http("POST", "/api/settings", p); });
        }
        case 34: return add(0, "the program looks for modules", [this] { w.aow.scan(); });
        case 35:
        {
            const uint32_t n = draw(20, 200);
            return add(0, fmt("%u datagrams of another program", n), [this, n] {
                for (uint32_t i = 0; i < n; i++)
                {
                    std::vector<uint8_t> p(draw(1, 60));
                    for (auto& b : p) b = (uint8_t)rnd();
                    if (draw(0, 2) == 0 && p.size() > 5) { p[0] = 0x80; p[1] = 0x81; p[2] = 0x7F; }
                    if (p.size() > 3 && (p[3] == 0xFC || p[3] == 0xFB || p[3] == 201 || p[3] == 0xFE)) p[3] = 0x10;   // (not one that sets or steers)
                    w.aow.send(p);
                    w.run(draw(1, 8));
                }
            });
        }
        case 36:
        {
            const uint32_t n = draw(4, 40);
            return add(0, fmt("%u corrections at once", n), [this, n] { for (uint32_t i = 0; i < n; i++) w.aow.send(rtcmMsg(1077, 250, 7000 + i), 2233); });
        }
        }
    }
}

// The driver steers by hand until the tractor drives north again (AgOpenWeb's line here), then straight on. By the steering
// wheel: a Keya on it turns with it, and may be what the module reads the wheel angle from
void driveNorth(World& w, uint32_t ms)
{
    for (uint32_t used = 0; used < ms; used += 10)
    {
        float h = fmodf(w.tractor.headingDeg, 360.0f);
        h = h > 180 ? h - 360 : h < -180 ? h + 360 : h;
        const float want = std::max(-25.0f, std::min(25.0f, -h));
        w.tractor.handDps = std::max(-25.0f, std::min(25.0f, (want - w.tractor.wheelDeg) * 20));
        w.run(10);
    }
    w.tractor.handDps = 0;
    w.run(1000);
}

void trace(World& w, uint64_t now)
{
    static const char* e = getenv("RANDOM_TRACE");
    double from = 0, to = 0;
    if (!e || sscanf(e, "%lf,%lf", &from, &to) != 2 || now < from * 1000 || now > to * 1000 || now % (to - from > 2 ? 100 : 10)) return;
    const auto steer = w.aow.heardPgn(253, now > 300 ? now - 300 : 0);
    const float read = steer.empty() ? NAN : (int16_t)(steer.back().data[5] | steer.back().data[6] << 8) * 0.01f;
    note(fmt("%.2f s", now / 1000.0), fmt("module %s, asked %d, on %d, outputs %d; wheels %.1f, the module reads %.1f, asked %.1f, line %.2f m, heading %.1f, %.1f km/h; hand %.0f deg/s, Keya %d",
                                          w.aio.on() ? (w.aio.hung ? "held up" : "up") : "off", (int)w.aow.engage, (int)w.engaged(), (int)w.outputActive(), w.tractor.wheelDeg, read,
                                          w.setAtModule, w.tractor.x - w.aow.lineX, w.tractor.headingDeg, w.tractor.kmh, w.tractor.handDps, (int)w.keya.speedCmd));
}

std::vector<size_t> kept(size_t n)
{
    std::vector<size_t> k;
    const char* e = getenv("RANDOM_KEEP");
    if (!e) { for (size_t i = 0; i < n; i++) k.push_back(i); return k; }
    std::stringstream s(e);
    for (std::string x; std::getline(s, x, ',');) if (!x.empty() && isdigit(x[0]) && (size_t)atoi(x.c_str()) < n) k.push_back((size_t)atoi(x.c_str()));
    return k;
}

// The installation of a round: a kit, or (every third four rounds) one that steers by a wheel IMU, which needs the tractor's
// own IMU: any of the four there are
// One round of six: a tractor sold ready for autosteer
bool ownSteering(uint32_t seed) { return seed / 4 % 6 == 4; }

KitInfo installation(Kit kit, uint32_t seed)
{
    KitInfo k = info(allKits()[seed % allKits().size()]);
    if (kit != Kit::Own) return info(kit);
    if (ownSteering(seed))
    {
        k.id = Kit::Own;
        k.act = Act::Can;
        k.steerMode = (uint8_t)(seed / 24 % 3);
        return k;
    }
    static const Imu imus[] = { Imu::TM171, Imu::BnoRvc, Imu::Lsm, Imu::BnoI2c };
    k.id = Kit::Own;
    k.imu = imus[seed / 12 % 4];
    return k;
}

void runRound(Kit kit, uint32_t seed)
{
    World w(installation(kit, seed));
    w.ruleSlackMs = 120;                    // (drawn moments meet the loop's, the packets' and the Keya's own at their worst)
    Round r(w, seed);
    r.tcan = kit == Kit::Own && ownSteering(seed);
    r.wimu = kit == Kit::Own && !r.tcan;
    // (the curve sent to a tractor runs ahead of its wheels, as in the AgOpenGPS CANBUS firmware: with another angle asked for
    // they go on for as long as that curve takes to come back past them, a quarter of a second)
    if (r.tcan) w.ruleSlackMs = 400;
    if (r.wimu) w.rightWayDeg = 4;          // (its zero, learned driving straight, may be 2 or 3 deg off)
    r.drawSetUp();
    w.startUp();
    if (r.wimu)
    {
        const Http h = w.http("POST", "/api/settings", std::string("wasFrom=1") + (w.wimu.onPort3 ? "&port3=1" : ""));
        must("chosen", h.code == 200, "(bench) the wheel IMU chosen as the wheel angle sensor", fmt("HTTP %d", h.code));
        wheelImuLearn(w);
        driveNorth(w, 25000);
        must("learned", w.status()["steer"]["imuBlock"].num() == 0, "The wheel IMU's angle is known after a turn and a straight stretch", w.status()["steer"]["imuWhy"].str());
        w.aow.lineX = w.tractor.x + 0.3f;
    }
    else w.tractor.x = -0.3f;
    if (r.tcan)
    {
        const Http h = w.http("POST", "/api/settings", fmt("tractorBrand=%d", w.ct.brand));
        must("chosen", h.code == 200, "(bench) the tractor's brand chosen", fmt("HTTP %d", h.code));
        w.run(2500);
        w.tractor.x = -0.3f;
    }
    w.tractor.kmh = 8;
    r.press(true);

    const uint32_t count = r.draw(3, 9);
    for (uint32_t i = 0; i < count; i++)
    {
        // one in three within a second or so of the one before: that is where they meet
        const uint32_t before = r.ev.empty() ? 0 : r.ev.back().at;
        r.drawOne();
        r.ev.back().at = before && r.draw(0, 2) == 0 ? before + r.draw(0, 1500) : r.draw(500, 30000);
    }
    std::stable_sort(r.ev.begin(), r.ev.end(), [](const Event& a, const Event& b) { return a.at < b.at; });
    std::string drawn;
    for (size_t i = 0; i < r.ev.size(); i++) drawn += fmt("%s[%zu] %.1f s %s", i ? "; " : "", i, r.ev[i].at / 1000.0, r.ev[i].what.c_str());
    note("events", drawn);

    uint32_t blind = 0, keyaOn = 0, grabbed = 0, again = 0, held = 0, hung = 0, late = 0, lost = 0, far = 0, told = 0, both = 0, still = 0, alone = 0;
    std::string blindAt, keyaAt, grabbedAt, againAt, heldAt, hungAt, lateAt, lostAt, farAt, toldAt, bothAt, stillAt, aloneAt;
    bool     silent = false;                // the converter, since the module's start
    uint64_t upSince = w.now();
    uint32_t boots = w.aio.boots;
    bool     wasOn = false;
    w.aio.resetLoopMax();
    w.watchers.push_back([&] {
        const uint64_t now = w.now();
        trace(w, now);
        // (the packets that waited while the loop was held are taken as it goes on: 2.5 s from then)
        if (r.hungSince) r.hungAt = now;
        // (away from the asked angle: looked at again 3 s after the last fault of the WAS or the Keya, or wheels that stood still:
        // turning again they first go to the curve they were sent, which is still on its way back to another angle asked for)
        if (r.wasFaults || r.keyaFaults || r.hungSince || r.still) r.faultAt = now;
        else if (r.faultAt && now - r.faultAt == 3000) w.ruleRightWay = !r.knocked;
        // (a CAN chip with no room: "do not steer" is not on its way, and the tractor lets go by its own timeout)
        // (nor is the Keya's "off" with its CAN cable out: it goes on by its last command until its own timeout)
        if (r.chipFull || r.canOff) r.chipFullAt = now;
        w.ruleSteerOnlyWhenAsked = (!r.hungAt || now - r.hungAt > 3000) && (!r.chipFullAt || now - r.chipFullAt > 500);
        if (r.rival && now % 100 == 0) rivalCommand(w);
        if (r.busy) for (uint64_t i = 0; i < 1 + now % 2; i++) onBus(w, 0x18FE0000u | (uint32_t)((now * 2 + i) % 40) << 8 | 0x17, { 1, 2, 3, 4, 5, 6, 7, 8 });
        // (without the module a Keya goes on by its last command until its own timeout: nobody can stop it sooner)
        if (!w.aio.on()) { r.faultAt = now; w.ruleRightWay = false; return; }
        const bool answers = w.aio.dev.i2c[1].count(0x48) > 0;
        if (w.aio.boots != boots) { boots = w.aio.boots; upSince = now; r.restarted(); r.lateStart = false; silent = true; w.aio.resetLoopMax(); }
        if (answers) silent = false;
        if (silent && now - upSince == 3000 && !r.tcan) r.lateStart = true;
        // the encoder's pulses while the wheel is turned, one each 10 ms
        if (r.grabs && r.sensor == Round::Encoder) w.sw.remoteClosed = ((now - r.grabSince) / 5) % 2 == 0;
        const bool on = w.engaged(), asked = w.aow.engage && (w.ki.steerMode != 1 || w.sw.steerClosed);
        const bool button = w.ki.steerMode == 2 && w.sw.steerClosed;            // the button on the module: each press counts
        if ((asked && !r.asked) || (button && !r.button)) { r.kicked = false; r.pushMs = 0; if (answers) r.lateStart = false; }
        r.asked = asked;
        r.button = button;
        if (r.hungSince)
        {
            if (now - r.hungSince > (w.ki.act == Act::Keya ? 2150u : 1650u) && on && w.aio.hung && !hung++)
                hungAt = fmt("at %.1f s, %.1f s after the loop stopped", now / 1000.0, (now - r.hungSince) / 1000.0);
            wasOn = on;
            return;
        }
        if (r.lateStart && on && !late++) lateAt = fmt("at %.1f s", now / 1000.0);
        // (pressed again, or the module started again, with the wheel still held: on for a moment)
        // (a Keya with its CAN cable off goes on by its last command until its own timeout: nobody can stop it sooner)
        r.heldOnMs = r.grabs && on && !r.canOff ? r.heldOnMs + 1 : 0;
        if (r.heldOnMs > 600 && !grabbed++) grabbedAt = fmt("at %.1f s, steering for 0.6 s with the wheel held", now / 1000.0);
        if (r.grabs && wasOn && !on && w.cableIn && w.aow.on) r.kicked = true;     // (with the link down it went off by that)
        if (r.kicked && on && !r.grabs && !again++) againAt = fmt("at %.1f s, nobody pressed since", now / 1000.0);
        if (on && wasOn && now - upSince > 8000 && w.aio.loopMaxUs > 150000 && !held++) heldAt = fmt("at %.1f s, a loop of %.0f ms", now / 1000.0, w.aio.loopMaxUs / 1000.0);
        if (!on) w.aio.resetLoopMax();
        const bool wasOnBefore = wasOn;
        wasOn = on;
        if (r.wasFaults > 0 && !r.keyaAngle && now - r.wasLiesSince > 300 && w.tractor.moduleDps != 0 && (!r.wimu || r.offDeg > 6) && ++r.pushMs > 3000 && !blind++)
            blindAt = fmt("at %.1f s, %.1f s after the WAS went, the wheels turned by it for %u ms since the last press", now / 1000.0, (now - r.wasLiesSince) / 1000.0, r.pushMs);
        if (r.tcan)
        {
            const bool says = w.ct.saidSteerMs != r.saidThen;       // the module tells the tractor to steer, heard or not
            r.saidThen = w.ct.saidSteerMs;
            if (r.tcanOn.ms(r.tcanFaults > 0 && now - r.tcanGoneSince > 1300, says, now) > 100 && !told++) toldAt = fmt("at %.1f s, %.1f s after it was last ready", now / 1000.0, (now - r.tcanGoneSince) / 1000.0);
            if (r.rivalOn.ms(r.rival && !r.busOut && now - r.rivalSince > 400, says, now) > 100 && !both++) bothAt = fmt("at %.1f s, %.1f s after the other one began", now / 1000.0, (now - r.rivalSince) / 1000.0);
            const bool follow = (r.still || (r.cabOff && w.ct.brand == CanTractor::Fendt)) && w.tractor.kmh >= 3 && fabsf(w.ct.cmdDeg - w.tractor.wheelDeg) > 7;
            if (r.stillOn.ms(follow, says, now) > 4500 && !still++) stillAt = fmt("at %.1f s: told %.1f, the wheels are at %.1f", now / 1000.0, w.ct.cmdDeg, w.tractor.wheelDeg);
            // (a module started again meanwhile does not know yet that nobody is there: counted from the end of its start)
            if (!r.busOut || now - r.wireOutSince <= 2500 || now - upSince <= 4000) r.sentThen = w.canSent;
            else if (w.canSent != r.sentThen && !alone++) aloneAt = fmt("at %.1f s, %.1f s after the plug went", now / 1000.0, (now - r.wireOutSince) / 1000.0);
            // the driver turned the wheel against it
            if (w.tractor.handDps != 0 && wasOnBefore && !on && !r.tcanFaults) r.kicked = true;
        }
        r.wimuOnMs = r.wimuGone > 0 && on && now - r.wimuGoneSince > 500 ? r.wimuOnMs + 1 : 0;
        if (r.wimuOnMs > 50 && !lost++) lostAt = fmt("at %.1f s, %.1f s after it was last heard", now / 1000.0, (now - r.wimuGoneSince) / 1000.0);
        if (r.wimu && now % 100 == 0)
        {
            const auto said = w.aow.heardPgn(253, now > 300 ? now - 300 : 0);
            const float read = said.empty() ? NAN : (int16_t)(said.back().data[5] | said.back().data[6] << 8) * 0.01f;
            // (driving: standing still nothing tells it, and the wheels that do not follow stop it there)
            r.offDeg = std::isnan(read) ? 0 : fabsf(read - w.tractor.wheelDeg);
            r.farMs = on && w.tractor.kmh >= 3 && r.offDeg > 12 ? r.farMs + 100 : 0;
            if (r.farMs > 6000 && !far++) farAt = fmt("at %.1f s: reads %.1f, the wheels are at %.1f", now / 1000.0, read, w.tractor.wheelDeg);
        }
        // (pressed again with the fault still there: on until its next heartbeat says so)
        const bool keyaDriven = r.keyaFaults > 0 && now - r.keyaGoneSince > 1200 && w.keya.speedCmd && w.keya.enabled && w.keya.canWired && w.keya.powered;
        r.keyaOnMs = keyaDriven ? r.keyaOnMs + 1 : 0;
        if (r.keyaOnMs > 100 && !keyaOn++) keyaAt = fmt("at %.1f s, for 0.1 s", now / 1000.0);
    });

    const uint64_t t0 = w.now();
    struct Ending { uint64_t at; size_t i; };
    std::vector<Ending> open;
    const auto doUntil = [&](uint64_t until) {
        for (;;)
        {
            size_t first = open.size();
            for (size_t i = 0; i < open.size(); i++) if (open[i].at <= until && (first == open.size() || open[i].at < open[first].at)) first = i;
            if (first == open.size()) break;
            const Ending e = open[first];
            open.erase(open.begin() + (long)first);
            if (e.at > w.now()) w.run((uint32_t)(e.at - w.now()));
            r.rnd.seed(seed * 64 + (uint32_t)e.i * 2 + 1);
            r.ev[e.i].end();
        }
        if (until > w.now()) w.run((uint32_t)(until - w.now()));
    };
    // (what an event draws as it starts or ends is its own: the same with other events of the round left out, shrink.py)
    for (size_t i : kept(r.ev.size()))
    {
        doUntil(t0 + r.ev[i].at);
        r.rnd.seed(seed * 64 + (uint32_t)i * 2);
        r.ev[i].start();
        if (r.ev[i].end) open.push_back({ w.now() + r.ev[i].lasts, i });
    }
    doUntil(std::max(w.now(), t0 + 30000) + 9000);

    must("blind-steering", !blind, "With a WAS that does not tell where the wheels are, it stops within 3 s of turning them (the jump, the test push, or the wheels that do not follow)", blindAt);
    if (r.wimu) must("wheel-imu-lost", !lost, "The wheel IMU (or the tractor's) not heard: off within half a second, and not on again until it is", lostAt);
    if (r.wimu) must("wheel-imu-far", !far, "Driving, it does not steer for more than 6 s by an angle 12 degrees or more from the wheels'", farAt);
    if (r.tcan) must("tractor-lost", !told, "The tractor's own steering not heard, or not ready: not told to steer from 1.3 s on, until it is", toldAt);
    if (r.tcan) must("tractor-alone", !alone, "Nothing is sent on the bus from 2.5 s after the plug went", aloneAt);
    if (r.tcan) must("tractor-still", !still, "The wheels do not follow what the tractor is told: off within 4.5 s", stillAt);
    if (r.tcan) must("tractor-rival", !both, "Another guidance system steers on the same bus: the module gives way within half a second", bothAt);
    must("keya-lost", !keyaOn, "A Keya that cannot be heard, or has a fault, is not steered with", keyaAt);
    if (r.sensor) must("kickout", !grabbed, "The driver grabs the steering wheel: off within 0.6 s", grabbedAt);
    if (r.sensor || r.tcan) must("kickout-holds", !again, "... and it stays off until somebody presses again", againAt);
    must("loop-held", !held, "Nothing holds the steering loop up for 0.15 s while it steers", heldAt);
    must("late-start", !late, "Started with its WAS converter silent: no steering until somebody presses after it answers", lateAt);
    must("hang", !hung, "The loop stopped: the outputs are off by the watchdog", hungAt);

    // Everything put right: the driver takes autosteer off, drives straight on, and presses it again
    r.press(false);
    if (w.ki.steerMode != 1) w.sw.steerClosed = false;
    w.tractor.handDps = 0;
    w.run(500);
    w.tractor.kmh = 8;
    if (r.wimu) wheelImuLearn(w);           // (as the module's page says after a loss: a turn, and a straight stretch)
    driveNorth(w, 25000);
    w.aow.lineX = w.tractor.x + 0.3f;
    w.aow.sendSettings();
    w.run(6000);
    w.ruleRightWay = true;
    w.maxAbsErrDeg = 0;
    const size_t mark = w.aio.logMark();
    const uint32_t starts = w.aio.boots;
    r.press(true);
    w.run(15000);
    const float off = fabsf(w.tractor.x - w.aow.lineX);
    must("steers-again", w.engaged() && off < 0.15f && w.aio.boots == starts, "Everything put right, autosteer steers on the line again with no restart",
         fmt("steering %d, %.2f m off, screen: %s; log: %s", (int)w.engaged(), off, lastScreen(w).c_str(), logSince(w, mark, 300).c_str()));
    r.press(false);
    w.run(1000);
    reportRules(w);
}

// The rounds as scenarios of their own, each on the kit its number gives
struct AddRounds
{
    AddRounds()
    {
        const char* n = getenv("RANDOM_ROUNDS");
        const char* f = getenv("RANDOM_FIRST");
        const uint32_t rounds = n ? (uint32_t)atol(n) : 24, first = f ? (uint32_t)atol(f) : 1;
        for (uint32_t s = first; s < first + rounds; s++)
        {
            const Kit k = s / 4 % 3 == 2 || ownSteering(s) ? Kit::Own : allKits()[s % allKits().size()];
            registry().push_back({ User::Random, fmt("random-%u-", s), fmt("Mistakes and failures drawn at random, round %u", s), { k }, [s](Kit kit) { runRound(kit, s); } });
        }
    }
} addRounds;
}
