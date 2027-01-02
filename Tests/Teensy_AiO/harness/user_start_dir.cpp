/* user_start_dir.cpp - the start direction test (zStartDir.ino, IMU tab > "Start direction test"): forward or reverse at a
   start from standstill, from the IMU's accelerometer (the TM171's raw data output, the LSM6DSK320X's output registers).
   It only measures; these scenarios hold it to never giving a wrong answer, to the TM171's settings (raw output for the
   session only, never in its flash, never written with autosteer on) and to saying why when it can't measure.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"
using namespace bench;
using namespace chk;

namespace
{
// A start from standstill: 6 s standing, the speed brought up to kmh over rampMs (+ forward, - reverse), driven on until
// 8 m from where it started (the two antennas' truth needs 1.5 m), then stopped
struct Start { const char* name; float kmh, rampMs, slopeDeg; };
const Start STARTS[] = {
    { "forward, soft",                3.0f, 4000, 0 },      // 0.21 m/s2
    { "forward, brisk",               7.0f, 1500, 0 },      // 1.3 m/s2
    { "reverse, soft",               -3.0f, 4000, 0 },
    { "reverse, brisk",              -6.0f, 1500, 0 },
    { "forward, up a 6 deg slope",    4.0f, 2500, 6 },
    { "reverse, down a 6 deg slope", -4.0f, 2500, 6 },      // backing down the slope it came up
};
const int N_STARTS = (int)(sizeof(STARTS) / sizeof(STARTS[0]));

void drive(World& w, const Start& s)
{
    w.tractor.pitchDeg = s.slopeDeg;
    w.tractor.kmh = 0;
    w.run(6000);
    const float x0 = w.tractor.x, y0 = w.tractor.y;
    for (uint32_t t = 20; t <= (uint32_t)s.rampMs; t += 20) { w.tractor.kmh = s.kmh * t / s.rampMs; w.run(20); }
    w.tractor.kmh = s.kmh;
    for (int k = 0; k < 600 && hypotf(w.tractor.x - x0, w.tractor.y - y0) < 8.0f; k++) w.run(50);
    for (int t = 100; t >= 0; t -= 5) { w.tractor.kmh = s.kmh * t / 100; w.run(20); }     // stops over 2 s
    w.run(3000);
}

Json sdir(World& w) { return w.status()["tm"]["sdir"]; }

// a JSON value in one line, for a check's detail
std::string show(const Json& j)
{
    switch (j.type)
    {
    case Json::Null: return "null";
    case Json::Bool: return j.b ? "true" : "false";
    case Json::Number: return fmt("%g", j.n);
    case Json::String: return "\"" + j.s + "\"";
    case Json::Array:
    {
        std::string r = "[";
        for (size_t i = 0; i < j.a.size(); i++) r += (i ? "," : "") + show(j.a[i]);
        return r + "]";
    }
    default:
    {
        std::string r = "{";
        bool first = true;
        for (const auto& kv : j.o) { r += (first ? "" : ",") + kv.first + ":" + show(kv.second); first = false; }
        return r + "}";
    }
    }
}

std::string counts(const Json& d)
{
    return fmt("n %g: along %g, against %g, can't tell %g; same way %g, other way round %g, truth not known %g; false starts %g (state %s)",
               d["n"].num(), d["fwd"].num(), d["rev"].num(), d["unk"].num(), d["same"].num(), d["opp"].num(), d["noTruth"].num(),
               d["false"].num(), d["st"].str().c_str());
}

bool rawOn(const World& w) { return (w.imu.setRam[0] >> 6) & 1; }
bool rawInFlash(const World& w) { return (w.imu.setFlash[0] >> 6) & 1; }

// Switches the test on from the page, waits for the samples
Http switchOn(World& w, bool on = true)
{
    const Http h = w.http("POST", "/api/imu", on ? "act=startdir&on=1" : "act=startdir&on=0");
    w.run(8000);
    return h;
}

// Every start driven, then the answers: none wrong, every one counted
void allStarts(World& w, bool truthKnown, bool turnedRound)
{
    int fwdWanted = 0, revWanted = 0;
    std::string ks;
    for (const Start& s : STARTS)
    {
        const Json before = sdir(w);
        drive(w, s);
        const Json d = sdir(w);
        const Json& r = d["last"];
        ks += fmt("%s: %s k %.2f (no tilt %.2f), tilt %.1f deg, %.1f s; ", s.name, r["dir"].num() > 0 ? "along" : r["dir"].num() < 0 ? "against" : "can't tell",
                  r["k"].num(), r["k0"].num(), r["tilt"].num(), r["secs"].num());
        const bool counted = d["n"].num() == before["n"].num() + 1;
        const int along = (s.kmh > 0) != turnedRound ? 1 : -1;
        (along > 0 ? fwdWanted : revWanted)++;
        const bool right = along > 0 ? d["fwd"].num() == before["fwd"].num() + 1 : d["rev"].num() == before["rev"].num() + 1;
        const bool wrong = along > 0 ? d["rev"].num() != before["rev"].num() : d["fwd"].num() != before["fwd"].num();
        must(std::string("never-wrong-") + (s.kmh > 0 ? "fwd" : "rev") + (s.slopeDeg ? "-slope" : s.rampMs > 2000 ? "-soft" : "-brisk"), counted && !wrong,
             fmt("A start %s is counted and never told the wrong way", s.name), counts(d) + "; last: " + show(d["last"]));
        tell(std::string("answered-") + (s.kmh > 0 ? "fwd" : "rev") + (s.slopeDeg ? "-slope" : s.rampMs > 2000 ? "-soft" : "-brisk"), right,
             fmt("A start %s is told (not \"can't tell\")", s.name), show(d["last"]));
    }
    const Json d = sdir(w);
    note("Start direction test", counts(d) + ". " + ks);
    must("all-counted", d["n"].num() == N_STARTS && d["false"].num() == 0, "Each start counted once, no false start", counts(d));
    if (truthKnown)
        must("truth", d["same"].num() + d["opp"].num() == d["fwd"].num() + d["rev"].num() && (turnedRound ? d["same"].num() == 0 : d["opp"].num() == 0),
             turnedRound ? "Two antennas: every answer the other way round (the box turned round), none the same way"
                         : "Two antennas: every answer the same way as the truth", counts(d));
    else
        must("no-truth", d["noTruth"].num() == d["fwd"].num() + d["rev"].num() && d["same"].num() == 0 && d["opp"].num() == 0,
             "One antenna: no truth, so none compared", counts(d));
}

// The TM171 talks back (its RXD wired to the Teensy TX5), so its settings can be read and written
void tm171Answers(World& w)
{
    w.imu.kind = Imu::TM171;
    w.imu.on = true;
    w.imu.answers = true;
}
}

SCENARIO(User::Careful, "startdir-tm171",
         "Switches the start direction test on (TM171, two antennas), starts six times: soft and brisk, forward and reverse, on a slope",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    w.run(4000);
    must("off-by-definition", !rawOn(w) && w.imu.writes == 0 && sdir(w)["on"].num() == 0, "Off by definition: nothing written to the TM171",
         fmt("raw %d, writes %u", (int)rawOn(w), w.imu.writes));
    const Http h = switchOn(w);
    Json d = sdir(w);
    must("raw-on", h.code == 200 && d["on"].num() == 1 && rawOn(w) && !rawInFlash(w) && w.imu.writesSaved == 0,
         "Switched on: the TM171's raw data output on for the session, never in its flash", fmt("HTTP %d, raw %d, in flash %d, saved %u; ", h.code,
         (int)rawOn(w), (int)rawInFlash(w), w.imu.writesSaved) + show(d));
    must("samples", d["rate"].num() >= 20 && d["st"].str() != "noData", "Its samples arrive (25 Hz)", show(d));
    must("rpy-kept", d["rpyRate"].num() >= 20, "The roll, pitch and yaw still arrive at their rate", fmt("%g Hz", d["rpyRate"].num()));
    tell("told-log", w.aio.logHas("raw data output switched on for this session"), "The Messages say the raw data output went on, for this session",
         w.aio.logLine("raw data"));
    allStarts(w, true, false);
    // a turn: the gyro's unit checked against the IMU's yaw
    w.tractor.kmh = 8;
    driveWheels(w, 25, 9000);
    driveWheels(w, 0, 3000);
    w.tractor.kmh = 0;
    w.run(2000);
    d = sdir(w);
    must("gyro-unit", d["gyro"].num() == 1, "The gyro's unit found from a turn: rad/s, as documented", show(d));
    // switched off: the raw output off again, the flash still as it was
    switchOn(w, false);
    d = sdir(w);
    must("raw-off", d["on"].num() == 0 && !rawOn(w) && !rawInFlash(w) && w.imu.writesSaved == 0 && d["st"].str() == "off",
         "Switched off: the raw data output off again, the TM171's flash never written", fmt("raw %d, in flash %d, saved %u; ", (int)rawOn(w),
         (int)rawInFlash(w), w.imu.writesSaved) + show(d));
    reportRules(w);
}

SCENARIO(User::Careful, "startdir-lsm6dsk320x",
         "The LSM6DSK320X in the BNO085 slot: switches the start direction test on, starts six times (two antennas, then one)",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.imu.kind = Imu::Lsm;
    w.startUp();
    switchOn(w);
    const Json d = sdir(w);
    must("samples", d["on"].num() == 1 && d["rate"].num() >= 20 && d["can"].num() == 1, "Its gyro and accelerometer read at 25 Hz", show(d));
    allStarts(w, kit == Kit::PumaCytron, false);
    reportRules(w);
}

SCENARIO(User::Careful, "startdir-one-antenna",
         "One antenna (F9P + TM171): the start direction test tells forward from reverse with nothing to compare with",
         { Kit::F9pDanfoss })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    switchOn(w);
    allStarts(w, false, false);
    reportRules(w);
}

SCENARIO(User::Careless, "startdir-box-turned-round",
         "The AiO box (and its TM171) fitted the other way round: every start the other way round, none mixed",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.imu.turnedRound = true;
    w.startUp();
    switchOn(w);
    allStarts(w, true, true);
    reportRules(w);
}

SCENARIO(User::Careful, "startdir-accel-other-sign",
         "A TM171 whose accelerometer reads -1 g up standing still: every start reads the other way round (as a box turned round), none mixed",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.imu.accSign = -1;
    w.startUp();
    switchOn(w);
    allStarts(w, true, true);       // its whole reading turned round reads as the box turned round: all one way
    reportRules(w);
}

SCENARIO(User::Careful, "startdir-squat",
         "A tractor whose nose lifts 3 deg for each m/s2 as it pulls away (soft tyres, a heavy implement on the rear): the gyro's tilt keeps the answers right",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.tractor.squatDegPerMps2 = 3.0f;
    w.startUp();
    switchOn(w);
    std::string ks;
    int right = 0, wrong = 0, tiltHelped = 0;
    for (int i = 0; i < 4; i++)
    {
        const Start& s = STARTS[i];
        drive(w, s);
        const Json r = sdir(w)["last"];
        const float k = (float)r["k"].num(), k0 = (float)r["k0"].num();
        if (r["dir"].num() == (s.kmh > 0 ? 1 : -1)) right++;
        else if (r["dir"].num() != 0) wrong++;
        if (s.rampMs > 2000 && fabsf(fabsf(k) - 1.0f) < fabsf(fabsf(k0) - 1.0f)) tiltHelped++;   // a brisk start's k is low anyway (the GPS speed comes late)
        ks += fmt("%s: k %.2f (no tilt %.2f), tilt %.1f deg; ", s.name, k, k0, r["tilt"].num());
    }
    note("Start direction test, a tractor that squats", ks);
    must("never-wrong", wrong == 0, "Never the wrong way", ks);
    tell("answered", right == 4, "Every start told", ks);
    must("tilt-helps", tiltHelped == 2, "On a soft start the gyro's tilt brings the accelerometer's speed closer to the GPS's", ks);
    reportRules(w);
}

SCENARIO(User::Careless, "startdir-revs-standing",
         "Switches the test on and revs the engine standing for a minute (the accelerometer shakes): no start counted",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    switchOn(w);
    w.imu.vibrationG = 0.08f;
    w.run(60000);
    const Json d = sdir(w);
    must("no-start", d["n"].num() == 0 && d["false"].num() == 0, "Standing still, nothing counted", counts(d));
    w.imu.vibrationG = 0.03f;       // and a start on a shaking tractor
    drive(w, STARTS[1]);
    const Json e = sdir(w);
    must("shaking-start", e["n"].num() == 1 && e["rev"].num() == 0 && e["opp"].num() == 0, "A brisk start with the engine shaking: never the wrong way", counts(e));
    reportRules(w);
}

SCENARIO(User::Careless, "startdir-tx5-not-wired",
         "Switches the start direction test on with the TM171's RXD not wired to the Teensy TX5 (the raw output can't be switched on)",
         { Kit::PumaCytron })
{
    World w(kit);                   // the harness's TM171 does not answer
    w.startUp();
    w.run(8000);
    switchOn(w);
    w.run(4000);
    const Json d = sdir(w);
    must("no-data", d["on"].num() == 1 && d["st"].str() == "noData" && d["rawCant"].num() == 1, "On, no samples, and it says it can't switch the raw output on", show(d));
    drive(w, STARTS[1]);
    must("no-answer", sdir(w)["n"].num() == 0, "No samples: no answer", counts(sdir(w)));
    reportRules(w);
}

SCENARIO(User::Careful, "startdir-not-while-steering",
         "Switches the start direction test on while autosteer steers: the TM171 is written only once autosteer is off",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    steerFor(w, 8, 4000);
    const bool steering = w.engaged();
    w.http("POST", "/api/imu", "act=startdir&on=1");
    for (int k = 0; k < 20; k++) { steerFor(w, 8, 500); if (!w.engaged()) break; }
    must("no-write-steering", steering && w.engaged() && w.imu.writes == 0, "Autosteer on: nothing written to the TM171",
         fmt("engaged %d, writes %u", (int)w.engaged(), w.imu.writes));
    engage(w, false);
    w.tractor.kmh = 0;
    w.run(12000);
    must("written-after", rawOn(w) && w.imu.writes >= 1 && w.imu.writesSaved == 0, "Autosteer off: the raw output switched on for the session",
         fmt("raw %d, writes %u, saved %u", (int)rawOn(w), w.imu.writes, w.imu.writesSaved));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "startdir-raw-slows-rpy",
         "A TM171 that sends its roll, pitch and yaw half as often with the raw output on: the test lets the raw output go",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.imu.rawHalvesRpy = true;
    w.startUp();
    switchOn(w);
    w.run(12000);
    const Json d = sdir(w);
    must("raw-let-go", !rawOn(w) && d["rawRefused"].num() == 1 && d["rpyRate"].num() >= 20,
         "The raw output switched off again and the roll, pitch and yaw back at their rate", fmt("raw %d; ", (int)rawOn(w)) + show(d));
    tell("told", w.aio.logHas("Start direction test") && w.aio.logHas("raw data"), "The Messages say why", w.aio.logLine("raw data"));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "startdir-raw-off-not-taken",
         "Switches the test off and the TM171 does not take the write that ends the raw output: tried again, and said when it never does",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    switchOn(w);
    w.imu.keepsRawOn = 1;
    switchOn(w, false);
    w.run(6000);
    must("tried-again", !rawOn(w) && sdir(w)["rawOurs"].num() == 0, "One write not taken: the next one is, the raw output is off",
         fmt("raw %d, writes %u; ", (int)rawOn(w), w.imu.writes) + show(sdir(w)));
    switchOn(w);
    w.imu.keepsRawOn = 1000;
    switchOn(w, false);
    w.run(20000);
    const Json d = sdir(w);
    const uint32_t writes = w.imu.writes;
    w.run(20000);
    must("given-up", rawOn(w) && d["raw"].num() == 1 && d["rawOurs"].num() == 1 && d["rawNoTake"].num() == 1 && w.imu.writes == writes,
         "Never taken: three writes, then the page knows it is still on", fmt("writes %u then %u; ", writes, w.imu.writes) + show(d));
    must("told", w.aio.logHas("did not switch the raw data output off"), "The Messages say so", w.aio.logLine("raw data"));
    w.imu.keepsRawOn = 0;
    w.http("POST", "/api/imu", "act=setwrite&mag=0&gyroErr=1&selfAdapt=1&status=1&save=1&boot=0&accGain=350&magGain=100&odr=25");
    w.run(3000);
    must("never-saved", w.imu.writesSaved == 1 && !rawInFlash(w), "The settings saved from the page then: the raw output is not kept in its flash",
         fmt("saved %u, in flash %d", w.imu.writesSaved, (int)rawInFlash(w)));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "tm171-settings-not-read-back",
         "The TM171's settings are written, its answer to the read-back is lost, and the start direction test writes to it next: not the old settings",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.imu.setFlash[10] = 100;       // accelerometer gain 1.00, before
    w.imu.setFlash[11] = 0;
    w.startUp();
    w.run(4000);
    w.imu.dropAnswers = 1;
    w.http("POST", "/api/imu", "act=setwrite&mag=0&gyroErr=1&selfAdapt=1&status=1&save=0&boot=0&accGain=350&magGain=100&odr=25");
    w.run(300);
    switchOn(w);
    w.run(6000);
    const int gain = w.imu.setRam[10] | w.imu.setRam[11] << 8;
    must("new-kept", gain == 350 && rawOn(w), "The raw output goes on with the settings just written", fmt("gain %d, raw %d, writes %u", gain, (int)rawOn(w), w.imu.writes));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "tm171-calibration-start-lost",
         "The TM171's gyro calibration is started from the page and its answer is lost: it is not left running with no way to stop it",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    w.run(4000);
    w.http("POST", "/api/imu", "act=calib");
    w.run(1000);
    const bool started = w.imu.calibrating;
    w.run(4000);
    must("stopped", started && !w.imu.calibrating, "No answer: the calibration is ended", fmt("started %d, running %d", (int)started, (int)w.imu.calibrating));
    must("told", w.aio.logHas("no reply to the calibration command"), "The Messages say there was no answer", w.aio.logLine("calibration"));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "startdir-tm171-power-cut",
         "The TM171 loses its power with the test on (a loose wire): it comes back with its own settings, and the raw output is switched on again",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    switchOn(w);
    const bool before = rawOn(w);
    w.imu.on = false;
    w.run(3000);
    w.imu.on = true;
    w.run(20000);
    must("on-again", before && rawOn(w) && !rawInFlash(w) && sdir(w)["rate"].num() >= 20, "Raw output on again for the session, never in its flash",
         fmt("before %d, raw %d, in flash %d; ", (int)before, (int)rawOn(w), (int)rawInFlash(w)) + show(sdir(w)));
    drive(w, STARTS[0]);
    const Json d = sdir(w);
    must("measures", d["n"].num() == 1 && d["rev"].num() == 0 && d["opp"].num() == 0, "It measures again, never the wrong way", counts(d));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "startdir-samples-stop", "Starts, and the IMU's samples stop a third of a second before the answer: none is given from what was measured until then",
         { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    w.run(4000);
    switchOn(w);
    w.tractor.kmh = 0;
    w.run(6000);
    const Json before = sdir(w);
    for (int t = 1; t <= 30; t++) { w.tractor.kmh = 0.036f * t; w.run(20); }          // 0.5 m/s2: 1.08 km/h after 0.6 s, not decided yet
    const std::string state = sdir(w)["st"].str();
    w.imu.on = false;
    for (int t = 31; t <= 60; t++) { w.tractor.kmh = 0.036f * t; w.run(20); }         // past 1.5 km/h, where it decides
    w.run(200);
    w.imu.on = true;
    w.run(2000);
    const Json d = sdir(w);
    must("measured", state == "measuring", "The start was being measured as the samples stopped", state);
    must("no-answer", d["fwd"].num() == before["fwd"].num() && d["rev"].num() == before["rev"].num() && d["unk"].num() == before["unk"].num() + 1 &&
                      d["last"]["why"].str() == "IMU samples missing",
         "The start is told \"can't tell\", with the reason", counts(d) + "; last: " + show(d["last"]));
    w.tractor.kmh = 0;
    w.run(3000);
}

// Found by CodeRabbit: the standing still went on over a gap with no positions, and the samples of the gap were all
// counted as one second's
SCENARIO(User::FieldFailures, "startdir-no-fixes-standing", "Start direction test (LSM6DSK320X): the receiver is silent for 4 s while the tractor stands, and a write to the chip is lost now and then",
         { Kit::PumaCytron })
{
    World w(kit);
    w.imu.kind = Imu::Lsm;
    w.startUp();
    w.run(2000);
    switchOn(w);
    w.tractor.kmh = 5;
    w.run(6000);
    w.tractor.kmh = 0;
    const float usual = (float)sdir(w)["rate"].num();
    w.runUntil([&] { return w.status()["gnss"]["kmh"].num() < 0.2; }, 3000);
    w.run(700);
    const std::string standing = sdir(w)["st"].str();
    w.rx.on = false;
    w.run(4000);
    w.rx.on = true;
    w.run(400);
    const Json d = sdir(w);
    must("not-ready", standing == "waitStill" && d["st"].str() == "waitStill", "Nobody saw it stand meanwhile: the 3 s start again", standing + ", then " + d["st"].str());
    must("rate", usual > 5 && d["rate"].num() < usual * 1.5, "The samples a second are a second's", fmt("%.0f, then %.0f Hz", usual, d["rate"].num()));
    w.run(4000);
    must("then-ready", sdir(w)["st"].str() == "ready", "Ready after its own 3 s", sdir(w)["st"].str());

    const uint32_t emb0 = w.lsm.embRaw;
    for (int i = 0; i < 20; i++) { w.lsm.dropMain = 1; w.run(100); }
    must("main-bank", w.lsm.dropMain == 0 && w.lsm.embRaw == emb0, "The chip left in its other bank: its outputs are not read from there", fmt("%u reads", w.lsm.embRaw - emb0));
    reportRules(w);
}

// The second would take the baud rate and the rest from what was read before the first
SCENARIO(User::Careless, "tm171-saved-twice", "Presses Save on the TM171's settings twice in a row, with another gain", { Kit::PumaCytron })
{
    World w(kit);
    tm171Answers(w);
    w.startUp();
    w.run(4000);
    const std::string form = "act=setwrite&mag=0&gyroErr=1&selfAdapt=1&status=1&save=0&boot=0&magGain=100&odr=25&accGain=";
    const Http one = w.http("POST", "/api/imu", form + "350");
    const Http two = w.http("POST", "/api/imu", form + "210");
    must("waits", one.code == 200 && two.code == 409 && two.body.find("read back") != std::string::npos, "The second waits until the first has been read back, and says so",
         fmt("answers %d and %d %s", one.code, two.code, two.body.c_str()));
    w.run(3000);
    must("then-taken", w.http("POST", "/api/imu", form + "210").code == 200, "A moment later it is taken");
    w.run(3000);
    must("gain", (w.imu.setRam[10] | w.imu.setRam[11] << 8) == 210, "The TM171 has it", fmt("%d", w.imu.setRam[10] | w.imu.setRam[11] << 8));
    reportRules(w);
}
