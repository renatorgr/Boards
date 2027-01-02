/* user_careful.cpp - user 1: everything set up right. The module must just work.
   Part of the module test harness (folder Tests/ESP32_Modules of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"
using namespace h;
using chk::fmt;
using chk::must;
using chk::note;
using chk::User;

// The sprayer: 8 sections of 3 m, 6 nozzles each (0.5 m), 1.6 L/min at 3 bar, pump at 3 bar; AgOpenWeb's pins 1-8 =
// sections 1-8; on the page the nozzle chart, 240 L/ha (what 3 bar gives at 8 km/h), 1-6 bar, flow +-20 %.
static Module& carefulSprayer(World& w, Board board)
{
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.toolSections = 8;
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    Http r = m.http(HTTP_POST, "/api/spray", { { "pw", "agopengps" }, { "rate", "240" }, { "nzSp", "0.5" }, { "nzFl", "1.6" },
                                               { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
    must("spray-settings-saved", r.code == 200, "the page saves the spraying settings", fmt("answer %d %s", r.code, r.body.c_str()));
    w.run(1000);
    return m;
}

SCENARIO(User::Careful, "careful-sprayer", "sets up the sprayer module right and sprays a field", sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    std::string bad;

    must("joined", m.dev.staUp() && m.dev.tractorIp() == IPAddress(192, 168, 5, 123), "joins the tractor's Wi-Fi as 192.168.5.123",
         m.dev.tractorIp().toString().str());

    int n = driveAndCompare(w, m, first(8), rs, 20000, &bad);
    must("relays-follow-all", n == 0, "all 8 relays open with all 8 sections for 20 s", bad);

    // the rate, the pressure the target needs and no alarm while everything is as set
    Json s = m.status();
    const double lha = s["rate"]["lha"].num(), need = s["rate"]["needBar"].num();
    must("rate-right", fabs(lha - 240) < 12, "the L/ha is the real one (240 L/ha = 76.8 L/min on 24 m at 8 km/h)", fmt("module says %.1f L/ha", lha));
    must("need-bar-right", fabs(need - 3.0) < 0.15, "the pressure for the target is 3.0 bar", fmt("module says %.2f bar", need));
    must("no-alarm", s["rate"]["alarms"].num() == 0, "no alarm while everything sprays as set", fmt("alarms %g", s["rate"]["alarms"].num()));
    note("rate", fmt("%.1f L/ha, %.2f L/min measured, needs %.2f bar", lha, s["spr"]["lpm"].num(), need));

    // sections on and off as on a field
    const uint64_t patterns[] = { 0x0F, 0xF0, 0xAA, 0x55, 0x01, 0x80, 0x00, 0xFF, 0x3C };
    int wrong = 0;
    for (uint64_t p : patterns) wrong += driveAndCompare(w, m, p, rs, 3000, wrong ? nullptr : &bad);
    must("relays-follow-patterns", wrong == 0, "the relays follow the sections as they change", bad);

    // what the tablet hears: 237 at 5 Hz, 160 + 161 at 1 Hz, a hello reply per hello
    const uint64_t from = w.now();
    w.run(10000);
    const size_t n237 = w.aow.heardPgn(237, from).size(), n160 = w.aow.heardPgn(160, from).size();
    const size_t n161 = w.aow.heardPgn(161, from).size(), n123 = w.aow.heardPgn(123, from).size();
    must("sends-237", n237 >= 48 && n237 <= 52, "AgOpenWeb hears PGN 237 at 5 Hz", fmt("%zu in 10 s", n237));
    must("sends-160-161", n160 >= 9 && n161 >= 9, "AgOpenWeb hears the readings (160) and process data (161) at 1 Hz",
         fmt("%zu x 160, %zu x 161 in 10 s", n160, n161));
    must("hello-reply", n123 >= 9, "the module answers AgOpenWeb's hello", fmt("%zu replies in 10 s", n123));
    must("no-alarm-message", screenMessages(w, 0).empty(), "no alarm text on AgOpenWeb's screen", screenMessages(w, 0));

    // the tablet stops: everything closes within 2 s
    w.aow.on = false;
    const int off = msUntilAllOff(w, m, 3000);
    must("silent-all-off", off >= 0 && off <= 2100, "every section closes within 2 s when AgOpenWeb goes silent", off < 0 ? "still on after 3 s" : fmt("after %d ms", off));
    w.run(5000);
    must("silent-stays-off", m.relays() == 0, "and stays closed", hex(m.relays()));

    // a power cycle keeps everything; back to work without setting anything again
    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.aow.on = true;
    w.run(3000);
    n = driveAndCompare(w, m, first(8), rs, 3000, &bad);
    must("after-power-cycle", n == 0, "after a power cycle the relays follow at once (settings kept)", bad);
    s = m.status();
    must("target-kept", s["rate"]["target"].num() == 240 && s["tool"]["n"].num() == 8, "the target and the tool's widths survive the power cycle",
         fmt("target %g, tool sections %g", s["rate"]["target"].num(), s["tool"]["n"].num()));
    statusAlwaysJson(m);
}

// The litres applied survive every kind of restart, and the module says why it started: the counter used to live in RAM
// only, and on 22 Nov 2026 it went back to 0 in the middle of a job with nothing restarted by hand (the module had
// restarted by itself, a voltage drop suspected).
// 0.10.30: on 4 Dec 2026 the L/ha jumped for a second or two after each section change. It was the flow of the last
// second over the width open at its end: half the boom closed, the litres of the whole boom over half the width. The
// pump here holds 3 bar whatever is open, so each nozzle gives the same and the real rate stays 240 L/ha: any jump is
// the module's sum. The same when the loop comes late (a page being sent): a second taken as 1000 ms when it was longer.
SCENARIO(User::Careful, "sprayer-rate-steady", "sprays and opens and closes sections at odd moments, and the page holds the module's loop for a moment: the L/ha stays the real one",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 5000);

    // the L/ha the page shows, every 250 ms; each value must be within 10 % of the real 240
    int seen = 0, off = 0;
    std::string firstOff, all;
    auto watch = [&](uint64_t sections, uint32_t ms, const char* what) {
        w.aow.sections = sections;
        for (uint32_t t = 0; t < ms; t += 250)
        {
            w.run(250);
            const double lha = m.status()["rate"]["lha"].num();
            if (lha < 0) continue;
            seen++;
            if (fabs(lha - 240) > 24)
            {
                if (!off) firstOff = fmt("%.0f L/ha %u ms after %s", lha, t + 250, what);
                off++;
            }
            if (all.size() < 400) all += fmt("%.0f ", lha);
        }
    };
    watch(0x0F, 3300, "closing sections 5-8");
    watch(0xFF, 3700, "opening them again");
    watch(0x03, 3450, "closing sections 3-8");
    watch(0x01, 2900, "closing section 2");
    watch(0xFF, 4100, "opening every section");
    watch(0x00, 1300, "closing every section");
    watch(0xFF, 3200, "opening every section after all were closed");
    must("rate-steady-sections", seen >= 60 && off == 0, "the L/ha stays within 10 % of the real 240 L/ha through section changes",
         off ? fmt("%d of %d values off, first %s; values %s", off, seen, firstOff.c_str(), all.c_str()) : fmt("%d values: %s", seen, all.c_str()));

    // the page holds the loop for 300 ms, then for 700 ms (a big answer on a weak Wi-Fi): the second that took longer
    seen = off = 0;
    all.clear();
    for (uint32_t hold : { 300u, 700u })
    {
        w.run(430);
        m.loopStuck = true;
        w.run(hold);
        m.loopStuck = false;
        watch(0xFF, 3000, hold == 300 ? "a 300 ms hold" : "a 700 ms hold");
    }
    const double lpm = m.status()["spr"]["lpm"].num();
    must("rate-steady-late-loop", seen >= 15 && off == 0, "the L/ha stays within 10 % when the loop comes late",
         off ? fmt("%d of %d values off, first %s; values %s", off, seen, firstOff.c_str(), all.c_str()) : fmt("%d values: %s", seen, all.c_str()));
    must("flow-steady-late-loop", fabs(lpm - 76.8) < 4, "the flow is the real 76.8 L/min after the loop came late", fmt("%.2f L/min", lpm));

    // the sections change while the loop is held: the relays stay as they were until it is back, so that time sprayed
    // the whole boom, and its area is the whole boom's
    seen = off = 0;
    all.clear();
    w.run(430);
    m.loopStuck = true;
    w.run(100);
    w.aow.sections = 0x0F;
    w.run(600);
    m.loopStuck = false;
    watch(0x0F, 3000, "sections changed in a 700 ms hold");
    must("rate-steady-change-in-hold", seen >= 8 && off == 0, "the L/ha stays within 10 % when the sections change while the loop is held",
         off ? fmt("%d of %d values off, first %s; values %s", off, seen, firstOff.c_str(), all.c_str()) : fmt("%d values: %s", seen, all.c_str()));

    // the loop held for 6 s: that long "second" has its own litres, time and area. 0.10.42: the relays' own timer
    // closes every section 2.1 s into the hold (no message handled for 2 s), so that "second" sprayed for about a
    // third of its time: its flow is about a third of the real one, its L/ha still the real one (the area counts only
    // the time the sections were open)
    seen = off = 0;
    all.clear();
    watch(0xFF, 2430, "before a 6 s hold");
    m.loopStuck = true;
    w.run(6000);
    const uint32_t relaysEndOfHold = m.relays();
    m.loopStuck = false;
    w.run(300);
    const double lpmLong = m.status()["spr"]["lpm"].num();
    watch(0xFF, 3000, "a 6 s hold");
    const double lpmAfterLong = m.status()["spr"]["lpm"].num();
    must("rate-steady-long-hold", seen >= 15 && off == 0, "the L/ha stays within 10 % after the loop was held for 6 s",
         off ? fmt("%d of %d values off, first %s; values %s", off, seen, firstOff.c_str(), all.c_str()) : fmt("%d values: %s", seen, all.c_str()));
    must("closed-in-long-hold", relaysEndOfHold == 0, "every section is closed at the end of a 6 s hold of the loop",
         fmt("relays %s", hex(relaysEndOfHold).c_str()));
    must("flow-in-long-hold", lpmLong > 20 && lpmLong < 40, "the flow of the held 'second' is that of the 2.1 s it sprayed (about 31 L/min)",
         fmt("%.2f L/min", lpmLong));
    must("flow-steady-long-hold", fabs(lpmAfterLong - 76.8) < 4, "the flow is the real 76.8 L/min again 3 s after the loop is back",
         fmt("%.2f L/min", lpmAfterLong));

    // 0.10.36: the tractor slows from 8 to 4 km/h as the loop is held for 6 s. A second and a half after it is back
    // the rate is that of the new speed (480 L/ha), not mostly that of the 6 s it was held.
    w.run(3000);
    m.loopStuck = true;
    w.aow.kmh = 4.0f;
    w.run(6000);
    m.loopStuck = false;
    w.run(1500);
    const double lhaAfterHold = m.status()["rate"]["lha"].num();
    must("rate-after-hold-is-new", fabs(lhaAfterHold - 480) <= 48, "after a 6 s hold in which the speed halved, the next rate is the new one (480 L/ha)",
         fmt("%.0f L/ha", lhaAfterHold));
    w.aow.kmh = 8.0f;
    w.run(4000);

    // 0.10.36: the flow meter unticked on the page for a few seconds and ticked again while spraying: the first
    // rates shown after are the real one, not litres of a moment over the area of two seconds
    auto sensors = [&](const char* which) {
        return m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", which }, { "ppl", "450" }, { "pmax", "10" }, { "pdiv", "0.5" } }).code;
    };
    const int unticked = sensors("1");
    w.run(3300);
    const double lhaNoMeter = m.status()["rate"]["lha"].num();
    const int ticked = sensors("3");
    seen = off = 0;
    all.clear();
    watch(0xFF, 4000, "the flow meter ticked again");
    must("rate-after-meter-ticked", unticked == 200 && ticked == 200 && lhaNoMeter < 0 && seen >= 8 && off == 0,
         "no L/ha without the flow meter, and every L/ha shown after it is ticked again is within 10 % of the real 240",
         off ? fmt("%d of %d values off, first %s; values %s", off, seen, firstOff.c_str(), all.c_str()) : fmt("answers %d %d, %.0f without it, %d values: %s", unticked, ticked, lhaNoMeter, seen, all.c_str()));

    // unticked and ticked again within the same second (two saves one after the other): what was measured before is
    // litres and area of the same moments, so the L/ha with it is still the real one
    w.run(3000);
    const int offQuick = sensors("1");
    w.run(150);
    const int onQuick = sensors("3");
    seen = off = 0;
    all.clear();
    watch(0xFF, 4000, "the flow meter unticked and ticked in one second");
    must("rate-after-meter-ticked-quickly", offQuick == 200 && onQuick == 200 && seen >= 8 && off == 0,
         "the flow meter unticked and ticked again within a second: every L/ha shown after is within 10 % of the real 240",
         off ? fmt("%d of %d values off, first %s; values %s", off, seen, firstOff.c_str(), all.c_str()) : fmt("answers %d %d, %d values: %s", offQuick, onQuick, seen, all.c_str()));

    // the tractor nearly stops for 400 ms at odd moments (0.5 km/h: no rate there) while the pump keeps spraying:
    // the litres of those moments are not put on the area of the others
    seen = off = 0;
    all.clear();
    for (int i = 0; i < 4; i++)
    {
        watch(0xFF, 1250, "between two slow moments");
        w.run(130);
        w.aow.kmh = 0.5f;
        w.run(400);
        w.aow.kmh = 8.0f;
    }
    watch(0xFF, 3000, "after the slow moments");
    must("rate-steady-slow-moments", seen >= 20 && off == 0, "the L/ha stays within 10 % when the tractor nearly stops for a moment with the sections open",
         off ? fmt("%d of %d values off, first %s; values %s", off, seen, firstOff.c_str(), all.c_str()) : fmt("%d values: %s", seen, all.c_str()));
    statusAlwaysJson(m);
}

// 0.10.30: on 4 Dec 2026, 44 edges came on the flow wire within a ms or two as the module stopped: noise, not water
// (a coil switching, the supply dipping). Each edge counted as a pulse: litres, flow, and with the sections closed the
// alarm "flow with the sections off". Bursts like that, at 1 Hz, while spraying and with every section closed.
SCENARIO(User::Careful, "sprayer-flow-noise", "sprays while the flow wire picks up bursts of noise at 1 Hz (coils switching), then closes every section with the noise going on",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 5000);
    // 44 edges 300 us apart, as time goes on (13 ms): closer than two pulses of this meter ever come (444 us at 150 L/min)
    auto edges = [&](int count, uint32_t gapUs) {
        fake::Device* was = fake::cur;
        uint32_t us = 0;
        for (int i = 0; i < count; i++)
        {
            fake::cur = &m.dev;
            m.dev.usExtra = us;
            m.dev.isr[35]();
            m.dev.usExtra = 0;
            fake::cur = was;
            us += gapUs;
            w.run(us / 1000);
            us %= 1000;
        }
    };
    auto burst = [&]() { edges(44, 300); };

    const double before = m.status()["spr"]["total"].num();
    const uint64_t from = w.now();
    double worstLpm = 0, worstLha = 0;
    for (int s = 0; s < 20; s++)
    {
        w.run(370);
        burst();
        w.run(617);
        Json st = m.status();
        worstLpm = std::max(worstLpm, fabs(st["spr"]["lpm"].num() - 76.8));
        if (st["rate"]["lha"].num() >= 0) worstLha = std::max(worstLha, fabs(st["rate"]["lha"].num() - 240));
    }
    const double litres = m.status()["spr"]["total"].num() - before;
    must("noise-no-litres", fabs(litres - 25.6) < 0.8, "the litres applied are the real ones (25.6 L in 20 s), not the noise's",
         fmt("%.1f L counted", litres));
    must("noise-no-flow", worstLpm < 3.9, "the flow stays within 5 % of the real 76.8 L/min", fmt("off by %.1f L/min at worst", worstLpm));
    must("noise-no-rate", worstLha < 24, "the L/ha stays within 10 % of the real 240", fmt("off by %.0f L/ha at worst", worstLha));

    // every section closed, the noise goes on: no "flow with the sections off"
    w.aow.sections = 0;
    w.run(4000);
    const uint64_t closedFrom = w.now();
    bool alarm = false;
    for (int s = 0; s < 15; s++)
    {
        w.run(370);
        burst();
        w.run(617);
        if ((int)m.status()["rate"]["alarms"].num() & 16) alarm = true;
    }
    must("noise-no-alarm", !alarm && !contains(screenMessages(w, closedFrom), "flow with the sections off"),
         "noise on the wire with every section closed is not \"flow with the sections off\"", screenMessages(w, closedFrom));
    Json st = m.status();
    must("noise-told", st["spr"]["noise"].num() >= 34 * 30 && contains(pageLog(m), "noise pulses left out"),
         "the page and the events say how many noise pulses were left out",
         fmt("%g left out; events: %s", st["spr"]["noise"].num(), pageLog(m).c_str()));
    note("noise", fmt("%g edges left out as noise in 35 bursts", st["spr"]["noise"].num()));
    (void)from;

    // Both sides of the gap, with no water moving. This meter's gap is 444 us (450 pulses per litre at 150 L/min, halved):
    // 20 edges 300 us apart are one pulse and 19 of noise, 20 edges 600 us apart are 20 pulses.
    w.run(1500);
    const Json s0 = m.status();
    edges(20, 300);
    w.run(1500);
    const Json s1 = m.status();
    edges(20, 600);
    w.run(1500);
    const Json s2 = m.status();
    const double p1 = s1["spr"]["pulses"].num() - s0["spr"]["pulses"].num(), n1 = s1["spr"]["noise"].num() - s0["spr"]["noise"].num();
    const double p2 = s2["spr"]["pulses"].num() - s1["spr"]["pulses"].num(), n2 = s2["spr"]["noise"].num() - s1["spr"]["noise"].num();
    must("noise-gap-below", p1 == 1 && n1 == 19, "20 edges 300 us apart count as one pulse and 19 of noise", fmt("%g pulses, %g noise", p1, n1));
    must("noise-gap-above", p2 == 20 && n2 == 0, "20 edges 600 us apart count as 20 pulses, none as noise", fmt("%g pulses, %g noise", p2, n2));

    // a meter with ten times the pulses per litre, saved on the page: its gap is 44 us from that moment, not from the next second
    Http r = m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", "3" }, { "ppl", "4500" }, { "pmax", "10" }, { "pdiv", "0.5" } });
    edges(20, 300);
    w.run(1500);
    const Json s3 = m.status();
    const double p3 = s3["spr"]["pulses"].num() - s2["spr"]["pulses"].num(), n3 = s3["spr"]["noise"].num() - s2["spr"]["noise"].num();
    must("noise-gap-follows-calibration", r.code == 200 && p3 == 20 && n3 == 0, "right after 4500 pulses per litre is saved, 20 edges 300 us apart count as 20 pulses",
         fmt("answer %d, %g pulses, %g noise", r.code, p3, n3));
    statusAlwaysJson(m);
}

// 0.10.34 (Sourcery's review of 0.10.30): the pulses per litre saved on the page while water flows. The pulses that came before
// the save are litres at the value they came under.
SCENARIO(User::Careful, "sprayer-calibration-while-spraying", "saves new pulses per litre on the page three times while spraying", sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    // The meter gives 450 pulses per litre, whatever the page says: with 900 saved the module counts half the water,
    // and so on. What it should count: each ms of flow at the value saved at that moment.
    double shouldCount = 0, saved = 450;
    w.watchers.push_back([&]() { shouldCount += w.rig->lpm / 60000.0 * 450.0 / saved; });
    w.run(2000);                    // sections closed: nothing waits to be counted
    const double before = m.status()["spr"]["total"].num();
    shouldCount = 0;
    w.aow.sections = 0xFF;
    for (const char* ppl : { "900", "1800", "3600" })
    {
        w.run(2850);
        Http r = m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", "3" }, { "ppl", ppl }, { "pmax", "10" }, { "pdiv", "0.5" } });
        must("calibration-saved", r.code == 200, "the page saves the pulses per litre", fmt("answer %d %s", r.code, r.body.c_str()));
        saved = atof(ppl);
    }
    w.run(2850);
    w.aow.sections = 0;
    w.run(3000);                    // the last litres are in the total
    const double counted = m.status()["spr"]["total"].num() - before;
    must("calibration-litres-as-they-came", fabs(counted - shouldCount) < 0.2, "the litres counted are those of each value while it was the saved one",
         fmt("%.2f L counted, %.2f L by the values as they were", counted, shouldCount));
    w.watchers.clear();
    statusAlwaysJson(m);
}

// 0.10.31: on 4 Dec 2026 the pressure with the sections closed read 7.0-7.6 bar on valves made for 8 bar. That is the
// smoothed pressure: the rise as the valves close is over in a few hundredths of a second and never showed. Here the
// regulator holds 7.2 bar with every section closed and the pressure goes to 7.9 bar for 60 ms as the last valve closes.
SCENARIO(User::Careful, "sprayer-pressure-peak", "sprays, closes every section (7.2 bar, with 7.9 bar for a moment as the valves close) and opens them again; then one read of noise on the sensor wire",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    SprayerRig& rig = *w.rig;
    rig.closedBar = 7.2f;
    rig.closingBar = 7.9f;
    rig.closingMs = 60;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 10000);
    Json st = m.status();
    must("peak-while-spraying", fabs(st["spr"]["peak"].num() - 3.0) < 0.2 && st["spr"]["peakOpen"].b,
         "the highest pressure while spraying at 3 bar is 3 bar, with a section open", fmt("%.2f bar, a section open: %s", st["spr"]["peak"].num(), st["spr"]["peakOpen"].b ? "yes" : "no"));

    // every section closed: the alarm says the pressure there is, the page the highest there was
    const uint64_t from = w.now();
    w.aow.sections = 0;
    w.run(9000);
    st = m.status();
    const std::string screen = screenMessages(w, from);
    must("peak-alarm-on", ((int)st["rate"]["alarms"].num() & 2) && contains(screen, "high pressure 7.2 bar"),
         "the high pressure alarm comes on with the pressure there is (7.2 bar)", screen.empty() ? "(nothing)" : screen);
    must("peak-seen", fabs(st["spr"]["peak"].num() - 7.9) < 0.15 && !st["spr"]["peakOpen"].b && st["spr"]["peakAgo"].num() >= 7,
         "the page's status has the 7.9 bar of the valves closing, with the sections closed, 8-9 s ago",
         fmt("%.2f bar, %g s ago, a section open: %s (smoothed pressure %.2f bar)", st["spr"]["peak"].num(), st["spr"]["peakAgo"].num(),
             st["spr"]["peakOpen"].b ? "yes" : "no", st["spr"]["bar"].num()));

    // the sections open again: the alarm is over, and the program's screen and the events say how high it went
    const uint64_t openFrom = w.now();
    w.aow.sections = 0xFF;
    w.run(6000);
    const std::string over = screenMessages(w, openFrom), log = pageLog(m);
    must("peak-told-screen", contains(over, "alarms over (pressure reached 7.9 bar)"), "AgOpenWeb's screen says the pressure reached 7.9 bar when the alarm is over",
         over.empty() ? "(nothing)" : over);
    must("peak-told-events", contains(log, "high pressure over after") && contains(log, "it reached 7.9 bar"), "the events say how long the high pressure lasted and that it reached 7.9 bar", log);

    // "Forget" on the page, then one read of noise on the sensor's wire (3 ms at 9.5 bar): not a pressure
    Http r = m.http(HTTP_POST, "/api/peak", { { "pw", "agopengps" } });
    w.run(2000);
    st = m.status();
    must("peak-forgotten", r.code == 200 && fabs(st["spr"]["peak"].num() - 3.0) < 0.2, "Forget on the page starts the highest pressure again from what there is (3 bar)",
         fmt("answer %d, %.2f bar", r.code, st["spr"]["peak"].num()));
    r = m.http(HTTP_POST, "/api/peak", { { "pw", "wrong" } });
    must("peak-forget-password", r.code == 403, "Forget needs the module's password", fmt("answer %d", r.code));
    rig.spike(9.5f, 3);
    w.run(2000);
    st = m.status();
    must("peak-noise-left-out", fabs(st["spr"]["peak"].num() - 3.0) < 0.2, "one read of noise on the sensor's wire is not the highest pressure",
         fmt("%.2f bar", st["spr"]["peak"].num()));
    rig.spike(6.5f, 40);
    w.run(2000);
    st = m.status();
    must("peak-short-rise-seen", fabs(st["spr"]["peak"].num() - 6.5) < 0.15, "a rise of 40 ms to 6.5 bar is the highest pressure",
         fmt("%.2f bar", st["spr"]["peak"].num()));

    // 0.10.36: the loop held for 300 ms (a page being sent over a weak Wi-Fi) with a rise of 60 ms in the middle of
    // it. The pressure is read by a timer of the chip, so the rise is not missed.
    m.http(HTTP_POST, "/api/peak", { { "pw", "agopengps" } });
    w.run(1500);
    m.loopStuck = true;
    w.run(100);
    rig.spike(6.8f, 60);
    w.run(200);
    m.loopStuck = false;
    w.run(1500);
    st = m.status();
    must("peak-seen-loop-held", fabs(st["spr"]["peak"].num() - 6.8) < 0.15, "a rise of 60 ms to 6.8 bar while the loop is held for 300 ms is the highest pressure",
         fmt("%.2f bar", st["spr"]["peak"].num()));

    // the timer's reads find the loop in the middle of a read of its own (the lock between the two taken), all
    // through a rise of 40 ms: they wait the moment it takes, and the rise is not missed
    m.http(HTTP_POST, "/api/peak", { { "pw", "agopengps" } });
    w.run(1500);
    m.dev.lockBusy = true;
    rig.spike(6.6f, 40);
    w.run(200);
    m.dev.lockBusy = false;
    w.run(1500);
    st = m.status();
    must("peak-seen-reads-colliding", fabs(st["spr"]["peak"].num() - 6.6) < 0.15, "a rise of 40 ms to 6.6 bar is the highest pressure, also when each of the timer's reads finds the loop reading",
         fmt("%.2f bar", st["spr"]["peak"].num()));

    // with no timer from the chip the loop reads it, as before
    m.dev.timersFail = true;
    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.run(8000);
    m.http(HTTP_POST, "/api/peak", { { "pw", "agopengps" } });      // the 7.2 bar of the sections closed while it started
    w.run(1500);
    rig.spike(6.5f, 40);
    w.run(2000);
    st = m.status();
    must("peak-without-timer", fabs(st["spr"]["peak"].num() - 6.5) < 0.15, "without a timer from the chip the loop still reads the highest pressure",
         fmt("%.2f bar", st["spr"]["peak"].num()));
    m.dev.timersFail = false;
    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.run(8000);

    // another sensor range saved (16 bar where it was 10): the 3 bar now read as 4.8, and no highest pressure of the
    // old range is kept beside them
    rig.spike(6.8f, 60);
    w.run(2000);
    r = m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", "3" }, { "ppl", "450" }, { "pmax", "16" }, { "pdiv", "0.5" } });
    w.run(2000);
    st = m.status();
    must("peak-new-calibration", r.code == 200 && fabs(st["spr"]["bar"].num() - 4.8) < 0.2 && fabs(st["spr"]["peak"].num() - 4.8) < 0.2,
         "a new sensor range starts the highest pressure again: 4.8 bar as the pressure now reads, not the 6.8 of the old range",
         fmt("answer %d, pressure %.2f bar, highest %.2f bar", r.code, st["spr"]["bar"].num(), st["spr"]["peak"].num()));
    statusAlwaysJson(m);
}

// 0.10.36 (Sourcery's review of 0.10.31): how high the pressure went is told when its alarm is over, also while another
// alarm is still on, and it is kept until the program can hear it.
SCENARIO(User::Careful, "sprayer-pressure-result-told", "has a high pressure alarm end while another alarm is still on, and another end while the tractor network is down",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 5000);
    // "it reached 7.5 bar" in a text: the number, or -1
    auto reachedBar = [](const std::string& text) {
        const size_t at = text.rfind("reached ");
        double bar = -1;
        if (at == std::string::npos || sscanf(text.c_str() + at + 8, "%lf", &bar) != 1) return -1.0;
        return bar;
    };

    // nozzles that give less than the chart and the pressure at 7.5 bar: two alarms; the pressure comes down, the flow
    // alarm stays
    rig.nozzleLpm = 1.0f;
    rig.pumpBar = 7.5f;
    w.run(9000);
    Json st = m.status();
    const int both = (int)st["rate"]["alarms"].num();
    uint64_t from = w.now();
    rig.pumpBar = 3.0f;
    w.run(14000);
    std::string screen = screenMessages(w, from);
    st = m.status();
    must("result-with-another-alarm-on", (both & 2) && (both & 4) && ((int)st["rate"]["alarms"].num() & 4) && contains(screen, "high pressure over, it reached")
         && fabs(reachedBar(screen.substr(0, screen.find("high pressure over") + 60)) - 7.5) < 0.15,
         "with flow too low still on, AgOpenWeb's screen says the high pressure is over and that it reached 7.5 bar",
         fmt("alarms %d then %d; screen: %s", both, (int)st["rate"]["alarms"].num(), screen.empty() ? "(nothing)" : screen.c_str()));
    const size_t overAt = screen.find("high pressure over");
    must("other-alarm-still-said", overAt != std::string::npos && contains(screen.substr(overAt), "flow too low"), "and goes on saying flow too low after it",
         screen.empty() ? "(nothing)" : screen);

    // all well again; then high pressure, and the tractor network goes down before it is over
    rig.nozzleLpm = 1.6f;
    w.run(9000);
    rig.pumpBar = 7.5f;
    w.run(9000);
    const bool on = ((int)m.status()["rate"]["alarms"].num() & 2) != 0;
    fake::net.wifiOn = false;
    w.run(3000);
    rig.pumpBar = 3.0f;
    w.run(9000);
    const bool over = ((int)m.status()["rate"]["alarms"].num() & 2) == 0;
    from = w.now();
    fake::net.wifiOn = true;
    w.run(12000);
    screen = screenMessages(w, from);
    must("result-kept-while-network-down", on && over && fabs(reachedBar(screen) - 7.5) < 0.15,
         "a high pressure alarm that ended with the tractor network down is told when the network is back: it reached 7.5 bar",
         fmt("alarm on %d, over %d; screen after the network came back: %s", on, over, screen.empty() ? "(nothing)" : screen.c_str()));
    w.run(15000);
    const std::string later = screenMessages(w, from + 12000);
    must("result-told-once", !contains(later, "reached"), "and it is told once", later.empty() ? "(nothing)" : later);

    // a high pressure alarm on, and the pressure sensor unticked on the page: the alarm is over because of that, and
    // nothing says the pressure "reached 0.0 bar"
    rig.pumpBar = 7.5f;
    w.run(9000);
    const bool onAgain = ((int)m.status()["rate"]["alarms"].num() & 2) != 0;
    from = w.now();
    const int saved = m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", "2" }, { "ppl", "450" }, { "pmax", "10" }, { "pdiv", "0.5" } }).code;
    w.run(12000);
    screen = screenMessages(w, from);
    const std::string events = pageLog(m);
    const size_t savedAt = events.rfind("high pressure over");
    const std::string lastOver = savedAt == std::string::npos ? "" : events.substr(savedAt, 90);
    must("alarm-ended-by-settings", onAgain && saved == 200 && !((int)m.status()["rate"]["alarms"].num() & 2) && contains(lastOver, "settings were changed")
         && !contains(lastOver, "reached") && !contains(screen, "reached"),
         "a high pressure alarm ended by unticking the pressure sensor says the settings were changed, not that it reached 0.0 bar",
         fmt("alarm on %d, save %d; events: %s; screen: %s", onAgain, saved, lastOver.empty() ? "(no line)" : lastOver.c_str(), screen.empty() ? "(nothing)" : screen.c_str()));
    rig.pumpBar = 3.0f;
    statusAlwaysJson(m);
}

// 0.10.31: on 4 Dec 2026 "flow too low" came on 72 times and nothing said by how much. The alarm's text now has the flow
// against the flow the open nozzles should give, on the program's screen (60 characters at most) and in the events.
SCENARIO(User::Careful, "sprayer-alarm-numbers", "sprays with nozzles that give less than the chart, then with the pump failing too, then closes every section with water running back at 7.2 bar",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 5000);

    // every message whole: 60 characters at most, and none cut in the middle of a number or a word
    auto whole = [](const std::string& screen) {
        size_t a = 0;
        while (a < screen.size())
        {
            size_t e = screen.find('\n', a);
            if (e == std::string::npos) e = screen.size();
            const std::string line = screen.substr(a, e - a);
            const bool end = line.size() >= 3 && (line.compare(line.size() - 3, 3, "bar") == 0 || line.compare(line.size() - 3, 3, "min") == 0
                                                  || line.compare(line.size() - 3, 3, "off") == 0 || line.back() == ')' || contains(line, "over")
                                                  || line.compare(line.size() - 3, 3, "low") == 0 || line.compare(line.size() - 4, 4, "high") == 0);
            if (line.size() > 60 || !end) return line;
            a = e + 1;
        }
        return std::string();
    };
    // the two numbers after a text: "flow too low 48.0/76.8 L/min" (the screen), "flow too low 48.0 of 76.8 L/min" (the events)
    auto numbers = [](const std::string& text, const char* after, const char* between, double& a, double& b) {
        const size_t at = text.rfind(after);
        if (at == std::string::npos) return false;
        const std::string f = std::string("%lf") + between + "%lf";
        return sscanf(text.c_str() + at + strlen(after), f.c_str(), &a, &b) == 2;
    };

    // nozzles that give 1.0 L/min where the chart says 1.6: 48 L/min for the 76.8 expected
    uint64_t from = w.now();
    rig.nozzleLpm = 1.0f;
    w.run(9000);
    std::string screen = screenMessages(w, from), log = pageLog(m);
    double a = 0, b = 0;
    bool got = numbers(screen, "flow too low ", "/", a, b);
    must("low-flow-numbers-screen", got && fabs(a - 48) < 1.5 && fabs(b - 76.8) < 1.5, "AgOpenWeb's screen says flow too low with 48 of the 76.8 L/min expected",
         screen.empty() ? "(nothing)" : screen);
    got = numbers(log, "flow too low ", " of ", a, b);
    must("low-flow-numbers-events", got && fabs(a - 48) < 1.5 && fabs(b - 76.8) < 1.5, "the events say flow too low with 48 of the 76.8 L/min expected", log);

    // the pump fails too (0.5 bar): two alarms with their numbers still fit the 60 characters
    from = w.now();
    rig.pumpBar = 0.5f;
    w.run(12000);
    screen = screenMessages(w, from);
    got = numbers(screen, "flow too low ", "/", a, b);
    must("two-alarms-numbers", contains(screen, "low pressure 0.5 bar") && got && fabs(a - 19.6) < 1.5 && fabs(b - 31.4) < 1.5,
         "low pressure and flow too low together keep their numbers (19.6 of 31.4 L/min at 0.5 bar)", screen.empty() ? "(nothing)" : screen);
    must("two-alarms-whole", whole(screen).empty(), "each message is whole in the 60 characters", whole(screen));

    // every section closed, 7.2 bar and 2.3 L/min running back: both do not fit with the flow's number, so the screen
    // says them as before and the events keep the number
    rig.pumpBar = 3.0f;
    rig.nozzleLpm = 1.6f;
    w.run(8000);
    from = w.now();
    rig.closedBar = 7.2f;
    rig.backflowLpm = 2.3f;
    w.aow.sections = 0;
    w.run(12000);
    screen = screenMessages(w, from);
    log = pageLog(m);
    must("closed-alarms-whole", contains(screen, "high pressure 7.2 bar, flow with the sections off") && whole(screen).empty(),
         "high pressure and flow with the sections off are both said, whole, in the 60 characters", screen.empty() ? "(nothing)" : screen);
    must("closed-flow-number-events", contains(log, "flow with the sections off 2.3 L/min"), "the events say the flow with the sections off (2.3 L/min)", log);

    // only the flow with the sections off: with its number on the screen
    from = w.now();
    rig.closedBar = 3.0f;
    w.run(12000);
    screen = screenMessages(w, from);
    must("closed-flow-number-screen", contains(screen, "flow with the sections off 2.3 L/min"), "alone, the flow with the sections off has its number on the screen",
         screen.empty() ? "(nothing)" : screen);
    statusAlwaysJson(m);
}

// 0.10.34: rate control. A motorised regulating valve on two spare relays; the module gives it short pulses so the
// L/ha follows the target. Off, with no valve, until it is set up on the page.
SCENARIO(User::Careful, "sprayer-rate-control", "fits a regulating valve on relays 7 and 8, switches the rate control on and sprays: other speeds, sections closing, the program going silent",
         sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board, 2.0f);       // the valve left at 2 bar: 196 L/ha for the 240 wanted
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);

    // nothing set up: the valve's relays stay at rest, whatever the rate is
    driveAndCompare(w, m, first(6), rs, 15000);
    Json st = m.status();
    must("off-by-default", rig.regMovedMs == 0 && st["rc"]["state"].num() == 0 && st["rc"]["on"].num() == 0,
         "with nothing set up the valve is never moved (no valve, control off)", fmt("the motor ran %u ms, state %g", rig.regMovedMs, st["rc"]["state"].num()));
    const double lhaOff = st["rate"]["lha"].num();

    // the valve's relays saved, the control still off: + and - on the page move it, the control does not
    Http r = saveRateControl(m, false);
    must("valve-saved", r.code == 200, "the page saves the valve's two relays", fmt("answer %d %s", r.code, r.body.c_str()));
    w.run(5000);
    must("off-until-switched-on", rig.regMovedMs == 0 && m.status()["rc"]["state"].num() == 1, "with the valve saved and automatic off, the valve is not moved",
         fmt("the motor ran %u ms, state %g", rig.regMovedMs, m.status()["rc"]["state"].num()));
    const float posBefore = rig.regPos;
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "up" } });
    w.run(1000);
    const uint32_t jogMs = rig.regMovedMs;
    must("jog-up", r.code == 200 && rig.regPos > posBefore && jogMs >= 250 && jogMs <= 350, "+ on the page raises for 0.3 s", fmt("answer %d, the motor ran %u ms", r.code, jogMs));
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "down" } });
    w.run(1000);
    must("jog-down", r.code == 200 && fabs(rig.regPos - posBefore) < 0.01, "- lowers for 0.3 s: the valve is back where it was",
         fmt("answer %d, at %.3f of its travel, was %.3f", r.code, rig.regPos, posBefore));
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "wrong" }, { "dir", "up" } });
    must("jog-password", r.code == 403, "+ needs the module's password", fmt("answer %d", r.code));

    // the timer that ends a pulse lost in the middle of one (it should never happen): the loop ends the pulse a
    // moment late, and the events say so
    uint32_t movedWas = rig.regMovedMs;
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "up" } });
    w.run(100);
    int lost = 0;
    for (auto& t : m.dev.timers) if (t->on && !t->periodMs) { t->on = false; lost++; }
    w.run(2000);
    must("pulse-ended-by-the-loop", lost == 1 && rig.regMovedMs - movedWas >= 300 && rig.regMovedMs - movedWas <= 500 && contains(pageLog(m), "not ended by its timer"),
         "a pulse whose timer was lost is ended by the loop a moment later, and the events say so",
         fmt("timers lost: %d, the motor ran %u ms for a pulse of 300; events: %s", lost, rig.regMovedMs - movedWas, pageLog(m).c_str()));
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "down" } });
    w.run(1000);
    movedWas = rig.regMovedMs;
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "up" } });
    w.run(1000);
    must("pulse-timer-works-after", rig.regMovedMs - movedWas >= 250 && rig.regMovedMs - movedWas <= 350, "the next pulse ends by its timer again",
         fmt("the motor ran %u ms", rig.regMovedMs - movedWas));
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "down" } });
    w.run(1000);

    // automatic on: the rate comes to the target and stays
    r = saveRateControl(m, true);
    must("control-saved", r.code == 200, "the page switches automatic on", fmt("answer %d %s", r.code, r.body.c_str()));
    std::string seen;
    uint32_t turns = rig.regTurns;
    double worst = worstRate(w, m, 30000, 10000, 240, &seen);
    must("rate-reaches-target", fabs(worst - 240) <= 240 * 0.05, "from 196 L/ha the rate comes within 5 % of the 240 wanted and stays (the last 10 of 30 s)",
         fmt("%.0f L/ha at worst; was %.0f with the control off; each second: %s", worst, lhaOff, seen.c_str()));
    must("no-hunting", rig.regTurns - turns <= 2, "the valve does not swing: it turns back twice at most on the way", fmt("%u turns", rig.regTurns - turns));

    // faster, then slower: the pressure follows
    for (float kmh : { 10.0f, 6.0f })
    {
        w.aow.kmh = kmh;
        seen.clear();
        turns = rig.regTurns;
        worst = worstRate(w, m, 25000, 10000, 240, &seen);
        must(kmh > 8 ? "rate-follows-faster" : "rate-follows-slower", fabs(worst - 240) <= 240 * 0.05,
             fmt("at %.0f km/h the rate comes back within 5 %% of 240 and stays", kmh), fmt("%.0f L/ha at worst; each second: %s", worst, seen.c_str()));
        must(kmh > 8 ? "no-hunting-faster" : "no-hunting-slower", rig.regTurns - turns <= 2, "the valve turns back twice at most on the way", fmt("%u turns", rig.regTurns - turns));
    }
    w.aow.kmh = 8.0f;
    worstRate(w, m, 20000, 5000, 240);

    // half the boom closes: this pump holds its pressure, so nothing is to be corrected
    uint32_t moved = rig.regMovedMs;
    w.aow.sections = 0x07;
    seen.clear();
    worst = worstRate(w, m, 10000, 6000, 240, &seen);
    must("sections-close-rate-kept", fabs(worst - 240) <= 240 * 0.05 && rig.regMovedMs - moved <= 300, "with half the boom closed the rate stays and the valve hardly moves",
         fmt("%.0f L/ha at worst, the motor ran %u ms; each second: %s", worst, rig.regMovedMs - moved, seen.c_str()));

    // every section closed, then the program silent: the valve stands still
    w.aow.kmh = 12.0f;                              // the rate would be far off, were it judged
    w.aow.sections = 0;
    w.run(300);
    moved = rig.regMovedMs;
    w.run(15000);
    must("still-with-sections-closed", rig.regMovedMs == moved && m.status()["rc"]["state"].num() == 2, "with every section closed the valve stands still (waiting)",
         fmt("the motor ran %u ms, state %g: %s", rig.regMovedMs - moved, m.status()["rc"]["state"].num(), m.status()["rc"]["why"].str().c_str()));
    w.aow.sections = 0x3F;
    w.run(2500);
    w.aow.on = false;                               // the tablet off in the middle of a correction
    for (int i = 0; i < 6000 && m.status()["aog"]["link"].b; i++) w.run(1);
    w.run(100);
    moved = rig.regMovedMs;
    w.run(10000);
    must("still-with-program-silent", rig.regMovedMs == moved && !m.status()["aog"]["link"].b, "once the program counts as silent the valve stands still",
         fmt("the motor ran %u ms", rig.regMovedMs - moved));
    w.aow.on = true;
    w.aow.kmh = 8.0f;
    worst = worstRate(w, m, 30000, 10000, 240);
    must("rate-back-after-silence", fabs(worst - 240) <= 240 * 0.05, "with the program back the rate comes to the target again", fmt("%.0f L/ha at worst", worst));

    // What makes the control wait also cuts a pulse in its middle. On target at 8 km/h, then 12 km/h: the rate is far
    // off and the pulse a full second. 200 ms into it the stop comes, and the motor's time from there is counted.
    auto midPulse = [&](std::function<void()> stop, std::function<void()> back, uint32_t watchMs = 1200) {
        w.aow.kmh = 8.0f;
        worstRate(w, m, 20000, 5000, 240);
        w.aow.kmh = 12.0f;
        bool done = false;
        uint32_t run = 0, movedAtStop = 0;
        w.watchers.push_back([&]() {
            run = ((m.relays() >> 6) & 3) ? run + 1 : 0;
            if (run == 200 && !done) { done = true; movedAtStop = rig.regMovedMs; stop(); }
        });
        for (int i = 0; i < 8000 && !done; i++) w.run(1);
        w.run(watchMs);
        w.watchers.clear();
        const int after = done ? (int)(rig.regMovedMs - movedAtStop) : -1;
        w.run(3000);
        back();
        return after;
    };
    int after = midPulse([&]() { w.aow.sections = 0x07; }, [&]() { w.aow.sections = 0x3F; });
    must("pulse-cut-when-sections-change", after >= 0 && after <= 200, "half the boom closes in the middle of a pulse: the pulse is cut (it was judged for the whole boom)",
         fmt("the motor ran %d ms after the sections changed (-1: no pulse came)", after));
    after = midPulse([&]() { w.aow.kmh = 0.0f; }, [&]() { w.aow.kmh = 8.0f; });
    must("pulse-cut-when-stopping", after >= 0 && after <= 200, "the tractor stops in the middle of a pulse: the pulse is cut",
         fmt("the motor ran %d ms after the speed went to 0 (-1: no pulse came)", after));
    after = midPulse([&]() { rig.pumpOn = false; }, [&]() { rig.pumpOn = true; });
    must("pulse-cut-when-pump-stops", after >= 0 && after <= 100, "the pump stops in the middle of a pulse: the pulse is cut, the valve is not wound up",
         fmt("the motor ran %d ms after the pump stopped (-1: no pulse came)", after));
    after = midPulse([&]() { w.aow.on = false; }, [&]() { w.aow.on = true; }, 4000);
    must("pulse-cut-when-program-silent", after >= 0 && after <= 2150, "the tablet goes off in the middle of a pulse: no pulse goes past the moment the program counts as silent",
         fmt("the motor ran %d ms after the last message (-1: no pulse came)", after));
    w.aow.kmh = 8.0f;
    worstRate(w, m, 20000, 5000, 240);

    must("never-both-relays", rig.regBothMs == 0, "the valve's two relays are never on together", fmt("%u ms", rig.regBothMs));
    must("still-while-closed", rig.regMovedClosedMs <= 60, "the valve never moves with every section valve closed (a pulse is cut within 50 ms)", fmt("%u ms", rig.regMovedClosedMs));
    st = m.status();
    note("rate control", fmt("%g pulses, %.1f s up, %.1f s down", st["rc"]["pulses"].num(), st["rc"]["upMs"].num() / 1000, st["rc"]["downMs"].num() / 1000));

    // + and - are for setting the valve up, in the yard: they work with every section closed and the tablet off. The
    // Relays card shows the valve's relay on meanwhile. A program update that begins in the middle of a press stops it.
    saveRateControl(m, false);
    w.aow.sections = 0;
    w.aow.on = false;
    w.run(5000);
    movedWas = rig.regMovedMs;
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "up" } });
    w.run(100);
    const int bitsMid = (int)m.status()["out"]["bits"].num();
    w.run(900);
    const int bitsAfter = (int)m.status()["out"]["bits"].num();
    must("jog-works-standing", r.code == 200 && rig.regMovedMs - movedWas >= 250 && rig.regMovedMs - movedWas <= 350 && ((bitsMid >> 6) & 1) && !((bitsAfter >> 6) & 3),
         "+ moves the valve its 0.3 s with every section closed and the program silent, and the Relays card shows relay 7 on meanwhile",
         fmt("answer %d, the motor ran %u ms, relay bits %d in the middle and %d after", r.code, rig.regMovedMs - movedWas, bitsMid, bitsAfter));
    movedWas = rig.regMovedMs;
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "down" } });
    w.run(100);
    m.dev.updBegun = true;                          // a program upload begins (the loop would be held by it)
    m.loopStuck = true;
    w.run(400);
    m.loopStuck = false;
    m.dev.updBegun = false;
    must("jog-cut-by-update", r.code == 200 && rig.regMovedMs - movedWas >= 90 && rig.regMovedMs - movedWas <= 115, "a program update that begins in the middle of a press stops the valve at once, with the loop held by the upload",
         fmt("answer %d, the motor ran %u ms of the 300", r.code, rig.regMovedMs - movedWas));
    w.aow.on = true;
    w.run(3000);
    statusAlwaysJson(m);
}

// 0.10.34: the rate control's limits. It never raises at the maximum pressure, stops pushing a valve that is at its
// end, leaves the valve alone with the pump off, and a pulse ends on time with the loop held.
// The boom takes all 8 relays of the board (as on the sprayer this was made for): the valve's motor goes on a motor
// driver wired to the board's two valve pins, which the page offers as outputs 9 and 10.
SCENARIO(User::Careful, "sprayer-rate-control-all-relays", "uses all 8 relays for the boom and puts the regulating valve on a motor driver, on the board's two valve pins",
         { Board::SprayerX8 })
{
    World w;
    Module& m = readyModule(w, board);
    SprayerRig& rig = w.addRig(m);
    rig.regFitted = true;
    rig.regUpPin = 21;
    rig.regDownPin = 22;
    rig.regPos = (2.0f - rig.regMinBar) / (rig.regMaxBar - rig.regMinBar);         // left at 2 bar: 196 L/ha for the 240 wanted
    const auto low = [&](int pin) { return m.dev.mode[pin] == OUTPUT && m.dev.level[pin] == LOW; };
    must("valve-pins-low-from-start", low(21) && low(22), "the two valve pins are outputs at LOW from the start, valve or no valve",
         fmt("G21 mode %d level %d, G22 mode %d level %d", m.dev.mode[21], m.dev.level[21], m.dev.mode[22], m.dev.level[22]));
    w.aow.toolSections = 8;
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    Http r = m.http(HTTP_POST, "/api/spray", { { "pw", "agopengps" }, { "rate", "240" }, { "nzSp", "0.5" }, { "nzFl", "1.6" },
                                               { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
    must("spray-settings-saved", r.code == 200, "the page saves the spraying settings", fmt("answer %d %s", r.code, r.body.c_str()));
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);

    const Http got = m.http(HTTP_GET, "/api/settings");
    const Json& pins = got.json["valvePins"];
    must("page-offers-valve-pins", got.json["relays"].num() == 8 && pins.size() == 2 && pins[(size_t)0].num() == 21 && pins[(size_t)1].num() == 22,
         "the settings name the board's 8 relays and its valve pins G21 and G22 for the page's lists", fmt("relays %g, %zu valve pins", got.json["relays"].num(), pins.size()));

    r = saveRateControl(m, false, 9, 8);
    must("relay-and-pin-refused", r.code == 400, "one valve pin with one relay is refused", fmt("answer %d %s", r.code, r.body.c_str()));
    r = saveRateControl(m, false, 9, 11);
    must("no-third-pin", r.code == 400, "an output after the two valve pins is refused", fmt("answer %d %s", r.code, r.body.c_str()));
    r = saveRateControl(m, false, 9, 10);
    must("valve-on-pins-saved", r.code == 200, "the page saves the valve on the two valve pins", fmt("answer %d %s", r.code, r.body.c_str()));

    // a page sends only what was changed on it: the rest stays as the module has it (a page left open put back an old maximum pressure)
    const Json was = m.http(HTTP_GET, "/api/settings").json;
    const auto others = [&](const char* changed, const char* to) {
        const Json now = m.http(HTTP_GET, "/api/settings").json;
        std::string bad;
        for (const char* k : { "rate", "nzSp", "nzFl", "nzBar", "pLow", "pHigh", "fTol", "rcOn", "rcUp", "rcDown", "rcBy", "rcBand", "rcGain", "rcTravel", "pmax", "pdiv", "sensors", "ppl" })
        {
            const double want = std::string(k) == changed ? atof(to) : was[k].num();
            if (fabs(now[k].num() - want) > 0.001) bad += fmt("%s is %g, not %g; ", k, now[k].num(), want);
        }
        return bad;
    };
    const struct { const char* url; const char* field; const char* setting; const char* to; const char* back; } one[] = {
        { "/api/spray", "pHigh", "pHigh", "5", "6" }, { "/api/rc", "gain", "rcGain", "7", "" }, { "/api/calib", "pdiv", "pdiv", "0.4", "" } };
    for (const auto& o : one)
    {
        r = m.http(HTTP_POST, o.url, { { "pw", "agopengps" }, { o.field, o.to } });
        const std::string bad = others(o.setting, o.to);
        must("rest-stays", r.code == 200 && bad.empty(), fmt("%s with one field changes that one and leaves the rest as it was", o.url), fmt("answer %d %s; %s", r.code, r.body.c_str(), bad.c_str()));
        m.http(HTTP_POST, o.url, { { "pw", "agopengps" }, { o.field, *o.back ? std::string(o.back) : fmt("%g", was[o.setting].num()) } });
        must("rest-stays-back", others("", "0").empty(), "and back to what it was", others("", "0"));
    }

    // + and - move it, and the 8 sections are still all the boom's
    const float posBefore = rig.regPos;
    r = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "up" } });
    w.run(1000);
    must("jog-up-on-pins", r.code == 200 && rig.regPos > posBefore && rig.regMovedMs >= 250 && rig.regMovedMs <= 350, "+ on the page raises for 0.3 s",
         fmt("answer %d, the motor ran %u ms", r.code, rig.regMovedMs));
    std::string bad;
    int wrong = driveAndCompare(w, m, first(8), rs, 5000, &bad);
    must("eight-sections-kept", wrong == 0, "relays 1 to 8 open with sections 1 to 8, as without a valve", bad);

    r = saveRateControl(m, true, 9, 10);
    must("control-saved", r.code == 200, "the page switches automatic on", fmt("answer %d %s", r.code, r.body.c_str()));
    std::string seen;
    const uint32_t turns = rig.regTurns;
    const double worst = worstRate(w, m, 30000, 10000, 240, &seen);
    must("rate-reaches-target", fabs(worst - 240) <= 240 * 0.05, "from 196 L/ha the rate comes within 5 % of the 240 wanted and stays (the last 10 of 30 s)",
         fmt("%.0f L/ha at worst; each second: %s", worst, seen.c_str()));
    must("no-hunting", rig.regTurns - turns <= 2, "the valve turns back twice at most on the way", fmt("%u turns", rig.regTurns - turns));
    wrong = driveAndCompare(w, m, 0xA5, rs, 3000, &bad);
    must("sections-follow-while-controlling", wrong == 0, "the relays follow the sections while the valve is being moved", bad);
    must("never-both", rig.regBothMs == 0, "the two valve pins are never HIGH together", fmt("%u ms", rig.regBothMs));

    // the power goes in the middle of a pulse and comes back: nothing moves until the rate is judged again
    w.aow.sections = first(8);
    w.aow.kmh = 12.0f;                              // far off the target: long pulses
    for (int i = 0; i < 3000 && !m.status()["rc"]["dir"].num(); i += 50) w.run(50);
    const bool moving = m.status()["rc"]["dir"].num() != 0;
    m.powerOff();
    const uint32_t moved = rig.regMovedMs;
    w.run(3000);
    m.powerOn();
    w.run(1500);
    must("still-through-a-power-cut", moving && rig.regMovedMs == moved && low(21) && low(22),
         "a power cut in the middle of a pulse stops the motor, and it stays stopped while the module starts",
         fmt("a pulse was %s under way; the motor ran %u ms more", moving ? "" : "not", rig.regMovedMs - moved));
    Json st = m.status();
    must("valve-kept-after-restart", st["rc"]["up"].num() == 9 && st["rc"]["down"].num() == 10 && st["rc"]["on"].num() == 1,
         "the valve on the valve pins and automatic on are kept through a restart", fmt("up %g, down %g, on %g", st["rc"]["up"].num(), st["rc"]["down"].num(), st["rc"]["on"].num()));
    statusAlwaysJson(m);
}

SCENARIO(User::Careful, "sprayer-rate-control-limits", "sprays with the rate control on where the target cannot be reached, with the pump off, and with the module busy in the middle of a pulse",
         sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board, 3.0f, 8.0f);     // this valve can give 8 bar; the page's maximum is 6
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);
    Http r = saveRateControl(m, true);
    must("control-saved", r.code == 200, "the page switches automatic on", fmt("answer %d %s", r.code, r.body.c_str()));
    driveAndCompare(w, m, first(6), rs, 15000);

    // 14 km/h needs 9.2 bar: it raises to the maximum and no further
    const uint64_t fromFast = w.now();
    w.aow.kmh = 14.0f;
    float top = 0;
    w.watchers.push_back([&]() { top = std::max(top, rig.bar); });
    w.run(40000);
    w.watchers.clear();
    Json st = m.status();
    must("stops-at-maximum-pressure", top <= 6.05f && top >= 5.6f && st["rc"]["state"].num() == 6,
         "with a target that needs 9.2 bar it raises to the 6 bar maximum and no further, and says so",
         fmt("%.2f bar at most, state %g, events: %s", top, st["rc"]["state"].num(), pageLog(m).c_str()));
    chk::tell("maximum-pressure-told", contains(screenMessages(w, fromFast), "rate low at the maximum pressure, slow down"), "AgOpenWeb's screen says to slow down",
         screenMessages(w, fromFast).empty() ? "(nothing on the screen)" : screenMessages(w, fromFast));
    uint32_t moved = rig.regMovedMs;
    w.run(15000);
    must("still-at-maximum-pressure", rig.regMovedMs - moved <= 200, "at the maximum it stands still", fmt("the motor ran %u ms in 15 s", rig.regMovedMs - moved));

    // the pump off with the sections open: the valve is left where it is
    w.aow.kmh = 8.0f;
    w.run(30000);
    rig.pumpOn = false;
    w.run(2500);
    moved = rig.regMovedMs;
    w.run(20000);
    st = m.status();
    must("still-with-pump-off", rig.regMovedMs == moved && st["rc"]["state"].num() == 2 && contains(st["rc"]["why"].str(), "pump"),
         "with the pump off the valve is not wound up", fmt("the motor ran %u ms, state %g: %s", rig.regMovedMs - moved, st["rc"]["state"].num(), st["rc"]["why"].str().c_str()));
    rig.pumpOn = true;
    w.run(20000);

    // the module busy for 3 s from the middle of a long pulse: the pulse still ends on time
    w.aow.kmh = 12.0f;                              // far off: pulses of a full second
    bool held = false;
    uint32_t longest = 0, run = 0;
    w.watchers.push_back([&]() {
        const bool on = (m.relays() >> 6) & 3;
        run = on ? run + 1 : 0;
        longest = std::max(longest, run);
        if (on && run == 200 && !held) { held = true; m.loopStuck = true; }
    });
    w.run(1500);
    for (int i = 0; i < 3000 && !held; i++) w.run(1);
    w.run(3000);
    const bool onAtEnd = (m.relays() >> 6) & 3;
    m.loopStuck = false;
    w.watchers.clear();
    must("pulse-ends-with-loop-held", held && !onAtEnd && longest <= 1010, "a pulse ends on time while the module is busy for 3 s",
         fmt("held: %s, the longest pulse %u ms, a relay still on after 3 s: %s", held ? "yes" : "no", longest, onAtEnd ? "yes" : "no"));
    w.aow.kmh = 8.0f;
    w.run(20000);

    // a valve quicker than the page was told (2 s end to end, not 7) and the module busy from the start of a pulse up:
    // a full pulse would take the pressure from 3 to 6.7 bar. It is cut at the maximum all the same.
    rig.regTravelS = 2.0f;
    w.aow.kmh = 14.0f;
    held = false;
    bool upWas = false;
    float heldFrom = 0, heldTop = 0;
    w.watchers.push_back([&]() {
        const bool up = (m.relays() >> 6) & 1;
        if (up && !upWas && !held) { held = true; heldFrom = rig.bar; m.loopStuck = true; }
        upWas = up;
        if (held) heldTop = std::max(heldTop, rig.bar);
    });
    for (int i = 0; i < 20000 && !held; i++) w.run(1);
    w.run(2000);
    const bool upAtEnd = (m.relays() >> 6) & 1;
    m.loopStuck = false;
    w.watchers.clear();
    must("pulse-cut-at-maximum-with-loop-held", held && !upAtEnd && heldTop > 5.0f && heldTop <= 6.05f,
         "a pulse up is cut at the maximum pressure while the module is busy, with a valve quicker than the page was told",
         fmt("held: %s, from %.2f bar it went to %.2f bar (the maximum is 6)", held ? "yes" : "no", heldFrom, heldTop));
    rig.regTravelS = 7.0f;
    w.aow.kmh = 8.0f;
    w.run(30000);

    // a pump that gives 4 bar at most and a target that needs 4.7: the valve goes to its end, and the pushing stops
    rig.regMaxBar = 4.0f;
    w.aow.sections = 0;
    w.run(3000);
    w.aow.sections = 0x3F;
    w.aow.kmh = 10.0f;
    const uint64_t from = w.now();
    w.run(110000);
    st = m.status();
    const std::string screen = screenMessages(w, from);
    must("valve-at-its-end-told", st["rc"]["state"].num() == 8 && contains(screen, "rate valve at its end"), "a valve at its end with the rate still low is said on the page and on AgOpenWeb's screen",
         fmt("state %g; screen: %s", st["rc"]["state"].num(), screen.empty() ? "(nothing)" : screen.c_str()));
    moved = rig.regMovedMs;
    w.run(20000);
    must("valve-at-its-end-left", rig.regMovedMs == moved, "and it is not pushed any more", fmt("the motor ran %u ms in 20 s", rig.regMovedMs - moved));
    must("never-both-relays", rig.regBothMs == 0, "the valve's two relays are never on together", fmt("%u ms", rig.regBothMs));

    // the chip gives no timer for the pressure reads (it should never happen): with the loop held nothing would cut a
    // pulse at the maximum pressure, so the valve is left alone, by the control and by + and -
    rig.regMaxBar = 8.0f;
    m.dev.timerFailName = "pressure peak";
    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.run(8000);
    moved = rig.regMovedMs;
    w.aow.kmh = 12.0f;
    w.run(15000);
    st = m.status();
    const Http jog = m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "up" } });
    w.run(1000);
    must("left-alone-without-pressure-timer", rig.regMovedMs == moved && st["rc"]["state"].num() == 2 && contains(st["rc"]["why"].str(), "timer") && jog.code != 200,
         "without a timer for the pressure reads the valve is not moved, and the page says why",
         fmt("the motor ran %u ms, state %g: %s; + answered %d %s", rig.regMovedMs - moved, st["rc"]["state"].num(), st["rc"]["why"].str().c_str(), jog.code, jog.body.c_str()));
    m.dev.timerFailName.clear();
    statusAlwaysJson(m);
}

// 0.10.45: the sections closed and open again within a second, and pulses the tractor's speed cuts short one after another
SCENARIO(User::Careful, "sprayer-rate-control-cut-short", "sprays with the rate control on; the master goes off and on again in half a second, then the speed drops out for a moment again and again",
         sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board, 3.0f, 8.0f);
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);
    const Http r = saveRateControl(m, true);
    must("control-saved", r.code == 200, "the page switches automatic on", fmt("answer %d %s", r.code, r.body.c_str()));
    driveAndCompare(w, m, first(6), rs, 15000);

    // Off and on again in 0.5 s, at every place in the module's second, with the rate off the target: no pulse until the flow has
    // had 2 s to settle. (Counted from when they opened; the module looks once a second.)
    auto moving = [&]() { return ((m.relays() >> 6) & 3) != 0; };
    uint32_t soonest = 99999;
    for (int k = 0; k < 10; k++)
    {
        w.aow.kmh = k & 1 ? 6.0f : 10.0f;
        w.aow.sections = 0;
        w.run(500);
        w.aow.sections = 0x3F;
        uint32_t ms = 0;
        while (ms < 4000 && !moving()) { w.run(1); ms++; }
        soonest = std::min(soonest, ms);
        w.run(4000 + 100 * k);
    }
    must("settled-after-a-short-close", soonest >= 1900, "after the sections were closed for half a second it waits 2 s before it moves the valve", fmt("%u ms after they opened", soonest));

    // The speed gone 50 ms into each pulse up: the motor has run for a second in all, not to the valve's end (7 s)
    rig.regPos = 0;
    w.aow.kmh = 12.0f;
    uint32_t cuts = 0;
    bool atEnd = false;
    for (int i = 0; i < 90000 && cuts < 20 && !atEnd; i++)
    {
        w.run(1);
        if (!((m.relays() >> 6) & 1)) continue;
        w.run(50);
        w.aow.kmh = 0;
        w.run(250);
        w.aow.kmh = 12.0f;
        w.run(150);
        cuts++;
        rig.regPos = 0;                         // (the pressure as it was: it goes on raising)
        atEnd = m.status()["rc"]["state"].num() == 8;
    }
    must("cut-pulses-not-its-end", cuts >= 20 && !atEnd, "twenty pulses cut short are not the valve at its end", fmt("%u pulses, said to be at its end: %s", cuts, atEnd ? "yes" : "no"));

    // The same with the pulses cut by the maximum pressure (6 bar), by the chip's timer and not by the loop: a knock in the hose
    w.aow.kmh = 0;
    rig.regPos = 0.1f;
    w.run(5000);                                // (the flow settled where every pulse starts from)
    w.aow.kmh = 12.0f;
    cuts = 0;
    atEnd = false;
    for (int i = 0; i < 90000 && cuts < 20 && !atEnd; i++)
    {
        w.run(1);
        if (!((m.relays() >> 6) & 1)) continue;
        w.run(50);
        rig.spike(6.5f, 60);
        w.run(200);
        cuts++;
        rig.regPos = 0.1f;
        atEnd = m.status()["rc"]["state"].num() == 8;
    }
    must("knocks-not-its-end", cuts >= 20 && !atEnd, "nor twenty cut by a knock of the pressure", fmt("%u pulses, said to be at its end: %s, state %g %s, %.1f bar", cuts, atEnd ? "yes" : "no",
         m.status()["rc"]["state"].num(), m.status()["rc"]["why"].str().c_str(), rig.bar));
    statusAlwaysJson(m);
}

// The operator's own hand on the rate control while it works: - pressed while it raises, and other nozzles typed in while it lowers
SCENARIO(User::Careful, "sprayer-rate-control-by-hand", "presses - on the page while the rate control raises, then types in bigger nozzles while it lowers", sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board, 3.0f, 8.0f);
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);
    must("control-saved", saveRateControl(m, true).code == 200, "the page switches automatic on");
    driveAndCompare(w, m, first(6), rs, 10000);
    w.aow.kmh = 12.0f;
    uint32_t shortest = 9999, up = 0;
    for (int k = 0; k < 20; k++)
    {
        rig.regPos = 0.2f;                                  // it has much to raise
        w.run(3000 + 53 * k);                               // the press at every place in the module's second
        m.http(HTTP_POST, "/api/rc/move", { { "pw", "agopengps" }, { "dir", "down" } });
        uint32_t ms = 0;
        for (; ms < 400 && ((m.relays() >> 7) & 1); ms++) { w.run(1); up += (m.relays() >> 6) & 1 && ms < 290; }
        shortest = std::min(shortest, ms);
    }
    must("press-whole", shortest >= 290 && !up, "each press of - lowers for its 0.3 s, whatever the control wants", fmt("the shortest ran %u ms", shortest));

    // by the pressure, lowering for 3 s, then the nozzles' flow doubled on the page
    must("by-pressure", saveRateControl(m, true, 7, 8, 1, 2).code == 200, "the page sets it to follow the pressure, slowly");
    rig.regPos = 0.6f;
    w.aow.kmh = 5.0f;
    const uint32_t was = rig.regMovedMs;
    for (int i = 0; i < 60000 && rig.regMovedMs - was < 2600; i++) w.run(1);
    const double lowered = m.status()["rc"]["state"].num();
    m.http(HTTP_POST, "/api/spray", { { "pw", "agopengps" }, { "rate", "240" }, { "nzSp", "0.5" }, { "nzFl", "3.2" }, { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
    w.run(6000);
    must("nozzles-typed", !contains(pageLog(m), "swap the valve") && m.status()["rc"]["state"].num() != 10, "bigger nozzles typed in are not the valve going the wrong way",
         fmt("state %g then %g, the motor had run %u ms; %s", lowered, m.status()["rc"]["state"].num(), rig.regMovedMs - was, pageLog(m).c_str()));
    statusAlwaysJson(m);
}

// Found by CodeRabbit: the flow by the old pulses per litre was the one the next second was judged against
SCENARIO(User::Careful, "sprayer-calibration-while-lowering", "types the flow meter's new pulses per litre while the rate control lowers by it", sprayerBoards())
{
    int wrong = 0;
    bool saved = true;
    std::string seen;
    for (int k = 0; k < 20; k++)                            // at every tenth of two of the module's seconds (it looks at every other one)
    {
        World w;
        Module& m = valveSprayer(w, board, 3.0f, 8.0f);
        SprayerRig& rig = *w.rig;
        saveRateControl(m, true, 7, 8, 0, 1);               // by the flow, slowly
        driveAndCompare(w, m, first(6), inARow(m.bi.relays, 1, 6), 10000);
        w.aow.kmh = 10.0f;                                  // up to 4.7 bar, so that the 2 s of lowering it is judged
        w.run(30000);                                       // after end well above the minimum pressure
        w.aow.kmh = 5.0f;                                   // slower: much to lower
        const uint32_t was = rig.regMovedMs;
        for (int i = 0; i < 20000 && rig.regMovedMs - was < 300; i++) w.run(1);
        w.run(100 * k);
        const int code = m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", "3" }, { "ppl", "225" }, { "pmax", "10" }, { "pdiv", "0.5" } }).code;
        saved = saved && code == 200;                       // it reads twice the flow from here on
        w.run(9000);
        const bool swapped = contains(pageLog(m), "swap the valve");
        wrong += swapped;
        seen += fmt("%d:%g%s ", k, m.status()["rc"]["state"].num(), swapped ? "!" : "");
        if (k == 19) statusAlwaysJson(m);
    }
    must("calibration-saved", saved, "the page saves the new pulses per litre");
    must("not-wrong-way", wrong == 0, "twice the flow read by the new value is not the valve going the wrong way", seen);
}

// Found by CodeRabbit: the save writes flash first, and the relay that was a section's stayed on for as long
SCENARIO(User::Careful, "sprayer-valve-on-a-section-s-relay", "gives the regulating valve two relays, one of them a section's that is open", sprayerBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.startup();
    driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 2000);
    must("open", ((m.relays() >> 6) & 3) == 3, "sections 7 and 8 are open");
    int writes = 0, on = 0;
    m.dev.atFlashWrite = [&] { writes++; on += ((m.relays() >> 6) & 3) != 0; };
    Http r = saveRateControl(m, false);
    m.dev.atFlashWrite = nullptr;
    must("saved", r.code == 200 && writes > 0, "the page saves the valve's two relays", fmt("answer %d, %d writes", r.code, writes));
    must("at-rest", on == 0, "both are off before the save is written", fmt("on at %d of %d writes", on, writes));
}

// Found by CodeRabbit: the relays' timer closes the sections with the loop held up, and nobody ended the count
SCENARIO(User::Careful, "sprayer-litres-with-the-loop-held", "closes every section while a slow browser holds the module up for 12 s, and water runs back through the meter", sprayerBoards())
{
    double added[2] = { 0, 0 };
    for (int held = 0; held < 2; held++)
    {
        World w;
        Module& m = carefulSprayer(w, board);
        driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 5000);
        w.rig->backflowLpm = 60;
        const double before = m.status()["spr"]["total"].num();
        w.aow.on = false;                                   // (the program is gone: closed within 2 s either way)
        m.loopStuck = held;
        w.run(12000);
        m.loopStuck = false;
        w.run(3000);
        added[held] = m.status()["spr"]["total"].num() - before;
    }
    must("same-litres", fabs(added[1] - added[0]) < 1.5, "the litres applied are those of a module that was not held up", fmt("%.1f L held up, %.1f L not", added[1], added[0]));
}

// The rate followed by the flow meter, and the pressure sensor's plug comes off: nothing would stop the valve at the
// maximum pressure, so it stands still until the sensor is back.
SCENARIO(User::Careful, "sprayer-rate-control-pressure-sensor-off", "sprays with the rate control on by the flow meter when the pressure sensor's plug comes off, and speeds up",
         sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board, 3.0f, 8.0f);     // this valve can give 8 bar; the page's maximum is 6
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);
    Http r = saveRateControl(m, true);
    must("control-saved", r.code == 200, "the page switches automatic on", fmt("answer %d %s", r.code, r.body.c_str()));
    driveAndCompare(w, m, first(6), rs, 15000);

    rig.pressureFitted = false;
    w.run(3000);
    float top = 0;
    w.watchers.push_back([&]() { top = std::max(top, rig.bar); });
    w.aow.kmh = 14.0f;                                  // needs 9.2 bar
    w.run(40000);
    w.watchers.clear();
    Json st = m.status();
    must("no-raise-without-its-pressure", top <= 6.05f, "with its pressure sensor off the valve is not taken past the 6 bar maximum",
         fmt("%.2f bar at most, state %g: %s", top, st["rc"]["state"].num(), st["rc"]["why"].str().c_str()));
    must("sensor-off-said", st["rc"]["state"].num() == 2 && contains(st["rc"]["why"].str(), "unplugged"), "the page says why it waits",
         fmt("state %g: %s", st["rc"]["state"].num(), st["rc"]["why"].str().c_str()));

    rig.pressureFitted = true;
    w.aow.kmh = 10.0f;
    const uint32_t moved = rig.regMovedMs;
    w.run(20000);
    st = m.status();
    must("goes-on-with-the-sensor-back", rig.regMovedMs > moved && st["rc"]["state"].num() != 2, "with the sensor back it goes on by itself",
         fmt("the motor ran %u ms, state %g: %s", rig.regMovedMs - moved, st["rc"]["state"].num(), st["rc"]["why"].str().c_str()));
    statusAlwaysJson(m);
}

// 0.10.34: the tank runs empty with the rate control on. The pump gives less and less, the control raises, the flow
// keeps falling: it must not wind the valve to its end (full pressure when the tank is filled and the pump starts).
SCENARIO(User::Careful, "sprayer-rate-control-tank-empty", "sprays with the rate control on until the tank is empty, fills it and sprays on", sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board);
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);
    Http r = saveRateControl(m, true);
    must("control-saved", r.code == 200, "the page switches automatic on", fmt("answer %d %s", r.code, r.body.c_str()));
    driveAndCompare(w, m, first(6), rs, 15000);
    const float posBefore = rig.regPos;
    const uint64_t from = w.now();
    for (int i = 0; i < 80; i++) { rig.pumpPart = 1.0f - i * 0.01f; w.run(100); }    // 8 s: down to 20 % of the pressure
    w.run(20000);
    Json st = m.status();
    const std::string screen = screenMessages(w, from);
    must("tank-empty-valve-not-wound-up", rig.regPos - posBefore < 0.45f && rig.regPos < 0.95f, "the valve is not wound to its end while the tank runs empty",
         fmt("from %.2f to %.2f of its travel; state %g %s", posBefore, rig.regPos, st["rc"]["state"].num(), st["rc"]["why"].str().c_str()));
    chk::tell("tank-empty-told", contains(screen, "flow falls while raising"), "AgOpenWeb's screen says the flow falls while the valve raises", screen.empty() ? "(nothing)" : screen);
    const uint32_t moved = rig.regMovedMs;
    w.run(20000);
    must("tank-empty-still", rig.regMovedMs == moved, "and the valve stands still while there is no pressure", fmt("the motor ran %u ms", rig.regMovedMs - moved));

    // the tank filled, the sections closed and opened: it sprays on at the target
    w.aow.sections = 0;
    w.run(5000);
    rig.pumpPart = 1.0f;
    w.aow.sections = 0x3F;
    std::string seen;
    const double worst = worstRate(w, m, 40000, 10000, 240, &seen);
    must("tank-filled-rate-back", fabs(worst - 240) <= 240 * 0.05, "with the tank filled the rate comes back to the target", fmt("%.0f L/ha at worst; each second: %s", worst, seen.c_str()));
    statusAlwaysJson(m);
}

SCENARIO(User::Careful, "sprayer-litres-kept", "sprays; the module restarts by itself (voltage drop), the power is cut mid-job, then a new tank",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    const double tenSeconds = 76.8 * 10 / 60;   // the litres of the longest wait between two saves (76.8 L/min sprayed)
    driveAndCompare(w, m, first(8), rs, 20000);
    const double first20 = m.status()["spr"]["total"].num();
    must("litres-counted", fabs(first20 - 76.8 * 20 / 60) < 3, "20 s of spraying counts about 25.6 L", fmt("%.1f L", first20));

    // the supply voltage drops while spraying: the chip resets by itself
    uint64_t from = w.now();
    m.resetBy(ESP_RST_BROWNOUT);
    w.run(3000);
    Json s = m.status();
    double now = s["spr"]["total"].num();
    must("kept-after-brownout", now >= first20 - tenSeconds - 1.5 && now <= first20 + 4,
         "the litres applied survive a restart by itself (10 s of spraying lost at most)", fmt("%.1f L before, %.1f L after", first20, now));
    must("start-brownout", contains(s["start"].str(), "brownout") && s["startBad"].num() == 1, "the Module tab says the module restarted on a voltage drop",
         s["start"].str());
    must("log-brownout", contains(pageLog(m), "start: supply voltage dropped"), "the events say why the module started", pageLog(m));
    must("screen-brownout", contains(screenMessages(w, from), "restarted: supply voltage dropped"),
         "AgOpenWeb's screen says the module restarted on a voltage drop", screenMessages(w, from));

    // the power is cut in the middle of the work (a loose wire, a fuse): a power on while the program asks for sections
    driveAndCompare(w, m, first(8), rs, 12000);
    const double beforeCut = m.status()["spr"]["total"].num();
    from = w.now();
    m.powerOff();
    w.run(500);
    m.powerOn();
    w.run(3000);
    s = m.status();
    now = s["spr"]["total"].num();
    must("kept-after-power-cut", now >= beforeCut - tenSeconds - 1.5 && now <= beforeCut + 4,
         "the litres applied survive a power cut (10 s of spraying lost at most)", fmt("%.1f L before, %.1f L after", beforeCut, now));
    must("screen-power-cut", contains(screenMessages(w, from), "power cut"), "AgOpenWeb's screen says the power was cut while spraying",
         screenMessages(w, from));
    must("start-power-cut", s["startBad"].num() == 1, "the Module tab shows that start in red", s["start"].str());

    // a new tank: sections off, "Total back to 0", then a restart from the page: it stays at 0, and nothing on the screen
    driveAndCompare(w, m, 0, rs, 3000);
    Http r = m.http(HTTP_POST, "/api/total", { { "pw", "agopengps" } });
    must("total-to-0", r.code == 200 && m.status()["spr"]["total"].num() == 0, "Total back to 0 sets 0", fmt("answer %d", r.code));
    from = w.now();
    m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } });
    w.run(3000);
    s = m.status();
    must("zero-kept", s["spr"]["total"].num() == 0, "the 0 survives the restart (the old litres do not come back)", fmt("%.1f L", s["spr"]["total"].num()));
    must("start-asked", s["start"].str() == "restart asked" && s["startBad"].num() == 0, "a restart from the page is not shown as a fault",
         s["start"].str());
    must("screen-quiet-asked", screenMessages(w, from).empty(), "nothing on AgOpenWeb's screen for a restart asked for", screenMessages(w, from));

    // the start of the day: power on with every section off
    driveAndCompare(w, m, first(8), rs, 5000);
    driveAndCompare(w, m, 0, rs, 15000);
    const double evening = m.status()["spr"]["total"].num();
    m.powerOff();
    w.run(60000);
    from = w.now();
    m.powerOn();
    w.run(3000);
    s = m.status();
    must("kept-overnight", fabs(s["spr"]["total"].num() - evening) < 0.05, "the litres of the day before are still there in the morning",
         fmt("%.2f L in the evening, %.2f L in the morning", evening, s["spr"]["total"].num()));
    must("start-power-on", s["start"].str() == "power on" && s["startBad"].num() == 0, "a power on at the start of the day is not a fault", s["start"].str());
    must("screen-quiet-power-on", screenMessages(w, from).empty(), "nothing on AgOpenWeb's screen at the start of the day", screenMessages(w, from));
    statusAlwaysJson(m);
}

// The flow meter test (zSensorTest.ino). The page's pulses per litre came from estimates of the tank (424) and the meter
// really gives 450. A test with every section open and the litres measured typed in gives 450; it is put in use only
// when asked, and every test is kept through a power cut. The test counts with the sections closed too, and "Total back
// to 0" in the middle changes nothing.
SCENARIO(User::Careful, "sprayer-flow-test", "has 424 pulses per litre from an estimate; runs the flow meter test, keeps one result and uses the next",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    auto test = [&](const std::string& what, std::map<std::string, std::string> more = {}) {
        more["pw"] = "agopengps";
        more["do"] = what;
        return m.http(HTTP_POST, "/api/flowtest", more);
    };
    Http r = m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "ppl", "424" }, { "pmax", "10" }, { "pdiv", "0.5" }, { "sensors", "3" } });
    must("estimate-saved", r.code == 200 && m.status()["cal"]["ppl"].num() == 424, "the page saves 424 pulses per litre", fmt("answer %d", r.code));

    must("flow-test-password", m.http(HTTP_POST, "/api/flowtest", { { "pw", "wrong" }, { "do", "start" } }).code == 403,
         "the flow meter test asks for the password");
    must("flow-test-nothing-yet", test("stop").code == 400 && test("save", { { "litres", "10" } }).code == 400 && test("cancel").code == 400
         && test("").code == 400, "with no test started there is nothing to stop, save or cancel");

    // 60 s with every section open ("Total back to 0" in the middle), then 5 s with the sections closed and water running back
    r = test("start", { { "at", "2026-12-05 14:30" } });
    must("flow-test-started", r.code == 200 && m.status()["ft"]["run"].num() == 1, "Start begins a test", fmt("answer %d %s", r.code, r.body.c_str()));
    must("flow-test-one-at-a-time", test("start").code == 400 && test("save", { { "litres", "10" } }).code == 400,
         "a second Start, or a Save, is refused while a test runs");
    // the Sensors card while the test runs: another pulses per litre is refused (the test counts under one value), the
    // card saved with the value in use, or with none (as the page sends it when that field was not changed), is taken
    const std::map<std::string, std::string> card = { { "pw", "agopengps" }, { "pmax", "10" }, { "pdiv", "0.5" }, { "sensors", "3" } };
    auto cardWith = [&](const std::string& ppl) { auto c = card; c["ppl"] = ppl; return c; };
    r = m.http(HTTP_POST, "/api/calib", cardWith("500"));
    must("flow-test-value-held", r.code == 400 && m.status()["cal"]["ppl"].num() == 424 && m.status()["ft"]["run"].num() == 1
         && m.http(HTTP_POST, "/api/calib", cardWith("424")).code == 200 && m.http(HTTP_POST, "/api/calib", card).code == 200
         && m.status()["cal"]["ppl"].num() == 424 && m.status()["ft"]["run"].num() == 1,
         "while a test runs the pulses per litre can't be changed in the Sensors card; the card's other settings can be saved",
         fmt("answer %d %s, %.1f in use", r.code, r.body.c_str(), m.status()["cal"]["ppl"].num()));
    driveAndCompare(w, m, first(8), rs, 30000);
    m.http(HTTP_POST, "/api/total", { { "pw", "agopengps" } });
    driveAndCompare(w, m, first(8), rs, 30000);
    w.rig->backflowLpm = 6;
    driveAndCompare(w, m, 0, rs, 5000);
    w.rig->backflowLpm = 0;
    r = test("stop");
    Json s = m.status();
    const double pulses = s["ft"]["pulses"].num(), through = 76.8 + 6.0 * 5 / 60;   // the litres that went through the meter
    must("flow-test-counts-everything", r.code == 200 && s["ft"]["done"].num() == 1 && s["ft"]["run"].num() == 0
         && fabs(pulses - through * 450) < through * 450 * 0.02,
         "the test counts every pulse from Start to Stop: sections open or closed, through a Total back to 0",
         fmt("%.0f pulses, about %.0f went through", pulses, through * 450));
    must("flow-test-time-pressure", fabs(s["ft"]["s"].num() - 65) <= 2 && fabs(s["ft"]["bar"].num() - 3.0) < 0.3,
         "the test keeps how long it ran and the average pressure", fmt("%.0f s, %.2f bar", s["ft"]["s"].num(), s["ft"]["bar"].num()));
    w.run(3000);
    must("flow-test-stopped-stays", m.status()["ft"]["pulses"].num() == pulses, "after Stop the count no longer changes");

    must("flow-test-litres-checked", test("save").code == 400 && test("save", { { "litres", "0" } }).code == 400
         && test("save", { { "litres", "abc" } }).code == 400 && test("save", { { "litres", "-5" } }).code == 400
         && test("save", { { "litres", "0.1" } }).code == 400 && m.status()["ft"]["done"].num() == 1,
         "litres that are no number, 0, or that give an impossible value are refused, and the test still waits");
    r = test("save", { { "litres", "10" }, { "pulses", fmt("%.0f", pulses + 1) } });
    must("flow-test-another", r.code == 409 && m.status()["ft"]["done"].num() == 1, "the litres of another test (its pulses) are refused, and the test still waits",
         fmt("answer %d %s", r.code, r.body.c_str()));
    // measured by hand: the litres that went through (the rig's own flow and time, not the count), so the result must be
    // the pulses counted divided by them
    r = test("save", { { "litres", fmt("%.2f", through) }, { "use", "0" }, { "pulses", fmt("%.0f", pulses) } });
    s = m.status();
    must("flow-test-kept-not-used", r.code == 200 && fabs(r.json["ppl"].num() - pulses / through) < 0.06 && s["cal"]["ppl"].num() == 424
         && s["ft"]["kept"].num() == 1 && s["ft"]["tested"].num() == 0 && s["ft"]["done"].num() == 0 && r.json["ft"]["done"].num() == 0,
         "\"Keep the test only\" works out the pulses counted divided by the litres typed, keeps the test and leaves 424 in use",
         fmt("answer %d %s, %.0f pulses / %.2f L = %.1f, %.1f in use", r.code, r.body.c_str(), pulses, through, pulses / through, s["cal"]["ppl"].num()));

    // a test cancelled is not kept; a second test, used this time
    test("start", { { "at", "2026-12-05 14:40" } });
    driveAndCompare(w, m, first(8), rs, 3000);
    must("flow-test-cancelled", test("cancel").code == 200 && m.status()["ft"]["run"].num() == 0 && m.status()["ft"]["kept"].num() == 1,
         "Cancel drops the test running");
    test("start", { { "at", "2026-12-05 14:45" } });
    driveAndCompare(w, m, first(8), rs, 20000);
    test("stop");
    const double pulses2 = m.status()["ft"]["pulses"].num(), through2 = 76.8 * 20 / 60;    // 20 s at 76.8 L/min
    r = test("save", { { "litres", fmt("%.2f", through2) }, { "use", "1" } });
    driveAndCompare(w, m, first(8), rs, 3000);
    s = m.status();
    const double used = s["cal"]["ppl"].num();           // as the page shows it, with one decimal
    must("flow-test-used", r.code == 200 && fabs(used - pulses2 / through2) < 0.06 && fabs(r.json["ppl"].num() - used) < 0.01 && fabs(used - 450) < 450 * 0.03
         && s["ft"]["tested"].num() == 1 && fabs(s["spr"]["lpm"].num() - 76.8 * 450 / used) < 1,
         "\"Use this value\" puts the pulses counted divided by the litres typed in use (about the meter's 450), and the flow reads by it",
         fmt("answer %d, %.0f pulses / %.2f L = %.1f, %.1f pulses/L in use, %.1f L/min (76.8 sprayed)", r.code, pulses2, through2, pulses2 / through2, used, s["spr"]["lpm"].num()));
    must("flow-test-in-log", contains(pageLog(m), "now in use (was 424.0)"), "the events say the test's result and the value before", pageLog(m));

    // a power cut with a test running: that test is gone, the tests saved and the value in use are still there
    test("start", { { "at", "2026-12-05 14:50" } });
    driveAndCompare(w, m, first(8), rs, 2000);
    m.powerOff();
    w.run(500);
    m.powerOn();
    w.run(3000);
    s = m.status();
    Json kept = m.http(HTTP_GET, "/api/flowtests").json["tests"];
    must("flow-test-kept-through-power-cut", s["ft"]["run"].num() == 0 && s["ft"]["done"].num() == 0 && fabs(s["cal"]["ppl"].num() - 450) < 0.5
         && s["ft"]["tested"].num() == 1 && kept.size() == 2,
         "a power cut loses only the test that was running", fmt("%zu tests kept, %.1f pulses/L", kept.size(), s["cal"]["ppl"].num()));
    must("flow-test-list", kept.size() == 2 && kept[0]["at"].str() == "2026-12-05 14:45" && kept[0]["used"].num() == 1 && kept[0]["before"].num() == 424
         && kept[1]["at"].str() == "2026-12-05 14:30" && kept[1]["used"].num() == 0
         && fabs(kept[1]["ppl"].num() - pulses / through) < 0.06 && fabs(kept[0]["ppl"].num() - used) < 0.01
         && fabs(kept[1]["l"].num() - through) < 0.01 && kept[1]["pulses"].num() == pulses && fabs(kept[1]["bar"].num() - 3.0) < 0.3,
         "the list has both tests, the newest first, each with its time, pulses, litres, pressure, result and the value before");

    // ten are kept: nine more short ones push the oldest out
    for (int i = 0; i < 9; i++)
    {
        test("start", { { "at", fmt("2026-12-05 15:%02d", i) } });
        driveAndCompare(w, m, first(8), rs, 2000);
        test("stop");
        test("save", { { "litres", "2.50" }, { "use", "0" } });
    }
    kept = m.http(HTTP_GET, "/api/flowtests").json["tests"];
    must("flow-test-ten-kept", kept.size() == 10 && kept[0]["at"].str() == "2026-12-05 15:08" && kept[9]["at"].str() == "2026-12-05 14:45"
         && m.status()["ft"]["tested"].num() == 1, "the ten newest tests are kept", fmt("%zu kept, the oldest %s", kept.size(), kept.size() ? kept[kept.size() - 1]["at"].str().c_str() : "-"));

    // the Sensors card saved from a page that did not change the pulses per litre (it sends none): the test's value stays
    r = m.http(HTTP_POST, "/api/calib", card);
    s = m.status();
    must("flow-test-card-keeps-value", r.code == 200 && s["cal"]["ppl"].num() == used && s["ft"]["tested"].num() == 1,
         "the Sensors card saved without a pulses per litre keeps the flow meter test's value in use",
         fmt("answer %d, %.1f in use", r.code, s["cal"]["ppl"].num()));
    // a value typed there is not a test's, however near the test's it is; nor is the test's own number typed back
    m.http(HTTP_POST, "/api/calib", cardWith(fmt("%.2f", used + 0.04)));
    const bool near = m.status()["ft"]["tested"].num() == 0;
    m.http(HTTP_POST, "/api/calib", cardWith(fmt("%.1f", used)));
    const bool back = m.status()["ft"]["tested"].num() == 0;
    m.powerOff();
    w.run(500);
    m.powerOn();
    w.run(3000);
    must("flow-test-value-typed", near && back && m.status()["ft"]["tested"].num() == 0 && m.status()["cal"]["ppl"].num() == used,
         "a value typed by hand is not told as a test's: one 0.04 away from it, the test's own number typed back, after a restart too",
         fmt("0.04 away %s, typed back %s", near ? "not a test's" : "TOLD AS TESTED", back ? "not a test's" : "TOLD AS TESTED"));

    // the flow meter unticked: no test, and one running ends
    test("start");
    m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "pmax", "10" }, { "pdiv", "0.5" }, { "sensors", "1" } });
    w.run(2000);
    must("flow-test-needs-meter", m.status()["ft"]["run"].num() == 0 && test("start").code == 400,
         "with the flow meter not ticked as fitted a test running ends and none starts");
    statusAlwaysJson(m);
}

// "Use this value" writes to flash four times: the test as kept, the value in use, the value a test put in use, the test
// marked as used. Flash that refuses a write (worn, full), or the power going between two of them, must never leave a
// test told as used with another value in use, nor a value told as a test's that no test put there.
SCENARIO(User::Careful, "sprayer-flow-test-flash", "saves a flow meter test with \"Use this value\" while flash takes none, one, two or three of its four writes; restarts",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    auto test = [&](const std::string& what, std::map<std::string, std::string> more = {}) {
        more["pw"] = "agopengps";
        more["do"] = what;
        return m.http(HTTP_POST, "/api/flowtest", more);
    };
    // a first test, used: the state every refused save starts from
    test("start", { { "at", "2026-12-05 16:00" } });
    driveAndCompare(w, m, first(8), rs, 10000);
    test("stop");
    Http r = test("save", { { "litres", "12.80" }, { "use", "1" } });
    double inUse = m.status()["cal"]["ppl"].num();
    must("flash-first-test", r.code == 200 && m.status()["ft"]["tested"].num() == 1 && m.status()["ft"]["kept"].num() == 1,
         "a first test is saved and put in use", fmt("answer %d %s", r.code, r.body.c_str()));
    int kept = 1;
    bool tested = true;

    for (int writes = 0; writes <= 3; writes++)
    {
        const std::string n = fmt("%d", writes);
        test("start", { { "at", "2026-12-05 16:1" + n } });
        driveAndCompare(w, m, first(8), rs, 4000);
        test("stop");
        w.run(3000);                                        // nothing else of the program is about to write
        const double pulses = m.status()["ft"]["pulses"].num(), litres = 4.0 + writes;      // every test another value
        const double ppl = pulses / litres;
        m.dev.flashWritesLeft = writes;
        r = test("save", { { "litres", fmt("%.2f", litres) }, { "use", "1" } });
        m.dev.flashWritesLeft = -1;
        // what flash took: 0 nothing; 1 the test, kept; 2 the value in use as well; 3 that value told as a test's too
        if (writes >= 1) kept++;
        if (writes >= 2) { inUse = ppl; tested = writes >= 3; }
        auto holds = [&](const char* when) {
            const Json s = m.status();
            const Json list = m.http(HTTP_GET, "/api/flowtests").json["tests"];
            const bool waits = s["ft"]["done"].num() == 1;
            const bool ok = (int)list.size() == kept && fabs(s["cal"]["ppl"].num() - inUse) < 0.06 && (s["ft"]["tested"].num() == 1) == tested
                && (writes == 0 || (list[0]["at"].str() == "2026-12-05 16:1" + n && list[0]["used"].num() == 0 && fabs(list[0]["ppl"].num() - ppl) < 0.06));
            must("flash-refused-" + n + "-" + when, ok,
                 "after " + n + " of the four writes: " + (writes == 0 ? "nothing is kept" : writes == 1 ? "the test is kept as not used, the value in use is the old one"
                    : writes == 2 ? "the value is in use, not told as a test's, its test kept as not used" : "the value is in use and told as a test's, its test kept as not used")
                    + " (" + when + ")",
                 fmt("%zu kept (%d expected), %.1f in use (%.1f expected), tested %g (%d expected)%s", list.size(), kept, s["cal"]["ppl"].num(), inUse,
                     s["ft"]["tested"].num(), tested ? 1 : 0, list.size() ? fmt(", newest %s used %g", list[0]["at"].str().c_str(), list[0]["used"].num()).c_str() : ""));
            return waits;
        };
        const bool waits = holds("as answered");
        must("flash-refused-" + n + "-told", r.code == 500 && contains(r.body, "refused a write") && waits == (writes == 0)
             && contains(pageLog(m), "flash refused a write"),
             "the page is told that flash refused a write, never \"done\"; a test with nothing kept still waits for its save",
             fmt("answer %d %s, the test %s", r.code, r.body.c_str(), waits ? "still waits" : "no longer waits"));
        if (writes == 0)
        {
            // flash takes writes again: the same test saved again, kept only
            r = test("save", { { "litres", fmt("%.2f", litres) }, { "use", "0" } });
            kept++;
            must("flash-refused-0-again", r.code == 200 && m.status()["ft"]["kept"].num() == kept, "the test that still waited is saved at the next try",
                 fmt("answer %d %s", r.code, r.body.c_str()));
            continue;
        }
        m.powerOff();
        w.run(500);
        m.powerOn();
        w.run(3000);
        holds("after a restart");
    }
    statusAlwaysJson(m);
}

// With every section closed the flow meter still turns when the water runs back through it to the tank (the pump
// slowing with the hoses at 6-7 bar): on 22 Nov 2026 that added litres at the end of a job with nothing sprayed.
SCENARIO(User::Careful, "sprayer-litres-sections-closed", "sprays; closes every section and the water runs back through the flow meter for a minute; sprays again",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 20000);
    const double sprayed = m.status()["spr"]["total"].num();
    must("litres-counted", fabs(sprayed - 76.8 * 20 / 60) < 3, "20 s of spraying counts about 25.6 L", fmt("%.1f L", sprayed));

    driveAndCompare(w, m, 0, rs, 5000);
    Json s = m.status();
    const double closed = s["spr"]["total"].num();
    const double pulses = s["spr"]["pulses"].num();
    must("closing-counted", closed >= sprayed && closed - sprayed < 2.6, "the last second before the valves closed still counts, nothing after",
         fmt("%.1f L when they closed, %.1f L 5 s later", sprayed, closed));

    const uint64_t from = w.now();
    w.rig->backflowLpm = 6;
    driveAndCompare(w, m, 0, rs, 60000);
    s = m.status();
    must("backflow-not-applied", fabs(s["spr"]["total"].num() - closed) < 0.05, "a minute of water running back with every section closed adds no litres applied",
         fmt("%.2f L before, %.2f L after (6 L ran back through the meter)", closed, s["spr"]["total"].num()));
    must("backflow-pulses", s["spr"]["pulses"].num() - pulses > 6 * 450 * 0.9, "the flow meter's pulses still count it",
         fmt("%.0f pulses (about 2700 for 6 L)", s["spr"]["pulses"].num() - pulses));
    must("backflow-alarm", contains(screenMessages(w, from), "flow with the sections off"), "AgOpenWeb's screen says there is flow with the sections off",
         screenMessages(w, from));

    w.rig->backflowLpm = 0;
    driveAndCompare(w, m, first(8), rs, 10000);
    const double again = m.status()["spr"]["total"].num() - closed;
    must("counted-again", fabs(again - 76.8 * 10 / 60) < 2, "opened again, the litres count again (about 12.8 L in 10 s)", fmt("%.1f L", again));
    statusAlwaysJson(m);
}

// A restart by the watchdog says which watchdog, and what the module was doing just before: on 23 Nov 2026 the sprayer
// restarted by the watchdog on the tractor and said nothing more (0.10.17).
SCENARIO(User::Careful, "sprayer-restart-says-before", "sprays; the watchdog restarts the module twice (once after a flood of flow pulses), then a power cut",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 20000);

    // a task gets no time for 5 s: the task watchdog resets the chip while it sprays (the Wi-Fi task holds core 0)
    uint64_t from = w.now();
    snprintf(m.dev.coreTask[0], sizeof(m.dev.coreTask[0]), "wifi");
    m.resetBy(ESP_RST_TASK_WDT);
    m.dev.coreTask[0][0] = 0;
    w.run(3000);
    Json s = m.status();
    must("start-task-wdt", s["start"].str() == "watchdog: a task stuck" && s["startBad"].num() == 1,
         "the Module tab says which watchdog restarted the module", s["start"].str());
    must("screen-task-wdt", contains(screenMessages(w, from), "restarted: watchdog: a task stuck"),
         "AgOpenWeb's screen says which watchdog", screenMessages(w, from));
    Json b = s["before"];
    must("before-kept", b.type == Json::Object && b["up"].num() >= 19 && b["up"].num() <= 24 && b["flowPerS"].num() > 100
         && b["relays"].num() != 0 && !b["at"].str().empty(),
         "the module says what it was doing before: up about 21 s, spraying (flow pulses, relays on), where in its loop",
         fmt("up %g s, at '%s', flow %g/s, relays %g", b["up"].num(), b["at"].str().c_str(), b["flowPerS"].num(), b["relays"].num()));
    must("log-before", contains(pageLog(m), "before: up"), "the events say what it was doing before", pageLog(m));
    must("before-task", b["task0"].str() == "wifi" && b["task1"].str() == "loopTask"
         && contains(pageLog(m), "core 0 (Wi-Fi) on 'wifi'"),
         "the task watchdog says which task held each core: the Wi-Fi task on core 0, loop() on core 1",
         fmt("core 0 '%s', core 1 '%s'", b["task0"].str().c_str(), b["task1"].str().c_str()));

    // electrical noise on the meter's wire: a flood of pulses holds the chip in its interrupt, the interrupt watchdog resets it
    driveAndCompare(w, m, first(8), rs, 5000);
    {
        fake::Device* was = fake::cur;
        fake::cur = &m.dev;
        for (int i = 0; i < 200000; i++) m.dev.isr[35]();
        fake::cur = was;
    }
    m.resetBy(ESP_RST_INT_WDT);
    w.run(3000);
    s = m.status();
    b = s["before"];
    must("start-int-wdt", s["start"].str() == "watchdog: interrupts stuck", "the interrupt watchdog is named", s["start"].str());
    must("before-flood", b["flowAfter"].num() >= 200000 && b["up"].num() <= 9,
         "the flow pulses that came after the loop's last pass show the flood (and the time up is this start's)",
         fmt("%g pulses after the last pass, up %g s", b["flowAfter"].num(), b["up"].num()));
    must("before-no-task", b["task0"].str().empty() && b["task1"].str().empty(),
         "the interrupt watchdog names no task (only the task watchdog does)",
         fmt("core 0 '%s', core 1 '%s'", b["task0"].str().c_str(), b["task1"].str().c_str()));

    // the power is cut: RTC memory is gone, and a power on says nothing about before
    driveAndCompare(w, m, 0, rs, 3000);
    m.powerOff();
    w.run(500);
    m.powerOn();
    w.run(3000);
    s = m.status();
    must("before-none-power-on", s["before"].type == Json::Null && s["start"].str() == "power on",
         "after a power on there is nothing about before (the RTC memory went with the power)", s["start"].str());
    // a restart asked for: nothing either
    m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } });
    w.run(3000);
    s = m.status();
    must("before-none-asked", s["before"].type == Json::Null && s["start"].str() == "restart asked",
         "a restart asked for says nothing about before", s["start"].str());
    statusAlwaysJson(m);
}

// 0.10.20: when it restarted, how long before the relays had changed and whether core 0 was still idling; and the crash
// record the chip keeps in flash. On 23 Nov 2026 the sprayer restarted by "watchdog (other)" with its relays just off,
// which the task watchdog's names (0.10.19) do not cover.
SCENARIO(User::Careful, "sprayer-crash-record", "sprays; the chip resets as the sections go off, with the Wi-Fi side held and with its loop held; "
         "then the crash records of a crash, of an older program and a damaged one", sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 5000);
    Json s = m.status();
    must("crash-none", s["crash"].type == Json::Null, "a chip with no crash record says none (crash is null)", s["crash"].str());

    // the sections go off and the chip resets 30 ms after the relays let go (the supply dips as the coils let go)
    w.aow.sections = 0;
    const int offAfter = msUntilAllOff(w, m, 1000);
    w.run(30);
    m.resetBy(ESP_RST_WDT);
    w.run(3000);
    s = m.status();
    Json b = s["before"];
    must("before-relays-just-off", offAfter >= 0 && b["relays"].num() == 0 && b["relaysMs"].num() >= 25 && b["relaysMs"].num() <= 35,
         "the module says the relays went off about 30 ms before its last pass (relays 0, kept at the change, not at 1 Hz)",
         fmt("relays %g, last change %g ms before the last pass", b["relays"].num(), b["relaysMs"].num()));
    must("before-core0-with-loop", b["core0Ms"].type == Json::Number && std::fabs(b["core0Ms"].num()) <= 2,
         "core 0 was idling up to the loop's last pass: the whole chip stopped at once", fmt("core 0 idle %+g ms", b["core0Ms"].num()));
    must("log-relays-core0", contains(pageLog(m), "before: last relay change 3") && contains(pageLog(m), "core 0 idle +0 ms"),
         "the events say it too", pageLog(m));

    // the Wi-Fi side has no idle moment for 5 s: the task watchdog fires; core 0 was last idle 5 s before the last pass
    driveAndCompare(w, m, first(8), rs, 3000);
    m.core0Stuck = true;
    w.run(5000);
    snprintf(m.dev.coreTask[0], sizeof(m.dev.coreTask[0]), "tiT");
    m.resetBy(ESP_RST_TASK_WDT);
    m.dev.coreTask[0][0] = 0;
    w.run(3000);
    b = m.status()["before"];
    must("before-core0-held", b["core0Ms"].num() <= -4900 && b["core0Ms"].num() >= -5100 && b["task0"].str() == "tiT",
         "core 0 was last idle 5 s before the loop's last pass, and the watchdog names its task",
         fmt("core 0 idle %+g ms, task '%s'", b["core0Ms"].num(), b["task0"].str().c_str()));
    must("before-relays-on", b["relays"].num() != 0 && b["relaysMs"].num() >= 4900,
         "the relays were on and had not changed for over 5 s", fmt("relays %g, last change %g ms before", b["relays"].num(), b["relaysMs"].num()));

    // the loop stands still for 2 s while core 0 goes on idling, then the chip resets
    driveAndCompare(w, m, first(8), rs, 3000);
    m.loopStuck = true;
    w.run(2000);
    m.resetBy(ESP_RST_WDT);
    w.run(3000);
    b = m.status()["before"];
    must("before-loop-held", b["core0Ms"].num() >= 1900 && b["core0Ms"].num() <= 2100,
         "core 0 was idling 2 s after the loop's last pass: the loop alone stood still", fmt("core 0 idle %+g ms", b["core0Ms"].num()));

    // a crash by this program (the task watchdog's panic): the chip writes its record in flash
    driveAndCompare(w, m, first(8), rs, 2000);
    m.dev.crash.state = 1;
    m.dev.crash.task = "async_udp";
    m.dev.crash.reason = "Task watchdog got triggered.\nThe following tasks did not reset the watchdog in time:\n - IDLE0 (CPU 0)";
    m.dev.crash.prog = m.dev.appSha;
    m.dev.crash.pc = 0x400d1234;
    m.dev.crash.bt = { 0x400d1234, 0x400d5678, 0x400e9abc, 0x40081234, 0x4008aaaa, 0x4008bbbb };
    m.resetBy(ESP_RST_TASK_WDT);
    w.run(3000);
    s = m.status();
    Json c = s["crash"];
    must("crash-kept", c.type == Json::Object && c["new"].num() == 1 && c["damaged"].num() == 0 && c["task"].str() == "async_udp"
         && c["same"].num() == 1 && c["pc"].str() == "0x400d1234" && c["bt"].str().rfind("0x400d1234 0x400d5678 0x400e9abc", 0) == 0
         && c["prog"].str() == m.dev.appSha,
         "the report has the crash record: new, this program, the task, where and the calls that led there",
         fmt("new %g, task '%s', same %g, pc %s, bt %s", c["new"].num(), c["task"].str().c_str(), c["same"].num(),
             c["pc"].str().c_str(), c["bt"].str().c_str()));
    must("crash-why-one-line", c["why"].str().rfind("Task watchdog got triggered. The following tasks did not reset", 0) == 0
         && c["why"].str().find('\n') == std::string::npos,
         "the chip's reason is one line", c["why"].str());
    must("log-crash", contains(pageLog(m), "crash record, new: task 'async_udp' (this program), Task watchdog")
         && contains(pageLog(m), "crash record: at 0x400d1234, from 0x400d5678 0x400e9abc 0x40081234 0x4008aaaa"),
         "the events say the new record, and where", pageLog(m));
    must("page-crash-row", contains(m.http(HTTP_GET, "/").body, "id=\"crash\""), "the Firmware tab has a Crash record row", "");

    // a restart asked for: the record is still there, no longer new, and the events do not say it again
    m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } });
    w.run(3000);
    c = m.status()["crash"];
    must("crash-seen", c.type == Json::Object && c["new"].num() == 0 && c["task"].str() == "async_udp" && !contains(pageLog(m), "crash record"),
         "after another start the same record is kept, not new, and not in the events", fmt("new %g", c["new"].num()) + "\n" + pageLog(m));

    // a record an older program wrote, with no words: the exception's number
    m.dev.crash.prog = "0123abcde";
    m.dev.crash.task = "loopTask";
    m.dev.crash.reason.clear();
    m.resetBy(ESP_RST_PANIC);
    w.run(3000);
    c = m.status()["crash"];
    must("crash-older-program", c["new"].num() == 1 && c["same"].num() == 0 && c["prog"].str() == "0123abcde"
         && c["why"].str() == "exception 28 at address 0x00000000" && contains(pageLog(m), "(older program)"),
         "a record of another program says so, and the exception when it has no words",
         fmt("same %g, prog %s, why '%s'", c["same"].num(), c["prog"].str().c_str(), c["why"].str().c_str()));

    // the chip stopped while writing its record: damaged; a power cut keeps it (flash), not new then
    m.dev.crash.state = 2;
    m.resetBy(ESP_RST_WDT);
    w.run(3000);
    c = m.status()["crash"];
    must("crash-damaged", c["new"].num() == 1 && c["damaged"].num() == 1 && contains(pageLog(m), "crash record, new: damaged"),
         "a record whose check fails is told as damaged", fmt("new %g, damaged %g", c["new"].num(), c["damaged"].num()));
    m.powerOff();
    w.run(500);
    m.powerOn();
    w.run(3000);
    s = m.status();
    must("crash-after-power-on", s["crash"]["damaged"].num() == 1 && s["crash"]["new"].num() == 0 && s["before"].type == Json::Null,
         "a power cut keeps the crash record (flash), not new; the RTC record went with the power", s["crash"].str());
    statusAlwaysJson(m);
}

// 0.10.27: on 4 Dec 2026 the sprayer restarted twice by "watchdog (other)", "at the web page", 44 flow pulses after the
// loop's last pass with pulses at 2 Hz before, no crash record, back on the network in a few seconds. The loop was resting
// in the web server's 1 ms wait, and the chip's own code (9: a restart that did not get going in 1 s) tells a power dip
// from a crash or a restart asked for.
SCENARIO(User::Careful, "sprayer-power-dip", "sprays; closes the sections; a burst of noise on the flow wire as the supply dips, the chip "
         "restarts and is stuck 1 s; then a crash that gets stuck, a restart asked that gets stuck, and the crash handler stuck", sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 5000);
    w.aow.sections = 0;
    msUntilAllOff(w, m, 1000);
    w.run(16000);                           // the sections closed 16 s before, as on the tractor at 17:53

    // the supply dips: a burst of 44 pulses on the flow wire in the same ms, the brownout detector restarts the chip and
    // the restart does not get going within 1 s (the RTC watchdog, code 9)
    uint64_t from = w.now();
    {
        fake::Device* was = fake::cur;
        fake::cur = &m.dev;
        for (int i = 0; i < 44; i++) m.dev.isr[35]();
        fake::cur = was;
    }
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    Json s = m.status();
    must("start-power-dip", s["start"].str() == "power dip (restart stuck)" && s["startBad"].num() == 1 && s["startCode"].num() == 9,
         "the Module tab says a power dip (the restart got stuck 1 s, no crash record), and the chip's code 9",
         fmt("start '%s', code %g", s["start"].str().c_str(), s["startCode"].num()));
    must("screen-power-dip", contains(screenMessages(w, from), "Sprayer module restarted: power dip (restart stuck)"),
         "AgOpenWeb's screen says it too", screenMessages(w, from));
    Json b = s["before"];
    // the bench resets the chip between two passes of loop(), after its 1 ms rest: "between passes", never the web page
    must("before-between-passes", b["at"].str() == "between passes",
         "a module with no browser on its page is not said to be at the web page (it rests 1 ms itself)", b["at"].str());
    must("before-burst", b["flowAfter"].num() == 44 && b["flowAfterMs"].type == Json::Number && b["flowAfterMs"].num() == 1.0,
         "the 44 pulses after the loop's last pass came within a ms: a burst on the wire, not flow",
         fmt("+%g in %g ms", b["flowAfter"].num(), b["flowAfterMs"].num()));
    must("log-power-dip", contains(pageLog(m), "start: power dip (restart stuck) (chip code 9)") && contains(pageLog(m), "+44 in 1.0 ms"),
         "the events say the start, the code and the burst", pageLog(m));
    must("before-relays-16s", b["relays"].num() == 0 && b["relaysMs"].num() >= 15900 && b["relaysMs"].num() <= 16200,
         "the relays had been off for 16 s", fmt("relays %g, last change %g ms before", b["relays"].num(), b["relaysMs"].num()));

    // no pulse after the loop's last pass: no time for them
    driveAndCompare(w, m, first(8), rs, 3000);
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    b = m.status()["before"];
    must("before-no-burst", b["flowAfter"].num() == 0 && b["flowAfterMs"].type == Json::Null,
         "with no pulse after the last pass there is no time for them (null)", fmt("+%g", b["flowAfter"].num()));

    // a crash whose restart gets stuck: the new crash record says it was a crash
    driveAndCompare(w, m, first(8), rs, 2000);
    m.dev.crash.state = 1;
    m.dev.crash.task = "loopTask";
    m.dev.crash.reason = "LoadProhibited";
    m.dev.crash.prog = m.dev.appSha;
    m.dev.crash.pc = 0x400d4321;
    m.dev.crash.bt = { 0x400d4321 };
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    s = m.status();
    must("start-crash-stuck", s["start"].str() == "crash (restart stuck)" && s["crash"]["new"].num() == 1,
         "with a new crash record it was a crash, not the supply", s["start"].str());

    // a restart asked for (the page) that gets stuck
    m.dev.restartStuck = true;
    m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } });
    w.run(3000);
    m.dev.restartStuck = false;
    s = m.status();
    must("start-asked-stuck", s["start"].str() == "restart asked (then stuck)" && s["before"]["at"].str() == "a restart",
         "a restart asked for that gets stuck is told apart", fmt("start '%s', at '%s'", s["start"].str().c_str(),
                                                                   s["before"]["at"].str().c_str()));

    // the same crash again (or a power dip) with the crash record of before kept: the record is not new, so it can't tell
    driveAndCompare(w, m, first(8), rs, 2000);
    from = w.now();
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    s = m.status();
    must("start-dip-or-crash", s["start"].str() == "power dip or crash (restart stuck)" && s["crash"]["new"].num() == 0,
         "with the crash record of before kept (a crash just like it writes the same one) it says both", s["start"].str());
    must("screen-dip-or-crash", contains(screenMessages(w, from), "Sprayer module restarted: power dip or crash (restart stuck)"),
         "the screen has room for it", screenMessages(w, from));

    // a program update from 0.10.26 (the record's layout before) whose restart gets stuck: still a restart asked for
    m.dev.restartStuck = true;
    m.dev.rtcOlderLayout = 0x53505233u;     // "SPR3"
    m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } });
    w.run(3000);
    m.dev.restartStuck = false;
    s = m.status();
    must("start-asked-stuck-older", s["start"].str() == "restart asked (then stuck)",
         "a restart asked for by the program before an update (the record's older layout) is not a power dip", s["start"].str());

    // the chip stopped while writing its crash record (damaged), and at the next crash again, the second record as long
    // as the first: its bytes are others, so it is a new crash, not "power dip or crash" (Sourcery on Boards #221)
    driveAndCompare(w, m, first(8), rs, 2000);
    m.dev.crash.state = 2;
    m.dev.crash.bytes.assign(900, 0x11);
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    s = m.status();
    must("start-damaged-crash", s["start"].str() == "crash (restart stuck)" && s["crash"]["new"].num() == 1 && s["crash"]["damaged"].num() == 1,
         "a new damaged crash record is a crash too", fmt("start '%s', new %g", s["start"].str().c_str(), s["crash"]["new"].num()));
    driveAndCompare(w, m, first(8), rs, 2000);
    m.dev.crash.bytes.assign(900, 0x22);
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    s = m.status();
    must("start-damaged-crash-again", s["start"].str() == "crash (restart stuck)" && s["crash"]["new"].num() == 1,
         "a second damaged record as long as the first, with other bytes, is a new crash",
         fmt("start '%s', new %g", s["start"].str().c_str(), s["crash"]["new"].num()));
    driveAndCompare(w, m, first(8), rs, 2000);
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    s = m.status();
    must("start-damaged-kept", s["start"].str() == "power dip or crash (restart stuck)" && s["crash"]["new"].num() == 0,
         "the same damaged record kept is not new: it can't tell", fmt("start '%s', new %g", s["start"].str().c_str(), s["crash"]["new"].num()));
    // a damaged record that a program before 0.10.35 kept by its size alone is the one seen then, not a new crash
    {
        uint32_t sum = 2166136261u ^ 0xDA;
        const uint32_t size = (uint32_t)m.dev.crash.size;
        for (int i = 0; i < 4; i++) sum = (sum ^ ((size >> (8 * i)) & 0xFF)) * 16777619u;
        std::vector<uint8_t> kept(4);
        memcpy(kept.data(), &sum, 4);
        m.dev.prefs["crash"]["seen"] = fake::PrefValue { 'u', kept };
    }
    driveAndCompare(w, m, first(8), rs, 2000);
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    s = m.status();
    must("start-damaged-kept-by-size", s["start"].str() == "power dip or crash (restart stuck)" && s["crash"]["new"].num() == 0
         && !contains(pageLog(m), "crash record, new"),
         "a damaged record the program before kept by its size alone is not told as new after the update",
         fmt("start '%s', new %g", s["start"].str().c_str(), s["crash"]["new"].num()) + "\n" + pageLog(m));
    driveAndCompare(w, m, first(8), rs, 2000);
    m.resetBy(ESP_RST_WDT, RESET_REASON_CORE_RTC_WDT);
    w.run(3000);
    must("start-damaged-kept-anew", m.status()["crash"]["new"].num() == 0, "and its sum is kept anew: not new at the start after either", "");

    // the crash handler stuck 10 s (code 16): the RTC watchdog's other moment stays "watchdog (other)"
    m.resetBy(ESP_RST_WDT, RESET_REASON_SYS_RTC_WDT);
    w.run(3000);
    s = m.status();
    must("start-other-16", s["start"].str() == "watchdog (other)" && s["startCode"].num() == 16,
         "code 16 (the crash handler or the start stuck 9-10 s) keeps its name, with the code",
         fmt("start '%s', code %g", s["start"].str().c_str(), s["startCode"].num()));
    statusAlwaysJson(m);
}

SCENARIO(User::Careful, "careful-seeder", "sets up the seed drill module (19 sections, cable) and sows a field", seederBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.toolSections = 19;
    w.aow.startup();
    Http r = m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "1" }, { "secs", "19" } });
    must("relays-saved", r.code == 200, "the page saves 'relay 1 = section 1, 19 sections'", fmt("answer %d %s", r.code, r.body.c_str()));
    r = m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "secs", "18" } });
    Json set = m.http(HTTP_GET, "/api/settings").json;
    must("relays-rest-stays", r.code == 200 && set["first"].num() == 1 && set["secs"].num() == 18,
         "the number of sections alone leaves relay 1 on section 1", fmt("answer %d %s, first %g, sections %g", r.code, r.body.c_str(), set["first"].num(), set["secs"].num()));
    m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "secs", "19" } });
    must("cable-up", m.dev.onTractorNet() && m.dev.tractorIp() == IPAddress(192, 168, 5, 123), "on the tractor network by its cable as 192.168.5.123",
         m.dev.tractorIp().toString().str());

    const std::vector<int> rs = inARow(m.bi.relays, 1, 19);
    std::string bad;
    const uint64_t patterns[] = { first(19), first(16), first(19) & ~first(16), 0x55555, 0x2AAAA, 0x40001, 0, first(19) };
    int wrong = 0;
    for (uint64_t p : patterns) wrong += driveAndCompare(w, m, p, rs, 3000, wrong ? nullptr : &bad);
    must("relays-follow", wrong == 0, "relays 1-19 follow sections 1-19, relays 20+ never close", bad);

    // 237 with the open sections above 16 (bytes 13-15)
    const uint64_t from = w.now();
    w.aow.sections = first(19);
    w.run(2000);
    auto h237 = w.aow.heardPgn(237, from);
    bool all19 = !h237.empty();
    for (auto& hd : h237)
    {
        if (hd.data.size() < 16) { all19 = false; break; }
        const uint32_t s = hd.data[5] | hd.data[6] << 8 | hd.data[13] << 16;
        if (hd.ms > from + 300 && s != first(19)) all19 = false;
    }
    must("237-all-sections", all19, "PGN 237 tells AgOpenWeb sections 1-19 are open", fmt("%zu messages", h237.size()));

    w.aow.on = false;
    const int off = msUntilAllOff(w, m, 3000);
    must("silent-all-off", off >= 0 && off <= 2100, "every section closes within 2 s when AgOpenWeb goes silent",
         off < 0 ? "still on after 3 s" : fmt("after %d ms", off));

    w.aow.on = true;
    w.run(1000);
    driveAndCompare(w, m, first(19), rs, 1000);
    m.dev.cableIn = false;                      // the plug comes out
    const int unplug = msUntilAllOff(w, m, 3000);
    must("unplugged-all-off", unplug >= 0 && unplug <= 2100, "every section closes within 2 s when the cable comes out",
         unplug < 0 ? "still on after 3 s" : fmt("after %d ms", unplug));
    m.dev.cableIn = true;
    w.run(1000);

    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.run(1500);
    const int n = driveAndCompare(w, m, first(19), rs, 3000, &bad);
    must("after-power-cycle", n == 0, "after a power cycle the relays follow at once (settings kept)", bad);
    Json s = m.status();
    must("secs-kept", s["out"]["first"].num() == 1 && s["out"]["secs"].num() == 19, "first section and section count survive the power cycle",
         fmt("first %g, secs %g", s["out"]["first"].num(), s["out"]["secs"].num()));
    const std::string said = pageLog(m) + screenMessages(w, 0);
    must("no-false-no-relay", !contains(said, "no relay"), "no 'no relay' warning on a drill set up right", said);
    statusAlwaysJson(m);
}

SCENARIO(User::Careful, "careful-on-xiao-wifi", "no router on the tractor: joins the WiFi of the AiO board's XIAO (the AiO's numbers, 192.168.5.x) with its subnet kept, and works through its WiFi bridge", allBoards())
{
    World w;
    Module& m = onXiaoWifi(w, board);
    const int nSec = m.bi.sprayer ? 8 : 19;
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    std::string bad;

    Json s = m.status();
    must("joined", m.dev.staUp() && m.dev.tractorIp() == IPAddress(192, 168, 5, 123), "joins the XIAO's WiFi as 192.168.5.123, its usual address", m.dev.tractorIp().toString().str());
    must("own-network-stays", m.dev.apOn && m.dev.apIp == IPAddress(192, 168, 4, 1) && !m.dev.sameNumbers() && s["wifi"]["apIp"].str() == "192.168.4.1",
         "its own network stays at 192.168.4.1 (the XIAO's network has other numbers)",
         fmt("own network at %s, page says '%s'", m.dev.apIp.toString().c_str(), s["wifi"]["apIp"].str().c_str()));
    must("page-there", m.http(HTTP_GET, "/").code == 200, "the page opens", "");

    const uint64_t patterns[] = { first(nSec), 0x0F, 0xF0, 0xAA, 0x55, 0x01, 0x80, 0x00, first(nSec) };
    int wrong = 0;
    for (uint64_t p : patterns) wrong += driveAndCompare(w, m, p, rs, 3000, wrong ? nullptr : &bad);
    must("relays-follow", wrong == 0, "the relays follow the sections, which reach the module through the XIAO", bad);
    s = m.status();
    must("said", s["aog"]["via"].str() == "192.168.5.1" && contains(pageLog(m), "come from 192.168.5.1"),
         "the page and the log say that the program's packets come through the access point (the XIAO)", "via '" + s["aog"]["via"].str() + "'; log: " + pageLog(m));

    // what the tablet hears comes through the XIAO, and nothing is sent to everyone
    const uint64_t from = w.now();
    const uint32_t all0 = w.xiao.toEveryone;
    w.run(10000);
    const size_t n237 = w.aow.heardPgn(237, from).size(), n123 = w.aow.heardPgn(123, from).size();
    must("tablet-hears", n237 >= 48 && n237 <= 52 && n123 >= 9, "AgOpenWeb hears PGN 237 at 5 Hz and an answer to every hello, through the XIAO",
         fmt("%zu x 237, %zu hello answers in 10 s", n237, n123));
    must("to-the-xiao-only", w.xiao.toEveryone == all0, "the module sends to the XIAO only (a message to everyone waits at the access point for its beacon)",
         fmt("%u went to everyone in 10 s", w.xiao.toEveryone - all0));

    // sections switching at 2 Hz: the program's own broadcasts arrive 150 ms after the XIAO's copies
    w.aow.sections = first(nSec);
    w.run(1000);
    uint32_t changes = 0, last = m.relays();
    w.watchers.push_back([&]() { const uint32_t r = m.relays(); if (r != last) { changes++; last = r; } });
    for (int k = 0; k < 20; k++) { w.aow.sections = k % 2 ? first(nSec) : 0; w.run(500); }
    w.watchers.pop_back();
    must("no-switch-back", changes == 20, "with the sections switched 20 times the relays change 20 times: the same packets arriving again, late, change nothing",
         fmt("%u changes", changes));

    w.aow.sections = first(nSec);
    w.run(1000);
    w.aow.on = false;
    const int off = msUntilAllOff(w, m, 3000);
    must("silent-all-off", off >= 0 && off <= 2100, "every section closes within 2 s when AgOpenWeb goes silent", off < 0 ? "still on after 3 s" : fmt("after %d ms", off));
    w.run(5000);
    must("silent-stays-off", m.relays() == 0, "and stays closed", hex(m.relays()));

    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.aow.on = true;
    w.run(3500);
    const int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("after-power-cycle", n == 0 && m.dev.apIp == IPAddress(192, 168, 4, 1), "after a power cycle it is back on the XIAO's WiFi and the relays follow at once", bad);
    statusAlwaysJson(m);
}

SCENARIO(User::Careful, "careful-on-xiao-wifi-192-168-4", "no router, and the AiO module itself is on 192.168.4: the XIAO's network has those numbers, the module's own network moves to 192.168.40.1", sprayerBoards())
{
    World w;
    Module& m = onXiaoWifi(w, board, "192.168.4", 4);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    std::string bad;
    Json s = m.status();
    must("joined", m.dev.staUp() && m.dev.tractorIp() == IPAddress(192, 168, 4, 123), "joins the XIAO's WiFi as 192.168.4.123", m.dev.tractorIp().toString().str());
    must("own-network-moved", m.dev.apOn && m.dev.apIp == IPAddress(192, 168, 40, 1) && !m.dev.sameNumbers() && s["wifi"]["apIp"].str() == "192.168.40.1" && contains(pageLog(m), "at 192.168.40.1"),
         "its own network moves to 192.168.40.1 (the tractor network has the numbers 192.168.4.x too), and the page and the log say so",
         fmt("own network at %s, page says '%s'", m.dev.apIp.toString().c_str(), s["wifi"]["apIp"].str().c_str()));
    must("page-there", m.http(HTTP_GET, "/").code == 200, "the page still opens on the own network, at the new address", "");
    const int n = driveAndCompare(w, m, first(8), rs, 3000, &bad);
    must("relays-follow", n == 0 && m.status()["aog"]["via"].str() == "192.168.4.1", "the relays follow the sections, which come through the XIAO at 192.168.4.1", bad);
    statusAlwaysJson(m);
}

SCENARIO(User::Careful, "careful-tablet-hotspot", "no router: the tablet's own hotspot is the tractor network (the tablet is 192.168.43.1 on it)", sprayerBoards())
{
    World w;
    fake::net.ssid = "Tablet";
    fake::net.pass = "tablet123";
    fake::net.subnet[2] = 43;
    w.aow.ip = IPAddress(192, 168, 43, 1);
    Module& m = w.add(board);
    m.powerOn();
    w.run(500);
    joinTractorWifi(w, m, "tablet123", "192.168.43");
    w.aow.toolSections = 8;
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    w.run(1000);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    std::string bad;
    const int n = driveAndCompare(w, m, first(8), rs, 5000, &bad);
    must("relays-follow", n == 0 && m.dev.tractorIp() == IPAddress(192, 168, 43, 123), "joins as 192.168.43.123 and the relays follow the sections", bad);
    must("own-network-stays", m.dev.apIp == IPAddress(192, 168, 4, 1), "its own network stays at 192.168.4.1", m.dev.apIp.toString().str());
    const uint64_t from = w.now();
    w.run(10000);
    const size_t n237 = w.aow.heardPgn(237, from).size(), n123 = w.aow.heardPgn(123, from).size();
    must("tablet-hears", n237 >= 48 && n237 <= 52 && n123 >= 9, "AgOpenWeb hears the module (its answers go straight to the tablet's address)", fmt("%zu x 237, %zu hello answers in 10 s", n237, n123));
    w.aow.on = false;
    const int off = msUntilAllOff(w, m, 3000);
    must("silent-all-off", off >= 0 && off <= 2100, "every section closes within 2 s when AgOpenWeb goes silent", off < 0 ? "still on after 3 s" : fmt("after %d ms", off));
    statusAlwaysJson(m);
}

// The dev module with relay modules that close on HIGH, "relay active high" ticked in the program (right for them).
// The relays' pins are driven from the first line of setup(), and "off" was the level of the setting as it comes
// until the saved one was read: every relay closed at each start, until the module first looked at the sections.
SCENARIO(User::Careful, "devkit-active-high-start", "has relay modules that close on HIGH on the dev module ('relay active high' ticked, right for them): a power cycle, a watchdog reset, Restart on the page",
         { Board::SprayerDevkit })
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.toolSections = 8;
    w.aow.startup(true, { 1, 2, 3, 4, 5, 6, 7, 8 });
    w.run(1500);
    // these relay modules close while their pin is HIGH (the bench's relays() reads the kind that closes on LOW)
    const std::vector<uint8_t>& pins = Module::relayPins(board);
    auto closed = [&]() {
        uint32_t r = 0;
        for (size_t i = 0; i < pins.size(); i++) if (m.dev.mode[pins[i]] == OUTPUT && m.dev.level[pins[i]] == HIGH) r |= 1u << i;
        return r;
    };
    auto follows = [&](const std::string& key, const std::string& when) {
        w.aow.sections = first(8);
        w.run(500);
        const uint32_t on = closed();
        w.aow.sections = 0;
        w.run(500);
        must(key, on == 0xFF && closed() == 0, when + ": relays 1-8 close with sections 1-8 and open with none (pin HIGH = closed)",
             fmt("closed %s with all 8 asked, %s with none", hex(on).c_str(), hex(closed()).c_str()));
    };
    follows("follows", "set up");

    // every kind of start, with the program running and no section asked (a headland): no relay closes at any moment
    auto start = [&](const std::string& key, const std::string& what, const std::function<void()>& how) {
        const uint32_t was = m.boots;
        how();
        uint32_t seen = 0;
        int ms = 0;
        for (int t = 0; t < 5000; t++)
        {
            const uint32_t c = m.on() ? closed() : 0;
            if (c) { seen |= c; ms++; }
            w.run(1);
        }
        must(key, m.boots > was && seen == 0, what + ": no relay closes while the module starts (the saved setting is read before the pins are driven)",
             m.boots > was ? fmt("relays %s closed for %d ms with no section asked", hex(seen).c_str(), ms) : "the module did not start again");
    };
    start("power-cycle", "a power cycle", [&]() { m.powerOff(); w.run(1000); m.powerOn(); });
    start("watchdog-reset", "a watchdog reset", [&]() { m.resetBy(ESP_RST_TASK_WDT); });
    start("page-restart", "Restart on the page", [&]() { m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } }); });
    follows("follows-after", "after the three starts");
    statusAlwaysJson(m);
}

// Two things a restart's record of "before" got wrong. The lowest free memory was filled in a second after the start:
// a module that restarted again within that second said "heap min 0 kB". And the relays' last change was noted at the
// loop's next 50 ms look, not where a message from the program switches them: a reset a moment after the sections
// came on said the relays were off.
SCENARIO(User::Careful, "sprayer-restart-record-right-away", "sprays; the watchdog restarts the module twice within a second, then again in the moment the sections come on",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 5000);
    m.resetBy(ESP_RST_TASK_WDT);
    w.run(300);                                             // up for 0.3 s only
    m.resetBy(ESP_RST_TASK_WDT);
    w.run(3000);
    Json b = m.status()["before"];
    must("heap-known-at-once", b.type == Json::Object && b["up"].num() == 0 && b["heapMin"].num() > 0 && !contains(pageLog(m), "heap min 0 kB"),
         "restarted again 0.3 s after a start, the record of before has the lowest free memory (not 0 kB)",
         fmt("up %g s, heap min %g; log: %s", b["up"].num(), b["heapMin"].num(), pageLog(m).c_str()));

    // Every section off for 3 s, then asked for: the reset comes in the very ms the relays close. The program's message
    // comes at five moments of the module's 50 ms round, so not only in the pass that looks at everything.
    bool noted = true;
    std::string seen;
    for (int shift : { 3, 13, 23, 33, 43 })
    {
        driveAndCompare(w, m, 0, rs, 3000);
        w.aow.last239 = fake::clockMs - 100 + shift;        // its next message comes `shift` ms from now
        w.aow.sections = first(8);
        int waited = 0;
        while (m.relays() == 0 && waited < 500) { w.run(1); waited++; }
        const uint32_t closed = m.relays();
        m.resetBy(ESP_RST_TASK_WDT);
        w.run(3000);
        b = m.status()["before"];
        const bool timed = b["relaysMs"].type == Json::Number;
        if (!(closed != 0 && b.type == Json::Object && b["relays"].num() == closed && timed && b["relaysMs"].num() <= 5)) noted = false;
        seen += fmt("[+%d ms: relays %s closed %d ms after being asked; before: relays %g, last change %s] ", shift, hex(closed).c_str(), waited,
                    b["relays"].num(), timed ? fmt("%g ms before the loop's last pass", b["relaysMs"].num()).c_str() : "none");
    }
    must("relay-change-noted", noted,
         "a reset in the moment the relays close: the record of before has them closed, and that it was just then", seen);
    statusAlwaysJson(m);
}

// "Set the total to 0" pressed while spraying: the pulses since the module last counted the flow (up to a second of
// them) were still to be added, and went into the new total.
SCENARIO(User::Careful, "sprayer-total-reset-while-spraying", "sets the litres applied back to 0 while spraying, most of a second after the module last counted the flow",
         sprayerBoards())
{
    World w;
    Module& m = carefulSprayer(w, board);
    const std::vector<int> rs = inARow(m.bi.relays, 1, 8);
    driveAndCompare(w, m, first(8), rs, 10000);
    // the moment the module counts the flow (at 1 Hz): the total on the page moves
    const double was = m.status()["spr"]["total"].num();
    int waited = 0;
    for (; waited < 1500; waited++)
    {
        w.run(1);
        if (m.status()["spr"]["total"].num() != was) break;
    }
    w.run(900);
    const Http r = m.http(HTTP_POST, "/api/total", { { "pw", "agopengps" } });
    const double atOnce = m.status()["spr"]["total"].num();
    w.run(200);                                             // the next count: 0.1 s of spraying since the press
    const double after = m.status()["spr"]["total"].num();
    must("total-from-the-press", r.code == 200 && waited < 1500 && atOnce == 0 && after > 0.05 && after < 0.4,
         "the total starts from 0 at the press: 0.2 s on it has the litres since then (about 0.13 L at 76.8 L/min), not the second before too",
         fmt("answer %d; %.1f L at once, %.1f L 0.2 s on (the module counted the flow %d ms into the wait)", r.code, atOnce, after, waited));
    statusAlwaysJson(m);
}

// A restart on its way (an update installed, Restart on the page) with the program still asking for sections: nothing
// is switched on any more. An update opens every relay as it starts, and the program's next message closed them again
// for the half second before the restart.
SCENARIO(User::Careful, "no-relay-closes-before-restart", "installs a program update from the page, then presses Restart, with the program still asking for every section",
         allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    const int nSec = m.bi.sprayer ? 8 : 19;
    w.aow.toolSections = nSec;
    if (m.bi.sprayer)
    {
        w.addRig(m);
        w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    }
    else w.aow.startup();
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections before the update", bad);

    // from 60 ms after the page's answer (one look at the outputs) to the restart: how long any relay is closed
    auto closedUntilRestart = [&](uint32_t& seen) {
        const uint32_t was = m.boots;
        int ms = 0;
        seen = 0;
        w.run(60);
        for (int t = 0; t < 3000 && m.boots == was; t++)
        {
            const uint32_t c = m.relays();
            if (c) { seen |= c; ms++; }
            w.run(1);
        }
        return m.boots == was ? -1 : ms;
    };
    const std::vector<uint8_t> own = ownProgram(m);
    if (own.empty()) { must("bin-found", false, "the module's .bin file is in the repository"); return; }
    Http r = m.http(HTTP_POST, "/api/update", { { "pw", "agopengps" } }, true, &own, "own.bin");
    uint32_t seen = 0;
    int ms = closedUntilRestart(seen);
    must("update-keeps-open", r.code == 200 && ms == 0, "an update installed: no relay closes again before the restart, with every section still asked for",
         ms < 0 ? fmt("answer %d: no restart within 3 s", r.code) : fmt("answer %d; relays %s closed for %d ms", r.code, hex(seen).c_str(), ms));
    w.run(3000);                                            // started again, back on the tractor network
    n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-after-update", n == 0, "after the restart the relays follow the sections again", bad);

    r = m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } });
    ms = closedUntilRestart(seen);
    must("restart-keeps-open", r.code == 200 && ms == 0, "Restart on the page: the relays open at once and none closes again before the restart",
         ms < 0 ? fmt("answer %d: no restart within 3 s", r.code) : fmt("answer %d; relays %s closed for %d ms", r.code, hex(seen).c_str(), ms));
    w.run(3000);
    n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-after-restart", n == 0, "after the restart the relays follow the sections again", bad);
    statusAlwaysJson(m);
}

// KC868-A32: a relay chip that does not answer from the very start. The start-up write kept "no answer" quietly, so
// the writes after it saw no change and the events never said it.
SCENARIO(User::Careful, "kc868-relay-chip-silent-from-start", "powers the KC868-A32 on with one of its four relay chips not answering (a bad joint), then it answers again",
         { Board::SeederKC868 })
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.toolSections = 19;
    w.aow.startup();
    const std::vector<int> rs = inARow(m.bi.relays, 1, 19);
    std::string bad;
    int n = driveAndCompare(w, m, first(19), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections with every chip answering", bad);

    m.powerOff();
    w.run(1000);
    m.dev.i2cPresent[0x25] = false;                         // the chip of relays 9-16
    m.powerOn();
    w.run(5000);
    must("silent-chip-said", contains(pageLog(m), "relays 9-16: no answer from their chip (I2C 0x25)"),
         "a relay chip silent from power on: the events say which relays do not answer", pageLog(m));
    m.dev.i2cPresent[0x25] = true;
    w.run(3000);
    must("back-said", contains(pageLog(m), "relays 9-16 answer again"), "the chip answers again: the events say so", pageLog(m));
    n = driveAndCompare(w, m, first(19), rs, 3000, &bad);
    must("works-after", n == 0, "and the relays follow the sections again", bad);
    statusAlwaysJson(m);
}

// Sprayer 0.10.42, seed drill 0.2.27: a slow browser on the module's page holds the loop (the web server waits up to
// 5 s on each read), so the loop's own cut-off 2 s after the program's last message cannot run. The chip's timer does
// it: every relay off about 2.1 s after the last message the loop handled, and back as soon as the loop handles
// messages again (Sourcery on Boards #47).
static Module& workingModule(World& w, Board board, int& nSec)
{
    Module& m = readyModule(w, board);
    nSec = m.bi.sprayer ? 8 : 19;
    w.aow.toolSections = nSec;
    if (m.bi.sprayer)
    {
        w.addRig(m);
        w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    }
    else w.aow.startup();
    return m;
}

// The relays closed at some moment over ms (one look a millisecond)
static uint32_t closedOver(World& w, Module& m, uint32_t ms)
{
    uint32_t seen = 0;
    for (uint32_t t = 0; t < ms; t++) { w.run(1); seen |= m.relays(); }
    return seen;
}

// Of the relays 'all', those open at some moment over ms
static uint32_t openedOver(World& w, Module& m, uint32_t ms, uint32_t all)
{
    uint32_t gone = 0;
    for (uint32_t t = 0; t < ms; t++) { w.run(1); gone |= all & ~m.relays(); }
    return gone;
}

SCENARIO(User::Careful, "loop-held-relays-off", "works with every section open while the module's page holds its loop for 6 s, then for 1.5 s, then with the tablet silent as well",
         allBoards())
{
    World w;
    int nSec = 0;
    Module& m = workingModule(w, board, nSec);
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    const uint32_t all = expected(rs, first(nSec));
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections", bad);

    // held 6 s, the program asking for every section all along
    m.loopStuck = true;
    const int off = msUntilAllOff(w, m, 6000);
    const uint32_t closedAfter = off >= 0 ? closedOver(w, m, 6000 - off) : m.relays();
    m.loopStuck = false;
    must("held-all-off", off >= 1900 && off <= 2200, "the loop held: every relay opens about 2.1 s after the program's last message it handled",
         off < 0 ? "still closed after 6 s" : fmt("after %d ms", off));
    must("held-stay-off", closedAfter == 0, "and none closes again while the loop is still held", fmt("relays %s closed", hex(closedAfter).c_str()));
    n = driveAndCompare(w, m, first(nSec), rs, 1000, &bad);
    must("back-follow", n == 0, "the loop back: the relays follow the sections again within 150 ms", bad);
    const std::string log = pageLog(m);
    must("held-said", contains(log, "loop held: the timer switched the relays off") && contains(log, "2.1 s after the last message"),
         "the events say the timer switched the relays off, 2.1 s after the last message", log);

    // a hold under 2 s opens nothing
    w.run(37);
    m.loopStuck = true;
    const uint32_t opened = openedOver(w, m, 1500, all);
    m.loopStuck = false;
    n = driveAndCompare(w, m, first(nSec), rs, 1000, &bad);
    must("short-hold-keeps", opened == 0 && n == 0, "the loop held for 1.5 s: no relay opens",
         opened ? fmt("relays %s opened", hex(opened).c_str()) : bad);

    // the loop slow for a while, 0.7 s from one look at the messages to the next: they are late, not lost
    uint32_t openedSlow = 0;
    for (int i = 0; i < 8; i++)
    {
        m.loopStuck = true;
        openedSlow |= openedOver(w, m, 700, all);
        m.loopStuck = false;
        openedSlow |= openedOver(w, m, 2, all);
    }
    must("slow-loop-keeps", openedSlow == 0, "the loop slow for 6 s, a look at the messages every 0.7 s: no relay opens",
         fmt("relays %s opened", hex(openedSlow).c_str()));
    w.run(500);

    // the tablet goes silent and the loop is held at the same moment: open as soon, and still open once the loop is back
    w.aow.on = false;
    m.loopStuck = true;
    const int off2 = msUntilAllOff(w, m, 3000);
    w.run(1000);
    m.loopStuck = false;
    const uint32_t closedSilent = closedOver(w, m, 2000);
    must("silent-and-held-off", off2 >= 0 && off2 <= 2200 && closedSilent == 0,
         "the tablet silent with the loop held: every relay opens within 2.2 s, and stays open once the loop is back",
         off2 < 0 ? "still closed after 3 s" : fmt("after %d ms; relays %s closed after the loop came back", off2, hex(closedSilent).c_str()));
    w.aow.on = true;
    n = driveAndCompare(w, m, first(nSec), rs, 2000, &bad);
    must("silent-back-follow", n == 0, "the tablet back: the relays follow the sections again", bad);
    statusAlwaysJson(m);
}

// The loop is held and the tablet goes off a second later: the module's socket has kept the first messages of that second.
// Handled as they were found, they closed every relay again for up to 2 s, with nobody asking.
SCENARIO(User::Careful, "loop-held-tablet-off", "works with every section open while the module's page holds its loop; the tablet is switched off meanwhile",
         allBoards())
{
    World w;
    int nSec = 0;
    Module& m = workingModule(w, board, nSec);
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections", bad);

    m.loopStuck = true;
    w.run(1000);
    w.aow.on = false;
    const int off = msUntilAllOff(w, m, 5000);
    m.loopStuck = false;
    const uint32_t closed = closedOver(w, m, 4000);
    must("held-all-off", off >= 0, "the loop held: every relay opens", "still closed after 5 s");
    must("old-messages-close-none", closed == 0, "the loop back with the tablet off: the messages that waited in the module close no relay",
         fmt("relays %s closed", hex(closed).c_str()));
    w.aow.on = true;
    n = driveAndCompare(w, m, first(nSec), rs, 2000, &bad);
    must("back-follow", n == 0, "the tablet back: the relays follow the sections again", bad);
}

// millis() starts again from 0 after 49.7 days: a module left powered in the shed, silent since, read the last message
// as one that had just come, and closed the sections it asked for during 2 s.
SCENARIO(User::Careful, "left-on-for-50-days", "leaves the module powered in the shed for 50 days after working with every section open", allBoards())
{
    World w;
    int nSec = 0;
    Module& m = workingModule(w, board, nSec);
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections", bad);
    w.aow.on = false;
    const int off = msUntilAllOff(w, m, 3000);
    must("silent-all-off", off >= 0 && off <= 2200, "the tablet off: every relay opens", off < 0 ? "still closed after 3 s" : fmt("after %d ms", off));
    uint32_t closed = 0;
    for (int day = 0; day < 49; day++)
    {
        m.dev.millisOffset += 24u * 3600 * 1000 - 200;
        closed |= closedOver(w, m, 200);
    }
    // from here to the same place of the clock as the last message, 50 ms at a time
    m.dev.millisOffset += (uint32_t)(0x100000000ull - 49ull * 24 * 3600 * 1000) - 10000;
    closed |= closedOver(w, m, 20000);
    must("no-relay-closes", closed == 0, "50 days later no relay closes", fmt("relays %s closed", hex(closed).c_str()));
    w.aow.on = true;
    n = driveAndCompare(w, m, first(nSec), rs, 2000, &bad);
    must("back-follow", n == 0, "the tablet on: the relays follow the sections", bad);
}

// The loop writing the relays at the moment the timer looks (it holds their lock): the timer leaves them to it and
// looks again at its next tick, 50 ms on
SCENARIO(User::Careful, "loop-held-lock-busy", "works with every section open while the module's page holds its loop, at a moment the relays' lock is taken",
         allBoards())
{
    World w;
    int nSec = 0;
    Module& m = workingModule(w, board, nSec);
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    const uint32_t all = expected(rs, first(nSec));
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections", bad);

    m.loopStuck = true;
    m.dev.lockBusy = true;
    const uint32_t opened = openedOver(w, m, 3000, all);
    m.dev.lockBusy = false;
    const int off = msUntilAllOff(w, m, 1000);
    m.loopStuck = false;
    must("busy-left-alone", opened == 0, "the relays' lock taken: the timer does not write them", fmt("relays %s opened", hex(opened).c_str()));
    must("busy-then-off", off >= 0 && off <= 60, "the lock free again: every relay opens at the timer's next look",
         off < 0 ? "still closed 1 s later" : fmt("after %d ms", off));
    n = driveAndCompare(w, m, first(nSec), rs, 1000, &bad);
    must("back-follow", n == 0, "the loop back: the relays follow the sections again", bad);
}

// The chip had no timer to give as the module started (no memory): the events say so, the loop's own cut-off works,
// and while the loop is held the relays stay as they were (as before 0.10.42 / 0.2.27). On the sprayer that long
// "second" has its own litres and time: the flow is the real one.
SCENARIO(User::Careful, "no-cut-off-timer", "works on a module that got no timer for the relays' cut-off as it started", allBoards())
{
    World w;
    int nSec = 0;
    Module& m = info(board).sprayer ? carefulSprayer(w, board) : workingModule(w, board, nSec);
    nSec = m.bi.sprayer ? 8 : 19;
    m.dev.timerFailName = "relay cut-off";
    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.run(8000);
    must("no-timer-said", contains(pageLog(m), "no timer for the relays' cut-off: only the loop switches them off"),
         "the events say the module has no timer for the relays' cut-off", pageLog(m));
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works", n == 0, "the relays follow the sections", bad);
    w.aow.on = false;
    const int off = msUntilAllOff(w, m, 3000);
    must("silent-all-off", off >= 0 && off <= 2100, "the tablet silent: every relay opens within 2 s, by the loop's own cut-off",
         off < 0 ? "still closed after 3 s" : fmt("after %d ms", off));
    w.aow.on = true;
    n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("back-follow", n == 0, "the tablet back: the relays follow the sections again", bad);
    if (!m.bi.sprayer) return;
    m.loopStuck = true;
    w.run(6000);
    m.loopStuck = false;
    w.run(300);
    const double lpm = m.status()["spr"]["lpm"].num();
    must("flow-steady-long-hold", fabs(lpm - 76.8) < 4, "the loop held for 6 s with no timer: the flow of that long 'second' is the real 76.8 L/min",
         fmt("%.2f L/min", lpm));
}

// KC868-A32: a relay chip stops answering while the loop is held. The timer writes nothing to the events (its task may
// not): the chip's silence is said by the loop once it is back.
SCENARIO(User::Careful, "kc868-chip-silent-in-held-loop", "sows with every section open; the module's page holds the loop and one relay chip stops answering meanwhile",
         { Board::SeederKC868 })
{
    World w;
    int nSec = 0;
    Module& m = workingModule(w, board, nSec);
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections", bad);

    m.loopStuck = true;
    w.run(500);
    m.dev.i2cPresent[0x25] = false;                         // the chip of relays 9-16
    w.run(3000);
    const uint32_t inHold = m.relays();
    m.loopStuck = false;
    w.run(500);
    must("others-off", (inHold & ~0xFF00u) == 0, "2.1 s into the hold the relays on the chips that answer open (those of the silent chip cannot)",
         fmt("relays %s closed", hex(inHold).c_str()));
    const std::string log = pageLog(m);
    const size_t held = log.find("loop held: the timer switched the relays off"), silent = log.find("relays 9-16: no answer from their chip (I2C 0x25)");
    must("silence-said-by-loop", held != std::string::npos && silent != std::string::npos && held < silent,
         "the events say the chip's silence once the loop is back, never from the timer", log);
    m.dev.i2cPresent[0x25] = true;
    w.run(1500);
    must("back-said", contains(pageLog(m), "relays 9-16 answer again"), "the chip answers again: the events say so", pageLog(m));
    n = driveAndCompare(w, m, first(nSec), rs, 2000, &bad);
    must("works-after", n == 0, "and the relays follow the sections again", bad);
}

// KC868-A32: the chip of relays 9-16 misses the one write of the timer and answers again a second later, the loop still
// held: its relays stayed on until the loop was back.
SCENARIO(User::Careful, "kc868-chip-misses-the-cut-off", "sows with every section open; one relay chip does not answer at the moment the held module's timer opens the relays",
         { Board::SeederKC868 })
{
    World w;
    int nSec = 0;
    Module& m = workingModule(w, board, nSec);
    const std::vector<int> rs = inARow(m.bi.relays, 1, nSec);
    std::string bad;
    int n = driveAndCompare(w, m, first(nSec), rs, 3000, &bad);
    must("works-before", n == 0, "the relays follow the sections", bad);

    m.loopStuck = true;
    w.run(1500);
    m.dev.i2cPresent[0x25] = false;
    w.run(1500);
    m.dev.i2cPresent[0x25] = true;
    w.run(100);
    const uint32_t inHold = m.relays();
    const uint32_t closed = closedOver(w, m, 2000);
    m.loopStuck = false;
    must("tried-again", inHold == 0 && closed == 0, "the chip answers again: its relays open within 100 ms, the loop still held, and stay open",
         fmt("relays %s closed", hex(inHold | closed).c_str()));
    w.run(200);

    // the same with the loop back for a moment while the chip is still away, then held again
    m.loopStuck = true;
    w.run(1500);
    m.dev.i2cPresent[0x25] = false;
    w.aow.on = false;
    w.run(1500);
    m.loopStuck = false;
    w.run(60);
    m.loopStuck = true;
    w.run(500);
    m.dev.i2cPresent[0x25] = true;
    w.run(100);
    const uint32_t held2 = m.relays();
    m.loopStuck = false;
    w.aow.on = true;
    must("tried-again-after-the-loop", held2 == 0, "the loop back for 60 ms with the chip still away, then held again: its relays open as it answers",
         fmt("relays %s closed", hex(held2).c_str()));
    w.run(300);
    const std::string log = pageLog(m);
    must("said-once", contains(log, "2.1 s after the last message"), "the events say when the timer switched the relays off", log);
    n = driveAndCompare(w, m, first(nSec), rs, 2000, &bad);
    must("back-follow", n == 0, "the loop back: the relays follow the sections again", bad);
}

// The events in AgOpenWeb's day log (UDP 9991): AOWLOG, 1, the module's name, the line's number, millis() now, millis() of
// the line, the text (tabs). Both programs have the same code (shared "log-share")
static void dayLogOf(Board board, const char* name)
{
    World w;
    Module& m = readyModule(w, board);
    w.run(8000);
    unsigned long last = 0;
    size_t bad = 0;
    bool ready = false;
    for (const auto& h : w.aow.dayLog)
    {
        const std::string d(h.data.begin(), h.data.end());
        char who[24] = "", text[128] = "";
        unsigned long n = 0, now = 0, at = 0;
        if (sscanf(d.c_str(), "AOWLOG\t1\t%23[^\t]\t%lu\t%lu\t%lu\t%127[^\n]", who, &n, &now, &at, text) != 5 || std::string(who) != name || at > now || n != last + 1) bad++;
        if (isdigit((unsigned char)text[0]) && strchr(text, ':') == text + 1) bad++;      // its "0:12 " is left out
        if (std::string(text).find("ready:") != std::string::npos) ready = true;
        last = n;
    }
    must("lines", last > 0 && bad == 0, "its events go to AgOpenWeb's UDP 9991, each once and in order, with its name",
         fmt("%zu lines, %zu bad; first: %s", w.aow.dayLog.size(), bad, w.aow.dayLog.empty() ? "none" : std::string(w.aow.dayLog[0].data.begin(), w.aow.dayLog[0].data.end()).c_str()));
    must("start-up", ready, "the ones of its start too, from before AgOpenWeb said hello");
    w.aow.on = false;
    w.run(7000);
    const size_t closed = w.aow.dayLog.size();
    w.aow.on = true;
    w.run(4000);
    must("back-again", w.aow.dayLog.size() > closed, "when AgOpenWeb is back, the lines the module still has go again", fmt("%zu", w.aow.dayLog.size() - closed));
    must("still-works", m.http(HTTP_GET, "/", {}).code == 200, "its page still answers");
}
SCENARIO(User::Careful, "day-log-sprayer", "AgOpenWeb keeps the sprayer module's events in its day log", sprayerBoards()) { dayLogOf(board, "Sprayer"); }
SCENARIO(User::Careful, "day-log-seeder", "AgOpenWeb keeps the seed drill module's events in its day log", seederBoards()) { dayLogOf(board, "Seed drill"); }
