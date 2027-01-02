/* user_random.cpp - user 6: makes mistakes drawn at random, while things break at random.
   Part of the module test harness (folder Tests/ESP32_Modules of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The other users make the mistakes somebody thought of. This one draws them: each round is half a minute of work with
// some mistakes (the sections, the page, files that are no program) and some failures (the network, the power, a
// restart, a held loop, a sensor's wire), their order, their moment and how long they last drawn from the round's number.
// The same number is always the same round (the Teensy harness has the same user: Tests/Teensy_AiO).
//
// What must always hold, looked at every millisecond:
//   unasked       a relay is closed only for a section the program asked for in the last 2.3 s, in a message that got here
//   follows       with nothing wrong, the relays are what the program asks for, whatever is done on the page meanwhile
//   no-restart    the module starts again only when something made it
//   valve-both    a regulating valve is never turned both ways at once
//   saved-is-saved what the page says is saved is still there after a restart
// and at the end, with everything put right: the sections work, they close, the page's answers are whole, the litres are right.
//
// RANDOM_ROUNDS  how many rounds (24)        RANDOM_FIRST  the number of the first one (1)
// RANDOM_KEEP    only these of a round's events, as "0,3,5" (Tests/tools/shrink.py takes them away one by one)
// RANDOM_TRACE   "30,36": each change of the relays and of what is asked from 30 s to 36 s, in the report's numbers
#include "helpers.h"
#include <algorithm>
#include <random>
#include <sstream>
using namespace h;
using chk::fmt;
using chk::must;
using chk::note;
using chk::User;

namespace
{
const char* const PW = "agopengps";

struct Event
{
    uint32_t at = 0, lasts = 0;             // ms from the round's start; 0: done at once
    std::string what;
    std::function<void()> start, end;
    bool harmless = false;                  // the relays go on as if nothing was done
};

struct Round
{
    World&       w;
    Module&      m;
    std::mt19937 rnd;
    std::vector<Event> ev;
    int          nSec = 0;
    std::vector<int> rs;                    // relay -> section
    bool         rateControl = false;
    // the rules
    uint64_t     askedUntil[64] = {};       // a section's relay may be closed until then
    uint64_t     disturbedUntil = 0, mayRestartUntil = 0, sectionsAt = 0, chipSilentUntil = 0, heldAt = 0;
    int          disturbing = 0;
    uint64_t     sectionsWere = 0;
    uint32_t     boots = 0, wrongMs = 0;
    int          nUnasked = 0, nFollow = 0, nRestart = 0, nLied = 0, nSpare = 0;
    std::string  unaskedAt, followAt, restartAt, liedAt, spareAt;
    // the litres
    double       litres = 0, mayLose = 0;
    bool         flooding = false;
    uint64_t     flashTakesAt = 0;
    double       zeroNotKept = 0, mayReturn = 0;    // litres that come back at a restart: the 0 was not kept yet
    double       keptLitres = -1;           // flash refuses: the litres as it began (none kept since); -1 = it takes them

    Round(World& world, Module& module, uint32_t seed) : w(world), m(module), rnd(seed) {}
    // (not std::uniform_int_distribution: another library may draw other numbers from the same seed)
    uint32_t draw(uint32_t from, uint32_t to) { return from + rnd() % (to - from + 1); }

    Event& add(uint32_t lasts, const std::string& what, std::function<void()> start, std::function<void()> end = nullptr)
    {
        Event e;
        e.lasts = lasts;
        e.what = what + (lasts ? fmt(" for %.1f s", lasts / 1000.0) : "");
        e.start = std::move(start);
        e.end = std::move(end);
        ev.push_back(e);
        return ev.back();
    }
    // AgOpenWeb's pin config: the boom's sections on the first relays (the seed drill goes by its own page)
    std::vector<uint8_t> pins() const
    {
        std::vector<uint8_t> p;
        if (m.bi.sprayer) for (int i = 1; i <= nSec; i++) p.push_back((uint8_t)i);
        return p;
    }
    bool linked() const { return m.on() && (m.bi.sprayer ? fake::net.wifiOn && m.dev.staUp() : m.dev.cableIn); }
    void willRestart(uint32_t ms = 4000) { mayRestartUntil = w.now() + ms; disturbedUntil = std::max(disturbedUntil, w.now() + ms + 6000); }
    Http post(const std::string& uri, std::map<std::string, std::string> args, const char* pw = PW) { args["pw"] = pw; return m.http(HTTP_POST, uri, args); }
    void watch();
    void drawOne();
};

// Every millisecond
void Round::watch()
{
    const uint64_t now = w.now();
    if (w.aow.sections != sectionsWere) { sectionsWere = w.aow.sections; sectionsAt = now; }
    if (m.loopStuck)
    {
        heldAt = now;
        if (mayRestartUntil >= now) mayRestartUntil++;                  // the restart waits for the loop
        if (chipSilentUntil >= now && chipSilentUntil != ~0ull) chipSilentUntil++;      // and so does a relay chip that answers again
    }
    if (w.aow.on && linked())
        for (int s = 0; s < nSec; s++)
            if (((w.aow.sections >> s) & 1) && ((s < 16 && (w.aow.send239 || flooding)) || (nSec > 16 && w.aow.send229))) askedUntil[s] = now + 2300;   // (229 has them all)
    // (the right password not taken: typed while the loop was held, or flash took no writes)
    if (m.bi.sprayer && m.dev.staPass != fake::net.pass) disturbedUntil = std::max(disturbedUntil, now + 6000);
    if (w.rig && m.on()) litres += w.rig->lpm / 60000.0;
    if (!m.on() && flashTakesAt < now) flashTakesAt++;                  // (nothing is saved while it has no power)
    if (keptLitres >= 0 && flashTakesAt != ~0ull && now > flashTakesAt + 12000 && m.boots == boots) { keptLitres = -1; zeroNotKept = 0; }  // (the next save, 10 s, has them)
    if (m.boots != boots)
    {
        if (now > mayRestartUntil && !nRestart++) restartAt = fmt("at %.1f s", now / 1000.0);
        boots = m.boots;
        disturbedUntil = std::max(disturbedUntil, now + 6000);
        mayReturn += zeroNotKept;
        mayLose += 16;                      // what was sprayed since the last save (10 s)
        if (keptLitres >= 0) { mayLose += std::max(0.0, litres - keptLitres); keptLitres = litres; }   // and while flash refused
    }
    static const char* trace = getenv("RANDOM_TRACE");
    double from = 0, to = 0;
    if (trace && sscanf(trace, "%lf,%lf", &from, &to) == 2 && now >= from * 1000 && now <= to * 1000)
    {
        const std::string is = fmt("module %s, relays %s, asked %s, arrives %d, starts %u", !m.on() ? "off" : m.loopStuck ? "held" : "up", hex(m.relays()).c_str(),
                                   hex(w.aow.on ? w.aow.sections : 0).c_str(), (int)linked(), m.boots);
        static std::string was;
        if (is != was) note(fmt("%.3f s", now / 1000.0), is);
        was = is;
    }
    uint32_t boom = 0;
    for (size_t i = 0; i < rs.size(); i++) if (rs[i]) boom |= 1u << i;
    const uint32_t closed = m.relays() & boom;
    // the relays of no section (the regulating valve's two are the rate control's)
    const uint32_t spare = m.relays() & ~boom & ~(rateControl ? 0xC0u : 0u);
    if (spare && now > chipSilentUntil && !nSpare++) spareAt = fmt("at %.1f s: relays %s, the sections are on %s", now / 1000.0, hex(m.relays()).c_str(), hex(boom).c_str());
    if (now > chipSilentUntil)
        for (size_t i = 0; i < rs.size(); i++)
            // (a loop held until just now: the 2 s count from when it handled the last message, of any kind)
            if (((closed >> i) & 1) && now > askedUntil[rs[i] - 1] + (heldAt && now - heldAt < 2300 ? 2200 : 0) && !nUnasked++)
                unaskedAt = fmt("at %.1f s relay %zu (section %d) is closed, last asked for %.1f s ago", now / 1000.0, i + 1, rs[i],
                                askedUntil[rs[i] - 1] ? (now - askedUntil[rs[i] - 1] + 2300) / 1000.0 : -1.0);
    // (the sections over 16 come in PGN 229 alone, which finds no room among thousands of 239: late until they end)
    if (flooding && nSec > 16) sectionsAt = now;
    if (disturbing || now < disturbedUntil || now - sectionsAt < 300) { wrongMs = 0; return; }
    const uint32_t want = expected(rs, w.aow.sections);
    wrongMs = closed == want ? 0 : wrongMs + 1;
    if (wrongMs > 150 && !nFollow++) followAt = fmt("at %.1f s: relays %s, asked for %s", now / 1000.0, hex(closed).c_str(), hex(want).c_str());
}

// One mistake or failure. Each can be put right again (end), so that the round ends with a module with nothing wrong.
void Round::drawOne()
{
    const uint32_t lasts = draw(0, 3) == 0 ? draw(20, 400) : draw(500, 7000);   // one in four only a moment
    const bool sprayer = m.bi.sprayer;
    for (;;)
    {
        switch (draw(0, 34))
        {
        case 0:
            add(lasts, sprayer ? "the tractor's Wi-Fi gone" : "the network cable out",
                [this, sprayer] { if (sprayer) fake::net.wifiOn = false; else m.dev.cableIn = false; },
                [this, sprayer] { if (sprayer) fake::net.wifiOn = true; else m.dev.cableIn = true; });
            return;
        case 1:
            add(lasts, "AgOpenWeb closed", [this] { w.aow.on = false; },
                [this] { w.aow.on = true; w.aow.startup(false, pins()); });
            return;
        case 2: add(lasts, "the section messages do not arrive (PGN 239)", [this] { w.aow.send239 = false; }, [this] { w.aow.send239 = true; }); return;
        case 3:
            if (sprayer) continue;
            add(lasts, "sections 17 and up do not arrive (PGN 229)", [this] { w.aow.send229 = false; }, [this] { w.aow.send229 = true; });
            return;
        case 4: add(std::min(lasts, 4500u), "the module's loop held", [this] { m.loopStuck = true; }, [this] { m.loopStuck = false; }); return;
        case 5: add(0, "the module's loop held for 5 s: its watchdog restarts it", [this] { m.loopStuck = true; w.run(5000); willRestart(); m.resetBy(ESP_RST_TASK_WDT); }); return;
        case 6: add(lasts, "the module's Wi-Fi core held", [this] { m.core0Stuck = true; }, [this] { m.core0Stuck = false; }); return;
        case 7: case 8:
        {
            const uint32_t off = draw(30, 3000);
            add(0, fmt("the module without power for %.2f s", off / 1000.0), [this, off] { willRestart(off + 4000); m.powerOff(); w.run(off); m.powerOn(); });
            return;
        }
        case 9:
        {
            static const esp_reset_reason_t why[] = { ESP_RST_BROWNOUT, ESP_RST_PANIC, ESP_RST_INT_WDT };
            static const char* const name[] = { "its supply dips", "its program crashes", "its interrupt watchdog" };
            const uint32_t i = draw(0, 2);
            add(0, std::string("the module starts again: ") + name[i], [this, i] { willRestart(); m.resetBy(why[i]); });
            return;
        }
        case 10: case 11: case 12:
        {
            const uint64_t s = ((uint64_t)rnd() | (uint64_t)rnd() << 32) & first(nSec);
            add(0, "sections " + hex(s), [this, s] { w.aow.sections = s; }).harmless = true;
            return;
        }
        case 13:
        {
            const uint32_t n = draw(2, 8), gap = draw(20, 300);
            add(0, fmt("the master button %u times, %u ms apart", n, gap), [this, n, gap] {
                const uint64_t s = w.aow.sections ? w.aow.sections : first(nSec);
                for (uint32_t i = 0; i < n; i++) { w.aow.sections = w.aow.sections ? 0 : s; w.run(gap); }
            }).harmless = true;
            return;
        }
        case 14:
        {
            static const float speeds[] = { 0, 0.3f, 2, 5, 12, 25, 40 };
            const float v = speeds[draw(0, 6)];
            add(0, fmt("drives at %.1f km/h", v), [this, v] { w.aow.kmh = v; }).harmless = true;
            return;
        }
        case 15:
        {
            static const char* const pages[] = { "/", "/api/status", "/api/settings", "/api/scan", "/api/nothing" };
            const char* p = pages[draw(0, 4)];
            add(0, fmt("opens %s on the module's page", p), [this, p] { m.http(HTTP_GET, p); }).harmless = true;
            return;
        }
        case 16:
            // what the page's cards send, with values that are no number, too big, or left out; and without the password
            add(0, "nonsense typed on the page", [this, sprayer] {
                static const char* const odd[] = { "", "-5", "1e9", "abc", "99999999999", "nan", "0", " 3 ", "3,5" };
                const auto v = [this] { return std::string(odd[draw(0, 8)]); };
                const bool right = draw(0, 1);
                if (sprayer)
                {
                    Http st = m.http(HTTP_GET, "/api/settings");
                    post("/api/spray", { { "rate", "240" }, { "nzSp", v() }, { "nzFl", "1.6" }, { "nzBar", v() }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } }, "wrong");
                    post("/api/calib", { { "ppl", v() }, { "pmax", v() } }, "wrong");
                    if (right) post("/api/spray", { { "rate", "240" }, { "nzSp", "0.5" }, { "nzFl", "1.6" }, { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
                }
                else
                {
                    post("/api/relays", { { "first", v() }, { "secs", v() } }, "wrong");
                    if (right) post("/api/relays", { { "first", "1" }, { "secs", std::to_string(nSec) } });
                }
            }).harmless = true;
            return;
        case 17: add(0, "Restart pressed on the page", [this] { willRestart(); post("/api/restart", {}); }); return;
        case 18:
        case 19:
        {
            const uint32_t kind = draw(0, 2);
            static const char* const name[] = { "a photo sent as the module's program", "the other module's program sent", "the program's update breaks off half way" };
            add(0, name[kind], [this, kind] {
                std::vector<uint8_t> f;
                if (kind == 0) for (int i = 0; i < 20000; i++) f.push_back((uint8_t)(i * 31 + 7));
                else
                {
                    const char* root = getenv("BOARDS_REPO");
                    const std::string repo = root && root[0] ? root : "../..";
                    f = kind == 2 ? ownProgram(m) : readFile(repo + (m.bi.sprayer ? "/Seeder/Seeder_ESP32/Seeder_ESP32.ino.bin" : "/Sprayer/Sprayer_ESP32/Sprayer_ESP32.ino.bin"));
                }
                m.uploadBreaksOff = kind == 2;
                m.http(HTTP_POST, "/api/update", { { "pw", PW } }, true, &f, kind ? "Module.ino.bin" : "photo.jpg");
                m.uploadBreaksOff = false;
            });
            return;
        }
        case 20:
        {
            const uint32_t n = draw(50, 500);
            add(0, fmt("%u datagrams of another program", n), [this, n] {
                for (uint32_t i = 0; i < n; i++)
                {
                    std::vector<uint8_t> p(draw(1, 60));
                    for (auto& b : p) b = (uint8_t)rnd();
                    if (draw(0, 2) == 0 && p.size() > 5)
                    {
                        // the program's header and one of its numbers, the checksum wrong
                        static const uint8_t numbers[] = { 239, 229, 238, 236, 235, 201, 202, 200 };
                        std::vector<uint8_t> d(p.begin(), p.end());
                        p = pgn(numbers[draw(0, 7)], d);
                        p.back() ^= 0x55;
                    }
                    else if (p.size() > 1) p[0] = 0x81;
                    w.aow.send(p);
                    if (i % 4 == 0) w.run(1);
                }
            }).harmless = true;
            return;
        }
        case 21: add(0, "AgOpenWeb's start-up messages again", [this] { w.aow.startup(false, pins()); }).harmless = true; return;
        case 22: add(0, "the program looks for modules", [this] { w.aow.sendScan(); }).harmless = true; return;
        case 23:
            if (!sprayer) continue;
            add(lasts, "the pump off", [this] { w.rig->pumpOn = false; }, [this] { w.rig->pumpOn = true; }).harmless = true;
            return;
        case 24:
            if (!sprayer) continue;
            add(lasts, "the pressure sensor's plug out", [this] { w.rig->pressureFitted = false; }, [this] { w.rig->pressureFitted = true; }).harmless = true;
            return;
        case 25:
        {
            if (!sprayer) continue;
            const float bar = (float)draw(0, 12);
            add(0, fmt("the pressure sensor reads %.0f bar for a moment", bar), [this, bar] { w.rig->spike(bar, draw(20, 800)); }).harmless = true;
            return;
        }
        case 26:
            if (!sprayer) continue;
            add(0, "Total back to 0 pressed", [this] {
                const double before = litres;
                const int code = post("/api/total", {}).code;
                if (code != 200 && code != 500) return;
                litres = mayLose = 0;
                if (keptLitres >= 0) keptLitres = 0;
                if (code == 500) zeroNotKept = before;      // (0 on the page, and kept with the next save flash takes)
            }).harmless = true; return;
        case 27:
            if (!sprayer) continue;
            add(lasts, "the flow meter test", [this] { post("/api/flowtest", { { "do", "start" } }); }, [this] { post("/api/flowtest", { { "do", draw(0, 1) ? "stop" : "cancel" } }); }).harmless = true;
            return;
        case 28:
            if (m.board != Board::SeederKC868) continue;
            {
                static const uint8_t chips[] = { 0x24, 0x25, 0x21 };
                const uint8_t c = chips[draw(0, 2)];
                // (its relays stay as they are until it answers: nobody can open them)
                add(lasts, fmt("the relay chip %02X does not answer", c), [this, c] { m.dev.i2cPresent[c] = false; chipSilentUntil = ~0ull; },
                    [this, c] { m.dev.i2cPresent[c] = true; chipSilentUntil = w.now() + 1500; });
            }
            return;
        case 29: add(lasts, "flash takes no writes", [this] { m.dev.flashWritesLeft = 0; if (keptLitres < 0) keptLitres = litres; flashTakesAt = ~0ull; }, [this] { m.dev.flashWritesLeft = -1; flashTakesAt = w.now(); }).harmless = true; return;
        case 34: add(lasts, "flash nearly full: numbers fit, names and lists do not", [this] { m.dev.flashNoRoom = true; }, [this] { m.dev.flashNoRoom = false; }).harmless = true; return;
        case 30:
            add(0, "the program's messages 5 times a millisecond for 0.4 s", [this] {
                flooding = true;
                for (int t = 0; t < 400; t++)
                {
                    for (int k = 0; k < 5; k++)
                        w.aow.send(pgn(239, { 0, 80, 0, 0, 0, 0, (uint8_t)(w.aow.sections & 0xFF), (uint8_t)((w.aow.sections >> 8) & 0xFF) }));
                    w.run(1);
                }
                flooding = false;
            }).harmless = true;
            return;
        case 31:
            if (!sprayer) continue;
            // the tractor Wi-Fi's password typed wrong, and right again later (from the module's own network)
            add(std::max(lasts, 3000u), "a wrong Wi-Fi password saved on the page", [this] { willRestart(); joinTractorWifi(w, m, "trator-errado"); },
                [this] { willRestart(); joinTractorWifi(w, m); });
            return;
        case 32: case 33:
            // what the page says is saved is saved, also with flash taking no writes: looked at after a restart
            add(0, "other settings saved, and the module restarted", [this, sprayer] {
                const std::string odd = std::to_string(draw(1, 9));
                if (!m.on()) return;
                const Http a = sprayer ? post("/api/spray", { { "rate", "24" + odd }, { "nzSp", "0.5" }, { "nzFl", "1.6" }, { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } })
                                       : post("/api/relays", { { "first", "1" }, { "secs", "2" + odd } });
                willRestart();
                m.resetBy(ESP_RST_SW);
                const Json s = m.http(HTTP_GET, "/api/settings").json;
                const int now = (int)s[sprayer ? "rate" : "secs"].num(), typed = atoi(((sprayer ? "24" : "2") + odd).c_str());
                if (a.code == 200 && now != typed && !nLied++) liedAt = fmt("at %.1f s: %d typed, the page said saved, %d after a restart", w.now() / 1000.0, typed, now);
                if (sprayer) post("/api/spray", { { "rate", "240" }, { "nzSp", "0.5" }, { "nzFl", "1.6" }, { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
                else post("/api/relays", { { "first", "1" }, { "secs", std::to_string(nSec) } });
            });
            return;
        }
    }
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

void runRound(Board board, uint32_t seed)
{
    World w;
    std::mt19937 first4(seed * 7919u);
    const bool sprayer = info(board).sprayer, rc = sprayer && first4() % 3 == 0;
    Module& m = rc ? valveSprayer(w, board) : readyModule(w, board);
    Round r(w, m, seed);
    r.nSec = rc ? 6 : sprayer ? 8 : 19;
    r.rs = inARow(m.bi.relays, 1, r.nSec);
    r.rateControl = rc;
    w.aow.toolSections = r.nSec;
    if (rc) must("rate-control-saved", saveRateControl(m, true).code == 200, "the page saves the rate control");
    else if (sprayer) { w.addRig(m); w.aow.startup(false, r.pins()); }
    else w.aow.startup();
    w.run(1000);
    note("set-up", rc ? "a boom of 6 sections, the rate control on with its valve on relays 7 and 8" : fmt("%d sections", r.nSec));

    const uint32_t count = r.draw(3, 9);
    for (uint32_t i = 0; i < count; i++)
    {
        // one in three within a second or so of the one before: that is where they meet
        const uint32_t before = r.ev.empty() ? 0 : r.ev.back().at;
        r.drawOne();
        r.ev.back().at = before && r.draw(0, 2) == 0 ? before + r.draw(0, 1500) : r.draw(500, 30000);
    }
    std::stable_sort(r.ev.begin(), r.ev.end(), [](const Event& a, const Event& b) { return a.at < b.at; });
    std::string told;
    for (size_t i = 0; i < r.ev.size(); i++) told += fmt("%s[%zu] %.1f s %s", i ? "; " : "", i, r.ev[i].at / 1000.0, r.ev[i].what.c_str());
    note("events", told);

    r.boots = m.boots;
    r.mayLose = 0;
    w.aow.sections = first(r.nSec);
    const double total0 = sprayer ? m.status()["spr"]["total"].num() : 0;
    r.litres = total0;
    w.watchers.push_back([&r] { r.watch(); });

    const uint64_t t0 = w.now();
    struct Ending { uint64_t at; size_t i; };
    std::vector<Ending> open;
    const auto doUntil = [&](uint64_t until) {
        for (;;)
        {
            size_t next = open.size();
            for (size_t i = 0; i < open.size(); i++) if (open[i].at <= until && (next == open.size() || open[i].at < open[next].at)) next = i;
            if (next == open.size()) break;
            const Ending e = open[next];
            open.erase(open.begin() + (long)next);
            if (e.at > w.now()) w.run((uint32_t)(e.at - w.now()));
            r.rnd.seed(seed * 64 + (uint32_t)e.i * 2 + 1);
            r.ev[e.i].end();
            if (!r.ev[e.i].harmless) { r.disturbing--; r.disturbedUntil = std::max(r.disturbedUntil, w.now() + 6000); }
        }
        if (until > w.now()) w.run((uint32_t)(until - w.now()));
    };
    // (what an event draws as it starts or ends is its own: the same with other events of the round left out, shrink.py)
    for (size_t i : kept(r.ev.size()))
    {
        doUntil(t0 + r.ev[i].at);
        Event& e = r.ev[i];
        if (!e.harmless) r.disturbing++;
        r.rnd.seed(seed * 64 + (uint32_t)i * 2);
        e.start();
        if (e.end) open.push_back({ w.now() + e.lasts, i });
        else if (!e.harmless) { r.disturbing--; r.disturbedUntil = std::max(r.disturbedUntil, w.now() + 6000); }
    }
    doUntil(std::max(w.now(), t0 + 30000) + 8000);

    must("spare", !r.nSpare, "a relay that follows no section never closes", r.spareAt);
    must("unasked", !r.nUnasked, "a relay is closed only for a section the program asked for in the last 2.3 s", r.unaskedAt);
    must("follows", !r.nFollow, "with nothing wrong the relays are what the program asks for, whatever is done on the page", r.followAt);
    must("no-restart", !r.nRestart, "the module starts again only when something made it", r.restartAt);
    must("saved-is-saved", !r.nLied, "what the page says is saved is still there after a restart", r.liedAt);
    if (rc) must("valve-both", w.rig->regBothMs == 0, "the regulating valve is never turned both ways at once", fmt("%u ms", w.rig->regBothMs));

    // Everything put right: the program starts again, every section on, then off
    if (sprayer && m.dev.staPass != fake::net.pass) { r.willRestart(); joinTractorWifi(w, m); }      // (flash took no writes when it was typed right)
    w.aow.kmh = 8;
    w.aow.sections = 0;
    w.aow.startup(false, r.pins());
    w.run(7000);
    w.aow.sections = first(r.nSec);
    w.run(200);
    std::string bad;
    int n = 0;
    for (int t = 0; t < 300; t++)
    {
        w.run(10);
        uint32_t got = m.relays();
        if (rc) got &= 0x3F;
        if (got != expected(r.rs, w.aow.sections) && !n++) bad = fmt("relays %s, asked for %s", hex(got).c_str(), hex(expected(r.rs, w.aow.sections)).c_str());
    }
    must("works-again", n == 0, "everything put right, every section works, with no restart", bad);
    if (sprayer)
    {
        // the flow meter's pulses while the module was off are nobody's; a restart loses what was not saved yet
        const double total = m.status()["spr"]["total"].num();
        must("litres", total <= r.litres + r.mayReturn + 3 && total >= r.litres - r.mayLose - 3, "the litres applied are those that went through the meter (10 s of them lost at each restart, at most)",
             fmt("%.1f L on the page, %.1f L sprayed, at most %.0f lost", total, r.litres, r.mayLose));
    }
    w.aow.sections = 0;
    w.run(300);
    must("closes", (m.relays() & (rc ? 0x3Fu : ~0u)) == 0, "the master off: every section closes", hex(m.relays()));
    statusAlwaysJson(m);
}

// The rounds as scenarios of their own, each on the board its number gives
struct AddRounds
{
    AddRounds()
    {
        const char* n = getenv("RANDOM_ROUNDS");
        const char* f = getenv("RANDOM_FIRST");
        const uint32_t rounds = n ? (uint32_t)atol(n) : 24, from = f ? (uint32_t)atol(f) : 1;
        for (uint32_t s = from; s < from + rounds; s++)
            chk::registry().push_back({ User::Random, fmt("random-%u-", s), fmt("mistakes and failures drawn at random, round %u", s),
                                        { allBoards()[s % 4] }, [s](Board b) { runRound(b, s); } });
    }
} addRounds;
}
