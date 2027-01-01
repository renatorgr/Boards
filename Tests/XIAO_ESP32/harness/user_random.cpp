/* user_random.cpp - user 6: makes mistakes drawn at random, while things break at random.
   Part of the XIAO test harness (folder Tests/XIAO_ESP32 of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The other users make the mistakes somebody thought of. This one draws them: each round a tablet steers through the WiFi
// bridge for half a minute, with some mistakes (the page used while steering, wrong files, a second program) and some
// failures (the link's wires, the power of either board, weak phones), their order, their moment and how long they last
// drawn from the round's number. The same number is always the same round (the Teensy and the module harness have the
// same user: Tests/Teensy_AiO, Tests/ESP32_Modules).
//
// What must always hold:
//   the rules the bench watches every millisecond (World::Rules: what may pass the bridge, where its data goes, the answers)
//   steer-gap       with nothing wrong on the link, steering data keeps reaching the Teensy, whatever is done on the page
//   no-restart      the XIAO restarts only when the user asked for it, and never under the steering
//   steers-again    with everything put right, the tablet steers through the bridge again
//
// RANDOM_ROUNDS  how many rounds (24)        RANDOM_FIRST  the number of the first one (1)
// RANDOM_KEEP    only these of a round's events, as "0,3,5" (Tests/tools/shrink.py takes them away one by one)
// RANDOM_TRACE   set: each change of who has the module, the steering and the two boards, in the report's numbers
#include "helpers.h"
#include <algorithm>
#include <random>
#include <sstream>

using namespace h;

namespace
{
const char* const PW = "trator-2026";

struct Event
{
    uint32_t at = 0, lasts = 0;             // ms from the round's start; 0: done at once
    std::string what;
    std::function<void()> start, end;
    bool breaksLink = false;                // the steering data may stop: the tablet's, the wires', a board's own fault
};

struct Round
{
    World&       w;
    std::mt19937 rnd;
    std::vector<Event> ev;
    struct Asked { int id; std::function<void(const Reply&)> then; };
    std::vector<Asked> asked;
    // what broke a rule of the bench's own (helpers.h), but for what a fault of the link explains, in that moment and 3 s on:
    // with a wire cut what the Teensy said (who has the module) did not arrive, it says it again at 1 Hz; with noise a
    // frame whose errors cancel out in its 8-bit sum passes as good, one in 256
    std::vector<std::string> passed, dest;
    size_t       passedSeen = 0, destSeen = 0;
    uint64_t     noiseUntil = 0, cutUntil = 0;
    int          broken = 0;                // what breaks the link, still going on
    uint64_t     brokenUntil = 0;
    int          allowed = 0;               // restarts the page said it would do
    size_t       restartsSeen = 0;
    int          under = 0, unasked = 0;
    std::string  underAt, unaskedAt;
    uint64_t     steeringSince = 0;
    uint32_t     gapMs = 0;
    std::string  gapAt;
    uint32_t     offs = 0;

    Round(World& world, uint32_t seed) : w(world), rnd(seed) {}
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
    void ask(const std::string& req, const Link& l = Link(), std::function<void(const Reply&)> then = nullptr) { asked.push_back({ w.ask(req, l), then }); }
    // A request that restarts the XIAO when it is taken: counted only when the page said yes
    void askRestart(const std::string& req, const Link& l = Link()) { ask(req, l, [this](const Reply& r) { if (r.code == 200) allowed++; }); }
    Link phone()
    {
        Link l;
        l.ipLast = (uint8_t)draw(20, 24);
        switch (draw(0, 9))
        {
        case 0: l.upPerMs = draw(1, 20); l.downPerMs = draw(5, 50); break;                     // a slow link
        case 1: l.stallAt = draw(1, 400); l.stallMs = draw(500, 18000); break;                  // the request in two pieces
        case 2: l.vanishAt = draw(1, 400); l.cutOk = true; break;                               // gone in the middle
        case 3: l.closeAt = draw(1, 400); l.cutOk = true; break;                                // the tab closed
        case 4: l.deafAt = draw(1, 20000); l.cutOk = true; break;                               // takes no more of the answer
        case 5: l.idleFirstMs = draw(100, 6000); break;                                         // a spare connection
        case 6: l.dripAt = draw(1, 300); l.dripBytes = draw(1, 8); l.dripEveryMs = draw(100, 1000); l.cutOk = true; break;
        }
        l.patienceMs = 20000;
        return l;
    }
    void tick();
    void run(uint32_t ms) { for (const uint64_t until = fake::clockMs + ms; fake::clockMs < until;) { w.run(1); tick(); } }    // (a pass of its loop can take more)
    void drawOne();
};

void Round::tick()
{
    const uint64_t now = fake::clockMs;
    if (w.noise > 0) noiseUntil = now + 3000;
    if (w.wireCut || w.cutToXiao) cutUntil = now + 3000;
    for (; passedSeen < w.rules.passed.size(); passedSeen++)
        if (now > noiseUntil && !(now <= cutUntil && has(w.rules.passed[passedSeen], "while a program on the cable"))) passed.push_back(w.rules.passed[passedSeen]);
    for (; destSeen < w.rules.dest.size(); destSeen++)
        if (now > noiseUntil) dest.push_back(w.rules.dest[destSeen]);
    for (size_t i = 0; i < asked.size();)
    {
        const Reply& r = w.reply(asked[i].id);
        if (!r.done && !r.failed) { i++; continue; }
        if (asked[i].then) asked[i].then(r);
        asked.erase(asked.begin() + (long)i);
    }
    // (steering data through the bridge: with a program on the cable the module is that one's)
    const bool steering = w.teensy.steering() && w.teensy.brState == 2;
    if (getenv("RANDOM_TRACE"))
    {
        const std::string is = fmt("module has %s, told %u, steering %d, tablet %s, XIAO %s, Teensy %s, wires %s", w.teensy.brState == 2 ? "the tablet" : w.teensy.brState ? "the cable" : "nobody",
                                   w.teensy.told, (int)w.teensy.steering(), !w.tab.on ? "away" : w.tab.engaged ? "steers" : "on", w.xiao.on ? "on" : "off", w.teensy.on ? "on" : "off",
                                   w.wireCut ? "off" : w.cutToXiao ? "not to the XIAO" : w.cutToTeensy ? "not to the Teensy" : "on");
        static std::string was;
        if (is != was) note(fmt("%.3f s", now / 1000.0), is);
        was = is;
    }
    if (!steering) steeringSince = 0;
    else if (!steeringSince) steeringSince = now;
    while (restartsSeen < w.xiao.restarts.size())
    {
        const esp_reset_reason_t why = w.xiao.restarts[restartsSeen++];
        if (why != ESP_RST_SW || allowed-- <= 0) { if (!unasked++) unaskedAt = fmt("at %.1f s: %s", now / 1000.0, reasonText(why)); }
        // (with the link's wires off it cannot hear that the tablet still steers)
        if (steeringSince && now - steeringSince > 1000 && !broken && !under++) underAt = fmt("at %.1f s, %.1f s into the steering", now / 1000.0, (now - steeringSince) / 1000.0);
        brokenUntil = std::max(brokenUntil, now + 12000);
    }
    // the gaps in the steering data, while nothing is wrong with the link and the tablet steers
    const bool good = !broken && now >= brokenUntil && w.tab.on && w.tab.engaged && w.xiao.on && w.teensy.on;
    if (good && !w.steerWatch_) { w.steerWatch_ = true; w.steerLastMs_ = now; w.rules.worstSteerGapMs = 0; offs = w.teensy.steerOffs; }
    if (!good) w.steerWatch_ = false;
    if (w.steerWatch_ && w.rules.worstSteerGapMs > gapMs) { gapMs = w.rules.worstSteerGapMs; if (gapMs >= 1000 && gapAt.empty()) gapAt = fmt("at %.1f s", now / 1000.0); }
}

void Round::drawOne()
{
    const uint32_t lasts = draw(0, 3) == 0 ? draw(20, 400) : draw(500, 8000);   // one in four only a moment
    for (;;)
    {
        switch (draw(0, 30))
        {
        case 0: add(lasts, "the link's wires off", [this] { w.wireCut = true; }, [this] { w.wireCut = false; }).breaksLink = true; return;
        case 1: add(lasts, "the wire from the Teensy to the XIAO off", [this] { w.cutToXiao = true; }, [this] { w.cutToXiao = false; }).breaksLink = true; return;
        case 2: add(lasts, "the wire from the XIAO to the Teensy off", [this] { w.cutToTeensy = true; }, [this] { w.cutToTeensy = false; }).breaksLink = true; return;
        case 3: add(lasts, "noise on the link, one byte in 300", [this] { w.noise = 1 / 300.0; }, [this] { w.noise = 0; }).breaksLink = true; return;
        case 4: add(0, "the Teensy restarts", [this] { w.teensy.restart(draw(1500, 4000)); }).breaksLink = true; return;
        case 5: add(std::max(lasts, 100u), "the XIAO without power", [this] { w.xiao.powerOff(); }, [this] { w.xiao.powerOn(); }).breaksLink = true; return;
        case 6: add(lasts, "the tablet away", [this] { w.tab.on = false; }, [this] { w.tab.on = true; }).breaksLink = true; return;
        case 7: case 8:
            add(lasts, "AutoSteer off", [this] { w.tab.engaged = false; }, [this] { w.tab.engaged = true; }).breaksLink = true;
            return;
        case 9: case 10: case 11:
        {
            static const char* const pages[] = { "/", "/api/state", "/api/log?since=0", "/api/settings", "/api/scan", "/generate_204", "/nothing", "/%00%ff" };
            const char* p = pages[draw(0, 7)];
            add(0, fmt("a phone opens %s", p), [this, p] { ask(GET(p), phone()); });
            return;
        }
        case 12: add(0, "the module's page opened through the XIAO", [this] { Link l = phone(); l.port = 8080; l.cutOk = true; ask(GET("/", w.hostFor(l)), l); }); return;
        case 13: add(0, "the settings saved with a wrong password", [this] { ask(POST("/api/settings", settings("wrong", w.knownSsid, "", false)), phone()); }); return;
        case 14: add(0, "Restart pressed on the page", [this] { askRestart(POST("/api/restart", { { "pw", PW } }), phone()); }); return;
        case 15: add(0, "the settings saved as they are", [this] { askRestart(POST("/api/settings", settings(PW, w.knownSsid, "", true)), phone()); }); return;
        case 16: case 17:
        {
            const uint32_t kind = draw(0, 3);
            static const char* const name[] = { "a photo sent as the XIAO's program", "the program of the other XIAO sent", "the XIAO's program sent", "the XIAO's program sent, with a wrong password" };
            add(0, name[kind], [this, kind] {
                std::vector<uint8_t> f;
                if (kind == 0) for (int i = 0; i < 20000; i++) f.push_back((uint8_t)(i * 31 + 7));
                else f = makeImage(info(kind == 1 ? (w.xiao.kit == Kit::C3 ? Kit::S3 : Kit::C3) : w.xiao.kit).chip, 40000);
                Link l = phone();
                l.upPerMs = std::min<size_t>(l.upPerMs, 200);
                askRestart(UPLOAD(std::string("/update?pw=") + (kind == 3 ? "wrong" : PW), "file.bin", f), l);
            });
            return;
        }
        case 18: add(0, "a .hex for the Teensy sent from the XIAO's page", [this] {
                Link l = phone();
                l.upPerMs = std::min<size_t>(l.upPerMs, 100);
                ask(UPLOAD(std::string("/api/teensy-update?pw=") + PW, "aio.hex", makeHex(60000)), l);
            }); return;
        case 19: add(lasts, "a second tablet with the program", [this] { w.tab2.ipLast = 3; w.tab2.on = true; w.tab2.engaged = draw(0, 1); }, [this] { w.tab2.on = false; }); return;
        case 20: add(lasts, "a program on the network cable", [this] { w.teensy.cable = true; }, [this] { w.teensy.cable = false; }).breaksLink = true; return;
        case 21:
        {
            const uint32_t n = draw(0, 4);
            add(lasts, fmt("section module .%u on the WiFi", 123 + n), [this, n] { w.mod[n].ipLast = (uint8_t)(123 + n); w.mod[n].on = true; }, [this, n] { w.mod[n].on = false; });
            return;
        }
        case 22: add(lasts, "a module that sends at 3000 Hz", [this] { w.mod[0].on = true; w.mod[0].extraPerMs = 3; }, [this] { w.mod[0].on = false; w.mod[0].extraPerMs = 0; }); return;
        case 23: add(lasts, "the bridge flooded at 5000 Hz", [this] { w.tab.extraPerMs = 5; }, [this] { w.tab.extraPerMs = 0; }); return;
        case 24: add(lasts, "corrections (NTRIP) too", [this] { w.tab.rtcmEveryMs = 25; }, [this] { w.tab.rtcmEveryMs = 0; }); return;
        case 25: add(0, "typed on the USB monitor", [this] { static const char* const t[] = { "status", "help", "nonsense", "" }; w.usb(t[draw(0, 3)]); }); return;
        case 26: add(0, "other networks searched for", [this] { ask(GET("/api/scan"), phone()); }); return;
        case 27:
        {
            static const char* const nets[] = { "300.1.2", "192.168.1", "0.0.0", "abc", "127.0.0" };
            const char* n = nets[draw(0, 4)];
            add(0, fmt("the module's subnet typed %s with a wrong password", n), [this, n] { ask(POST("/api/subnet", { { "pw", "wrong" }, { "subnet", n } }), phone()); });
            return;
        }
        case 28: add(0, "odd packets to the bridge", [this] {
                for (int i = 0; i < 60; i++)
                {
                    std::vector<uint8_t> p(draw(1, 300));
                    for (auto& b : p) b = (uint8_t)rnd();
                    if (i % 3 == 0) { p = packet((uint8_t)rnd(), p.size() > 200 ? std::vector<uint8_t>(p.begin(), p.begin() + 200) : p); p.back() ^= 0x55; }
                    w.tab.send(draw(0, 1) ? 8888 : 2233, p, draw(0, 1));
                    run(1);
                }
            }); return;
        case 29: add(0, "the Teensy's previous firmware asked back, with a wrong password", [this] { ask(POST("/api/teensy-revert", { { "pw", "wrong" } }), phone()); }); return;
        case 30: add(lasts, "an AgOpenWeb on the farm's WiFi that says it is the tablet", [this] { w.far.otherNet = true; w.far.forged = true; w.far.engaged = true; w.far.on = true; }, [this] { w.far.on = false; }); return;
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

void runRound(Kit kit, uint32_t seed)
{
    World w(kit);
    w.bridgeSaved(PW);
    w.start();
    w.run(3000);
    if (!beginSteer(w)) return;
    Round r(w, seed);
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

    const uint64_t t0 = fake::clockMs;
    const auto now = [] { return fake::clockMs; };
    struct Ending { uint64_t at; size_t i; };
    std::vector<Ending> open;
    const auto over = [&](const Event& e) { if (e.breaksLink) { r.broken--; r.brokenUntil = std::max(r.brokenUntil, now() + 12000); } };
    const auto doUntil = [&](uint64_t until) {
        for (;;)
        {
            size_t next = open.size();
            for (size_t i = 0; i < open.size(); i++) if (open[i].at <= until && (next == open.size() || open[i].at < open[next].at)) next = i;
            if (next == open.size()) break;
            const Ending e = open[next];
            open.erase(open.begin() + (long)next);
            if (e.at > now()) r.run((uint32_t)(e.at - now()));
            r.rnd.seed(seed * 64 + (uint32_t)e.i * 2 + 1);
            r.ev[e.i].end();
            over(r.ev[e.i]);
        }
        if (until > now()) r.run((uint32_t)(until - now()));
    };
    // (what an event draws as it starts or ends is its own: the same with other events of the round left out, shrink.py)
    for (size_t i : kept(r.ev.size()))
    {
        doUntil(t0 + r.ev[i].at);
        Event& e = r.ev[i];
        if (e.breaksLink) r.broken++;
        r.rnd.seed(seed * 64 + (uint32_t)i * 2);
        e.start();
        if (e.end) open.push_back({ now() + e.lasts, i });
        else over(e);
    }
    doUntil(std::max<uint64_t>(now(), t0 + 30000) + 15000);

    // Everything put right: autosteer off, a while later on again
    w.tab.engaged = false;
    r.run(30000);                               // (phones still waiting give up)
    w.tab.engaged = true;
    r.brokenUntil = now() + 8000;               // (the gap is looked at from the first steering on)
    while (now() < r.brokenUntil && !w.teensy.steering()) r.run(1);
    const bool ok = w.teensy.steering();
    const uint32_t gapBefore = r.gapMs;
    r.gapMs = 0;
    r.brokenUntil = now();
    r.run(5000);
    must("steers-again", ok && r.gapMs < 1000, "Everything put right, the tablet steers through the bridge again",
         fmt("steering %d, bridge state %u, %u ms without steering data, XIAO %s", (int)ok, w.teensy.brState, r.gapMs, w.xiao.on ? "on" : "off"));
    r.gapMs = gapBefore;
    w.tab.engaged = false;
    r.run(3000);
    const JsonDoc s = w.state();
    must("page", !s["ver"].str().empty(), "... and its page answers", "no answer");
    r.tick();

    must("rule-pass", r.passed.empty(), "Nothing reached the Teensy through the WiFi bridge that should not", firstOf(r.passed));
    must("rule-dest", r.dest.empty(), "The Teensy's data for the program went to that program only, as the Teensy sent it", firstOf(r.dest));
    must("rule-answers", w.rules.answers.empty(), "Every answer to a browser was well formed (HTTP, its length, valid JSON)", firstOf(w.rules.answers));
    must("rule-lock", w.dev.lockErrors == 0, "The loop and the link task never gave back a lock they did not hold", fmt("%u time(s)", w.dev.lockErrors));
    must("steer-gap", r.gapMs < 1000, "With nothing wrong on the link, steering data keeps reaching the Teensy, whatever is done on the page", fmt("%u ms without it, %s", r.gapMs, r.gapAt.c_str()));
    must("no-restart", !r.unasked, "The XIAO restarts only when the page said it would", r.unaskedAt);
    must("no-restart-steering", !r.under, "... and never while the tablet steers through it", r.underAt);
}

// The rounds as scenarios of their own: one in four on the other XIAO
struct AddRounds
{
    AddRounds()
    {
        const char* n = getenv("RANDOM_ROUNDS");
        const char* f = getenv("RANDOM_FIRST");
        const uint32_t rounds = n ? (uint32_t)atol(n) : 24, from = f ? (uint32_t)atol(f) : 1;
        for (uint32_t s = from; s < from + rounds; s++)
            registry().push_back({ User::Random, fmt("random-%u-", s), fmt("Mistakes and failures drawn at random, round %u", s),
                                   { s % 4 ? Kit::C3 : Kit::S3 }, [s](Kit k) { runRound(k, s); } });
    }
} addRounds;
}
