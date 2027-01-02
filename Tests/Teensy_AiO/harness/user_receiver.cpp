/* user_receiver.cpp - a GPS receiver that answers the module's questions: a u-blox (its settings read and written) and a
   UM982 with its three ports at speeds of their own; the corrections' way to it; updates given up, a kept firmware damaged.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2027 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"
#include <map>

using namespace bench;
using namespace chk;

namespace
{
// What the module sends the receiver, as it comes (only what was sent at the receiver's speed)
struct Hears
{
    World& w;
    uint32_t seen;
    std::string in;
    explicit Hears(World& w_) : w(w_), seen(w_.rx.bytesFromModule) { w.rx.answers = true; }
    void take()
    {
        const uint32_t n = w.rx.bytesFromModule - seen;
        seen = w.rx.bytesFromModule;
        const std::string& f = w.rx.fromModule;
        in += f.substr(f.size() - std::min<size_t>(n, f.size()));
        if (in.size() > 8192) in.erase(0, 4096);
    }
    void send(const std::string& s) { for (char c : s) w.rx.wire.push_back((uint8_t)c); }
};

// A ZED-F9P: what it is (MON-VER), all its settings (CFG-VALGET, 64 a page) and a write (CFG-VALSET)
struct Ublox : Hears
{
    int n = 500;                        // settings it has, 8 bytes each, every one other than its default
    bool flashTaken = true;             // false: a write to the flash is refused
    uint32_t writeMs = 0;               // how long it takes to answer a write
    std::map<uint32_t, int64_t> lastWrite;   // the settings of the last write it got
    int writes = 0, layers = 0;
    bool speedRefused = false;          // a write with its port's speed is refused, whatever the layers
    bool quietAfterSpeed = false;       // it sends nothing by itself from the speed taken to the next write (its positions off until then)
    std::string late;                   // the answer on its way
    uint64_t lateAt = 0;
    uint32_t readMs = 0, firstReadMs = 0;    // how long it takes to answer a read, and the next one alone (0: as the others)
    std::deque<std::pair<uint64_t, std::string>> reads;    // those answers on their way
    using Hears::Hears;

    static int size(uint32_t key) { const int z = (key >> 28) & 7; return z <= 2 ? 1 : z == 3 ? 2 : z == 4 ? 4 : 8; }
    static std::string frame(uint8_t cls, uint8_t id, const std::string& p)
    {
        std::string f = { (char)cls, (char)id, (char)(p.size() & 0xFF), (char)(p.size() >> 8) };
        f += p;
        uint8_t a = 0, b = 0;
        for (char c : f) { a += (uint8_t)c; b += a; }
        return std::string("\xB5\x62") + f + (char)a + (char)b;
    }
    static void le(std::string& s, uint64_t v, int k) { while (k--) { s += (char)(v & 0xFF); v >>= 8; } }
    static uint64_t rd(const std::string& s, size_t at, int k) { uint64_t v = 0; while (k--) v = v << 8 | (uint8_t)s[at + k]; return v; }

    void step()
    {
        take();
        if (!late.empty() && fake::clockUs >= lateAt) { send(late); late.clear(); }
        for (size_t i = 0; i < reads.size(); )
            if (fake::clockUs >= reads[i].first) { send(reads[i].second); reads.erase(reads.begin() + i); } else i++;
        for (;;)
        {
            const size_t at = in.find("\xB5\x62");
            if (at == std::string::npos) { in = !in.empty() && in.back() == '\xB5' ? "\xB5" : ""; return; }   // (a slow port: a byte at a time)
            if (in.size() < at + 8) return;
            const size_t len = rd(in, at + 4, 2);
            if (in.size() < at + 8 + len) return;
            const uint8_t cls = (uint8_t)in[at + 2], id = (uint8_t)in[at + 3];
            const std::string p = in.substr(at + 6, len);
            in.erase(0, at + 8 + len);
            if (cls == 0x0A && id == 0x04 && !len)
            {
                std::string v(130, '\0');
                v.replace(0, 12, "EXT CORE 1.0");
                v.replace(30, 8, "00190000");
                v.replace(40, 14, "FWVER=HPG 1.32");
                v.replace(70, 11, "MOD=ZED-F9P");
                v.replace(100, 13, "PROTVER=27.31");
                send(frame(0x0A, 0x04, v));
            }
            else if (cls == 0x06 && id == 0x8B && len >= 8) read(p);
            else if (cls == 0x06 && id == 0x8A && len >= 8) write(p);
        }
    }
    void read(const std::string& p)
    {
        const bool dflt = p[1] == 7;
        std::string a = std::string("\x01") + p[1] + p.substr(2, 2);
        const uint32_t k0 = (uint32_t)rd(p, 4, 4);
        if ((k0 & 0x0FFF0000) == 0x0FFF0000)
            for (int i = (int)rd(p, 2, 2), e = std::min(n, i + 64); i < e; i++) { le(a, 0x50F00000u + i, 4); le(a, dflt ? 0 : 1000 + i, 8); }
        else
            for (size_t o = 4; o + 4 <= p.size(); o += 4) { const uint32_t k = (uint32_t)rd(p, o, 4); le(a, k, 4); le(a, dflt ? 0 : 1, size(k)); }
        a = frame(0x06, 0x8B, a) + frame(0x05, 0x01, std::string("\x06\x8B"));
        if (!readMs) { send(a); return; }
        reads.push_back({ fake::clockUs + (firstReadMs ? firstReadMs : readMs) * 1000ull, a });
        firstReadMs = 0;
    }
    void write(const std::string& p)
    {
        writes++;
        layers = p[1];
        lastWrite.clear();
        for (size_t o = 4; o + 4 <= p.size(); )
        {
            const uint32_t k = (uint32_t)rd(p, o, 4);
            lastWrite[k] = (int64_t)rd(p, o + 4, size(k));
            o += 4 + size(k);
        }
        const auto speed = lastWrite.find(0x40520001u);        // CFG-UART1-BAUDRATE
        const bool refused = ((layers & 4) && !flashTaken) || (speed != lastWrite.end() && speedRefused);
        if (!refused && speed != lastWrite.end()) { w.rx.baud = (uint32_t)speed->second; w.rx.rateHz = quietAfterSpeed ? 0 : 10; }   // (its answer comes at the new speed)
        else if (!refused && w.rx.rateHz == 0) w.rx.rateHz = 10;
        late = frame(0x05, refused ? 0x00 : 0x01, std::string("\x06\x8A"));
        lateAt = fake::clockUs + writeMs * 1000ull;
    }
};

// A UM982: its three ports each at a speed of their own, the module on one of them
struct Um982 : Hears
{
    uint32_t com[3];
    int wired;                          // the module's port, 0..2
    int speedLost = 0;                  // so many commands with another speed for that port do not reach it whole
    int answersLost = 0;                // at 460800 so many of its answers do not reach the module
    Um982(World& w_, std::array<uint32_t, 3> c, int wired_) : Hears(w_), com{ c[0], c[1], c[2] }, wired(wired_) { w.rx.baud = com[wired]; }
    static std::string line(const std::string& s)
    {
        uint8_t x = 0;
        for (size_t i = 1; i < s.size(); i++) x ^= (uint8_t)s[i];
        return s + fmt("*%02X\r\n", x);
    }
    void step()
    {
        take();
        size_t e;
        while ((e = in.find("\r\n")) != std::string::npos)
        {
            std::string c = in.substr(0, e);
            in.erase(0, e + 2);
            size_t a = c.size();
            while (a && c[a - 1] >= ' ' && c[a - 1] <= '~') a--;       // (after a question in UBX)
            command(c.substr(a));
        }
    }
    void command(const std::string& c)
    {
        int k = 0;
        unsigned long b = 0;
        if (c.empty()) return;
        if (sscanf(c.c_str(), "CONFIG COM%d %lu", &k, &b) == 2 && k >= 1 && k <= 3)
        {
            if (k - 1 == wired && b != com[wired] && speedLost > 0) { speedLost--; return; }
            com[k - 1] = (uint32_t)b;
            if (k - 1 == wired) w.rx.baud = (uint32_t)b;               // (its answer comes at the new speed)
        }
        if (answersLost > 0 && com[wired] == 460800) { answersLost--; return; }
        send(line("$command," + c + ",response: OK"));
        if (c == "VERSIONA") send("#VERSIONA,97,GPS,FINE,2294,472398000,0,0,18,921;\"UM982\",\"R4.10Build11826\",\"HRPT00-S10C-P\"*6e81c92f\r\n");
        if (c == "CONFIG")
            for (int i = 0; i < 3; i++) send(line(fmt("$CONFIG,COM%d,CONFIG COM%d %u", i + 1, i + 1, com[i])));
        if (c == "MASK") send(line("$CONFIG,MASK,MASK 5.0"));
        if (c == "UNILOGLIST") send(fmt("#UNILOGLIST,97,GPS,FINE,2294,472398000,0,0,18,921;\r\n<\t3\r\n<\tGPGGA COM%d 0.1\r\n<\tGPVTG COM%d 0.1\r\n<\tGPHPR COM%d 0.1\r\n",
                                        wired + 1, wired + 1, wired + 1));
        if (c == "MODE") send("#MODE,97,GPS,FINE,2294,472398000,0,0,18,921;MODE ROVER SURVEY,*1B\r\n");
    }
};

void type(World& w, const char* t) { for (; *t; t++) w.aio.dev.serial[0].put((uint8_t)*t); }      // on the USB port, as AgIO's tool
template <class T> void answers(World& w, T& r) { w.watchers.push_back([&r] { r.step(); }); }
}

SCENARIO(User::Careful, "ublox-settings-file", "Downloads all the receiver's settings on a slow connection while autosteer steers", { Kit::F9pIbt2 })
{
    World w(kit);
    Ublox r(w);
    answers(w, r);
    w.startUp();
    w.runUntil([&] { return w.status()["gnss"]["model"].str() == "ZED-F9P"; }, 30000);
    w.run(15000);                                       // (its own check and its settings read)
    const size_t mark = w.aio.logMark();
    Http h = w.http("POST", "/api/gps", "act=ckdump&port=0");
    w.runUntil([&] { return w.http("GET", "/api/rxdump").code == 200; }, 60000);
    must("read", h.code == 200, "Reads all the settings of the receiver", fmt("HTTP %d %s; %s", h.code, h.body.substr(0, 80).c_str(), w.aio.logLine("settings", mark).c_str()));
    steerFor(w, 6, 4000);
    w.aio.dev.conns.push_back(std::make_unique<fake::TcpConn>());
    fake::TcpConn* c = w.aio.dev.conns.back().get();
    for (char ch : std::string("GET /api/rxdump HTTP/1.1\r\nHost: 192.168.5.126\r\nConnection: close\r\n\r\n")) c->toModule.push_back((uint8_t)ch);
    c->pcReads = false;                                 // a phone at the edge of the WiFi takes nothing for a while
    w.aio.dev.listenQueue.push_back(c);
    w.aio.resetLoopMax();
    w.run(2000);
    must("steers-on", w.engaged() && w.aio.loopMaxUs < 20000 && c->fromModule.size() > 1000, "The steering loop goes on while the browser takes nothing",
         fmt("longest loop() %.1f ms, steering %d, %zu bytes taken", w.aio.loopMaxUs / 1000.0, (int)w.engaged(), c->fromModule.size()));
    c->pcReads = true;
    w.runUntil([&] { return c->moduleClosed; }, 10000);
    const std::string& f = c->fromModule;
    const size_t he = f.find("\r\n\r\n"), cl = f.find("Content-Length: ");
    const size_t want = cl == std::string::npos ? 0 : (size_t)atoi(f.c_str() + cl + 16), got = he == std::string::npos ? 0 : f.size() - he - 4;
    // the last of the 500: key 0x50F001F3, value 1499, as u-center writes them
    must("whole", want > 16384 && got == want && f.find("F3 01 F0 50 DB 05 00 00 00 00 00 00") != std::string::npos,
         "... and then gets the whole file, longer than the module's own buffer", fmt("%zu of %zu bytes", got, want));
    size_t lines = 0, items = 0;
    for (size_t i = he; i != std::string::npos && (i = f.find("CFG-VALGET - ", i)) != std::string::npos; i++) lines++;
    for (size_t i = he; i != std::string::npos && (i = f.find(" F0 50 ", i)) != std::string::npos; i++) items++;
    must("once-each", lines == 8 && items == 500, "... every setting once", fmt("%zu lines, %zu settings", lines, items));
    must("no-restart", w.aio.boots == 1, "No restart", fmt("%u starts", w.aio.boots));
    reportRules(w);
}

// An answer that comes after the module has asked again: it is not the answer to the question that follows
SCENARIO(User::FieldFailures, "ublox-settings-late-answer", "Downloads the receiver's settings, and the receiver answers the first question late", { Kit::F9pIbt2 })
{
    World w(kit);
    Ublox r(w);
    answers(w, r);
    w.startUp();
    w.runUntil([&] { return w.status()["gnss"]["model"].str() == "ZED-F9P"; }, 30000);
    w.run(15000);
    r.readMs = 200;
    r.firstReadMs = 2100;                               // (the module waits 2 s)
    w.http("POST", "/api/gps", "act=ckdump&port=0");
    w.runUntil([&] { return w.http("GET", "/api/rxdump").code == 200; }, 60000);
    const std::string f = w.http("GET", "/api/rxdump").body;
    size_t items = 0;
    for (size_t i = 0; (i = f.find(" F0 50 ", i)) != std::string::npos; i++) items++;
    must("all", items == 500, "Every setting that is not the factory's is in the file", fmt("%zu of 500 settings", items));
}

SCENARIO(User::Careless, "ublox-write-twice", "Presses Write on the GPS tab, changes another setting and presses it again before the receiver has answered", { Kit::F9pIbt2 })
{
    World w(kit);
    Ublox r(w);
    answers(w, r);
    w.startUp();
    w.runUntil([&] { return w.status()["gnss"]["model"].str() == "ZED-F9P"; }, 30000);
    w.run(15000);
    r.flashTaken = false;                               // its flash refuses: the module writes again without it
    r.writeMs = 400;
    r.writes = 0;
    const Http a = w.http("POST", "/api/gps", "act=write&rate=100");
    w.runUntil([&] { return r.writes == 1; }, 2000);
    const Http b = w.http("POST", "/api/gps", "act=write&dyn=4");
    w.run(2000);
    must("second-refused", a.code == 200 && b.code == 409, "The second is refused while the first is being written", fmt("HTTP %d, %d", a.code, b.code));
    must("first-kept", r.writes == 2 && !(r.layers & 4) && r.lastWrite.size() == 1 && r.lastWrite.count(0x30210001u) && r.lastWrite[0x30210001u] == 100,
         "What is written again without the flash is the first one's setting, not the refused one's",
         fmt("%d writes, the last with %zu settings, rate %lld", r.writes, r.lastWrite.size(), r.lastWrite.count(0x30210001u) ? (long long)r.lastWrite[0x30210001u] : -1LL));
    reportRules(w);
}

// A ZED-F9P at another speed: the module finds it, loads the AgOpenGPS settings at that speed, and one of their messages
// (518 bytes) sets 460800. At 9600 baud that message takes half a second to go out
SCENARIO(User::WrongWiring, "ublox-other-speed", "A new ZED-F9P still at its factory speed, or one that does not take another", { Kit::F9pIbt2 })
{
    for (const uint32_t speed : { 9600u, 38400u })
        for (const char* how : { "", "-refused", "-quiet" })
        {
            const bool refuses = !strcmp(how, "-refused");
            World w(kit);
            Ublox r(w);
            r.speedRefused = refuses;
            r.quietAfterSpeed = !strcmp(how, "-quiet");
            w.rx.baud = speed;
            w.rx.rateHz = speed == 9600 ? 1 : 10;       // (no more fits through at 9600)
            answers(w, r);
            uint32_t k = 0;                             // the corrections go on coming, and fill what 9600 baud takes (960 bytes a second)
            if (speed == 9600) w.watchers.push_back([&w, &k] { if (++k % 100 == 0) w.aow.send(rtcmMsg(1077, 90, k), 2233); });
            w.startUp(5000);
            w.runUntil([&] { return w.aio.logHas("receiver check: ") && w.aio.logHas("AgOpenGPS settings (Single.txt)"); }, 120000);
            w.run(25000);
            const std::string n = fmt("%u%s", speed, how);
            const uint32_t mine = w.aio.dev.serial[w.rx.port].baud;
            must("same-speed-" + n, mine == w.rx.baud && w.rx.baud == (refuses ? speed : 460800u),
                 refuses ? "A change of speed it refuses: the module stays at the receiver's own" : "The receiver ends at 460800, the module with it",
                 fmt("receiver at %u, module at %u; %s", w.rx.baud, mine, w.aio.logLine("at 460800").c_str()));
            const uint32_t before = w.aow.nmeaGga;
            w.run(5000);
            must("gps-" + n, w.aow.nmeaGga - before >= (speed == 9600 && refuses ? 4u : 45u), "... and GPS reaches AgOpenWeb", fmt("%u GGA in 5 s", w.aow.nmeaGga - before));
        }
}

// AutoSteer switched on while the module has the receiver for itself: nothing comes from it meanwhile
SCENARIO(User::Careless, "engage-during-search", "Looks for the receiver's speed on the GPS tab, and switches AutoSteer on before it is done", { Kit::F9pIbt2, Kit::PumaCytron })
{
    World w(kit);
    Ublox r(w);
    if (kit == Kit::F9pIbt2) answers(w, r);
    w.startUp();
    w.run(20000);
    w.rx.on = false;                                    // it does not answer: every speed is tried
    const size_t mark = w.aio.logMark();
    const Http h = w.http("POST", "/api/gps", "act=ckscan&port=0");
    w.run(1000);
    w.tractor.kmh = 6;
    engage(w, true);
    uint32_t onMs = 0;
    w.watchers.push_back([&] { if (w.outputActive() || w.engaged()) onMs++; });
    w.run(1000);
    const double page = w.status()["steer"]["rxBlock"].num();
    w.runUntil([&] { return w.aio.logHas("at any baud rate", mark); }, 30000);
    const uint32_t during = onMs;
    must("no-steering", h.code == 200 && during == 0, "AutoSteer stays off while no position can come", fmt("HTTP %d, steering for %u ms", h.code, during));
    must("says-why", w.aio.logHas("while the GPS receiver is being set up", mark) && page == 1, "... and it says why, on the page too",
         fmt("%s; the page's %g", w.aio.logLine("being set up", mark).c_str(), page));
    w.rx.on = true;
    onMs = 0;
    w.run(3000);
    must("not-by-itself", onMs == 0, "When it is done nothing steers by itself, the program still asking", fmt("steering for %u ms", onMs));
    engage(w, false);
    w.run(2000);
    steerFor(w, 6, 3000);
    must("steers-again", w.engaged(), "Asked again when it is done: it steers");
}

SCENARIO(User::WrongWiring, "um982-other-port-fast", "A UM982 whose port to the module is at 115200, another of its ports at 460800", { Kit::PumaCytron })
{
    World w(kit);
    Um982 r(w, { 460800, 115200, 115200 }, 2);
    answers(w, r);
    w.startUp(60000);
    const Json st = w.status();
    note("ports", fmt("the receiver's ports at %u %u %u baud, the module's at %u; %u GGA to AgOpenWeb", r.com[0], r.com[1], r.com[2], w.aio.dev.serial[7].baud, w.aow.nmeaGga));
    must("set-up", r.com[2] == 460800 && w.aio.dev.serial[7].baud == 460800, "Sets the port it is on to 460800 and follows it there",
         fmt("port at %u, module at %u; %s", r.com[2], w.aio.dev.serial[7].baud, w.aio.logLine("Serial7 at 460800").c_str()));
    const uint32_t before = w.aow.nmeaGga;
    w.run(3000);
    must("gps", w.aow.nmeaGga - before >= 25, "GPS reaches AgOpenWeb", fmt("%u GGA in 3 s", w.aow.nmeaGga - before));
    reportRules(w);
}

// The command that sets the UM982's port to 460800 does not arrive whole: the receiver stays where it was
SCENARIO(User::FieldFailures, "um982-speed-command-lost", "A UM982 at 115200: the command with the new speed is lost on the way, once or every time, or the answers after it", { Kit::PumaCytron })
{
    for (const int lost : { 1, 9, 0 })
    {
        World w(kit);
        Um982 r(w, { 115200, 115200, 115200 }, 1);
        r.speedLost = lost;
        r.answersLost = lost ? 0 : 3;                       // (the speed's own, and the next command's twice)
        answers(w, r);
        w.startUp(60000);
        const uint32_t mine = w.aio.dev.serial[7].baud;
        const std::string n = lost == 1 ? "once" : lost ? "always" : "answers";
        must("same-speed-" + n, mine == r.com[1] && mine == (lost == 9 ? 115200u : 460800u),
             lost == 1 ? "It goes back, sends the command again, and both end at 460800" : lost ? "It stays at the receiver's own speed"
                       : "With only the answers lost, it finds the receiver at 460800",
             fmt("port at %u, module at %u; %s", r.com[1], mine, w.aio.logLine("no answer at 460800").c_str()));
        const uint32_t before = w.aow.nmeaGga;
        w.run(3000);
        must("gps-" + n, w.aow.nmeaGga - before >= 25, "... and GPS reaches AgOpenWeb", fmt("%u GGA in 3 s", w.aow.nmeaGga - before));
    }
}

// AgIO's GPS tool (the program's, over USB) has the receiver: no position comes, and nothing but the tool ends it
SCENARIO(User::Careless, "engage-with-gps-tool", "Opens AgIO's GPS tool, leaves it open and switches AutoSteer on", { Kit::F9pIbt2 })
{
    World w(kit);
    Ublox r(w);
    answers(w, r);
    w.startUp();
    w.run(20000);
    const size_t mark = w.aio.logMark();
    type(w, "!AOGR1");
    w.run(2000);
    // the tool asks the receiver something; the corrections of an NTRIP program, which would come in the middle of it, wait
    const size_t asked = w.aio.logMark();
    Hears all(w);                       // all that comes to the receiver
    const std::string ask = Ublox::frame(0x0A, 0x04, "");
    const auto rtcm = rtcmMsg(1077, 200, 7);
    for (char c : ask) { w.aio.dev.serial[0].put((uint8_t)c); w.aow.send(rtcm, 2233); w.run(5); }
    w.run(1000);
    all.take();
    must("tool-asks", w.aio.log.find("\xB5\x62\x0A\x04", asked) != std::string::npos, "What the tool sends gets to the receiver, and its answer back to the tool",
         fmt("%zu bytes back", w.aio.log.size() - asked));
    must("no-corrections", all.in.find(ask) != std::string::npos && all.in.find('\xD3') == std::string::npos, "... whole, with no corrections in the middle",
         fmt("%zu bytes to the receiver", all.in.size()));
    w.tractor.kmh = 6;
    engage(w, true);
    uint32_t onMs = 0;
    w.watchers.push_back([&] { if (w.outputActive() || w.engaged()) onMs++; });
    w.run(4000);
    must("no-steering", onMs == 0, "AutoSteer stays off while the tool has the receiver", fmt("steering for %u ms", onMs));
    must("says-why", w.aio.logHas("AgIO's GPS tool has the receiver", mark) && w.status()["steer"]["rxBlock"].num() == 3, "... and it says to close the tool",
         w.aio.logLine("GPS tool", mark));
    engage(w, false);
    type(w, "!AOGED");
    w.run(5000);
    steerFor(w, 6, 3000);
    must("steers-again", w.engaged(), "The tool closed and AutoSteer asked again: it steers");
}

// The second receiver's port looked at by itself after the start: the position is the first one's, so the steering goes on
SCENARIO(User::Careful, "steer-while-gps2-searched", "Switches AutoSteer on while the module looks for a second receiver's speed", { Kit::F9pIbt2, Kit::PumaCytron })
{
    World w(kit);
    uint32_t k = 0;
    w.watchers.push_back([&w, &k] { k = k * 1103515245u + 12345u; w.aio.dev.serial[2].put((uint8_t)(k >> 16)); });     // bytes at some other speed
    w.startUp(0);
    w.runUntil([&] { return w.aio.logHas("searching for a receiver"); }, 60000);
    steerFor(w, 6, 2000);
    const bool over = w.aio.logHas("no u-blox receiver found at any baud rate");
    must("steers", w.engaged() && !over, "AutoSteer comes on meanwhile: the position does not stop",
         fmt("engaged %d, the search %s; %s", w.engaged(), over ? "over" : "going on", w.aio.logLine("being set up").c_str()));
}

// Corrections that come faster than the receiver's port takes them (46 bytes a ms at 460800 baud): they wait, the steering does not
SCENARIO(User::Careful, "corrections-in-one-go", "An NTRIP program that sends its 4 KB a second all at once, a radio base too, while autosteer steers", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    std::string sent;
    uint32_t n = 0, radio = 0;
    size_t burst = 4096;
    auto oneGo = [&] {
        std::vector<uint8_t> all;
        while (all.size() < burst) { const auto m = rtcmMsg(1077, 500, 7000 + n++); all.insert(all.end(), m.begin(), m.end()); }
        sent.append(all.begin(), all.end());
        for (size_t i = 0; i < all.size(); i += 256) w.aow.send(std::vector<uint8_t>(all.begin() + i, all.begin() + std::min(i + 256, all.size())), 2233);
    };
    Hears r(w);
    w.rx.answers = false;
    std::string got;
    w.watchers.push_back([&] { r.take(); got += r.in; r.in.clear(); });
    w.aio.resetLoopMax();
    for (int s = 0; s < 5; s++)
    {
        const auto m = rtcmMsg(1005, 19, 8000 + radio++);          // (sharing it on the network reads all that came on UDP 2233 first)
        w.radioWire.insert(w.radioWire.end(), m.begin(), m.end());
        oneGo();
        w.run(1000);
    }
    must("steers-on", w.engaged() && w.aio.loopMaxUs < 15000, "The steering loop does not wait for the receiver's port",
         fmt("longest loop() %.1f ms, steering %d", w.aio.loopMaxUs / 1000.0, (int)w.engaged()));
    // all of it, in order, the radio's messages between its pieces
    size_t at = 0;
    for (char c : got) if (at < sent.size() && c == sent[at]) at++;
    must("all-of-it", at == sent.size(), "... and the receiver gets all of it, in order", fmt("%zu of %zu bytes", at, sent.size()));
    const size_t mark = w.aio.logMark();
    burst = 14000;
    oneGo();
    w.run(3000);
    tell("says-too-much", w.aio.logHas("bytes left out, more came at once", mark), "More than 8 KB at once: its Messages say what was left out", w.aio.logLine("RTCM corrections", mark));
    burst = 1000;
    sent.clear();
    got.clear();
    oneGo();
    w.run(1000);
    must("goes-on", got.find(sent) != std::string::npos, "... and the next ones go out whole");
    reportRules(w);
}

// Bytes lost on the receiver's serial line: a sentence whose end is lost does not take the next one with it; and a
// sentence with fewer fields than the one before does not read that one's text in their place
SCENARIO(User::FieldFailures, "sentence-end-lost", "Before each of the receiver's fixes the end of another sentence is lost on the serial line; then its VTG has no km/h field",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    w.run(3000);
    const uint32_t gga0 = w.aow.nmeaGga;
    const double bad0 = w.status()["gnss"]["crcErr"].num();
    w.rx.cut = "$GNRMC,100000.00,A,3930.0";
    w.run(5000);
    const uint32_t gga = w.aow.nmeaGga - gga0;
    const double bad = w.status()["gnss"]["crcErr"].num() - bad0;
    w.rx.cut.clear();
    must("fixes-kept", gga >= 45 && gga <= 55, "Every fix still reaches the program, 10 Hz: only the cut sentence is lost", fmt("%u GGA in 5 s", gga));
    must("still-counted", bad >= 45, "... and the cut ones are counted as bytes lost on the line", fmt("%g", bad));
    // the speed in knots only, six fields: the GGA before it had text where the km/h would be
    w.rx.vtg = fmt(",%.2f,T,,M,%.3f,N", w.tractor.headingDeg, 8 / 1.852);
    w.run(1000);
    double lo = 1e9, hi = -1e9;
    bool vtg = true;
    for (int k = 0; k < 20; k++)
    {
        w.run(100);
        const Json g = w.status()["gnss"];
        lo = std::min(lo, g["kmh"].num());
        hi = std::max(hi, g["kmh"].num());
        vtg = vtg && g["speedSrc"].str() == "VTG";
    }
    must("no-old-field", vtg && lo > 7.7 && hi < 8.3, "A VTG with no km/h field: the speed comes from its knots, never from the text of the sentence before",
         fmt("%.2f to %.2f km/h, the tractor at 8%s", lo, hi, vtg ? "" : "; not from the VTG"));
    reportRules(w);
}

// Found by CodeRabbit: each GGA started the wait for its HPR again
SCENARIO(User::Careless, "fixes-closer-than-the-wait", "A UM982 set to 20 Hz: its HPR with every second fix, then with a time no GGA has", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    w.rx.rateHz = 20;
    w.rx.hprEvery = 2;
    w.run(3000);
    uint32_t gga0 = w.aow.nmeaGga;
    w.run(5000);
    const uint32_t every2 = w.aow.nmeaGga - gga0;
    const Json st = w.status();
    must("every-second", every2 >= 45 && st["dual"]["ok"].num() == 1, "The HPR with every second fix: those go out with the two antennas' heading, 10 Hz", fmt("%u GGA in 5 s, dual %g", every2, st["dual"]["ok"].num()));
    w.rx.hprOffMs = 20;
    w.run(1000);
    gga0 = w.aow.nmeaGga;
    w.run(5000);
    const uint32_t never = w.aow.nmeaGga - gga0;
    must("never-its-time", never >= 20, "An HPR that never has a GGA's time: the positions still go out, 4 Hz at the least", fmt("%u GGA in 5 s", never));
    reportRules(w);
}

// An update from the XIAO's page holds the loop for a minute: what the program sends meanwhile is dropped, as in one from
// the module's own page, and none of it steers once the update is given up
SCENARIO(User::FieldFailures, "xiao-update-given-up", "AutoSteer tried in the program while the XIAO page sends the module a firmware, then the update is cancelled", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.xiao.fitted = true;
    w.startUp(12000);
    const size_t mark = w.aio.logMark();
    const uint8_t begin[] = { 1, 0, 0x40, 0x42, 0x0F, 0x00, 'n', 'e', 'w', '.', 'h', 'e', 'x' }, cancel[] = { 4, 0, 0 };
    // (the module does not come back from loop() until the update is over: what happens meanwhile is done by the clock)
    uint32_t onMs = 0;
    size_t waitMax = 0;
    bool over = false;
    // how old the newest position sent is, by its own time against the clock (their offset is the one of before the update)
    auto age = [&]() -> int64_t {
        for (size_t i = w.aow.nmea.size(); i-- > 0;)
        {
            const std::string& l = w.aow.nmea[i];
            const size_t c = l.find(',');
            if (c == std::string::npos || (l.find("GGA") == std::string::npos && l.find("$PA") != 0)) continue;
            const double hms = atof(l.c_str() + c + 1);
            const int64_t at = (int64_t)(((int)(hms / 10000)) * 3600 + ((int)(hms / 100) % 100) * 60) * 1000 + llround(fmod(hms, 100) * 1000);
            return (int64_t)w.now() - at;
        }
        return 0;
    };
    w.aow.nmea.clear();                                     // (it keeps 400 lines)
    w.run(1000);
    const int64_t before = age();
    w.aow.nmea.clear();
    int64_t oldest = 0;
    const uint64_t t0 = w.now();
    uint32_t lines = w.aow.nmeaLines, after = 0;
    w.watchers.push_back([&] {
        const uint64_t t = w.now() - t0;
        if (t > 10300 && w.aow.nmeaLines != lines) { oldest = std::max(oldest, age() - before); after++; }
        lines = w.aow.nmeaLines;
        if (t == 500) { w.tractor.kmh = 6; engage(w, true); }
        if (t == 10000) engage(w, false);
        if (t == 10300) w.xiao.frame(145, cancel, sizeof(cancel));
        if (t > 500 && t < 10300) { size_t k = 0; for (auto& q : w.aio.dev.udpIn) k += q.second.size(); waitMax = std::max(waitMax, k); }
        if (!over && t > 500 && (w.outputActive() || w.engaged())) onMs++;
    });
    w.tractor.kmh = 0;
    w.xiao.frame(145, begin, sizeof(begin));
    w.run(13000);
    over = true;
    must("receiving", w.aio.logHas("firmware update from the XIAO page: receiving new.hex", mark), "The update starts", w.aio.logLine("XIAO page", mark));
    must("given-up", w.aio.logHas("firmware update REFUSED: cancelled", mark), "Cancelled: the module goes on with its firmware", w.aio.logLine("REFUSED", mark));
    must("program-packets-dropped", waitMax <= 8, "The program's packets do not pile up meanwhile (the stack's memory is for the page and the tablet)",
         fmt("up to %zu packets waiting", waitMax));
    must("never-steers", onMs == 0, "... and never steers by what the program asked before", fmt("steering for %u ms", onMs));
    must("no-old-position", before != 0 && after > 10 && oldest < 400, "No position of before it is sent once it is over, and they go on", fmt("up to %.1f s old, %u messages", oldest / 1000.0, after));
    steerFor(w, 6, 3000);
    must("steers-again", w.engaged(), "AutoSteer asked now: it steers");
    reportRules(w);
}

// The header of the firmware kept for "go back" damaged in the flash, its text whole: a size near 4 GB
SCENARIO(User::FieldFailures, "kept-firmware-size-damaged", "The kept firmware's size damaged in the flash", { Kit::PumaCytron })
{
    World w(kit);
    uint8_t* const at = (uint8_t*)(((uintptr_t)w.aio.dev.flash.data() + 4095u) & ~(uintptr_t)4095u) + 0x200000;
    struct { uint32_t magic, size, crc; char fw[40], built[24]; } h = { 0x50564F41u, 0xFFFFF000u, 0x12345678u, "AiO_WEB 1", "Jan 1 2027 00:00:00" };
    memcpy(at, &h, sizeof(h));
    w.startUp();
    must("starts", w.aio.boots == 1 && w.status().has("fw"), "The module starts and its page answers", fmt("%u starts", w.aio.boots));
    tell("says-damaged", w.aio.logHas("Previous firmware kept in the flash: damaged"), "It says the kept one is damaged", w.aio.logLine("Previous firmware"));
    reportRules(w);
}
