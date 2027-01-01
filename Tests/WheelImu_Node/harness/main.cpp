/* harness/main.cpp - what the wheel IMU node must do: a careful user's four boards, and mistakes and failures drawn at random
   Part of the wheel IMU node's test harness (folder Tests/WheelImu_Node of the Boards repository).
   Written 2027 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// What the AiO board hears on the CAN bus is looked at as it looks at it (zWheelImu.ino): it takes the changes of the yaw
// while the frames say "valid", and starts again after one that does not, or after 0.2 s without any. So:
//   yaw-true       from one valid frame to the next ones the yaw changes as the knuckle turned
//   valid-fresh    "valid" only with a yaw of the last 0.1 s
//   one-imu        the same IMU in every valid frame from one start to the next
//   always-there   with the bus right, a frame at least every 60 ms: the board tells a silent IMU from a node that is not there
//   rate           standing, under 0.5 degrees a second (more is taken for wheels being turned); turning, the turn
//   works-again    everything put right: valid and true again within 5 s (with no restart)
// A random round: 40 s of driving with 2 to 8 events, drawn from the round's number, and everything put right.
// RANDOM_ROUNDS (24), RANDOM_FIRST (1), RANDOM_KEEP as in the other harnesses (Tests/tools/random_rounds.sh, shrink.py).
#include "bench.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <random>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>
using namespace bench;

namespace
{
struct Result { std::string text; int passed = 0, bugs = 0; } R;
void note(const std::string& what, const std::string& detail) { R.text += "      " + what + " " + detail + "\n"; }
void must(bool ok, const std::string& what, const std::string& detail = "")
{
    if (ok) R.passed++;
    else { R.bugs++; R.text += "      BUG " + what + ": " + detail + "\n"; }
}

double wrap(double a) { a = std::fmod(a, 360.0); return a > 180 ? a - 360 : a < -180 ? a + 360 : a; }

// The AiO board's end of the bus
struct Listener
{
    World& w;
    double lastAt = -1, goodSince = -1, firstAt = 0, lastInfo = -1, silentSince = -1;
    double startedAt = 0;                       // the node
    bool   epoch = false;
    double t0 = 0, worst = 0, lastValid = -1;
    double ref = 0, lo = 0, hi = 0;             // its yaw less the knuckle's: between these, each frame measured a little while ago
    int    src = -1, frames = 0, valids = 0, infos = 0, counter = -1;
    bool   busRight = true;
    double busRightSince = 0, troubleAt = -9, busAt = -9;
    std::string yawBad, freshBad, srcBad, goneBad, rateBad;
    explicit Listener(World& world) : w(world) { w.heard = [this](const Frame& f) { frame(f); }; }
    void restarted() { src = -1; startedAt = w.now; epoch = false; counter = -1; }
    // where the knuckle was `ago` seconds before now
    double was(double ago) { const size_t n = w.past.size(), k = (size_t)(ago * 1000); return n > k ? w.past[n - 1 - k] : w.past[0]; }
    // does the IMU that is used send?
    bool sends() { return src == 1 ? w.chip.powered && w.chip.answers : !w.j5Off && !w.j5Noise; }

    void frame(const Frame& f)
    {
        if (f.id == 0x301) { infos++; lastInfo = w.now; return; }
        frames++;
        if (w.now - lastAt > 0.2) { epoch = false; goodSince = w.now; }
        lastAt = w.now;
        // (two bytes wrong in a BNO085's frame can leave its sum right: that yaw is the AiO board's to judge, by how far it jumps)
        if (w.j5Errors && w.j5 == J5::Bno085) { epoch = false; goodSince = w.now; return; }
        if (!(f.d[4] & 1)) { epoch = false; goodSince = w.now; return; }
        // (the first frames after a silence waited in the node's queue: the board is starting again then)
        if (w.now - goodSince < 0.1) return;
        valids++;
        lastValid = w.now;
        const double y = (int16_t)(f.d[0] << 8 | f.d[1]) * 0.01, rate = (int16_t)(f.d[2] << 8 | f.d[3]) * 0.01;
        if (src < 0) src = f.d[7];
        else if (src != f.d[7] && srcBad.empty()) srcBad = fmt("at %.2f s: IMU %d, %d before", w.now, f.d[7], src);
        const double way = src != 1 && w.j5UpsideDown ? -1 : 1;
        // Its zero, as far as this frame tells: the yaw was measured up to 0.05 s ago (0.12 s while its IMU is in trouble; 0.3 s when the frames waited for the bus). All of the frames since the count
        // started must leave one zero that fits them all, to half a degree
        if (!epoch) { epoch = true; t0 = w.now; ref = wrap(y - way * was(0)); lo = -999; hi = 999; }
        double from = 999, to = -999;
        for (double ago = 0; ago <= (w.now - busAt < 0.15 ? 0.3 : w.now - troubleAt < 0.15 ? 0.12 : 0.05); ago += 0.005) { const double z = wrap(y - way * was(ago) - ref); from = std::min(from, z); to = std::max(to, z); }
        lo = std::max(lo, from);
        hi = std::min(hi, to);
        worst = std::max(worst, lo - hi);
        if (lo - hi > 0.5 && yawBad.empty()) yawBad = fmt("at %.2f s, %.2f s after it started: %.1f degrees off", w.now, w.now - t0, lo - hi);
        const double steady = w.now - w.steadySince;
        const double off = fabs(rate - way * w.rate);
        // (with bytes lost the yaws come further apart, and the rate with them)
        if (steady > 0.4 && w.now - t0 > 0.4 && !w.j5Errors && off > (w.rate == 0 ? 0.5 : 1.5) && rateBad.empty())
            rateBad = fmt("at %.2f s: says %.2f deg/s, the knuckle %.2f", w.now, rate, way * w.rate);
    }

    void look()
    {
        const bool right = w.up && !w.canShort && !w.aioOff && !w.installRefused && w.can == World::Running;
        if (right != busRight) { busRight = right; busRightSince = w.now; }
        if (right && w.now - busRightSince > 0.2 && w.now - lastAt > 0.06 && goneBad.empty()) goneBad = fmt("at %.2f s: no frame for %.0f ms", w.now, (w.now - lastAt) * 1000);
        if (w.j5Off || w.j5Noise || w.j5Errors || !w.chip.answers || !w.chip.fusion) troubleAt = w.now;
        if (w.aioOff || w.canShort) busAt = w.now;
        const bool silent = src >= 0 && !sends();
        if (!silent) silentSince = -1;
        else if (silentSince < 0) silentSince = w.now;
        else if (w.now - silentSince > 0.13 && w.now - busAt > 0.15 && lastValid > w.now - 0.0015 && freshBad.empty()) freshBad = fmt("at %.2f s: valid %.2f s after its IMU went silent", w.now, w.now - silentSince);
    }

    void run(double s) { for (const double until = w.now + s; w.now < until - 1e-9;) { w.run(0.001); look(); } }

    void report()
    {
        must(yawBad.empty(), "From one valid frame to the next ones the yaw changes as the knuckle turned", yawBad);
        must(freshBad.empty(), "Valid only with a yaw of the last 0.1 s", freshBad);
        must(srcBad.empty(), "One IMU from a start to the next", srcBad);
        must(goneBad.empty(), "With the bus right, a frame at least every 60 ms", goneBad);
        must(rateBad.empty(), "Its rate: standing under 0.5 deg/s, turning the turn", rateBad);
        must(w.longestLoop < 0.1, "Nothing holds the program up for 0.1 s", fmt("%.0f ms", w.longestLoop * 1000));
    }
    // all right now: the AiO board gets a valid yaw at the IMU's rate, its health at 1 Hz, and the LED is on
    void worksNow(const char* what)
    {
        const int v = valids, i = infos;
        const size_t l = w.ledLog.size();
        run(2);
        const bool ok = epoch && w.now - lastValid < 0.05 && valids - v >= 40 && infos - i >= 1 && w.led && w.ledLog.size() == l;
        must(ok, what, fmt("%d valid frames in 2 s, %d of health, LED %s%s; the last it printed: %s", valids - v, infos - i, w.led ? "on" : "off",
                           w.ledLog.size() == l ? "" : ", blinking", w.said.substr(w.said.size() > 300 ? w.said.size() - 300 : 0).c_str()));
    }
};

const double START = 0.3;                       // from its power to setup(), as the ESP32-C3 takes

enum class Board { Chip, TM171, Tm100, Bno, ChipDead };
const char* const BOARDS[] = { "the board's own IMU", "a TM171 (25 Hz) on J5", "a TM171 set to 100 Hz on J5", "a BNO085 (UART-RVC) on J5", "a TM171 on J5, the board's own IMU dead" };
void fit(World& w, Board b)
{
    w.j5 = b == Board::Chip ? J5::Nothing : b == Board::Bno ? J5::Bno085 : J5::TM171;
    w.j5Hz = b == Board::Tm100 ? 100 : 25;
    if (b == Board::ChipDead) w.chip.answers = false;
}

// A careful user: power on, drive a field with its turns and stops
void careful(Board b, bool upsideDown)
{
    World w;
    fit(w, b);
    w.j5UpsideDown = w.chip.upsideDown = upsideDown;
    w.yaw = 137;
    w.drive = [](double t) { const double p = std::fmod(t, 30); return p < 8 ? 0.0 : p < 14 ? 30.0 : p < 20 ? 0.0 : p < 21 ? 90.0 : p < 22 ? -90.0 : p < 28 ? -4.0 : 0.0; };
    Listener l(w);
    w.power(true);
    l.restarted();
    l.run(4.5);
    must(l.src == (b == Board::Chip ? 1 : b == Board::Bno ? 2 : 0), "It uses the IMU that is fitted, 4.5 s after the start", fmt("IMU %d, printed: %s", l.src, w.said.c_str()));
    l.worksNow("Valid frames, its health and the LED on");
    l.run(300);
    l.worksNow("... and 5 minutes of driving later");
    must(w.wdt, "The program's watchdog is on");
    l.report();
    note("worst", fmt("%.2f degrees from the knuckle's turn, %d frames", std::max(0.0, l.worst), l.frames));
}

// ---------------------------------------------------------------- the random user
struct Event { double at = 0, lasts = 0; std::string what; std::function<void()> start, end; };
struct Round
{
    World& w;
    Listener& l;
    std::mt19937 rnd;
    uint32_t draw(uint32_t from, uint32_t to) { return from + rnd() % (to - from + 1); }
    double   drawF(double from, double to) { return from + (to - from) * (rnd() % 10001) / 10000.0; }
    Event one()
    {
        const double lasts = draw(0, 3) == 0 ? drawF(0.005, 0.3) : drawF(0.5, 7);       // one in four only a moment
        const auto fault = [&](const std::string& what, int& n) { return Event{ 0, lasts, what + fmt(" for %.2f s", lasts), [&n] { n++; }, [&n] { n--; } }; };
        for (;;) switch (draw(0, 9))
        {
        case 0: case 1:
            if (w.j5 == J5::Nothing) continue;
            // (its power with it: it starts again at a yaw of its own, as far as it takes half a second or more)
            return { 0, std::max(lasts, 0.5), "the plug of J5 out", [this] { w.j5Off++; }, [this] { w.j5Off--; w.j5Start(); } };
        case 2: return fault("rubbish on J5", w.j5Noise);
        case 3: if (w.j5 == J5::Nothing) continue; return fault("one byte in 50 wrong on J5", w.j5Errors);
        case 4:
            if (!w.chip.answers) continue;
            return { 0, 0, "the board's IMU loses its settings (a dip of its supply)", [this] { w.chip.powerOn(); }, nullptr };
        case 5:
            if (!w.chip.answers) continue;
            return { 0, lasts, fmt("the board's IMU does not answer for %.2f s", lasts), [this] { w.chip.answers = false; }, [this] { w.chip.answers = true; } };
        case 6: return fault("the AiO board off, or the CAN plug out", w.aioOff);
        case 7: return fault("the CAN wires on each other", w.canShort);
        case 8: return fault("the CAN controller does not start", w.installRefused);
        case 9:
        {
            const double off = drawF(0.02, 2);
            return { 0, 0, fmt("the node without power for %.2f s", off), [this, off] { w.power(false); l.run(off + START); w.power(true); l.restarted(); }, nullptr };
        }
        }
    }
};

std::vector<size_t> kept(size_t n)
{
    std::vector<size_t> k;
    const char* e = getenv("RANDOM_KEEP");
    if (!e) { for (size_t i = 0; i < n; i++) k.push_back(i); return k; }
    std::stringstream s(e);
    for (std::string x; std::getline(s, x, ',');) if (!x.empty() && isdigit(x[0]) && (size_t)atoi(x.c_str()) < n) k.push_back((size_t)atoi(x.c_str()));
    return k;
}

void randomRound(uint32_t seed)
{
    World w;
    Listener l(w);
    Round r{ w, l, std::mt19937(seed) };
    const Board b = (Board)r.draw(0, 4);
    fit(w, b);
    w.seed = seed;
    w.j5UpsideDown = r.draw(0, 1);
    w.chip.upsideDown = r.draw(0, 1);
    w.yaw = r.drawF(-180, 180);
    note("board", fmt("%s%s", BOARDS[(int)b], (b == Board::Chip ? w.chip.upsideDown : w.j5UpsideDown) ? ", upside down" : ""));
    // the drive: a second to five of one turn, a third of them standing or straight on
    std::vector<std::pair<double, double>> legs;
    for (double t = 0; t < 80;) { t += r.drawF(1, 5); legs.push_back({ t, r.draw(0, 2) == 0 ? 0 : r.drawF(-60, 60) }); }
    w.drive = [legs](double t) { for (const auto& g : legs) if (t < g.first) return g.second; return 0.0; };

    std::vector<Event> ev;
    for (uint32_t n = r.draw(2, 8); n--;)
    {
        Event e = r.one();
        // one in three within a second of the one before: that is where they meet
        e.at = !ev.empty() && r.draw(0, 2) == 0 ? ev.back().at + r.drawF(0, 1) : r.drawF(0.2, 32);
        ev.push_back(e);
    }
    std::stable_sort(ev.begin(), ev.end(), [](const Event& x, const Event& y) { return x.at < y.at; });
    std::string told;
    for (size_t i = 0; i < ev.size(); i++) told += fmt("%s[%zu] %.1f s %s", i ? "; " : "", i, ev[i].at, ev[i].what.c_str());
    note("events", told);

    w.power(true);
    l.restarted();
    std::vector<std::pair<double, size_t>> open;
    const auto until = [&](double t) {
        for (;;)
        {
            const auto first = std::min_element(open.begin(), open.end());
            if (first == open.end() || first->first > t) break;
            const auto e = *first;
            open.erase(first);
            if (e.first > w.now) l.run(e.first - w.now);
            ev[e.second].end();
        }
        if (t > w.now) l.run(t - w.now);
    };
    for (size_t i : kept(ev.size()))
    {
        until(ev[i].at);
        ev[i].start();
        if (ev[i].end) open.push_back({ w.now + ev[i].lasts, i });
    }
    until(std::max(w.now, 32.0) + 8);
    l.run(5);
    l.worksNow("Everything put right, within 5 s it sends valid yaws again, with no restart");
    l.report();
}

struct Scenario { std::string id, title; std::function<void()> run; };
std::vector<Scenario> scenarios()
{
    std::vector<Scenario> s;
    static const char* const key[] = { "chip", "tm171", "tm171-100", "bno085", "chip-dead" };
    for (int b = 0; b < 5; b++) for (int up = 0; up < 2; up++)
        s.push_back({ std::string("drives-") + key[b] + (up ? "-upside-down" : "") + "-", std::string("A careful user: ") + BOARDS[b] + (up ? ", upside down" : ""), [b, up] { careful((Board)b, up); } });
    const char* n = getenv("RANDOM_ROUNDS");
    const char* f = getenv("RANDOM_FIRST");
    const uint32_t rounds = n ? (uint32_t)atol(n) : 24, first = f ? (uint32_t)atol(f) : 1;
    for (uint32_t i = first; i < first + rounds; i++) s.push_back({ fmt("random-%u-", i), fmt("Mistakes and failures drawn at random, round %u", i), [i] { randomRound(i); } });
    return s;
}
}

int main(int argc, char** argv)
{
    std::string only, report;
    bool list = false;
    for (int i = 1; i < argc; i++)
    {
        const std::string a = argv[i];
        if (a == "--list") list = true;
        else if (i + 1 < argc && a == "--only") only = argv[++i];
        else if (i + 1 < argc && a == "--report") report = argv[++i];
        else if (i + 1 < argc && a == "--known") i++;                   // (it has none: the option of the other harnesses)
        else { fprintf(stderr, "harness [--only <text>] [--report <file>] [--list]\n"); return 2; }
    }
    int passed = 0, bugs = 0, crashes = 0, chosen = 0;
    std::string all;
    for (const Scenario& s : scenarios())
    {
        if (s.id.find(only) == std::string::npos) continue;
        chosen++;
        if (list) { printf("%-28s %s\n", s.id.c_str(), s.title.c_str()); continue; }
        // in a process of its own: one that crashes is a line in the report, and the others go on
        int pipes[2];
        if (pipe(pipes)) return 2;
        fflush(stdout);
        const pid_t child = fork();
        if (!child)
        {
            close(pipes[0]);
            s.run();
            const std::string out = fmt("%d %d\n", R.passed, R.bugs) + R.text;
            for (size_t at = 0; at < out.size();) { const ssize_t n = write(pipes[1], out.data() + at, out.size() - at); if (n <= 0) break; at += (size_t)n; }
            _exit(0);
        }
        close(pipes[1]);
        std::string out;
        char b[4096];
        for (ssize_t n; (n = read(pipes[0], b, sizeof(b))) > 0;) out.append(b, (size_t)n);
        close(pipes[0]);
        int status = 0;
        waitpid(child, &status, 0);
        int p = 0, g = 0;
        const size_t eol = out.find('\n');
        const bool crashed = status != 0 || eol == std::string::npos || sscanf(out.c_str(), "%d %d", &p, &g) != 2;
        if (crashed) { crashes++; out = fmt("      CRASH status %d\n", status); }
        else out = out.substr(eol + 1);
        passed += p;
        bugs += g;
        all += std::string(crashed ? "CRASH " : g ? "BUG   " : "ok    ") + s.id + "  " + s.title + "\n" + out;
        printf("%s%-28s %s\n", crashed ? "CRASH " : g ? "BUG   " : "ok    ", s.id.c_str(), s.title.c_str());
        if (crashed || g) printf("%s", out.c_str());
    }
    if (!chosen && !only.empty()) { fprintf(stderr, "no scenario has \"%s\" in its name (--list)\n", only.c_str()); return 2; }
    if (list) return 0;
    if (!report.empty()) if (FILE* f = fopen(report.c_str(), "w")) { fputs(all.c_str(), f); fclose(f); }
    printf("%d checks passed, %d bugs, %d crashes\n", passed, bugs, crashes);
    return bugs || crashes ? 1 : 0;
}
