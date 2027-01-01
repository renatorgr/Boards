/* user_wheel_imu.cpp - the wheel IMU as the wheel angle sensor (zWheelImu.ino, Settings > Steering > "Wheel angle
   from"): a careful user on every right combination of hardware and options, and a careless one who fits, connects
   and sets things wrong.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"
#include <algorithm>
#include <map>
#include <set>
using namespace bench;
using namespace chk;

// ---------------------------------------------------------------- the careful user: every right combination
// The parts and options that can go together, all of them right. By default the runs take a set of combinations in which
// every two choices meet at least once (about 20); with ALL_SETUPS=1 (run.sh --all-setups) every combination there is.
namespace
{
struct Factor { const char* name; std::vector<const char*> choices; };
const std::vector<Factor> FACTORS = {
    { "receiver",      { "UM982 two antennas", "UM982 one antenna", "F9P" } },
    { "drive",         { "Cytron", "IBT2", "Danfoss", "Keya" } },
    { "tractor IMU",   { "TM171", "BNO085", "LSM6DSK320X" } },
    { "engage by",     { "the screen", "a switch", "a button" } },
    { "wheel IMU",     { "TM171", "board's chip", "BNO085", "TM171 on the radio port" } },
    { "node fitted",   { "upright", "upside down" } },
    { "WAS",           { "none", "still fitted" } },
    { "steering loop", { "40 Hz", "100 Hz" } },
};
typedef std::vector<int> Setup;         // one choice of each factor

std::vector<Setup> everySetup()
{
    std::vector<Setup> all = { {} };
    for (const Factor& f : FACTORS)
    {
        std::vector<Setup> next;
        for (const Setup& s : all)
            for (size_t c = 0; c < f.choices.size(); c++) { next.push_back(s); next.back().push_back((int)c); }
        all = next;
    }
    return all;
}

// The fewest found by taking, time after time, the set-up with the most pairs of choices not met yet
std::vector<Setup> everyPair()
{
    const std::vector<Setup> all = everySetup();
    const size_t n = FACTORS.size();
    std::set<std::vector<int>> left;
    for (size_t a = 0; a < n; a++) for (size_t b = a + 1; b < n; b++)
        for (int x = 0; x < (int)FACTORS[a].choices.size(); x++) for (int y = 0; y < (int)FACTORS[b].choices.size(); y++)
            left.insert({ (int)a, x, (int)b, y });
    std::vector<Setup> picked;
    while (!left.empty())
    {
        size_t best = 0, most = 0;
        for (size_t i = 0; i < all.size(); i++)
        {
            size_t got = 0;
            for (size_t a = 0; a < n; a++) for (size_t b = a + 1; b < n; b++) got += left.count({ (int)a, all[i][a], (int)b, all[i][b] });
            if (got > most) { most = got; best = i; }
        }
        for (size_t a = 0; a < n; a++) for (size_t b = a + 1; b < n; b++) left.erase({ (int)a, all[best][a], (int)b, all[best][b] });
        picked.push_back(all[best]);
    }
    return picked;
}

const std::vector<Setup>& setupsToRun()
{
    static const std::vector<Setup> s = getenv("ALL_SETUPS") ? everySetup() : everyPair();
    return s;
}

std::string nameOf(const Setup& s)
{
    std::string t;
    for (size_t i = 0; i < s.size(); i++) t += std::string(i ? ", " : "") + FACTORS[i].name + " " + FACTORS[i].choices[s[i]];
    return t;
}

// The checks of many set-ups as one line each in the report: how many passed, and the first that did not
struct Tally
{
    struct T { std::string what; int n = 0, bad = 0; std::string first; };
    std::map<std::string, T> t;
    std::vector<std::string> order;
    std::string setup;
    void must(const std::string& key, bool ok, const std::string& what, const std::string& detail = "")
    {
        if (!t.count(key)) { order.push_back(key); t[key].what = what; }
        T& x = t[key];
        x.n++;
        if (!ok && x.bad++ == 0) x.first = setup + ": " + detail;
    }
    void report()
    {
        for (const std::string& k : order)
            chk::must(k, t[k].bad == 0, t[k].what, t[k].bad ? fmt("%d of %d set-ups fail, the first: ", t[k].bad, t[k].n) + t[k].first : fmt("%d set-ups", t[k].n));
    }
};

// Everything AgOpenWeb's screen may show a careful user in this drive; any other text is a false alarm
bool isExpected(const std::string& text)
{
    static const char* const ok[] = { "Wheel IMU ready", "drive a turn", "drive straight",
                                      "TM171 RX not wired" };       // (the bench's TM171 has only its sending wire)
    for (const char* t : ok) if (text.find(t) != std::string::npos) return true;
    return false;
}

// One set-up from the box: the factory settings, the one choice on the Settings page, a headland turn and a straight
// stretch, AutoSteer on, a curve each way, and the node's plug out while it steers
void driveOne(const Setup& s, Tally& y, uint32_t number)
{
    y.setup = nameOf(s);
    KitInfo k = info(Kit::Own);
    k.gnss = s[0] < 2 ? Gnss::UM982 : Gnss::F9P;
    k.act = s[1] == 0 ? Act::Cytron : s[1] == 1 ? Act::IBT2 : s[1] == 2 ? Act::Danfoss : Act::Keya;
    k.imu = s[2] == 0 ? Imu::TM171 : s[2] == 1 ? Imu::BnoRvc : Imu::Lsm;
    k.steerMode = (uint8_t)s[3];
    World w(k);
    if (s[0] == 1) w.rx.hpr = false;
    w.wimu.fitted = true;
    const bool port = s[4] == 3;            // no node: wired straight to the Teensy (Serial3)
    w.wimu.onPort3 = port;
    w.wimu.portMs = number % 5 < 2 ? 10 : 40;   // as it comes (25 Hz), or set to 100 Hz before it went on the wheel
    w.wimu.src = port ? 0 : (uint8_t)s[4];
    w.wimu.upsideDown = s[5] == 1;
    w.was.unplugged = s[6] == 0;
    w.tractor.wheelbase = 3.20f;
    // what must not matter, another value for each set-up: how crooked the node sits, its drift, the program, and the WAS's own
    // settings in it (they mean nothing to the wheel IMU)
    w.wimu.mountDeg = (float)(number * 37 % 360);
    w.wimu.driftDps = 0.01f * (float)((int)(number % 3) - 1);      // ...its gyro's drift: none, or 0.6 deg a minute either way
    w.aow.agio = number % 2 == 1;
    w.aow.sc.invertWas = number % 3 == 1;
    w.aow.sc.singleWas = number % 4 != 3 || s[6] == 1;
    w.aow.ss.counts = number % 5 == 2 ? 30 : 120;
    w.aow.ss.ackerman = number % 5 == 3 ? 60 : 100;
    if (number % 7 == 4) w.aow.ss.wasOffset = 900;
    w.startUp(6000);

    // what the module found by itself, with nothing set on its page
    Json st = w.status();
    const char* const imuName[] = { "TM171", "BNO", "LSM6DSK320X" };
    y.must("finds-imu", st["tm"]["type"].str().find(imuName[s[2]]) != std::string::npos && st["tm"]["ok"].num() == 1, "Finds the tractor's IMU by itself and says which", st["tm"]["type"].str());
    y.must("finds-gps", st["fix"]["q"].num() == 4 || st["gnss"]["fix"].num() == 4 || w.aow.nmeaGga > 0, "Finds the receiver by itself: positions reach the program", fmt("%u positions", w.aow.nmeaGga));
    if (port)
        y.must("finds-on-port", w.aio.logHas("A TM171 sends on the radio port (Serial3), and the port is set for a correction radio") && st["steer"]["wimu"]["heard"].num() == 0,
               "A TM171 on the radio port: its Messages say so and what to choose, nothing used of it yet", w.aio.logLine("TM171 sends"));
    else
        y.must("finds-node", st["steer"]["wimu"]["heard"].num() == 1 && st["steer"]["wimu"]["src"].num() == s[4], "Finds the wheel IMU's node by itself and says which IMU it has",
               fmt("heard %g, src %g", st["steer"]["wimu"]["heard"].num(), st["steer"]["wimu"]["src"].num()));
    y.must("not-by-itself", st["steer"]["imuWas"].num() == 0, "Never steers by the wheel IMU without the user's choice");

    // the choice (what the radio port is for and the steering loop's with it), the only settings on the module's page
    const Http h = w.http("POST", "/api/settings", std::string("wasFrom=1") + (port ? "&port3=1" : "") + (s[7] ? "&steerLoop100=1" : ""));
    y.must("chosen", h.code == 200 && w.status()["steer"]["imuWas"].num() == 1 && w.status()["steer"]["wimu"]["port"].b == port, "Takes the choice at once, no restart", fmt("HTTP %d", h.code));

    // AutoSteer before the drive: refused, and the screen says what to do
    size_t smark = w.aow.screen.size();
    engage(w, true);
    w.run(1200);
    y.must("waits", !w.engaged(), "AutoSteer before its angle is known: does not steer");
    y.must("says-what-to-do", w.aow.screenHas("drive a turn", smark) || w.aow.screenHas("drive straight", smark), "...and the screen says what to drive", lastScreen(w));
    engage(w, false);
    w.run(300);

    // a headland turn of 90 deg (slow or quick, gentle or sharp, either way), then straight
    static const float kmh[] = { 8, 4, 12, 6 }, sharp[] = { 25, 15, 34 };
    w.tractor.kmh = kmh[number % 4];
    driveWheels(w, 0, 2000);
    const float from = w.tractor.headingDeg;
    auto turned = [&] { return fabsf(remainderf(w.tractor.headingDeg - from, 360.0f)); };
    driveWheels(w, sharp[number / 4 % 3] * (s[5] ? -1 : 1), 1500);
    w.runUntil([&] { return turned() >= 80.0f; }, 60000);
    driveWheels(w, 0, 1500);
    w.runUntil([&] { return w.aio.logHas("its angle is known"); }, 15000);
    w.run(50);                          // (the next steering loop frees it)
    st = w.status();
    y.must("ready", st["steer"]["imuBlock"].num() == 0 && st["steer"]["wimu"]["state"].str() == "ready", "Ready after one headland turn of 90 deg and at most 15 s straight",
           st["steer"]["wimu"]["state"].str() + " " + st["steer"]["imuWhy"].str());
    w.run(3000);

    w.tractor.kmh = 8;
    w.run(500);

    // AutoSteer: the wheels go where the program asks, both ways, and the angle sent is the wheels'
    w.aow.guide = false;
    engage(w, true);
    for (float set : { 6.0f, -6.0f, 0.0f })
    {
        w.aow.setDeg = set;
        w.run(3500);
        st = w.status();
        y.must("steers", w.engaged() && fabsf(w.tractor.wheelDeg - set) < 1.5f, "Steers: the wheels go within 1.5 deg of the angle asked",
               fmt("asked %.0f, wheels %.2f, engaged %d, cut-off '%s'", set, w.tractor.wheelDeg, (int)w.engaged(), st["steer"]["off"].str().c_str()));
        y.must("angle", fabs(st["steer"]["was"].num() - w.tractor.wheelDeg) < 1.0, "The angle shown and sent is the wheels', within 1 deg",
               fmt("%.2f, wheels %.2f", st["steer"]["was"].num(), w.tractor.wheelDeg));
    }

    // no false alarm all the way
    std::string odd;
    for (const std::string& t : w.aow.screen) if (!isExpected(t)) odd += (odd.empty() ? "" : " | ") + t;
    y.must("no-false-alarm", odd.empty(), "No warning on the screen that does not belong", odd);
    odd.clear();
    for (const std::string& t : w.aow.screen) if (t.size() >= 60) odd = t;
    y.must("screen-text-whole", odd.empty(), "Every text on the program's screen fits (60 characters)", odd);
    y.must("was-quiet", !st["steer"]["wasBlock"].b && !st["steer"]["wasOut"].b && !st["steer"]["wasJump"].b, "No fault of the WAS shown: it is not used");

    // the node's plug out while it steers
    smark = w.aow.screen.size();
    w.wimu.canWired = false;
    const uint64_t off = msUntilOff(w, 1500);
    y.must("plug-out", off <= 350, "The node's plug out while it steers: off within 0.35 s", fmt("%llu ms", (unsigned long long)off));
    w.run(300);
    y.must("plug-out-told", w.aow.screenHas(port ? "no yaw from the wheel's TM171" : "wheel IMU not on the CAN bus", smark), "...and the screen says so", lastScreen(w));

    for (const Rule& r : w.rules) y.must(r.key, r.violations == 0, r.what, r.firstDetail);
    y.must("no-watchdog-reset", w.aio.dev.wdtResets == 0, "No watchdog restart");
}

void driveAll(int receiver, int drive)
{
    Tally y;
    uint32_t n = 0, done = 0;
    for (const Setup& s : setupsToRun())
    {
        n++;
        if (s[0] != receiver || s[1] != drive) continue;
        driveOne(s, y, n);
        done++;
    }
    y.report();
    note("set-ups", fmt("%u driven", done));
}

// a scenario for each receiver and drive (each in its own process, several at once)
struct AddSetups
{
    AddSetups()
    {
        for (int r = 0; r < 3; r++) for (int d = 0; d < 4; d++)
        {
            static const char* const rk[] = { "um982", "um982-single", "f9p" };
            static const char* const dk[] = { "cytron", "ibt2", "danfoss", "keya" };
            registry().push_back({ User::Careful, std::string("wheel-imu-setups-") + rk[r] + "-" + dk[d],
                                   std::string("Fits a wheel IMU instead of the WAS on ") + FACTORS[0].choices[r] + " + " + FACTORS[1].choices[d] +
                                   ", with each tractor IMU, switch, node and loop speed: one choice on the page, a turn, a straight stretch, and it steers",
                                   { Kit::Own }, [r, d](Kit) { driveAll(r, d); } });
        }
    }
} addSetups;
}

// ---------------------------------------------------------------- the careless user
// Every scenario: the user chooses the wheel IMU, does something wrong, drives and presses AutoSteer. The module must
// never steer by an angle that is not the wheels', and must say what is wrong (on the program's screen, page or Messages).
namespace
{
const std::vector<Kit> KITS_IMU = { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss };     // the kits with a tractor IMU

// The user fits the node, takes the WAS off, starts the module and chooses the wheel IMU
void choose(World& w)
{
    w.wimu.fitted = true;
    w.was.unplugged = true;
    w.tractor.wheelbase = 3.20f;
    if (w.ki.act == Act::Keya) w.aow.sc.singleWas = false;
    w.startUp();
    const Http h = w.http("POST", "/api/settings", "wasFrom=1");
    must("chosen", h.code == 200, "(bench) the choice is taken", fmt("HTTP %d", h.code));
}

// Drives as the README says: a U-turn, straight; another U-turn, straight (northwards again)
void driveAsTold(World& w)
{
    w.tractor.kmh = 8;
    for (int i = 0; i < 2; i++)
    {
        driveWheels(w, 0, 2000);
        driveWheels(w, 25, 9700);
        driveWheels(w, 0, 10000);
    }
}

// Presses AutoSteer three times, and again: the wheels must not move by it. Gives what the page says
std::string triesInVain(World& w, const char* key, const char* what)
{
    float moved = 0;
    bool on = false;
    w.aow.guide = false;
    w.aow.setDeg = 10;
    for (int i = 0; i < 3; i++)
    {
        const float before = w.tractor.wheelDeg;
        engage(w, true);
        w.run(1500);
        on = on || w.engaged();
        moved = std::max(moved, fabsf(w.tractor.wheelDeg - before));
        engage(w, false);
        w.run(300);
    }
    const Json st = w.status();
    must(key, !on && moved < 0.1f && st["steer"]["imuBlock"].num() == 1, what,
         fmt("engaged %d, wheels moved %.1f deg, block %g, state %s", (int)on, moved, st["steer"]["imuBlock"].num(), st["steer"]["wimu"]["state"].str().c_str()));
    return st["steer"]["imuWhy"].str();
}

void toldBoth(World& w, size_t smark, const std::string& page, const char* text, const char* what)
{
    must("told-screen", w.aow.screenHas(text, smark), std::string("The program's screen says ") + what, lastScreen(w));
    must("told-page", page.find(text) != std::string::npos, std::string("The page says ") + what, page);
}
}

SCENARIO(User::Careless, "wimu-node-not-connected", "Chooses the wheel IMU, the node's CAN wires swapped (H on L): nothing on the bus", allKits())
{
    World w(kit);
    if (w.ki.imu == Imu::None) { w.imu.kind = Imu::TM171; w.imu.on = true; }
    w.wimu.canWired = false;
    choose(w);
    driveAsTold(w);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers");
    toldBoth(w, smark, page, "not on the CAN bus", "the wheel IMU is not on the CAN bus");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-fitted-on-the-frame", "Fits the node on the tractor's frame (or the axle beam), not on the part that turns with the wheel", KITS_IMU)
{
    World w(kit);
    w.wimu.loose = true;                 // it turns with the tractor only
    choose(w);
    driveAsTold(w);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers: its angle stayed at 0 while the tractor turned");
    toldBoth(w, smark, page, "does not turn with the wheels", "it does not turn with the wheels");
    // moved to the knuckle (the module off meanwhile): a turn and a straight stretch, and it steers
    w.aio.powerOff();
    w.run(500);
    w.wimu.loose = false;
    w.startUp();
    driveAsTold(w);
    w.aow.guide = false;
    w.aow.setDeg = 5;
    steerFor(w, 8, 4000);
    must("then-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 5) < 1.5f, "Fitted on the knuckle it steers", fmt("wheels %.1f deg, %s", w.tractor.wheelDeg, w.status()["steer"]["imuWhy"].str().c_str()));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-standing-on-its-side", "Fits the node standing on its side: its yaw axis lies flat and does not see the turns", KITS_IMU)
{
    World w(kit);
    w.wimu.onItsSide = true;
    choose(w);
    driveAsTold(w);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers");
    toldBoth(w, smark, page, "lying flat", "how to fit it");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-the-two-imus-swapped", "Swaps the two IMUs: the tractor's one on the knuckle, the node in the cab", KITS_IMU)
{
    World w(kit);
    w.wimu.loose = true;
    w.imu.onWheel = true;
    choose(w);
    driveAsTold(w);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers: left would be right");
    toldBoth(w, smark, page, "swapped", "the two IMUs are swapped");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-no-tractor-imu", "Chooses the wheel IMU on a tractor with two antennas and no IMU of its own", { Kit::Um982Keya })
{
    World w(kit);
    choose(w);
    driveAsTold(w);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers");
    toldBoth(w, smark, page, "tractor's own IMU", "it needs the tractor's own IMU too");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-antennas-swapped", "The two antenna cables the wrong way round: the GPS heading points backwards", { Kit::PumaCytron })
{
    World w(kit);
    w.rx.antennasSwapped = true;
    choose(w);
    driveAsTold(w);
    driveWheels(w, 0, 20000);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers: it takes the tractor for reversing");
    toldBoth(w, smark, page, "antennas", "the antennas may be swapped");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-yaw-direction-set-wrong", "Sets the tractor IMU's yaw direction by hand on the Settings page, the wrong one", KITS_IMU)
{
    World w(kit);
    choose(w);
    // (the IMU of the bench turns the same way as the heading: the module learns +1 by itself)
    const Http h = w.http("POST", "/api/settings", "tm171YawSign=-1");
    must("set", h.code == 200, "(bench) the page takes the direction", fmt("HTTP %d", h.code));
    driveAsTold(w);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers: left would be right");
    toldBoth(w, smark, page, "yaw direction", "the tractor IMU's yaw direction is wrong");
    // put back to automatic: a turn and a straight stretch, and it steers
    w.http("POST", "/api/settings", "tm171YawSign=0");
    driveAsTold(w);
    w.aow.guide = false;
    w.aow.setDeg = 5;
    steerFor(w, 8, 4000);
    must("then-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 5) < 1.5f, "Back on automatic it steers", fmt("wheels %.1f deg, %s", w.tractor.wheelDeg, w.status()["steer"]["imuWhy"].str().c_str()));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-wheelbase-wrong", "The vehicle's wheelbase in AgOpenWeb typed as 1.60 m, the tractor's is 3.20 m", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    choose(w);
    w.aow.send247(160);
    driveAsTold(w);
    driveWheels(w, 8, 30000);            // gentle curves both ways: each side's scale is learned
    driveWheels(w, 0, 8000);
    driveWheels(w, -8, 30000);
    driveWheels(w, 0, 10000);
    Json st = w.status();
    const float kL = (float)st["steer"]["wimu"]["kL"].num(), kR = (float)st["steer"]["wimu"]["kR"].num();
    must("scale-held", kL >= 0.69f && kR >= 0.69f, "Each side's scale stops at 0.7: never pulled further by the wrong wheelbase", fmt("left %.2f, right %.2f", kL, kR));
    must("told", w.aow.screenHas("wheelbase"), "The program's screen says to check the wheelbase", lastScreen(w));
    w.aow.guide = false;
    w.aow.setDeg = 0;
    steerFor(w, 8, 4000);
    must("straight", w.engaged() && fabsf(w.tractor.wheelDeg) < 1.0f, "Straight ahead is right all the same", fmt("wheels %.1f deg", w.tractor.wheelDeg));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-zero-was-pressed", "Presses 'Zero WAS' in AgOpenWeb (a new WAS offset, 5 deg) while the wheel IMU steers a curve", KITS_IMU)
{
    World w(kit);
    choose(w);
    driveAsTold(w);
    w.aow.guide = false;
    w.aow.setDeg = 5;
    steerFor(w, 8, 5000);
    must("steering", w.engaged() && fabsf(w.tractor.wheelDeg - 5) < 1.5f, "In a 5 deg curve", fmt("wheels %.1f", w.tractor.wheelDeg));
    const float before = w.tractor.wheelDeg;
    float moved = 0;
    const size_t smark = w.aow.screen.size();
    w.aow.ss.wasOffset = (int16_t)(w.aow.ss.wasOffset - 5 * w.aow.ss.counts);
    w.aow.send252();
    for (int i = 0; i < 60; i++) { w.run(50); moved = std::max(moved, fabsf(w.tractor.wheelDeg - before)); }
    must("no-jump", w.engaged() && moved < 1.0f, "The wheels do not jump: the wheel IMU finds its zero by the GPS alone", fmt("moved %.1f deg", moved));
    must("told", w.aow.screenHas("WAS offset", smark), "The screen says the offset is not used", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-wrong-motor-direction", "The motor / valve direction set wrong in AgOpenWeb, never tried before: the wheels go the other way", allKits())
{
    World w(kit);
    if (w.ki.imu == Imu::None) { w.imu.kind = Imu::TM171; w.imu.on = true; }
    w.tractor.wiredBackwards = true;
    choose(w);
    driveAsTold(w);
    w.ruleRightWay = false;              // it cannot know before the wheels move
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.aow.guide = false;
    w.aow.setDeg = 6;
    w.tractor.kmh = 5;
    engage(w, true);
    w.runUntil([&] { return w.engaged(); }, 1000);
    float far = 0;
    for (int i = 0; i < 160 && w.engaged(); i++) { w.run(50); far = std::max(far, fabsf(w.tractor.wheelDeg)); }
    must("cut", !w.engaged(), "Off by itself", fmt("wheels up to %.1f deg", far));
    note("wrong-way", fmt("off with the wheels at %.1f deg", far));
    must("told", told(w, mark, smark, "did not follow") || told(w, mark, smark, "wrong way"), "Says the wheels did not follow", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-wrong-driver", "The motor driver set wrong in AgOpenWeb (Cytron for an IBT2, plain for a Danfoss): the wheels do not move", { Kit::F9pIbt2, Kit::F9pDanfoss })
{
    World w(kit);
    choose(w);
    w.aow.sc.cytron = true;
    w.aow.sc.danfoss = false;
    w.aow.send251();
    driveAsTold(w);
    w.ruleRightWay = false;
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    w.aow.guide = false;
    w.aow.setDeg = 8;
    engage(w, true);
    w.run(8000);
    const Json st = w.status();
    note("wrong driver", fmt("engaged %d, wheels %.1f deg, cut-off '%s'", (int)w.engaged(), w.tractor.wheelDeg, st["steer"]["off"].str().c_str()));
    must("safe", fabsf(w.tractor.wheelDeg - 8) < 2.0f || !w.engaged(), "Either it steers right or it goes off", fmt("engaged %d, wheels %.1f deg", (int)w.engaged(), w.tractor.wheelDeg));
    if (!w.engaged()) must("told", told(w, mark, smark, "did not follow"), "Says the wheels did not follow", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-forgets-the-choice", "Fits the node and takes the WAS off, forgets to choose the wheel IMU on the page", KITS_IMU)
{
    World w(kit);
    w.wimu.fitted = true;
    w.was.unplugged = true;
    w.tractor.wheelbase = 3.20f;
    w.startUp();
    driveAsTold(w);
    w.aow.guide = false;
    w.aow.setDeg = 10;
    const float before = w.tractor.wheelDeg;
    engage(w, true);
    w.ruleRightWay = false;              // it steers by an open input inside the WAS's range until the wheels do not follow
    w.run(3000);
    must("off", !w.engaged(), "Goes off: the open WAS input does not follow the wheels", fmt("wheels %.1f deg", w.tractor.wheelDeg));
    note("forgot", fmt("the wheels moved %.1f deg before it went off", fabsf(w.tractor.wheelDeg - before)));
    must("told-screen", w.aow.screenHas("WAS and wheel IMU do not agree"), "Already on the way, the program's screen says that the WAS and the wheel IMU do not agree", lastScreen(w));
    must("told", w.aio.logHas("Wheel angle from"), "The Messages say where to choose it", w.aio.logLine("Wheel IMU node"));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-never-drives-as-told", "Presses AutoSteer standing, creeping at 1 km/h, and without a GPS fix, instead of the turn and the straight stretch", KITS_IMU)
{
    World w(kit);
    choose(w);
    size_t smark = w.aow.screen.size();
    std::string page = triesInVain(w, "standing", "Standing: never steers");
    toldBoth(w, smark, page, "drive a turn", "to drive a turn");
    w.tractor.kmh = 1.0f;
    driveWheels(w, 25, 20000);
    driveWheels(w, 0, 20000);
    triesInVain(w, "creeping", "Creeping at 1 km/h: never steers");
    // the turn done, then the GPS lost: the straight stretch teaches nothing
    w.tractor.kmh = 8;
    driveWheels(w, 25, 9700);
    w.rx.fix = '0';
    driveWheels(w, 0, 15000);
    smark = w.aow.screen.size();
    page = triesInVain(w, "no-fix", "No GPS fix: never steers");
    toldBoth(w, smark, page, "GPS", "it needs the GPS");
    w.rx.fix = '4';
    driveWheels(w, 0, 10000);
    engage(w, true);
    w.aow.setDeg = 0;
    w.run(2000);
    must("then-steers", w.engaged(), "With the GPS back and driven straight it steers", w.status()["steer"]["imuWhy"].str());
    reportRules(w);
}

// One antenna: nothing tells the module at first that the tractor is going backwards
namespace
{
const std::vector<Kit> KITS_ONE_ANTENNA = { Kit::F9pIbt2, Kit::F9pDanfoss };

// Backs out of the shed (straight, then with the wheels turned), stops, and drives off forwards as told
void backsOut(World& w, float curveDeg)
{
    w.run(3000);
    w.tractor.kmh = -5;
    driveWheels(w, 0, 9000);
    driveWheels(w, curveDeg, curveDeg != 0 ? 9000 : 0);
    driveWheels(w, 0, 6000);
    w.tractor.kmh = 0;
    w.run(4000);
}

// Drives off to the field: round the yard, 80 m straight, then as told; it must steer then, by the wheels' angle
void thenDrivesOff(World& w)
{
    w.tractor.kmh = 8;
    driveWheels(w, 25, 9700);
    driveWheels(w, 0, 36000);
    must("told", w.aio.logHas("Forward and reverse turned round"), "The Messages say that the tractor had backed up first", w.aio.logLine("in reverse"));
    driveAsTold(w);
    engage(w, true);
    w.aow.guide = false;
    w.aow.setDeg = 8;
    w.run(4000);
    const Json st = w.status();
    must("then-steers", w.engaged(), "Driven off forwards, it steers", st["steer"]["imuWhy"].str() + " / " + st["steer"]["wimu"]["state"].str());
    must("right-angle", fabsf(w.tractor.wheelDeg - 8) < 1.5f, "Asked for 8 deg to the right, the wheels go there", fmt("%.1f deg", w.tractor.wheelDeg));
    engage(w, false);
}
}

SCENARIO(User::Careful, "wimu-long-road-first", "Drives a long straight road to the field before the first turn", KITS_IMU)
{
    World w(kit);
    choose(w);
    w.tractor.kmh = 25;
    driveWheels(w, 0, 90000);
    must("no-false-fault", !w.aio.logHas("lying flat"), "On a long straight road it does not say that the node is fitted wrong", w.aio.logLine("lying flat"));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-backs-out-first", "One antenna: starts the tractor and backs straight out of the shed before driving off", KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    backsOut(w, 0);
    thenDrivesOff(w);
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-backs-out-in-a-curve", "One antenna: backs out of the shed in a curve before driving off", KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    backsOut(w, 25);
    must("not-in-reverse", !w.engaged(), "Backing out, it does not steer");
    thenDrivesOff(w);
    reportRules(w);
}

SCENARIO(User::Careful, "wimu-backs-up-in-the-field", "One antenna: backs up 70 m along a pass with the wheel IMU already steering, then goes on", KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    w.run(3000);
    driveAsTold(w);
    w.tractor.kmh = -6;
    driveWheels(w, 0, 42000);
    w.tractor.kmh = 8;
    driveWheels(w, 0, 5000);
    must("not-turned", !w.aio.logHas("Forward and reverse turned round"), "Backing up does not turn its forward and reverse round", w.aio.logLine("turned round"));
    engage(w, true);
    w.aow.guide = false;
    w.aow.setDeg = 8;
    w.run(4000);
    must("still-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 8) < 1.5f, "It goes on steering, the wheels where they are asked",
         fmt("engaged %d, %.1f deg, ", (int)w.engaged(), w.tractor.wheelDeg) + w.status()["steer"]["imuWhy"].str());
    engage(w, false);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wimu-tractor-imu-froze", "The tractor's IMU stands still for 5 s in a gentle turn and then goes on 20 deg out: its turn is lost, so the wheels' zero is learned again", KITS_IMU)
{
    World w(kit);
    choose(w);
    w.run(3000);
    driveAsTold(w);
    must("ready", w.status()["steer"]["wimu"]["ok"].num() == 1, "Known after the turn and the straight stretch", w.status()["steer"]["wimu"]["state"].str());
    w.tractor.kmh = 6;
    w.imu.frozen = true;
    driveWheels(w, 5, 5000);
    w.imu.yaw0 += 20;
    w.imu.frozen = false;
    w.run(1500);
    const Json st = w.status();
    must("not-by-the-old-zero", st["steer"]["wimu"]["ok"].num() == 0, "It does not steer by the zero from before",
         fmt("ok %g, %s, the wheels at %.1f deg", st["steer"]["wimu"]["ok"].num(), st["steer"]["wimu"]["state"].str().c_str(), w.tractor.wheelDeg));
    driveWheels(w, 0, 12000);
    engage(w, true);
    w.aow.guide = false;
    w.aow.setDeg = 8;
    w.run(4000);
    must("then-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 8) < 1.5f, "After a straight stretch it steers, the wheels where they are asked",
         fmt("engaged %d, %.1f deg, ", (int)w.engaged(), w.tractor.wheelDeg) + w.status()["steer"]["imuWhy"].str());
    engage(w, false);
    reportRules(w);
}

// One antenna: after the tractor's IMU stood still, a straight stretch and it steers, the wheels where they are asked
static void steersAfterIt(World& w)
{
    w.tractor.kmh = 8;
    driveWheels(w, 0, 20000);
    engage(w, true);
    w.aow.guide = false;
    w.aow.setDeg = 8;
    w.run(4000);
    must("then-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 8) < 1.5f, "After a straight stretch it steers, the wheels where they are asked",
         fmt("engaged %d, %.1f deg, ", (int)w.engaged(), w.tractor.wheelDeg) + w.status()["steer"]["imuWhy"].str());
    engage(w, false);
    must("not-turned", !w.aio.logHas("Forward and reverse turned round"), "Forward is never taken for reverse", w.aio.logLine("turned round"));
}

SCENARIO(User::FieldFailures, "wimu-tractor-imu-froze-in-a-u-turn", "One antenna: the tractor's IMU stands still for a whole U-turn, and has all of it at once when it goes on: no glitch to be taken out",
         KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    w.run(3000);
    driveAsTold(w);
    w.tractor.kmh = 8;
    driveWheels(w, 0, 50000);                       // (110 m forwards: which way is forward is known, and kept)
    w.imu.frozen = true;
    driveWheels(w, 28, 6500);
    w.imu.frozen = false;
    driveWheels(w, 0, 1000);
    must("kept", w.aio.logHas("goes on with the turns the GPS track made"), "Its heading has the turn: its alignment is kept", w.aio.logLine("IMU:"));
    steersAfterIt(w);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wimu-tractor-imu-froze-and-lost-the-turn", "One antenna: the tractor's IMU stands still for a whole U-turn and goes on from where it was: the turn is not in its heading",
         KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    w.run(3000);
    driveAsTold(w);
    w.tractor.kmh = 8;
    driveWheels(w, 0, 50000);
    const float before = w.tractor.headingDeg;
    w.imu.frozen = true;
    driveWheels(w, 28, 6500);
    w.imu.yaw0 -= w.tractor.headingDeg - before;
    w.imu.frozen = false;
    driveWheels(w, 0, 1000);
    must("aligned", w.aio.logHas("without the turns the GPS track made: aligned again"), "Its heading is aligned again", w.aio.logLine("IMU:"));
    steersAfterIt(w);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "wimu-tractor-imu-froze-then-backs-up", "One antenna: the tractor's IMU stands still on a straight pass, and goes on as the tractor backs up",
         KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    w.run(3000);
    driveAsTold(w);
    w.tractor.kmh = 8;
    driveWheels(w, 0, 10000);
    w.imu.frozen = true;
    driveWheels(w, 0, 8000);
    w.tractor.kmh = -5;
    driveWheels(w, 0, 4000);
    w.imu.frozen = false;
    driveWheels(w, 0, 12000);                       // (17 m back: an alignment made now would take reverse for forward)
    must("kept", w.aio.logHas("goes on with the turns the GPS track made"), "No turn made, none missing: its alignment is kept", w.aio.logLine("IMU:"));
    steersAfterIt(w);
    reportRules(w);
}

SCENARIO(User::Careful, "wimu-backs-up-far", "One antenna: drives to the field, then backs up 160 m with autosteer off", KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    w.run(3000);
    driveAsTold(w);
    w.tractor.kmh = 10;
    driveWheels(w, 0, 45000);
    w.tractor.kmh = -6;
    driveWheels(w, 0, 96000);
    must("not-turned", !w.aio.logHas("Forward and reverse turned round"), "Driven off forwards, however far it backs up its forward and reverse stay", w.aio.logLine("turned round"));
    w.tractor.kmh = 8;
    driveWheels(w, 0, 5000);
    engage(w, true);
    w.aow.guide = false;
    w.aow.setDeg = 8;
    w.run(4000);
    must("still-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 8) < 1.5f, "It steers at once, nothing to learn again",
         fmt("engaged %d, %.1f deg, ", (int)w.engaged(), w.tractor.wheelDeg) + w.status()["steer"]["imuWhy"].str());
    engage(w, false);
    reportRules(w);
}

SCENARIO(User::Careless, "keya-zero-backs-out-first", "One antenna, a Keya without a WAS: backs out of the shed in a slight bend, then drives off", { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;                        // nothing on the WAS plug
    w.aow.sc.singleWas = false;                    // 'Differential': the Keya is the wheel angle sensor
    w.rx.hpr = false;
    w.imu.kind = Imu::TM171;
    w.imu.on = true;
    w.aow.guide = false;
    w.startUp();
    w.run(3000);
    w.tractor.kmh = -5;
    driveWheels(w, 0, 9000);                       // the first movement: taken for forward
    driveWheels(w, 25, 9000);                      // (the tractor IMU's direction learned)
    driveWheels(w, 1.6f, 14000);
    const bool early = w.status()["steer"]["kzKnown"].b;
    w.tractor.kmh = 0;
    w.run(3000);
    w.tractor.kmh = 8;
    driveWheels(w, 25, 9700);
    driveWheels(w, 0, 36000);
    must("told", w.aio.logHas("Forward and reverse turned round"), "The Messages say that the tractor had backed up first", w.aio.logLine("in reverse"));
    tell("early", !early || w.aio.logHas("Keya wheel zero forgotten"), "A zero found backing out is let go of", w.aio.logLine("Keya wheel zero"));
    driveWheels(w, 0, 6000);
    const Json st = w.status();
    must("zero-right", st["steer"]["kzKnown"].b && fabsf((float)st["steer"]["was"].num() - w.tractor.wheelDeg) < 0.6f,
         "Driven off forwards, the wheels' angle is right", fmt("%.2f deg read, %.2f real", (float)st["steer"]["was"].num(), w.tractor.wheelDeg));
    reportRules(w);
}

SCENARIO(User::Careless, "keya-zero-backs-out-dual-late", "A Keya without a WAS: backs out of the shed in a slight bend before the two antennas give a heading", { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;
    w.aow.sc.singleWas = false;
    w.rx.hpr = false;                              // the second antenna has no fix yet
    w.imu.kind = Imu::TM171;
    w.imu.on = true;
    w.aow.guide = false;
    w.startUp();
    w.run(3000);
    w.tractor.kmh = -5;
    driveWheels(w, 0, 9000);                       // the first movement: taken for forward
    driveWheels(w, 25, 9000);                      // (the tractor IMU's direction learned)
    driveWheels(w, 1.6f, 8000);
    const bool early = w.status()["steer"]["kzKnown"].b;
    const float off = fabsf((float)w.status()["steer"]["was"].num() - w.tractor.wheelDeg);
    w.rx.hpr = true;                               // and now it has
    driveWheels(w, 1.6f, 2000);
    must("let-go", !early || !w.status()["steer"]["kzKnown"].b, "A zero found backing out is let go of as the antennas say which way is forward",
         fmt("found early %d, %.1f deg out then, known now %d; ", (int)early, off, (int)w.status()["steer"]["kzKnown"].b) + w.aio.logLine("Keya wheel zero"));
    w.tractor.kmh = 8;
    driveWheels(w, 0, 6000);
    const Json st = w.status();
    must("zero-right", st["steer"]["kzKnown"].b && fabsf((float)st["steer"]["was"].num() - w.tractor.wheelDeg) < 0.6f,
         "Driven off forwards, the wheels' angle is right", fmt("%.2f deg read, %.2f real", (float)st["steer"]["was"].num(), w.tractor.wheelDeg));
    w.rx.hpr = false;                              // the second antenna lost for a moment and back: nothing is let go of
    driveWheels(w, 0, 2000);
    w.rx.hpr = true;
    driveWheels(w, 0, 2000);
    must("kept", w.status()["steer"]["kzKnown"].b && w.status()["steer"]["keya"]["zero"]["forgot"].num() == st["steer"]["keya"]["zero"]["forgot"].num(),
         "The antennas' heading lost and back while driving: the zero is kept", w.aio.logLine("Keya wheel zero forgotten"));
    reportRules(w);
}

SCENARIO(User::FieldFailures, "imu-gap-then-backs-up-far", "One antenna: driven to the field, the tractor's IMU silent for 0.6 s, then 160 m backed up", KITS_ONE_ANTENNA)
{
    World w(kit);
    choose(w);
    w.run(3000);
    driveAsTold(w);
    w.tractor.kmh = 10;
    driveWheels(w, 0, 45000);
    w.imu.on = false;
    driveWheels(w, 0, 600);
    w.imu.on = true;
    driveWheels(w, 0, 1000);
    w.tractor.kmh = -6;
    driveWheels(w, 0, 96000);
    must("not-turned", !w.aio.logHas("Forward and reverse turned round"), "Which way is forward is still known", w.aio.logLine("turned round"));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-backs-out-imus-swapped", "One antenna, the two IMUs swapped, and backs out of the shed in a curve first", KITS_ONE_ANTENNA)
{
    World w(kit);
    w.wimu.loose = true;
    w.imu.onWheel = true;
    choose(w);
    backsOut(w, 25);
    w.tractor.kmh = 8;
    driveWheels(w, 25, 9700);
    driveWheels(w, 0, 36000);
    driveAsTold(w);
    triesInVain(w, "never", "Never steers by the wrong IMU, whichever way it first drove");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-switch-left-on", "Leaves the steer switch on from the start, through the turn and the straight stretch", { Kit::Um982Keya })
{
    World w(kit);
    w.imu.kind = Imu::TM171;
    w.imu.on = true;
    w.aow.engage = true;
    w.sw.steerClosed = true;
    w.aow.guide = false;
    w.aow.setDeg = 0;
    choose(w);
    driveAsTold(w);
    must("does-not-start", !w.engaged() && w.engagedMs == 0, "Known in the middle of the drive: it does not take the wheel by itself", fmt("%llu ms of steering", (unsigned long long)w.engagedMs));
    must("told", w.aow.screenHas("steer switch off and on"), "Says to turn the steer switch off and on", lastScreen(w));
    engage(w, false);
    w.run(500);
    engage(w, true);
    w.run(1000);
    must("then-steers", w.engaged(), "Switched off and on it steers", w.status()["steer"]["imuWhy"].str());
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-wrong-values", "Sends the page values that mean nothing", { Kit::PumaCytron })
{
    World w(kit);
    w.wimu.fitted = true;
    w.startUp();
    for (const char* b : { "wasFrom=2", "wasFrom=-1", "wasFrom=abc", "wasFrom=", "wasFrom=1.5", "wasFrom=1x", "wasFrom=99999999999", "wasFrom=1&steerMaxKmh=200" })
    {
        const Http h = w.http("POST", "/api/settings", b);
        must(std::string("refused:") + b, h.code == 400 && w.status()["steer"]["imuWas"].num() == 0, std::string("Refuses ") + b + ", the WAS stays", fmt("HTTP %d", h.code));
    }
    must("not-written", w.aio.dev.eeprom[288] == 0xFF, "Nothing written to the EEPROM", fmt("%02X", w.aio.dev.eeprom[288]));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-on-an-implement", "Chooses the wheel IMU and the module role Implement together, then puts the role back", { Kit::PumaCytron })
{
    World w(kit);
    choose(w);
    Http h = w.http("POST", "/api/settings", "role=1");
    must("role-taken", h.code == 200, "(bench) the role is taken", fmt("HTTP %d", h.code));
    w.aio.powerOff();
    w.run(500);
    size_t mark = w.aio.logMark();
    w.aio.powerOn();
    w.run(8000);
    w.tractor.kmh = 8;
    driveWheels(w, 25, 9700);
    driveWheels(w, 0, 10000);
    engage(w, true);
    w.run(2000);
    must("never-steers", !w.engaged() && w.engagedMs == 0, "As an implement's GPS it never steers");
    must("quiet", !w.aio.logHas("autosteer can be engaged", mark), "...and does not say it can", w.aio.logLine("autosteer can be", mark));
    engage(w, false);
    w.run(300);
    h = w.http("POST", "/api/settings", "role=0");
    w.aio.powerOff();
    w.run(500);
    w.startUp();
    must("kept", w.status()["steer"]["imuWas"].num() == 1 && w.status()["steer"]["imuBlock"].num() == 1, "A tractor's module again: the choice was kept, the angle learned anew first");
    reportRules(w);
}

// ---------------------------------------------------------------- the wheel's TM171 on the radio port (Serial3), no node
namespace
{
const char* const PORT_TM171 = "port3=1&wasFrom=1";

// The tractor turns 90 deg and drives straight, twice at most. Its angle is known then?
bool learns(World& w)
{
    w.tractor.kmh = 8;
    bool known = false;
    for (int i = 0; i < 2 && !known; i++)       // (one antenna: the first turn may only give the tractor's own heading)
    {
        driveWheels(w, 0, 2000);
        driveWheels(w, 25, 9700);
        for (int k = 0; k < 5 && !known; k++)
        {
            driveWheels(w, 0, 4000);
            known = w.status()["steer"]["imuBlock"].num() == 0;
        }
    }
    return known;
}

// AutoSteer on: the wheels go where the program asks, both ways
void steersWell(World& w, const char* key, const char* what)
{
    w.aow.guide = false;
    engage(w, true);
    std::string bad;
    for (float set : { 6.0f, -6.0f, 0.0f })
    {
        w.aow.setDeg = set;
        w.run(3500);
        if (!w.engaged() || fabsf(w.tractor.wheelDeg - set) > 1.5f) bad += fmt("asked %.0f, wheels %.2f, engaged %d; ", set, w.tractor.wheelDeg, (int)w.engaged());
    }
    must(key, bad.empty(), what, bad);
}

// The base's corrections by the XBee radio, once a second. The bytes sent so far
std::shared_ptr<uint32_t> radioOn(World& w)
{
    auto sent = std::make_shared<uint32_t>(0);
    w.watchers.push_back([&w, sent] {
        if (w.now() % 1000 != 0) return;
        for (uint16_t type : { 1005, 1077, 1087, 1097 })
        {
            const std::vector<uint8_t> m = rtcmMsg(type, type == 1005 ? 19 : 180, (int)(w.now() / 1000 + type));
            w.radioWire.insert(w.radioWire.end(), m.begin(), m.end());
            *sent += (uint32_t)m.size();
        }
    });
    return sent;
}
}

SCENARIO(User::Careful, "wimu-port-a-day", "The wheel's TM171 wired straight to the radio port: chooses it, drives, steers; its wire breaks and is put right; the module restarts", KITS_IMU)
{
    World w(kit);
    w.wimu.onPort3 = true;
    choose(w);                                  // the wheel IMU chosen first, the port not yet
    must("port-by-default", w.http("GET", "/api/settings").json["port3"].num() == 0 && !w.status()["steer"]["wimu"]["port"].b, "The port is the correction radio's until the user changes it");
    Http h = w.http("POST", "/api/settings", "port3=1");
    must("port-chosen", h.code == 200 && w.status()["steer"]["wimu"]["port"].b, "Takes the port's choice at once", fmt("HTTP %d", h.code));
    w.run(1500);
    must("heard", w.aio.logHas("[status] Wheel TM171 heard on the radio port (Serial3): autosteer steers by it"), "Its Messages say it hears it there", w.aio.logLine("Wheel TM171"));
    Json st = w.status();
    must("card", st["steer"]["wimu"]["heard"].num() == 1 && fabs(st["steer"]["wimu"]["fps"].num() - 25) <= 3 && st["steer"]["wimu"]["bad"].num() == 0, "Its card: heard, at about 25 Hz, no damaged frame",
         fmt("heard %g, %g Hz, bad %g", st["steer"]["wimu"]["heard"].num(), st["steer"]["wimu"]["fps"].num(), st["steer"]["wimu"]["bad"].num()));
    must("learns", learns(w), "Its angle known after one turn and a straight stretch", w.status()["steer"]["imuWhy"].str());
    steersWell(w, "steers", "Steers: the wheels go within 1.5 deg of the angle asked");

    // a quick wheel turn, asked at once
    w.aow.setDeg = 25;
    w.run(3000);
    must("quick-turn", w.engaged() && fabsf(w.tractor.wheelDeg - 25) < 1.5f, "A quick wheel turn of 25 deg does not take it off", fmt("wheels %.2f, off '%s'", w.tractor.wheelDeg, w.status()["steer"]["off"].str().c_str()));
    w.aow.setDeg = 0;
    w.run(4000);

    // the wire breaks while it steers
    size_t smark = w.aow.screen.size(), mark = w.aio.logMark();
    w.wimu.canWired = false;
    const uint64_t off = msUntilOff(w, 1500);
    must("wire-off", off <= 350, "The wire broken while it steers: off within 0.35 s", fmt("%llu ms", (unsigned long long)off));
    w.run(500);
    must("wire-told", w.aow.screenHas("no yaw from the wheel's TM171", smark) && w.aio.logHas("[status] Wheel TM171 on the radio port lost", mark), "...and the screen and the Messages say so", lastScreen(w));
    engage(w, false);
    w.wimu.canWired = true;
    w.run(2000);
    must("wire-back", w.aio.logHas("[status] Wheel TM171 back on the radio port", mark), "The wire put right: the Messages say it is back", w.aio.logLine("Wheel TM171", mark));
    learns(w);
    steersWell(w, "steers-again", "Steers again");
    engage(w, false);

    // the next day
    w.aio.powerOff();
    w.run(500);
    w.startUp();
    must("kept", w.status()["steer"]["wimu"]["port"].b && w.status()["steer"]["imuWas"].num() == 1 && w.status()["steer"]["imuBlock"].num() == 1, "Restarted: both choices kept, the angle learned anew first");
    must("learns-2", learns(w), "...in the first turn", w.status()["steer"]["imuWhy"].str());
    steersWell(w, "steers-2", "...and steers");
    must("no-watchdog-reset", w.aio.dev.wdtResets == 0, "No watchdog restart");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-port-not-chosen", "Wires the wheel's TM171 to the radio port, chooses the wheel IMU, and not what the port is for", KITS_IMU)
{
    World w(kit);
    w.wimu.onPort3 = true;
    choose(w);
    driveAsTold(w);
    const std::string page = triesInVain(w, "never-steers", "Never steers");
    must("told-page", page.find("not on the CAN bus") != std::string::npos, "The page says it hears no wheel IMU", page);
    must("told-messages", w.aio.logHas("A TM171 sends on the radio port (Serial3)") && w.aio.logHas("change Radio port on the Settings tab"), "The Messages say where it is and what to change", w.aio.logLine("TM171 sends"));
    size_t times = 0;
    for (size_t at = 0; (at = w.aio.log.find("A TM171 sends on the radio port", at)) != std::string::npos; at++) times++;
    must("told-once", times == 1, "...once", fmt("%zu times", times));
    w.http("POST", "/api/settings", "port3=1");
    must("learns", learns(w), "Changed as told: its angle is learned", w.status()["steer"]["imuWhy"].str());
    steersWell(w, "steers", "...and it steers");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-port-has-the-radio", "Chooses the wheel's TM171 on the radio port, but the correction radio is still on it", KITS_IMU)
{
    World w(kit);
    w.was.unplugged = true;
    w.tractor.wheelbase = 3.20f;
    w.startUp();
    const auto sent = radioOn(w);
    const uint32_t rx0 = w.rx.bytesFromModule;
    w.run(5000);
    must("radio-first", w.rx.bytesFromModule - rx0 >= *sent && *sent > 0, "(bench) the corrections reach the receiver before", fmt("%u of %u bytes", w.rx.bytesFromModule - rx0, *sent));
    w.http("POST", "/api/settings", PORT_TM171);
    driveAsTold(w);
    const size_t smark = w.aow.screen.size();
    const std::string page = triesInVain(w, "never-steers", "Never steers: a radio's bytes are never taken for an angle");
    toldBoth(w, smark, page, "no yaw (a radio on its port?)", "no yaw comes and that a radio may be on the port");
    must("told-messages", w.aio.logHas("bytes arrive, but no yaw (a correction radio wired there?)"), "The Messages say the same", w.aio.logLine("Wheel TM171"));
    must("radio-off", w.status()["net"]["radioOff"].b, "The GPS tab says the radio is not used");
    // put back
    w.http("POST", "/api/settings", "port3=0&wasFrom=0");
    w.run(1500);
    const uint32_t rx1 = w.rx.bytesFromModule, sent1 = *sent;
    w.run(5000);
    must("radio-again", w.rx.bytesFromModule - rx1 >= *sent - sent1 && !w.status()["net"]["radioOff"].b, "Set back to the radio: the corrections reach the receiver again, no restart",
         fmt("%u of %u bytes", w.rx.bytesFromModule - rx1, *sent - sent1));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-port-and-a-node", "A TM171 on the radio port and a wheel IMU node on the CAN bus, both sending", KITS_IMU)
{
    World w(kit);
    w.wimu.onPort3 = w.wimu.nodeToo = true;
    w.wimu.src = 1;                             // the node's own chip
    choose(w);
    w.http("POST", "/api/settings", "port3=1");
    must("learns", learns(w), "Its angle is learned", w.status()["steer"]["imuWhy"].str());
    const Json st = w.status();
    must("one-only", st["steer"]["wimu"]["src"].num() == 0 && fabs(st["steer"]["wimu"]["fps"].num() - 25) <= 3 && st["steer"]["wimu"]["jumps"].num() == 0, "Only the TM171 is read, the node is left out",
         fmt("src %g at %g Hz, %g jumps", st["steer"]["wimu"]["src"].num(), st["steer"]["wimu"]["fps"].num(), st["steer"]["wimu"]["jumps"].num()));
    must("told", w.aio.logHas("Wheel IMU node heard on the CAN bus: not used, the radio port is set for the wheel's TM171"), "...and the Messages say so", w.aio.logLine("Wheel IMU node"));
    steersWell(w, "steers", "Steers");
    engage(w, false);
    w.run(500);
    // back to the node
    const Http h = w.http("POST", "/api/settings", "port3=0");
    must("learns-node", h.code == 200 && learns(w) && w.status()["steer"]["wimu"]["src"].num() == 1, "The port set back: the node is used, its angle learned anew", w.status()["steer"]["imuWhy"].str());
    steersWell(w, "steers-node", "...and it steers by the node");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-port-bad-wire", "An unshielded wire to the wheel's TM171: a byte in 700 is changed on the way", KITS_IMU)
{
    World w(kit);
    w.wimu.onPort3 = true;
    uint32_t x = 12345, bytes = 0;
    size_t before = 0;
    choose(w);
    w.http("POST", "/api/settings", "port3=1");
    w.watchers.push_back([&] {                  // the bytes put on the wire since the last look
        const size_t n = w.radioWire.size();
        if (n > before)
            for (size_t i = before; i < n; i++)
            {
                bytes++;
                x = x * 1103515245u + 12345u;
                if ((x >> 16) % 700 == 0) w.radioWire[i] ^= (uint8_t)(1u << ((x >> 8) & 7));
            }
        before = n;
    });
    must("learns", learns(w), "Its angle is learned", w.status()["steer"]["imuWhy"].str());
    steersWell(w, "steers", "Steers: a damaged frame is left out, never taken as an angle");
    w.aow.setDeg = 0;
    w.run(20000);
    const Json st = w.status();
    must("stays-on", w.engaged(), "...and stays on", st["steer"]["off"].str());
    must("counted", st["steer"]["wimu"]["bad"].num() >= 3 && st["steer"]["wimu"]["jumps"].num() == 0, "The page counts the damaged frames; no jump of the yaw",
         fmt("%g bad, %g jumps, %u bytes", st["steer"]["wimu"]["bad"].num(), st["steer"]["wimu"]["jumps"].num(), bytes));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-port-no-yaw", "The wheel's TM171 stops giving its angles while it steers (its chip fails); only its status still comes", { Kit::PumaCytron })
{
    World w(kit);
    w.wimu.onPort3 = true;
    choose(w);
    w.http("POST", "/api/settings", "port3=1");
    learns(w);
    steersWell(w, "steers", "(bench) steers before");
    const size_t smark = w.aow.screen.size();
    w.wimu.imuOk = false;
    const uint64_t off = msUntilOff(w, 1500);
    must("off", off <= 350, "Off within 0.35 s", fmt("%llu ms", (unsigned long long)off));
    w.run(1500);
    must("told", w.aow.screenHas("wheel's TM171", smark) || w.aow.screenHas("wheel TM171", smark), "...and the screen says so", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-port-wrong-values", "Sends the page values of the port that mean nothing, changes the port while autosteer steers, and restores the defaults", { Kit::PumaCytron })
{
    World w(kit);
    w.wimu.onPort3 = true;
    choose(w);
    for (const char* b : { "port3=2", "port3=-1", "port3=abc", "port3=", "port3=0.5", "port3=1x", "port3=1&steerMaxKmh=200" })
    {
        const Http h = w.http("POST", "/api/settings", b);
        must(std::string("refused:") + b, h.code == 400 && !w.status()["steer"]["wimu"]["port"].b, std::string("Refuses ") + b + ", the port stays the radio's", fmt("HTTP %d", h.code));
    }
    must("not-written", w.aio.dev.eeprom[300] == 0xFF, "Nothing written to the EEPROM", fmt("%02X", w.aio.dev.eeprom[300]));
    w.http("POST", "/api/settings", "port3=1");
    learns(w);
    steersWell(w, "steers", "(bench) steers");
    Http h = w.http("POST", "/api/settings", "port3=0");
    must("not-while-steering", h.code == 409 && w.engaged() && w.status()["steer"]["wimu"]["port"].b, "Not changed while autosteer steers", fmt("HTTP %d", h.code));
    engage(w, false);
    w.run(500);
    h = w.http("POST", "/api/settings", "defaults=1");
    must("defaults", h.code == 200 && !w.status()["steer"]["wimu"]["port"].b && w.status()["steer"]["imuWas"].num() == 0, "Restore defaults: the port is the radio's again, the angle the WAS's", fmt("HTTP %d", h.code));
    // the record damaged: read as the radio
    w.http("POST", "/api/settings", "port3=1");
    w.aio.powerOff();
    w.run(300);
    w.aio.dev.eeprom[302] ^= 0x03;
    w.startUp();
    must("damaged-record", !w.status()["steer"]["wimu"]["port"].b, "A damaged record in the EEPROM reads as the radio");
    reportRules(w);
}

SCENARIO(User::Careless, "wimu-port-on-an-implement", "The port chosen for the wheel's TM171, then the module becomes an implement's GPS with a correction radio", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    w.http("POST", "/api/settings", PORT_TM171);
    w.http("POST", "/api/settings", "role=1");
    w.aio.powerOff();
    w.run(500);
    w.aio.powerOn();
    w.run(5000);
    const auto sent = radioOn(w);
    const uint32_t rx0 = w.rx.bytesFromModule;
    w.run(6500);
    must("radio-kept", *sent > 0 && w.rx.bytesFromModule - rx0 >= *sent && !w.status()["net"]["radioOff"].b, "An implement's port is always the radio's: its corrections reach the receiver",
         fmt("%u of %u bytes", w.rx.bytesFromModule - rx0, *sent));
    must("never-steers", w.engagedMs == 0, "It never steers");
}
