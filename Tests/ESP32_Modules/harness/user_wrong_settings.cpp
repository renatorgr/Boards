/* user_wrong_settings.cpp - user 3: sets things up, but some values are wrong (a typo, a box ticked by mistake).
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
using chk::tell;
using chk::User;

static std::map<std::string, std::string> sprayArgs(const std::string& rate = "240", const std::string& nzFl = "1.6")
{
    return { { "pw", "agopengps" }, { "rate", rate }, { "nzSp", "0.5" }, { "nzFl", nzFl }, { "nzBar", "3" },
             { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } };
}

SCENARIO(User::WrongSettings, "relay-active-high-ticked", "ticks 'relay active high' in AgOpenWeb's machine settings by mistake", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    if (m.bi.sprayer) w.addRig(m);
    w.aow.toolSections = 8;
    const uint64_t from = w.now();
    w.aow.startup(true, { 1, 2, 3, 4, 5, 6, 7, 8 });         // invert = 1
    w.aow.sections = 0;                                     // headland: every section off
    w.run(12000);
    note("relays with every section off", hex(m.relays()));
    tell("inverted-in-log", contains(pageLog(m), "INVERTED"), "the module's log says the outputs are inverted ('relay active high' ticked)");
    const std::string screen = screenMessages(w, from);
    if (m.bi.sprayer)
        tell("inverted-flow-alarm", contains(screen, "flow with the sections off"),
             "the flow meter sees the boom spraying with every section off and AgOpenWeb's screen says so", screen.empty() ? "(nothing on the screen)" : screen);
    // a board whose relays close one way only (all but the dev module, where some relay modules close on HIGH)
    if (board != Board::SprayerDevkit)
        must("inverted-said", contains(screen, "outputs inverted"),
             "AgOpenWeb's screen says the outputs are inverted (every section is on with none asked)", screen.empty() ? "(nothing on the screen)" : screen);
    else
        must("devkit-not-nagged", !contains(screen, "outputs inverted"), "on the dev module 'relay active high' may be right: no warning", screen);
    statusAlwaysJson(m);
}

SCENARIO(User::WrongSettings, "page-typos", "types impossible values on the module's page", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    auto refused = [&](const std::string& uri, std::map<std::string, std::string> a, const std::string& what) {
        Http r = m.http(HTTP_POST, uri, a);
        std::string key = "refuses-";
        for (char c : what) key += isalnum((unsigned char)c) ? (char)tolower((unsigned char)c) : '-';
        must(key, r.code == 400 || r.code == 403, "the page refuses " + what, fmt("answer %d %s", r.code, r.body.c_str()));
    };
    // the network settings
    std::map<std::string, std::string> net = { { "pw", "agopengps" }, { "apSsid", "Module" }, { "apPass", "" }, { "staOn", "1" },
                                               { "staSsid", "Tractor" }, { "staPass", "tractor123" }, { "host", m.bi.sprayer ? "sprayer" : "seeder" },
                                               { "subnet", "192.168.5" }, { "ipLast", "123" } };
    auto with = [](std::map<std::string, std::string> a, const std::string& k, const std::string& v) { a[k] = v; return a; };
    refused("/api/wifi", with(net, "pw", "wrong"), "a wrong password");
    refused("/api/wifi", with(net, "apPass", "short7!"), "an own-network password of 7 characters");
    refused("/api/wifi", with(net, "subnet", "192.168.5.1"), "a subnet with four numbers");
    refused("/api/wifi", with(net, "subnet", "300.1.1"), "a subnet number over 255");
    refused("/api/wifi", with(net, "subnet", "192.168"), "a subnet with two numbers");
    refused("/api/wifi", with(net, "ipLast", "1"), "module IP .1 (the router)");
    refused("/api/wifi", with(net, "ipLast", "255"), "module IP .255 (broadcast)");
    refused("/api/wifi", with(net, "staSsid", ""), "an empty tractor network name");
    refused("/api/wifi", with(net, "staSsid", std::string(33, 'x')), "a tractor network name of 33 characters");
    refused("/api/wifi", with(net, "staSsid", "Trac\ttor"), "a tractor network name with a tab in it");
    refused("/api/wifi", with(net, "subnet", "0.168.5"), "a subnet that starts with 0");
    refused("/api/wifi", with(net, "subnet", "127.0.0"), "subnet 127.0.0 (the device itself)");
    refused("/api/wifi", with(net, "subnet", "224.0.1"), "a subnet from 224 up (not for devices)");
    refused("/api/wifi", with(net, "ipLast", "126"), "module IP .126 (the AiO steer module)");
    refused("/api/wifi", with(net, "ipLast", "130"), "module IP .130 (an AiO board on an implement)");
    refused("/api/wifi", with(net, "apSsid", std::string(33, 'x')), "an own-network name of 33 characters");

    Http r = m.http(HTTP_POST, "/api/wifi", with(net, "host", "my sprayer"));
    must("host-name-checked", r.code == 400, "the page refuses a host name with a space (http://my sprayer.local/ cannot work)",
         fmt("answer %d", r.code));
    if (r.code == 200) w.run(3000);

    if (m.bi.sprayer)
    {
        refused("/api/spray", with(sprayArgs(), "rate", "-5"), "a negative target");
        refused("/api/spray", with(sprayArgs(), "rate", "abc"), "a target that is not a number");
        refused("/api/spray", with(sprayArgs(), "rate", "99999"), "a target of 99999 L/ha");
        refused("/api/spray", with(sprayArgs(), "rate", ""), "an empty target");
        refused("/api/spray", with(sprayArgs(), "rate", "."), "a target of '.' alone");
        refused("/api/spray", with(sprayArgs(), "nzBar", "0"), "a chart pressure of 0 bar");
        refused("/api/spray", with(with(sprayArgs(), "pLow", "5"), "pHigh", "3"), "a minimum pressure above the maximum");
        refused("/api/spray", with(sprayArgs(), "fTol", "0"), "a flow tolerance of 0 %");
        refused("/api/spray", with(sprayArgs(), "nzSp", "6"), "nozzles 6 m apart");
        std::map<std::string, std::string> cal = { { "pw", "agopengps" }, { "ppl", "450" }, { "pmax", "10" }, { "pdiv", "0.5" }, { "sensors", "3" } };
        refused("/api/calib", with(cal, "ppl", "0"), "0 pulses per litre");
        refused("/api/calib", with(cal, "ppl", "nan"), "pulses per litre 'nan'");
        refused("/api/calib", with(cal, "pdiv", "2"), "a divider of 2");
        refused("/api/calib", with(cal, "sensors", "4"), "sensors 4");
        refused("/api/calib", with(cal, "sensors", "abc"), "sensors 'abc' (not a number)");
    }
    else
    {
        std::map<std::string, std::string> rel = { { "pw", "agopengps" }, { "first", "1" }, { "secs", "19" } };
        refused("/api/relays", with(rel, "first", "65"), "first section 65");
        refused("/api/relays", with(rel, "secs", "-1"), "-1 sections");
        refused("/api/relays", with(rel, "first", "1.5"), "first section 1.5");
    }
    statusAlwaysJson(m);
}

SCENARIO(User::WrongSettings, "flash-garbage", "a module whose saved settings are garbage (flash from an odd old build)", allBoards())
{
    World w;
    Module& m = w.add(board);
    if (!m.bi.sprayer) m.dev.cableIn = true;
    // what a broken flash could hold: values out of every range, wrong lengths
    const std::string ns = m.bi.sprayer ? "sprayer" : "seeder";
    auto put = [&](const char* k, char type, std::vector<uint8_t> b) { m.dev.prefs[ns][k] = fake::PrefValue { type, b }; };
    auto putF = [&](const char* k, float f) { std::vector<uint8_t> b(4); memcpy(b.data(), &f, 4); put(k, 'b', b); };
    put("apPass", 's', { 'a', 'b', 'c' });
    put("ipLast", 'u', { 0 });
    put("invert", 'u', { 7 });
    put("pins", 'b', std::vector<uint8_t>(24, 99));
    put("subnet", 'b', { 10, 0 });
    put("first", 'u', { 200 });
    put("secs", 'u', { 250 });
    putF("rate", NAN);
    putF("ppl", -1);
    putF("pdiv", INFINITY);
    putF("nzSp", 1e30f);
    put("fTol", 'u', { 0 });
    put("sensors", 'u', { 0xFF });
    put("secN", 'u', { 200 });
    put("rcOn", 'u', { 9 });
    put("rcUp", 'u', { 200 });
    put("rcDown", 'u', { 200 });
    put("rcBand", 'u', { 0 });
    put("rcGain", 'u', { 99 });
    putF("rcTravel", NAN);
    m.powerOn();
    w.aow.toolSections = 8;
    w.run(1000);
    Json s = m.status();
    must("boots", m.on() && s.has("fw"), "the module starts and its page answers");
    must("own-network-up", m.dev.apOn && m.dev.apPass == "agopengps", "its own network is up with the default password (a 3-letter one is not allowed)",
         fmt("ap %s, password '%s'", m.dev.apOn ? "on" : "off", m.dev.apPass.c_str()));
    must("ip-sane", s["wifi"]["ipLast"].num() == 123, "the module IP goes back to .123", fmt("ipLast %g", s["wifi"]["ipLast"].num()));
    if (m.bi.sprayer)
    {
        Json st = m.http(HTTP_GET, "/api/settings").json;
        must("rate-control-sane", st["rcOn"].num() == 0 && st["rcUp"].num() == 0 && st["rcDown"].num() == 0 && st["rcBand"].num() == 3
                                  && st["rcGain"].num() == 5 && st["rcTravel"].num() == 7 && s["rc"]["state"].num() == 0,
             "the rate control goes back to off with no valve", fmt("on %g, relays %g and %g, band %g, response %g, travel %g, state %g", st["rcOn"].num(),
             st["rcUp"].num(), st["rcDown"].num(), st["rcBand"].num(), st["rcGain"].num(), st["rcTravel"].num(), s["rc"]["state"].num()));
        must("calib-sane", st["ppl"].num() == 450 && st["pdiv"].num() == 0.5 && st["nzSp"].num() <= 5 && st["rate"].num() == 0,
             "the calibration and spraying values go back to the defaults", fmt("ppl %g pdiv %g nzSp %g rate %g", st["ppl"].num(), st["pdiv"].num(),
             st["nzSp"].num(), st["rate"].num()));
    }
    else
        must("first-sane", s["out"]["first"].num() <= 64 && s["out"]["secs"].num() <= 64, "first section and sections back in 0-64",
             fmt("first %g secs %g", s["out"]["first"].num(), s["out"]["secs"].num()));
    // 'invert' holds 7: read as "inverted", so every relay closes with nothing asked (only 0 or 1 is ever saved)
    must("invert-read-as-bit", s["aog"]["invert"].num() <= 1 && m.relays() == 0,
         "the inverted-outputs setting is read back as 0 or 1 (no relay closes with nothing asked)",
         fmt("invert %g, relays on %s", s["aog"]["invert"].num(), hex(m.relays()).c_str()));
    statusAlwaysJson(m);
}

SCENARIO(User::WrongSettings, "long-lift-times", "sets the hydraulic lift's lower time to 60 s in AgOpenWeb", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    if (!m.bi.sprayer) m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "0" }, { "secs", "0" } });   // the program's pin config
    // relay 8 = hydraulic lower (pin function 17), relay 7 = raise (18)
    w.aow.sendPinConfig({ 1, 2, 3, 4, 5, 6, 18, 17 });
    auto lowerFor = [&](uint8_t seconds) {
        w.aow.sendMachineConfig(seconds, seconds, 1, false);
        w.aow.hydLift = 2;                                  // raised first
        w.run(1000);
        w.aow.hydLift = 1;                                  // then lower
        int onMs = 0;
        for (int t = 0; t < (seconds + 10) * 1000; t++) { w.run(1); if ((m.relays() >> 7) & 1) onMs++; }
        w.aow.hydLift = 0;
        w.run(500);
        return onMs;
    };
    const int four = lowerFor(4);
    must("lower-4s", abs(four - 4000) <= 250, "with lower time 4 s, the lower relay is on for 4 s", fmt("on %d ms", four));
    const int sixty = lowerFor(60);
    must("lower-60s", abs(sixty - 60000) <= 250, "with lower time 60 s, the lower relay is on for 60 s", fmt("on %d ms", sixty));
}

SCENARIO(User::Careful, "lift-with-slow-page", "lowers the implement for 2 s while the module's page holds its loop for a moment, twice; then the tablet goes silent with a tramline and the geo stop on", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    if (!m.bi.sprayer) m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "0" }, { "secs", "0" } });
    w.aow.sendPinConfig({ 1, 2, 3, 4, 19, 21, 18, 17 });    // relays 5 tramline right, 6 geo stop, 7 raise, 8 lower
    w.aow.sendMachineConfig(2, 2, 1, false);
    w.run(1000);
    w.aow.hydLift = 1;
    int onMs = 0;
    for (int t = 0; t < 6000; t++)
    {
        m.loopStuck = (t >= 300 && t < 1000) || (t >= 1100 && t < 1700);    // 1.3 s in all, under the relays' own cut-off
        w.run(1);
        if ((m.relays() >> 7) & 1) onMs++;
    }
    must("lower-2s-held", abs(onMs - 2000) <= 250, "with the loop held for 1.3 s of it, the lower relay is on for 2 s all the same", fmt("on %d ms", onMs));

    // and held over its end: the chip's timer ends it
    w.aow.hydLift = 2;
    w.run(3000);
    w.aow.hydLift = 1;
    onMs = 0;
    for (int t = 0; t < 5000; t++)
    {
        m.loopStuck = t >= 1500 && t < 3400;                // 1.9 s, under the relays' own cut-off
        w.run(1);
        if ((m.relays() >> 7) & 1) onMs++;
    }
    must("lower-ends-held", abs(onMs - 2000) <= 450, "with the loop held over its end, the lower relay still opens after 2 s", fmt("on %d ms", onMs));

    // the timer ends it in the moment the loop is back and writes the relays, with what it read before
    w.aow.hydLift = 2;
    w.run(3000);
    w.aow.hydLift = 1;
    w.run(1500);
    m.loopStuck = m.dev.lockBusy = true;                    // (the timer finds the lock taken meanwhile)
    w.run(1020);                                            // (not at the timer's own 50 ms)
    const bool still = (m.relays() >> 7) & 1;
    m.loopStuck = m.dev.lockBusy = false;
    m.dev.timersAtLock = true;
    bool off = false, back = false;                         // looked at with each write (not the KC868's, on its I2C bus)
    const auto was = m.dev.onWrite;
    m.dev.onWrite = [&](uint8_t pin, uint8_t level) {
        if (was) was(pin, level);
        if (!((m.relays() >> 7) & 1)) off = true;
        else if (off) back = true;
    };
    w.run(2);
    m.dev.onWrite = was;
    must("ended-between", still && !m.dev.timersAtLock && !back && !((m.relays() >> 7) & 1), "ended by the timer as the loop writes the relays: the loop does not put it back on",
         fmt("on before %d, back on %d, relays %s", still, back, hex(m.relays()).c_str()));

    // silent, then only the sections' message (PGN 229) gets through: what the last whole one asked is old
    w.aow.hydLift = 0;
    w.aow.toolSections = 24;
    w.aow.sections = 0;
    w.aow.tram = 1;
    w.aow.geo = 1;
    w.run(1500);
    const uint32_t before = m.relays();
    w.aow.on = false;
    w.run(4000);
    const uint32_t silent = m.relays();
    w.aow.on = true;
    w.aow.send239 = false;
    w.run(3000);
    const uint32_t after = m.relays();
    must("old-commands-gone", (before & 0x30) == 0x30 && silent == 0 && after == 0, "the tramline and the geo stop stay off until the program asks for them again",
         fmt("relays %s, silent %s, the sections' message alone %s", hex(before).c_str(), hex(silent).c_str(), hex(after).c_str()));
    w.aow.send239 = true;
    w.run(1000);
    must("asked-again", (m.relays() & 0x30) == 0x30, "and come on with its next whole message", hex(m.relays()));
    w.aow.send239 = false;                                  // from one moment to the next, with no silence between
    w.run(1500);
    const uint32_t still2 = m.relays();
    w.run(1500);
    must("old-commands-gone-no-silence", (still2 & 0x30) == 0x30 && (m.relays() & 0x30) == 0, "the sections' message alone does not keep them on: off 2 s after the last whole one",
         fmt("relays %s after 1.5 s, %s after 3 s", hex(still2).c_str(), hex(m.relays()).c_str()));
    statusAlwaysJson(m);
}

SCENARIO(User::WrongSettings, "sprayer-valve-relays-inverted", "has the regulating valve on relays 7 and 8 and the outputs inverted in AgOpenWeb, and switches the module off and on",
         { Board::SprayerX8 })
{
    World w;
    Module& m = readyModule(w, board);
    Http r = m.http(HTTP_POST, "/api/rc", { { "pw", "agopengps" }, { "on", "0" }, { "up", "7" }, { "down", "8" }, { "by", "0" }, { "band", "5" }, { "gain", "3" }, { "travel", "10" } });
    must("valve-saved", r.code == 200, "the valve's relays are saved", fmt("answer %d %s", r.code, r.body.substr(0, 120).c_str()));
    w.aow.sendMachineConfig(2, 2, 0, true);                 // "relay active high" ticked
    w.run(1000);
    m.powerOff();
    w.run(1000);
    const std::vector<uint8_t>& pins = Module::relayPins(board);
    int on = 0;                                             // this board's relays close on HIGH (its start runs in one go here)
    const auto was = m.dev.onWrite;
    m.dev.onWrite = [&](uint8_t pin, uint8_t level) { if (level == HIGH && (pin == pins[6] || pin == pins[7])) on++; if (was) was(pin, level); };
    m.powerOn();
    w.run(5000);
    m.dev.onWrite = was;
    must("valve-still", on == 0, "the valve's two relays stay off as the module starts", fmt("switched on %d times", on));
}

SCENARIO(User::WrongSettings, "settings-not-kept", "saves settings with the module's memory taking no writes, and nearly full (numbers fit, names and lists do not): on the page and from the program", allBoards())
{
    for (const bool nearly : { false, true })
    {
        World w;
        Module& m = readyModule(w, board);
        w.aow.startup(false, { 1, 2, 3, 4, 5 });
        w.run(1000);
        const char* how = nearly ? "nearly full" : "no writes";
        const Json was = m.http(HTTP_GET, "/api/settings").json;
        auto refuse = [&](bool on) { if (nearly) m.dev.flashNoRoom = on; else m.dev.flashWritesLeft = on ? 0 : -1; };
        const uint32_t boots = m.boots;

        refuse(true);
        const Http wifi = m.http(HTTP_POST, "/api/wifi", { { "pw", "agopengps" }, { "apSsid", "other-ap" }, { "apPass", "" }, { "staOn", "1" },
                                     { "staSsid", "other-network" }, { "staPass", "other-password" }, { "host", "othername" }, { "subnet", "192.168.5" }, { "ipLast", "140" } });
        // the program moves the modules to another network (PGN 201), and sends other output functions (PGN 236)
        w.aow.send(pgn(201, { 201, 201, 192, 168, 7 }));
        w.run(1500);
        const Json st = m.http(HTTP_GET, "/api/settings").json;
        refuse(false);
        must(fmt("wifi-told-%d", nearly), wifi.code == 500 && contains(pageLog(m), "NOT saved"), fmt("the network settings with the memory %s: the page and the events say they are not kept", how),
             fmt("answer %d %s", wifi.code, wifi.body.c_str()));
        must(fmt("no-restart-%d", nearly), m.boots == boots && m.on(), "no restart for what was not kept", fmt("%u starts", m.boots - boots));
        must(fmt("in-use-%d", nearly), st["staSsid"].str() == was["staSsid"].str() && st["ipLast"].num() == was["ipLast"].num() && st["subnet"].str() == was["subnet"].str(), "the settings of before are in use",
             fmt("network '%s', IP .%g", st["staSsid"].str().c_str(), st["ipLast"].num()));
        m.powerOff();
        w.run(300);
        m.powerOn();
        w.run(1500);
        const Json now = m.http(HTTP_GET, "/api/settings").json;
        must(fmt("whole-%d", nearly), now["staSsid"].str() == was["staSsid"].str() && now["host"].str() == was["host"].str() && now["ipLast"].num() == was["ipLast"].num() && now["staOn"].b == was["staOn"].b && now["apSsid"].str() == was["apSsid"].str(),
             "the next start has all of the settings of before, none of the new ones", fmt("network '%s', name %s, IP .%g", now["staSsid"].str().c_str(), now["host"].str().c_str(), now["ipLast"].num()));
    }
}

// From a network with a password to an open one: the password becomes an empty text, for which flash answers 0, kept or not
SCENARIO(User::WrongSettings, "open-network-not-kept", "changes the tractor network to an open one, and the module's memory does not take the empty password", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    joinTractorWifi(w, m, "tractor123", "192.168.5", 123);
    const uint32_t boots = m.boots;
    const std::map<std::string, std::string> open = { { "pw", "agopengps" }, { "apSsid", m.dev.apSsid }, { "apPass", "" }, { "staOn", "1" }, { "staSsid", "open-network" },
                                                      { "staPass", "" }, { "host", "module" }, { "subnet", "192.168.5" }, { "ipLast", "123" } };
    m.dev.flashRefusesKey = "staPass";
    const Http r = m.http(HTTP_POST, "/api/wifi", open);
    w.run(3000);
    m.dev.flashRefusesKey.clear();
    must("told", r.code == 500 && m.boots == boots, "the page says it was not kept, and the module goes on with the network of before", fmt("answer %d, %u restarts", r.code, m.boots - boots));
    must("taken", m.http(HTTP_POST, "/api/wifi", open).code == 200, "saved again with the memory taking it: kept");
}

SCENARIO(User::WrongSettings, "sprayer-limits-cut-short", "saves other pressure limits (8 and 10 bar for 1 and 6), and the power is cut at each point of the save in turn; then the litres to 0 with the memory refusing",
         { Board::SprayerX8 })
{
    World w;
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.toolSections = 8;
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    auto save = [&](const char* low, const char* high) {
        return m.http(HTTP_POST, "/api/spray", { { "pw", "agopengps" }, { "rate", "200" }, { "nzSp", "0.5" }, { "nzFl", "1.2" }, { "nzBar", "3" }, { "pLow", low }, { "pHigh", high }, { "fTol", "15" } }).code;
    };
    int cut = 0, old = 0, fresh = 0;
    std::string bad;
    for (int k = 0; k < 45; k++)
    {
        save("1", "6");
        w.run(50);
        m.dev.flashWritesLeft = k;                          // the power gone after this many of its writes
        save("8", "10");
        m.powerOff();
        m.dev.flashWritesLeft = -1;
        w.run(200);
        m.powerOn();
        w.run(1500);
        const Json s = m.http(HTTP_GET, "/api/settings").json;
        const double low = s["pLow"].num(), high = s["pHigh"].num();
        cut++;
        if (low == 1 && high == 6) old++;
        else if (low == 8 && high == 10) fresh++;
        else if (low >= high) bad += fmt(" after %d writes: %g and %g bar;", k, low, high);
    }
    must("always-a-pair", bad.empty() && old > 0 && fresh > 0, "the limits are always a pair after the start", fmt("%d cuts, %d the old pair, %d the new one;%s", cut, old, fresh, bad.c_str()));

    w.aow.sections = first(8);
    w.run(15000);
    w.aow.sections = 0;
    w.run(4000);
    m.http(HTTP_POST, "/api/restart", { { "pw", "agopengps" } });    // its litres kept
    w.run(4000);
    const double litres = m.status()["spr"]["total"].num();
    m.dev.flashWritesLeft = 0;
    const int refused = m.http(HTTP_POST, "/api/total", { { "pw", "agopengps" } }).code;
    m.dev.flashWritesLeft = -1;
    w.run(12000);                                           // tried again with the next save
    m.powerOff();
    w.run(200);
    m.powerOn();
    w.run(1500);
    const double after = m.status()["spr"]["total"].num();
    must("total-refused", litres > 1 && refused == 500 && after < 0.5, "the litres to 0 with the memory refusing: said, and kept as soon as it takes it",
         fmt("%.1f L before, answer %d, %.1f L after a power cut", litres, refused, after));

    // the next save half written (the litres in, the pulses not), then the litres to 0
    const uint32_t wrote = m.dev.flashWrites;
    m.dev.flashWritesLeft = 1;
    w.aow.sections = first(8);
    for (int i = 0; i < 200 && m.dev.flashWritesLeft; i++) w.run(500);
    w.aow.sections = 0;
    w.run(2000);
    uint32_t cl = 0;
    const std::vector<uint8_t>& kept = m.dev.prefs["total"]["cl"].bytes;
    if (kept.size() == sizeof(cl)) memcpy(&cl, kept.data(), sizeof(cl));
    const float half = cl / 100.0f;
    m.dev.flashWritesLeft = -1;
    const int reset = m.http(HTTP_POST, "/api/total", { { "pw", "agopengps" } }).code;
    m.powerOff();
    w.run(200);
    m.powerOn();
    w.run(1500);
    const double zero = m.status()["spr"]["total"].num();
    must("total-half-written", m.dev.flashWrites > wrote && half > 1 && reset == 200 && zero < 0.5, "the litres to 0 after a save that was only half taken: kept through a power cut",
         fmt("%.1f L half written, answer %d, %.1f L after the power cut", half, reset, zero));
}

SCENARIO(User::WrongSettings, "wrong-wifi-password", "types the tractor Wi-Fi's password (or name) wrong on the page", sprayerBoards())
{
    World w;
    Module& m = w.add(board);
    m.powerOn();
    w.run(500);
    joinTractorWifi(w, m, "tractor12");                     // one character short
    w.aow.startup();
    w.aow.sections = first(8);
    w.run(10000);
    must("stays-off", m.relays() == 0, "no relay closes (nothing reaches the module)", hex(m.relays()));
    Json s = m.status();
    // the page's header (status "why") and the event log, each looked at on its own
    must("says-wrong-password", contains(s["wifi"]["why"].str(), "the password looks wrong") && contains(pageLog(m), "not joined: the password looks wrong"),
         "the page and the log both say the password looks wrong", "why '" + s["wifi"]["why"].str() + "'; log: " + pageLog(m));
    // the name wrong this time
    m.http(HTTP_POST, "/api/wifi", { { "pw", "agopengps" }, { "apSsid", m.dev.apSsid }, { "apPass", "" }, { "staOn", "1" },
                                     { "staSsid", "Tractr" }, { "staPass", "tractor123" }, { "host", "sprayer" }, { "subnet", "192.168.5" },
                                     { "ipLast", "123" } });
    w.run(10000);
    s = m.status();
    must("says-not-found", contains(s["wifi"]["why"].str(), "no network of that name") && contains(pageLog(m), "not joined: no network of that name"),
         "the page and the log both say no network of that name is in range", "why '" + s["wifi"]["why"].str() + "'; log: " + pageLog(m));
}

// The name is right and the password box is left empty (or filled for a network that has none): ESP-IDF 5 then says
// "found, with another kind of security", which the module read as "no network of that name in range".
SCENARIO(User::WrongSettings, "wifi-password-left-out", "leaves the tractor Wi-Fi's password empty; then types one for a network that has none", sprayerBoards())
{
    World w;
    Module& m = w.add(board);
    m.powerOn();
    w.run(500);
    joinTractorWifi(w, m, "");                              // the name picked from the list, no password typed
    w.run(10000);
    Json s = m.status();
    must("says-password-needed", contains(s["wifi"]["why"].str(), "asks for a password") && contains(pageLog(m), "not joined: that network asks for a password"),
         "the page and the log both say the network asks for a password (not that no such network is in range)",
         "why '" + s["wifi"]["why"].str() + "'; log: " + pageLog(m));
    must("not-not-found", !contains(s["wifi"]["why"].str() + pageLog(m), "no network of that name"), "nothing says the network is not in range",
         "why '" + s["wifi"]["why"].str() + "'; log: " + pageLog(m));
    // the password typed: joined
    joinTractorWifi(w, m, "tractor123");
    w.run(3000);
    s = m.status();
    must("joins-with-password", m.dev.staUp() && s["wifi"]["why"].str().empty(), "with the password typed it joins, and the reason goes",
         "why '" + s["wifi"]["why"].str() + "'");
    // the router set to no password, the module still with the old one
    fake::net.pass = "";
    w.run(15000);
    s = m.status();
    must("says-no-password-taken", contains(s["wifi"]["why"].str(), "takes no password") && contains(pageLog(m), "takes no password"),
         "the router changed to no password: the page and the log both say the network takes no password, or another kind",
         "why '" + s["wifi"]["why"].str() + "'; log: " + pageLog(m));
}

// A Wi-Fi name with accents, as many routers and phones have: picked from the list of networks heard, it was refused
// ("1 to 32 characters") because only plain ASCII was let through.
SCENARIO(User::WrongSettings, "wifi-name-with-accents", "the tractor's Wi-Fi is called 'Trator São João' (accents)", sprayerBoards())
{
    World w;
    fake::net.ssid = "Trator S\xC3\xA3o Jo\xC3\xA3o";
    Module& m = w.add(board);
    m.powerOn();
    w.run(500);
    joinTractorWifi(w, m);
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    w.run(1000);
    must("joined", m.dev.staUp() && m.dev.staSsid == fake::net.ssid, "the name is taken as it is and the module joins the network",
         "trying '" + m.dev.staSsid + "'; log: " + pageLog(m));
    std::string bad;
    const int n = driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 3000, &bad);
    must("works", n == 0, "and the relays follow the sections", bad);
    statusAlwaysJson(m);
}

// The program's subnet message (PGN 201) with a subnet no device can be on, and one that comes while the module is
// about to restart with what the page just saved: saved, the module started at an address nothing reaches.
SCENARIO(User::WrongSettings, "subnet-from-program-no-network", "the program sends subnets no device can be on (127.0.0, 0.168.5, 224.0.1), then a subnet in the half second after the page saved the network settings", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.startup();
    w.run(500);
    const uint32_t boots = m.boots;
    w.aow.sendSubnet(127, 0, 0);
    w.run(1500);
    w.aow.sendSubnet(0, 168, 5);
    w.run(1500);
    w.aow.sendSubnet(224, 0, 1);
    w.run(1500);
    Json s = m.status();
    const std::string log = pageLog(m);
    must("not-taken", m.boots == boots && s["wifi"]["subnet"].str() == "192.168.5", "the module keeps its subnet and does not restart",
         fmt("%u restarts, subnet %s", m.boots - boots, s["wifi"]["subnet"].str().c_str()));
    must("not-taken-said", contains(log, "subnet from the program not taken: 127.0.0") && contains(log, "not taken: 0.168.5") && contains(log, "not taken: 224.0.1"),
         "its log says each one was not taken", log);
    std::string bad;
    int n = driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 3000, &bad);
    must("still-works", n == 0, "and it goes on working where it is", bad);

    // the page saves the network settings (module IP .124): the restart is half a second away when the program's subnet comes
    const Http r = m.http(HTTP_POST, "/api/wifi", { { "pw", "agopengps" }, { "apSsid", m.dev.apSsid }, { "apPass", "" }, { "staOn", m.bi.sprayer ? "1" : "0" },
                                                    { "staSsid", m.bi.sprayer ? fake::net.ssid : "" }, { "staPass", m.bi.sprayer ? fake::net.pass : "" },
                                                    { "host", m.bi.sprayer ? "sprayer" : "seeder" }, { "subnet", "192.168.5" }, { "ipLast", "124" } });
    w.run(100);
    w.aow.sendSubnet(192, 168, 1);
    w.run(4000);
    s = m.status();
    must("page-save-kept", r.code == 200 && m.boots == boots + 1 && s["wifi"]["subnet"].str() == "192.168.5" && s["wifi"]["ipLast"].num() == 124,
         "the module restarts once, with what the page saved (the program's subnet came while it was restarting: not taken)",
         fmt("answer %d, %u restarts, now %s.%g", r.code, m.boots - boots, s["wifi"]["subnet"].str().c_str(), s["wifi"]["ipLast"].num()));
    n = driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 3000, &bad);
    must("works-at-124", n == 0, "and it works at its new address", bad);
    // sent again once it is up, the program's subnet is taken as always
    w.aow.sendSubnet(192, 168, 1);
    w.run(4000);
    s = m.status();
    must("taken-when-up", s["wifi"]["subnet"].str() == "192.168.1" && s["wifi"]["ipLast"].num() == 124, "sent again once the module is up, the subnet is taken",
         fmt("now %s.%g", s["wifi"]["subnet"].str().c_str(), s["wifi"]["ipLast"].num()));
}

SCENARIO(User::WrongSettings, "wrong-subnet-from-program", "changes the subnet in AgOpenWeb to 192.168.1 while the router stays on 192.168.5", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.startup();
    w.aow.sendSubnet(192, 168, 1);
    w.run(4000);
    Json s = m.status();
    must("took-subnet", s["wifi"]["subnet"].str() == "192.168.1", "the module takes the program's subnet and restarts", s["wifi"]["subnet"].str());
    w.aow.sections = first(8);
    w.run(3000);
    must("off-when-unreachable", m.relays() == 0, "on the wrong subnet nothing reaches it: every relay stays open", hex(m.relays()));
    // AgOpenWeb looks for modules (PGN 202 to everyone): the module must answer with where it is
    const uint64_t from = w.now();
    w.aow.sendScan();
    w.run(500);
    auto r = w.aow.heardPgn(203, from);
    must("answers-scan", !r.empty() && r[0].data.size() >= 9 && r[0].data[5] == 192 && r[0].data[6] == 168 && r[0].data[7] == 1,
         "it still answers AgOpenWeb's scan, saying it is at 192.168.1.x", fmt("%zu answers", r.size()));
    // and the program can put it right
    w.aow.sendSubnet(192, 168, 5);
    w.run(4000);
    std::string bad;
    const int n = driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 3000, &bad);
    must("back-on-subnet", n == 0, "PGN 201 with 192.168.5 brings it back and it works again", bad);
}

SCENARIO(User::WrongSettings, "nozzle-flow-typo", "types the nozzle flow 0.5 L/min instead of 1.6 (as on 20 Nov)", sprayerBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    m.http(HTTP_POST, "/api/spray", sprayArgs("240", "0.5"));
    const uint64_t from = w.now();
    driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 20000);
    Json s = m.status();
    note("module says", fmt("%.1f L/ha, needs %.1f bar, slow down to %.1f km/h, expected %.1f L/min (real %.1f)", s["rate"]["lha"].num(),
                            s["rate"]["needBar"].num(), s["rate"]["hintKmh"].num(), s["rate"]["expected"].num(), s["spr"]["lpm"].num()));
    const std::string screen = screenMessages(w, from);
    tell("typo-gives-flow-alarm", contains(screen, "flow too high"),
         "the flow meter shows more flow than the settings expect and AgOpenWeb's screen says 'flow too high'", screen.empty() ? "(nothing)" : screen);
    must("rate-still-real", fabs(s["rate"]["lha"].num() - 240) < 12, "the L/ha stays the real one (it comes from the flow meter)",
         fmt("%.1f L/ha", s["rate"]["lha"].num()));
}

SCENARIO(User::WrongSettings, "flow-meter-calibration-typo", "types 45 pulses per litre instead of 450", sprayerBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    m.http(HTTP_POST, "/api/spray", sprayArgs());
    m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "ppl", "45" }, { "pmax", "10" }, { "pdiv", "0.5" }, { "sensors", "3" } });
    const uint64_t from = w.now();
    driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 20000);
    Json s = m.status();
    note("module says", fmt("%.1f L/min, %.0f L/ha", s["spr"]["lpm"].num(), s["rate"]["lha"].num()));
    const std::string screen = screenMessages(w, from);
    tell("calibration-typo-alarm", contains(screen, "flow too high"), "AgOpenWeb's screen says 'flow too high'", screen.empty() ? "(nothing)" : screen);
}

SCENARIO(User::WrongSettings, "first-section-past-drill", "sets 'relay 1 = section 30' on a 19-section seed drill", seederBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.toolSections = 19;
    w.aow.startup();
    Http r = m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "30" }, { "secs", "19" } });
    w.aow.sections = first(19);
    w.run(3000);
    note("relays with all 19 sections asked", hex(m.relays()));
    const std::string log = pageLog(m);
    must("first-past-drill-refused", r.code == 400, "the page refuses relay 1 past the drill's last section", fmt("answer %d; log: %s", r.code, log.c_str()));
}

SCENARIO(User::WrongSettings, "xiao-wifi-subnet-forgotten", "joins the WiFi of the AiO board's XIAO (192.168.5.x) with the subnet 192.168.4 the first version of the bridge asked for", allBoards())
{
    World w;
    Module& m = onXiaoWifi(w, board, "192.168.4");
    const int nSec = m.bi.sprayer ? 8 : 19;
    w.aow.sections = first(nSec);
    w.run(10000);
    must("stays-off", m.relays() == 0, "no relay closes (nothing reaches a module whose address is of another network)", hex(m.relays()));
    Json s = m.status();
    const std::string said = pageLog(m) + s["wifi"]["why"].str() + screenMessages(w, 0);
    chk::tell("told", contains(said, "subnet"), "the module says that its subnet is not this network's",
              "it shows 'joined' as 192.168.4.123 and 'program silent', as if only the program were missing (the page's note says to keep the subnet on the XIAO's network)");
    // the subnet put right
    joinTractorWifi(w, m, fake::net.pass, "192.168.5");
    w.run(2000);
    std::string bad;
    const int n = driveAndCompare(w, m, first(nSec), inARow(m.bi.relays, 1, nSec), 3000, &bad);
    must("works-once-right", n == 0 && m.dev.apIp == IPAddress(192, 168, 4, 1), "with the subnet 192.168.5 the relays follow, and the own network is at 192.168.4.1", bad);
    // ... and back to a router later
    fake::net = fake::Network();
    w.xiao = XiaoAp();
    w.aow.ip = IPAddress(192, 168, 5, 10);
    joinTractorWifi(w, m, "tractor123", "192.168.5");
    w.run(2000);
    const int n2 = driveAndCompare(w, m, first(nSec), inARow(m.bi.relays, 1, nSec), 3000, &bad);
    must("back-on-a-router", n2 == 0 && m.dev.apIp == IPAddress(192, 168, 4, 1) && m.status()["aog"]["via"].str().empty(),
         "moved to a tractor with a router (subnet 192.168.5): the relays follow, the own network is at 192.168.4.1", bad);
    statusAlwaysJson(m);
}

// Install (a chosen .bin or the one on GitHub) with a wrong password: the page asks the module first (POST /api/update-check,
// 24 Nov 2026), so a wrong password is told at once in its box instead of after the whole file has gone up. The check itself
// changes nothing: the sections asked stay on, no restart, no update begun
SCENARIO(User::WrongSettings, "install-wrong-password", "installs a firmware with a wrong password: the page asks the module first", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    w.aow.sections = 0x3;                                   // sections 1 and 2 spraying / sowing
    w.run(3000);
    const uint32_t before = m.relays();
    const uint32_t restarts = m.dev.restarts;
    Http r = m.http(HTTP_POST, "/api/update-check", { { "pw", "wrong-one" } });
    must("check-refuses-wrong", r.code == 403 && contains(r.body, "wrong password"), "a wrong password is refused at once, with 'wrong password'",
         fmt("answer %d %s", r.code, r.body.c_str()));
    r = m.http(HTTP_POST, "/api/update-check", {});
    must("check-refuses-none", r.code == 403, "no password at all is refused the same way", fmt("answer %d", r.code));
    r = m.http(HTTP_POST, "/api/update-check", { { "pw", "agopengps" } });
    must("check-takes-right", r.code == 200 && r.jsonOk && r.json["ok"].num() == 1, "the right password: the update would start",
         fmt("answer %d %s", r.code, r.body.c_str()));
    w.run(2000);
    must("check-changes-nothing", m.relays() == before && before != 0 && m.dev.restarts == restarts && !m.dev.updBegun,
         "the check changes nothing: the sections stay on, no restart, no update begun",
         fmt("relays %s -> %s, %u restarts", hex(before).c_str(), hex(m.relays()).c_str(), m.dev.restarts - restarts));
}

// 0.10.34: the regulating valve's motor wired the wrong way round, and the direction test on the page not done. The
// control lowers when the rate is too high, the pressure goes up instead, and it has to stop by itself.
SCENARIO(User::WrongSettings, "sprayer-rate-valve-swapped", "wires the regulating valve the wrong way round, skips the + and - test and switches the rate control on", sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board, 3.0f, 8.0f);
    SprayerRig& rig = *w.rig;
    rig.regSwapped = true;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);
    Http r = saveRateControl(m, true);
    must("control-saved", r.code == 200, "the page switches automatic on", fmt("answer %d %s", r.code, r.body.c_str()));
    driveAndCompare(w, m, first(6), rs, 12000);     // on target at 3 bar: nothing to correct, nothing shows yet

    // slower: the rate is 33 % too high, the control lowers, and the pressure rises
    const uint64_t from = w.now();
    float top = 0;
    w.watchers.push_back([&]() { top = std::max(top, rig.bar); });
    w.aow.kmh = 6.0f;
    w.run(12000);
    Json st = m.status();
    const std::string screen = screenMessages(w, from), log = pageLog(m);
    must("wrong-way-stopped", st["rc"]["state"].num() == 10 && top < 5.5f, "the control stops by itself before the pressure has risen far (from 3 bar, under 5.5)",
         fmt("state %g, %.2f bar at most; events: %s", st["rc"]["state"].num(), top, log.c_str()));
    tell("wrong-way-told", contains(screen, "valve moves the wrong way") && contains(log, "swap the valve's two outputs"),
         "AgOpenWeb's screen says the valve moves the wrong way, and the events say to swap its two relays", screen.empty() ? "(nothing on the screen)" : screen);
    const uint32_t moved = rig.regMovedMs;
    w.run(30000);
    w.aow.sections = 0;
    w.run(5000);
    w.aow.sections = 0x3F;
    w.run(20000);
    must("wrong-way-stays-stopped", rig.regMovedMs == moved && m.status()["rc"]["state"].num() == 10, "and it stays stopped, also after the sections close and open",
         fmt("the motor ran %u ms, state %g", rig.regMovedMs - moved, m.status()["rc"]["state"].num()));
    w.watchers.clear();

    // the power off and on: the stop is kept, the control does not start again on the same wiring
    m.powerOff();
    w.run(1000);
    m.powerOn();
    w.run(8000);
    w.aow.sections = 0x3F;
    w.run(25000);
    must("wrong-way-kept-through-restart", rig.regMovedMs == moved && m.status()["rc"]["state"].num() == 10 && m.status()["rc"]["on"].num() == 1,
         "after the power went off and on the control is still stopped for the wrong way", fmt("the motor ran %u ms, state %g", rig.regMovedMs - moved, m.status()["rc"]["state"].num()));

    // the two relay numbers swapped on the page and saved: now it works
    r = saveRateControl(m, true, 8, 7);
    rig.regUpRelay = 7;
    rig.regDownRelay = 6;
    rig.regSwapped = false;                         // the same wires: relay 8 now raises, which is what the page was told
    std::string seen;
    const double worst = worstRate(w, m, 40000, 10000, 240, &seen);
    must("swapped-on-page-works", r.code == 200 && fabs(worst - 240) <= 240 * 0.05, "with the two relay numbers swapped on the page the rate comes to the target",
         fmt("answer %d, %.0f L/ha at worst; each second: %s", r.code, worst, seen.c_str()));

    // the wrong way round again, this time at 5.6 bar, near the 6 bar maximum, with the rate too high: "lowering" takes
    // the pressure over the maximum. The flow would only tell at 7.4 bar; the pressure tells within two pulses.
    rig.regSwapped = true;
    rig.regPos = (5.6f - rig.regMinBar) / (rig.regMaxBar - rig.regMinBar);
    w.aow.kmh = 10.9f;                              // on target at 5.6 bar
    w.run(6000);
    top = 0;
    w.watchers.push_back([&]() { top = std::max(top, rig.bar); });
    w.aow.kmh = 8.0f;
    w.run(15000);
    w.watchers.clear();
    must("wrong-way-over-maximum-stopped", m.status()["rc"]["state"].num() == 10 && top <= 6.8f,
         "wired the wrong way round near the maximum pressure, the control stops within two pulses over it (6 bar: under 6.8)",
         fmt("state %g, %.2f bar at most; events: %s", m.status()["rc"]["state"].num(), top, pageLog(m).c_str()));
    must("never-both-relays", rig.regBothMs == 0, "the valve's two relays are never on together", fmt("%u ms", rig.regBothMs));

    // and with the flash refusing the stop: it holds until a restart, and the events say that it is not kept
    saveRateControl(m, true);
    rig.regUpRelay = 6;
    rig.regDownRelay = 7;
    rig.regPos = (3.0f - rig.regMinBar) / (rig.regMaxBar - rig.regMinBar);
    w.aow.kmh = 8.0f;
    w.run(3000);
    m.dev.flashWritesLeft = 0;
    w.aow.kmh = 6.0f;
    w.run(20000);
    m.dev.flashWritesLeft = -1;
    must("wrong-way-not-saved-told", m.status()["rc"]["state"].num() == 10 && contains(pageLog(m), "could NOT be saved"), "a stop the flash does not take is told",
         fmt("state %g; events: %s", m.status()["rc"]["state"].num(), pageLog(m).c_str()));
    statusAlwaysJson(m);
}

// 0.10.34: what the Rate control card refuses, and a valve put on relays the boom needs.
SCENARIO(User::WrongSettings, "sprayer-rate-control-wrong-set-up", "sets the rate control up wrong: no relays, the same relay twice, no target, relays of the boom, and 'relay active high' ticked", sprayerBoards())
{
    World w;
    Module& m = valveSprayer(w, board);
    SprayerRig& rig = *w.rig;
    const std::vector<int> rs = inARow(m.bi.relays, 1, 6);
    auto rc = [&](std::map<std::string, std::string> a) { a["pw"] = "agopengps"; return m.http(HTTP_POST, "/api/rc", a); };
    const std::map<std::string, std::string> good = { { "on", "1" }, { "up", "7" }, { "down", "8" }, { "by", "0" }, { "band", "3" }, { "gain", "5" }, { "travel", "7" } };
    auto with = [&](const char* k, const char* v, const char* k2 = nullptr, const char* v2 = nullptr) {
        std::map<std::string, std::string> a = good;
        a[k] = v;
        if (k2) a[k2] = v2;
        return a;
    };
    std::string wrong;
    auto refused = [&](const char* what, std::map<std::string, std::string> a) {
        Http r = rc(a);
        if (r.code != 400 || !r.jsonOk || r.json["error"].str().empty()) wrong += fmt("%s: answer %d %s; ", what, r.code, r.body.c_str());
    };
    refused("automatic with no relays", with("up", "0", "down", "0"));
    refused("one relay only", with("down", "0"));
    refused("the same relay twice", with("down", "7"));
    refused("a relay the board has not", with("up", "99"));
    refused("a travel of 0 s", with("travel", "0"));
    refused("a response of 11", with("gain", "11"));
    refused("a band of 0 %", with("band", "0"));
    refused("letters", with("up", "seven"));
    m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", "1" }, { "ppl", "450" }, { "pmax", "10" }, { "pdiv", "0.5" } });
    refused("following a flow meter that is not ticked", good);
    m.http(HTTP_POST, "/api/calib", { { "pw", "agopengps" }, { "sensors", "3" }, { "ppl", "450" }, { "pmax", "10" }, { "pdiv", "0.5" } });
    m.http(HTTP_POST, "/api/spray", { { "pw", "agopengps" }, { "rate", "0" }, { "nzSp", "0.5" }, { "nzFl", "1.6" }, { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
    refused("automatic with no target rate", good);
    m.http(HTTP_POST, "/api/spray", { { "pw", "agopengps" }, { "rate", "240" }, { "nzSp", "0.5" }, { "nzFl", "1.6" }, { "nzBar", "3" }, { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
    Http r = m.http(HTTP_POST, "/api/rc", with("pw", "wrong"));
    must("refused-with-a-reason", wrong.empty() && r.code == 403, "each wrong value is refused with a reason, and a wrong password too", wrong + fmt("wrong password: answer %d", r.code));
    driveAndCompare(w, m, first(6), rs, 5000);
    must("nothing-moved-by-refusals", rig.regMovedMs == 0 && m.status()["rc"]["state"].num() == 0, "nothing refused was kept: no valve, nothing moved",
         fmt("the motor ran %u ms, state %g", rig.regMovedMs, m.status()["rc"]["state"].num()));

    // the valve on relays 5 and 6, which the boom's sections 5 and 6 use: the valve keeps them, the sections lose them, and it is said
    rig.regUpRelay = 4;
    rig.regDownRelay = 5;
    rig.relayValve[4] = rig.relayValve[5] = -1;
    const uint64_t from = w.now();
    std::map<std::string, std::string> on56 = with("up", "5", "down", "6");
    on56["on"] = "0";
    r = rc(on56);
    w.aow.sections = 0x3F;
    w.run(15000);
    Json st = m.status();
    must("valve-relays-not-sections", r.code == 200 && rig.regMovedMs == 0 && (m.relays() & 0x30) == 0 && (m.relays() & 0x0F) == 0x0F,
         "relays given to the valve are not switched by sections 5 and 6", fmt("answer %d, relays %s, the motor ran %u ms", r.code, hex(m.relays()).c_str(), rig.regMovedMs));
    tell("sections-without-relay-told", st["out"]["noRelay"].str() == "30" && contains(screenMessages(w, from), "5-6"),
         "the page and AgOpenWeb's screen say sections 5-6 have no relay", fmt("noRelay %s; screen: %s", st["out"]["noRelay"].str().c_str(), screenMessages(w, from).c_str()));

    // 'relay active high' ticked in AgOpenWeb by mistake, valve on 7 and 8: the section relays turn round, the valve's two stay at rest
    rig.regUpRelay = 6;
    rig.regDownRelay = 7;
    r = rc(with("on", "0"));
    w.aow.sections = 0;
    w.aow.sendMachineConfig(2, 4, 0, true);
    w.run(5000);
    must("valve-relays-not-inverted", r.code == 200 && (m.relays() & 0xC0) == 0 && rig.regMovedMs == 0 && rig.regBothMs == 0,
         "with 'relay active high' ticked the valve's two relays stay at rest", fmt("answer %d, relays %s, both on for %u ms", r.code, hex(m.relays()).c_str(), rig.regBothMs));
    statusAlwaysJson(m);
}
