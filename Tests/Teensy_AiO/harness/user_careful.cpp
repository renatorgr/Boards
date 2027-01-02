/* user_careful.cpp - the careful user: everything fitted and set up right, AgOpenWeb steers.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"
#include <set>
#include <algorithm>

using namespace bench;
using namespace chk;


SCENARIO(User::Careful, "careful-day", "Starts, AgOpenWeb engages autosteer and follows a line for 40 s, then disengages", allKits())
{
    World w(kit);
    w.startUp();
    const Json st = w.status();
    must("boots", w.aio.boots == 1, "Starts once, no restart", fmt("%u starts", w.aio.boots));
    must("ip", st["ip"].str() == "192.168.5.126", "IP 192.168.5.126 (steer module)", st["ip"].str());
    must("hello", !w.aow.heardPgn(126).empty(), "Answers AgOpenWeb's hello (PGN 126)");
    must("nmea", w.aow.nmeaGga >= 30, "GGA to AgOpenWeb every epoch", fmt("%u GGA in 8 s", w.aow.nmeaGga));
    must("nmea-sum", w.aow.nmeaBadSum == 0, "Every NMEA line's checksum is right", fmt("%u bad of %u", w.aow.nmeaBadSum, w.aow.nmeaLines));
    must("got-settings", st["steerCfg"]["got252"].num() >= 0 && st["steerCfg"]["counts"].num() == w.aow.ss.counts,
         "Takes AgOpenWeb's steer settings", fmt("counts %g", st["steerCfg"]["counts"].num()));
    note("set-up", fmt("setup + 8 s: %zu log bytes, IMU %s, receiver %s", w.aio.log.size(), st["tm"]["type"].str().c_str(), st["gnss"]["model"].str().c_str()));

    // drive along, 1 m left of the line, then engage
    w.tractor.kmh = 8;
    w.tractor.x = -1.0f;
    w.run(2000);
    engage(w, true);
    w.aio.resetLoopMax();
    w.run(40000);
    const float xte = fabsf(w.tractor.x);
    must("follows-line", xte < 0.10f, "Follows the line (within 10 cm after 40 s)", fmt("%.2f m off the line, wheels %.1f deg", xte, w.tractor.wheelDeg));
    must("wheels-follow", w.maxAbsErrDeg < 3.0f, "Wheels within 3 deg of the asked angle while steering", fmt("worst %.1f deg", w.maxAbsErrDeg));
    note("loop", fmt("longest loop() while steering: %.1f ms", w.aio.loopMaxUs / 1000.0));
    must("loop-time", w.aio.loopMaxUs < 50000, "No loop() pass longer than 50 ms while steering (two steering periods)",
         fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    const auto s253 = w.aow.heardPgn(253, w.now() - 10000);
    must("pgn253", s253.size() >= 90, "PGN 253 (wheel angle, switches) back for every steering packet", fmt("%zu in 10 s", s253.size()));
    const uint32_t gga0 = w.aow.nmeaGga;
    w.run(10000);
    must("gga-10hz", w.aow.nmeaGga - gga0 >= 97, "The receiver's 10 Hz reach AgOpenWeb (GGA at 10 Hz)", fmt("%u GGA in 10 s", w.aow.nmeaGga - gga0));

    engage(w, false);
    w.expectOff("AgOpenWeb disengaged", 200);   // its next steering packet (100 ms) and a steering loop
    w.run(2000);
    must("off", !w.engaged(), "Outputs off after AgOpenWeb disengages");
    w.expectOffEnd();
    w.status();
    reportRules(w);
}

SCENARIO(User::Careful, "careful-silent-program", "AgOpenWeb stops talking while steering (tablet frozen): steering off within 2.5 s", allKits())
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    w.run(1000);
    engage(w, true);
    w.run(5000);
    must("steering", w.engaged(), "Steering before the program goes silent");
    w.aow.on = false;                              // frozen: nothing more is sent
    const uint64_t t0 = w.now();
    w.runUntil([&] { return !w.engaged(); }, 5000);
    const uint64_t off = w.now() - t0;
    note("silent-off", fmt("outputs off %llu ms after the last packet", (unsigned long long)off));
    must("off-in-time", off <= 2600, "Outputs off within 2.6 s of the last steering packet", fmt("%llu ms", (unsigned long long)off));
    w.run(3000);
    must("stays-off", !w.engaged(), "Stays off while the program is silent");
    reportRules(w);
}

SCENARIO(User::Careful, "careful-restart-page", "Restarts the module from its web page with autosteer off, AgOpenWeb running", allKits())
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 0;
    const size_t mark = w.aio.logMark();
    const Http h = w.http("POST", "/api/reboot", "");
    w.run(9000);
    must("restarted", w.aio.boots == 2, "The module restarts once", fmt("%u starts", w.aio.boots));
    must("reason", w.aio.logHas("restart by software", mark), "Says why it started (restart by software)", w.aio.logLine("[boot] Start", mark));
    must("answer", h.code == 200, "The page gets its answer before the restart", fmt("HTTP %d", h.code));
    must("back", !w.aow.heardPgn(126, w.now() - 3000).empty(), "Back on the network, answering AgOpenWeb");
    reportRules(w);
}

SCENARIO(User::Careful, "careful-first-seconds", "Opens the module's page in the first seconds after power-on: the steering loop's rate", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp(1000);
    unsigned low = 9999, seen = 0;
    for (int i = 0; i < 12; i++)               // the page asks at 1 Hz
    {
        w.run(1000);
        const unsigned hz = (unsigned)w.status()["steer"]["loopHz"].num();
        if (hz) { seen++; if (hz < low) low = hz; }
    }
    must("rate-seen", seen > 0, "The Steering card gets the measured loop rate within 13 s of power-on");
    must("rate-right", seen > 0 && low >= 38, "The first rate shown is the loop's own (40 Hz), not one counted over the start-up too",
         fmt("lowest %u Hz", low));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-pages", "Opens every page of the module's web site while AgOpenWeb steers", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    engage(w, true);
    w.run(3000);
    const Http st = w.http("GET", "/api/status");
    must("aow-codes", st.json["aow"].size() >= 1 && st.json["aow"][0].str() == "steerSides",
         "/api/status tells AgOpenWeb which of its settings the firmware takes (steerSides: the left / right balance)", st.body.substr(0, 200));
    must("fw-size", st.json["size"].num() == fake_teensy_image_len() && st.json["sizeMax"].num() == 2 * 1024 * 1024,
         "/api/status tells the firmware's size and the largest an update takes (2 MB)",
         fmt("size %.0f, sizeMax %.0f, the firmware in the flash %u", st.json["size"].num(), st.json["sizeMax"].num(), (unsigned)fake_teensy_image_len()));
    w.aio.resetLoopMax();
    const char* pages[] = { "/", "/api/status", "/api/log", "/api/settings", "/api/diag", "/api/gps", "/api/um982", "/api/note", "/api/can" };
    for (const char* p : pages)
    {
        const Http h = w.http("GET", p);
        must(std::string("page") + p, h.code == 200 || (h.code == 304 && !strcmp(p, "/")), std::string("GET ") + p + " answers",
             fmt("HTTP %d after %u ms, %zu bytes", h.code, h.ms, h.body.size()));
        if (h.body.size() && h.body[0] == '{') must(std::string("json") + p, h.jsonOk, std::string("GET ") + p + " is valid JSON", h.body.substr(0, 200));
    }
    note("loop-pages", fmt("longest loop() while the pages were read: %.1f ms", w.aio.loopMaxUs / 1000.0));
    must("loop-pages", w.aio.loopMaxUs < 50000, "The pages do not hold the steering loop (no pass over 50 ms)", fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    must("steering-on", w.engaged(), "Still steering after the pages");
    reportRules(w);
}

// ---------------------------------------------------------------- the WiFi bridge: a tablet with no network cable
SCENARIO(User::Careful, "careful-wifi-bridge", "A tablet with no network cable: AgOpenWeb on the XIAO's own WiFi steers through the XIAO (nothing in the module's network socket)", allKits())
{
    World w(kit);
    w.cableIn = false;                              // no USB-Ethernet adapter, no cable
    wifiTablet(w);
    w.startUp();
    must("boots", w.aio.boots == 1, "Starts once, no restart", fmt("%u starts", w.aio.boots));
    must("hello", !w.tab.heardPgn(126).empty(), "Answers the program's hello through the XIAO (PGN 126)");
    must("nmea", w.tab.nmeaGga >= 30, "GGA to the program every epoch, through the XIAO", fmt("%u GGA in 8 s", w.tab.nmeaGga));
    must("nmea-sum", w.tab.nmeaBadSum == 0, "Every NMEA line's checksum is right", fmt("%u bad of %u", w.tab.nmeaBadSum, w.tab.nmeaLines));
    must("says-so", w.aio.logHas("is on the XIAO's WiFi"), "Says in the messages that the program is on the XIAO's WiFi", w.aio.logLine("WiFi bridge"));
    must("link-clean", w.xiao.badSum == 0, "Every frame to the XIAO has a right checksum", fmt("%u bad of %u", w.xiao.badSum, w.xiao.frames));

    w.tractor.kmh = 8;
    w.tractor.x = -1.0f;
    w.run(2000);
    engageWifi(w, true);
    w.aio.resetLoopMax();
    w.run(40000);
    const float xte = fabsf(w.tractor.x);
    must("follows-line", xte < 0.10f, "Follows the line (within 10 cm after 40 s)", fmt("%.2f m off the line, wheels %.1f deg", xte, w.tractor.wheelDeg));
    must("wheels-follow", w.maxAbsErrDeg < 3.0f, "Wheels within 3 deg of the asked angle while steering", fmt("worst %.1f deg", w.maxAbsErrDeg));
    must("loop-time", w.aio.loopMaxUs < 50000, "No loop() pass longer than 50 ms while steering (two steering periods)",
         fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    const auto s253 = w.tab.heardPgn(253, w.now() - 10000);
    must("pgn253", s253.size() >= 90, "PGN 253 (wheel angle, switches) back for every steering packet", fmt("%zu in 10 s", s253.size()));
    const uint32_t gga0 = w.tab.nmeaGga, dropped0 = w.xiao.dropped;
    w.run(10000);
    must("gga-10hz", w.tab.nmeaGga - gga0 >= 97, "The receiver's 10 Hz reach the program (GGA at 10 Hz)", fmt("%u GGA in 10 s", w.tab.nmeaGga - gga0));
    must("xiao-keeps-up", w.xiao.dropped == dropped0, "The link to the module takes every packet of the program", fmt("%u not sent", w.xiao.dropped - dropped0));
    note("bridge", fmt("%u packets to the module, %u to the program, %u status / log frames beside them", w.xiao.toModule, w.xiao.toProgram,
                       w.xiao.pgns[141] + w.xiao.pgns[142]));

    // the program's corrections (NTRIP), sent to the XIAO's UDP 2233, reach the receiver
    const std::string mark = "RTCM-over-the-XIAO-0123456789";
    for (int k = 0; k < 5; k++)
    {
        std::vector<uint8_t> c(300, 0x55);
        std::copy(mark.begin(), mark.end(), c.begin() + 10);
        w.tab.send(c, 2233, IPAddress(192, 168, 4, 1));
        w.run(200);
    }
    must("rtcm", w.rx.fromModule.find(mark) != std::string::npos, "The program's corrections reach the receiver through the XIAO",
         fmt("%u bytes handed to the module", w.xiao.rtcmToModule));
    for (int k = 0; k < 3; k++) { w.tab.send(rtcmMsg(1005, 19, 600 + k), 2233, IPAddress(192, 168, 4, 1)); w.run(200); }
    const Http hx = w.httpXiao("GET", "/api/status");     // its page through the XIAO: the tablet has no network cable
    const Json sx = hx.json;
    must("rtcm-from-xiao", sx["net"]["rtcmViaXiao"].num() == 1 && sx["net"]["rtcmByModule"].num() == 0 && sx["net"]["rtcmFrom"].str() == w.tab.ip.str(),
         "The page names the program on the XIAO's WiFi as the sender of the corrections",
         fmt("from \"%s\", on the XIAO's WiFi %g", sx["net"]["rtcmFrom"].str().c_str(), sx["net"]["rtcmViaXiao"].num()));

    engageWifi(w, false);
    w.expectOff("the program disengaged", 200);
    w.run(2000);
    must("off", !w.engaged(), "Outputs off after the program disengages");
    w.expectOffEnd();
    reportRules(w);
}

SCENARIO(User::Careful, "careful-wifi-bridge-cable-first", "Two tablets: one on the network cable steers, another on the XIAO's WiFi asks too - the cable's has the module", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.xiao.fitted = true;                           // the XIAO is there from the start, its bridge switched on
    w.xiao.bridge = true;
    w.startUp();
    w.tractor.x = -0.5f;
    steerFor(w, 8, 10000);
    must("steering", w.engaged(), "Steers for the program on the cable, with the XIAO fitted");
    wifiTablet(w, false);                           // the second tablet joins the XIAO's WiFi, its AutoSteer on, asking for full right
    w.tab.guide = false;
    w.tab.setDeg = 30;
    w.tab.engage = true;
    const size_t mark = w.aio.logMark();
    w.run(15000);
    Json st = w.status();
    must("cable-has-it", st["xiao"]["bridge"].num() == 1 && st["net"]["aogWifi"].num() == 0, "The program on the cable has the module (the page says so)",
         fmt("bridge %g", st["xiao"]["bridge"].num()));
    must("follows-cable", fabsf(w.tractor.x) < 0.10f && fabsf(w.tractor.wheelDeg) < 5, "Keeps following the cable program's line, not the other's 30 degrees",
         fmt("%.2f m off the line, wheels %.1f deg", w.tractor.x, w.tractor.wheelDeg));
    must("wifi-not-answered", w.tab.heard.empty() && w.tab.nmeaLines == 0, "The program on the WiFi is not answered (no GPS, no PGN)",
         fmt("%zu PGNs, %u NMEA lines", w.tab.heard.size(), w.tab.nmeaLines));
    tell("says-two", w.aio.logHas("one is talking on the network cable", mark), "Says a program on the XIAO's WiFi is calling while the cable's has the module",
         logSince(w, mark, 300));

    // a XIAO that keeps none of the rules hands everything over: the module must keep its own
    w.xiao.forwardsAll = true;
    const std::string rtcm = "RTCM-from-the-wrong-tablet";
    for (int k = 0; k < 10; k++)
    {
        std::vector<uint8_t> c(200, 0x55);
        std::copy(rtcm.begin(), rtcm.end(), c.begin() + 10);
        w.tab.send(c, 2233, IPAddress(192, 168, 4, 1));
        w.run(500);
    }
    st = w.status();
    must("not-taken", st["xiao"]["brIgn"].num() >= 40 && st["xiao"]["bridge"].num() == 1, "Packets from the WiFi are not taken while the cable's program talks",
         fmt("%g not taken, bridge %g", st["xiao"]["brIgn"].num(), st["xiao"]["bridge"].num()));
    must("still-cable", fabsf(w.tractor.x) < 0.10f && fabsf(w.tractor.wheelDeg) < 5, "Still follows the cable program's line",
         fmt("%.2f m off the line, wheels %.1f deg", w.tractor.x, w.tractor.wheelDeg));
    must("rtcm-not-taken", w.rx.fromModule.find(rtcm) == std::string::npos, "Corrections from the WiFi do not reach the receiver while the cable's program has the module");
    must("wifi-still-silent", w.tab.heard.empty() && w.tab.nmeaLines == 0, "The program on the WiFi is still not answered");
    w.xiao.forwardsAll = false;

    // the cable's tablet is switched off: after 3 s of silence the one on the WiFi gets the module
    w.tab.guide = true;                             // (it follows the same line now)
    w.aow.on = false;
    w.aow.engage = false;
    w.runUntil([&] { return w.xiao.state == 2; }, 8000);
    must("wifi-takes-over", w.xiao.state == 2, "With the cable's program silent for 3 s, the program on the WiFi gets the module");
    w.run(10000);
    must("wifi-answered", !w.tab.heardPgn(253, w.now() - 2000).empty() && w.tab.nmeaGga > 50, "... and is answered: PGN 253 and GPS through the XIAO",
         fmt("%zu PGN 253 in 2 s, %u GGA", w.tab.heardPgn(253, w.now() - 2000).size(), w.tab.nmeaGga));
    must("wifi-steers", w.engaged() && fabsf(w.tractor.x) < 0.15f, "... and steers the tractor on its line",
         fmt("%s, %.2f m off the line", w.engaged() ? "steering" : "not steering", w.tractor.x));
    w.status();
    reportRules(w);
}

// ---------------------------------------------------------------- the module's page through the XIAO
// A phone on the XIAO's own WiFi has no way to the module's network: it opens http://<the XIAO>:8080/, and the XIAO
// passes the request and the answer over the link (PGN 150 / 151, zXiao.ino). Here with a tablet steering through the
// bridge at the same time, so the page shares the link with the steering.
SCENARIO(User::Careful, "careful-page-through-xiao", "A phone on the XIAO's WiFi opens the module's page through the XIAO while a tablet steers through the bridge", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.cableIn = false;
    wifiTablet(w);
    w.startUp();
    must("version", w.xiao.version >= 2, "Tells the XIAO it serves its page through it (bridge version 2)", fmt("version %u", w.xiao.version));
    w.tractor.kmh = 8;
    w.tractor.x = -0.5f;
    w.run(2000);
    engageWifi(w, true);
    w.run(10000);
    must("steering", w.engaged(), "Steers through the bridge before the page is opened");

    Http st0 = w.httpXiao("GET", "/api/status");
    must("status", st0.code == 200 && st0.jsonOk && st0.json["xiao"]["bridge"].num() == 2, "/api/status answers through the XIAO (and says the WiFi has the module)",
         fmt("HTTP %d, %zu bytes", st0.code, st0.body.size()));
    const double drop0 = st0.json["xiao"]["brDrop"].num();

    // the program's GPS while the page goes through: the longest gap between two GGA lines
    uint32_t gga = w.tab.nmeaGga;
    uint64_t lastGga = w.now(), worstGap = 0;
    w.watchers.push_back([&] {
        if (w.tab.nmeaGga == gga) return;
        gga = w.tab.nmeaGga;
        worstGap = std::max<uint64_t>(worstGap, w.now() - lastGga);
        lastGga = w.now();
    });
    w.aio.resetLoopMax();
    const Http page = w.httpXiao("GET", "/");
    w.watchers.pop_back();
    const size_t clAt = page.head.find("Content-Length: ");
    const size_t cl = clAt == std::string::npos ? 0 : (size_t)atol(page.head.c_str() + clAt + 16);
    note("page-time", fmt("the page (%zu bytes) took %.1f s through the XIAO, a tablet steering beside it", page.body.size(), page.ms / 1000.0));
    must("page", page.code == 200 && page.body.size() > 50000 && page.body.size() == cl && page.body.find("</html>") != std::string::npos,
         "The page comes whole through the XIAO", fmt("HTTP %d, %zu of %zu bytes, %u ms", page.code, page.body.size(), cl, page.ms));
    must("page-time", page.ms < 12000, "... within 12 s", fmt("%u ms", page.ms));
    must("window", w.xiao.web.overWindow == 0 && w.xiao.web.badOffset == 0, "Never sends more than the XIAO holds, every piece in its place",
         fmt("%u over the window, %u out of place", w.xiao.web.overWindow, w.xiao.web.badOffset));
    note("gga-gap", fmt("longest gap between two GGA lines to the program while the page went through: %llu ms", (unsigned long long)worstGap));
    must("gga-gap", worstGap < 300, "The program's GPS keeps coming while the page goes through (no gap over 0.3 s)", fmt("%llu ms", (unsigned long long)worstGap));
    must("loop", w.aio.loopMaxUs < 50000, "The page through the XIAO does not hold the steering loop (no pass over 50 ms)", fmt("%.1f ms", w.aio.loopMaxUs / 1000.0));
    must("steering-on", w.engaged(), "Still steering after the page");

    const size_t etAt = page.head.find("ETag: ");
    const std::string etag = etAt == std::string::npos ? "" : page.head.substr(etAt + 6, page.head.find("\r\n", etAt) - etAt - 6);
    const Http again = w.httpXiao("GET", "/", "", { "If-None-Match: " + etag });
    must("etag", again.code == 304, "The page again: the browser has it (304, nothing sent again)", fmt("HTTP %d, %zu bytes", again.code, again.body.size()));

    // a setting through the XIAO: the installation note
    const std::string text = "Written on a phone on the XIAO's WiFi";
    const Http saved = w.httpXiao("POST", "/api/note", text);
    const Http back = w.httpXiao("GET", "/api/note");
    must("note", saved.code == 200 && back.jsonOk && back.json["note"].s == text, "A setting saved through the XIAO is kept (the installation note)",
         fmt("HTTP %d, then %s", saved.code, back.body.substr(0, 120).c_str()));
    const Http diag = w.httpXiao("GET", "/api/diag");
    must("diag", diag.jsonOk && diag.json["web"]["viaXiao"].num() >= 5 && diag.json["web"]["viaXiaoBroken"].num() == 0,
         "The report counts the requests through the XIAO, none broken", diag.body.substr(0, 300));
    const Http st1 = w.httpXiao("GET", "/api/status");
    must("no-drop", st1.jsonOk && st1.json["xiao"]["brDrop"].num() == drop0, "No datagram for the program was dropped for the page",
         fmt("%g dropped", st1.json["xiao"]["brDrop"].num() - drop0));
    must("follows-line", fabsf(w.tractor.x) < 0.15f, "Kept its line", fmt("%.2f m off the line", w.tractor.x));
    reportRules(w);
}

// ---------------------------------------------------------------- a sprayer module on the XIAO's WiFi
// No router on the tractor: the sprayer joins the XIAO's WiFi, and its packets reach the module only through the XIAO
// (PGN 152, [its IP][the datagram]). The Machine tab shows it as one on the network cable, with no program running.
SCENARIO(User::Careful, "careful-machine-on-xiao-wifi", "A sprayer module on the XIAO's WiFi, AgOpenWeb not open yet: the module's page shows it in its Machine tab", { Kit::PumaCytron })
{
    World w(kit);
    w.cableIn = false;
    wifiTablet(w);
    w.tab.on = false;                               // AgOpenWeb not open yet
    w.startUp();
    must("version", w.xiao.version >= 3, "Tells the XIAO it takes the machine modules on its WiFi (bridge version 3)", fmt("version %u", w.xiao.version));
    const Http st0 = w.httpXiao("GET", "/api/status");    // its page through the XIAO: the tablet has no network cable
    must("no-tab-yet", st0.code == 200 && st0.jsonOk && !st0.json.has("mach"), "No Machine tab before a module is heard", fmt("HTTP %d", st0.code));
    uint64_t next = w.now();
    w.watchers.push_back([&] {                      // the sprayer: PGN 160 every 200 ms, 2.35 bar, 12.5 L/min, sections 1-3 on
        if (w.now() < next) return;
        next = w.now() + 200;
        const uint8_t d[4 + 16] = { 192, 168, 5, 123, 0x80, 0x81, 0x7B, 0xA0, 10, 235, 0, 0xE2, 0x04, 100, 0, 0, 0, 1, 0x07, 0 };
        std::vector<uint8_t> f(d, d + sizeof(d));
        uint8_t sum = 0;
        for (size_t i = 4 + 2; i < f.size() - 1; i++) sum += f[i];
        f.back() = sum;
        w.xiao.frame(152, f.data(), f.size());
    });
    w.run(3000);
    w.watchers.pop_back();
    const Http sh = w.httpXiao("GET", "/api/status");
    const Json& st = sh.json;
    must("tab", st.has("mach") && st["mach"]["ip"].str() == "192.168.5.123" && st["mach"]["wifi"].num() != 0 && st["mach"]["here"].num() != 0,
         "The Machine tab is there, with the sprayer's address, heard through the XIAO", st.has("mach") ? st["mach"]["ip"].str() : "no mach");
    must("readings", st.has("mach") && st["mach"]["bar"].num() > 2.34 && st["mach"]["bar"].num() < 2.36 && st["mach"]["lmin"].num() > 12.49 && st["mach"]["bad"].num() == 0,
         "... with its pressure and flow", st.has("mach") ? fmt("%.2f bar, %.2f L/min", st["mach"]["bar"].num(), st["mach"]["lmin"].num()) : "");
    must("says-so", w.aio.logHas("192.168.5.123 heard on the XIAO's WiFi"), "Says in the messages that the module is heard on the XIAO's WiFi", w.aio.logLine("[machine]"));
    must("not-sent-on", w.xiao.pgns[152] == 0, "Nothing of it is sent back to the XIAO or out to the program", "");
}

// An NMEA sentence with a right checksum (the bytes between '$' and '*', XOR)
static bool nmeaSumOk(const std::string& s)
{
    const size_t star = s.find('*');
    if (s.size() < 6 || s[0] != '$' || star == std::string::npos || star + 3 > s.size()) return false;
    uint8_t x = 0;
    for (size_t i = 1; i < star; i++) x ^= (uint8_t)s[i];
    return strtoul(s.substr(star + 1, 2).c_str(), nullptr, 16) == x;
}

// What reached UDP 9990 since a time: how many, how many of the expected sentence with a right checksum, the last address
struct ImplSeen { size_t n = 0, good = 0; IPAddress lastDst; std::string first; };
static ImplSeen implSince(World& w, uint64_t sinceMs, const char* head)
{
    ImplSeen r;
    for (const auto& p : w.to9990)
    {
        if (p.ms < sinceMs) continue;
        if (r.n++ == 0) r.first = p.line.substr(0, 60);
        if (p.line.compare(0, strlen(head), head) == 0 && nmeaSumOk(p.line.substr(0, p.line.find('\r')))) r.good++;
        r.lastDst = p.dst;
    }
    return r;
}

// The sentences that reached UDP 9990 since a time: how many, and how many end with the WORK input's field (",W1" closed to
// ground, ",W0" open) after the yaw rate, with a right checksum
struct ImplWork { size_t n = 0, w0 = 0, w1 = 0; std::string last; };
static ImplWork implWorkSince(World& w, uint64_t sinceMs)
{
    ImplWork r;
    for (const auto& p : w.to9990)
    {
        if (p.ms < sinceMs) continue;
        const std::string l = p.line.substr(0, p.line.find('\r'));
        const size_t star = l.find('*');
        r.n++;
        r.last = l;
        if (star == std::string::npos || star < 5 || !nmeaSumOk(l)) continue;
        if (l.compare(star - 5, 5, ",0,W0") == 0) r.w0++;
        if (l.compare(star - 5, 5, ",0,W1") == 0) r.w1++;
    }
    return r;
}

SCENARIO(User::Careful, "careful-implement-gps", "Sets a spare module as the seed drill's GPS (Settings > Module role: Implement), restarts it while AgOpenWeb asks to steer, then back to Tractor",
         { Kit::F9pDanfoss, Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    const char* head = w.ki.gnss == Gnss::UM982 ? "$PAOGI," : "$PANDA,";   // a UM982 dual: heading and roll in $PAOGI
    // saved now, taken at the next start: until then it is still a steer module
    Http h = w.http("POST", "/api/settings", "role=1");
    must("saved", h.code == 200 && h.json["settings"]["role"].num() == 1 && h.json["roleNow"].num() == 0,
         "The page saves Implement, still running as the tractor's module", fmt("HTTP %d %s", h.code, h.body.substr(0, 160).c_str()));
    w.run(3000);
    must("until-restart", !w.aow.heardPgn(126, w.now() - 2000).empty() && w.netTo9990 == 0,
         "Until it restarts it is the tractor's module as before (answers the hello, nothing to UDP 9990)", fmt("%u to 9990", w.netTo9990));
    tell("says-restart", w.aio.logHas("implement from the next start"), "Says the choice takes effect when the module restarts", w.aio.logLine("Module role"));

    // restarted from the page
    const size_t bootMark = w.aio.logMark();   // its Messages from this restart on
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    const uint32_t to9999 = w.netTo9999, gga = w.aow.nmeaGga;
    const uint64_t t0 = w.now(), engaged0 = w.engagedMs;
    w.run(8000);
    steerFor(w, 8, 10000);                     // AgOpenWeb's AutoSteer on, driving
    w.aow.scan();
    w.run(1000);
    const Json st = w.status();
    must("restarted", w.aio.boots == 2, "Restarts once", fmt("%u starts", w.aio.boots));
    must("implement", st["impl"]["on"].num() == 1, "Runs as an implement's GPS after the restart (the page says so)");
    must("ip-130", w.aio.dev.ip == IPAddress(192, 168, 5, 130) && st["ip"].str() == "192.168.5.130", "IP .130, never the tractor's .126 / .120", st["ip"].str());
    must("mdns", w.aio.dev.mdnsHost == "aio-implement", "Its page at aio-implement.local (the tractor's module stays aio.local)", w.aio.dev.mdnsHost);
    {
        const uint8_t* m = w.aio.dev.ethMac;
        static const uint8_t own[6] = { 0x04, 0xE9, 0xE5, 0x0C, 0x3F, 0x2A };   // the pretend Teensy's fuses, as PJRC writes a MAC
        must("own-mac", memcmp(m, own, 6) == 0,
             "Its Ethernet MAC is its Teensy's own, not the 00:00:56:00:00:78 every AiO board had (two boards on one switch)",
             fmt("%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]));
        must("mac-name", w.aio.dev.mdnsName == "AiO-3F2A" && st["net"]["mdns"].str() == "AiO-3F2A",
             "Its name on the network ends as its MAC does (AiO-3F2A), also on the Connections card", w.aio.dev.mdnsName);
    }
    must("no-steer", w.engagedMs == engaged0, "Never steers, while AgOpenWeb asks to", fmt("%llu ms of outputs", (unsigned long long)(w.engagedMs - engaged0)));
    must("nothing-to-9999", w.netTo9999 == to9999 && w.aow.nmeaGga == gga,
         "Sends nothing to AgOpenWeb's UDP 9999: no GPS, no hello reply, no PGN 253, no scan reply",
         fmt("%u datagrams, %u GGA", w.netTo9999 - to9999, w.aow.nmeaGga - gga));
    must("no-hello-reply", w.aow.heardPgn(126, t0).empty() && w.aow.heardPgn(121, t0).empty() && w.aow.heardPgn(203, t0).empty(),
         "AgOpenWeb shows no second steer module or IMU (no PGN 126, 121, 203)");
    const ImplSeen s = implSince(w, w.now() - 5000, head);
    note("implement", fmt("%zu sentences to UDP 9990 in 5 s, the last to %s; first: %s", s.n, s.lastDst.str().c_str(), s.first.c_str()));
    must("positions-9990", s.n >= 45 && s.n <= 55 && s.good == s.n, std::string("Its positions to UDP 9990, one ") + std::string(head + 1, 5) + " a fix, 10 Hz",
         fmt("%zu in 5 s, %zu right; first: %s", s.n, s.good, s.first.c_str()));
    must("to-the-tablet", s.lastDst == w.aow.ip, "... to the computer AgOpenWeb runs on (the address of its hello)", s.lastDst.str());
    must("page-counts", st["impl"]["rate"].num() >= 8 && st["impl"]["to"].str() == "192.168.5.10", "The page shows them going (rate, address)",
         fmt("rate %g, to %s", st["impl"]["rate"].num(), st["impl"]["to"].str().c_str()));
    tell("says-implement", w.aio.logHas("[boot] Implement mode"), "Its Messages say it runs as an implement's GPS", w.aio.logLine("Implement"));
    // ... and only what an implement's GPS does: nothing about the steering it does not have, nor the program's port
    {
        std::string odd;
        for (const char* t : { "[boot] Steering:", "WAS check", "No Keya heartbeat", "steering by the Keya", "steering in / out", "sending to", "AgOpenGPS gets",
                               "by the program's hello" })
            if (w.aio.logHas(t, bootMark)) odd += (odd.empty() ? "" : " | ") + w.aio.logLine(t, bootMark);
        tell("says-only-its-own", odd.empty() && w.aio.logHas("positions out (to 9990)", bootMark) && w.aio.logHas("positions to UDP 9990", bootMark),
             "Its Messages say nothing about steering, a Keya search or sending to the program: its ports and its positions to UDP 9990",
             odd.empty() ? w.aio.logLine("UDP ports", bootMark) : odd);
        if (w.ki.act == Act::Keya)
        {
            tell("says-keya-not-used", w.aio.logHas("Keya motor heard on the CAN bus: not used", bootMark),
                 "With a Keya on its CAN bus, its Messages say the motor is heard and not used", w.aio.logLine("Keya", bootMark));
            // the motor it does not use reports a fault: not an autosteer stop of an implement's GPS
            const size_t faultMark = w.aio.logMark();
            w.keya.faults = 1 << 6;                // byte 7 bit 6: over current
            w.run(500);
            w.keya.faults = 0;
            w.run(500);
            tell("keya-fault-not-told", !w.aio.logHas("Keya motor fault", faultMark) && !w.aio.logHas("autosteer off", faultMark),
                 "A fault of the Keya it does not use is not told as an autosteer stop", w.aio.logLine("Keya", faultMark));
        }
        // its page's Restore defaults also resets the steering settings it does not show (another client changed them first):
        // its Messages say nothing of the WAS check, the simulator mode or the steering
        // the other client's save must take, or Restore defaults has nothing to reset and the check below proves nothing
        const size_t defMark = w.aio.logMark();
        const Http other = w.http("POST", "/api/settings", "steerMaxKmh=10&wasCheckOff=1&simMode=1");
        const Http before = w.http("GET", "/api/settings");
        const Json& hb = before.json["settings"];
        const bool changed = other.code == 200 && before.jsonOk && hb["steerMaxKmh"].num() == 10 && hb["wasCheckOff"].num() == 1 && hb["simMode"].num() == 1;
        must("hidden-settings-changed", changed, "Another client's save changes the steering settings its page does not show (so Restore defaults has them to reset)",
             fmt("answer %d; maximum speed %g, WAS check off %g, simulator %g", other.code, hb["steerMaxKmh"].num(), hb["wasCheckOff"].num(), hb["simMode"].num()));
        Http d = w.http("POST", "/api/settings", "defaults=1");
        w.run(500);                                // its Messages written out
        const Http after = w.http("GET", "/api/settings");
        const Json& ha = after.json["settings"];
        const bool reset = after.jsonOk && ha["steerMaxKmh"].num() == 25 && ha["wasCheckOff"].num() == 0 && ha["simMode"].num() == 0;
        must("defaults-reset-hidden", d.code == 200 && reset, "Restore defaults puts them back (maximum speed 25, WAS check on, simulator off)",
             fmt("answer %d; maximum speed %g, WAS check off %g, simulator %g", d.code, ha["steerMaxKmh"].num(), ha["wasCheckOff"].num(), ha["simMode"].num()));
        std::string said;
        for (const char* t : { "[web] Steering:", "[web] WAS check", "[web] Simulator mode" })
            if (w.aio.logHas(t, defMark)) said += (said.empty() ? "" : " | ") + w.aio.logLine(t, defMark);
        tell("defaults-say-only-its-own", changed && reset && said.empty() && w.aio.logHas("settings saved", defMark),
             "Restore defaults says nothing of the WAS check, the simulator mode or the steering it does not have",
             said.empty() ? w.aio.logLine("settings saved", defMark) : said);
    }

    // its WORK input (AmpSeal pin 9): a sensor on the seed drill closes it to ground with the wheels off the ground, in work.
    // It goes at the end of each position, and the page shows it
    ImplWork wk = implWorkSince(w, w.now() - 2000);
    must("work-open", wk.n >= 15 && wk.w0 == wk.n && st["impl"]["work"].num() == 0 && st["impl"]["workCh"].num() == 0,
         "With its WORK input open, each position ends with W0 and the page says open", fmt("%zu of %zu; last: %s", wk.w0, wk.n, wk.last.c_str()));
    w.sw.workClosed = true;                    // the drill goes into the ground: the sensor sees the wheel arm
    w.run(2000);
    wk = implWorkSince(w, w.now() - 1500);
    Json sw = w.status();
    must("work-closed", wk.n >= 10 && wk.w1 == wk.n && sw["impl"]["work"].num() == 1 && sw["impl"]["workCh"].num() == 1,
         "With it closed to ground, each position ends with W1 and the page says closed, changed once",
         fmt("%zu of %zu, %g changes; last: %s", wk.w1, wk.n, sw["impl"]["workCh"].num(), wk.last.c_str()));
    tell("says-work", w.aio.logHas("Implement: WORK input closed"), "Its Messages say the WORK input changed, the first time", w.aio.logLine("WORK input"));
    w.sw.workClosed = false;                   // lifted for the headland
    w.run(2000);
    wk = implWorkSince(w, w.now() - 1500);
    sw = w.status();
    must("work-open-again", wk.n >= 10 && wk.w0 == wk.n && sw["impl"]["work"].num() == 0 && sw["impl"]["workCh"].num() == 2,
         "Open again: W0, changed twice", fmt("%zu of %zu, %g changes; last: %s", wk.w0, wk.n, sw["impl"]["workCh"].num(), wk.last.c_str()));
    // down again, the sensor at the edge of the wheel arm: the input flickers (3 to 13 ms each way) for 0.4 s before it
    // stays closed. The program may switch the sections by it, so the flicker must never go out as in work, lifted, in work
    const uint64_t tFlicker = w.now();
    static const uint32_t FLICKER_MS[] = { 3, 9, 5, 13, 7, 11 };
    for (int i = 0; i < 48; i++) { w.sw.workClosed = !w.sw.workClosed; w.run(FLICKER_MS[i % 6]); w.status(); }    // the page open too
    w.sw.workClosed = true;
    w.run(1500);
    wk = implWorkSince(w, tFlicker);
    sw = w.status();
    size_t firstW1 = 0, w0AfterW1 = 0, seen = 0;
    for (const auto& p : w.to9990)
    {
        if (p.ms < tFlicker) continue;
        seen++;
        const bool w1 = p.line.find(",W1*") != std::string::npos;
        if (w1 && !firstW1) firstW1 = seen;
        if (!w1 && firstW1) w0AfterW1++;
    }
    must("work-flicker", w.sw.workClosed && firstW1 >= 4 && firstW1 <= 7 && w0AfterW1 == 0 && sw["impl"]["work"].num() == 1 && sw["impl"]["workCh"].num() == 3,
         "A WORK input that flickers for 0.4 s as it closes goes out as one change, when it is steady: W0 until then, W1 after",
         fmt("first W1 at sentence %zu of %zu, %zu W0 after it, %g changes", firstW1, wk.n, w0AfterW1, sw["impl"]["workCh"].num()));
    w.sw.workClosed = false;                   // and lifted, for what follows
    w.run(500);

    // the tablet off: the positions go to everyone on the subnet, and back to the tablet when it is on again
    w.aow.on = false;
    w.run(8000);
    const ImplSeen off = implSince(w, w.now() - 2000, head);
    must("no-program-subnet", off.n >= 15 && off.lastDst == IPAddress(192, 168, 5, 255), "With no program heard for 5 s, to everyone on the subnet (x.x.x.255)",
         fmt("%zu in 2 s, last to %s", off.n, off.lastDst.str().c_str()));
    w.aow.on = true;
    w.run(4000);
    must("program-back", implSince(w, w.now() - 1000, head).lastDst == w.aow.ip, "With the program back, to its computer again",
         implSince(w, w.now() - 1000, head).lastDst.str());

    // the simulator mode left on (it holds a tractor's GPS back from the program): an implement's positions still go out
    h = w.http("POST", "/api/settings", "simMode=1");
    w.run(3000);
    const ImplSeen sim = implSince(w, w.now() - 2000, head);
    must("sim-mode-not-used", h.code == 200 && sim.n >= 15, "With the simulator mode on, its positions still go to UDP 9990",
         fmt("HTTP %d, %zu in 2 s", h.code, sim.n));
    w.http("POST", "/api/settings", "simMode=0");

    // "Restore defaults" on the page keeps the role
    h = w.http("POST", "/api/settings", "defaults=1");
    must("defaults-keep-role", h.code == 200 && h.json["settings"]["role"].num() == 1, "Restore defaults keeps Implement (the role is not a page setting)",
         h.body.substr(0, 160));

    // back to Tractor
    engage(w, false);
    w.run(1000);
    h = w.http("POST", "/api/settings", "role=0");
    must("saved-tractor", h.code == 200 && h.json["settings"]["role"].num() == 0, "The page saves Tractor", h.body.substr(0, 120));
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 3; }, 6000);
    const uint32_t to9990 = w.netTo9990;
    w.run(8000);
    w.aow.sendSettings();
    w.run(1000);
    const uint64_t e1 = w.engagedMs;
    steerFor(w, 8, 8000);
    must("tractor-again", w.aio.dev.ip == IPAddress(192, 168, 5, 126) && !w.aow.heardPgn(126, w.now() - 3000).empty() && w.netTo9990 == to9990,
         "As Tractor again: IP .126, answers AgOpenWeb, nothing to UDP 9990", fmt("IP %s, %u to 9990", w.aio.dev.ip.str().c_str(), w.netTo9990 - to9990));
    must("steers-again", w.engagedMs - e1 > 5000, "Steers when asked", fmt("%llu ms", (unsigned long long)(w.engagedMs - e1)));
    // the tractor's classic sentence stays as AgOpenGPS knows it: no WORK field (the steer module's switch goes in PGN 253)
    w.sw.workClosed = true;
    w.http("POST", "/api/settings", "outputMode=1");
    w.run(2000);
    const std::string sent = w.status()["out"]["lines"][0].str();
    must("tractor-no-work-field", sent.compare(0, 3, "$PA") == 0 && sent.find(",W0*") == std::string::npos && sent.find(",W1*") == std::string::npos
         && sent.find(",0*") != std::string::npos && !w.status()["impl"].has("work"),
         "As Tractor its $PANDA / $PAOGI to the program has no WORK field, and the page shows none", sent);
    reportRules(w);
}

// The fastest the module turned the wheels (degrees a second) while it drove them from where they are to toDeg
static float stepTopSpeed(World& w, float toDeg)
{
    float top = 0;
    w.aow.setDeg = toDeg;
    w.watchers.push_back([&] { top = fmaxf(top, fabsf(w.tractor.moduleDps)); });
    w.runUntil([&] { return fabsf(w.tractor.wheelDeg - toDeg) < 0.3f; }, 4000);
    w.run(1000);
    w.watchers.pop_back();
    return top;
}

// The right step's top speed over the left one's: 8 deg each way from straight ahead
static float sideRatio(World& w)
{
    stepTopSpeed(w, 0);
    const float right = stepTopSpeed(w, 8);
    stepTopSpeed(w, 0);
    const float left = stepTopSpeed(w, -8);
    stepTopSpeed(w, 0);
    return left > 0 ? right / left : 0;
}

// The PWM the module reports (PGN 253) while it holds the set point at deg, the wheels not moving: the median of the last 0.5 s
static int heldPwm(World& w, float deg)
{
    w.aow.setDeg = deg;
    w.run(1500);
    std::vector<int> p;
    for (const auto& h : w.aow.heardPgn(253, w.now() - 500))
        if (h.data.size() > 12) p.push_back(h.data[12]);
    if (p.empty()) return -1;
    std::sort(p.begin(), p.end());
    return p[p.size() / 2];
}

SCENARIO(User::Careful, "careful-side-balance",
         "A single-rod cylinder (the wheels turn 1.5x faster to the right): AgOpenWeb sends the left / right balance its steer wizard found (PGN 251 bytes 10, 11)",
         allKits())
{
    for (int inverted = 0; inverted < 2; inverted++)
    {
        World w(kit);
        w.tractor.rightRateScale = 1.5f;
        if (inverted) { w.tractor.wiredBackwards = true; w.aow.sc.motorDir = true; }   // the motor wired the other way, Invert Motor on
        const std::string how = inverted ? " (motor wired the other way, Invert Motor on)" : "";
        const std::string k = inverted ? "-inverted" : "";
        w.startUp();
        w.aow.guide = false;
        w.aow.setDeg = 0;
        w.tractor.kmh = 3;
        engage(w, true);
        w.run(2000);
        const float before = sideRatio(w);
        note("ratio-before" + k, fmt("right / left top speed %.2f with no balance%s", before, how.c_str()));
        must("unbalanced" + k, before > 1.35f, "With no balance the right side turns about 1.5x faster (the bench works)" + how, fmt("%.2f", before));

        const size_t mark = w.aio.logMark();
        w.aow.sc.sideBalance = 33;                 // the right side at 67 %: what the wizard finds for 1.5x
        w.aow.send251();
        w.run(500);
        const float after = sideRatio(w);
        note("ratio-after" + k, fmt("right / left top speed %.2f with the right side at 67 %%%s", after, how.c_str()));
        must("balanced" + k, after > 0.88f && after < 1.12f, "With the balance the two sides turn alike (within 12 %)" + how, fmt("%.2f", after));
        tell("says-balance" + k, w.aio.logHas("Left / right balance from the program", mark), "Its Messages say the balance it took",
             logSince(w, mark, 240));
        const Json st = w.status();
        must("page-balance" + k, st["steerCfg"]["bal"].num() == 33 && st["steerCfg"]["minX"].num() == 0,
             "Its page shows the balance it uses", fmt("bal %g, minX %g", st["steerCfg"]["bal"].num(), st["steerCfg"]["minX"].num()));
        engage(w, false);
        w.run(1000);
        if (inverted) { reportRules(w); continue; }

        // out of range: kept at 50; AgOpenGPS's 0 puts both sides back the same
        const size_t mark2 = w.aio.logMark();
        w.aow.sc.sideBalance = 90;
        w.aow.sc.sideMinExtra = -80;
        w.aow.send251();
        w.run(500);
        const Json st2 = w.status();
        must("limited" + k, st2["steerCfg"]["bal"].num() == 50 && st2["steerCfg"]["minX"].num() == -50, "Values past 50 are kept at 50",
             fmt("bal %g, minX %g", st2["steerCfg"]["bal"].num(), st2["steerCfg"]["minX"].num()));
        tell("says-limited" + k, w.aio.logHas("(limited to 50)", mark2), "Says it limited them", logSince(w, mark2, 240));
        w.aow.sc.sideBalance = 0;
        w.aow.sc.sideMinExtra = 0;
        w.aow.send251();
        w.run(500);
        const Json st3 = w.status();
        must("back-to-same" + k, st3["steerCfg"]["bal"].num() == 0 && st3["steerCfg"]["minX"].num() == 0 && w.aio.logHas("both sides the same", mark2),
             "PGN 251 with 0 in bytes 10 and 11 (AgOpenGPS) puts both sides back the same", logSince(w, mark2, 200));
        reportRules(w);
    }
}

SCENARIO(User::Careful, "careful-side-min-to-move",
         "A valve that needs more PWM to start to the left: AgOpenWeb sends the left side's extra Min To Move (PGN 251 byte 11)",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.tractor.deadPwm = 255;                       // the wheels stay where they are: the PWM held is the module's own
    w.startUp();
    w.aow.guide = false;
    w.aow.setDeg = 0;
    w.tractor.kmh = 3;
    engage(w, true);
    w.run(2000);
    const int right0 = heldPwm(w, 0.5f), left0 = heldPwm(w, -0.5f);
    note("same", fmt("0.5 deg off: PWM %d to the right, %d to the left (Min To Move %d)", right0, left0, w.aow.ss.minPwm));
    must("same-both-sides", right0 > 0 && abs(right0 - left0) <= 1, "With no extra both sides get the same PWM", fmt("%d / %d", right0, left0));

    w.aow.sc.sideMinExtra = -10;                   // the left side's Min To Move 10 higher
    w.aow.send251();
    w.run(500);
    const int right1 = heldPwm(w, 0.5f), left1 = heldPwm(w, -0.5f);
    note("left-extra", fmt("0.5 deg off: PWM %d to the right, %d to the left", right1, left1));
    must("right-unchanged", abs(right1 - right0) <= 1, "The right side's PWM is as before", fmt("%d, was %d", right1, right0));
    must("left-plus-10", abs(left1 - (left0 + 10)) <= 2, "The left side's PWM is 10 more (its own Min To Move)", fmt("%d, was %d", left1, left0));
    // far off (the wheels held, so the module soon lets go: "the wheels did not follow"): the most it drove meanwhile
    const uint64_t t0 = w.now();
    w.aow.setDeg = -12.0f;
    w.run(1500);
    int leftFar = 0;
    for (const auto& h : w.aow.heardPgn(253, t0))
        if (h.data.size() > 12) leftFar = std::max(leftFar, (int)h.data[12]);
    must("max-limit", leftFar > 0 && leftFar <= w.aow.ss.highPwm, "Never above the Max Limit", fmt("PWM up to %d at 12 deg off, Max Limit %d", leftFar, w.aow.ss.highPwm));
    engage(w, false);
    w.run(1000);
    w.ruleRightWay = false;                        // wheels that cannot move: the push is not judged
    reportRules(w);
}

SCENARIO(User::Careful, "careful-side-min-soft-start",
         "The left side's extra Min To Move with the soft start on: the output rises from that side's Min To Move, not the setting's",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.tractor.deadPwm = 255;                       // the wheels stay where they are: the PWM read is the module's own
    w.startUp();
    const Http h = w.http("POST", "/api/settings", "softStartX10ms=100");
    must("soft-start-on", h.code == 200, "(bench) the page takes a 1 s soft start", fmt("HTTP %d %s", h.code, h.body.substr(0, 80).c_str()));
    w.aow.guide = false;
    w.aow.sc.sideMinExtra = -10;                   // the left side's Min To Move 10 higher
    w.aow.send251();
    w.aow.setDeg = -0.5f;                          // a little to the left
    w.tractor.kmh = 3;
    w.run(500);
    const int leftMin = w.aow.ss.minPwm + 10;
    const uint64_t t0 = w.now();
    engage(w, true);
    w.run(1000);                                   // the soft start's whole time
    int lowest = 999, n = 0;
    for (const auto& p : w.aow.heardPgn(253, t0))
        if (p.data.size() > 12 && p.data[12] > 0) { lowest = std::min(lowest, (int)p.data[12]); n++; }
    note("ramp", fmt("%d outputs in the soft start, the lowest PWM %d; the left side's Min To Move %d (the setting %d)",
                     n, lowest, leftMin, w.aow.ss.minPwm));
    must("ramp-from-side-min", n > 0 && lowest >= leftMin,
         "In the soft start the left side never gets less than its own Min To Move, so the wheels move from the first push",
         fmt("lowest PWM %d, the left side's Min To Move %d", n ? lowest : -1, leftMin));
    engage(w, false);
    w.run(1000);
    w.ruleRightWay = false;                        // wheels that cannot move: the push is not judged
    reportRules(w);
}

// ---------------------------------------------------------------- the board LEDs (firmware zLeds.ino, README "LEDs")
// The three two-colour LEDs: red pin, green pin (firmware v4.5_AiO_WEB.ino)
struct LedPins { uint8_t red, green; const char* name; };
static const LedPins LED_PWR = { 5, 6, "PWR/ETH" }, LED_GPS = { 9, 10, "GPS" }, LED_STEER = { 11, 12, "STEER" };
enum : unsigned { SEEN_OFF = 1, SEEN_RED = 2, SEEN_GREEN = 4, SEEN_BOTH = 8 };

// What an LED showed over ms of pretend time, looked at every 10 ms: the colours seen (SEEN_*)
static unsigned ledSeen(World& w, const LedPins& p, uint32_t ms)
{
    unsigned seen = 0;
    for (uint32_t t = 0; t < ms; t += 10)
    {
        w.run(10);
        const bool r = w.aio.dev.level[p.red] != 0, g = w.aio.dev.level[p.green] != 0;
        seen |= (r && g) ? SEEN_BOTH : r ? SEEN_RED : g ? SEEN_GREEN : SEEN_OFF;
    }
    return seen;
}

static std::string seenText(const LedPins& p, unsigned seen)
{
    std::string s = std::string(p.name) + ":";
    if (seen & SEEN_OFF)   s += " off";
    if (seen & SEEN_RED)   s += " red";
    if (seen & SEEN_GREEN) s += " green";
    if (seen & SEEN_BOTH)  s += " both";
    return s;
}

SCENARIO(User::Careful, "careful-led-mode",
         "Settings > Board LEDs: the AiO 26 meanings by default, the old ones (AiO v4) chosen, kept through a restart, back with Restore defaults",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    const bool dual = w.ki.gnss == Gnss::UM982;    // a UM982 with two antennas: the heading from them; an F9P: from the IMU
    Http h = w.http("GET", "/api/settings");
    must("default-v26", h.jsonOk && h.json["settings"]["ledMode"].num() == 0, "A new module has the AiO 26 meanings (ledMode 0)",
         h.body.substr(0, 120));

    // the AiO 26 meanings: AgOpenWeb talking = green, RTK fixed = green (a dark flick with corrections), ready = orange
    unsigned pwr = ledSeen(w, LED_PWR, 1500), gps = ledSeen(w, LED_GPS, 1500), steer = ledSeen(w, LED_STEER, 1500);
    must("v26-pwr", pwr == SEEN_GREEN, "AiO 26: PWR/ETH green with AgOpenWeb talking", seenText(LED_PWR, pwr));
    must("v26-gps", (gps & SEEN_GREEN) && !(gps & (SEEN_RED | SEEN_BOTH)), "AiO 26: GPS green with RTK fixed", seenText(LED_GPS, gps));
    must("v26-steer", (steer & SEEN_RED) && (steer & SEEN_GREEN), "AiO 26: STEER orange (red and green in turn) while ready, autosteer off",
         seenText(LED_STEER, steer));

    // the old meanings, chosen on the page: applied at once, in their own place in the EEPROM
    const size_t mark = w.aio.logMark();
    h = w.http("POST", "/api/settings", "ledMode=1");
    must("saved-old", h.code == 200 && h.json["settings"]["ledMode"].num() == 1, "The page saves the old meanings (ledMode 1)",
         fmt("HTTP %d %s", h.code, h.body.substr(0, 120).c_str()));
    const uint8_t* e = w.aio.dev.eeprom.data();
    must("eeprom-256", e[256] == 0x44 && e[257] == 0x4C && e[258] == 1 && e[259] == (1 ^ 0xA5),
         "Saved in its own record at EEPROM 256 (magic, mode, check)", fmt("%02X %02X %02X %02X", e[256], e[257], e[258], e[259]));
    w.run(60);                                     // one LED tick (50 ms, zLeds.ino) and a little
    steer = ledSeen(w, LED_STEER, 600);            // AiO 26 orange would show green within 500 ms
    must("old-at-once", steer == SEEN_RED, "Old: within one LED tick of Save, STEER is the old steady red", seenText(LED_STEER, steer));
    must("says-old", w.aio.logHas("[web] Board LEDs: the old meanings", mark), "Its Messages say the LEDs now have the old meanings",
         w.aio.logLine("Board LEDs", mark));
    pwr = ledSeen(w, LED_PWR, 1500);
    gps = ledSeen(w, LED_GPS, 1500);
    steer = ledSeen(w, LED_STEER, 1500);
    must("old-pwr", pwr == SEEN_GREEN, "Old: PWR/ETH green with the cable in", seenText(LED_PWR, pwr));
    if (dual) must("old-gps-dual", gps == SEEN_GREEN, "Old: GPS green, steady, with the heading from two antennas (no flick)", seenText(LED_GPS, gps));
    else      must("old-gps-imu", gps == SEEN_RED, "Old: GPS red, steady, with one antenna and the heading from the IMU", seenText(LED_GPS, gps));
    must("old-steer-off", steer == SEEN_RED, "Old: STEER red, steady, with autosteer off (no orange)", seenText(LED_STEER, steer));

    steerFor(w, 8, 3000);                          // AgOpenWeb steers
    steer = ledSeen(w, LED_STEER, 1000);
    must("old-steer-on", w.engaged() && steer == SEEN_GREEN, "Old: STEER green while steering", seenText(LED_STEER, steer));
    engage(w, false);
    w.run(1000);
    steer = ledSeen(w, LED_STEER, 1000);
    must("old-steer-back", steer == SEEN_RED, "Old: STEER red again when AgOpenWeb disengages", seenText(LED_STEER, steer));
    w.tractor.kmh = 0;

    // no heading from two antennas and no IMU: the GPS LED blinks red
    w.rx.hpr = false;
    w.imu.on = false;
    w.run(3000);
    gps = ledSeen(w, LED_GPS, 1500);
    must("old-gps-no-imu", gps == (SEEN_RED | SEEN_OFF), "Old: GPS blinks red with no heading from two antennas and no IMU", seenText(LED_GPS, gps));
    w.rx.hpr = true;
    w.imu.on = true;
    w.run(3000);

    // two antennas and no IMU: green, with the red blinking over it with each GGA (both chips on, as the old code)
    if (dual)
    {
        w.imu.on = false;
        w.run(3000);
        gps = ledSeen(w, LED_GPS, 1500);
        must("old-gps-dual-no-imu", gps == (SEEN_GREEN | SEEN_BOTH), "Old: GPS green with red blinking over it, two antennas and no IMU",
             seenText(LED_GPS, gps));
        w.imu.on = true;
        w.run(3000);
    }

    // AgOpenWeb closed: the old PWR/ETH says only the cable (AiO 26: orange)
    w.aow.on = false;
    w.run(6000);
    pwr = ledSeen(w, LED_PWR, 1500);
    must("old-pwr-no-program", pwr == SEEN_GREEN, "Old: PWR/ETH stays green with AgOpenWeb closed (the cable is in)", seenText(LED_PWR, pwr));
    w.aow.on = true;
    w.run(3000);

    // kept through a restart, and said at start-up
    const size_t bootMark = w.aio.logMark();
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    w.run(8000);
    h = w.http("GET", "/api/settings");
    must("kept", w.aio.boots == 2 && h.json["settings"]["ledMode"].num() == 1, "Kept through a restart", fmt("%u starts, ledMode %g", w.aio.boots, h.json["settings"]["ledMode"].num()));
    must("says-at-start", w.aio.logHas("[boot] Board LEDs: the old meanings", bootMark), "Its Messages say at start-up that the LEDs have the old meanings",
         w.aio.logLine("Board LEDs", bootMark));
    steer = ledSeen(w, LED_STEER, 1500);
    must("kept-leds", steer == SEEN_RED, "After the restart STEER is still the old steady red with autosteer off", seenText(LED_STEER, steer));

    // a wrong value is refused and changes nothing
    h = w.http("POST", "/api/settings", "ledMode=2");
    const Http after = w.http("GET", "/api/settings");
    must("bad-value", h.code == 400 && after.json["settings"]["ledMode"].num() == 1, "ledMode 2 is refused, the old meanings stay",
         fmt("HTTP %d, ledMode %g", h.code, after.json["settings"]["ledMode"].num()));

    // Restore defaults: the AiO 26 meanings again (a wrong ledMode sent with it is not looked at)
    h = w.http("POST", "/api/settings", "defaults=1&ledMode=9");
    must("defaults-v26", h.code == 200 && h.json["settings"]["ledMode"].num() == 0, "Restore defaults puts the AiO 26 meanings back, whatever ledMode comes with it",
         fmt("HTTP %d %s", h.code, h.body.substr(0, 120).c_str()));
    steer = ledSeen(w, LED_STEER, 1500);
    must("defaults-leds", (steer & SEEN_RED) && (steer & SEEN_GREEN), "... and STEER is orange (red and green in turn) at once", seenText(LED_STEER, steer));
    reportRules(w);
}

// ---------------------------------------------------------------- a radio base's corrections shared on the network
// (firmware README "Radio corrections for an implement's GPS")
// The CRC-24Q again after a scenario changed bytes of a message
static void rtcmSeal(std::vector<uint8_t>& m)
{
    uint32_t c = 0;
    for (size_t i = 0; i + 3 < m.size(); i++)
    {
        c ^= (uint32_t)m[i] << 16;
        for (int k = 0; k < 8; k++) { c <<= 1; if (c & 0x1000000u) c ^= 0x1864CFBu; }
    }
    c &= 0xFFFFFFu;
    m[m.size() - 3] = (uint8_t)(c >> 16); m[m.size() - 2] = (uint8_t)(c >> 8); m[m.size() - 1] = (uint8_t)c;
}

// One second of a base station: 1005, MSM4 of four constellations and 1230 (about 600 bytes). With faults: bytes that are
// not RTCM before them, a D3 with wrong reserved bits, a message damaged on the radio (a byte changed) that holds what
// looks like the start of a short message, and after it a false start with a long length (500 bytes, more than the rest
// of the second): the messages behind it must not wait for the next second
struct BaseSecond { std::vector<uint8_t> bytes; std::vector<std::vector<uint8_t>> good; std::vector<uint8_t> damaged; };
static BaseSecond baseSecond(uint32_t n, bool faults)
{
    static const uint16_t types[] = { 1005, 1074, 1084, 1094, 1124, 1230 };
    static const uint16_t lens[]  = { 19, 150, 120, 140, 130, 8 };
    BaseSecond b;
    if (faults) b.bytes = { 0x00, 0x7E, 0xD3, 0x55, 0x12 };
    for (int i = 0; i < 6; i++)
    {
        const std::vector<uint8_t> m = rtcmMsg(types[i], lens[i], n * 31 + (uint32_t)i);
        b.good.push_back(m);
        b.bytes.insert(b.bytes.end(), m.begin(), m.end());
        if (faults && i == 2)
        {
            b.damaged = rtcmMsg(1077, 80, n * 31 + 17);
            b.damaged[40] = 0xD3; b.damaged[41] = 0x00; b.damaged[42] = 0x05;    // a "message" of 5 bytes inside it
            b.damaged[60] ^= 0x10;                                               // and a byte changed on the radio
            b.bytes.insert(b.bytes.end(), b.damaged.begin(), b.damaged.end());
            const uint8_t falseStart[] = { 0xD3, 0x01, 0xF4 };
            b.bytes.insert(b.bytes.end(), falseStart, falseStart + 3);
        }
    }
    return b;
}

SCENARIO(User::Careful, "careful-radio-shared", "A radio base's corrections arrive on the tractor module's XBee: they also go on the network for the seed drill's GPS, but not while NTRIP arrives too",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    std::vector<std::vector<uint8_t>> sent, damaged;   // the good messages the radio brought; the damaged ones
    uint32_t radioBytes = 0, burst = 0;
    bool radioOn = true;
    w.watchers.push_back([&] {
        if (!radioOn || w.now() % 1000 != 0) return;
        const BaseSecond b = baseSecond(burst++, true);
        sent.insert(sent.end(), b.good.begin(), b.good.end());
        damaged.push_back(b.damaged);
        radioBytes += (uint32_t)b.bytes.size();
        w.radioWire.insert(w.radioWire.end(), b.bytes.begin(), b.bytes.end());
    });
    const size_t mark = w.aio.logMark();
    const uint32_t rx0 = w.rx.bytesFromModule;
    w.run(10500);
    size_t same = 0, toAll = 0;
    bool damagedOut = false;
    for (size_t i = 0; i < w.to2233.size(); i++)
    {
        const fake::UdpPacket& p = w.to2233[i];
        if (i < sent.size() && p.data == sent[i]) same++;
        if (p.dst == IPAddress(192, 168, 5, 255) && p.srcPort == 2233) toAll++;
        for (const auto& d : damaged) if (p.data == d) damagedOut = true;
    }
    const size_t n = w.to2233.size();
    must("shared", n == sent.size() && same == n, "Every whole message from the radio also goes on the network, once and as it came, one per datagram",
         fmt("%zu datagrams for %zu messages, %zu the same", n, sent.size(), same));
    must("to-everyone-2233", n > 0 && toAll == n, "... to everyone on the subnet, UDP 2233, from its own port 2233 (an implement's GPS takes them as it takes NTRIP)",
         n ? fmt("the first to %s:%u from port %u", w.to2233[0].dst.str().c_str(), w.to2233[0].dstPort, w.to2233[0].srcPort) : std::string("none"));
    must("damaged-not-shared", !damagedOut && n == same, "A message damaged on the radio (bad checksum) and bytes that are not RTCM are not passed on");
    must("receiver-gets-radio", w.rx.bytesFromModule - rx0 >= radioBytes, "Its own receiver still gets everything from the radio, as before",
         fmt("%u bytes to the receiver, %u from the radio", w.rx.bytesFromModule - rx0, radioBytes));
    Json st = w.status();
    must("page-shared", st["net"]["share"].str() == "on" && st["net"]["shareOk"].num() == (double)n, "The page says they are shared, with the count",
         fmt("share \"%s\", %g messages", st["net"]["share"].str().c_str(), st["net"]["shareOk"].num()));
    tell("says-shared", w.aio.logHas("corrections shared on the network for an implement's GPS", mark), "Its Messages say the radio's corrections are shared on the network",
         w.aio.logLine("shared on the network", mark));

    // the network gives the module its own datagrams back: never a second time to its receiver, nor counted as NTRIP
    size_t back = w.to2233.size();
    bool echo = true;
    w.watchers.push_back([&] {
        if (!echo) return;
        auto it = w.aio.dev.udpIn.find(2233);
        for (; back < w.to2233.size(); back++)
            if (it != w.aio.dev.udpIn.end() && it->second.size() < 64) it->second.push_back(w.to2233[back]);
    });
    const size_t echoMark = w.aio.logMark();
    const uint32_t echoRx0 = w.rx.bytesFromModule, echoRadio0 = radioBytes;
    w.run(3000);
    echo = false;
    st = w.status();
    must("own-not-taken", st["net"]["rtcmOk"].num() == 0 && st["net"]["rtcm"].num() == 0 && w.rx.bytesFromModule - echoRx0 < (radioBytes - echoRadio0) + 400,
         "Its own datagrams given back by the network are dropped: not counted as NTRIP, not written to the receiver twice",
         fmt("NTRIP messages %g; %u bytes to the receiver for %u from the radio", st["net"]["rtcmOk"].num(), w.rx.bytesFromModule - echoRx0, radioBytes - echoRadio0));
    must("own-no-two-bases", !w.aio.logHas("two bases", echoMark) && st["net"]["share"].str() == "on", "... and do not stop the sharing as a second source",
         w.aio.logLine("two bases", echoMark));

    // something else on the network sends to UDP 2233 datagrams with no RTCM message in them: the sharing goes on
    const std::vector<uint8_t> junk = { 'h', 'e', 'l', 'l', 'o', 0x00, 0x7E };
    bool junkOn = true;
    w.watchers.push_back([&] { if (junkOn && w.now() % 200 == 0) w.aow.send(junk, 2233); });
    const size_t junkAt = w.to2233.size();
    w.run(4000);
    junkOn = false;
    st = w.status();
    must("junk-not-ntrip", w.to2233.size() >= junkAt + 18 && st["net"]["share"].str() == "on" && st["net"]["twoSources"].num() == 0,
         "Datagrams to UDP 2233 with no RTCM message in them do not stop the sharing (only NTRIP's messages do)",
         fmt("%zu shared in 4 s; share \"%s\"", w.to2233.size() - junkAt, st["net"]["share"].str().c_str()));
    w.run(5500);                               // that sender gone for 5 s

    // AgOpenWeb's NTRIP left on as well: the receivers would get two bases. Not shared then, and said
    // (its first datagram starts with a false start with a long length: the good messages behind it still count)
    const std::vector<uint8_t> ntrip = rtcmMsg(1005, 19, 999);
    std::vector<uint8_t> ntripFirst = { 0xD3, 0x01, 0xF4 };
    ntripFirst.insert(ntripFirst.end(), ntrip.begin(), ntrip.end());
    bool ntripOn = true, ntripFirstSent = false;
    w.watchers.push_back([&] {
        if (!ntripOn || w.now() % 200 != 0) return;
        w.aow.send(ntripFirstSent ? ntrip : ntripFirst, 2233);
        ntripFirstSent = true;
    });
    const size_t heldMark = w.aio.logMark();
    w.run(2500);
    const size_t at = w.to2233.size();
    w.run(3000);
    st = w.status();
    must("held-with-ntrip", w.to2233.size() == at && st["net"]["share"].str() == "held" && st["net"]["twoSources"].num() == 1,
         "While NTRIP from the program arrives too, the radio's are not shared (the seed drill's receiver would get two bases), and the page says so",
         fmt("%zu shared in 3 s; share \"%s\"; radio %g ok %g bad %g; ntrip ok %g", w.to2233.size() - at, st["net"]["share"].str().c_str(),
             st["net"]["radio"].num(), st["net"]["radioOk"].num(), st["net"]["radioBad"].num(), st["net"]["rtcmOk"].num()));
    tell("says-two-bases", w.aio.logHas("two bases", heldMark) && w.aio.logHas("switch NTRIP off", heldMark),
         "Its Messages say: corrections from the radio and from the network at once, switch NTRIP off in AgOpenWeb", w.aio.logLine("two bases", heldMark));
    ntripOn = false;
    w.run(7000);
    st = w.status();
    must("shared-again", w.to2233.size() >= at + 6 && st["net"]["share"].str() == "on", "Shared again once NTRIP has stopped for 5 s",
         fmt("%zu shared since; share \"%s\"", w.to2233.size() - at, st["net"]["share"].str().c_str()));
    radioOn = false;
    w.run(1000);

    // a good long message that holds, in its payload, bytes that look like a whole good short message: the long one goes
    // on whole, and those bytes never alone
    std::vector<uint8_t> outer = rtcmMsg(1077, 120, 4321);
    const std::vector<uint8_t> inner = rtcmMsg(1005, 19, 1234);
    std::copy(inner.begin(), inner.end(), outer.begin() + 3 + 30);
    rtcmSeal(outer);
    const std::vector<uint8_t> after = rtcmMsg(1230, 8, 77);
    std::vector<uint8_t> empty = { 0xD3, 0x00, 0x00, 0, 0, 0 };     // a good checksum on no message at all
    rtcmSeal(empty);
    const size_t nestAt = w.to2233.size();
    w.radioWire.insert(w.radioWire.end(), outer.begin(), outer.end());
    for (int k = 0; k < 20; k++) w.radioWire.insert(w.radioWire.end(), empty.begin(), empty.end());
    w.radioWire.insert(w.radioWire.end(), after.begin(), after.end());
    w.run(500);
    const size_t nn = w.to2233.size() - nestAt;
    must("long-message-whole", nn == 2 && w.to2233[nestAt].data == outer && w.to2233[nestAt + 1].data == after,
         "A good message whose bytes inside look like a short message goes on whole (not those bytes in its place); frames with no message number are not shared",
         fmt("%zu datagrams: %s", nn, nn ? (w.to2233[nestAt].data == outer ? "the long message first" : w.to2233[nestAt].data == inner ? "the bytes inside it first" : "something else first") : "none"));

    // a false start with a long length, one good message behind it, then the radio silent for 3 s: that message is not
    // lost (it goes on when the radio talks again, the false start dropped)
    const uint8_t falseStart[] = { 0xD3, 0x01, 0xF4 };
    const std::vector<uint8_t> lone = rtcmMsg(1230, 8, 88), next = rtcmMsg(1005, 19, 89);
    const size_t gapAt = w.to2233.size();
    w.radioWire.insert(w.radioWire.end(), falseStart, falseStart + 3);
    w.radioWire.insert(w.radioWire.end(), lone.begin(), lone.end());
    w.run(3000);
    w.radioWire.insert(w.radioWire.end(), next.begin(), next.end());
    w.run(500);
    const size_t gn = w.to2233.size() - gapAt;
    must("held-not-lost", gn == 2 && w.to2233[gapAt].data == lone && w.to2233[gapAt + 1].data == next,
         "A good message held behind a false start is not lost when the radio goes silent: it goes on when the radio talks again",
         fmt("%zu datagrams", gn));

    // a false start, a good message, some noise, another good message: both go on at once (no wait for the length)
    const std::vector<uint8_t> m1 = rtcmMsg(1074, 60, 90), m2 = rtcmMsg(1084, 50, 91), bits = { 0x55, 0x00, 0x7E, 0x55 };
    const size_t twoAt = w.to2233.size();
    w.radioWire.insert(w.radioWire.end(), falseStart, falseStart + 3);
    w.radioWire.insert(w.radioWire.end(), m1.begin(), m1.end());
    w.radioWire.insert(w.radioWire.end(), bits.begin(), bits.end());
    w.radioWire.insert(w.radioWire.end(), m2.begin(), m2.end());
    w.run(300);
    const size_t tn = w.to2233.size() - twoAt;
    must("two-behind-false-start", tn == 2 && w.to2233[twoAt].data == m1 && w.to2233[twoAt + 1].data == m2,
         "Two good messages behind a false start, with noise between them, go on at once and in order",
         fmt("%zu datagrams in 300 ms", tn));

    // noise on the radio (no good message) while NTRIP arrives: no second base
    w.run(5500);                               // 5 s after the last good message from the radio
    const std::vector<uint8_t> noise(90, 0x55);
    bool noiseOn = true;
    ntripOn = true;
    w.watchers.push_back([&] { if (noiseOn && w.now() % 200 == 0) w.radioWire.insert(w.radioWire.end(), noise.begin(), noise.end()); });
    const size_t noiseMark = w.aio.logMark();
    w.run(4000);
    st = w.status();
    must("noise-no-two-bases", st["net"]["twoSources"].num() == 0 && st["net"]["share"].str() != "held" && !w.aio.logHas("two bases", noiseMark),
         "Noise on the radio with no good message, while NTRIP arrives, is no second base: no warning",
         fmt("twoSources %g, share \"%s\"; %s", st["net"]["twoSources"].num(), st["net"]["share"].str().c_str(), w.aio.logLine("two bases", noiseMark).c_str()));
    noiseOn = false;
    ntripOn = false;
    w.run(1000);
    reportRules(w);
}

SCENARIO(User::Careful, "careful-radio-to-implement", "The seed drill's GPS (Module role: Implement) gets the radio corrections the tractor's module shares: to its receiver, and its positions never go to the tractor's module",
         { Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    w.http("POST", "/api/settings", "role=1");
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    w.run(4000);
    must("implement", w.status()["impl"]["on"].num() == 1, "Runs as an implement's GPS after the restart");
    w.aow.on = false;                          // AgOpenWeb closed (its NTRIP off): no program heard after 5 s
    w.run(6000);
    // the tractor's module (192.168.5.126) shares its radio's: each message a datagram from its port 2233 to everyone
    std::vector<uint8_t> last;
    uint32_t bytes = 0, k = 0;
    bool tractorShares = true;
    w.watchers.push_back([&] {
        if (!tractorShares || w.now() % 1000 != 0) return;
        const BaseSecond b = baseSecond(k++, false);
        auto it = w.aio.dev.udpIn.find(2233);
        for (const auto& m : b.good)
        {
            fake::UdpPacket p;
            p.us = fake::clockUs;
            p.src = IPAddress(192, 168, 5, 126);
            p.srcPort = 2233;
            p.dst = IPAddress(192, 168, 5, 255);
            p.dstPort = 2233;
            p.data = m;
            if (it != w.aio.dev.udpIn.end() && it->second.size() < 64) it->second.push_back(p);
            bytes += (uint32_t)m.size();
            last = m;
        }
    });
    const size_t mark = w.aio.logMark();
    const uint32_t rx0 = w.rx.bytesFromModule;
    w.run(6000);
    const Json st = w.status();
    must("to-receiver", bytes > 0 && w.rx.bytesFromModule - rx0 >= bytes && w.rx.fromModule.find(std::string(last.begin(), last.end())) != std::string::npos,
         "The tractor module's radio corrections reach its receiver", fmt("%u bytes to the receiver, %u shared", w.rx.bytesFromModule - rx0, bytes));
    must("page-from-tractor", st["net"]["rtcm"].num() == 1 && st["net"]["rtcmByModule"].num() == 1 && st["net"]["rtcmFrom"].str() == "192.168.5.126",
         "The page says they come from the tractor's module (its radio's), not from the program",
         fmt("arriving %g, by a module %g, from %s", st["net"]["rtcm"].num(), st["net"]["rtcmByModule"].num(), st["net"]["rtcmFrom"].str().c_str()));
    tell("says-from-tractor", w.aio.logHas("from the tractor's module at 192.168.5.126", mark), "Its Messages say where the corrections come from",
         w.aio.logLine("RTCM corrections arriving", mark));
    const ImplSeen s = implSince(w, w.now() - 2000, "$PANDA,");
    must("positions-not-to-tractor", s.n >= 15 && s.lastDst == IPAddress(192, 168, 5, 255),
         "Its positions still go to everyone (no program heard), never to the tractor's module as if it were the program",
         fmt("%zu in 2 s, the last to %s", s.n, s.lastDst.str().c_str()));
    // something else sends datagrams with no RTCM message to UDP 2233: the sender named stays the tractor's module
    auto inject = [&](IPAddress src, uint16_t port, const std::vector<uint8_t>& data) {
        auto it = w.aio.dev.udpIn.find(2233);
        fake::UdpPacket p;
        p.us = fake::clockUs; p.src = src; p.srcPort = port; p.dst = IPAddress(192, 168, 5, 255); p.dstPort = 2233; p.data = data;
        if (it != w.aio.dev.udpIn.end() && it->second.size() < 64) it->second.push_back(p);
    };
    const std::vector<uint8_t> junk = { 'h', 'e', 'l', 'l', 'o', 0x00, 0x7E };
    bool junkOn = true;
    w.watchers.push_back([&] { if (junkOn && w.now() % 250 == 0) inject(IPAddress(192, 168, 5, 77), 5000, junk); });
    w.run(3000);
    junkOn = false;
    Json sj = w.status();
    must("junk-keeps-sender", sj["net"]["rtcmFrom"].str() == "192.168.5.126" && sj["net"]["rtcmByModule"].num() == 1,
         "Datagrams to UDP 2233 with no RTCM message in them do not take the name of the sender of the corrections",
         fmt("from %s, by a module %g", sj["net"]["rtcmFrom"].str().c_str(), sj["net"]["rtcmByModule"].num()));
    // the tractor's module stops and the program's NTRIP comes at once (no 5 s gap): the Messages say the new sender
    tractorShares = false;
    bool progNtrip = true;
    uint32_t pn = 0;
    w.watchers.push_back([&] {                 // each message split in two datagrams (none holds a whole message)
        if (!progNtrip || w.now() % 200 != 0) return;
        const std::vector<uint8_t> m = rtcmMsg(1074, 150, 500 + pn++);
        inject(IPAddress(192, 168, 5, 10), 50000, std::vector<uint8_t>(m.begin(), m.begin() + 80));
        inject(IPAddress(192, 168, 5, 10), 50000, std::vector<uint8_t>(m.begin() + 80, m.end()));
    });
    const size_t senderMark = w.aio.logMark();
    w.run(7000);
    progNtrip = false;
    sj = w.status();
    tell("says-new-sender", w.aio.logHas("now coming from", senderMark) && w.aio.logHas("192.168.5.10", senderMark) && sj["net"]["rtcmByModule"].num() == 0,
         "When the program's NTRIP takes over while corrections go on arriving, the Messages say the new sender",
         w.aio.logLine("now coming from", senderMark));
    // no messages for 6 s while junk still comes: no sender named
    junkOn = true;
    w.run(6000);
    junkOn = false;
    sj = w.status();
    must("no-stale-sender", sj["net"]["rtcmFrom"].str().empty(), "With no RTCM message for 5 s the page names no sender, even while junk still arrives",
         fmt("from \"%s\"", sj["net"]["rtcmFrom"].str().c_str()));
    // a radio on the implement's own module: an implement's GPS puts nothing on the network but its positions
    const size_t out0 = w.to2233.size();
    for (uint32_t i = 0; i < 3; i++)
    {
        const BaseSecond b = baseSecond(100 + i, false);
        w.radioWire.insert(w.radioWire.end(), b.bytes.begin(), b.bytes.end());
    }
    w.run(2000);
    must("implement-shares-nothing", w.to2233.size() == out0, "Corrections on its own radio are not put on the network",
         fmt("%zu datagrams to UDP 2233", w.to2233.size() - out0));
    reportRules(w);
}

// ---------------------------------------------------------------- the receiver bridge (zRxPass.ino)
// u-center on a PC talks to the receiver through the module, to install new firmware in it without opening the box:
// plain TCP on 2218, RFC 2217 (a COM port program on the PC, the speed follows the update) on 2217.
static const uint8_t T_IAC = 255, T_SB = 250, T_SE = 240, T_WILL = 251, T_DO = 253, T_COMPORT = 44;

static void pcSend(fake::TcpConn* c, const std::vector<uint8_t>& b) { for (uint8_t x : b) c->toModule.push_back(x); }
// a GET from another device on the network (192.168.5.<last>), as World::http's from the tablet
static Http httpFrom(World& w, uint8_t last, const std::string& path)
{
    auto& d = w.aio.dev;
    d.conns.push_back(std::make_unique<fake::TcpConn>());
    fake::TcpConn* c = d.conns.back().get();
    c->peer[3] = last;
    const std::string r = "GET " + path + " HTTP/1.1\r\nHost: 192.168.5.126\r\nConnection: close\r\n\r\n";
    for (char ch : r) c->toModule.push_back((uint8_t)ch);
    if (d.webListening) d.listenQueue.push_back(c);
    w.runUntil([&] { return c->moduleClosed; }, 2000);
    c->browserClosed = true;
    Http h;
    if (c->fromModule.compare(0, 5, "HTTP/") == 0) h.code = atoi(c->fromModule.c_str() + 9);
    return h;
}

static bool hasBytes(const std::string& hay, const std::vector<uint8_t>& b)
{
    return !b.empty() && hay.find(std::string(b.begin(), b.end())) != std::string::npos;
}

SCENARIO(User::Careful, "careful-receiver-bridge", "Installs new receiver firmware over the network: parks, starts the bridge on the page, u-center connects (plain TCP, then a COM port program with RFC 2217), then Stop",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    auto& d = w.aio.dev;
    const std::string start = "act=start&port=0&baud=460800";

    // refused while steering (at a crawl, 0.5 km/h: not "moving", so only the steering refuses), and while moving
    steerFor(w, 0.5f, 2000);
    Http h = w.http("POST", "/api/rxpass", start);
    must("refused-steering", h.code == 409 && h.body.find("autosteer is engaged") != std::string::npos && !w.aio.dev.tcpListening(2218),
         "Refused while autosteer steers, even at a crawl", fmt("HTTP %d %s", h.code, h.body.substr(0, 90).c_str()));
    engage(w, false);
    w.tractor.kmh = 8;
    w.run(1500);
    h = w.http("POST", "/api/rxpass", start);
    must("refused-moving", h.code == 409 && h.body.find("moving") != std::string::npos, "Refused while the tractor moves (8 km/h, autosteer off)",
         fmt("HTTP %d %s", h.code, h.body.substr(0, 90).c_str()));
    w.tractor.kmh = 0;
    w.run(2500);
    if (w.http("POST", "/api/imu", "act=calib").code == 200)   // a kit with a TM171: its gyro calibration runs in the loop
    {
        h = w.http("POST", "/api/rxpass", start);
        must("refused-calibration", h.code == 409 && h.body.find("TM171 calibration") != std::string::npos && !d.tcpListening(2218),
             "Refused while a TM171 gyro calibration runs (the bridge would take its loop)", fmt("HTTP %d %s", h.code, h.body.substr(0, 90).c_str()));
        const auto busy = [&] { const std::string c = w.status()["tm"]["calib"].str(); return c == "starting" || c == "running" || c == "finishing"; };
        for (int k = 0; k < 60 && busy(); k++) w.run(1000);
    }
    Json g = w.http("GET", "/api/rxpass").json;
    must("can-parked", g["on"].num() == 0 && g["why"].str().empty(), "Parked with autosteer off: the page may start it", g["why"].str());

    h = w.http("POST", "/api/rxpass", "act=start&baud=460800");
    must("port-needed", h.code == 400 && !d.tcpListening(2218), "A Start without the port (GPS or GPS2) is refused, not taken as GPS", fmt("HTTP %d", h.code));
    h = w.http("GET", "/goform/setPortConfig?portNum=17&baudRate=9600&portEnable=1&listenEnable=1");
    must("ublox-speed-off", h.code == 409, "u-blox's update program asking for a speed with the bridge off is refused", fmt("HTTP %d", h.code));

    // started
    const size_t mark = w.aio.logMark();
    const uint32_t rx0 = w.rx.bytesFromModule, boots0 = w.aio.boots;
    h = w.http("POST", "/api/rxpass", start);
    const uint32_t to9999 = w.netTo9999;
    must("started", h.code == 200 && d.tcpListening(2217) && d.tcpListening(2218), "Started: the module listens on TCP 2217 and 2218",
         fmt("HTTP %d %s", h.code, h.body.substr(0, 90).c_str()));
    w.ruleSteerOnlyWhenAsked = true;
    engage(w, true);                                    // AgOpenWeb asks to steer meanwhile: nothing moves
    w.tractor.kmh = 0;
    uint32_t outMs = 0;
    w.watchers.push_back([&] { if (w.outputActive()) outMs++; });
    w.run(3000);
    Json st = w.status();
    tell("says-on", w.aio.logHas("receiver bridge ON", mark), "Its Messages say the bridge is on and that the steering is off", w.aio.logLine("receiver bridge", mark));
    must("outputs-off", outMs == 0, "The steering outputs stay off while the bridge is on, even when AgOpenWeb asks", fmt("on %u ms", outMs));
    must("page-rxpass", st["rxPass"].num() == 1, "The page knows the bridge is on (its top warning)", w.lastBadStatus);
    must("nothing-to-receiver", w.rx.bytesFromModule == rx0, "Nothing goes to the receiver with no PC connected (no corrections, no questions)",
         fmt("%u bytes", w.rx.bytesFromModule - rx0));
    must("no-gps-out", w.netTo9999 == to9999, "No GPS goes to the program while the bridge has the receiver", fmt("%u datagrams to UDP 9999", w.netTo9999 - to9999));
    engage(w, false);
    w.run(300);

    // the other changes are refused meanwhile (they would talk to the receiver, or take the loop)
    h = w.http("POST", "/api/gps", "act=identify");
    must("gps-post-refused", h.code == 409, "The GPS tab's buttons are refused meanwhile", fmt("HTTP %d", h.code));
    h = w.http("POST", "/api/settings", "simMode=1");
    must("settings-refused", h.code == 409, "Settings are refused meanwhile", fmt("HTTP %d", h.code));
    Http up;
    w.upload(std::vector<uint8_t>(3000, ':'), up);
    must("ota-refused", up.code == 409 && w.aio.boots == boots0, "A firmware update of the Teensy is refused meanwhile", fmt("HTTP %d", up.code));
    h = w.http("POST", "/api/rxpass", start);
    must("second-start", h.code == 409, "A second Start is refused", fmt("HTTP %d", h.code));
    h = w.http("POST", "/api/rxpass", "act=baud");
    must("speed-needed", h.code == 400 && d.serial[w.rx.port].baud == 460800, "A speed change without the speed is refused (the speed kept)", fmt("HTTP %d", h.code));

    // u-center 2 on plain TCP (2218): every byte both ways as it is, 0xFF too
    fake::TcpConn* pc = w.tcpConnect(2218);
    w.run(200);
    std::vector<uint8_t> all;
    for (int k = 0; k < 4; k++) for (int b = 0; b < 256; b++) all.push_back((uint8_t)b);
    const uint32_t rxA = w.rx.bytesFromModule;
    w.aio.resetLoopMax();
    pcSend(pc, all);
    w.run(500);
    must("raw-to-receiver", pc->accepted && w.rx.bytesFromModule - rxA == all.size() && hasBytes(w.rx.fromModule, all),
         "Plain TCP: the PC's bytes reach the receiver as they are (1024 bytes, every value)", fmt("%u bytes arrived", w.rx.bytesFromModule - rxA));
    must("raw-from-receiver", pc->fromModule.find("GGA,") != std::string::npos, "... and the receiver's bytes reach the PC", fmt("%zu bytes back", pc->fromModule.size()));
    const std::vector<uint8_t> fromRx = { 0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0xFF, 0xFF, 0x0A, 0xFF };
    const size_t pcAt = pc->fromModule.size();
    w.rx.wire.insert(w.rx.wire.end(), fromRx.begin(), fromRx.end());
    w.run(300);
    must("raw-ff-from-receiver", hasBytes(pc->fromModule.substr(pcAt), fromRx), "... 0xFF bytes unchanged (no Telnet on 2218)");
    // every UBX message through the bridge in the Messages, both ways, so that an update that stops shows its last question
    // and what the receiver said to it. The one above has a bad checksum (A should be 06)
    must("ubx-log-bad", w.aio.logHas("the receiver to the PC UBX 05 01, 2 bytes: FF FF, BAD CHECKSUM", mark),
         "The Messages name each UBX message from the receiver, with a bad checksum said", w.aio.logLine("UBX 05 01", mark));
    w.run(2100);                                         // the PC quiet for 2 s: its next bytes are a new run of its program
    const size_t ubxMark = w.aio.logMark();
    pcSend(pc, { 0xB5, 0x62, 0x06, 0x41, 0x00, 0x00, 0x47, 0xDB });   // a poll of UBX-CFG-OTP, as ubxfwupdate's
    w.run(100);
    const std::vector<uint8_t> nak = { 0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x41, 0x4E, 0x73 };   // ACK-NAK of it
    w.rx.wire.insert(w.rx.wire.end(), nak.begin(), nak.end());
    w.run(300);
    must("ubx-log-both-ways", w.aio.logHas("PC to the receiver UBX 06 41, 0 bytes", ubxMark) && w.aio.logHas("the receiver to the PC UBX 05 00, 2 bytes: 06 41", ubxMark),
         "... and each one from the PC: the question and the receiver's answer (here a NAK)", w.aio.logLine("UBX", ubxMark));
    must("ubx-log-exchange", w.aio.logHas("UBX messages in that exchange: 0 to the receiver, 1 back, some with a bad checksum", ubxMark),
         "The PC speaking again after 2 s quiet starts a new exchange; the one before is counted", w.aio.logLine("in that exchange", ubxMark));
    w.run(2100);
    const size_t ubxMark2 = w.aio.logMark();
    std::vector<uint8_t> polls;
    for (int k = 0; k < 20; k++) polls.insert(polls.end(), { 0xB5, 0x62, 0x06, 0x41, 0x00, 0x00, 0x47, 0xDB });
    pcSend(pc, polls);
    w.run(300);
    size_t ubxLines = 0;
    for (size_t at = w.aio.log.find("PC to the receiver UBX 06 41", ubxMark2); at != std::string::npos; at = w.aio.log.find("PC to the receiver UBX 06 41", at + 1)) ubxLines++;
    must("ubx-log-cap", ubxLines == 16 && w.aio.logHas("UBX messages in that exchange: 1 to the receiver, 1 back", ubxMark2),
         "An exchange writes 16 UBX lines at most (the Messages keep the rest of the day)", fmt("%zu lines", ubxLines));
    // u-blox's update program on its own (ubxfwupdate -p <address>:2218) takes the module for a u-blox network serial
    // server: it asks that server's web page for each speed of the update (Renato's run, 13 Dec 2026: "status: 404")
    const std::string spc = "/goform/setPortConfig?portNum=17&baudRate=";
    h = w.http("GET", spc + "9600&portEnable=1&listenEnable=1");
    w.runUntil([&] { return d.serial[w.rx.port].baud == 9600; }, 1000);
    w.run(300);                                          // (its line in the Messages, after the 16 above)
    must("ublox-speed", h.code == 200 && d.serial[w.rx.port].baud == 9600 && w.aio.logHas("u-blox's update program asks for 9600 baud", ubxMark2),
         "ubxfwupdate given the module's address and 2218 sets the speed through its web page, as on a u-blox network serial server",
         fmt("HTTP %d, UART %u baud; %s", h.code, (unsigned)d.serial[w.rx.port].baud, w.aio.logLine("update program", ubxMark2).c_str()));
    h = w.http("GET", "/goform/setPortConfig?portNum=16&baudRate=460800&portEnable=1&listenEnable=1");
    must("ublox-speed-2217", h.code == 400 && d.serial[w.rx.port].baud == 9600, "... refused for 2217 (a COM port program's port, which doubles 0xFF)",
         fmt("HTTP %d", h.code));
    h = w.http("GET", spc + "1234&portEnable=1&listenEnable=1");
    must("ublox-speed-odd", h.code == 400 && d.serial[w.rx.port].baud == 9600, "... and for a speed the bridge does not take", fmt("HTTP %d", h.code));
    // speeds asked one after the other while the first still waits for the PC's bytes (600 bytes at 9600: 0.6 s) are
    // put in place in order, each after the bytes sent before it, the loop going on; a third one meanwhile is refused
    // The receiver listens at 9600 for the first 600 bytes, then at 460800: a byte sent at another speed is lost to it
    std::vector<uint32_t> bauds;
    bool phased = true;
    w.rx.fromModule.clear();
    const uint32_t rxPh = w.rx.bytesFromModule;
    w.rx.baud = 9600;
    w.watchers.push_back([&] {
        const uint32_t b = d.serial[w.rx.port].baud;
        if (bauds.empty() || bauds.back() != b) bauds.push_back(b);
        if (phased && w.rx.bytesFromModule - rxPh >= 600) w.rx.baud = 460800;
    });
    pcSend(pc, std::vector<uint8_t>(600, 0x11));
    w.run(20);
    w.aio.resetLoopMax();
    const Http first = w.http("GET", spc + "460800&portEnable=1&listenEnable=1");
    pcSend(pc, std::vector<uint8_t>(100, 0x22));        // to go at 460800
    w.run(5);
    const Http second = w.http("GET", spc + "38400&portEnable=1&listenEnable=1");
    const Http again = w.http("GET", spc + "38400&portEnable=1&listenEnable=1");   // (its answer lost: asked again)
    const Http third = w.http("GET", spc + "9600&portEnable=1&listenEnable=1");
    w.runUntil([&] { return d.serial[w.rx.port].baud == 38400; }, 2000);
    w.run(100);
    const size_t nb = bauds.size();
    const bool inOrder = nb >= 3 && bauds[nb - 3] == 9600 && bauds[nb - 2] == 460800 && bauds[nb - 1] == 38400;
    const bool atTheirSpeed = w.rx.bytesFromModule - rxPh == 700 && w.rx.fromModule == std::string(600, '\x11') + std::string(100, '\x22');
    phased = false;
    w.rx.baud = 460800;
    must("ublox-speed-in-order", first.code == 200 && second.code == 200 && third.code == 409 && inOrder && atTheirSpeed && w.aio.loopMaxUs < 50000,
         "Speeds asked while the one before still waits for the PC's bytes come in order, each byte at the speed of its time (600 at 9600, 100 at 460800); a third one meanwhile is refused",
         fmt("HTTP %d %d %d, UART %s baud, %u of 700 bytes heard at their speed, longest loop %llu us", first.code, second.code, third.code,
             [&] { std::string t; for (uint32_t b : bauds) t += (t.empty() ? "" : " > ") + std::to_string(b); return t; }().c_str(),
             w.rx.bytesFromModule - rxPh, (unsigned long long)w.aio.loopMaxUs));
    must("ublox-speed-again", again.code == 200, "... the queued speed asked again (an answer lost) is taken, not refused as a third one", fmt("HTTP %d", again.code));
    h = w.http("GET", "/goform/setPortConfig?baudRate=9600&portEnable=1&listenEnable=1");
    must("ublox-speed-no-port", h.code == 400 && d.serial[w.rx.port].baud == 38400, "... a request without the port is refused", fmt("HTTP %d", h.code));
    h = httpFrom(w, 20, spc + "9600&portEnable=1&listenEnable=1");
    w.run(100);
    must("ublox-speed-other-pc", h.code == 409 && d.serial[w.rx.port].baud == 38400,
         "... and one from another device on the network while a PC is on the bridge (it would break that PC's update)", fmt("HTTP %d", h.code));
    h = w.http("POST", "/goform/setPortConfig", "portNum=17&baudRate=9600&portEnable=1&listenEnable=1");
    w.runUntil([&] { return d.serial[w.rx.port].baud == 9600; }, 1000);
    must("ublox-speed-form", h.code == 200 && d.serial[w.rx.port].baud == 9600, "The fields in a POST's form body are taken too",
         fmt("HTTP %d, UART %u baud", h.code, (unsigned)d.serial[w.rx.port].baud));
    h = w.http("POST", spc + "460800&portEnable=1&listenEnable=1", "");
    w.runUntil([&] { return d.serial[w.rx.port].baud == 460800; }, 1000);
    must("ublox-speed-back", h.code == 200 && d.serial[w.rx.port].baud == 460800, "... and back to 460800 (a POST too: the bridge's other POSTs are refused)",
         fmt("HTTP %d, UART %u baud", h.code, (unsigned)d.serial[w.rx.port].baud));
    fake::TcpConn* pc2 = w.tcpConnect(2217);
    w.run(300);
    must("one-pc", pc2->moduleClosed, "A second PC is turned away while one is connected");
    g = w.http("GET", "/api/rxpass").json;
    must("page-pc", g["conn"].num() == 1 && g["mode"].str() == "tcp" && g["peer"].str() == "192.168.5.10" && g["toRx"].num() >= 1024,
         "The page shows the PC, the kind of connection and the bytes", fmt("conn %g mode %s peer %s toRx %g", g["conn"].num(), g["mode"].str().c_str(), g["peer"].str().c_str(), g["toRx"].num()));
    pc->browserClosed = true;                           // and connects again at once, as a COM port program

    // a COM port program (RFC 2217, 2217): the speed changes of a u-blox update reach the UART at the right moment
    fake::TcpConn* cp = w.tcpConnect(2217);
    w.run(200);
    must("reconnect-at-once", cp->accepted && !cp->moduleClosed, "A PC that closes and connects again at once is taken (not turned away as a second PC)");
    must("ubx-log-count", w.aio.logHas("UBX messages in that exchange: 20 to the receiver, 0 back (not all of them written above)", ubxMark2),
         "When the PC goes, its last exchange is counted, the messages not written too", w.aio.logLine("in that exchange", ubxMark2));
    const std::string hello = cp->fromModule;
    must("rfc-asks", hello.find(std::string({ (char)T_IAC, (char)T_WILL, (char)T_COMPORT })) != std::string::npos,
         "RFC 2217: the module offers the COM port option first (as pyserial's server does)", fmt("%zu bytes", hello.size()));
    pcSend(cp, { T_IAC, T_DO, T_COMPORT, T_IAC, T_WILL, T_COMPORT });
    w.run(100);
    const uint32_t rxB = w.rx.bytesFromModule;
    std::vector<uint8_t> before, setBaud = { T_IAC, T_SB, T_COMPORT, 1, 0, 0, 0x25, 0x80, T_IAC, T_SE };
    for (int k = 0; k < 300; k++) before.push_back((uint8_t)((k * 37 + 11) % 255));   // every value but 0xFF, in no order
    std::vector<uint8_t> burst = before;
    burst.insert(burst.end(), setBaud.begin(), setBaud.end());
    const size_t cpAt = cp->fromModule.size();
    w.aio.resetLoopMax();
    pcSend(cp, burst);
    w.runUntil([&] { return d.serial[w.rx.port].baud == 9600; }, 2000);
    w.run(100);
    const std::string& got = w.rx.fromModule;           // (the receiver hears nothing more until it is at 9600 too)
    must("rfc-before-change", w.rx.bytesFromModule - rxB == before.size() && got.size() >= before.size() &&
                              got.compare(got.size() - before.size(), before.size(), std::string(before.begin(), before.end())) == 0,
         "The bytes sent before a speed change leave at the old speed (460800), all of them, unchanged", fmt("%u of %zu", w.rx.bytesFromModule - rxB, before.size()));
    const std::vector<uint8_t> ans = { T_IAC, T_SB, T_COMPORT, 101, 0, 0, 0x25, 0x80, T_IAC, T_SE };
    must("rfc-9600", d.serial[w.rx.port].baud == 9600 && hasBytes(cp->fromModule.substr(cpAt), ans),
         "SET-BAUDRATE 9600: the UART changes and the PC gets the answer with the speed in use", fmt("UART at %u baud", d.serial[w.rx.port].baud));
    must("rfc-loop", w.aio.loopMaxUs < 50000 && w.aio.boots == boots0, "The wait for the old-speed bytes does not hold the loop",
         fmt("longest loop() %.1f ms", w.aio.loopMaxUs / 1000.0));
    w.rx.baud = 9600;                                   // the receiver in its safeboot, at 9600: no NMEA there
    w.rx.rateHz = 0;
    w.rx.wire.clear();
    const uint32_t rxC = w.rx.bytesFromModule;
    // u-blox's training sequence (0x55 0x55) and the poll behind it in one packet (the PC's pause lost on the way):
    // the receiver still gets the 2 ms of silence it wants between them
    std::vector<uint32_t> atMs;                         // when each byte reached the receiver (pretend ms)
    uint32_t tick = 0, seen = rxC;
    w.watchers.push_back([&] { tick++; while (seen < w.rx.bytesFromModule) { atMs.push_back(tick); seen++; } });
    pcSend(cp, { 0x55, 0x55, 0xB5, 0x62, T_IAC, T_IAC, 0x09, 0x14 });
    w.run(300);
    w.watchers.pop_back();
    const int gap = atMs.size() >= 3 ? (int)(atMs[2] - atMs[1]) - 1 : -1;   // ms with nothing on the wire
    must("rfc-train-pause", gap >= 2, "After a training sequence (0x55 0x55) the receiver gets at least 2 ms of silence before the next bytes, even when both came in one packet",
         fmt("%d ms", gap));
    const std::vector<uint8_t> safe = { 0x55, 0x55, 0xB5, 0x62, 0xFF, 0x09, 0x14 };
    must("rfc-ff-to-receiver", w.rx.bytesFromModule - rxC == safe.size() && hasBytes(w.rx.fromModule, safe), "A doubled 0xFF from the PC is one 0xFF to the receiver",
         fmt("%u bytes", w.rx.bytesFromModule - rxC));
    const size_t cpAt2 = cp->fromModule.size();
    w.rx.wire.insert(w.rx.wire.end(), { 0x7E, 0xFF, 0x7F });
    w.run(300);
    must("rfc-ff-to-pc", hasBytes(cp->fromModule.substr(cpAt2), { 0x7E, 0xFF, 0xFF, 0x7F }), "A 0xFF from the receiver goes to the PC doubled (Telnet)");
    must("rfc-trace", w.aio.logHas("to the receiver 2 bytes 55 55, then a pause", mark) && w.aio.logHas("from the receiver 3 bytes 7E FF 7F", mark),
         "Its Messages show the bytes both ways after the PC's speed change (what the receiver heard and answered: why an update failed)",
         w.aio.logLine("from the receiver", mark));
    // the training sequence split between two packets (one 0x55 in each): the pause still comes after the second
    atMs.clear();
    tick = 0;
    seen = w.rx.bytesFromModule;
    w.watchers.push_back([&] { tick++; while (seen < w.rx.bytesFromModule) { atMs.push_back(tick); seen++; } });
    pcSend(cp, { 0x55 });
    w.run(5);
    pcSend(cp, { 0x55, 0xB5, 0x62, 0x0A, 0x04 });
    w.run(100);
    w.watchers.pop_back();
    const int gap2 = atMs.size() >= 3 ? (int)(atMs[2] - atMs[1]) - 1 : -1;
    must("rfc-train-split", gap2 >= 2, "... and when the two 0x55 come in two packets", fmt("%d ms", gap2));
    pcSend(cp, { T_IAC, T_SB, T_COMPORT, 1, 0, 7, 0x08, 0x00, T_IAC, T_SE });
    w.runUntil([&] { return d.serial[w.rx.port].baud == 460800; }, 1000);
    must("rfc-back", d.serial[w.rx.port].baud == 460800, "... and back to 460800 for the image", fmt("UART at %u baud", d.serial[w.rx.port].baud));
    w.rx.baud = 460800;
    w.rx.rateHz = 10;
    // 300 baud: the bytes waiting in the UART would hold the loop past the watchdog: refused, the speed kept
    const size_t cpAt3 = cp->fromModule.size();
    pcSend(cp, { T_IAC, T_SB, T_COMPORT, 1, 0, 0, 0x01, 0x2C, T_IAC, T_SE });
    w.run(300);
    must("rfc-300-refused", d.serial[w.rx.port].baud == 460800 && hasBytes(cp->fromModule.substr(cpAt3), { T_IAC, T_SB, T_COMPORT, 101, 0, 7, 0x08, 0x00, T_IAC, T_SE }),
         "300 baud is refused: the answer gives the speed kept (460800)", fmt("UART at %u baud", d.serial[w.rx.port].baud));
    // at 9600: 55 55 B5 62 FF 09 14, then 55 and 55 B5 62 0A 04 to the receiver (13); back at least its 7E FF 7F
    // (and the NMEA it still sent at 460800 in the 100 ms before it was told about 9600)
    const std::string cnt = w.aio.logLine("[web] receiver bridge, 9600 baud: ", mark);
    unsigned toN = 0, backN = 0;
    const size_t at = cnt.find("9600 baud: ");
    const bool parsed = at != std::string::npos &&
                        sscanf(cnt.c_str() + at, "9600 baud: %u bytes to the receiver and %u back in the ", &toN, &backN) == 2;
    must("rfc-trace-count", parsed && toN == 13 && backN >= 3,
         "The Messages count the bytes both ways at 9600 (13 to the receiver, the receiver's answer back) when the PC changes the speed again before the trace's time is up",
         w.aio.logLine("9600 baud: ", mark));
    // a PC that sends commands and reads nothing for a while: its next bytes wait, no answer is lost
    cp->pcReads = false;
    cp->window = 0;
    const size_t cpAt4 = cp->fromModule.size();
    const std::vector<uint8_t> sig = { T_IAC, T_SB, T_COMPORT, 0, T_IAC, T_SE };
    for (int k = 0; k < 40; k++) pcSend(cp, sig);
    w.run(300);
    cp->pcReads = true;
    w.run(500);
    const std::string sigAns = std::string({ (char)T_IAC, (char)T_SB, (char)T_COMPORT, (char)100 }) + "AiO Teensy receiver bridge";
    size_t answers = 0;
    for (size_t at = cp->fromModule.find(sigAns, cpAt4); at != std::string::npos; at = cp->fromModule.find(sigAns, at + 1)) answers++;
    must("rfc-answers-wait", answers == 40, "A PC that sends 40 questions and reads nothing for a while gets all 40 answers once it reads",
         fmt("%zu answers", answers));
    // a slow link, 10 bytes a ms, while the receiver sends more than it takes: the answers still go
    cp->pcReads = false;
    cp->window = 0;
    const size_t cpAt5 = cp->fromModule.size();
    w.watchers.push_back([&] { cp->window += 10; if (w.rx.wire.size() < 500) w.rx.wire.insert(w.rx.wire.end(), 500, 0x41); });
    for (int k = 0; k < 5; k++) pcSend(cp, sig);
    w.run(600);
    w.watchers.pop_back();
    answers = 0;
    for (size_t at = cp->fromModule.find(sigAns, cpAt5); at != std::string::npos; at = cp->fromModule.find(sigAns, at + 1)) answers++;
    const size_t back5 = cp->fromModule.size() - cpAt5;
    cp->pcReads = true;
    w.run(500);
    must("rfc-answers-slow-link", answers == 5 && back5 > 3000, "On a slow link, with the receiver sending more than it takes, the PC still gets its answers, and the receiver's bytes",
         fmt("%zu of 5 answers, %zu bytes back in 0.6 s", answers, back5));
    // a transmit purge: what came before it in the same packet does not reach the receiver; what follows does
    const uint32_t rxP = w.rx.bytesFromModule;
    const size_t purgeMark = w.aio.logMark();
    pcSend(cp, { 0x11, 0x22, 0x33, T_IAC, T_SB, T_COMPORT, 12, 2, T_IAC, T_SE, 0x44, 0x55 });
    w.run(300);
    must("rfc-purge", w.rx.bytesFromModule - rxP == 2 && hasBytes(w.rx.fromModule, { 0x44, 0x55 }),
         "A transmit purge drops the bytes before it that had not gone out yet; the ones after it go", fmt("%u bytes to the receiver", w.rx.bytesFromModule - rxP));
    must("rfc-purge-said", w.aio.logHas(" ms: the PC emptied its transmit buffer", purgeMark), "... and the Messages say when the PC emptied a buffer",
         w.aio.logLine("emptied", purgeMark));
    g = w.http("GET", "/api/rxpass").json;
    must("page-rfc", g["mode"].str() == "rfc2217" && g["speeds"].num() == 2 && g["baud"].num() == 460800, "The page shows the COM port program and its speed changes",
         fmt("mode %s, %g changes, %g baud", g["mode"].str().c_str(), g["speeds"].num(), g["baud"].num()));
    // the PC goes in the middle of a speed change: the UART still follows (the receiver may be switching to it)
    std::vector<uint8_t> last(250, 0x5A);
    last.insert(last.end(), setBaud.begin(), setBaud.end());
    pcSend(cp, last);
    w.runUntil([&] { return d.serial[w.rx.port].tx.size() > 100; }, 200);
    w.run(1);
    const bool midChange = d.serial[w.rx.port].baud == 460800 && !d.serial[w.rx.port].tx.empty();
    cp->browserClosed = true;
    w.runUntil([&] { return d.serial[w.rx.port].baud == 9600; }, 2000);
    must("rfc-change-after-close", midChange && d.serial[w.rx.port].baud == 9600, "A PC that goes in the middle of a speed change: the UART still goes to the speed asked",
         fmt("%s, UART at %u baud", midChange ? "closed while it waited" : "not caught waiting", d.serial[w.rx.port].baud));
    w.run(300);

    // Stop: the Teensy restarts and everything is as before
    const size_t stopMark = w.aio.logMark();
    h = w.http("POST", "/api/rxpass", "act=stop");
    w.runUntil([&] { return w.aio.boots > boots0; }, 3000);
    w.run(8000);
    st = w.status();
    must("stop-restarts", h.code == 200 && w.aio.boots == boots0 + 1, "Stop restarts the Teensy", fmt("HTTP %d, %u starts", h.code, w.aio.boots));
    tell("says-off", w.aio.logHas("receiver bridge OFF", stopMark), "Its Messages say the bridge ended, with the bytes", w.aio.logLine("receiver bridge OFF", stopMark));
    must("after-normal", st["rxPass"].num() == 0 && !d.tcpListening(2217) && !d.tcpListening(2218) && w.netTo9999 > to9999 + 30,
         "After the restart: no bridge, the ports closed, the GPS goes to the program again", fmt("rxPass %g", st["rxPass"].num()));
    steerFor(w, 8, 3000);
    must("steers-after", w.engaged(), "Autosteer works again");
    reportRules(w);
}

SCENARIO(User::Careful, "careful-receiver-bridge-gps2", "Starts the bridge on the GPS2 port (a second F9P), then forgets it: it ends by itself after 15 min with nothing from the PC",
         { Kit::F9pIbt2 })
{
    World w(kit);
    w.rx.port = 2;                                      // the receiver u-center wants is the one on the GPS2 port
    w.startUp();
    const uint32_t boots0 = w.aio.boots;
    Http h = w.http("POST", "/api/rxpass", "act=start&port=1&baud=38400");
    must("gps2-waits", h.code == 409 && h.body.find("still being checked") != std::string::npos,
         "Not in the first seconds after start-up (a XIAO there says hello then)", fmt("HTTP %d %s", h.code, h.body.substr(0, 90).c_str()));
    w.run(4500);
    h = w.http("POST", "/api/rxpass", "act=start&port=1&baud=38400");
    must("started-gps2", h.code == 200, "Started on the GPS2 port", fmt("HTTP %d %s", h.code, h.body.substr(0, 90).c_str()));
    must("gps2-speed", w.aio.dev.serial[2].baud == 38400, "... at the speed chosen on the page", fmt("%u baud", w.aio.dev.serial[2].baud));
    w.rx.baud = 38400;
    fake::TcpConn* pc = w.tcpConnect(2218);
    w.run(200);
    const uint32_t rx0 = w.rx.bytesFromModule;
    pcSend(pc, { 0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34 });
    w.run(300);
    must("gps2-bytes", w.rx.bytesFromModule - rx0 == 8, "The PC's bytes go to the GPS2 port", fmt("%u bytes", w.rx.bytesFromModule - rx0));
    // the page's speed changed while the PC's bytes are still on their way: they leave at the old speed first
    std::vector<uint8_t> burst;
    for (int k = 0; k < 900; k++) burst.push_back((uint8_t)(k * 13 + 7));
    const uint32_t rx1 = w.rx.bytesFromModule;
    w.aio.resetLoopMax();
    pcSend(pc, burst);
    w.run(20);
    h = w.http("POST", "/api/rxpass", "act=baud&baud=115200");
    w.runUntil([&] { return w.aio.dev.serial[2].baud == 115200; }, 2000);
    must("speed-change", h.code == 200 && w.aio.dev.serial[2].baud == 115200, "The page's speed can change while it is on", fmt("%u baud", w.aio.dev.serial[2].baud));
    must("speed-change-waits", w.rx.bytesFromModule - rx1 == burst.size() && w.aio.loopMaxUs < 50000,
         "... the PC's bytes sent before it leave at the old speed first (900 bytes at 38400), without holding the loop",
         fmt("%u of %zu at 38400, longest loop() %.1f ms", w.rx.bytesFromModule - rx1, burst.size(), w.aio.loopMaxUs / 1000.0));
    h = w.http("POST", "/api/rxpass", "act=baud&baud=12345");
    must("speed-odd", h.code == 400, "An odd speed is refused", fmt("HTTP %d", h.code));
    // the PC stays connected and says nothing: 15 min
    w.run(14 * 60 * 1000);
    must("not-yet", w.aio.boots == boots0, "Still on after 14 min", fmt("%u starts", w.aio.boots));
    w.run(90 * 1000);
    must("idle-end", w.aio.boots == boots0 + 1, "After 15 min with nothing from the PC it ends by itself (the Teensy restarts)", fmt("%u starts", w.aio.boots));
    w.run(5000);
    must("idle-after", w.status()["rxPass"].num() == 0, "... and works as before");
    reportRules(w);
}

// ---------------------------------------------------------------- the wheel IMU node (zWheelImu.ino), test only
// The worst |wheel IMU - WAS| over the history's rows where the IMU angle counts (flag 1) and the wheels were steady
// (the WAS moved under 0.1 degree from the row before and to the row after: a WAS read 25 ms late is no IMU error)
static float wheelImuWorst(const std::vector<std::string>& rows, size_t& used)
{
    struct R { float was, imu; int flags; bool imuKnown; };
    std::vector<R> v;
    for (const auto& line : rows)
    {
        std::vector<std::string> c;
        size_t a = 0;
        for (;;) { size_t b = line.find(',', a); c.push_back(line.substr(a, b == std::string::npos ? std::string::npos : b - a)); if (b == std::string::npos) break; a = b + 1; }
        if (c.size() != 9) { v.push_back({ 0, 0, -1, false }); continue; }
        v.push_back({ strtof(c[2].c_str(), nullptr), strtof(c[3].c_str(), nullptr), atoi(c[8].c_str()), !c[3].empty() });
    }
    float worst = 0;
    used = 0;
    for (size_t i = 1; i + 1 < v.size(); i++)
    {
        const R& r = v[i];
        if (r.flags < 0 || !(r.flags & 1) || !r.imuKnown) continue;
        if (fabsf(r.was - v[i - 1].was) >= 0.1f || fabsf(v[i + 1].was - r.was) >= 0.1f) continue;
        used++;
        worst = std::max(worst, fabsf(r.imu - r.was));
    }
    return worst;
}

SCENARIO(User::Careful, "careful-roll-check", "Drives a few minutes over side slopes: the roll check learns the IMU's roll against the antennas', keeps it through a restart, and forgets it with Learn again",
         { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    sideSlopes(w, 260000);                         // 60 s which way the IMU counts + 180 s the normal difference, and some more
    Json st = w.status();
    const Json& k = st["dual"]["rck"];
    must("json", w.badStatus == 0 && st["dual"].has("rck"), "The page's status has the roll check", w.lastBadStatus);
    must("learned", k["phase"].num() == 2 && k["sign"].num() == 1 && fabs(k["ref"].num()) < 0.3,
         "Learned: the IMU's roll counts the same way as the antennas', about the same value",
         fmt("phase %g, sign %g, antennas minus IMU %.2f deg (spread %.2f), %g s counted", k["phase"].num(), k["sign"].num(), k["ref"].num(), k["spread"].num(), k["secs"].num()));
    tell("log-learned", w.aio.logHas("Roll check: learned (saved once the steering is off)", mark), "The Messages say it learned it", logSince(w, mark, 600));
    note("roll-check", w.aio.logLine("Roll check: the IMU", mark) + " / " + w.aio.logLine("Roll check: learned", mark));
    must("no-warning", !w.aow.screenHas("Roll check", smark) && k["warn"].num() == 0, "No warning: nothing moved", lastScreen(w));
    must("saved", w.aio.dev.eeprom[264] == 0x43 && w.aio.dev.eeprom[265] == 0x52, "Saved in the EEPROM (address 264, \"RC\")",
         fmt("%02X %02X", w.aio.dev.eeprom[264], w.aio.dev.eeprom[265]));

    // a restart: checking at once with the saved values
    w.aio.powerOff();
    w.run(500);
    const size_t m2 = w.aio.logMark();
    w.aio.powerOn();
    w.run(8000);
    st = w.status();
    must("kept", st["dual"]["rck"]["phase"].num() == 2 && st["dual"]["rck"]["saved"].num() == 1,
         "After a restart it checks at once, with the saved values", fmt("phase %g, saved %g", st["dual"]["rck"]["phase"].num(), st["dual"]["rck"]["saved"].num()));
    tell("log-kept", w.aio.logHas("(saved)", m2), "The start-up Messages say so", w.aio.logLine("Roll check", m2));

    // Learn again (the box was moved on purpose): forgotten, here and in the EEPROM, while driving
    const Http h = w.http("POST", "/api/imu", "act=rollrelearn");
    w.run(1000);
    st = w.status();
    must("relearn", h.code == 200 && st["dual"]["rck"]["phase"].num() == 0 && st["dual"]["rck"]["saved"].num() == 0,
         "Learn again: back to learning", fmt("HTTP %d %s, phase %g", h.code, h.body.c_str(), st["dual"]["rck"]["phase"].num()));
    bool blank = true;
    for (int a = 264; a < 284; a++) blank = blank && w.aio.dev.eeprom[a] == 0xFF;
    must("forgotten", blank, "The saved values are wiped from the EEPROM");
    w.aio.powerOff();
    w.run(500);
    w.aio.powerOn();
    w.run(8000);
    st = w.status();
    must("still-learning", st["dual"]["rck"]["phase"].num() == 0, "After the next restart it is still learning (nothing saved)",
         fmt("phase %g", st["dual"]["rck"]["phase"].num()));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-roll-check-lengthwise", "The two antennas sit one behind the other (they measure pitch, not roll), the AiO box tipped 4 deg: the roll check never warns",
         { Kit::PumaCytron })
{
    World w(kit);
    w.rx.antennasLengthwise = true;
    w.imu.rollOffsetDeg = 4;
    w.startUp();
    const size_t smark = w.aow.screen.size();
    sideSlopes(w, 300000);
    const Json st = w.status();
    const Json& k = st["dual"]["rck"];
    must("waits", k["phase"].num() == 0 && k["warn"].num() == 0, "It keeps waiting: the antennas' roll does not follow the IMU's",
         fmt("phase %g, %g s counted", k["phase"].num(), k["secs"].num()));
    must("no-warning", !w.aow.screenHas("Roll check", smark), "No warning on AgOpenWeb's screen", lastScreen(w));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-wheel-imu",
         "A wheel IMU node on the CAN bus (test only): drives a U-turn, a straight pass and gentle curves; its angle follows the wheels, the steering is the WAS's", allKits())
{
    World w(kit);
    w.wimu.fitted = true;
    w.tractor.wheelbase = 3.20f;
    w.startUp();
    must("heard", w.aio.logHas("[status] Wheel IMU node heard on the CAN bus (id 0x300): test only"), "Says it hears the wheel IMU node, test only",
         w.aio.logLine("Wheel IMU"));
    Json st = w.status();
    must("card", st["steer"]["wimu"]["heard"].num() == 1 && st["steer"]["wimu"]["fps"].num() >= 90, "Its card on the page: the node heard, about frames at 100 Hz",
         fmt("heard %g, frames at %g Hz", st["steer"]["wimu"]["heard"].num(), st["steer"]["wimu"]["fps"].num()));

    if (w.ki.imu == Imu::None)
    {
        // no tractor IMU: nothing to take the tractor's turns away with; the page says what it waits for
        wheelImuLearn(w);
        st = w.status();
        must("no-tractor-imu", st["steer"]["wimu"]["state"].str() == "noTractorImu" && st["steer"]["wimu"]["ok"].num() == 0,
             "Without a tractor IMU it waits for one (state noTractorImu), no angle given", st["steer"]["wimu"]["state"].str());
        driveWheels(w, 25, 9700);       // round again, northwards for the line below
        driveWheels(w, 0, 3000);
    }
    else
    {
        wheelImuLearn(w);
        must("direction", w.aio.logHas("[status] Wheel IMU: it turns the same way as the tractor's IMU"), "Learns which way the node turns in the U-turn",
             w.aio.logLine("Wheel IMU:"));
        must("zero-said", w.aio.logHas("[status] Wheel IMU: zero learned from the GPS (test only: not used to steer)"), "Learns its zero on the straight pass and says so");
        st = w.status();
        const Json& wi = st["steer"]["wimu"];
        must("ready", wi["state"].str() == "ready" && wi["ok"].num() == 1, "Ready after a U-turn and 20 s straight", wi["state"].str());
        must("straight", fabsf((float)wi["angle"].num() - w.tractor.wheelDeg) < 0.5f, "Straight: its angle within 0.5 deg of the wheels",
             fmt("%.2f deg, wheels %.2f", wi["angle"].num(), w.tractor.wheelDeg));
        // gentle curves both ways (the scale is learned there), a straight pass after each
        driveWheels(w, 8, 25000);
        st = w.status();
        must("curve-right", fabsf((float)st["steer"]["wimu"]["angle"].num() - 8.0f) < 1.0f, "A gentle curve right (8 deg): within 1 deg",
             fmt("%.2f deg, scale right %.3f learned %g s", st["steer"]["wimu"]["angle"].num(), st["steer"]["wimu"]["kR"].num(), st["steer"]["wimu"]["kRs"].num()));
        driveWheels(w, 0, 15000);
        driveWheels(w, -8, 25000);
        st = w.status();
        must("curve-left", fabsf((float)st["steer"]["wimu"]["angle"].num() + 8.0f) < 1.0f, "A gentle curve left (-8 deg): within 1 deg",
             fmt("%.2f deg, scale left %.3f learned %g s", st["steer"]["wimu"]["angle"].num(), st["steer"]["wimu"]["kL"].num(), st["steer"]["wimu"]["kLs"].num()));
        driveWheels(w, 0, 15000);
        driveWheels(w, -25, 9700);      // a U-turn to the left
        driveWheels(w, 0, 15000);
        st = w.status();
        must("after-turns", fabsf((float)st["steer"]["wimu"]["angle"].num()) < 0.5f, "Straight again after the turns: within 0.5 deg",
             fmt("%.2f deg; drift L %.2f R %.2f deg per 360 from %g turns", st["steer"]["wimu"]["angle"].num(), st["steer"]["wimu"]["dL"].num(),
                 st["steer"]["wimu"]["dR"].num(), st["steer"]["wimu"]["dN"].num()));
        int pieces = 0;
        bool ok = false;
        const auto rows = wheelImuRows(w, pieces, ok);
        must("csv", ok && rows.size() >= 1000 && pieces >= (int)((rows.size() + 119) / 120),
             "The page's CSV (GET /api/wimu): the last minutes, in pieces of 120 rows at most (a page never holds the loop)",
             fmt("%zu rows in %d pieces%s", rows.size(), pieces, ok ? "" : ", a bad piece or rows out of order"));
        // a row not written yet (as after the module restarted meanwhile): "next" goes back to its last row, no rows;
        // a "from" that is not a row number: refused
        const unsigned long beyond = 100000;
        const Http hb = w.http("GET", "/api/wimu?from=" + std::to_string(beyond));
        const unsigned long nb = hb.body.size() >= 16 ? strtoul(hb.body.c_str() + 5, nullptr, 10) : beyond;
        must("csv-restarted", hb.code == 200 && hb.body.size() == 16 && nb < beyond,
             "Asked from a row not written yet (the module restarted meanwhile), it says where its rows end: the page knows its file is cut short",
             fmt("HTTP %d, next %lu, %zu bytes", hb.code, nb, hb.body.size()));
        const Http hx = w.http("GET", "/api/wimu?from=12x");
        must("csv-bad-from", hx.code == 400, "A \"from\" that is not a row number is refused (400)", fmt("HTTP %d", hx.code));
        size_t used = 0;
        const float worst = wheelImuWorst(rows, used);
        note("wheel-imu", fmt("worst |IMU - WAS| %.2f deg over %zu steady rows", worst, used));
        must("csv-follows", used >= 500 && worst < 1.0f, "In the CSV its angle stays within 1 deg of the WAS with the wheels steady",
             fmt("worst %.2f deg over %zu rows", worst, used));
    }
    // the steering is the WAS's (or the Keya's) as before: AgOpenWeb steers on its line
    w.aow.lineX = w.tractor.x + 0.5f;  // a line half a metre to the right (the line runs northwards: so does the tractor now)
    steerFor(w, 8, 20000);
    st = w.status();
    must("steers", fabsf(w.tractor.x - w.aow.lineX) < 0.15f && w.maxAbsErrDeg < 3.0f, "AgOpenWeb steers as before with the node on the bus",
         fmt("%.2f m off the line, worst wheel error %.1f deg, cut-off '%s'", w.tractor.x - w.aow.lineX, w.maxAbsErrDeg, st["steer"]["off"].str().c_str()));
    // the wheel IMU made wrong (its gyro drifting 1 deg a second): the wheels still go where AgOpenWeb asks, by the WAS
    w.wimu.driftDps = 1.0f;
    w.aow.guide = false;
    w.aow.setDeg = 5.0f;
    w.run(8000);
    st = w.status();
    const float imuOff = fabsf((float)st["steer"]["wimu"]["angle"].num() - w.tractor.wheelDeg);
    must("steers-by-was", w.engaged() && fabsf(w.tractor.wheelDeg - 5.0f) < 0.5f && (w.ki.imu == Imu::None || imuOff > 2.0f),
         "With the wheel IMU's angle wrong, the wheels still go to the 5 deg AgOpenWeb asks (the WAS steers, never the wheel IMU)",
         fmt("wheels %.2f deg, wheel IMU %.2f deg (%.1f off)", w.tractor.wheelDeg, st["steer"]["wimu"]["angle"].num(), imuOff));
    w.aow.guide = true;
    w.wimu.driftDps = 0.0f;
    reportRules(w);
}

// The wheel IMU chosen on the Settings page as the wheel angle sensor (zWheelImu.ino, wasIsImu): no WAS on the board at
// all (its plug out, the input floating), a Keya without a WAS too
SCENARIO(User::Careful, "careful-wheel-imu-as-was",
         "No WAS: the driver chooses the wheel IMU as the wheel angle sensor, drives a turn and a straight stretch, then AgOpenWeb steers by it; the choice survives a restart",
         allKits())
{
    World w(kit);
    w.wimu.fitted = true;
    w.was.unplugged = true;
    w.tractor.wheelbase = 3.20f;
    if (w.ki.imu == Imu::None) { w.imu.kind = Imu::TM171; w.imu.on = true; }     // (it needs the tractor's own IMU)
    if (w.ki.act == Act::Keya) w.aow.sc.singleWas = false;                       // a Keya without a WAS
    w.startUp();
    Json st = w.status();
    must("default-was", st["steer"]["imuWas"].num() == 0, "Never chosen by itself: a node on the bus alone changes nothing", fmt("imuWas %g", st["steer"]["imuWas"].num()));
    Http h = w.http("POST", "/api/settings", "wasFrom=2");
    must("bad-value", h.code == 400, "A choice that does not exist is refused", fmt("HTTP %d", h.code));
    size_t mark = w.aio.logMark();
    h = w.http("POST", "/api/settings", "wasFrom=1");
    w.run(300);
    st = w.status();
    must("chosen", h.code == 200 && h.json["settings"]["wasFrom"].num() == 1 && st["steer"]["imuWas"].num() == 1 && w.aio.logHas("[web] Wheel angle from the wheel IMU", mark),
         "Settings, Wheel angle from: Wheel IMU is taken at once and said in the Messages", fmt("HTTP %d, %s", h.code, w.aio.logLine("Wheel angle from", mark).c_str()));
    must("blocked-at-start", st["steer"]["imuBlock"].num() == 1 && !st["steer"]["imuWhy"].str().empty() && fabs(st["steer"]["was"].num()) < 0.01,
         "Its angle is not known yet: autosteer blocked, the page says why, 0 deg sent and not a made-up angle",
         fmt("%s, %.2f deg sent", st["steer"]["imuWhy"].str().c_str(), st["steer"]["was"].num()));
    must("was-no-fault", !st["steer"]["wasBlock"].b && !st["steer"]["wasOut"].b && !st["steer"]["wasJump"].b && !st["steer"]["kzBlock"].b, "No fault of the WAS (or of the Keya's zero) is kept: it is not used");

    // AgOpenWeb asks to steer while it is not known: nothing moves, the screen says why
    mark = w.aio.logMark();
    size_t smark = w.aow.screen.size();
    engage(w, true);
    w.run(3000);
    must("not-steering", !w.engaged(), "AutoSteer pressed: it does not steer");
    tell("told-why", w.aow.screenHas("wheel IMU", smark), "Says on AgOpenWeb's screen what the wheel IMU waits for", lastScreen(w));
    engage(w, false);
    w.run(300);

    wheelImuLearn(w);
    st = w.status();
    must("free", st["steer"]["imuBlock"].num() == 0 && st["steer"]["wimu"]["state"].str() == "ready", "After a turn and a straight stretch its angle is known: autosteer free",
         fmt("%s, block %g", st["steer"]["wimu"]["state"].str().c_str(), st["steer"]["imuBlock"].num()));
    tell("told-ready", told(w, mark, smark, "Wheel IMU ready"), "Says so on AgOpenWeb's screen", lastScreen(w));
    driveWheels(w, 25, 9700);           // round again, northwards for the line
    driveWheels(w, 0, 10000);

    w.aow.lineX = w.tractor.x + 0.5f;
    steerFor(w, 8, 20000);
    st = w.status();
    must("steers", w.engaged() && fabsf(w.tractor.x - w.aow.lineX) < 0.15f && w.maxAbsErrDeg < 3.0f, "AgOpenWeb steers onto its line by the wheel IMU",
         fmt("%.2f m off the line, worst wheel error %.1f deg, cut-off '%s'", w.tractor.x - w.aow.lineX, w.maxAbsErrDeg, st["steer"]["off"].str().c_str()));
    must("angle-sent", fabs(st["steer"]["was"].num() - w.tractor.wheelDeg) < 0.7, "The angle sent to AgOpenWeb is the wheels'",
         fmt("%.2f deg, wheels %.2f", st["steer"]["was"].num(), w.tractor.wheelDeg));
    w.aow.guide = false;
    for (float set : { 8.0f, -8.0f, 25.0f })     // gentle curves, and one as sharp as a U-turn
    {
        w.aow.setDeg = set;
        w.run(7000);
        must(fmt("goes-to%+.0f", set), w.engaged() && fabsf(w.tractor.wheelDeg - set) < 1.5f, "The wheels go to the angle AgOpenWeb asks",
             fmt("asked %.0f, wheels %.2f deg", set, w.tractor.wheelDeg));
    }
    // soft ground in a sharp turn: the tractor turns only 60 % of what its wheels say, and the check against the GPS lets it
    w.tractor.turnScale = 0.6f;
    w.aow.setDeg = 32;
    w.run(8000);
    must("soft-ground", w.engaged(), "In a sharp turn on soft ground (the front wheels sliding) it steers on",
         fmt("wheels %.1f deg, cut-off '%s'", w.tractor.wheelDeg, w.status()["steer"]["off"].str().c_str()));
    w.tractor.turnScale = 1.0f;
    // the choice cannot be changed under the driver's hands
    h = w.http("POST", "/api/settings", "wasFrom=0");
    must("refused-steering", h.code == 409, "Back to the WAS is refused while autosteer steers", fmt("HTTP %d %s", h.code, h.body.c_str()));
    w.aow.setDeg = 0;
    w.run(2000);
    engage(w, false);
    w.run(500);

    // a restart: the choice is kept, the angle is learned again before it steers
    w.aio.powerOff();
    w.run(500);
    mark = w.aio.logMark();
    w.aio.powerOn();
    w.run(8000);
    st = w.status();
    must("kept", st["steer"]["imuWas"].num() == 1 && st["steer"]["imuBlock"].num() == 1, "After a restart: still the wheel IMU, blocked until its angle is known again",
         fmt("imuWas %g, block %g", st["steer"]["imuWas"].num(), st["steer"]["imuBlock"].num()));
    tell("boot-line", w.aio.logHas("[boot] Wheel angle from the wheel IMU", mark), "The start-up Messages say it");
    must("record", w.aio.dev.eeprom[288] == 0x57 && w.aio.dev.eeprom[289] == 0x41 && w.aio.dev.eeprom[290] == 1, "Saved in the EEPROM in a record of its own (address 288)",
         fmt("%02X %02X %02X", w.aio.dev.eeprom[288], w.aio.dev.eeprom[289], w.aio.dev.eeprom[290]));
    // a damaged record reads as the WAS
    w.aio.powerOff();
    w.aio.dev.eeprom[291] ^= 0x10;
    w.run(500);
    w.aio.powerOn();
    w.run(8000);
    st = w.status();
    must("damaged", st["steer"]["imuWas"].num() == 0, "A damaged record reads as the WAS (the default)", fmt("imuWas %g", st["steer"]["imuWas"].num()));
    w.http("POST", "/api/settings", "wasFrom=1");
    h = w.http("POST", "/api/settings", "defaults=1");
    must("defaults", h.code == 200 && h.json["settings"]["wasFrom"].num() == 0, "Restore defaults goes back to the WAS", fmt("wasFrom %g", h.json["settings"]["wasFrom"].num()));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-lsm6dsk320x",
         "The LSM6DSK320X board (AiO_Micro45_IMU) in the BNO085 slot, SJ1 on I2C-SDA0: found on I2C, set up, its roll on the page, then steers",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.imu.kind = Imu::Lsm;
    w.startUp();
    must("found", w.aio.logHas("[boot] IMU: LSM6DSK320X on I2C 0x6A (pins 18 / 19)"), "Found at start-up on I2C 0x6A", w.aio.logLine("IMU"));
    must("set-up", w.lsm.fusing() && w.lsm.resets == 1 && w.lsm.reservedBitsKept && (w.lsm.main[0x01] & 0x80) == 0,
         "Reset once, accelerometer, gyro and fusion on, SFLP_ODR's other bits kept, left on the main bank",
         fmt("fusing %d, resets %u, bits kept %d, FUNC_CFG 0x%02X", (int)w.lsm.fusing(), w.lsm.resets, (int)w.lsm.reservedBitsKept, w.lsm.main[0x01]));
    w.tractor.rollDeg = 4.0f;
    w.run(500);
    Json st = w.status();
    must("type", st["tm"]["type"].str() == "LSM6DSK320X" && st["tm"]["port"].str() == "I2C 0x6A", "The page says LSM6DSK320X on I2C 0x6A",
         st["tm"]["type"].str() + " " + st["tm"]["port"].str());
    must("roll", fabsf((float)st["tm"]["roll"].num() - 4.0f) < 0.15f && st["tm"]["seen"].num() == 1,
         "Its roll is the tractor's (4 deg, the half-precision quaternion read as the BNO085's)", fmt("%.2f deg", st["tm"]["roll"].num()));
    must("no-restarts", st["tm"]["crcErr"].num() == 0 && !w.aio.logHas("silent for"), "Never called silent, never started again",
         w.aio.logLine("LSM6DSK320X ("));
    w.tractor.rollDeg = -2.5f;
    steerFor(w, 8, 5000);
    st = w.status();
    must("steers", w.engaged() && fabsf((float)st["tm"]["roll"].num() + 2.5f) < 0.15f, "Steers with it, its roll follows the tractor's (-2.5 deg)",
         fmt("engaged %d, roll %.2f", (int)w.engaged(), st["tm"]["roll"].num()));
    reportRules(w);
}

// A Keya soft near the set point (firmware AutosteerPID.ino keyaSoftMin, README "A Keya that shakes on the line"): the page's
// steps, each with the error its Min To Move comes in over. The wheels are held still, so the PWM read in PGN 253 is the
// module's own for that error.
static const float KEYA_SOFT_DEG[] = { 0, 0.5f, 1, 2, 3 };
static int pwmAt(World& w, float deg)
{
    w.aow.setDeg = deg;
    w.run(400);
    const uint64_t t0 = w.now();
    w.run(300);
    int sum = 0, n = 0;
    for (const auto& p : w.aow.heardPgn(253, t0)) if (p.data.size() > 12) { sum += p.data[12]; n++; }
    return n ? (sum + n / 2) / n : -1;
}

SCENARIO(User::Careful, "careful-keya-soft",
         "A Keya set soft near the set point: off by definition, each step brings Min To Move in over its error, kept through a restart, 'Restore defaults' puts it off",
         { Kit::Um982Keya })
{
    World w(kit);
    w.tractor.maxRateDps = 0;                      // wheels held still: the PWM read is the module's own
    w.ruleRightWay = false;
    w.aow.ss.kp = 20;                              // never at the Max Limit, where wheels that stand still switch autosteer off
    w.startUp();
    Http h = w.http("GET", "/api/settings");
    must("off-by-definition", h.json["settings"]["keyaSoft"].num() == 0 && !w.aio.logHas("driven soft near the set point"), "Off until it is chosen", fmt("keyaSoft %g", h.json["settings"]["keyaSoft"].num()));
    w.aow.guide = false;
    w.tractor.kmh = 3;
    w.aow.setDeg = 1;
    w.run(500);
    engage(w, true);
    w.run(1500);
    must("engaged", w.engaged(), "(bench) steering", "");
    static const float ERR[] = { 0.2f, 0.4f, 0.8f, 1.5f, 2.5f, 4.0f };
    int off[2][6] = {};
    for (int side = 0; side < 2; side++) for (int i = 0; i < 6; i++) off[side][i] = pwmAt(w, side ? -ERR[i] : ERR[i]);
    const int least = w.aow.ss.minPwm;
    must("off-as-before", off[0][0] >= least && off[1][0] >= least, "Off: the whole Min To Move from the first tenths of a degree, as before",
         fmt("0.2 deg off: PWM %d right, %d left, Min To Move %d", off[0][0], off[1][0], least));
    for (int step = 1; step <= 4; step++)
    {
        const size_t mark = w.aio.logMark();
        h = w.http("POST", "/api/settings", "keyaSoft=" + std::to_string(step));
        w.run(200);
        const float within = KEYA_SOFT_DEG[step];
        must(fmt("step-%d-taken", step), h.code == 200 && h.json["settings"]["keyaSoft"].num() == step && w.engaged() && w.aio.logHas(fmt("Min To Move comes in over %.1f deg", within), mark),
             "Taken at once, autosteer goes on, and its Messages say it", fmt("HTTP %d, %s", h.code, w.aio.logLine("Keya soft", mark).c_str()));
        std::string row;
        bool right = true;
        for (int side = 0; side < 2; side++) for (int i = 0; i < 6; i++)
        {
            const int got = pwmAt(w, side ? -ERR[i] : ERR[i]);
            const float share = std::min(1.0f, ERR[i] / within);
            const float want = off[side][i] - least * (1 - share);     // (3 either way: the angle reads a few hundredths of a degree off)
            right = right && fabsf(got - want) <= 3.0f && (ERR[i] <= within || abs(got - off[side][i]) <= 1);
            row += fmt("%s%.1f: %d (%d)", row.empty() ? "" : ", ", side ? -ERR[i] : ERR[i], got, off[side][i]);
        }
        must(fmt("step-%d-share", step), right, fmt("Min To Move comes in over %.1f deg, and past it all is as before", within), "error: PWM (PWM with it off): " + row);
    }
    // kept through a restart, and said at start-up
    engage(w, false);
    w.tractor.kmh = 0;
    w.run(1000);
    const uint8_t* e = w.aio.dev.eeprom.data();
    must("record", e[304] == 0x4B && e[305] == 0x53 && e[306] == 4 && e[307] == (4 ^ 0xA5), "Saved in the EEPROM (address 304, \"KS\")", fmt("%02X %02X %02X %02X", e[304], e[305], e[306], e[307]));
    const size_t bootMark = w.aio.logMark();
    w.aio.powerOff();
    w.run(500);
    w.aio.powerOn();
    w.run(8000);
    h = w.http("GET", "/api/settings");
    must("kept", h.json["settings"]["keyaSoft"].num() == 4 && w.aio.logHas("[boot] A Keya is driven soft near the set point: its Min To Move comes in over 3.0 deg", bootMark),
         "Kept through a power cut, and its Messages say so at start-up", w.aio.logLine("driven soft", bootMark));
    h = w.http("POST", "/api/settings", "defaults=1&keyaSoft=3");
    must("defaults", h.code == 200 && h.json["settings"]["keyaSoft"].num() == 0, "Restore defaults puts it off, whatever comes with it", fmt("HTTP %d, keyaSoft %g", h.code, h.json["settings"]["keyaSoft"].num()));
    reportRules(w);
}

// On the line, a Keya's whole Min To Move either side of the set point throws the wheels from one side to the other
SCENARIO(User::Careful, "careful-keya-soft-steers",
         "The same tractor from 1 m beside the line with the Keya's soft step off, 1 deg and 3 deg: it comes onto the line and stays on it, and the motor is driven less on it",
         { Kit::Um982Keya })
{
    float drive[3] = {}, away[3] = {};
    static const int STEP[] = { 0, 2, 4 };
    for (int i = 0; i < 3; i++)
    {
        World w(kit);
        w.startUp();
        if (STEP[i]) must(fmt("set-%d", STEP[i]), w.http("POST", "/api/settings", "keyaSoft=" + std::to_string(STEP[i])).code == 200, "(bench) the page takes it", "");
        w.tractor.x = 1;
        w.tractor.kmh = 6;
        w.run(1000);
        engage(w, true);
        w.run(25000);
        must(fmt("engaged-%d", STEP[i]), w.engaged(), "Still steering after 25 s", "");
        double sum = 0;
        int n = 0;
        for (; n < 1000; n++)                      // 10 s on the line
        {
            w.run(10);
            sum += abs(w.keya.speedCmd);
            away[i] = std::max(away[i], fabsf(w.tractor.x));
        }
        drive[i] = (float)(sum / n);
        if (STEP[i] == 0) reportRules(w);
    }
    const std::string all = fmt("off %.0f, 1 deg %.0f, 3 deg %.0f thousandths of its top speed; furthest from the line %.1f, %.1f, %.1f cm",
                                drive[0], drive[1], drive[2], away[0] * 100, away[1] * 100, away[2] * 100);
    note("drive", all);
    must("calmer", drive[2] < drive[1] && drive[1] < drive[0], "On the line the motor is driven less the softer it is set", all);
    must("on-the-line", away[0] < 0.05f && away[1] < 0.05f && away[2] < 0.05f, "On the line (within 5 cm) with each of them", all);
}

// A Keya with no WAS (AgOpenWeb's A/D converter on "Differential"): the motor's position is the wheel angle. The Keya counts
// from where it got its power, so with the wheels turned at power-on its count says nothing about straight ahead
// (zKeyaZero.ino). Autosteer waits for the zero: the driver drives straight a few seconds, then it steers.
SCENARIO(User::Careful, "careful-keya-no-was-zero",
         "A Keya with no WAS, powered with the wheels 6 deg to the left: autosteer waits, the driver drives straight, the zero is found and it steers; the page's button sets it too",
         { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;                    // nothing on the WAS plug
    w.aow.sc.singleWas = false;                // 'Differential': the Keya is the wheel angle sensor
    w.tractor.wheelbase = 3.20f;               // (the firmware's own until AgOpenWeb sends PGN 247)
    w.keya.motorDeg = 6 * 15;                  // powered with the wheels 6 deg left, then put straight: straight reads +90 deg
    w.startUp();
    Json st = w.status();
    must("blocked-at-start", st["steer"]["kzBlock"].b && !st["steer"]["kzKnown"].b, "No wheel zero after power-on: autosteer blocked",
         fmt("kzBlock %d, kzKnown %d, angle sent %.1f deg (wheels straight)", (int)st["steer"]["kzBlock"].b, (int)st["steer"]["kzKnown"].b, st["steer"]["was"].num()));
    // AgOpenWeb asks to steer while standing: nothing moves, its screen says why
    size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    const uint32_t enables0 = w.keya.enables;
    engage(w, true);
    w.run(3000);
    must("not-steering", w.keya.enables == enables0 && !w.engaged(), "The Keya is not enabled while the zero is not known", fmt("enables %u -> %u", enables0, w.keya.enables));
    tell("told-straight", told(w, mark, smark, "drive straight"), "Says on AgOpenWeb's screen to drive straight to find the zero", lastScreen(w));
    st = w.status();
    must("page-waits", st["steer"]["keya"]["zero"]["wait"].str() == "slow", "The page says what it waits for (standing: slow)", st["steer"]["keya"]["zero"]["wait"].str());
    // the driver switches it off and drives straight at 3 km/h: 5 m take 6 s, so 3 s are not enough
    engage(w, false);
    w.tractor.kmh = 3;
    mark = w.aio.logMark();
    w.run(3000);
    st = w.status();
    {
        Json z = st["steer"]["keya"]["zero"];
        must("not-yet-3s", !z["known"].b && z["wait"].str() == "driving" && z["fill"].num() > 1.5 && z["fill"].num() < 3.0 && z["need"].num() == 5,
             "After 3 s at 3 km/h (2.5 m) it is still driving its 5 m: not found yet",
             fmt("known %d, wait %s, %.1f m of %.0f m", (int)z["known"].b, z["wait"].str().c_str(), z["fill"].num(), z["need"].num()));
    }
    w.run(4000);
    must("found", w.aio.logHas("Keya wheel zero found driving straight", mark) && w.aio.logHas(" m in ", mark),
         "Finds the zero after 5 m straight (about 6 s at 3 km/h)", w.aio.logLine("Keya wheel zero"));
    st = w.status();
    must("angle-right", st["steer"]["kzKnown"].b && !st["steer"]["kzBlock"].b && fabsf((float)st["steer"]["was"].num() - w.tractor.wheelDeg) < 0.6f,
         "The angle sent is the wheels' (straight: 0 deg) and autosteer is free",
         fmt("sent %.2f deg, wheels %.2f deg", st["steer"]["was"].num(), w.tractor.wheelDeg));
    // now it steers onto the line from half a metre off
    w.tractor.x = -0.5f;
    engage(w, true);
    w.run(4000);
    const Http busy = w.http("POST", "/api/keya", "act=zero");
    must("button-refused-steering", busy.code == 409, "The page's zero button is refused while autosteer is engaged", fmt("HTTP %d %s", busy.code, busy.body.c_str()));
    w.run(16000);
    must("steers", w.keya.enables > enables0 && fabsf(w.tractor.x) < 0.2f, "Steers onto the line", fmt("%.2f m off the line", fabsf(w.tractor.x)));
    // stopped with the wheels straight: the page's button sets the zero too
    engage(w, false);
    w.tractor.kmh = 0;
    w.run(1500);
    w.tractor.wheelDeg = 0;
    w.run(500);
    mark = w.aio.logMark();
    const Http b = w.http("POST", "/api/keya", "act=zero");
    w.run(200);                                // the next steering loop takes the new zero; the Messages line reaches the USB
    st = w.status();
    must("button", b.code == 200 && st["steer"]["keya"]["zero"]["how"].num() == 2 && fabsf((float)st["steer"]["was"].num()) < 0.2f,
         "The page's button 'The wheels are straight now' sets the zero", fmt("HTTP %d, how %g, angle %.2f deg", b.code, st["steer"]["keya"]["zero"]["how"].num(), st["steer"]["was"].num()));
    tell("button-logged", w.aio.logHas("[web] Keya wheel zero set on the web page", mark), "The Messages say it", w.aio.logLine("Keya wheel zero"));
    reportRules(w);
}

// The CAN tab (zCanMonitor.ino): what is heard on the bus, by identifier. A pretend steer-ready tractor's steering
// controller (Case IH / New Holland, 0x0CACAA08, 50 Hz) on the same bus as the Keya: both are listed with their rate,
// the page can name them; Clear empties the table; steering with the Keya goes on.
SCENARIO(User::Careful, "careful-can-monitor",
         "The CAN tab while steering with the Keya, a pretend Case IH steering controller on the bus too: both listed with their rate; Clear empties the table",
         { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    engage(w, true);
    uint8_t c = 0;
    auto controller = [&](uint32_t ms) {          // its curve message every 20 ms, a counter in byte 3
        for (uint32_t t = 0; t < ms; t += 20)
        {
            fake::CanFrame f;
            f.id = 0x0CACAA08; f.ext = true; f.len = 8;
            f.buf[0] = 0x80; f.buf[1] = 0x7D; f.buf[2] = 0x10; f.buf[3] = c++;
            w.aio.dev.canRx.push_back(f);
            w.run(20);
        }
    };
    controller(3000);
    Http h = w.http("GET", "/api/can");
    must("json", h.code == 200 && h.jsonOk, "GET /api/can answers with JSON", fmt("HTTP %d %s", h.code, h.body.substr(0, 200).c_str()));
    double keyaHz = -1, ctlHz = -1, ctlChg = -1;
    std::string ctlBytes;
    for (const Json& f : h.json["list"].a)
    {
        if (f["id"].num() == 0x07000001 && f["x"].b) keyaHz = f["hz"].num();
        if (f["id"].num() == 0x0CACAA08 && f["x"].b) { ctlHz = f["hz"].num(); ctlBytes = f["d"].str(); ctlChg = f["chg"].num(); }
    }
    must("keya-listed", keyaHz >= 40 && keyaHz <= 60, "The Keya's heartbeat is listed at about 50 Hz", fmt("%g Hz", keyaHz));
    must("controller-listed", ctlHz >= 40 && ctlHz <= 60 && ctlBytes.rfind("80 7D 10", 0) == 0,
         "The steering controller is listed at about 50 Hz with its last bytes", fmt("%g Hz, bytes %s", ctlHz, ctlBytes.c_str()));
    tell("changed-byte", ((int)ctlChg & 8) != 0, "Its changing byte (byte 3, a counter) is marked", fmt("chg %g", ctlChg));
    Json st = w.status();
    must("short", st["steer"]["can"]["ids"].num() >= 2 && st["steer"]["can"]["hz"].num() >= 80, "The status carries the bus in short (identifiers, frame rate)",
         fmt("ids %g, %g Hz", st["steer"]["can"]["ids"].num(), st["steer"]["can"]["hz"].num()));
    const Http clr = w.http("POST", "/api/can", "act=clear");
    h = w.http("GET", "/api/can");
    must("clear", clr.code == 200 && h.jsonOk && h.json["list"].a.size() <= 2, "Clear empties the table (only what came after it)",
         fmt("HTTP %d, %zu identifiers after", clr.code, h.json["list"].a.size()));
    must("steering-on", w.engaged(), "Still steering with the Keya");
    reportRules(w);
}

// "Record" on the CAN tab (zCanMonitor.ino canLogText): a busy tractor bus (three controllers, frames at 700 Hz beside the
// Keya) read as the page does, answer after answer: every frame is there once, in order, with its time; one the chip lost is
// counted; asked too late, the answer says from which frame on it still has them; steering with the Keya goes on.
SCENARIO(User::Careful, "careful-can-record",
         "The CAN tab's Record while steering with the Keya, frames at 700 Hz of a pretend tractor: every frame once, in order, with its time; lost ones counted",
         { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    w.tractor.kmh = 8;
    engage(w, true);
    uint32_t sent = 0;
    auto traffic = [&](uint32_t ms) {            // 7 frames every 10 ms, their number in bytes 0-3
        for (uint32_t t = 0; t < ms; t += 10)
        {
            for (int k = 0; k < 7; k++, sent++)
            {
                fake::CanFrame f;
                f.id = k == 0 ? 0x613 : k == 1 ? 0x0CAC1CD2 : 0x18FF0000 + k; f.ext = k > 0; f.len = k == 0 ? 4 : 8;
                memcpy(f.buf, &sent, 4);
                w.aio.dev.canRx.push_back(f);
            }
            w.run(10);
        }
    };
    traffic(1000);
    const Http j = w.http("GET", "/api/can");
    const uint32_t start = (uint32_t)j.json["row"].num(), missed0 = (uint32_t)j.json["missed"].num();
    must("row", j.jsonOk && start >= sent && missed0 == 0, "The table's answer gives the next frame's number and no frame lost",
         fmt("row %u after %u frames, missed %u", start, sent, missed0));

    struct Row { uint32_t us, id, no; bool ext; size_t len; };
    std::vector<Row> rows;
    uint32_t from = start, first = 0, next = 0, missed = 0;
    auto ask = [&](uint32_t n) {                 // one answer: how many lines, -1 = not as it should be
        const Http h = w.http("GET", "/api/can?from=" + std::to_string(n));
        if (h.code != 200 || h.body.size() < 33 || sscanf(h.body.c_str(), "%u,%u,%u", &first, &next, &missed) != 3 || h.body[32] != '\n') return -1;
        int lines = 0;
        for (size_t p = 33; p < h.body.size(); lines++)
        {
            const size_t e = h.body.find('\n', p);
            if (e == std::string::npos || e - p < 17) return -1;
            const std::string l = h.body.substr(p, e - p);
            Row r;
            r.us = (uint32_t)strtoul(l.substr(0, 8).c_str(), nullptr, 16);
            r.ext = l[8] == 'x';
            r.id = (uint32_t)strtoul(l.substr(9, 8).c_str(), nullptr, 16);
            r.len = (l.size() - 17) / 2;
            r.no = 0;
            for (size_t b = 0; b < 4 && b < r.len; b++) r.no |= (uint32_t)strtoul(l.substr(17 + 2 * b, 2).c_str(), nullptr, 16) << (8 * b);
            rows.push_back(r);
            p = e + 1;
        }
        return lines == (int)(next - first) ? lines : -1;
    };
    const uint32_t sent0 = sent;
    bool good = true, holes = false;
    for (int k = 0; k < 40; k++)
    {
        traffic(250);
        int n;
        do { n = ask(from); good = good && n >= 0; holes = holes || first != from; from = next; } while (n >= 300);
    }
    w.run(100);                                  // the last frames read: every one is asked for
    for (int n = 300; n >= 300; from = next) { n = ask(from); good = good && n >= 0; holes = holes || first != from; }
    must("answers", good && !holes, "40 answers in 10 s, as the page asks: each with its first line and as many frames as it says, none let go of between them");
    uint32_t got = 0, keya = 0, wrong = 0;
    bool order = true, kinds = true;
    for (size_t i = 0; i < rows.size(); i++)
    {
        if (i && rows[i].us - rows[i - 1].us > 1000000) order = false;
        if (rows[i].id == 0x07000001) { keya++; continue; }
        if (rows[i].no != sent0 + got) wrong++;
        got++;
        if (rows[i].id == 0x613 ? (rows[i].ext || rows[i].len != 4) : (!rows[i].ext || rows[i].len != 8)) kinds = false;
    }
    must("every-frame", got == sent - sent0 && wrong == 0, "Every frame of the tractor is there once and in order",
         fmt("%u of %u, %u out of place", got, sent - sent0, wrong));
    must("kinds", kinds && keya >= 450 && keya <= 550, "11-bit and 29-bit frames keep their kind and length; the Keya's frames (50 Hz) are there too", fmt("%u of the Keya", keya));
    const uint32_t span = rows.empty() ? 0 : rows.back().us - rows.front().us;
    must("times", order && span > 9000000 && span < 11500000, "Their times go forward and cover the 10 s", fmt("%.2f s", span / 1e6));

    fake::CanFrame over;
    over.id = 0x18FF0002; over.ext = true; over.len = 8; over.overrun = true;
    w.aio.dev.canRx.push_back(over);
    traffic(100);
    ask(from);
    must("lost-counted", missed == 1, "A frame the CAN chip lost is counted once", fmt("%u", missed));

    from = next;
    traffic(8000);                               // the page away for 8 s: more frames than are kept
    const int late = ask(from);
    must("asked-late", late > 0 && first > from && next > first, "Asked too late, the answer begins at the oldest frame it still has: the page counts the ones between",
         fmt("asked %u, begins at %u", from, first));
    for (int n = 300; n >= 300; from = next) n = ask(from);
    const int none = ask(next + 1000000);
    must("restarted", none == 0 && first == next && next >= from && next < from + 100, "Asked for a frame that is not there yet (the module restarted), it says where it is");
    const Http bad = w.http("GET", "/api/can?from=12x"), cut = w.http("GET", "/api/can?from=000000000000000x");
    must("bad-from", bad.code == 400 && cut.code == 400, "A \"from\" that is not a number is refused (400), also a long one", fmt("HTTP %d, %d", bad.code, cut.code));
    must("steering-on", w.engaged(), "Still steering with the Keya");
    reportRules(w);
}

// ---------------------------------------------------------------- the Messages in AgOpenWeb's day log (UDP 9991)
// One datagram: AOWLOG, 1, the module's name, the line's number, millis() now, millis() of the line, the text (tabs)
struct DayLine { std::string name, text; unsigned long n = 0, now = 0, at = 0; bool good = false; };
static DayLine dayLine(const std::string& d)
{
    DayLine l;
    std::vector<std::string> f;
    size_t from = 0;
    while (f.size() < 6) { const size_t t = d.find('\t', from); if (t == std::string::npos) return l; f.push_back(d.substr(from, t - from)); from = t + 1; }
    l.text = d.substr(from);
    l.good = f[0] == "AOWLOG" && f[1] == "1" && d.find('\n') == std::string::npos;
    l.name = f[2]; l.n = strtoul(f[3].c_str(), nullptr, 10); l.now = strtoul(f[4].c_str(), nullptr, 10); l.at = strtoul(f[5].c_str(), nullptr, 10);
    return l;
}

SCENARIO(User::Careful, "careful-day-log", "The module's Messages go to AgOpenWeb's day log: from its start, each once, again when AgOpenWeb comes back, and nowhere with no AgOpenWeb",
         { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    w.run(8000);
    std::set<unsigned long> seen;
    size_t bad = 0, twice = 0, elsewhere = 0;
    unsigned long last = 0;
    bool boot = false;
    for (const auto& p : w.to9991)
    {
        const DayLine l = dayLine(p.line);
        if (!l.good || l.name != "AiO tractor" || l.at > l.now) bad++;
        if (!seen.insert(l.n).second) twice++;
        if (p.dst != w.aow.ip) elsewhere++;
        if (l.text.find("[boot]") != std::string::npos) boot = true;
        last = l.n;
    }
    must("lines", !seen.empty() && bad == 0 && twice == 0 && last == seen.size(), "Its Messages go to UDP 9991, every line once and in order from the first",
         fmt("%zu lines, the last number %lu, %zu bad, %zu twice; first: %s", seen.size(), last, bad, twice, w.to9991.empty() ? "none" : w.to9991[0].line.c_str()));
    must("start-up", boot, "... the ones of its start too, from before AgOpenWeb said hello");
    must("to-the-tablet", elsewhere == 0, "... only to the computer AgOpenWeb runs on (the address of its hello)", fmt("%zu elsewhere", elsewhere));

    // steering does not notice: the loop is not held by a line
    const uint64_t t0 = w.now();
    steerFor(w, 8, 10000);
    size_t close = 0;
    for (size_t i = 1; i < w.to9991.size(); i++) if (w.to9991[i].ms >= t0 && w.to9991[i].ms - w.to9991[i - 1].ms < 20) close++;
    must("one-at-a-time", close == 0, "One line at a time, 25 ms apart at least, while it steers", fmt("%zu closer", close));

    // AgOpenWeb closed: nothing goes out; back again: the lines kept go again from the oldest
    w.aow.on = false;
    w.run(7000);
    const size_t closed = w.to9991.size();
    w.run(10000);
    must("closed-nothing", w.to9991.size() == closed, "With AgOpenWeb closed nothing goes to UDP 9991", fmt("%zu more", w.to9991.size() - closed));
    w.aow.on = true;
    w.run(6000);
    must("back-again", w.to9991.size() > closed && dayLine(w.to9991[closed].line).n <= last, "When AgOpenWeb is back the lines the module still has go again, the oldest first",
         w.to9991.size() > closed ? w.to9991[closed].line : "none");
}

SCENARIO(User::Careful, "careful-day-log-implement", "The seed drill's GPS (Module role: Implement) sends its Messages to AgOpenWeb's day log too, and still nothing to the program's port",
         { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    w.http("POST", "/api/settings", "role=1");
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    const uint32_t to9999 = w.netTo9999;
    w.to9991.clear();
    w.run(10000);
    size_t mine = 0;
    for (const auto& p : w.to9991) if (dayLine(p.line).good && dayLine(p.line).name == "AiO implement") mine++;
    must("named", mine > 0 && mine == w.to9991.size(), "Its lines carry the name of its role: AiO implement", fmt("%zu of %zu", mine, w.to9991.size()));
    must("nothing-to-9999", w.netTo9999 == to9999, "Nothing goes to AgOpenWeb's UDP 9999", fmt("%u", w.netTo9999 - to9999));
}

SCENARIO(User::Careless, "implement-two-computers", "AgOpenWeb open on a PC too, beside the tablet's: the seed drill's GPS keeps to the tablet, and goes to the PC once the tablet is off",
         { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    w.http("POST", "/api/settings", "role=1");
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    w.run(6000);
    const IPAddress pc(192, 168, 5, 20), far(192, 168, 1, 30);
    IPAddress second = far;
    uint64_t next = w.now() + 400;
    w.watchers.push_back([&] {                         // the second computer's hello, at 1 Hz
        if (w.now() < next) return;
        next += 1000;
        fake::UdpPacket p;
        p.us = fake::clockUs;
        p.src = second;
        p.srcPort = 9999;
        p.dst = IPAddress(192, 168, 5, 255);
        p.dstPort = 8888;
        p.data = pgn(200, { 56, 0, 0 });
        w.aow.out.push_back(p);
    });
    const auto count = [&](const auto& list, uint64_t since, IPAddress to) {
        size_t n = 0, other = 0;
        for (const auto& p : list) if (p.ms >= since) (p.dst == to ? n : other)++;
        return std::make_pair(n, other);
    };
    // one with an address of another network, heard first: the tablet takes its place at its first hello
    w.aow.on = false;
    w.run(8000);
    w.aow.on = true;
    w.run(2000);
    const uint64_t tFar = w.now();
    w.run(2000);
    const auto posFar = count(w.to9990, tFar, w.aow.ip);
    must("own-network-first", posFar.first >= 18 && posFar.second == 0, "A computer of another network, heard first, does not keep the tablet out",
         fmt("%zu to the tablet, %zu elsewhere", posFar.first, posFar.second));
    second = pc;
    const uint64_t t0 = w.now();
    w.run(8000);
    const auto pos = count(w.to9990, t0, w.aow.ip), day = count(w.to9991, t0, w.aow.ip);
    must("keeps-to-the-tablet", pos.first >= 75 && pos.second == 0, "Its positions all go to the tablet, the computer it followed first", fmt("%zu to the tablet, %zu elsewhere", pos.first, pos.second));
    must("day-log-too", day.second == 0, "... and its Messages for the day log", fmt("%zu to the tablet, %zu elsewhere", day.first, day.second));
    w.aow.on = false;                                  // the tablet goes off
    w.run(8000);
    const uint64_t t1 = w.now();
    w.run(3000);
    const auto pos1 = count(w.to9990, t1, pc);
    must("then-the-pc", pos1.first >= 25 && pos1.second == 0, "With the tablet off its positions go to the PC", fmt("%zu to the PC, %zu elsewhere", pos1.first, pos1.second));
    bool first = false;
    for (const auto& p : w.to9991) if (p.dst == pc) { first = dayLine(p.line).n == 1; break; }
    must("day-log-from-the-start", first, "... and the Messages it still has, from the oldest");
}
