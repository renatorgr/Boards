/* user_wrong_settings.cpp - wrong settings in AgOpenWeb or on the module's web page.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"

using namespace bench;
using namespace chk;

// The wheels pushed the wrong way, or not at all (a setting that does not match the wiring): how far they go and
// how soon the module gives up. The wheels-did-not-follow check (zSafety.ino steerStuckCheck) is the net here.
// moves: the wheels move (the other way, or past the asked angle); else nothing moves (a driver set wrong)
static void wrongWay(World& w, const char* what, bool moves)
{
    w.ruleRightWay = false;                    // on purpose: the module cannot know which way is right
    w.tractor.x = 0;
    w.aow.guide = false;
    w.aow.setDeg = 10;                         // AgOpenWeb asks for 10 deg right
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    const float from = w.tractor.wheelDeg;
    float far = 0;                             // the wrong way, or past the asked angle (a WAS read backwards)
    uint64_t saidMs = 0;                       // "did not follow" in its Messages: the output is off in the same pass of its loop
    uint32_t stillOn = 0;
    w.watchers.push_back([&]
    {
        far = std::max({ far, -(w.tractor.wheelDeg - from), w.tractor.wheelDeg - w.aow.setDeg });
        if (!saidMs && w.aio.logHas("did not follow", mark)) saidMs = w.now();
        if (saidMs && w.now() - saidMs < 50 && w.outputActive()) stillOn++;
    });
    w.tractor.kmh = 6;
    engage(w, true);
    const uint64_t t0 = w.now();
    w.run(300);
    w.runUntil([&] { return !w.engaged(); }, 4000);
    const uint64_t offMs = w.now() - t0;
    w.run(2000);
    w.watchers.pop_back();
    note("wrong-way", fmt("%s: the wheels went %.1f deg the wrong way or past the asked 10 deg, outputs off after %llu ms", what, far,
                          (unsigned long long)offMs));
    must("gives-up", offMs < 2000, "Stops pushing when the wheels do not go where asked (within 2 s)",
         fmt("%llu ms, %.1f deg the wrong way", (unsigned long long)offMs, far));
    must("off-at-once", stillOn <= 1, "The output is off as it says so, not a pass later", fmt("on for %u ms more", stillOn));
    must("not-far", far < 25, "The wheels go less than 25 deg the wrong way (or past the asked angle) before it stops", fmt("%.1f deg", far));
    tell("says-why", told(w, mark, smark, "did not follow"), "Says the wheels did not follow", lastScreen(w));
    if (moves)
        tell("says-which-setting", told(w, mark, smark, "Invert") || told(w, mark, smark, "other way") || told(w, mark, smark, "wrong way"),
             "Says the wheels went the OTHER way, and to check Invert WAS or Motor direction", logSince(w, mark, 400));
    else
        tell("says-which-setting", told(w, mark, smark, "driver") || told(w, mark, smark, "Danfoss"),
             "Says the wheels did not move at all, and to check the motor driver setting (Cytron / IBT2 / Danfoss)", logSince(w, mark, 400));
}

SCENARIO(User::WrongSettings, "was-not-inverted", "The WAS turns the other way but 'Invert WAS' is not ticked", allKits())
{
    World w(kit);
    w.was.mountedBackwards = true;
    w.startUp();
    wrongWay(w, "WAS backwards", true);
    reportRules(w);
}

SCENARIO(User::WrongSettings, "motor-direction", "The valve coils / motor wires are swapped and 'Motor direction' is not ticked", allKits())
{
    World w(kit);
    w.tractor.wiredBackwards = true;
    w.startUp();
    wrongWay(w, "motor wired backwards", true);
    reportRules(w);
}

SCENARIO(User::WrongSettings, "ibt2-set-as-cytron", "An IBT2 motor driver, AgOpenWeb set to Cytron", { Kit::F9pIbt2 })
{
    World w(kit);
    w.startUp();
    w.aow.sc.cytron = true;
    w.aow.send251();
    w.run(1000);
    w.ruleSteerOnlyWhenAsked = false;          // the Cytron's relay pin is the IBT2's right PWM: "on" means something else here
    const size_t mark = w.aio.logMark();
    float far = 0;
    w.watchers.push_back([&] { far = std::max(far, fabsf(w.tractor.wheelDeg)); });
    w.tractor.kmh = 0;
    w.run(3000);
    note("idle", fmt("autosteer off: the wheels moved %.1f deg by themselves", far));
    must("idle-still", far < 1, "With autosteer off, the wheels stay where they are", fmt("moved %.1f deg", far));
    wrongWay(w, "IBT2 driven as a Cytron", false);
    (void)mark;
    reportRules(w);
}

SCENARIO(User::WrongSettings, "danfoss-not-set", "A Danfoss valve, AgOpenWeb set to a plain Cytron valve", { Kit::F9pDanfoss })
{
    World w(kit);
    w.startUp();
    w.aow.sc.danfoss = false;
    w.aow.send251();
    w.run(1000);
    wrongWay(w, "Danfoss driven as a plain valve", false);
    reportRules(w);
}

SCENARIO(User::WrongSettings, "counts-zero", "Counts per degree 0 sent by the program (AgOpenWeb itself sends 1 to 255)", allKits())
{
    World w(kit);
    w.startUp();
    const double before = w.status()["steerCfg"]["counts"].num();
    const size_t mark = w.aio.logMark();        // before the packet: said when it comes
    w.aow.ss.counts = 0;
    w.aow.send252();
    w.run(1000);
    w.aow.send252();                           // a second one says nothing more
    w.run(1000);
    steerFor(w, 8, 8000);
    const Json st = w.status();
    must("json", w.badStatus == 0, "The web page's status stays valid JSON", w.lastBadStatus);
    const auto s253 = w.aow.heardPgn(253, w.now() - 2000);
    int16_t angle = 0;
    if (!s253.empty() && s253.back().data.size() > 6) angle = (int16_t)(s253.back().data[5] | s253.back().data[6] << 8);
    note("counts-zero", fmt("%llu ms of outputs, wheels within %.1f deg of the asked angle after the first 2 s, PGN 253 angle %d (x0.01 deg), wheels at %.1f deg",
                            (unsigned long long)w.engagedMs, w.maxAbsErrDeg, angle, w.tractor.wheelDeg));
    must("counts-kept", before >= 1 && st["steerCfg"]["counts"].num() == before, "A 0 is not taken: the counts per degree stay as they were",
         fmt("%g, was %g", st["steerCfg"]["counts"].num(), before));
    must("angle-real", fabsf(angle * 0.01f - w.tractor.wheelDeg) < 3, "The wheel angle sent to the program is still the wheels' (no division by zero)",
         fmt("PGN 253 says %.2f deg, the wheels are at %.1f", angle * 0.01f, w.tractor.wheelDeg));
    must("steers", w.engagedMs > 5000 && w.maxAbsErrDeg < 3.0f, "Steers as before, with the counts it had",
         fmt("%llu ms of outputs, worst %.1f deg from the asked angle", (unsigned long long)w.engagedMs, w.maxAbsErrDeg));
    size_t said = 0;
    for (size_t at = w.aio.log.find("Counts per degree 0", mark); at != std::string::npos; at = w.aio.log.find("Counts per degree 0", at + 1)) said++;
    must("says-counts", said == 1, "Says once that counts per degree 0 cannot be used", fmt("said %zu times: ", said) + logSince(w, mark, 300));
    reportRules(w);
}

SCENARIO(User::WrongSettings, "min-above-max-pwm", "Minimum PWM (Min To Move) set above the Max Limit", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.aow.ss.minPwm = 200;
    w.aow.ss.highPwm = 100;
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();   // before the start: said when the settings come
    w.startUp();
    w.tractor.x = -0.5f;
    int top = 0;                               // the highest PWM the driver got
    w.watchers.push_back([&] {
        const auto& d = w.aio.dev;
        for (int pin : { 2, 3 })
            if (d.pwm[pin] > top && !(pin == 3 && kit != Kit::F9pIbt2)) top = d.pwm[pin];
    });
    steerFor(w, 8, 20000);
    w.watchers.pop_back();
    const Json st = w.status();
    note("min-above-max", fmt("low PWM became %g; PWM up to %d; %.2f m off the line after 20 s, worst %.1f deg from the asked angle",
                              st["steerCfg"]["lowPwm"].num(), top, fabsf(w.tractor.x), w.maxAbsErrDeg));
    must("max-limit", top > 0 && top <= 100, "It steers, and the PWM never goes above the Max Limit (100)", fmt("PWM up to %d", top));
    tell("says-pwm", told(w, mark, smark, "PWM") || told(w, mark, smark, "Min"), "Says Min To Move is above the Max Limit", logSince(w, mark, 300));
    w.ruleRightWay = false;                    // a bang-bang valve overshoots: not the module's direction choice
    reportRules(w);
}

SCENARIO(User::WrongSettings, "current-sensor-not-fitted", "'Current sensor' ticked in AgOpenWeb, no sensor fitted", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.aow.sc.current = true;
    w.aow.sc.pulseCountMax = 80;
    w.startUp();
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    steerFor(w, 8, 6000);
    note("current", fmt("%llu ms of steering out of 6 s", (unsigned long long)w.engagedMs));
    tell("says-kickout", told(w, mark, smark, "current"), "Says why autosteer does not come on (the current kickout, all the time)", lastScreen(w));
    tell("says-not-fitted", told(w, mark, smark, "no current sensor") || told(w, mark, smark, "not fitted") || told(w, mark, smark, "nothing on"),
         "Says the current sensor reads as if nothing is fitted", logSince(w, mark, 300));
    const Json st = w.status();
    must("page-says", st["steer"]["kickRest"].num() == 1, "The module's page warns that autosteer cannot come on");
    w.aow.sc.current = false;                  // unticked, as the text says
    w.aow.send251();
    engage(w, false);
    w.run(1500);
    steerFor(w, 8, 4000);                      // the program's AutoSteer button again
    must("then-steers", w.engagedMs > 3000 && w.status()["steer"]["kickRest"].num() != 1, "With the sensor unticked it steers, and the warning is gone",
         fmt("%llu ms of steering out of 4 s", (unsigned long long)w.engagedMs));
    reportRules(w);
}

SCENARIO(User::WrongSettings, "switch-mode-no-switch", "AgOpenWeb set to 'Switch', no steer switch wired", { Kit::PumaCytron, Kit::F9pIbt2, Kit::F9pDanfoss })
{
    World w(kit);
    w.aow.sc.steerSwitch = true;
    w.aow.sc.steerButton = false;
    w.startUp();
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    steerFor(w, 8, 6000);
    must("no-output", w.engagedMs == 0, "Does not steer with the switch open", fmt("%llu ms", (unsigned long long)w.engagedMs));
    // AgOpenWeb learns it from PGN 253: byte 11 bit 1 = the steer switch off (its button follows it)
    const auto s253 = w.aow.heardPgn(253, w.now() - 1000);
    const bool offBit = !s253.empty() && s253.back().data.size() > 11 && (s253.back().data[11] & 2);
    must("reports-switch", offBit, "Tells AgOpenWeb the steer switch is off (PGN 253)", s253.empty() ? "no PGN 253" : fmt("switch byte 0x%02X", s253.back().data[11]));
    (void)mark; (void)smark;
    reportRules(w);
}

SCENARIO(User::WrongSettings, "subnet-while-steering", "Presses 'send subnet' in AgOpenWeb while autosteer is steering", { Kit::PumaCytron, Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    steerFor(w, 8, 4000);
    must("steering", w.engaged(), "Steering before the subnet change");
    w.aow.sendSubnet(192, 168, 5);             // the subnet it is on already
    w.run(500);
    must("same-subnet-no-restart", w.aio.boots == 1, "The subnet it is on already: nothing to do, no restart",
         fmt("%u starts; the module restarted in the field", w.aio.boots));
    if (w.aio.boots > 1) { w.run(6000); steerFor(w, 8, 3000); }
    const unsigned before = w.aio.boots;
    w.aow.sendSubnet(192, 168, 1);
    w.run(500);
    note("restart", fmt("%u starts", w.aio.boots));
    must("refused-while-steering", w.aio.boots == before, "A subnet change is not done while steering (as the XIAO page's own change is not)",
         fmt("%u starts; the module restarted in the field", w.aio.boots));
    reportRules(w);
}

SCENARIO(User::WrongSettings, "subnet-invalid", "AgOpenWeb sends the subnet 0.0.0 (an empty field) with autosteer off", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    w.aow.sendSubnet(0, 0, 0);
    w.run(8000);
    const uint8_t* e = w.aio.dev.eeprom.data();
    note("subnet", fmt("EEPROM subnet now %u.%u.%u, IP %s, %u starts", e[60], e[61], e[62], w.aio.dev.ip.str().c_str(), w.aio.boots));
    must("refuses-0", !(e[60] == 0 && e[61] == 0 && e[62] == 0), "Refuses the subnet 0.0.0 (the XIAO page's change refuses it)",
         fmt("module now at %s: unreachable", w.aio.dev.ip.str().c_str()));
    reportRules(w);
}

SCENARIO(User::WrongSettings, "page-settings-range", "Types values out of range on the module's Settings page", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    const char* bad[] = { "steerMaxKmh=0", "steerMaxKmh=200", "steerMinKmhX10=0", "epochWaitMs=5", "outputMode=7", "softStartX10ms=-1",
                          "steerMaxKmh=abc", "steerMaxKmh=", "tm171YawSign=5" };
    for (const char* b : bad)
    {
        const Http h = w.http("POST", "/api/settings", b);
        must(std::string("refused:") + b, h.code == 400, std::string("Refuses ") + b, fmt("HTTP %d %s", h.code, h.body.substr(0, 80).c_str()));
    }
    const Json s = w.http("GET", "/api/settings").json;
    must("unchanged", s["steerMaxKmh"].num() == 25 || s["settings"]["steerMaxKmh"].num() == 25 || w.http("GET", "/api/settings").body.find("\"steerMaxKmh\":25") != std::string::npos,
         "The settings stay as they were", w.http("GET", "/api/settings").body.substr(0, 200));
    reportRules(w);
}

SCENARIO(User::WrongSettings, "output-mode-for-agopengps", "Uses AgOpenGPS (AgIO) with the module's output set to AgOpenWeb (standard)", { Kit::PumaCytron })
{
    World w(kit);
    w.aow.agio = true;
    w.aow.on = false;                          // the module was set up for AgOpenWeb: output standard
    w.aio.powerOn();
    w.run(1000);
    const Http h = w.http("POST", "/api/settings", "outputMode=0");
    must("saved", h.code == 200, "(bench) the page takes outputMode=0", fmt("HTTP %d %s", h.code, h.body.substr(0, 80).c_str()));
    w.aow.on = true;                           // then AgIO starts
    w.run(6000);
    tell("says-mode", w.aio.logHas("does not read"), "Says AgOpenGPS cannot read the AgOpenWeb sentences", w.aio.logLine("Program:"));
    // the other way: AgOpenGPS already talking (automatic mode), then the mode set to AgOpenWeb on the page
    w.http("POST", "/api/settings", "outputMode=2");
    w.run(3000);
    const size_t mark = w.aio.logMark();
    w.http("POST", "/api/settings", "outputMode=0");
    w.run(6000);
    tell("says-mode-later", w.aio.logHas("does not read", mark), "Says it too when the mode is changed while AgOpenGPS talks", logSince(w, mark, 300));
    reportRules(w);
}

SCENARIO(User::WrongSettings, "wifi-bridge-subnet", "On the XIAO's WiFi (no network cable to the tablet), presses 'send subnet' and scans in the program", { Kit::PumaCytron })
{
    World w(kit);
    wifiTablet(w);                                  // the module's cable goes to a switch with no program on it
    w.startUp();
    const uint32_t before = w.aio.boots;
    const size_t mark = w.aio.logMark();
    w.tab.sendSubnet(192, 168, 4);
    w.tab.scan();
    w.run(6000);
    const Json st = w.status();
    must("no-restart", w.aio.boots == before, "A subnet sent over the XIAO's WiFi does not restart the module", fmt("%u starts", w.aio.boots));
    must("subnet-kept", st["ip"].str() == "192.168.5.126", "The module keeps its subnet (it is for the network cable)", st["ip"].str());
    must("still-answered", !w.tab.heardPgn(126, w.now() - 2500).empty(), "The program on the WiFi is still answered");
    must("no-scan-reply", w.tab.heardPgn(203).empty(), "No scan reply over the WiFi (it would name the cable's subnet)");
    tell("says-why", w.aio.logHas("PGN 201) not done", mark), "Says the subnet from the XIAO's WiFi was not done, and where to change it", logSince(w, mark, 300));
    reportRules(w);
}

// The firmware never goes through the XIAO's port 8080 (the XIAO page has its own way, over the link): the module says so
SCENARIO(User::WrongSettings, "page-through-xiao-firmware", "On the module's page through the XIAO: tries a firmware update and going back, then a restart", { Kit::PumaCytron })
{
    World w(kit);
    w.cableIn = false;
    wifiTablet(w);
    w.startUp();
    std::string hex(3000, 'x');
    const Http ota = w.httpXiao("POST", "/api/ota", hex);
    must("ota-refused", ota.code == 403, "A firmware upload through the XIAO is refused", fmt("HTTP %d %s", ota.code, ota.body.substr(0, 160).c_str()));
    tell("ota-says-where", ota.body.find("XIAO page") != std::string::npos, "... and says to use the XIAO page", ota.body.substr(0, 200));
    const Http rev = w.httpXiao("POST", "/api/revert");
    must("revert-refused", rev.code == 403, "Going back to the previous firmware through the XIAO is refused", fmt("HTTP %d %s", rev.code, rev.body.substr(0, 160).c_str()));
    must("no-restart", w.aio.boots == 1, "No restart from those", fmt("%u starts", w.aio.boots));
    const Http st = w.httpXiao("GET", "/api/status");
    must("still-serves", st.code == 200 && st.jsonOk, "The page still answers through the XIAO after them", fmt("HTTP %d", st.code));
    const Http rb = w.httpXiao("POST", "/api/reboot");
    must("restart-answer", rb.code == 200 && rb.jsonOk && rb.json["ok"].num() == 1, "A restart through the XIAO: its answer reaches the phone first",
         fmt("HTTP %d %s", rb.code, rb.body.substr(0, 100).c_str()));
    w.run(5000);
    must("restarted", w.aio.boots == 2, "... and the module restarts", fmt("%u starts", w.aio.boots));
    w.run(4000);
    const Http after = w.httpXiao("GET", "/api/status");
    must("serves-after", after.code == 200, "The page answers through the XIAO after the restart", fmt("HTTP %d", after.code));
    reportRules(w);
}

SCENARIO(User::WrongSettings, "implement-on-tractor-module", "Chooses Implement (Settings > Module role) on the tractor's own module and restarts it, then tries to steer", { Kit::PumaCytron })
{
    World w(kit);
    w.startUp();
    Http h = w.http("POST", "/api/settings", "role=7");
    must("refused-7", h.code == 400, "Refuses a role that does not exist", fmt("HTTP %d %s", h.code, h.body.substr(0, 80).c_str()));
    h = w.http("POST", "/api/settings", "role=1");
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    const uint64_t e0 = w.engagedMs;
    const uint32_t gga = w.aow.nmeaGga;
    w.run(8000);
    steerFor(w, 8, 10000);
    must("no-steer", w.engagedMs == e0, "Never steers: the mistake fails safe", fmt("%llu ms of outputs", (unsigned long long)(w.engagedMs - e0)));
    must("no-gps", w.aow.nmeaGga == gga, "AgOpenWeb gets no GPS from it (it shows no position: the driver sees something is wrong)",
         fmt("%u GGA", w.aow.nmeaGga - gga));
    const Json st = w.status();
    tell("page-says", st["impl"]["on"].num() == 1 && w.aio.logHas("[boot] Implement mode"),
         "Its page (now at .130 / aio-implement.local) and Messages say it is an implement's GPS", w.aio.logLine("Implement"));
    // put right: Tractor, restart, steers
    engage(w, false);
    w.http("POST", "/api/settings", "role=0");
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 3; }, 6000);
    w.run(8000);
    w.aow.sendSettings();
    w.run(1000);
    const uint64_t e1 = w.engagedMs;
    steerFor(w, 8, 8000);
    must("fixed", w.engagedMs - e1 > 5000 && w.aio.dev.ip == IPAddress(192, 168, 5, 126), "Back to Tractor and restarted, it steers again at .126",
         fmt("%llu ms, IP %s", (unsigned long long)(w.engagedMs - e1), w.aio.dev.ip.str().c_str()));
    reportRules(w);
}

// The Keya's soft step (Settings tab, firmware README "A Keya that shakes on the line") with a value that is none of them,
// a record damaged by the power, and chosen on a tractor with a valve: a valve below its Min To Move does not turn the
// wheels at all, so soft there would stop them short of the angle
SCENARIO(User::WrongSettings, "keya-soft-wrong-value", "The Keya's soft step sent as 5, -1, a word or nothing: refused, the one in use stays; a damaged record reads as off",
         { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    must("good", w.http("POST", "/api/settings", "keyaSoft=2").code == 200, "(bench) 1 deg chosen", "");
    w.run(500);                                    // (its line in the Messages is out)
    for (const char* bad : { "5", "-1", "very soft", "", "2.5", "260" })
    {
        const size_t mark = w.aio.logMark();
        const Http h = w.http("POST", "/api/settings", std::string("steerMaxKmh=10&keyaSoft=") + bad);
        const Http after = w.http("GET", "/api/settings");
        w.run(200);
        must(fmt("refused-%s", bad), h.code == 400 && h.body.find("keyaSoft") != std::string::npos && after.json["settings"]["keyaSoft"].num() == 2 && after.json["settings"]["steerMaxKmh"].num() == 25 && !w.aio.logHas("Keya soft", mark),
             "Refused by its name, and nothing sent with it is taken", fmt("'%s': HTTP %d %s, keyaSoft %g, maximum speed %g", bad, h.code, h.body.substr(0, 80).c_str(), after.json["settings"]["keyaSoft"].num(), after.json["settings"]["steerMaxKmh"].num()));
    }
    w.aio.powerOff();
    w.aio.dev.eeprom[306] = 9;                     // a step no firmware has...
    w.aio.dev.eeprom[307] = 9 ^ 0xA5;              // ...in a record that reads whole
    w.run(500);
    w.aio.powerOn();
    w.run(8000);
    must("too-high", w.http("GET", "/api/settings").json["settings"]["keyaSoft"].num() == 0, "A step that does not exist in the EEPROM reads as off", "");
    must("again", w.http("POST", "/api/settings", "keyaSoft=4").code == 200, "(bench) 3 deg chosen", "");
    w.aio.powerOff();
    w.aio.dev.eeprom[307] ^= 0x10;
    w.run(500);
    w.aio.powerOn();
    w.run(8000);
    must("damaged", w.http("GET", "/api/settings").json["settings"]["keyaSoft"].num() == 0 && !w.aio.logHas("driven soft near"), "A damaged record reads as off", "");
    reportRules(w);
}

SCENARIO(User::WrongSettings, "keya-soft-on-a-valve", "The Keya's soft step chosen on a tractor with no Keya: the valve or motor keeps its whole Min To Move",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.tractor.maxRateDps = 0;                      // wheels held still: the PWM read is the module's own
    w.ruleRightWay = false;
    w.aow.ss.kp = 20;
    w.startUp();
    w.aow.guide = false;
    w.aow.setDeg = 0.5f;
    w.tractor.kmh = 3;
    w.run(500);
    engage(w, true);
    w.run(1500);
    const auto pwm = [&] { const uint64_t t0 = w.now(); w.run(500); int m = -1; for (const auto& p : w.aow.heardPgn(253, t0)) if (p.data.size() > 12) m = p.data[12]; return m; };
    const int off = pwm();
    const Http h = w.http("POST", "/api/settings", "keyaSoft=4");
    w.run(300);
    const int soft = pwm();
    must("not-used", w.engaged() && h.code == 200 && off >= w.aow.ss.minPwm && abs(soft - off) <= 1, "Half a degree off, the output is the same with it on", fmt("PWM %d, %d with the Keya's soft step at 3 deg", off, soft));
    reportRules(w);
}

// A Keya with no WAS and 'Invert WAS' ticked: as in the AiO firmware, Invert WAS stops the zero being learned from the GPS
// (zKeyaZero.ino). The screen must say to set it on the web page, not to drive straight for ever.
SCENARIO(User::WrongSettings, "keya-no-was-invert-was", "A Keya with no WAS and 'Invert WAS' ticked: the zero is never learned driving; the screen says to set it on the web page", { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;
    w.aow.sc.singleWas = false;
    w.aow.sc.invertWas = true;
    w.tractor.wheelbase = 3.20f;
    w.startUp();
    w.tractor.kmh = 6;
    w.run(6000);
    Json st = w.status();
    must("not-learned", !st["steer"]["kzKnown"].b && st["steer"]["keya"]["zero"]["wait"].str() == "invert",
         "Not learned driving straight; the page says why (invert)", st["steer"]["keya"]["zero"]["wait"].str());
    const size_t mark = w.aio.logMark(), smark = w.aow.screen.size();
    engage(w, true);
    w.run(2000);
    must("told", told(w, mark, smark, "Invert WAS"), "Says on AgOpenWeb's screen to set the zero on the web page (Invert WAS on)", lastScreen(w));
    engage(w, false);
    w.tractor.kmh = 0;
    w.run(1500);
    const Http h = w.http("POST", "/api/keya", "act=zero");
    st = w.status();
    must("button", h.code == 200 && st["steer"]["kzKnown"].b, "The page's button sets it", fmt("HTTP %d %s", h.code, h.body.c_str()));
    reportRules(w);
}

// The Danfoss box of the program left ticked from a valve, a Keya fitted since: its output is not the valve's half voltage
SCENARIO(User::WrongSettings, "keya-danfoss-ticked", "A Keya with the program's Danfoss still ticked: it steers as any Keya, both ways, and stands still on the line", { Kit::Um982Keya })
{
    World w(kit);
    w.aow.sc.danfoss = true;
    w.aow.guide = false;
    w.aow.setDeg = 0;
    w.startUp();
    steerFor(w, 8, 4000);
    must("still", w.engaged() && fabsf(w.tractor.wheelDeg) < 1, "Asked for 0 degrees with the wheels straight, they stay there", fmt("%.1f deg, engaged %d", w.tractor.wheelDeg, (int)w.engaged()));
    w.aow.setDeg = -6;
    w.run(4000);
    must("left", w.engaged() && fabsf(w.tractor.wheelDeg + 6) < 1, "Asked for 6 degrees to the left it goes there", fmt("%.1f deg", w.tractor.wheelDeg));
    w.aow.setDeg = 6;
    w.run(4000);
    must("right", w.engaged() && fabsf(w.tractor.wheelDeg - 6) < 1, "And 6 to the right", fmt("%.1f deg", w.tractor.wheelDeg));
    reportRules(w);
}

// Ackermann for a steering that turns more to the left for the same angle: the zero that follows the GPS is on the motor's scale
SCENARIO(User::WrongSettings, "keya-zero-ackermann", "A Keya without a WAS and Ackermann at 80 %, right for this steering: a long bend to the left does not move its zero", { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;
    w.aow.sc.singleWas = false;
    w.aow.ss.ackerman = 80;
    w.keya.leftRatio = 1.25f;
    w.tractor.wheelbase = 3.20f;
    w.startUp();
    w.tractor.kmh = 7;
    w.run(12000);
    Json st = w.status();
    must("found", st["steer"]["kzKnown"].b && fabs(st["steer"]["was"].num()) < 0.4, "Its zero is found driving straight", fmt("%.2f deg", st["steer"]["was"].num()));
    w.tractor.handDps = -2;
    w.run(2000);
    w.tractor.handDps = 0;
    w.run(60000);
    st = w.status();
    must("bend", fabs(st["steer"]["was"].num() - w.tractor.wheelDeg) < 0.35, "After a minute of bend to the left the angle is the wheels' own", fmt("%.2f deg read, %.2f real", st["steer"]["was"].num(), w.tractor.wheelDeg));
    reportRules(w);
}

// Each position's wheel angle from the heading is off by degrees at walking pace, either way alike: the zero must stay
SCENARIO(User::WrongSettings, "keya-zero-ackermann-noise", "A Keya without a WAS, Ackermann at 60 %, straight on at 4 km/h with a noisy heading: its zero stays", { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;
    w.aow.sc.singleWas = false;
    w.aow.ss.ackerman = 60;
    w.keya.leftRatio = 1.67f;
    w.rx.headingNoiseDeg = 0.25f;
    w.startUp();
    w.tractor.kmh = 4;
    w.run(60000);
    must("found", w.status()["steer"]["kzKnown"].b, "Its zero is found driving straight");
    double sum = 0;
    for (int i = 0; i < 60; i++) { w.run(1000); sum += w.status()["steer"]["was"].num(); }
    must("stays", fabs(sum / 60) < 0.4, "A minute of straight: 0 degrees", fmt("%.2f deg on average", sum / 60));
    reportRules(w);
}

// The motor far from where it began and the program's WAS offset with it: more than 16 bits
SCENARIO(User::WrongSettings, "keya-far-from-its-start", "A Keya without a WAS whose count is near its end, and a WAS offset: the zero set on the page reads 0", { Kit::Um982Keya })
{
    World w(kit);
    w.was.noLowWire = true;
    w.aow.sc.singleWas = false;
    w.aow.ss.wasOffset = -1500;
    w.keya.motorDeg = -3200;
    w.startUp();
    w.run(1500);
    const Http h = w.http("POST", "/api/keya", "act=zero");
    w.run(300);
    const Json st = w.status();
    must("zero", h.code == 200 && fabs(st["steer"]["was"].num()) < 0.2, "The wheels straight and the button pressed: 0 degrees", fmt("HTTP %d, %.2f deg", h.code, st["steer"]["was"].num()));
    reportRules(w);
}
