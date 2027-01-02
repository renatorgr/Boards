/* user_tractor_can.cpp - a tractor sold ready for autosteer, steered through its own CAN bus (zTractorCan.ino, Settings >
   Steering > "Tractor's own steering"): a careful user on every brand, a careless one who chooses, connects and sets things
   wrong, and what fails in the field.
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
typedef CanTractor CT;
const char* const KEY[] = { "none", "claas", "valtra", "case", "fendt", "jcb", "lindner", "cat-late", "cat-early" };
const uint8_t ADDRESS[] = { 0, 0x1E, 0x1C, 0xAA, 0x2C, 0xAB, 0xF0, 0x1C, 0x2C };     // the address each tractor expects the module at

KitInfo canKit(uint8_t steerMode, Gnss g = Gnss::UM982)
{
    KitInfo k = info(Kit::Own);
    k.gnss = g;
    k.act = Act::Can;
    k.steerMode = steerMode;
    return k;
}

// No WAS and no motor on the board: only the CAN wires. Started, with the brand chosen on the page
void start(World& w, int brand, int chosen = -1)
{
    w.ct.brand = brand;
    w.was.unplugged = true;
    w.startUp();
    const Http h = w.http("POST", "/api/settings", "tractorBrand=" + std::to_string(chosen < 0 ? brand : chosen));
    must("chosen", h.code == 200, "(bench) the brand is taken at once", fmt("HTTP %d", h.code));
    w.tractor.kmh = 8;
    w.run(2500);
}

void steersTo(World& w, float set, const char* key = "steers")
{
    w.aow.guide = false;
    w.aow.setDeg = set;
    w.run(3500);
    const Json st = w.status();
    must(key, w.engaged() && fabsf(w.tractor.wheelDeg - set) < 1.0f, "Steers: the wheels go within 1 deg of the angle asked",
         fmt("asked %.0f, wheels %.2f, engaged %d, cut-off '%s' %s", set, w.tractor.wheelDeg, (int)w.engaged(), st["steer"]["off"].str().c_str(), st["steer"]["offTxt"].str().c_str()));
    must("angle", fabs(st["steer"]["was"].num() - w.tractor.wheelDeg) < 1.0, "The angle sent to the program is the wheels', within 1 deg",
         fmt("%.2f, wheels %.2f", st["steer"]["was"].num(), w.tractor.wheelDeg));
}

// Tries AutoSteer: the module must not steer, and must say why on the program's screen and on its page
void inVain(World& w, const char* text, const char* what)
{
    const size_t smark = w.aow.screen.size();
    const uint32_t cmds = w.ct.steerCmds;
    w.aow.guide = false;
    w.aow.setDeg = 10;
    engage(w, true);
    w.run(2000);
    const Json st = w.status();
    must("never-steers", !w.engaged() && w.ct.steerCmds == cmds, "Does not steer, no \"steer\" command is sent", fmt("%u commands", w.ct.steerCmds - cmds));
    must("told-screen", w.aow.screenHas(text, smark), std::string("The program's screen says ") + what, lastScreen(w));
    must("told-page", st["steer"]["tractor"]["block"].b && st["steer"]["tractor"]["why"].str().find(text) != std::string::npos, std::string("The page says ") + what,
         st["steer"]["tractor"]["why"].str());
    engage(w, false);
    w.run(500);
}

void ends(World& w)
{
    must("right-messages", w.ct.badCmds == 0, "Only the brand's own messages are sent", w.ct.badFirst);
    std::string longest;
    for (const std::string& t : w.aow.screen) if (t.size() >= 60) longest = t;
    must("screen-text-whole", longest.empty(), "Every text on the program's screen fits (60 characters)", longest);
    const auto& d = w.aio.dev;
    must("motor-output-off", d.pwm[5] <= 0, "The board's own motor output stays off", fmt("PWM %d", d.pwm[5]));
    reportRules(w);
}

// ---------------------------------------------------------------- the careful user, every brand
void careful(int brand)
{
    // the steer switch mode, the receiver and the loop rate change with the brand: they must not matter
    World w(canKit((uint8_t)(brand == CT::Jcb ? 0 : brand == CT::Lindner ? 1 : 2), brand % 2 ? Gnss::UM982 : Gnss::F9P));
    const bool button = w.ki.steerMode == 2 && brand != CT::Fendt;
    w.ct.brand = brand;
    w.was.unplugged = true;
    w.startUp();
    w.run(2000);
    must("silent-by-default", w.canSent == 0, "With no brand chosen nothing is sent on the tractor's bus", fmt("%u frames", w.canSent));

    size_t lmark = w.aio.log.size();
    const Http h = w.http("POST", "/api/settings", std::string("tractorBrand=") + std::to_string(brand) + (brand % 3 == 0 ? "&steerLoop100=1" : ""));
    must("chosen", h.code == 200, "Takes the brand at once, no restart", fmt("HTTP %d", h.code));
    w.tractor.kmh = 8;
    w.run(2500);
    Json st = w.status();
    must("heard", st["steer"]["tractor"]["heard"].b && st["steer"]["tractor"]["ready"].b && !st["steer"]["tractor"]["block"].b, "Hears the tractor's steering and says it is ready",
         st["steer"]["tractor"]["why"].str());
    must("told", w.aio.logHas("steering heard on the CAN bus: ready", lmark), "...and in the Messages");
    must("address", w.ct.claims >= 1 && w.ct.claimedAs == ADDRESS[brand], "Claims the address this tractor expects", fmt("%u claims, 0x%02X", w.ct.claims, w.ct.claimedAs));
    const uint32_t idle = w.ct.idleCmds;
    w.run(2000);
    must("25-hz", w.ct.idleCmds - idle >= 48 && w.ct.idleCmds - idle <= 52 && w.ct.steerCmds == 0, "\"Do not steer\" at 25 Hz while autosteer is off",
         fmt("%u in 2 s, %u \"steer\"", w.ct.idleCmds - idle, w.ct.steerCmds));

    // the driver turns the wheels: the angle follows
    driveWheels(w, -12, 1500);
    st = w.status();
    must("angle-by-hand", fabs(st["steer"]["was"].num() + 12) < 0.3, "The wheel angle is the tractor's, autosteer off", fmt("%.2f deg", st["steer"]["was"].num()));
    engage(w, true);
    w.aow.guide = false;
    w.aow.setDeg = -12;
    w.run(100);
    w.runUntil([&] { return w.engaged(); }, 1500);
    float jump = 0;
    for (int i = 0; i < 20; i++) { w.run(20); jump = fmaxf(jump, fabsf(w.tractor.wheelDeg + 12)); }
    must("no-jump", w.engaged() && jump < 0.6f, "Engages from where the wheels are, without a jump", fmt("%.2f deg", jump));
    steersTo(w, 6);
    steersTo(w, -6);
    steersTo(w, 0);
    must("page-steers", w.status()["steer"]["tractor"]["on"].b, "The page says the tractor is steering");

    if (button)
    {
        w.ct.press(w.now());
        const uint64_t off = msUntilOff(w, 1000);
        must("button-off", off <= 300, "The tractor's own button turns it off", fmt("%llu ms", (unsigned long long)off));
        w.run(300);
        w.aow.engage = false;                      // (the program follows the module's switch)
        w.run(2000);
        must("button-stays-off", !w.engaged(), "...and it stays off");
        w.ct.press(w.now());
        w.run(300);
        w.aow.engage = true;
        w.run(1500);
        must("button-on", w.engaged(), "...and on again, with the program's steer switch on Button");
        w.run(1000);
        must("button-once", w.engaged(), "One press counts once, however often its message comes");
    }

    // a hand on the wheel: the tractor lets go, and so does the module
    size_t smark = w.aow.screen.size();
    w.tractor.handDps = 40;
    const uint64_t off = msUntilOff(w, 1000);
    w.run(200);
    w.tractor.handDps = 0;
    must("hand", off <= 200, "The wheel turned by hand: off", fmt("%llu ms", (unsigned long long)off));
    w.run(300);
    must("hand-told", w.aow.screenHas("switched its steering off", smark), "...and the screen says so", lastScreen(w));
    const uint32_t cmds = w.ct.steerCmds;
    w.run(1500);
    must("hand-stays-off", !w.engaged() && w.ct.steerCmds == cmds, "...and it does not come back by itself", fmt("%u commands", w.ct.steerCmds - cmds));
    engage(w, false);
    w.run(1000);
    engage(w, true);
    steersTo(w, 4, "steers-again");

    // the plug out while it steers
    smark = w.aow.screen.size();
    w.ct.canWired = false;
    w.run(1300);
    must("plug-out", !w.status()["steer"]["active"].b, "The CAN plug out while it steers: autosteer off within 1.3 s");
    must("plug-out-told", w.aow.screenHas("not heard on the CAN bus", smark), "...and the screen says so", lastScreen(w));
    engage(w, false);
    w.run(300);
    w.ct.canWired = true;
    w.run(1500);
    engage(w, true);
    steersTo(w, 3, "steers-after-plug");
    engage(w, false);
    w.run(500);

    // another day
    w.tractor.kmh = 0;
    w.aio.powerOff();
    w.run(500);
    w.startUp();
    w.tractor.kmh = 8;
    w.run(1500);
    must("kept", w.status()["steer"]["tractor"]["brand"].num() == brand, "The choice is kept after a restart");
    engage(w, true);
    steersTo(w, -5, "steers-next-day");
    engage(w, false);
    w.run(500);

    must("aow-codes-none", w.status()["aow"].size() == 0, "/api/status: AgOpenWeb's left / right balance is not taken while the tractor's own steering is used");

    // and off again: nothing more is sent
    must("off", w.http("POST", "/api/settings", "tractorBrand=0").code == 200, "(bench) the brand set back to off");
    w.run(200);
    must("aow-codes-back", w.status()["aow"].size() == 1, "... and is again with the brand off");
    const uint32_t sent = w.canSent;
    w.run(2000);
    must("silent-again", w.canSent == sent, "Set back to off: nothing more is sent on the bus", fmt("%u frames", w.canSent - sent));
    ends(w);
}

struct AddBrands
{
    AddBrands()
    {
        static const char* const NAME[] = { "", "a Claas", "a Valtra / Massey Ferguson / McCormick", "a Case IH / New Holland", "a Fendt", "a JCB", "a Lindner", "a Cat MT (late)", "a Cat MT (early)" };
        for (int b = CT::Claas; b <= CT::CatEarly; b++)
            registry().push_back({ User::Careful, std::string("tractor-can-") + KEY[b],
                                   std::string("Connects the CAN wires to ") + NAME[b] + " sold ready for autosteer and chooses its brand on the page: no WAS and no motor on the board",
                                   { Kit::Own }, [b](Kit) { careful(b); } });
    }
} addBrands;
}

SCENARIO(User::Careful, "tractor-can-cat-reverse", "A Cat MT steered in reverse: the curve goes the other way, as its own firmware says", { Kit::Own })
{
    World w(canKit(2));
    w.ruleRightWay = false;                        // (it steers to the angle asked turned round, on purpose)
    start(w, CT::CatLate);
    engage(w, true);
    steersTo(w, 5);
    w.ct.reverse = true;
    w.aow.setDeg = 5;
    w.run(3000);
    must("turned-round", fabsf(w.tractor.wheelDeg + 5) < 1.0f, "Backwards: 5 deg to the right is steered 5 deg to the left", fmt("%.2f deg", w.tractor.wheelDeg));
    ends(w);
}

SCENARIO(User::Careful, "tractor-can-fendt-standing", "A Fendt engaged on the screen at a standstill (it lets go when it is not told to steer)", { Kit::Own })
{
    World w(canKit(0));
    start(w, CT::Fendt);
    w.tractor.kmh = 0;
    w.run(1000);
    const float from = w.tractor.wheelDeg;
    w.ruleSteerOnlyWhenAsked = false;              // (the rule takes a program's 0 km/h for "stop": not for a Fendt)
    w.aow.guide = false;
    w.aow.setDeg = 10;
    engage(w, true);
    w.run(3000);
    must("engaged", w.engaged() && fabsf(w.tractor.wheelDeg - from) < 0.3f, "Engaged, and the wheels stay where they are while it stands", fmt("engaged %d, moved %.2f deg", (int)w.engaged(), w.tractor.wheelDeg - from));
    w.tractor.kmh = 6;
    w.run(500);
    w.ruleSteerOnlyWhenAsked = true;
    steersTo(w, 10);
    ends(w);
}

// ---------------------------------------------------------------- the careless user
SCENARIO(User::Careless, "tractor-can-other-brand", "Chooses Claas on a New Holland", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::CaseNH, CT::Claas);
    inVain(w, "another brand's steering", "another brand's steering is on the bus");
    must("names-it", w.status()["steer"]["tractor"]["other"].str().find("New Holland") != std::string::npos, "The page names the brand it hears", w.status()["steer"]["tractor"]["other"].str());
    must("fixed", w.http("POST", "/api/settings", "tractorBrand=3").code == 200, "(bench) the right brand chosen");
    w.run(2500);
    w.ct.badCmds = 0;
    engage(w, true);
    steersTo(w, 5);
    ends(w);
}

SCENARIO(User::Careless, "tractor-can-not-connected", "Chooses the brand with the CAN wires swapped (H on L): nothing on the bus", { Kit::Own })
{
    World w(canKit(1));
    w.ct.canWired = false;
    start(w, CT::Valtra);
    w.run(4000);
    must("told-messages", w.aio.logHas("No Valtra / Massey Ferguson / McCormick steering heard on the CAN bus"), "The Messages say nothing is heard");
    inVain(w, "not heard on the CAN bus", "the tractor's steering is not heard");
    must("sends-nothing", w.canSent == 0, "Nothing is sent before something is heard: on swapped wires it would only disturb the tractor's own bus", fmt("%u frames", w.canSent));
    w.ct.canWired = true;                          // H and L put right, nothing restarted
    w.run(1500);
    must("claims-then", w.ct.claims >= 1 && w.ct.claimedAs == ADDRESS[CT::Valtra], "The wires put right: it claims its address by itself", fmt("%u claims, 0x%02X", w.ct.claims, w.ct.claimedAs));
    engage(w, true);
    steersTo(w, 5);
    w.ct.canWired = false;
    w.run(4000);
    const uint32_t sent = w.canSent;
    w.run(2000);
    must("silent-again", w.canSent == sent, "Unplugged again: after 3 s nothing more is sent", fmt("%u frames in 2 s", w.canSent - sent));
    ends(w);
}

SCENARIO(User::Careless, "tractor-can-switched-off", "The tractor's autosteer not switched on in the cab, a steer switch left on; then switched on", { Kit::Own })
{
    World w(canKit(1));
    w.ct.switchOn = false;
    start(w, CT::Jcb);
    inVain(w, "not ready", "the tractor's steering is not ready");
    engage(w, true);
    w.run(500);
    w.ct.switchOn = true;
    w.run(3000);
    must("not-by-itself", !w.engaged(), "Switched on in the cab with the steer switch left on: it does not start by itself");
    engage(w, false);
    w.run(500);
    engage(w, true);
    steersTo(w, 5);
    ends(w);
}

SCENARIO(User::Careless, "tractor-can-wrong-settings", "The program's settings for a motor left in: Invert motor direction, Invert WAS, Danfoss, a gain far too high, few counts", { Kit::Own })
{
    World w(canKit(2));
    w.aow.sc.motorDir = w.aow.sc.invertWas = w.aow.sc.danfoss = true;
    w.aow.ss.kp = 255;
    w.aow.ss.minPwm = 60;
    start(w, CT::Claas);
    engage(w, true);
    steersTo(w, 8);
    steersTo(w, -8);
    float lo = 90, hi = -90;
    for (int i = 0; i < 100; i++) { w.run(20); lo = fminf(lo, w.tractor.wheelDeg); hi = fmaxf(hi, w.tractor.wheelDeg); }
    must("no-swinging", hi - lo < 0.5f, "The wheels do not swing round the angle asked", fmt("%.2f deg", hi - lo));
    // one count a degree (a number typed wrong): each step is a degree, and one more than it takes went past and back
    steersTo(w, 0);
    engage(w, false);
    w.aow.ss.counts = 1;
    w.aow.sendSettings();
    w.run(500);
    engage(w, true);
    w.aow.setDeg = 8.3f;
    w.run(4000);
    must("steers-1", w.engaged(), "One count a degree: autosteer stays on");
    lo = 1e9f; hi = -1e9f;
    for (int i = 0; i < 200; i++) { w.run(7); lo = fminf(lo, w.ct.cmdDeg * w.ct.perDeg); hi = fmaxf(hi, w.ct.cmdDeg * w.ct.perDeg); }
    must("no-swinging-1", hi - lo < 0.5f, "One count a degree: the curve asked stays still", fmt("%.0f counts", hi - lo));
    ends(w);
}

SCENARIO(User::Careless, "tractor-can-button-mode-none", "Presses the tractor's own button with the program's steer switch set to None", { Kit::Own })
{
    World w(canKit(0));
    start(w, CT::CaseNH);
    size_t smark = w.aow.screen.size();
    w.ct.press(w.now());
    w.run(1500);
    must("does-not-start", !w.engaged(), "It does not start autosteer");
    must("told", w.aow.screenHas("choose Button in steer settings", smark), "The screen says what to choose", lastScreen(w));
    engage(w, true);
    steersTo(w, 5);
    smark = w.aow.screen.size();
    w.ct.press(w.now());
    const uint64_t off = msUntilOff(w, 1000);
    must("stops", off <= 300, "While it steers the button turns it off all the same", fmt("%llu ms", (unsigned long long)off));
    w.run(300);
    must("told-off", w.aow.screenHas("the tractor's steer button", smark), "...and the screen says so", lastScreen(w));
    ends(w);
}

SCENARIO(User::Careless, "tractor-can-with-a-keya", "Chooses a tractor brand on a tractor steered by a Keya", { Kit::Um982Keya })
{
    World w(kit);
    w.startUp();
    const uint32_t claims = w.ct.claims;
    const Http h = w.http("POST", "/api/settings", "tractorBrand=3");
    must("taken", h.code == 200, "(bench) the choice is taken", fmt("HTTP %d", h.code));
    w.run(200);
    must("told", w.aio.logHas("a Keya is on the CAN bus and steers"), "The Messages say the Keya steers and the tractor's is not used");
    w.tractor.kmh = 8;
    w.run(1000);
    must("not-used", !w.status()["steer"]["tractor"]["used"].b && w.ct.claims == claims, "The page says the choice is not used");
    w.aow.guide = false;
    w.aow.setDeg = 6;
    engage(w, true);
    w.run(3500);
    must("keya-steers", w.engaged() && fabsf(w.tractor.wheelDeg - 6) < 1.5f, "The Keya steers as before", fmt("%.2f deg", w.tractor.wheelDeg));
    reportRules(w);
}

SCENARIO(User::Careless, "tractor-can-on-a-valve-tractor", "Chooses a tractor brand on a tractor with a valve on the board and no CAN: then sets it back", valveKits())
{
    World w(kit);
    w.startUp();
    must("taken", w.http("POST", "/api/settings", "tractorBrand=2").code == 200, "(bench) the choice is taken");
    w.tractor.kmh = 8;
    w.run(2000);
    w.aow.guide = false;
    w.aow.setDeg = 8;
    const size_t smark = w.aow.screen.size();
    engage(w, true);
    w.run(3000);
    must("valve-off", !w.engaged() && fabsf(w.tractor.wheelDeg) < 0.1f, "The valve is never driven", fmt("%.2f deg", w.tractor.wheelDeg));
    must("told", w.aow.screenHas("not heard on the CAN bus", smark), "The screen says the tractor's steering is not heard", lastScreen(w));
    engage(w, false);
    w.run(500);
    must("back", w.http("POST", "/api/settings", "tractorBrand=0").code == 200, "(bench) back to off");
    w.run(1500);
    engage(w, true);
    w.run(4000);
    must("steers-as-before", w.engaged() && fabsf(w.tractor.wheelDeg - 8) < 1.5f, "Set back to off: the valve steers as before", fmt("%.2f deg", w.tractor.wheelDeg));
    reportRules(w);
}

SCENARIO(User::Careless, "tractor-can-changed-while-steering", "Changes the brand, and restores the defaults, while autosteer steers", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::Lindner);
    engage(w, true);
    steersTo(w, 3);
    const Http a = w.http("POST", "/api/settings", "tractorBrand=1"), b = w.http("POST", "/api/settings", "defaults=1");
    must("refused", a.code == 409 && b.code == 409, "Refused: disengage it first", fmt("HTTP %d, %d", a.code, b.code));
    steersTo(w, -3, "steers-on");
    must("wrong-value", w.http("POST", "/api/settings", "tractorBrand=9").code == 400, "A brand that does not exist is refused");
    engage(w, false);
    w.run(500);
    must("defaults", w.http("POST", "/api/settings", "defaults=1").code == 200 && w.status()["steer"]["tractor"]["brand"].num() == 0, "Restore defaults sets it back to off");
    ends(w);
}

SCENARIO(User::Careless, "tractor-can-and-wheel-imu", "Chooses the wheel IMU for the wheel angle and a tractor brand too", { Kit::Own })
{
    World w(canKit(2));
    w.wimu.fitted = true;
    start(w, CT::Valtra);
    must("both", w.http("POST", "/api/settings", "wasFrom=1").code == 200, "(bench) both are chosen");
    w.run(500);
    must("tractor-wins", w.status()["steer"]["imuWas"].num() == 0, "The tractor's own angle is used");
    engage(w, true);
    steersTo(w, 5);
    ends(w);
}

SCENARIO(User::Careless, "tractor-can-implement", "Makes the module an implement's GPS with a brand still chosen", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::Claas);
    must("role", w.http("POST", "/api/settings", "role=1").code == 200, "(bench) the role is taken");
    w.tractor.kmh = 0;
    w.aio.powerOff();
    w.run(500);
    const uint32_t sent = w.canSent;
    w.aio.powerOn();
    w.run(8000);
    must("nothing-sent", w.canSent == sent, "An implement's module sends nothing on the CAN bus", fmt("%u frames", w.canSent - sent));
}

SCENARIO(User::Careless, "tractor-can-second-guidance", "Leaves the tractor's other guidance system on the bus: it steers too", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::CaseNH);
    engage(w, true);
    steersTo(w, 5);
    uint64_t last = 0;
    bool rival = true;
    w.watchers.push_back([&] {                     // its command to the same controller, from another address
        if (!rival || w.now() - last < 100) return;
        last = w.now();
        fake::CanFrame f;
        f.id = 0x0CAD081C; f.ext = true; f.len = 8;
        const uint8_t b[8] = { 0x80, 0x7D, 253, 255, 255, 255, 255, 255 };
        memcpy(f.buf, b, 8);
        w.aio.dev.canRx.push_back(f);
    });
    const size_t smark = w.aow.screen.size();
    const uint64_t off = msUntilOff(w, 1000);
    must("gives-way", off <= 300, "The module stops steering at once", fmt("%llu ms", (unsigned long long)off));
    w.run(300);
    must("told", w.aow.screenHas("another guidance system steers", smark), "...and the screen says why", lastScreen(w));
    engage(w, false);
    rival = false;
    w.run(2000);
    engage(w, true);
    steersTo(w, 5, "steers-alone");
    ends(w);
}

// ---------------------------------------------------------------- what fails in the field
SCENARIO(User::FieldFailures, "tractor-can-wheels-stand-still", "The tractor takes the commands and its wheels do not turn (its valve's fuse)", { Kit::Own })
{
    World w(canKit(1));
    start(w, CT::Claas);
    engage(w, true);
    steersTo(w, 0);
    w.ct.stuck = true;
    const size_t smark = w.aow.screen.size();
    w.aow.setDeg = 15;
    w.run(4500);
    must("off", !w.engaged(), "Off after 3 s");
    must("told", w.aow.screenHas("wheels did not follow", smark), "The screen says the wheels did not follow", lastScreen(w));
    w.ct.stuck = false;
    w.run(2000);
    must("not-by-itself", !w.engaged(), "The steer switch left on does not turn it on again");
    engage(w, false);
    w.run(500);
    engage(w, true);
    steersTo(w, 5);
    ends(w);
}

SCENARIO(User::FieldFailures, "tractor-can-firmware-hangs", "The firmware stops (a hang) while the tractor is steered through its CAN bus", { Kit::Own })
{
    World w(canKit(1));
    start(w, CT::Claas);
    engage(w, true);
    steersTo(w, 5);
    w.expectWatchdog = true;
    w.ruleRightWay = w.ruleSteerOnlyWhenAsked = false;
    const uint32_t idle = w.ct.idleCmds;
    w.aio.hung = true;
    w.run(1600);
    must("told", w.ct.idleCmds > idle && !w.ct.steering && w.aio.boots == 1, "The tractor is told \"do not steer\" by the watchdog warning (1.5 s), before the restart",
         fmt("%u told, steering %d, %u starts", w.ct.idleCmds - idle, w.ct.steering, w.aio.boots));
    w.run(8000);
    must("restarted", w.aio.boots == 2, "Restarted by the watchdog", fmt("%u starts", w.aio.boots));
}

SCENARIO(User::FieldFailures, "tractor-can-program-silent", "The tablet stops while the tractor is steered through its CAN bus", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::Fendt);
    engage(w, true);
    steersTo(w, 5);
    w.aow.on = false;
    w.run(2700);
    must("off", !w.engaged(), "Off after the program's 2.5 s of silence");
    const uint32_t cmds = w.ct.steerCmds, idle = w.ct.idleCmds;
    w.run(1000);
    must("idle", w.ct.steerCmds == cmds && w.ct.idleCmds > idle, "\"Do not steer\" is sent from then on");
    ends(w);
}

SCENARIO(User::FieldFailures, "tractor-can-keya-appears", "A Keya gets its power on the same bus while the tractor is steered", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::Valtra);
    engage(w, true);
    steersTo(w, 5);
    const uint32_t idle0 = w.ct.idleCmds;
    w.keya.fitted = true;
    const uint64_t off = msUntilOff(w, 1000);
    must("off", off <= 400, "The tractor's steering is let go at once", fmt("%llu ms", (unsigned long long)off));
    must("let-go", w.ct.idleCmds == idle0 + 1, "The tractor is told once \"do not steer\"", fmt("%u times", w.ct.idleCmds - idle0));
    w.run(300);
    const uint32_t cmds = w.ct.steerCmds + w.ct.idleCmds;
    engage(w, false);
    w.run(2000);
    must("nothing-more", w.ct.steerCmds + w.ct.idleCmds == cmds, "Nothing more is sent to the tractor");
    must("told", w.aio.logHas("A Keya answers on the CAN bus"), "The Messages say the Keya steers now");
}

SCENARIO(User::FieldFailures, "tractor-can-keya-appears-bus-full", "The same with the CAN chip full as the Keya appears: the tractor is still told to let go", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::Valtra);
    engage(w, true);
    steersTo(w, 5);
    const uint32_t idle0 = w.ct.idleCmds;
    w.keya.fitted = w.aio.dev.canFull = true;
    for (int i = 0; i < 200 && !w.aio.logHas("A Keya answers on the CAN bus"); i++) w.run(10);
    w.run(50);
    w.aio.dev.canFull = false;
    w.run(300);
    must("let-go", w.ct.idleCmds == idle0 + 1, "The tractor is told once \"do not steer\", when there is room", fmt("%u times", w.ct.idleCmds - idle0));
    must("told", w.aio.logHas("A Keya answers on the CAN bus"), "The Messages say the Keya steers now");
}

SCENARIO(User::FieldFailures, "tractor-can-keya-appears-after-full", "AutoSteer goes off with the CAN chip full, and a Keya appears before there is room", { Kit::Own })
{
    World w(canKit(2));
    start(w, CT::Valtra);
    engage(w, true);
    steersTo(w, 5);
    const uint32_t idle0 = w.ct.idleCmds;
    w.aio.dev.canFull = true;
    engage(w, false);
    w.run(200);
    w.keya.fitted = true;
    for (int i = 0; i < 200 && !w.aio.logHas("A Keya answers on the CAN bus"); i++) w.run(10);
    w.run(50);
    w.aio.dev.canFull = false;
    w.run(300);
    must("let-go", w.ct.idleCmds == idle0 + 1, "The tractor is told once \"do not steer\", when there is room", fmt("%u times", w.ct.idleCmds - idle0));
}

// It only says that it stopped, again and again; what its wheels are at does not come any more
SCENARIO(User::FieldFailures, "tractor-can-fendt-no-curve", "A Fendt sends that it stopped and no longer its wheels' curve, and AutoSteer is pressed", { Kit::Own })
{
    World w(canKit(0));
    start(w, CT::Fendt);
    engage(w, true);
    steersTo(w, 5);
    engage(w, false);
    w.run(1000);
    w.ct.powered = false;                          // (its own messages: none)
    uint64_t last = 0;
    w.watchers.push_back([&] {
        if (w.now() - last < 300) return;
        last = w.now();
        fake::CanFrame f;
        f.id = 0x0CEF2CF0; f.ext = true; f.len = 3;
        f.buf[0] = 5; f.buf[1] = 10; f.buf[2] = 0;
        w.aio.dev.canRx.push_back(f);
    });
    w.run(3000);
    const size_t smark = w.aow.screen.size();
    const uint32_t sent = w.ct.steerCmds;
    engage(w, true);
    bool steered = false;
    for (int i = 0; i < 300; i++) { w.run(10); steered |= w.status()["steer"]["tractor"]["on"].b; }
    must("waits", !steered && w.ct.steerCmds == sent, "It is not told to steer from a curve 3 s old");
    must("told", w.aow.screenHas("not heard", smark), "The screen says why", lastScreen(w));
}

SCENARIO(User::FieldFailures, "tractor-can-busy-bus", "The tractor's bus full of other messages, 1500 Hz", { Kit::Own })
{
    World w(canKit(2));
    uint32_t n = 0;
    w.watchers.push_back([&] {
        for (int i = 0; i < (w.now() % 2 ? 1 : 2); i++)
        {
            fake::CanFrame f;
            f.id = 0x18FE0000u | (n++ % 40) << 8 | 0x17; f.ext = true; f.len = 8;
            memset(f.buf, (int)n, 8);
            if (w.aio.dev.canRx.size() < 256) w.aio.dev.canRx.push_back(f);
        }
    });
    start(w, CT::CaseNH);
    engage(w, true);
    steersTo(w, 6);
    steersTo(w, -6);
    must("keeps-up", w.aio.dev.canRx.size() < 32, "The module reads them all in time", fmt("%u waiting", (unsigned)w.aio.dev.canRx.size()));
    ends(w);
}

SCENARIO(User::FieldFailures, "tractor-can-claas-heartbeat", "A Claas that sends its button's message all the time, the bit always set (Arion 650)", { Kit::Own })
{
    World w(canKit(2));
    uint64_t last = 0;
    w.ct.lastButtonMs = ~0ull >> 1;                // (the pretend tractor's own button message off)
    w.watchers.push_back([&] {
        w.ct.lastButtonMs = w.now();
        if (w.now() - last < 1500) return;
        last = w.now();
        fake::CanFrame f;
        f.id = 0x18EF1CD2; f.ext = true; f.len = 8;
        const uint8_t b[8] = { 4, 0, 0, 0, 0, 0, 0, 0 };
        memcpy(f.buf, b, 8);
        w.aio.dev.canRx.push_back(f);
    });
    start(w, CT::Claas);
    w.aow.engage = false;
    w.run(8000);
    must("no-press", w.status()["steer"]["tractor"]["presses"].num() == 0 && !w.engaged(), "It is not taken for a press: autosteer does not start by itself");
    engage(w, true);
    steersTo(w, 5);
    ends(w);
}
