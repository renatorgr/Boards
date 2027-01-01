/* user_wrong_slots.cpp - user 4: modules, relays or sensors in the wrong place (the wrong section, the wrong IP, the
   wrong input, the other module's program).
   Part of the module test harness (folder Tests/ESP32_Modules of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "helpers.h"
#include <fstream>
#include <functional>
#include <iterator>
#include <set>
using namespace h;
using chk::fmt;
using chk::must;
using chk::note;
using chk::tell;
using chk::User;

static const char* NO_RELAY_WORDS = "no relay";

SCENARIO(User::WrongSlots, "two-relays-one-section", "AgOpenWeb's pin config: relays 1 and 2 both on section 1 (section 2 has none)", sprayerBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.startup(false, { 1, 1, 3, 4, 5, 6, 7, 8 });
    const uint64_t from = w.now();
    std::string bad;
    std::vector<int> rs = { 1, 1, 3, 4, 5, 6, 7, 8 };
    rs.resize(m.bi.relays, 0);
    int n = driveAndCompare(w, m, first(8), rs, 5000, &bad);
    n += driveAndCompare(w, m, 0x02, rs, 3000, n ? nullptr : &bad);
    must("follows-pin-config", n == 0, "the relays do what the pin config says (relay 2 follows section 1, not section 2)", bad);
    const Said said = noRelaySaid(w, m, from, "2");
    must("double-said", said.both(), "the module says section 2 has no relay: in its log and on AgOpenWeb's screen", said.seen);
}

SCENARIO(User::WrongSlots, "relay-on-missing-section", "pin config: relay 8 on section 12 of an 8-section boom", sprayerBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 12 });
    const uint64_t from = w.now();
    driveAndCompare(w, m, first(8), {}, 5000);
    must("section-12-never", ((m.relays() >> 7) & 1) == 0, "relay 8 stays open (section 12 is never asked for)", hex(m.relays()));
    const Said said = noRelaySaid(w, m, from, "8");
    must("missing-section-said", said.both(), "the module says section 8 has no relay: in its log and on AgOpenWeb's screen", said.seen);
}

SCENARIO(User::WrongSlots, "more-sections-than-relays", "12-section boom on the 8-relay board", { Board::SprayerX8 })
{
    World w;
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.toolSections = 12;
    for (int i = 8; i < 12; i++) w.aow.widthCm[i] = 300;
    w.aow.startup();                                        // pins 1-12 = sections 1-12
    const uint64_t from = w.now();
    std::string bad;
    const int n = driveAndCompare(w, m, first(12), inARow(8, 1, 8), 5000, &bad);
    must("first-8-follow", n == 0, "relays 1-8 follow sections 1-8", bad);
    Json s = m.status();
    note("PGN 237 tells AgOpenWeb", "open " + s["out"]["on"].str() + " of asked " + s["aog"]["req"].str());
    const Said said = noRelaySaid(w, m, from, "9-12");
    must("too-few-relays-said", said.both(),
         "the module says sections 9-12 have no relay (8 relays for 12 sections): in its log and on AgOpenWeb's screen", said.seen);
}

// The names of the other modules a module's page lists (zPgnPeers.ino)
static std::string peerNames(const Json& s)
{
    std::string o;
    for (auto& p : s["peers"]["list"].a) o += (o.empty() ? "" : ", ") + p["name"].str() + " (" + p["kind"].str() + ", " + p["ip"].str() + ")";
    return o.empty() ? "none" : o;
}
static uint64_t hexOf(const Json& v) { return strtoull(v.str().c_str(), nullptr, 16); }

// Two seed drill modules for one wide drill: A = sections 1..R, B = sections R+1..2R (R = the board's relays). They
// tell each other who they are and which sections their relays follow (zPgnPeers.ino), so a second module left at A's
// IP, or at "relay 1 = section 1", is said on both pages and on AgOpenWeb's screen.
static void twoSeeders(Board board, bool rightFirst, bool rightIp)
{
    World w;
    const int R = info(board).relays, total = std::min(64, 2 * R);
    Module& a = readyModule(w, board, "module A", 123);
    Module& b = readyModule(w, board, "module B", rightIp ? 124 : 123);
    a.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "1" }, { "secs", std::to_string(total) } });
    b.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", rightFirst ? std::to_string(R + 1) : "1" }, { "secs", std::to_string(total) } });
    w.aow.toolSections = total;
    w.aow.startup();
    const uint64_t from = w.now();
    w.aow.sections = first(total);
    w.run(3000);
    const uint64_t pattern = 0x5555555555555555ull & first(total);
    w.aow.sections = pattern;
    w.run(500);
    const std::vector<int> ra = inARow(R, 1, total), rb = inARow(R, R + 1, total);
    const bool okA = a.relays() == expected(ra, pattern), okB = b.relays() == expected(rb, pattern);
    const Json sa = a.status(), sb = b.status();
    note("module A's page lists", peerNames(sa));
    note("module B's page lists", peerNames(sb));
    must("hear-each-other", sa["peers"]["list"].size() == 1 && sb["peers"]["list"].size() == 1,
         "each module lists the other one on its page (and not itself)", "A: " + peerNames(sa) + "; B: " + peerNames(sb));
    if (rightFirst && rightIp)
    {
        must("both-follow", okA && okB, chk::fmt("module A follows sections 1-%d and module B %d-%d", R, R + 1, total),
             fmt("A %s, B %s", hex(a.relays()).c_str(), hex(b.relays()).c_str()));
        std::string said = pageLog(a) + pageLog(b) + screenMessages(w, from);
        must("no-false-no-relay", !contains(said, NO_RELAY_WORDS), "no 'no relay' warning: each module drives its own half", said);
        must("no-false-clash", !contains(said, "same IP") && !contains(said, "also on") && sa["peers"]["sameIp"].str().empty() &&
             hexOf(sa["peers"]["twice"]) == 0 && hexOf(sb["peers"]["twice"]) == 0,
             "no 'same IP' and no 'sections on two modules' warning", said);
        // module B switched off: A forgets it, and says nothing new (it cannot know B's half is not sown)
        const uint64_t off = w.now();
        b.powerOff();
        w.run(7000);
        said = pageLog(a) + screenMessages(w, off);
        must("other-off-quiet", a.status()["peers"]["list"].size() == 0 && !contains(said, NO_RELAY_WORDS) && !contains(said, "same IP"),
             "module B switched off: A forgets it after 5 s and gives no warning", "A lists " + peerNames(a.status()) + "; said: " + said);
        return;
    }
    // who answers on 192.168.5.123
    std::set<std::string> senders;
    for (auto& hd : w.aow.heardPgn(237, from)) senders.insert(hd.src.toString().str());
    std::string who;
    for (auto& s : senders) who += s + " ";
    note("AgOpenWeb hears PGN 237 from", who);
    const std::string said = pageLog(a) + pageLog(b) + screenMessages(w, from);
    const std::string nameA = sa["name"].str(), nameB = sb["name"].str();
    if (!rightFirst)
    {
        // both modules start at "relay 1 = section 1": the clash is said from the moment they hear each other, before
        // the user's set-up, so the whole run counts here
        const std::string all = pageLog(a) + pageLog(b) + screenMessages(w, 0);
        const std::string rest = chk::fmt("sections %d-%d", R + 1, total);
        const std::string twiceSaid = chk::fmt("Seed drill: see Settings, sections 1-%d also on ", R);
        must("overlap-said", contains(all, twiceSaid + nameB) && contains(all, twiceSaid + nameA) && contains(all, rest + " have " + NO_RELAY_WORDS),
             chk::fmt("module B left at 'relay 1 = section 1': each module says sections 1-%d are also on the other one, by its name, and %d-%d have no relay",
                      R, R + 1, total),
             "A is " + nameA + ", B is " + nameB + "; said: " + all);
        must("overlap-on-page", hexOf(sa["peers"]["twice"]) == first(R) && hexOf(sb["peers"]["twice"]) == first(R) &&
             sa["peers"]["twiceWith"].str() == nameB && sb["peers"]["twiceWith"].str() == nameA &&
             hexOf(sa["out"]["noRelay"]) == (first(total) & ~first(R)),
             "both pages show the sections on two modules, with the other module's name, and those with no relay",
             "A twice " + sa["peers"]["twice"].str() + " with " + sa["peers"]["twiceWith"].str() + " noRelay " + sa["out"]["noRelay"].str() +
             ", B twice " + sb["peers"]["twice"].str() + " with " + sb["peers"]["twiceWith"].str());
    }
    if (!rightIp)
        must("same-ip-said", contains(said, "Seed drill: same IP .123, change one: " + nameB) && contains(said, "Seed drill: same IP .123, change one: " + nameA) &&
             sa["peers"]["sameIp"].str() == nameB && sb["peers"]["sameIp"].str() == nameA,
             "module B left at IP .123 like A: both say the IP is taken, naming the other", "A is " + nameA + ", B is " + nameB + "; said: " + said);
}

SCENARIO(User::WrongSlots, "two-seeders-right", "two seed drill modules for one wide drill, set up right", seederBoards()) { twoSeeders(board, true, true); }
SCENARIO(User::WrongSlots, "two-seeders-same-first", "second seed drill module left at 'relay 1 = section 1'", seederBoards()) { twoSeeders(board, false, true); }
SCENARIO(User::WrongSlots, "two-seeders-same-ip", "second seed drill module left at IP .123", seederBoards()) { twoSeeders(board, true, false); }

// A second seed drill module left as it comes: A's IP and "relay 1 = section 1", both warnings at once. Its IP changed,
// "IP .123 is its own again" goes to the screen, which shows one message at a time: the sections warning, still in
// force, must come back once that has been seen, not at its next repeat a minute later (Sourcery on Boards #216).
SCENARIO(User::WrongSlots, "two-seeders-ip-fixed-first", "second seed drill module left at IP .123 and 'relay 1 = section 1', its IP changed first", seederBoards())
{
    World w;
    const int R = info(board).relays, total = std::min(64, 2 * R);
    Module& a = readyModule(w, board, "module A", 123);
    Module& b = readyModule(w, board, "module B", 123);
    a.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "1" }, { "secs", std::to_string(total) } });
    b.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "1" }, { "secs", std::to_string(total) } });
    w.aow.toolSections = total;
    w.aow.startup();
    w.aow.sections = first(total);
    w.run(15000);                           // both warnings said, each seen (one at a time)
    const std::string nameA = a.status()["name"].str(), nameB = b.status()["name"].str();
    const std::string twiceSaid = chk::fmt("Seed drill: see Settings, sections 1-%d also on ", R);
    const std::string before = screenMessages(w, 0);
    must("both-said", contains(before, "Seed drill: same IP .123, change one: ") && contains(before, twiceSaid),
         "both modules left as they come: the screen is told of the IP and of the sections on two modules", before);
    // module B moved to .124 (its page, as readyModule does it): A's IP is its own again, its sections still on B too
    b.http(HTTP_POST, "/api/wifi", { { "pw", "agopengps" }, { "apSsid", b.dev.apSsid }, { "apPass", "" }, { "staOn", "0" },
                                     { "staSsid", "" }, { "staPass", "" }, { "host", "seeder" }, { "subnet", "192.168.5" }, { "ipLast", "124" } });
    const uint64_t moved = w.now();
    w.run(8000);
    const std::string after = screenMessages(w, moved);
    // A's own: B's network starting again at .124 makes B say its warnings anew, so only A's count here
    const size_t end = after.find("Seed drill: IP .123 is its own again");
    const size_t again = end == std::string::npos ? end : after.find(twiceSaid + nameB, end);
    must("sections-said-after-ip-end", end != std::string::npos && again != std::string::npos,
         "module B at .124: module A tells the screen its IP is its own again, then, within seconds, that its sections are still on B",
         "A is " + nameA + ", B is " + nameB + "; said since the move: " + after);
}

// When the tablet got the PGN 221 messages holding this text, since sinceMs
static std::vector<uint64_t> saidAt(World& w, uint64_t sinceMs, const std::string& text)
{
    std::vector<uint64_t> at;
    for (auto& hd : w.aow.heardPgn(221, sinceMs))
        if (hd.data.size() > 8 && contains(std::string(hd.data.begin() + 7, hd.data.end() - 1), text)) at.push_back(hd.ms);
    return at;
}
static std::string times(const std::vector<uint64_t>& at, uint64_t fromMs)
{
    std::string o;
    for (uint64_t t : at) o += chk::fmt("%s%.1f s", o.empty() ? "" : ", ", ((double)t - (double)fromMs) / 1000.0);
    return o.empty() ? "never" : o;
}

// Two seed drill modules left at IP .123, their sections right. A's IP warning (10 s on the screen, which shows one
// message at a time) is 3 s old when another message takes the screen: `cut` makes module B bring one about, and `what`
// is that message's text. A's IP warning, still in force, must come back once that message has had its 10 s, not at its
// repeat a minute after it was first said (Sourcery on Boards #220).
static void ipWarningCutShort(Board board, const std::function<void(Module& b, int R, int total)>& cut, const std::function<std::string(int R, const std::string& nameB)>& what)
{
    World w;
    const int R = info(board).relays, total = std::min(64, 2 * R);
    Module& a = readyModule(w, board, "module A", 123);
    Module& b = readyModule(w, board, "module B", 123);
    a.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "1" }, { "secs", std::to_string(total) } });
    b.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", std::to_string(R + 1) }, { "secs", std::to_string(total) } });
    w.aow.toolSections = total;
    w.aow.startup();
    const uint64_t from = w.now();
    w.aow.sections = first(total);
    const std::string nameB = b.status()["name"].str();
    const std::string ipSaid = "Seed drill: same IP .123, change one: " + nameB;   // A's: it names B
    for (int i = 0; i < 40 && saidAt(w, from, ipSaid).empty(); i++) w.run(250);
    std::vector<uint64_t> ip = saidAt(w, from, ipSaid);
    must("ip-said", !nameB.empty() && ip.size() == 1, "module A tells the screen that module B has its IP", "A's IP warning: " + times(ip, from) + "; said: " + screenMessages(w, from));
    if (ip.empty()) return;
    w.run(3000);
    cut(b, R, total);
    const std::string other = what(R, nameB);
    for (int i = 0; i < 20 && saidAt(w, ip[0], other).empty(); i++) w.run(250);
    const std::vector<uint64_t> cutAt = saidAt(w, ip[0], other);
    must("other-said", !cutAt.empty() && cutAt[0] - ip[0] < 10000,
         "another message takes the screen while A's IP warning has not had its 10 s", "'" + other + "': " + times(cutAt, ip[0]) + " after the IP warning; said: " + screenMessages(w, ip[0]));
    if (cutAt.empty()) return;
    w.run(15000);
    ip = saidAt(w, cutAt[0] + 1, ipSaid);
    // A and B tick at their own moments of the second, and both may send the other message: a second's room either way
    must("ip-said-again", !ip.empty() && ip[0] - cutAt[0] >= 9000 && ip[0] - cutAt[0] <= 12500,
         "A's IP warning comes back once the other message has had its 10 s, and not before",
         "A's IP warning again: " + times(ip, cutAt[0]) + " after '" + other + "'; said since: " + screenMessages(w, cutAt[0]));
}

// the other message is A's own sections warning: module B set to "relay 1 = section 1" too
SCENARIO(User::WrongSlots, "two-seeders-sections-after-ip", "second seed drill module left at IP .123, then set to 'relay 1 = section 1' while the IP warning shows", seederBoards())
{
    ipWarningCutShort(board,
        [](Module& b, int, int total) { b.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "1" }, { "secs", std::to_string(total) } }); },
        [](int R, const std::string& nameB) { return chk::fmt("Seed drill: see Settings, sections 1-%d also on ", R) + nameB; });
}

// the other message is not about the other modules: a section left with no relay (module B's relay 1 moved one section on)
SCENARIO(User::WrongSlots, "two-seeders-no-relay-after-ip", "second seed drill module left at IP .123, then a section left with no relay while the IP warning shows", seederBoards())
{
    ipWarningCutShort(board,
        [](Module& b, int R, int total) { b.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", std::to_string(R + 2) }, { "secs", std::to_string(total) } }); },
        [](int R, const std::string&) { return chk::fmt("Seed drill: section %d has no relay", R + 1); });
}

// A front sprayer and a seed drill at once, both left at IP .123 as they come: both say so; the seed drill moved to .124,
// both are quiet again
SCENARIO(User::WrongSlots, "sprayer-and-seeder-same-ip", "a sprayer (Wi-Fi) and a seed drill module (cable) both left at IP .123", seederBoards())
{
    World w;
    Module& s = readyModule(w, Board::SprayerX8, "sprayer", 123);
    Module& d = readyModule(w, board, "seed drill", 123);
    w.aow.startup();
    const uint64_t from = w.now();
    w.aow.sections = first(8);
    w.run(3000);
    const Json ss = s.status(), sd = d.status();
    note("the sprayer's page lists", peerNames(ss));
    note("the seed drill's page lists", peerNames(sd));
    const std::string said = pageLog(s) + pageLog(d) + screenMessages(w, from);
    const std::string nameS = ss["name"].str(), nameD = sd["name"].str();
    must("same-ip-said", contains(said, "Sprayer: same IP .123, change one: " + nameD) && contains(said, "Seed drill: same IP .123, change one: " + nameS) &&
         ss["peers"]["sameIp"].str() == nameD && sd["peers"]["sameIp"].str() == nameS,
         "both modules say the other one has their IP, by its name, on their page and on AgOpenWeb's screen",
         "the sprayer is " + nameS + ", the seed drill " + nameD + "; said: " + said);
    must("no-overlap-across-kinds", hexOf(ss["peers"]["twice"]) == 0 && hexOf(sd["peers"]["twice"]) == 0 && !contains(said, "also on"),
         "a sprayer and a seed drill following the same sections is no mistake: nothing said about sections", said);
    // the seed drill moved to .124 (its page, as readyModule does it)
    d.http(HTTP_POST, "/api/wifi", { { "pw", "agopengps" }, { "apSsid", d.dev.apSsid }, { "apPass", "" }, { "staOn", "0" },
                                     { "staSsid", "" }, { "staPass", "" }, { "host", "seeder" }, { "subnet", "192.168.5" }, { "ipLast", "124" } });
    const uint64_t moved = w.now();
    w.run(4000);
    const std::string after = screenMessages(w, moved);
    must("same-ip-cleared", s.status()["peers"]["sameIp"].str().empty() && d.status()["peers"]["sameIp"].str().empty() &&
         contains(after, "Sprayer: IP .123 is its own again") && s.status()["peers"]["list"].size() == 1,
         "the seed drill at .124: the sprayer says its IP is its own again and still lists the seed drill", after);
    // back to .123, then moved to .124 again while AgOpenWeb is away (the tablet asleep): the end of the warning still
    // reaches the screen when AgOpenWeb is back, or the screen keeps the warning for its 10 s
    d.http(HTTP_POST, "/api/wifi", { { "pw", "agopengps" }, { "apSsid", d.dev.apSsid }, { "apPass", "" }, { "staOn", "0" },
                                     { "staSsid", "" }, { "staPass", "" }, { "host", "seeder" }, { "subnet", "192.168.5" }, { "ipLast", "123" } });
    const uint64_t again = w.now();
    w.run(4000);
    must("same-ip-said-again", contains(screenMessages(w, again), "Sprayer: same IP .123, change one: " + nameD),
         "the seed drill back at .123: the sprayer says so again", screenMessages(w, again));
    w.aow.on = false;
    w.run(3000);                            // the modules have stopped hearing AgOpenWeb (2 s)
    d.http(HTTP_POST, "/api/wifi", { { "pw", "agopengps" }, { "apSsid", d.dev.apSsid }, { "apPass", "" }, { "staOn", "0" },
                                     { "staSsid", "" }, { "staPass", "" }, { "host", "seeder" }, { "subnet", "192.168.5" }, { "ipLast", "124" } });
    w.run(4000);
    w.aow.on = true;
    const uint64_t back = w.now();
    w.run(3000);
    const std::string onReturn = screenMessages(w, back);
    must("cleared-while-away-said", contains(onReturn, "Sprayer: IP .123 is its own again") && !contains(onReturn, "same IP"),
         "the seed drill moved to .124 while AgOpenWeb was away: when it is back, the sprayer says its IP is its own again", onReturn);
}

SCENARIO(User::WrongSlots, "seeder-fewer-sections", "seed drill page set to 16 sections, the drill (and AgOpenWeb) has 19", seederBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.toolSections = 19;
    w.aow.startup();
    m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "1" }, { "secs", "16" } });
    const uint64_t from = w.now();
    std::string bad;
    const int n = driveAndCompare(w, m, first(19), inARow(m.bi.relays, 1, 16), 5000, &bad);
    must("follows-16", n == 0, "relays 1-16 follow sections 1-16, 17-19 stay off (as set)", bad);
    const Said said = noRelaySaid(w, m, from, "17-19");
    note("AgOpenWeb's screen shows", screenMessages(w, from));
    must("fewer-sections-said", said.both(),
         "the module says sections 17-19 have no relay (the page is set to 16 sections): in its log and on AgOpenWeb's screen", said.seen);
}

SCENARIO(User::WrongSlots, "seeder-pin-config-19", "seed drill set to 'the program's pin config' with 19 sections (it only knows 1-16)", seederBoards())
{
    World w;
    Module& m = readyModule(w, board);
    w.aow.toolSections = 19;
    w.aow.startup();
    m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "0" }, { "secs", "19" } });
    const uint64_t from = w.now();
    std::string bad;
    std::vector<int> rs = inARow(16, 1, 16);
    rs.resize(m.bi.relays, 0);
    const int n = driveAndCompare(w, m, first(19), rs, 5000, &bad);
    must("follows-pins", n == 0, "relays 1-16 follow the pin config, sections 17-19 have no relay", bad);
    const Said said = noRelaySaid(w, m, from, "17-19");
    must("pin-config-limit-said", said.both(),
         "the module says sections 17-19 have no relay (the program's pin config only knows 1-16): in its log and on AgOpenWeb's screen", said.seen);
}

// A pin config full of holes: the list of sections with no relay is long. AgOpenWeb's screen takes 60 characters, and
// the text was cut wherever they ended: without "no relay", or in the middle of a number.
SCENARIO(User::WrongSlots, "no-relay-list-too-long", "a 20-section tool whose pin config has relays on sections 1, 3, 5, 7, 9, 11, 13 and 16 only", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    if (m.bi.sprayer) w.addRig(m);
    w.aow.toolSections = 20;
    for (int i = 8; i < 16; i++) w.aow.widthCm[i] = 300;
    w.aow.startup(false, { 1, 3, 5, 7, 9, 11, 13, 16 });
    if (!m.bi.sprayer) m.http(HTTP_POST, "/api/relays", { { "pw", "agopengps" }, { "first", "0" }, { "secs", "20" } });   // the program's pin config
    const uint64_t from = w.now();
    w.aow.sections = first(20);
    w.run(5000);
    const std::string full = "2, 4, 6, 8, 10, 12, 14-15, 17-20";
    const uint64_t want = first(20) & ~0x9555ull;           // sections 1, 3, 5, 7, 9, 11, 13 and 16 have a relay
    const Json s = m.status();
    must("page-has-them-all", hexOf(s["out"]["noRelay"]) == want, "the page marks every section with no relay", "noRelay " + s["out"]["noRelay"].str());
    must("log-has-them-all", contains(pageLog(m), "sections " + full + ": no relay follows them"), "the log names them all", pageLog(m));
    // every text sent to AgOpenWeb's screen about it
    int texts = 0, wrong = 0;
    std::string firstWrong, shown;
    for (auto& hd : w.aow.heardPgn(221, from))
    {
        if (hd.data.size() <= 8) continue;
        const std::string t(hd.data.begin() + 7, hd.data.end() - 1);
        if (!contains(t, "relay") && !contains(t, "sections 2")) continue;
        texts++;
        shown = t;
        // "<module>: sections <list> have no relay": the list whole, or whole items of it and then ", ..."
        const size_t a = t.find(": sections "), b = t.rfind(" have no relay");
        bool ok = t.size() <= 60 && a != std::string::npos && b != std::string::npos && b + 14 == t.size() && b > a + 11;
        if (ok)
        {
            std::string list = t.substr(a + 11, b - a - 11);
            if (list != full)
            {
                ok = list.size() > 5 && list.compare(list.size() - 5, 5, ", ...") == 0;
                if (ok) { list.resize(list.size() - 5); ok = full.compare(0, list.size() + 2, list + ", ") == 0; }
            }
        }
        if (!ok && !wrong++) firstWrong = t;
    }
    note("AgOpenWeb's screen shows", shown.empty() ? "(nothing)" : fmt("%s (%zu characters)", shown.c_str(), shown.size()));
    must("screen-text-whole", texts > 0 && wrong == 0,
         "the screen's text fits its 60 characters, says 'have no relay', and its list ends after a whole section or range (then ', ...')",
         texts ? fmt("%d of %d texts wrong, the first: '%s'", wrong, texts, firstWrong.c_str()) : "(nothing on the screen)");
}

// The tool changed in the program for one with fewer sections: the highest section asked for since the start was kept,
// so the sections the old tool had beyond the new one went on being told as "no relay" until the module restarted.
SCENARIO(User::WrongSlots, "fewer-sections-after-more", "a 12-section boom on the 8-relay board, then the tool changed in the program to the 8-section one", { Board::SprayerX8 })
{
    World w;
    Module& m = readyModule(w, board);
    w.addRig(m);
    w.aow.toolSections = 12;
    for (int i = 8; i < 12; i++) w.aow.widthCm[i] = 300;
    w.aow.startup();                                        // pins 1-12 = sections 1-12
    uint64_t from = w.now();
    driveAndCompare(w, m, first(12), inARow(8, 1, 8), 3000);
    const Said before = noRelaySaid(w, m, from, "9-12");
    must("twelve-said", before.both() && m.status()["out"]["noRelay"].str() == "f00", "with 12 sections, 9-12 have no relay: said", before.seen);
    // the 8-section tool
    w.aow.toolSections = 8;
    from = w.now();
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    std::string bad;
    const int n = driveAndCompare(w, m, first(8), inARow(8, 1, 8), 5000, &bad);
    const Json s = m.status();
    const std::string screen = screenMessages(w, from);
    must("eight-all-have", n == 0 && s["out"]["noRelay"].str() == "0" && contains(pageLog(m), "every section has a relay again")
         && contains(screen, "every section has a relay again") && !contains(screen, "no relay"),
         "with the 8-section tool every section has a relay: the page, the log and the screen say so, and nothing is told about 9-12 any more",
         fmt("noRelay %s; %s; screen: %s", s["out"]["noRelay"].str().c_str(), bad.c_str(), screen.c_str()));
}

SCENARIO(User::WrongSlots, "sensors-swapped", "plugs the flow meter into the pressure input and the pressure sensor into the flow input", sprayerBoards())
{
    World w;
    Module& m = readyModule(w, board);
    SprayerRig& rig = w.addRig(m);
    rig.swapped = true;
    w.aow.startup(false, { 1, 2, 3, 4, 5, 6, 7, 8 });
    m.http(HTTP_POST, "/api/spray", { { "pw", "agopengps" }, { "rate", "240" }, { "nzSp", "0.5" }, { "nzFl", "1.6" }, { "nzBar", "3" },
                                      { "pLow", "1" }, { "pHigh", "6" }, { "fTol", "20" } });
    const uint64_t from = w.now();
    driveAndCompare(w, m, first(8), inARow(m.bi.relays, 1, 8), 20000);
    Json s = m.status();
    note("module reads", fmt("%.2f bar, %.2f L/min (real: 3.0 bar, 76.8 L/min)", s["spr"]["bar"].num(), s["spr"]["lpm"].num()));
    const std::string screen = screenMessages(w, from);
    tell("swap-gives-alarm", !screen.empty(), "an alarm reaches AgOpenWeb's screen", screen.empty() ? "(nothing)" : screen);
}

SCENARIO(User::WrongSlots, "program-upload-broken-off", "loses the Wi-Fi half way through a program update, then sends the program again", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    const std::vector<uint8_t> own = ownProgram(m);
    if (own.empty()) { must("bin-found", false, "the module's .bin file is in the repository"); return; }
    const uint32_t boots = m.boots;
    m.uploadBreaksOff = true;
    m.http(HTTP_POST, "/api/update", { { "pw", "agopengps" } }, true, &own, "own.bin");
    w.run(1000);
    must("broken-off-let-go", !m.dev.updBegun && !m.dev.updDone && m.boots == boots, "a program that came half way is let go: no update is left running (the rate control would wait for it)",
         fmt("an update is %s", m.dev.updBegun ? "still running" : "not running"));
    must("broken-off-said", contains(pageLog(m), "update broken off"), "the events say so", pageLog(m));
    const Http r = m.http(HTTP_POST, "/api/update", { { "pw", "agopengps" } }, true, &own, "own.bin");
    must("sent-again-taken", r.code == 200 && m.dev.updDone && m.dev.updImage.size() == own.size(), "sent again, the whole program is taken",
         fmt("answer %d %s, %zu of %zu bytes", r.code, r.body.c_str(), m.dev.updImage.size(), own.size()));
}

SCENARIO(User::WrongSlots, "other-modules-program", "sends the other module's program (.bin) to a module's update", allBoards())
{
    World w;
    Module& m = readyModule(w, board);
    const char* root = getenv("BOARDS_REPO");
    const std::string repo = root && root[0] ? root : "../..";
    const std::string own = m.bi.sprayer ? "/Sprayer/Sprayer_ESP32/Sprayer_ESP32.ino" : "/Seeder/Seeder_ESP32/Seeder_ESP32.ino";
    const std::string other = m.bi.sprayer ? "/Seeder/Seeder_ESP32/Seeder_ESP32.ino" : "/Sprayer/Sprayer_ESP32/Sprayer_ESP32.ino";
    const std::vector<uint8_t> merged = readFile(repo + own + ".merged.bin");
    const std::vector<uint8_t> wrong = readFile(repo + other + ".bin");
    const std::vector<uint8_t> right = readFile(repo + own + ".bin");
    if (merged.empty() || wrong.empty() || right.empty()) { must("bins-found", false, "the .bin files are in the repository", repo); return; }

    Http r = m.http(HTTP_POST, "/api/update", { { "pw", "agopengps" } }, true, &merged, "x.merged.bin");
    must("merged-refused", r.code == 500 && !m.dev.updDone, "a .merged.bin (USB-only file) is refused and the old program stays", fmt("answer %d %s", r.code, r.body.c_str()));
    w.run(1000);
    r = m.http(HTTP_POST, "/api/update", { { "pw", "agopengps" } }, true, &wrong, "other.bin");
    const bool took = m.dev.updDone;
    w.run(1000);
    must("other-program-refused", !took && r.code == 400, "the module itself refuses the other module's program (the page already does)",
         fmt("answer %d %s%s", r.code, r.body.c_str(), took ? ": the module would restart into the other program" : ""));
    Module& m2 = w.add(board, "module 2");
    if (!m2.bi.sprayer) m2.dev.cableIn = true;
    m2.powerOn();
    w.run(500);
    r = m2.http(HTTP_POST, "/api/update", { { "pw", "agopengps" } }, true, &right, "own.bin");
    must("own-program-taken", r.code == 200 && m2.dev.updDone, "its own program is taken (and it restarts)", fmt("answer %d %s", r.code, r.body.c_str()));
    r = m2.http(HTTP_POST, "/api/update", { { "pw", "wrong" } }, true, &right, "own.bin");
    must("update-needs-password", r.code == 403, "an update with the wrong password is refused", fmt("answer %d", r.code));
}
