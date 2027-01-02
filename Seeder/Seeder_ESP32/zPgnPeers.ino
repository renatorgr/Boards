/* zPgnPeers.ino - the other section modules on the tractor network (sprayer, seed drill), and the mistakes only they
   show together: two modules with the same IP, two seed drill modules whose relays follow the same sections.
   Part of the seed drill section controller (folder Seeder of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// ==== shared "peers": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// A module hears the program (UDP 8888) and never the other modules: they all send to the program's UDP 9999. So a
// second module left at IP .123, as every module comes, or a second seed drill module left at "relay 1 follows
// section 1", went unsaid. Now every module also says "I am here" at 1 Hz (PEER_EVERY_MS) to everyone on the
// tractor network, on a port of its own (PEER_PORT), where nothing else listens: not 8888, where the AiO module and
// the XIAO's WiFi bridge listen (the bridge takes whoever sends there first for the program), not 9999, the program's.
//   80 81 7B B4 len | 1 (this layout) | kind (1 sprayer, 2 seed drill) | chip id (6, its MAC) | its IP (4) |
//   the sections its relays follow (8, section 1 = bit 0) | n | its name (n bytes, 32 at most: the own Wi-Fi
//   network's) | CRC
// A module silent for PEER_GONE_MS is forgotten. While another module is heard, this one says, on its page, in its
// log (on a change) and on the program's screen (PGN 221: on a change, when the program comes back, then every
// PEER_REPEAT_S; the end of a warning the screen was shown, when the program is there to hear it, also after it was
// away; what to do comes before the names, as the screen's message is cut at 60 characters; the screen shows one
// message at a time, so a warning still in force that another message took the screen from goes again once that
// message has been seen):
//   - another module has its IP: the page, and AgOpenWeb's web card, reach only one of the two at that address;
//   - (seed drill) another seed drill module's relays follow some of its sections too: those rows on both modules
//     sow together, and some other sections are left with no relay (noRelaySections() counts the others' sections).
// Its own message, which an access point may send back, is known by the chip id. On the XIAO's WiFi (no router) the
// message reaches the other modules only if the XIAO passes it on between them; if it does not, nothing is said
// there: never a false alarm. A module whose firmware is older than this sends no "I am here": every module on the
// tractor needs this firmware, or nothing is said about that one. The message carries no signature, as nothing on the
// tractor network does: a device there can say anything, to the program as to the modules.
#define PEER_PORT        8890
#define PEER_PGN         0xB4   // 180, on PEER_PORT only
#define PEER_EVERY_MS    1000
#define PEER_GONE_MS     5000
#define PEER_REPEAT_S    60
#define PEER_WARNING_S   10     // a warning shows this long on the program's screen
#define PEER_NOTE_S      3      // and the note that one is over
#define PEER_MAX         6      // other modules kept at most
#define PEER_NAME_MAX    32
#define KIND_SPRAYER     1
#define KIND_SEED_DRILL  2

struct Peer
{
    bool     used = false;
    uint8_t  id[6] = { 0 };
    uint8_t  kind = 0;
    uint8_t  ip[4] = { 0 };
    uint64_t secs = 0;                  // the sections its relays follow
    char     name[PEER_NAME_MAX + 1] = { 0 };
    uint32_t ms = 0;                    // when it was last heard
};
static Peer    peers[PEER_MAX];
static WiFiUDP peerUdp;
static uint8_t peerRx[128];
static bool    peerListening = false;   // PEER_PORT is open: the others' "I am here" can be heard
String   peerSameIp;                    // the names of the other modules with this module's IP ("": none), for the page
uint64_t peerTwice = 0;                 // sections another seed drill module's relays follow too (seed drill)
String   peerTwiceWith;                 // the names of those modules

// One warning about the other modules, on the program's screen
struct PeerWarning
{
    uint32_t toldMs = 0;                // when it was last sent
    uint32_t seq = 0;                   // the screen's count of messages just after that
    bool     shown = false;             // the screen was shown the warning, and not its end
    bool     again = false;             // to send once the message on the screen has been seen
};

// Another message took the screen from a warning before its seconds were up: it goes again once that one has been seen
static void peerCutShort(PeerWarning& w)
{
    if (!w.shown || screenSeq == w.seq) return;
    if (screenMs - w.toldMs < PEER_WARNING_S * 1000UL) w.again = true;
    w.seq = screenSeq;
}

static void peerTell(PeerWarning& w, const char* text, uint32_t now)
{
    sendHardwareMessage(text, PEER_WARNING_S, true);
    w.toldMs = now;
    w.seq = screenSeq;
    w.shown = true;
    w.again = false;
}

static const char* kindName(uint8_t kind) { return kind == KIND_SPRAYER ? "sprayer" : kind == KIND_SEED_DRILL ? "seed drill" : "machine"; }

static void chipId(uint8_t* id)
{
    const uint64_t mac = ESP.getEfuseMac();
    for (uint8_t i = 0; i < 6; i++) id[i] = (uint8_t)(mac >> (8 * i));
}

// (no struct in a function's arguments here: the Arduino IDE puts its own prototypes of them before the struct)
static bool sameIp(const uint8_t* a, IPAddress ip) { return a[0] == ip[0] && a[1] == ip[1] && a[2] == ip[2] && a[3] == ip[3]; }

// The sections this module's relays follow, section 1 = bit 0
uint64_t relaySections()
{
    uint64_t s = 0;
    for (uint8_t i = 0; i < NUM_RELAYS; i++)
    {
        const uint8_t f = relayFn(i);
        if (f >= 1 && f <= MAX_SECTIONS) s |= (uint64_t)1 << (f - 1);
    }
    return s;
}

// The sections the other modules of this module's kind follow; heard: whether there is any such module now
uint64_t peerSections(bool* heard)
{
    uint64_t s = 0;
    *heard = false;
    for (const Peer& p : peers)
    {
        if (!p.used || p.kind != MODULE_KIND) continue;
        *heard = true;
        s |= p.secs;
    }
    return s;
}

void peersStart()
{
    peerListening = peerUdp.begin(PEER_PORT) == 1;
    if (!peerListening) logEvent("UDP port %u not opened: other modules not heard, trying again each second", PEER_PORT);
}

static void peerSend()
{
    if (!netUp()) return;                                   // not on the tractor network: nobody to tell
    const String name = moduleName();
    const uint8_t n = name.length() > PEER_NAME_MAX ? PEER_NAME_MAX : (uint8_t)name.length();
    uint8_t msg[27 + PEER_NAME_MAX] = { 0x80, 0x81, 0x7B, PEER_PGN, (uint8_t)(21 + n), 1, MODULE_KIND };
    chipId(msg + 7);
    const IPAddress ip = moduleIp();
    for (uint8_t i = 0; i < 4; i++) msg[13 + i] = ip[i];
    const uint64_t s = relaySections();
    for (uint8_t i = 0; i < 8; i++) msg[17 + i] = (uint8_t)(s >> (8 * i));
    msg[25] = n;
    memcpy(msg + 26, name.c_str(), n);
    const size_t length = 27 + n;
    msg[length - 1] = pgnChecksum(msg, length);
    peerUdp.beginPacket(broadcastIp(), PEER_PORT);
    peerUdp.write(msg, length);
    peerUdp.endPacket();
}

// One "I am here" taken into the list (a new module: a line in the log)
static void peerNote(const uint8_t* d)
{
    const uint32_t now = millis();
    Peer* p = nullptr;
    for (Peer& q : peers) if (q.used && !memcmp(q.id, d + 7, 6)) p = &q;
    const bool isNew = p == nullptr;
    if (isNew)
    {
        for (Peer& q : peers) if (!q.used) { p = &q; break; }
        if (!p) return;                                     // PEER_MAX others already: this one is not kept
        p->used = true;
        memcpy(p->id, d + 7, 6);
    }
    p->kind = d[6];
    memcpy(p->ip, d + 13, 4);
    p->secs = 0;
    for (uint8_t i = 0; i < 8; i++) p->secs |= (uint64_t)d[17 + i] << (8 * i);
    const uint8_t n = d[25];
    for (uint8_t i = 0; i < n; i++) p->name[i] = d[26 + i] >= 0x20 && d[26 + i] < 0x7F ? (char)d[26 + i] : '?';
    p->name[n] = '\0';
    p->ms = now;
    if (!isNew) return;
    char list[48] = "";
    if (p->kind == KIND_SEED_DRILL) sectionList(p->secs, list, sizeof(list));
    logEvent("%s module %s at %u.%u.%u.%u%s%s", kindName(p->kind), p->name, p->ip[0], p->ip[1], p->ip[2], p->ip[3],
             p->kind == KIND_SEED_DRILL ? ", sections " : "", p->kind == KIND_SEED_DRILL ? (list[0] ? list : "none") : "");
}

// Every pass of the loop: the other modules' "I am here"
void peersPoll()
{
    if (!peerListening) return;
    uint8_t me[6];
    chipId(me);
    for (int guard = 0; guard < 6 && peerUdp.parsePacket() > 0; guard++)
    {
        const int len = peerUdp.read(peerRx, sizeof(peerRx));
        udpDropRest(peerUdp);
        if (len < 6 || peerRx[0] != 0x80 || peerRx[1] != 0x81 || peerRx[2] != 0x7B || peerRx[3] != PEER_PGN) continue;
        const uint8_t dataLength = peerRx[4];
        if (dataLength < 21 || len < dataLength + 6) continue;                      // too short, or cut short
        if (pgnChecksum(peerRx, dataLength + 6) != peerRx[dataLength + 5]) continue;
        if (peerRx[5] < 1 || peerRx[25] > PEER_NAME_MAX || 21 + peerRx[25] > dataLength) continue;
        if (!memcmp(peerRx + 7, me, 6)) continue;                                   // our own, sent back
        peerNote(peerRx);
    }
}

// At 1 Hz: "I am here" to the others, the silent ones forgotten, and what the others show
void peersTick()
{
    static PeerWarning ipW, twiceW;
    static bool wasLink = false;
    const uint32_t now = millis();
    if (!peerListening && (peerListening = peerUdp.begin(PEER_PORT) == 1)) logEvent("UDP port %u open: other modules heard", PEER_PORT);
    peerSend();
    for (Peer& p : peers)
    {
        if (!p.used || now - p.ms < PEER_GONE_MS) continue;
        p.used = false;
        logEvent("%s module %s silent: forgotten", kindName(p.kind), p.name);
    }
    const IPAddress ip = moduleIp();
    const uint64_t mine = relaySections();
    String same, with;
    uint64_t twice = 0;
    for (const Peer& p : peers)
    {
        if (!p.used) continue;
        if (sameIp(p.ip, ip)) same += (same.length() ? ", " : "") + String(p.name);
        if (MODULE_KIND == KIND_SEED_DRILL && p.kind == KIND_SEED_DRILL && (p.secs & mine))
        {
            twice |= p.secs & mine;
            with += (with.length() ? ", " : "") + String(p.name);
        }
    }
    const bool ipChanged = same != peerSameIp, twiceChanged = twice != peerTwice || with != peerTwiceWith;
    const bool back = linkOk && !wasLink;
    wasLink = linkOk;
    peerSameIp = same;
    peerTwice = twice;
    peerTwiceWith = with;
    char list[48], text[61];
    sectionList(twice, list, sizeof(list));
    const bool one = __builtin_popcountll(twice) == 1;
    if (ipChanged)
    {
        if (same.length()) logEvent("same IP %u.%u.%u.%u as %s: change one of them (Module tab)", ip[0], ip[1], ip[2], ip[3], same.c_str());
        else logEvent("no other module has IP %u.%u.%u.%u now", ip[0], ip[1], ip[2], ip[3]);
    }
    if (twiceChanged)
    {
        if (twice) logEvent("%s %s: the relays of the other module %s follow %s too", one ? "section" : "sections", list, with.c_str(), one ? "it" : "them");
        else logEvent("no section on two modules now");
    }
    if (!linkOk) return;
    // The screen shows one message at a time, each in place of the one before (PGN 221). A warning still in force that
    // another message took the screen from before its seconds were up (the other warning here, the note that one is
    // over, a section with no relay, an alarm) is sent again once that message has been seen, not at its next repeat a
    // minute later; of two due in the same second the second waits for the first (Sourcery on Boards #216 and #220).
    // Under a message that is sent again before its own seconds are up (an alarm that lasts) the screen is never
    // free: the warning then keeps its repeat, and does not take the screen from the alarm.
    const uint32_t repeatMs = PEER_REPEAT_S * 1000UL;
    peerCutShort(ipW);
    peerCutShort(twiceW);
    const bool seen = now - screenMs >= screenForMs;                     // the last message has had its seconds
    bool sent = false;                                                   // a message went in this second
    if (same.length() && (ipChanged || back || now - ipW.toldMs >= repeatMs || (ipW.again && seen)))
    {
        snprintf(text, sizeof(text), "%s: same IP .%u, change one: %s", SCREEN_NAME, (unsigned)ip[3], same.c_str());
        peerTell(ipW, text, now);
        sent = true;
    }
    else if (!same.length() && ipW.shown)
    {
        snprintf(text, sizeof(text), "%s: IP .%u is its own again", SCREEN_NAME, (unsigned)ip[3]);
        sendHardwareMessage(text, PEER_NOTE_S, false);
        ipW.shown = false;
        sent = true;
    }
    if (!same.length()) ipW.again = false;
    const bool twiceDue = twice && (twiceChanged || back || now - twiceW.toldMs >= repeatMs);
    if (twiceDue && sent)
    {
        twiceW.again = true;                                             // after the IP message: once it has been seen
        twiceW.toldMs = now;                                             // and its repeat counts from here
    }
    else if (twiceDue || (twice && twiceW.again && seen && !sent))
    {
        snprintf(text, sizeof(text), "%s: see Settings, %s %s also on %s", SCREEN_NAME, one ? "section" : "sections", list, with.c_str());
        peerTell(twiceW, text, now);
    }
    else if (!twice && twiceW.shown)
    {
        snprintf(text, sizeof(text), "%s: no section on two modules now", SCREEN_NAME);
        sendHardwareMessage(text, PEER_NOTE_S, false);
        twiceW.shown = false;
    }
    if (!twice) twiceW.again = false;
}

// For /api/status: "peers":{"list":[{"name","kind","ip","secs","ago"}...],"sameIp":"names","twice":"hex","twiceWith":"names"}
String peersJson()
{
    const uint32_t now = millis();
    String j = "{\"list\":[";
    bool first = true;
    for (const Peer& p : peers)
    {
        if (!p.used) continue;
        if (!first) j += ",";
        first = false;
        j += "{\"name\":" + jsonStr(String(p.name)) + ",\"kind\":" + jsonStr(String(kindName(p.kind)));
        j += ",\"ip\":\"" + String(p.ip[0]) + "." + String(p.ip[1]) + "." + String(p.ip[2]) + "." + String(p.ip[3]) + "\"";
        j += ",\"secs\":" + jsonHex(p.secs) + ",\"ago\":" + String((now - p.ms) / 1000) + "}";
    }
    j += "],\"sameIp\":" + jsonStr(peerSameIp) + ",\"twice\":" + jsonHex(peerTwice) + ",\"twiceWith\":" + jsonStr(peerTwiceWith) + "}";
    return j;
}
// ==== end shared "peers"
