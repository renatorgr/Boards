/* zStatus.ino - [status] messages and which program talks to the module.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zStatus.ino
// Short status messages, printed ONLY when something changes (so they can stay on in the
// tractor). Prefix "[status]". Every line goes to the USB serial monitor and to a log kept in
// RAM that the web page shows (zWeb.ino), so the box does not have to be opened to read them.
//   - Ethernet cable / link and the module's IP address
//   - AgOpenWeb or AgOpenGPS talking to the module (first packet, and silence); which one,
//     from its hello, and the automatic output mode that follows it
//   - RTCM corrections arriving from AgOpenWeb (NTRIP) or from a tractor's module (its radio's, shared
//     on the network); and from the radio (XBee), with bad checksums and bytes that are not RTCM 3
//     (zRtcm.h); both at once; the radio's shared on the network (zUdpNtrip.ino)
//   - GPS: first position, fix quality changes, no GGA / VTG from the receiver
//   - Dual antenna heading (UM982 HPR) available or lost; single-antenna receiver (no HPR)
//     Without dual heading: WHY (UM982 HPR QF 0 / HPR not arriving with its GGA / empty
//     heading) and the last HPR line exactly as the receiver sent it
//   - Receiver sentences with a bad checksum; Teensy reading the receiver too slowly
//   - IMU (TM171 / BNO085) data arriving or lost; the receiver model (zReceiver.ino)
// A state must hold for STATUS_STABLE_MS before it is reported, so a fix or dual state
// that flickers at 10 Hz does not flood the monitor.

#include "zStatusLog.h"     // the log class (included first by the main .ino)

#define STATUS_STABLE_MS    1000    // a new state is reported after it has held this long
#define STATUS_SILENCE_MS   5000    // AgOpenWeb / RTCM / GGA considered gone after this long


StatusLogClass StatusLog;      // see zStatusLog.h

// Sentence names in the messages, by output mode (zSettings.ino; automatic: by the program)
static const char* dualSentence() { return outClassicNow() ? "$PAOGI" : "$GNTHS"; }
// Where the TM171 heading goes: classic = $PAOGI with a dual-antenna receiver (AgOpenGPS stays on
// "Dual"), $PANDA with a single-antenna one (AgOpenGPS on "Fix"); standard = $INHPR.
static const char* imuSentence()  { return outClassicNow() ? (receiverIsDual() ? "$PAOGI" : "$PANDA") : "$INHPR"; }
// AiO_WEB: the dual heading comes from the UM982 (HPR) or from the second F9P (RELPOSNED, zDualF9P.ino)
static const char* dualMsg() { return dualSrc == 'F' ? "RELPOSNED" : "HPR"; }
// Who reads the classic sentence: AgOpenGPS, or for an implement's GPS (zImplement.ino) whoever listens on UDP 9990
static const char* classicReader() { return implementMode() ? "the program (UDP 9990)" : "AgOpenGPS"; }
// After a line that says what goes to the program: in the simulator mode nothing goes (zHandlers.ino)
static const char* simHeldTag() { return cfg.simMode && !implementMode() ? " (now held back: simulator mode)" : ""; }

static uint32_t aogLastMs  = 0;     // last UDP packet from AgOpenWeb (port 8888)
static uint8_t  aogIp[4]   = {0, 0, 0, 0};
// the corrections, counted as RTCM 3 messages (zRtcm.h): from the program (NTRIP, UDP 2233)
// and from the radio (XBee LR on Serial3); and the radio's this module shared on the network (zUdpNtrip.ino)
RtcmCounter ntripRtcm, radioRtcm, shareRtcm;
// where the last corrections from the network came from: the program (on the cable, or on the XIAO's WiFi through the
// XIAO) or a tractor's module sharing its radio's. Set only by a datagram that held a whole good RTCM message, so junk
// sent to UDP 2233 does not take the name (zUdpNtrip.ino, zXiao.ino)
uint8_t ntripFromIp[4]  = { 0, 0, 0, 0 };
bool    ntripFromModule = false, ntripFromXiao = false;
// the radio's messages not shared: held back (NTRIP arriving too), not taken by the network stack, the last one not taken
// (zUdpNtrip.ino)
uint32_t shareHeld = 0, shareFailed = 0, shareFailedMs = 0;
// the last whole good message from the radio, as the framer cut it (zUdpNtrip.ino, any role): the counter above follows
// the length of a damaged message and may miss the good ones behind it, the framer looks again
uint32_t radioGoodMs = 0;

// Whole RTCM messages from the network (NTRIP) in the last 5 s: the radio's are then not shared, the receivers would get
// two bases (zUdpNtrip.ino). Datagrams to UDP 2233 that hold no RTCM message do not count.
uint32_t ntripWholeMs = 0;            // the last datagram that held a whole good message by itself (rtcmWholeIn, zRtcm.h)
bool statusNtripMessages(uint32_t now)
{
    return (ntripRtcm.lastGoodMs != 0 && now - ntripRtcm.lastGoodMs < STATUS_SILENCE_MS) ||
           (ntripWholeMs != 0 && now - ntripWholeMs < STATUS_SILENCE_MS);
}
// Whole RTCM messages from the radio in the last 5 s: noise on the radio (no good message) is no second base
bool statusRadioMessages(uint32_t now) { return radioGoodMs != 0 && now - radioGoodMs < STATUS_SILENCE_MS; }
// A radio message the network stack did not take in the last 5 s (the page warns only then; the count stays)
bool statusShareFailing(uint32_t now) { return shareFailedMs != 0 && now - shareFailedMs < STATUS_SILENCE_MS; }
void statusNoteRtcmFrom(const uint8_t* ip, bool byModule, bool viaXiao)
{
    memcpy(ntripFromIp, ip, 4);
    ntripFromModule = byModule;
    ntripFromXiao   = viaXiao;
}

// Called from ReceiveUdp() for every packet from AgOpenWeb
void statusNoteAogPacket(IPAddress ip)
{
    aogLastMs = millis();
    aogIp[0] = ip[0]; aogIp[1] = ip[1]; aogIp[2] = ip[2]; aogIp[3] = ip[3];
}

// Called from udpNtrip() for every piece of a correction packet
void statusNoteRtcm(const uint8_t* d, uint16_t len)
{
    const uint32_t now = millis();
    const uint32_t good0 = ntripRtcm.good;
    ntripRtcm.feed(d, len, now);
    // the counter missed it only if it found none here (still inside a false start): look then, not on every piece
    if (ntripRtcm.good == good0 && rtcmWholeIn(d, len)) ntripWholeMs = msStamp(now);
}

// called from loop() with the bytes from the radio (they go on to the receiver)
// For the LEDs (zLeds.ino, which comes before this file in the sketch): a program is talking to the
// module; when the last RTCM byte arrived (NTRIP or radio; 0 = never)
bool statusProgramTalking(uint32_t now) { return aogLastMs != 0 && now - aogLastMs < STATUS_SILENCE_MS; }
uint32_t statusRtcmLastMs()                 // (the later of the two, also when millis() starts again after 49 days)
{
    if (ntripRtcm.lastMs == 0) return radioRtcm.lastMs;
    if (radioRtcm.lastMs == 0) return ntripRtcm.lastMs;
    const uint32_t now = millis();
    return now - ntripRtcm.lastMs < now - radioRtcm.lastMs ? ntripRtcm.lastMs : radioRtcm.lastMs;
}

void statusNoteRadio(const uint8_t* d, uint16_t len)
{
    radioRtcm.feed(d, len, millis());
}

// every 5 s, for one source of corrections: bad checksums, bytes with no RTCM message in them
FLASHMEM static void statusRtcmWindow(RtcmCounter& r, const char* who, bool& badShown, bool& junkShown)
{
    r.window(STATUS_SILENCE_MS / 1000);
    if (r.newBad > 0)
    {
        StatusLog.line("[status] %s: %lu RTCM messages with a bad checksum in the last 5 s, %lu good (bytes lost or changed on the way)",
                       who, (unsigned long)r.newBad, (unsigned long)r.newGood);
        badShown = true;
    }
    else if (badShown && r.newGood > 0)
    {
        StatusLog.line("[status] %s: no more RTCM messages with a bad checksum", who);
        badShown = false;
    }
    const bool junk = r.newBytes >= 200 && r.newGood == 0;
    if (junk && !junkShown)
        StatusLog.line("[status] %s: %lu bytes in the last 5 s but no whole RTCM message (baud rate? not RTCM 3?)", who, (unsigned long)r.newBytes);
    junkShown = junk;
}

// ---- which program talks to the module, told apart by its hello (PGN 200, at 1 Hz
// to UDP 8888). Both send 80 81 7F C8 03 38 00 00 and a last byte:
//   AgIO (AgOpenGPS): 0x47, a fixed byte that AgIO never computes (AgIO UDP.designer.cs);
//   AgOpenWeb: the real checksum, 0x82 (PgnBuilder.BuildHelloPacket).
// The automatic output mode follows it: standard sentences for AgOpenWeb, classic for AgOpenGPS.
// Classic also before the first hello and for any other hello, because AgOpenWeb reads $PAOGI /
// $PANDA too, but AgOpenGPS does not read $GNTHS / $INHPR.
#define HOST_SWITCH_HELLOS  3       // hellos in a row from the other program before following it
#define HOST_GONE_MS        5000    // after this long without its hello the program is gone: the
                                    // next program is followed at its first hello
#define HOST_BOTH_MS        3000    // hellos from both programs within this time: two programs

static uint8_t  hostNow       = HOST_NONE;      // the program followed (last one seen)
static uint8_t  hostCand      = HOST_NONE;      // another program saying hello...
static uint8_t  hostCandN     = 0;              // ...this many times in a row
static uint32_t hostLastMs[4] = {0, 0, 0, 0};   // last hello of each kind (HostProgram)
static uint32_t hostHellos    = 0;
static uint8_t  hostIp[4]     = {0, 0, 0, 0};   // the followed program's computer: where its hello came from...
static uint32_t hostIpMs      = 0;              // ...and when it last came from there (msStamp)
static bool     hostIpNear    = false;          // ...on the cable and on the module's own subnet

static const char* hostName(uint8_t h)
{
    switch (h)
    {
        case HOST_AGOPENWEB: return "AgOpenWeb";
        case HOST_AGOPENGPS: return "AgOpenGPS";
        case HOST_OTHER:     return "another program";
        default:             return "AgOpenWeb / AgOpenGPS";
    }
}

uint8_t hostProgram() { return hostNow; }

bool outClassicNow()
{
    if (implementMode())                return true;     // one sentence per fix for the implement's logger (zImplement.ino)
    if (cfg.outputMode == OUT_CLASSIC)  return true;
    if (cfg.outputMode == OUT_STANDARD) return false;
    return hostNow != HOST_AGOPENWEB;            // automatic
}

// Hellos from AgOpenWeb and from AgOpenGPS in the last HOST_BOTH_MS
static bool hostBoth()
{
    const uint32_t now = millis();
    return hostLastMs[HOST_AGOPENWEB] != 0 && now - hostLastMs[HOST_AGOPENWEB] < HOST_BOTH_MS &&
           hostLastMs[HOST_AGOPENGPS] != 0 && now - hostLastMs[HOST_AGOPENGPS] < HOST_BOTH_MS;
}

static uint8_t helloKind(const uint8_t* d, uint16_t len)
{
    if (len != 9 || d[4] != 3) return HOST_OTHER;
    if (d[8] == 0x47) return HOST_AGOPENGPS;
    uint8_t ck = 0;
    for (uint8_t i = 2; i < 8; i++) ck += d[i];
    return d[8] == ck ? HOST_AGOPENWEB : HOST_OTHER;
}

static bool hostNear(IPAddress ip, bool viaXiao)
{
    return !viaXiao && ip[0] == Eth_myip[0] && ip[1] == Eth_myip[1] && ip[2] == Eth_myip[2];
}
FLASHMEM static void hostAt(IPAddress ip, bool viaXiao, uint32_t now)
{
    hostIp[0] = ip[0]; hostIp[1] = ip[1]; hostIp[2] = ip[2]; hostIp[3] = ip[3];
    hostIpMs   = msStamp(now);
    hostIpNear = hostNear(ip, viaXiao);
}

// Called from ReceiveUdp() for every hello (PGN 200): d = the packet, len = its length, viaXiao = it came through the XIAO
// True when the hello is from the program the module follows now (hostNow), from the computer it is followed on: an
// implement's positions go to it only
FLASHMEM bool statusNoteHello(const uint8_t* d, uint16_t len, IPAddress ip, bool viaXiao)
{
    const uint32_t now = millis();
    const uint8_t  k   = helloKind(d, len);
    const bool     goneBefore = hostNow == HOST_NONE || now - hostLastMs[hostNow] >= HOST_GONE_MS;
    hostLastMs[k] = now;
    hostHellos++;
    if (k == hostNow)
    {
        hostCandN = 0;
        // the same program on a second computer (a tablet and a PC): the one followed keeps its place until it is silent,
        // or the Messages and an implement's positions went to each in turn. One on the cable and on the module's own
        // subnet goes before any other (the XIAO's WiFi, another subnet: an implement's positions don't go there).
        const bool same = hostIp[0] == ip[0] && hostIp[1] == ip[1] && hostIp[2] == ip[2] && hostIp[3] == ip[3];
        if (!same && hostIpMs != 0 && now - hostIpMs < HOST_GONE_MS && (hostIpNear || !hostNear(ip, viaXiao))) return false;
        hostAt(ip, viaXiao, now);
        return true;
    }
    if (k == HOST_OTHER && hostNow != HOST_NONE && !goneBefore) return false;   // keep following the known program
    if (k != hostCand) { hostCand = k; hostCandN = 0; }
    if (++hostCandN < (goneBefore ? 1 : HOST_SWITCH_HELLOS)) return false;

    const bool wasClassic = outClassicNow();
    hostNow   = k;
    hostCandN = 0;
    hostAt(ip, viaXiao, now);
    char ipText[20];
    snprintf(ipText, sizeof(ipText), "%u.%u.%u.%u", (unsigned)ip[0], (unsigned)ip[1], (unsigned)ip[2], (unsigned)ip[3]);
    const char* how = k == HOST_AGOPENGPS ? "AgIO hello" : k == HOST_AGOPENWEB ? "hello" : "hello not from AgIO nor AgOpenWeb";
    if (implementMode())
        StatusLog.line("[status] Program: %s (%s from %s), not answered: this module is an implement's GPS (its positions to UDP %u)",
                       hostName(k), how, ipText, IMPLEMENT_PORT);
    else if (cfg.outputMode == OUT_AUTO)
        StatusLog.line("[status] Program: %s (%s from %s). Automatic mode: %s%s", hostName(k), how, ipText,
                       outClassicNow() ? "classic sentences ($PAOGI with the UM982, $PANDA with F9P / X20P)"
                                       : "standard sentences ($GNGGA $GNVTG $GNTHS $INHPR)",
                       outClassicNow() == wasClassic ? "" : " from now on");
    else if (k == HOST_AGOPENGPS && cfg.outputMode == OUT_STANDARD)
        StatusLog.line("[status] Program: AgOpenGPS (%s from %s), but the output mode is AgOpenWeb: AgOpenGPS does not read "
                       "$GNTHS / $INHPR - choose Automatic or AgOpenGPS on the web page", how, ipText);
    else
        StatusLog.line("[status] Program: %s (%s from %s), output mode %s (set on the web page)", hostName(k), how, ipText,
                       cfg.outputMode == OUT_CLASSIC ? "AgOpenGPS (classic)" : "AgOpenWeb (standard)");
    return true;
}

// ---- The Messages for the program's day log (README "The Messages in AgOpenWeb's day log")
// Every line of the Messages (zStatusLog.h) goes to renatorgr/AgOpenWeb as one UDP datagram to LOGSHARE_PORT of the
// computer its hello comes from, so a whole day is kept there and not the last LOG_LINES lines here:
//   AOWLOG <tab> 1 <tab> the module's name <tab> line number <tab> millis() now <tab> millis() of the line <tab> text
// A port of its own, so nothing of it reaches the program's 9999 (an implement's GPS sends nothing there). Text only:
// the program writes it down and does nothing with it. One line every LOGSHARE_EVERY_MS, from statusUpdate(), and only
// with AgOpenWeb's hello in the last HOST_GONE_MS; when it comes (back), the lines still kept here go again from the
// oldest, start-up included: the program knows by the number and the time since start-up which ones it has. A datagram
// lost is a number missing there. Not while the program is on the XIAO's WiFi (the bridge passes the program's data only).
#define LOGSHARE_EVERY_MS 25
#define LOGSHARE_HEAD PSTR("AOWLOG\t1\t%s\t%lu\t%lu\t%lu\t")
FLASHMEM static void logShareTick(uint32_t now)
{
    static uint32_t next = 1, sentMs = 0;
    static bool heard = false;
    static uint8_t to[4] = {0, 0, 0, 0};
    const bool here = Ethernet_running && !xiaoBridgeWifi() && hostNow == HOST_AGOPENWEB && hostIpMs != 0 && now - hostIpMs < HOST_GONE_MS;
    if (here && (!heard || memcmp(to, hostIp, 4) != 0)) { next = 1; memcpy(to, hostIp, 4); }     // (another computer now: from the oldest)
    heard = here;
    if (!here || now - sentMs < LOGSHARE_EVERY_MS) return;
    if (next + LOG_LINES < StatusLog.nextSeq) next = StatusLog.nextSeq - LOG_LINES;     // written over since
    if (next >= StatusLog.nextSeq) return;
    sentMs = now;
    const LogLine& l = StatusLog.lines[next % LOG_LINES];
    char head[64];
    const int n = snprintf(head, sizeof(head), LOGSHARE_HEAD, implementMode() ? PSTR("AiO implement") : PSTR("AiO tractor"),
                           (unsigned long)next, (unsigned long)now, (unsigned long)l.ms);
    next++;
    if (Eth_udpAutoSteer.beginPacket(IPAddress(hostIp[0], hostIp[1], hostIp[2], hostIp[3]), LOGSHARE_PORT) != 1) return;
    Eth_udpAutoSteer.write((const uint8_t*)head, (size_t)n);
    Eth_udpAutoSteer.write((const uint8_t*)l.text, strlen(l.text));
    Eth_udpAutoSteer.endPacket();
}

// A value that is reported only after it has been stable for STATUS_STABLE_MS
struct StableState
{
    int      reported  = -999;      // last value printed
    int      candidate = -999;
    uint32_t sinceMs   = 0;

    bool update(int v)              // true when v should be printed now
    {
        if (v != candidate) { candidate = v; sinceMs = millis(); }
        if (candidate != reported && millis() - sinceMs >= STATUS_STABLE_MS)
        {
            reported = candidate;
            return true;
        }
        return false;
    }
};

static const char* fixName(int q)
{
    switch (q)
    {
        case 0:  return "no fix";
        case 1:  return "single, no corrections";
        case 2:  return "DGPS";
        case 4:  return "RTK fixed";
        case 5:  return "RTK float";
        default: return "other";
    }
}

static void printIp(const uint8_t* ip)
{
    StatusLog.print(ip[0]); StatusLog.print('.'); StatusLog.print(ip[1]); StatusLog.print('.');
    StatusLog.print(ip[2]); StatusLog.print('.'); StatusLog.print(ip[3]);
}

// Back to "hhmmss.ss" from utcCs() (the time field x 100; -1 -> "none")
static void csToText(int32_t cs, char* out, size_t n)
{
    if (cs < 0) { snprintf(out, n, "none"); return; }
    snprintf(out, n, "%06ld.%02ld", (long)(cs / 100), (long)(cs % 100));
}

// Every 5 s: the sentence types the receiver sent in that window, with their rate, e.g.
// "[status] GPS: the receiver sends (last 5 s): GNGGA 10.0 Hz, GNHPR 10.0 Hz, GNVTG 10.0 Hz".
// Printed only when the set of types changes (GGA, VTG, HPR...: the talker GN / GP is left out of the
// comparison). Counted before the parser (zHandlers.ino).
char rxTypesLast[300] = "";        // the last 5 s summary (web page)

FLASHMEM static void statusRxTypes()
{
    static char reportedSet[160] = "";
    // sort by name (tiny table)
    for (uint8_t a = 0; a < rxTypeCount; a++)
        for (uint8_t b = a + 1; b < rxTypeCount; b++)
            if (strcmp(rxTypes[b].name, rxTypes[a].name) < 0) { RxType t = rxTypes[a]; rxTypes[a] = rxTypes[b]; rxTypes[b] = t; }

    char set[160] = "", line[300] = "";
    for (uint8_t k = 0; k < rxTypeCount; k++)
    {
        char item[48];
        // the set without the talker (GNGGA and GPGGA are both GGA): a UM982 with a GPS-only fix switches
        // between GN and GP every few seconds, and the line would come every 5 s
        const char* nm = rxTypes[k].name;
        const char* ty = (strlen(nm) == 5 && (nm[0] == 'G' || nm[0] == 'B')) ? nm + 2 : nm;
        char key[20];
        snprintf(key, sizeof(key), ",%.15s,", ty);
        char have[164];
        snprintf(have, sizeof(have), ",%s,", set);
        if (!strstr(have, key))
        {
            snprintf(item, sizeof(item), "%s%.15s", set[0] ? "," : "", ty);
            strncat(set, item, sizeof(set) - strlen(set) - 1);
        }
        const unsigned tenths = (unsigned)rxTypes[k].count * 10u / (STATUS_SILENCE_MS / 1000u);   // Hz x 10 (whole numbers, no compiler warning)
        snprintf(item, sizeof(item), "%s%.15s %u.%u Hz", k ? ", " : "", rxTypes[k].name, tenths / 10u, tenths % 10u);
        strncat(line, item, sizeof(line) - strlen(line) - 1);
    }
    if (rxTypeOthers)
    {
        char item[40];
        snprintf(item, sizeof(item), " + %u lines of other types", (unsigned)rxTypeOthers);
        strncat(line, item, sizeof(line) - strlen(line) - 1);
    }
    rxTypeCount  = 0;
    rxTypeOthers = 0;
    memcpy(rxTypesLast, line, sizeof(rxTypesLast));          // for the web page, every window (same size, ends in '\0')

    if (set[0] == '\0' || !strcmp(set, reportedSet)) return;   // nothing / same set as reported
    memcpy(reportedSet, set, sizeof(reportedSet));           // same size, ends in '\0'
    StatusLog.print("[status] GPS: the receiver sends (last 5 s): ");
    StatusLog.println(line);
}

// While there is no dual heading: say WHY (the most frequent reason over the last 5 s window), then
// (when the state starts) what the program gets meanwhile, then the last HPR exactly as the receiver
// sent it. Printed when the state starts, and again when the reason changes.
static int noDualWhyReported = -1;
FLASHMEM static void statusNoDualWhy(bool force, const char* meanwhile)   // meanwhile: nullptr = only the reason
{
    int why = epochNoDual;                         // fallback: the last epoch's reason
    uint32_t best = 0;
    for (int r = NODUAL_NOT_IN_TIME; r < NODUAL_COUNT; r++)
        if (noDualCount[r] > best) { best = noDualCount[r]; why = r; }
    if (why < NODUAL_NOT_IN_TIME) return;          // nothing to explain (dual OK / no HPR at all)
    if (!force && why == noDualWhyReported) return;
    noDualWhyReported = why;

    char b[400];
    if (why == NODUAL_QF && dualSrc == 'F' && dualF9pRefMiss)
        snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - the second F9P gets no corrections from the first one "
                               "(RELPOSNED refPosMiss / refObsMiss, carrSoln %u): the RTCM goes from the first F9P's UART2 to the "
                               "second one's UART2 - see both receiver checks on the GPS tab (RTCM out on the first, in on the second)",
                 dualF9pCarr);
    else if (why == NODUAL_QF && dualSrc == 'F' && dualF9pCarr == 2 && !dualF9pHeadingValid)
        snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - the second F9P has RTK fixed but flags its heading as not "
                               "valid (relPosHeadingValid 0, baseline %.1f cm): antennas too close, or the same antenna twice?",
                 (double)dualF9pBaseline);
    else if (why == NODUAL_QF && dualSrc == 'F')
        snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - the second F9P has no RTK fixed solution between "
                               "the antennas (carrSoln %u%s): antennas, cables, the RTCM from the first F9P", dualF9pCarr,
                 dualF9pCarr == 1 ? ", float" : "");
    else if (why == NODUAL_QF)
        snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - the UM982 sends HPR with QF %d: "
                               "it has no heading solution from its two antennas (antennas, cables, UM982 heading setup)", hprQf);
    else if (why == NODUAL_NOT_IN_TIME)
    {
        const uint32_t now = millis();
        char tH[16], tG[16];
        csToText(hprUtcCs, tH, sizeof(tH));
        csToText(ggaUtcCs, tG, sizeof(tG));
        if (hprLateAtMs != 0 && now - hprLateAtMs < 2000)
            snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - the %s arrives too late, %lu ms after its GGA "
                                   "(the firmware waits %d ms; %lu late so far). Please send this line",
                     dualMsg(), (unsigned long)hprLateMs, cfg.epochWaitMs, (unsigned long)hprLateCount);
        else if (now - hprMs > 500)
            snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - %s stopped sending %s (last one %lu ms ago)",
                     dualSrc == 'F' ? "the second F9P" : "the receiver", dualMsg(), (unsigned long)(now - hprMs));
        else if (ggaUtcCs < 0)                      // the GGA has no time (most often no satellites yet), so nothing can match it
            snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading yet - the receiver's GGA has no time (most often: no "
                                   "satellites since it started; antennas, cables, a clear sky), so its %s has no position to go with", dualMsg());
        else
            snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - %s arrives but its time (%s) does not match "
                                   "the GGA time (%s). Please send this line", dualMsg(), tH, tG);
    }
    else
        snprintf(b, sizeof(b), "[status] Dual: no dual-antenna heading - %s QF %d but its heading is empty or out of range", dualMsg(), hprQf);
    StatusLog.println(b);
    if (meanwhile && meanwhile[0]) StatusLog.println(meanwhile);
    StatusLog.print(dualSrc == 'F' ? "[status] last RELPOSNED from the second F9P: " : "[status] last HPR from the receiver: ");
    StatusLog.println(hprRawLast[0] ? hprRawLast : "(none)");
}

// Called from loop()
void statusUpdate()
{
    static StableState link, aog, rtcm, radio, ggaSeen, vtgSeen, fix, dual, tm171, both, twoSources, shared;
    static bool firstPosition = true;
    static bool everGga = false;
    const uint32_t now = millis();
    logShareTick(now);

    // ---- Ethernet cable / IP
    if (Ethernet_running)
    {
        const int up = (Ethernet.linkStatus() == LinkON) ? 1 : 0;
        if (link.update(up))
        {
            if (up)
            {
                StatusLog.print("[status] Ethernet: link up, module IP ");
                StatusLog.print(Ethernet.localIP());
                StatusLog.print(" (web page http://");
                StatusLog.print(Ethernet.localIP());
                if (implementMode())               // an implement's GPS: nothing to the program's 9999; where to, zImplement.ino says
                {
                    StatusLog.print("/), positions to UDP ");
                    StatusLog.println(IMPLEMENT_PORT);
                }
                else
                {
                    StatusLog.print("/), sending to ");
                    StatusLog.print(Eth_ipDestination);
                    StatusLog.print(":");
                    StatusLog.println(portDestination);
                }
            }
            else StatusLog.println("[status] Ethernet: cable unplugged / no link");
        }
    }

    // ---- AgOpenWeb / AgOpenGPS (named after its hello)
    const int aogOn = (aogLastMs != 0 && now - aogLastMs < STATUS_SILENCE_MS) ? 1 : 0;
    if (aog.update(aogOn))
    {
        if (aogOn)
        {
            StatusLog.print("[status] "); StatusLog.print(hostName(hostNow)); StatusLog.print(" connected, IP "); printIp(aogIp);
            if (xiaoBridgeWifi()) StatusLog.print(" (on the XIAO's WiFi, through the XIAO)");
            StatusLog.println();
        }
        else if (aogLastMs != 0) { StatusLog.print("[status] "); StatusLog.print(hostName(hostNow)); StatusLog.println(" silent for 5 s"); }
    }
    if (both.update(hostBoth() ? 1 : 0) && hostBoth())
        StatusLog.line("[status] Hellos from AgOpenWeb AND AgOpenGPS: two programs talk to the module - close one (the output follows %s)",
                       hostName(hostNow));

    // ---- RTCM corrections from the program (NTRIP) and from the radio
    const int rtcmOn = ntripRtcm.arriving(now, STATUS_SILENCE_MS) ? 1 : 0;
    // the sender named in the line; a new sender while they go on arriving is said too, once in 5 s at most
    static uint8_t  saidIp[4] = { 0, 0, 0, 0 };
    static bool     saidModule = false, saidXiao = false;
    static uint32_t saidMs = 0;
    const bool newSender = memcmp(saidIp, ntripFromIp, 4) != 0 || saidModule != ntripFromModule || saidXiao != ntripFromXiao;
    const bool rtcmChanged = rtcm.update(rtcmOn), arrivingNow = rtcmChanged && rtcmOn;
    if (arrivingNow || (rtcmOn && newSender && ntripFromIp[0] != 0 && (saidMs == 0 || now - saidMs >= STATUS_SILENCE_MS)))
    {
        const char* how = arrivingNow ? "arriving" : "now coming";
        if (ntripFromModule)
            StatusLog.line("[status] RTCM corrections %s from the tractor's module at %u.%u.%u.%u (its radio's, shared on the network)",
                           how, ntripFromIp[0], ntripFromIp[1], ntripFromIp[2], ntripFromIp[3]);
        else if (arrivingNow && ntripFromIp[0] == 0) StatusLog.line("[status] RTCM corrections arriving from %s (NTRIP)", hostName(hostNow));
        else StatusLog.line("[status] RTCM corrections %s from %s (NTRIP) at %u.%u.%u.%u%s", how, hostName(hostNow),
                            ntripFromIp[0], ntripFromIp[1], ntripFromIp[2], ntripFromIp[3], ntripFromXiao ? ", on the XIAO's WiFi" : "");
        memcpy(saidIp, ntripFromIp, 4);
        saidModule = ntripFromModule;
        saidXiao   = ntripFromXiao;
        saidMs     = msStamp(now);
    }
    else if (rtcmChanged && !rtcmOn && ntripRtcm.lastMs != 0) StatusLog.println("[status] RTCM corrections (NTRIP) stopped 5 s ago");
    const int radioOn = radioRtcm.arriving(now, STATUS_SILENCE_MS) ? 1 : 0;
    if (radio.update(radioOn))
    {
        if (radioOn) StatusLog.println("[status] Radio (XBee): RTCM corrections arriving");
        else if (radioRtcm.lastMs != 0) StatusLog.println("[status] Radio (XBee): corrections stopped 5 s ago");
    }
    // both at once: the receiver gets two bases (or one base twice); the radio's are not shared then (zUdpNtrip.ino)
    const int two = statusNtripMessages(now) && statusRadioMessages(now) ? 1 : 0;
    if (twoSources.update(two))
    {
        if (two) StatusLog.line("[status] Corrections from the radio AND from the network (UDP 2233) at once: the receiver gets two bases - "
                                "switch NTRIP off in AgOpenWeb while the radio base works%s",
                                implementMode() ? "" : " (meanwhile the radio's are not shared on the network)");
        else StatusLog.println("[status] Corrections from one source again");
    }
    // the radio's shared on the network for an implement's GPS (zUdpNtrip.ino)
    const int shareOn = shareRtcm.arriving(now, STATUS_SILENCE_MS) ? 1 : 0;
    if (shared.update(shareOn))
    {
        if (shareOn) StatusLog.line("[status] Radio (XBee): corrections shared on the network for an implement's GPS (UDP %u to %u.%u.%u.255)",
                                    AOGNtripPort, Eth_myip[0], Eth_myip[1], Eth_myip[2]);
        else if (shareRtcm.lastMs != 0) StatusLog.println("[status] Radio (XBee): corrections no longer shared on the network");
    }

    // ---- GGA from the receiver
    const int ggaOn = (ggaMs != 0 && now - ggaMs < STATUS_SILENCE_MS) ? 1 : 0;
    if (ggaOn) everGga = true;
    if (ggaSeen.update(ggaOn) && !ggaOn && everGga)
        StatusLog.println("[status] GPS: no GGA from the receiver for 5 s");

    // ---- Fix quality and first position
    if (ggaOn)
    {
        const int q = atoi(fixQuality);
        if (fix.update(q))
        {
            StatusLog.print("[status] GPS: ");
            StatusLog.print(fixName(q));
            StatusLog.print(" (fix "); StatusLog.print(q);
            StatusLog.print(", "); StatusLog.print(numSats); StatusLog.print(" satellites");
            if (ageDGPS[0] != '\0') { StatusLog.print(", correction age "); StatusLog.print(ageDGPS); StatusLog.print(" s"); }
            StatusLog.println(")");
        }
        if (firstPosition && q > 0 && latitude[0] != '\0')
        {
            firstPosition = false;
            StatusLog.print("[status] GPS: first position ");
            StatusLog.print(nmeaToDeg(latitude, latNS[0]), 7); StatusLog.print(", ");
            StatusLog.print(nmeaToDeg(longitude, lonEW[0]), 7);
            StatusLog.print(", altitude "); StatusLog.print(altitude); StatusLog.println(" m");
        }
    }

    // ---- VTG (speed) from the receiver
    if (ggaOn)
    {
        const int vtgOn = (vtgMs != 0 && now - vtgMs < STATUS_SILENCE_MS) ? 1 : 0;
        if (vtgSeen.update(vtgOn))
        {
            if (vtgOn) StatusLog.println("[status] GPS: VTG arriving, speed from the receiver");
            else       StatusLog.println("[status] GPS: no VTG from the receiver, speed computed from the positions");
        }
    }

    // ---- AiO_WEB: the second F9P on the GPS2 port (zDualF9P.ino): its RELPOSNED arriving or not
    {
        static StableState f9p2;
        const int s = !dualF9pOn() ? -1 : (dualF9pMs != 0 && now - dualF9pMs < STATUS_SILENCE_MS) ? 1 : 0;
        if (f9p2.update(s) && s >= 0)
        {
            if (s) StatusLog.line("[status] Second F9P (GPS2 port): RELPOSNED arriving, baseline %.1f cm", dualF9pBaseline);
            else   StatusLog.line("[status] Second F9P (GPS2 port): no RELPOSNED for %u s (%lu bytes, %lu bad UBX frames so far) - "
                                  "check its UART1 output: UBX-NAV-RELPOSNED at 460800", STATUS_SILENCE_MS / 1000,
                                  (unsigned long)dualF9pBytes, (unsigned long)dualF9pBad);
        }
    }

    // ---- Dual antenna heading (UM982 HPR -> $GNTHS) vs TM171 heading ($INHPR)
    if (ggaOn)
    {
        int d;
        const bool hprSeen = hprMs != 0 && (now - hprMs) < RECEIVER_SEEN_MS;
        if (!hprSeen) d = 0;                       // no HPR: single-antenna receiver (or HPR not configured)
        else d = epochDual ? 2 : 1;                // 2 dual heading, 1 HPR present but no dual heading
        if (dual.update(d))
        {
            if (d == 2)
            {
                StatusLog.print(dualSrc == 'F' ? "[status] Dual: dual-antenna heading OK (second F9P, RELPOSNED, RTK" : "[status] Dual: dual-antenna heading OK (HPR QF ");
                if (dualSrc != 'F') StatusLog.print(epochHprQf);
                StatusLog.print(epochHprQf == 4 ? " fixed), sent as " : " float), sent as ");
                StatusLog.println(dualSentence());
            }
            else if (d == 1)
            {
                // what the program gets while there is no dual heading (after the reason: statusNoDualWhy)
                char m[200];
                if (outClassicNow())
                {
                    if (tmHeadingUsable())
                        snprintf(m, sizeof(m), "[status] Dual: meanwhile %s gets the %s heading in $PAOGI (%s)", classicReader(), imuName(),
                                 offsetFrom == 'C' ? "aligned to the GPS course" : "aligned to the dual heading, corrected by the GPS course");
                    else
                        snprintf(m, sizeof(m), "[status] Dual: meanwhile %s gets the GPS course in $PAOGI while moving (%s %s)", classicReader(), imuName(),
                                 !epochTmOk ? "lost" : !yawSignLocked ? "turning direction not known yet - set it on the Settings page or drive a few curves"
                                                                      : "not aligned yet - drive straight above 3 km/h");
                }
                else
                    snprintf(m, sizeof(m), "[status] Dual: meanwhile AgOpenWeb uses the %s heading (%s; $GNTHS mode V)", imuName(), imuSentence());
                statusNoDualWhy(true, m);
            }
            else
            {
                if (receiverIsDual() && dualSrc == 'F')
                    StatusLog.line("[status] Dual: the second F9P stopped sending RELPOSNED, %s gets the %s heading (%s) - check the second F9P (UBX-NAV-RELPOSNED on UART1, 460800)",
                                   outClassicNow() ? classicReader() : "AgOpenWeb", imuName(), outClassicNow() ? "$PAOGI" : imuSentence());
                else if (!outClassicNow())
                    StatusLog.line("[status] Single antenna: no HPR from the receiver (%s, or HPR off), AgOpenWeb uses the %s heading (%s) - set Dual GPS off%s",
                                   rxShortName("F9P / X20P"), imuName(), imuSentence(), simHeldTag());
                else if (receiverIsDual())
                    StatusLog.line("[status] Dual: the UM982 stopped sending HPR, %s gets the %s heading ($PAOGI) - check the UM982 output (GPHPR 0.1)", classicReader(), imuName());
                else
                    StatusLog.line("[status] Single antenna: no HPR from the receiver (%s), sending $PANDA with the %s heading%s%s",
                                   rxShortName("F9P / X20P"), imuName(), implementMode() ? "" : " - set the AgOpenGPS heading source to Fix", simHeldTag());
                if (dualSrc != 'F' && hprRawMs != 0 && now - hprRawMs < RECEIVER_SEEN_MS)
                {
                    // HPR lines ARE coming in, but none reached HPR_Handler: the parser rejects them
                    StatusLog.print("[status] but HPR lines are arriving and none is accepted (bad format?) - please send this line: ");
                    StatusLog.println(hprRawLast);
                }
                else if (hprRawLast[0])
                {
                    char b[80];
                    snprintf(b, sizeof(b), "[status] the last %s arrived %lu s ago: ", dualSrc == 'F' ? "RELPOSNED" : "HPR line", (unsigned long)((now - hprRawMs) / 1000));
                    StatusLog.print(b);
                    StatusLog.println(hprRawLast);
                }
            }
        }
    }

    // ---- IMU heading: yaw direction learned, aligned without dual heading, glitches compensated
    {
        static bool     signReported  = false;
        static bool     courseAligned = false;
        static uint32_t jumpsReported = 0, reseedsReported = 0;
        if (cfg.tm171YawSign == 0 && yawSignLocked && !signReported)
        {
            signReported = true;
            StatusLog.line("[status] %s: yaw direction learned from the %s: %s (it can be set on the Settings page to skip learning)", imuName(),
                           signSrc == 'C' ? "GPS course" : "dual heading", yawSign > 0 ? "+1" : "-1");
        }
        if (offsetSeeded && offsetFrom == 'C' && !courseAligned)
        {
            courseAligned = true;
            StatusLog.line("[status] %s: heading aligned to the GPS course (no dual heading yet; forward travel assumed)", imuName());
        }
        if (tmJumpCount != jumpsReported)
        {
            jumpsReported = tmJumpCount;
            StatusLog.line("[status] %s: yaw jumped more than %d deg in 100 ms, compensated (%lu so far)", imuName(), (int)TM171_JUMP_DEG, (unsigned long)tmJumpCount);
        }
        if (courseReseedCount != reseedsReported)
        {
            reseedsReported = courseReseedCount;
            StatusLog.line("[status] %s: heading did not match the GPS course for 3 s, re-aligned to it (forward assumed; %lu so far)", imuName(), (unsigned long)courseReseedCount);
        }
    }

    // ---- Every 5 s: reason for no dual heading (if it changed), bad checksums, serial backlog
    static uint32_t windowMs = 0;
    static uint32_t crcAtWindow = 0;
    static bool     crcBad = false, slowRead = false;
    static uint8_t  readOkWins = 0;                // windows read on time since the last late one
    if (now - windowMs >= STATUS_SILENCE_MS)
    {
        windowMs = now;
        if (dual.reported == 1) statusNoDualWhy(false, nullptr);
        for (int r = 0; r < NODUAL_COUNT; r++) noDualCount[r] = 0;

        // What the receiver sends (every sentence type, before the parser). Printed when the set changes.
        statusRxTypes();

        // the corrections: rate, bad checksums
        static bool ntripBad = false, ntripJunk = false, radioBad = false, radioJunk = false;
        statusRtcmWindow(ntripRtcm, "NTRIP", ntripBad, ntripJunk);
        statusRtcmWindow(radioRtcm, "Radio (XBee)", radioBad, radioJunk);
        shareRtcm.window(STATUS_SILENCE_MS / 1000);       // only its rate: what is shared has a good checksum
        static uint32_t shareFailedAt = 0;
        static bool     shareFailing  = false;
        if (shareFailed != shareFailedAt && !shareFailing)
            StatusLog.line("[status] Radio (XBee): %lu messages not put on the network in the last 5 s (the network stack did not take them)",
                           (unsigned long)(shareFailed - shareFailedAt));
        else if (shareFailed == shareFailedAt && shareFailing && shareRtcm.newGood > 0)
            StatusLog.println("[status] Radio (XBee): messages put on the network again");
        if (shareFailed != shareFailedAt) shareFailing = true;
        else if (shareRtcm.newGood > 0) shareFailing = false;
        shareFailedAt = shareFailed;

        const uint32_t crcNew = nmeaCrcErrors - crcAtWindow;
        crcAtWindow = nmeaCrcErrors;
        if (crcNew > 0)
        {
            char b[160];
            snprintf(b, sizeof(b), "[status] GPS: %lu sentences from the receiver with a bad checksum in the last 5 s (bytes lost or corrupted on the serial line)", (unsigned long)crcNew);
            StatusLog.println(b);
            crcBad = true;
        }
        else if (crcBad)
        {
            StatusLog.println("[status] GPS: no more bad checksums from the receiver");
            crcBad = false;
        }

        // More than one whole epoch (GGA + VTG + HPR, about 210 bytes) waiting in the serial buffer
        const uint16_t peak = gnssRxPeak;
        gnssRxPeak = 0;
        readOkWins = peak >= 256 ? 0 : (readOkWins < 255 ? readOkWins + 1 : 255);
        if (peak >= 256 && !slowRead)
        {
            char b[160];
            snprintf(b, sizeof(b), "[status] GPS: the Teensy is reading the receiver late (up to %u bytes waiting in the serial buffer)", (unsigned)peak);
            StatusLog.println(b);
            slowRead = true;
        }
        else if (slowRead && readOkWins >= 6)          // 30 s on time (not one window: it came and went every 10 s)
        {
            StatusLog.println("[status] GPS: receiver data read on time again");
            slowRead = false;
        }
    }

    // ---- IMU (TM171 or BNO085, zImu.ino)
    const int tmOn = (TM171DataSeen && TM171lastData < TM171_FRESH_MS) ? 1 : 0;
    if (tm171.update(tmOn))
    {
        if (tmOn) StatusLog.line("[status] %s: data OK (roll, and heading without dual antenna)", imuName());
        else      StatusLog.line("[status] %s: NO DATA - no roll, no IMU heading (%s)", imuName(), outClassicNow() ? "$PANDA heading 65535" : "$INHPR QF 0");
    }
}
