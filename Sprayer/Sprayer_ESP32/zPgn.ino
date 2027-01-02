/* zPgn.ino - the UDP messages (PGNs) to and from AgOpenWeb / AgOpenGPS.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   Message layouts after the official AgOpenGPS Machine_UDP_v5 module by Brian Tee
   (AgOpenGPS-Official/Boards, GPL v3) and Docs/PGN.md of AgOpenWeb.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Received on port 8888, source 0x7F (the program):
//   239 machine data (sections 1-16), 229 sections 1-64 (bytes 5-12, 8 per byte, section 1 = byte 5 bit 0;
//   sent with every 239 when the tool has more than 16 sections), 238 machine config, 236 output functions,
//   235 section dimensions (widths of sections 1-16 in cm, uint16, bytes 5-36; number of sections in byte 37;
//   sent at the program's start and when the tool's sections change), 201 subnet, 200 hello, 202 scan
// Sent to <subnet>.255 port 9999, source 0x7B (machine module), checksum = sum of bytes 2..n-2:
//   123 hello reply (sections 1-16 open), 203 scan reply (to 255.255.255.255),
//   237 every 200 ms, as the AgOpenGPS AiO v26 sends it:
//       80 81 7B ED 08 | sections 1-16 open (2) | lift (0 off, 1 down, 2 up) | tramline | geo stop | status | 0 | 0 | CRC
//   160 sprayer readings at 1 Hz (sections 1-8 in byte 14, 9-16 in byte 15), only when the machine has
//       a pressure sensor or a flow meter (page setting)
//   161 ISOBUS process data at 1 Hz, right after the 160 (and only with it): 8 bytes per value, as the
//       ISO 11783-10 Process Data Message (the "ISOBUS Data Everywhere" proposal of the AgOpenGPS ISOBUS group):
//       byte 0 = command 3 ("value") in bits 0-3 + element number bits 0-3 in bits 4-7, byte 1 = element number
//       bits 4-11, bytes 2-3 = DDI, bytes 4-7 = value, int32; all little-endian. Element 0 = the sprayer, 1 = its boom.
//       A value that is not known (no sensor, stopped, no target) is left out of that message.
//         DDI   194 actual pressure, 0.1 Pa (bar x 1 000 000)       element 1, pressure sensor fitted
//               37 actual flow, mm3/s (L/min x 16 667)                element 1, flow meter fitted
//              351 total volume, ml                                   element 0, flow meter fitted
//              141 actual work state: master switch, 1 on, 0 off      element 1
//              161 actual condensed work state 1-16: 2 bits per section (01 open, 00 closed, 11 not there)  element 1
//                2 actual rate, 0.01 mm3/m2 (L/ha x 10 000)           element 1, while moving with the widths known
//                1 target rate, same unit                             element 1, when a target is set
//              193 the pressure that gives the target now, 0.1 Pa     element 1
//              195 minimum pressure, 196 maximum pressure, 0.1 Pa     element 1, when set
//            57344 (proprietary range) sprayer alarms: the ALARM_* bits, always sent  element 1
//   221 hardware message, the text the program shows on its screen for a few seconds (AgOpenGPS layout, as the
//       AiO Teensy sends it): seconds to show, colour (0 warning, 1 normal), text of 60 bytes at most. Sent when an
//       alarm comes on or goes off, and every ALARM_REPEAT_S while one is on. The official AgOpenWeb reads it (161 only
//       the fork).

static uint8_t rx[300];

void udpStart()
{
    udp.begin(LISTEN_PORT);
}

static void sendPgn(uint8_t* msg, size_t length, IPAddress to)
{
    if (!staUp()) return;                                   // nobody to talk to yet
    msg[length - 1] = pgnChecksum(msg, length);
    udp.beginPacket(viaGateway ? gatewayIp() : to, SEND_PORT);     // through the XIAO: to it only ("xiao-network" in the main file)
    udp.write(msg, length);
    udp.endPacket();
}

static IPAddress broadcastIp()
{
    return IPAddress(cfg.subnet[0], cfg.subnet[1], cfg.subnet[2], 255);
}

// Every 200 ms, PGN 237 "from machine", in the layout of the AgOpenGPS AiO v26 firmware (MachineProcessor):
// what the outputs really do (sections, lift, tramline, geo stop; all off while the program is silent) and
// a status byte, bit 0 = the program's PGN 239 still arrives. The official Machine_UDP_v5 sends dummy content.
void sendSignOfLife()
{
    const uint8_t lift = linkOk && isLower ? 1 : linkOk && isRaise ? 2 : 0;
    uint8_t msg[] = { 0x80, 0x81, 0x7B, 237, 8,
                      lowByte(sectionsOn), highByte(sectionsOn), lift, (uint8_t)(linkOk ? tramline & 3 : 0),
                      (uint8_t)(linkOk && geoStop ? 1 : 0), (uint8_t)(linkOk ? 1 : 0), 0, 0, 0 };
    sendPgn(msg, sizeof(msg), broadcastIp());
}

// At 1 Hz, PGN 160: the sprayer readings for the AgOpenWeb fork's sprayer strip. Sections 1-8 in
// byte 14 as the fork reads them; sections 9-16 in byte 15 (the fork and the Teensy accept the longer
// message and still read byte 14). With no sensor fitted there is nothing to report: no PGN 160,
// so the program and the AiO page show no sprayer readings; its sections still go out in the hello reply
void sendReadings()
{
    if (!cfg.sensors) return;
    const uint16_t p = pressureBar * 100;                   // hundredths of a bar
    const uint16_t f = flowLpm * 100;                       // hundredths of a L/min
    const uint32_t t = totalLitres * 10;                    // tenths of a litre
    uint8_t msg[] = { 0x80, 0x81, 0x7B, SPRAYER_PGN, 11,
                      lowByte(p), highByte(p),
                      lowByte(f), highByte(f),
                      (uint8_t)t, (uint8_t)(t >> 8), (uint8_t)(t >> 16), (uint8_t)(t >> 24),
                      masterOn, lowByte(sectionsOn), highByte(sectionsOn),
                      0 };
    sendPgn(msg, sizeof(msg), broadcastIp());
}

// One process data value (8 bytes) into msg at n, n moved on
static void pdValue(uint8_t* msg, size_t& n, uint16_t element, uint16_t ddi, int32_t value)
{
    msg[n++] = 3 | (uint8_t)((element & 0x0F) << 4);        // command 3 = value
    msg[n++] = (uint8_t)(element >> 4);
    msg[n++] = lowByte(ddi);
    msg[n++] = highByte(ddi);
    for (uint8_t b = 0; b < 4; b++) msg[n++] = (uint8_t)((uint32_t)value >> (8 * b));
}

static int32_t barToPd(float bar) { return (int32_t)lroundf(fminf(bar, 2000.0f) * 1000000.0f); }   // 0.1 Pa (32 bits end at 2147 bar)
static int32_t lhaToPd(float lha) { return (int32_t)lroundf(lha * 10000.0f); }         // 0.01 mm3/m2

// The sections the boom has: those of the program's tool (PGN 235), else the highest section a relay follows
static uint8_t boomSections()
{
    if (cfg.toolSections) return cfg.toolSections > MAX_TOOL_SECTIONS ? MAX_TOOL_SECTIONS : cfg.toolSections;
    uint8_t top = 0;
    for (uint8_t i = 0; i < NUM_RELAYS; i++) { const uint8_t f = relayFn(i); if (f >= 1 && f <= MAX_TOOL_SECTIONS && f > top) top = f; }
    return top;
}

// The sections no relay follows (noRelayTick says so): those of the boom (boomSections()) and any the program has
// asked for since the start (secTop), less those a relay follows. A hole in the pin config (AgOpenWeb's leaves pins
// 7-8 empty as it comes) or more sections than relays: the sprayer is alone on its boom, so each one is a mistake.
uint64_t noRelaySections()
{
    uint64_t covered = 0;
    for (uint8_t i = 0; i < NUM_RELAYS; i++)
    {
        const uint8_t f = relayFn(i);
        if (f >= 1 && f <= MAX_SECTIONS) covered |= (uint64_t)1 << (f - 1);
    }
    const uint8_t boom = boomSections(), top = boom > secTop ? boom : secTop;
    const uint64_t want = top >= 64 ? ~(uint64_t)0 : ((uint64_t)1 << top) - 1;
    return want & ~covered;
}

// Where to put it right, after the warning
const char* noRelayWhere() { return "AgOpenWeb Pin config"; }

// At 1 Hz, PGN 161: the sprayer's values as ISOBUS process data (layout above). Sent with the 160.
void sendProcessData()
{
    if (!cfg.sensors) return;
    uint8_t msg[5 + 8 * 13 + 1] = { 0x80, 0x81, 0x7B, PROCESS_DATA_PGN, 0 };
    size_t n = 5;
    if (cfg.sensors & SENSOR_PRESSURE) pdValue(msg, n, 1, 194, barToPd(pressureBar));
    if (cfg.sensors & SENSOR_FLOW)
    {
        pdValue(msg, n, 1, 37, (int32_t)lroundf(flowLpm * 1000000.0f / 60.0f));
        pdValue(msg, n, 0, 351, (int32_t)lroundf(totalLitres * 1000.0f));
    }
    pdValue(msg, n, 1, 141, masterOn ? 1 : 0);
    uint32_t condensed = 0;
    const uint8_t boom = boomSections();
    for (uint8_t i = 0; i < 16; i++)
        condensed |= (uint32_t)(i >= boom ? 3 : ((sectionsOn >> i) & 1) ? 1 : 0) << (2 * i);
    pdValue(msg, n, 1, 161, (int32_t)condensed);
    if (rateLha >= 0) pdValue(msg, n, 1, 2, lhaToPd(rateLha));
    if (cfg.targetRate > 0) pdValue(msg, n, 1, 1, lhaToPd(cfg.targetRate));
    if (needBar > 0) pdValue(msg, n, 1, 193, barToPd(needBar));
    if (cfg.minBar > 0) pdValue(msg, n, 1, 195, barToPd(cfg.minBar));
    if (cfg.maxBar > 0) pdValue(msg, n, 1, 196, barToPd(cfg.maxBar));
    pdValue(msg, n, 1, 57344, sprayAlarms);
    msg[4] = n - 5;
    sendPgn(msg, n + 1, broadcastIp());
}

// ==== shared "no-relay": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// PGN 221: { 0x80, 0x81, 0x7B, 221, n + 2, seconds to show, colour (0 = warning), text of n bytes (60 at most), CRC }
// The program's screen shows one message at a time, each in place of the one before. When the last one went, for how
// long it shows and how many went so far: a warning that must be seen knows by them that another message took the
// screen from it (peersTick()).
static uint32_t screenMs = 0, screenForMs = 0, screenSeq = 0;
static void sendHardwareMessage(const char* text, uint8_t seconds, bool warning)
{
    uint8_t msg[8 + 60] = { 0x80, 0x81, 0x7B, HARDWARE_MESSAGE_PGN };
    size_t n = strlen(text);
    if (n > 60) n = 60;
    msg[4] = (uint8_t)(n + 2);
    msg[5] = seconds;
    msg[6] = warning ? 0 : 1;
    memcpy(msg + 7, text, n);
    sendPgn(msg, 8 + n, broadcastIp());
    screenMs = millis();
    screenForMs = seconds * 1000UL;
    screenSeq++;
}

// Sections as a short list, section 1 = bit 0: "7-8", "2, 9-12". A list that does not fit in size ends in "..." after
// a whole item ("1-3, 7, ..."): it was cut wherever the room ended, in the middle of a number too.
static void sectionList(uint64_t mask, char* out, size_t size)
{
    size_t n = 0;
    out[0] = '\0';
    for (uint8_t i = 0; i < 64; i++)
    {
        if (!((mask >> i) & 1)) continue;
        uint8_t j = i;
        while (j < 63 && ((mask >> (j + 1)) & 1)) j++;
        char v[12];
        if (j == i) snprintf(v, sizeof(v), "%s%u", n ? ", " : "", (unsigned)(i + 1));
        else        snprintf(v, sizeof(v), "%s%u-%u", n ? ", " : "", (unsigned)(i + 1), (unsigned)(j + 1));
        const bool   last = j >= 63 || !(mask >> (j + 1));
        const size_t len = strlen(v);
        if (n + len + (last ? 0 : 5) >= size)               // no room for it and, when more follow, for ", ..."
        {
            strlcat(out, n ? ", ..." : "...", size);
            return;
        }
        memcpy(out + n, v, len + 1);
        n += len;
        i = j;
    }
}

// At 1 Hz: the sections this module should drive that no relay follows (noRelaySections(), each module's own
// rule) go in noRelay for the page. The log says it when they change; the program's screen (PGN 221) when they
// change, when the program comes back, and every NO_RELAY_REPEAT_S while the program asks for one of them.
void noRelayTick()
{
    static uint64_t told = 0;
    static uint32_t toldMs = 0;
    static bool wasLink = false;
    const uint32_t now = millis();
    const uint64_t miss = noRelaySections();
    const bool changed = miss != told, back = linkOk && !wasLink, one = __builtin_popcountll(miss) == 1;
    wasLink = linkOk;
    told = miss;
    noRelay = miss;
    const char* what = one ? "section" : "sections";
    const char* has = one ? "has" : "have";
    char list[48], text[61];
    if (changed)
    {
        sectionList(miss, list, 33);                        // an event line is 95 characters with its time
        if (miss) logEvent("%s %s: no relay follows %s (%s)", what, list, one ? "it" : "them", noRelayWhere());
        else logEvent("every section has a relay again");
    }
    if (!linkOk) return;
    if (miss && (changed || back || ((sectionsReq & miss) && now - toldMs >= NO_RELAY_REPEAT_S * 1000UL)))
    {
        // The screen takes 60 characters: all of it when it fits, else without the place to put it right, else with
        // a shorter list too, so the text always says "no relay" and never ends in the middle of a number.
        sectionList(miss, list, sizeof(list));
        int len = snprintf(text, sizeof(text), "%s: %s %s %s no relay (%s)", SCREEN_NAME, what, list, has, noRelayWhere());
        if (len > 60) len = snprintf(text, sizeof(text), "%s: %s %s %s no relay", SCREEN_NAME, what, list, has);
        if (len > 60)
        {
            // the room the list has: 60 less the name, ": ", the two words, three spaces and "no relay"
            const size_t room = 60 - (strlen(SCREEN_NAME) + strlen(what) + strlen(has) + 13);
            sectionList(miss, list, room + 1);
            snprintf(text, sizeof(text), "%s: %s %s %s no relay", SCREEN_NAME, what, list, has);
        }
        sendHardwareMessage(text, 10, true);
        toldMs = now;
    }
    else if (!miss && changed)
    {
        snprintf(text, sizeof(text), "%s: every section has a relay again", SCREEN_NAME);
        sendHardwareMessage(text, 3, false);
    }
}
// ==== end shared "no-relay"

// ==== shared "invert-warning": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// At 1 Hz: the outputs inverted ("relay active high" ticked in the program, PGN 238) on a board whose relays close
// one way only (POLARITY_FIXED): every relay closes with nothing asked. Said on the program's screen when it comes on,
// when the program comes back, and every INVERT_REPEAT_S while it lasts (the log already says INVERTED).
void invertTick()
{
#if POLARITY_FIXED
    static bool     told = false, wasLink = false;
    static uint32_t toldMs = 0;
    const uint32_t now = millis();
    const bool back = linkOk && !wasLink;
    wasLink = linkOk;
    if (!cfg.invertOutputs)
    {
        if (told && linkOk) sendHardwareMessage(SCREEN_NAME ": outputs normal again", 3, false);
        told = false;
        return;
    }
    if (!linkOk || (told && !back && now - toldMs < INVERT_REPEAT_S * 1000UL)) return;
    sendHardwareMessage(SCREEN_NAME ": outputs inverted, untick 'relay active high'", INVERT_REPEAT_S + 2, true);
    told = true;
    toldMs = now;
#endif
}
// ==== end shared "invert-warning"

// The alarm text, 60 characters at most (PGN 221). With the flow's numbers (the flow against the flow expected) when
// they fit: two alarms at once with their numbers can be longer, and then the flow goes without, as it always did.
static void alarmText(char* text, size_t size, bool numbers)
{
    char v[48];
    strlcpy(text, "Sprayer:", size);
    if (pressureUnplugged)                 { snprintf(v, sizeof(v), " pressure sensor unplugged? (%.1f V),", sensorVolts); strlcat(text, v, size); }
    else if (sprayAlarms & ALARM_PRESSURE_LOW) { snprintf(v, sizeof(v), " low pressure %.1f bar,", pressureBar); strlcat(text, v, size); }
    if (sprayAlarms & ALARM_PRESSURE_HIGH) { snprintf(v, sizeof(v), " high pressure %.1f bar,", pressureBar); strlcat(text, v, size); }
    if (sprayAlarms & ALARM_FLOW_LOW)      strlcat(text, " flow too low", size);
    if (sprayAlarms & ALARM_FLOW_HIGH)     strlcat(text, " flow too high", size);
    if (numbers && (sprayAlarms & (ALARM_FLOW_LOW | ALARM_FLOW_HIGH))) { snprintf(v, sizeof(v), " %.1f/%.1f L/min", flowLpm, expectedLpm); strlcat(text, v, size); }
    if (sprayAlarms & (ALARM_FLOW_LOW | ALARM_FLOW_HIGH)) strlcat(text, ",", size);
    if (sprayAlarms & ALARM_FLOW_CLOSED)   strlcat(text, " flow with the sections off", size);
    if (numbers && (sprayAlarms & ALARM_FLOW_CLOSED)) { snprintf(v, sizeof(v), " %.1f L/min", flowLpm); strlcat(text, v, size); }
    const size_t n = strlen(text);
    if (n && text[n - 1] == ',') text[n - 1] = '\0';
}

// At 1 Hz, after the alarms of rateTick(): the alarms as a PGN 221 message when they change (one normal-colour
// note when the last one goes off), and again every ALARM_REPEAT_S while one is on, so the program's screen keeps it.
// How high the pressure went (pressureReached, set when a high pressure alarm is over) is told once, when the program
// can hear it: with "alarms over" when that was the last alarm, in a message of its own when another alarm is still
// on, or when the program was away as the alarm ended (the tractor network down, the tablet asleep) and is back. Until
// it is told it is kept. The program's log keeps the line.
void sendAlarmMessage()
{
    static uint8_t  lastSent = 0;                           // the alarms the last message told
    static uint32_t lastMs = 0;
    const uint32_t now = millis();
    const uint8_t state = sprayAlarms | (pressureUnplugged ? 0x80 : 0);  // 0x80: no ALARM_* bit, the sensor not there
    const bool reached = pressureReached > 0 && !(sprayAlarms & ALARM_PRESSURE_HIGH) && linkOk && staUp();   // (sent nowhere without the network: kept)
    if (state == lastSent && !reached && (!state || now - lastMs < ALARM_REPEAT_S * 1000UL)) return;
    if (reached && (state || state == lastSent))
    {
        // another alarm is still on, or "alarms over" was said while the program was away: on its own, and the
        // alarms still on are said at their next turn
        char text[61];
        snprintf(text, sizeof(text), "Sprayer: high pressure over, it reached %.1f bar", pressureReached);
        pressureReached = 0;
        sendHardwareMessage(text, 3, false);
        return;
    }
    if (!state)
    {
        char text[61] = "Sprayer: alarms over";
        if (reached) snprintf(text, sizeof(text), "Sprayer: alarms over (pressure reached %.1f bar)", pressureReached);
        if (reached) pressureReached = 0;
        sendHardwareMessage(text, 3, false);
    }
    else
    {
        char text[100];
        alarmText(text, sizeof(text), true);
        if (strlen(text) > 60) alarmText(text, sizeof(text), false);
        text[60] = '\0';
        sendHardwareMessage(text, ALARM_REPEAT_S + 2, true);
    }
    lastSent = state;
    lastMs = now;
}

// At 1 Hz, until the program talks to the module after a start: a start nobody asked for is said on the program's
// screen (PGN 221) as a warning for START_WARNING_S, so the screen and the program's log show it. While the module starts
// again every valve is closed for a few seconds and the flow meter counts nothing: a strip the program paints as sprayed.
// That is a start for a reason of its own (the supply voltage dropped, a crash, the watchdog: startRead()), or a power on
// while the program is already asking for sections at the first message (the power was cut in the middle of the work: a
// loose wire, a fuse). A power on with every section off (the start of the day) and a restart asked for say nothing.
void startNoteTick()
{
    static bool done = false;
    if (done || !linkOk) return;
    done = true;
    if (!startUnexpected && !strcmp(startWhy, "power on") && sectionsReq != 0)
    {
        startWhy = "power on while spraying (power cut?)";
        startUnexpected = true;
        logEvent("the program was already spraying: the power was cut?");
    }
    if (!startUnexpected) return;
    char text[61];
    snprintf(text, sizeof(text), "Sprayer module restarted: %s", startWhy);
    sendHardwareMessage(text, START_WARNING_S, true);
}

// ==== shared "log-share": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// The events for the program's day log: every line of logEvent() goes to renatorgr/AgOpenWeb as one UDP datagram to
// LOG_SHARE_PORT of the computer its hello comes from, so a whole day is kept there and not the last 12 lines here:
//   AOWLOG <tab> 1 <tab> the module's name <tab> line number <tab> millis() now <tab> millis() of the line <tab> text
// Text only: the program writes it down and does nothing with it. One line every LOG_SHARE_EVERY_MS, and only with a
// hello in the last LOG_SHARE_GONE_MS; when it comes (back), the lines still kept here go again from the oldest, the
// start included: the program knows by the number and the time since the start which ones it has. A datagram lost is a
// number missing there. Not while the program is on the XIAO's WiFi (viaGateway): the bridge passes PGNs only.
#define LOG_SHARE_PORT      9991
#define LOG_SHARE_EVERY_MS  25
#define LOG_SHARE_GONE_MS   5000
static IPAddress logShareTo;        // where the last hello came from

void logShareTick()
{
    static uint32_t next = 1, sentMs = 0;
    static bool heard = false;
    const uint32_t now = millis();
    const bool here = haveHello && now - lastHelloMs < LOG_SHARE_GONE_MS && netUp() && !viaGateway;
    if (here && !heard) next = 1;
    heard = here;
    if (!here || now - sentMs < LOG_SHARE_EVERY_MS) return;
    if (next + EVENT_LINES <= eventCount) next = eventCount - EVENT_LINES + 1;      // written over since
    if (next > eventCount) return;
    sentMs = now;
    const uint8_t i = (next - 1) % EVENT_LINES;
    const char* text = strchr(eventLog[i], ' ');                                    // without its "12:34 "
    char msg[64 + sizeof(eventLog[0])];
    const int n = snprintf(msg, sizeof(msg), "AOWLOG\t1\t%s\t%lu\t%lu\t%lu\t%s", SCREEN_NAME, (unsigned long)next,
                           (unsigned long)now, (unsigned long)eventMs[i], text ? text + 1 : eventLog[i]);
    next++;
    udp.beginPacket(logShareTo, LOG_SHARE_PORT);
    udp.write((const uint8_t*)msg, (size_t)min(n, (int)sizeof(msg) - 1));
    udp.endPacket();
}
// ==== end shared "log-share"

// ==== shared "pgn-common-cases": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
static uint32_t pgnFromMs = 0;      // the earliest the message being handled can have come (udpPoll)
static void handlePgn(uint8_t pgn, const uint8_t* d, uint8_t dataLength, IPAddress from)
{
    switch (pgn)
    {
    case 239:                                               // machine data, at 10 Hz
        if (dataLength < 8) return;
        uTurn    = d[5];
        gpsKmh   = d[6] / 10.0f;                            // km/h x 10 in one byte
        hydLift  = d[7];                                    // 1 lower, 2 raise
        tramline = d[8];                                    // bit 0 right, bit 1 left
        geoStop  = d[9];
        sections239 = d[11] | (uint16_t)d[12] << 8;         // sections 1-8, 9-16
        last239Ms = lastOtherMs = pgnFromMs;
        have239 = true;
        count239++;
        applyOutputs();                                     // no need to wait for the next 50 ms
        break;

    case 229:                                               // sections 1-64, with every 239 on a tool of 17+ sections
    {
        if (dataLength < 8) return;
        uint64_t s = 0;
        for (uint8_t b = 0; b < 8; b++) s |= (uint64_t)d[5 + b] << (8 * b);
        sections229 = s;
        sections239 = (uint16_t)s;                          // the same sections 1-16 as in the 239
        last229Ms = last239Ms = pgnFromMs;
        have229 = have239 = true;
        count229++;
        applyOutputs();
        break;
    }

    case 200:                                               // hello from the program: answer as a machine module
    {
        lastHelloMs = millis();
        haveHello = true;
        logShareTo = from;
        countHello++;
        uint8_t reply[] = { 0x80, 0x81, 0x7B, 123, 5, lowByte(sectionsOn), highByte(sectionsOn), 0, 0, 0, 0 };
        sendPgn(reply, sizeof(reply), broadcastIp());
        break;
    }

    case 238:                                               // machine config, at start-up and on profile load
        if (dataLength < 8) return;
        cfg.raiseTime     = d[5];
        cfg.lowerTime     = d[6];
        cfg.hydEnable     = d[7];
        cfg.invertOutputs = bitRead(d[8], 0);
        cfg.user1 = d[9];
        cfg.user2 = d[10];
        cfg.user3 = d[11];
        cfg.user4 = d[12];
        settingsSave();
        logEvent("machine config from the program: lift %s, raise %u s, lower %u s, outputs %s",
                 cfg.hydEnable ? "on" : "off", cfg.raiseTime, cfg.lowerTime, cfg.invertOutputs ? "INVERTED (relay active high ticked)" : "normal");
        break;
// ==== end shared "pgn-common-cases"

    case 236:                                               // output functions, 24 entries
        if (dataLength < 24) return;
        for (uint8_t i = 0; i < 24; i++) cfg.pin[i] = d[5 + i] <= PIN_GEO_STOP ? d[5 + i] : 0;
        settingsSave();
        logEvent("output functions from the program: relays %u %u %u %u %u %u %u %u",
                 cfg.pin[0], cfg.pin[1], cfg.pin[2], cfg.pin[3], cfg.pin[4], cfg.pin[5], cfg.pin[6], cfg.pin[7]);
        break;

    case 235:                                               // section dimensions: the widths for the L/ha
    {
        if (dataLength < 33) return;
        uint16_t cm[MAX_TOOL_SECTIONS];
        bool same = d[37] == cfg.toolSections;
        for (uint8_t i = 0; i < MAX_TOOL_SECTIONS; i++)
        {
            cm[i] = d[5 + 2 * i] | (uint16_t)d[6 + 2 * i] << 8;
            if (cm[i] != cfg.sectionCm[i]) same = false;
        }
        count235++;
        if (same) break;                                    // nothing new: the flash is left alone
        // Another number of sections is another tool: the highest section asked for (secTop) starts again, or the
        // sections of the tool before stayed "no relay" until the module restarted.
        if (d[37] != cfg.toolSections) secTop = 0;
        memcpy(cfg.sectionCm, cm, sizeof(cm));
        cfg.toolSections = d[37];
        rcFlowChanged();
        settingsSave();
        logEvent("sections from the program: %u, %u %u %u %u %u %u %u %u cm", cfg.toolSections,
                 cm[0], cm[1], cm[2], cm[3], cm[4], cm[5], cm[6], cm[7]);
        break;
    }

    // ==== shared "pgn-subnet-receive": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
    case 201:                                               // subnet: save and restart with the new IP
        if (dataLength == 5 && d[5] == 201 && d[6] == 201)
        {
            const uint8_t sub[3] = { d[7], d[8], d[9] };
            if (!subnetUsable(sub))                         // the module would start at an address nothing reaches
            {
                logEvent("subnet from the program not taken: %u.%u.%u is no network to be on", d[7], d[8], d[9]);
                break;
            }
            if (restartAtMs)                                // a restart is on its way with what was just saved
            {
                if (memcmp(sub, cfg.subnet, 3)) logEvent("subnet from the program not taken (%u.%u.%u): the module is restarting", d[7], d[8], d[9]);
                break;
            }
            const Settings was = cfg;
            memcpy(cfg.subnet, sub, 3);
            if (!settingsSave())                            // a restart would bring the old network back: it stays, and says so
            {
                cfg = was;
                settingsSave();
                logEvent("subnet from the program not taken: %u.%u.%u was NOT saved", d[7], d[8], d[9]);
                break;
            }
            logEvent("subnet from the program: %u.%u.%u, restarting", d[7], d[8], d[9]);
            restartAtMs = millis() + 300;
        }
        break;

    case 202:                                               // scan: tell the program who and where we are
        if (dataLength == 3 && d[5] == 202 && d[6] == 202)
        {
            uint8_t reply[] = { 0x80, 0x81, 0x7B, 203, 7,
                                cfg.subnet[0], cfg.subnet[1], cfg.subnet[2], cfg.ipLast,
                                from[0], from[1], from[2], 0 };
            sendPgn(reply, sizeof(reply), IPAddress(255, 255, 255, 255));
        }
        break;

    default:
        countOther++;
        break;
    }
}

// The rest of a datagram longer than the buffer it was read into. While a byte of one is left the Arduino core gives no
// other: one long message on the port (not the program's) and the module heard nothing more until it was started again.
void udpDropRest(WiFiUDP& u) { while (u.available() > 0) u.read(); }

void udpPoll()
{
    if (viaGateway && millis() - viaGatewayMs >= GATEWAY_HOLD_MS)
    {
        viaGateway = false;
        logEvent("program packets no longer from %s: answering everyone again", gatewayIp().toString().c_str());
    }
    // The loop held (a page sent to a slow browser): the chip keeps the first messages of that time and drops the later
    // ones, so what waits here can be as old as the hold was long. A message counts from the last look, never from now:
    // taken as new, those of a program gone meanwhile closed relays for up to 2 s.
    static uint32_t lastPollMs = millis();
    pgnFromMs = lastPollMs;
    lastPollMs = millis();
    for (int guard = 0; guard < 10 && udp.parsePacket() > 0; guard++)
    {
        const int len = udp.read(rx, sizeof(rx));
        udpDropRest(udp);
        if (len < 6 || rx[0] != 0x80 || rx[1] != 0x81) continue;    // not an AgOpenGPS message
        if (rx[2] != 0x7F) continue;                                 // only the program talks to a machine module
        const uint8_t pgn = rx[3], dataLength = rx[4];
        if (len < dataLength + 6) continue;                          // cut short
        if (pgnChecksum(rx, dataLength + 6) != rx[dataLength + 5]) { countCrcErr++; continue; }
        const IPAddress from = udp.remoteIP();
        if (staUp() && from == gatewayIp())                          // the XIAO's copy (the "xiao-network" notes in the main file)
        {
            viaGatewayMs = millis();
            if (!viaGateway)
            {
                viaGateway = true;
                logEvent("the program's packets come from %s (XIAO WiFi bridge): answering it only", from.toString().c_str());
            }
        }
        else if (viaGateway) { countBeside++; continue; }            // the same packet again, late: the copy was here first
        handlePgn(pgn, rx, dataLength, from);
    }
}
    // ==== end shared "pgn-subnet-receive"
