/* zOutputs.ino - the relays: sections, hydraulic lift, tramline, geo stop.
   Part of the seed drill section controller (folder Seeder of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr. Made from Sprayer_ESP32 v0.8.
   Hydraulic lift timing after the official AgOpenGPS Machine_UDP_v5 module by Brian Tee
   (AgOpenGPS-Official/Boards, GPL v3).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Each relay has a function (relayFn): a section, the hydraulic lift, a tramline side or the geo stop.
//   - cfg.firstSection 1-64: relay 1 is that section and the next relays the next sections, in a row
//     (the 19-section seed drill has more sections than the program's pin config knows).
//   - cfg.firstSection 0: what the program gives each relay (PGN 236, kept in cfg.pin): sections 1-16 and
//     the other functions, for the first 24 relays.
//   - cfg.numSections 1-64: the seed drill has that many sections, so a relay that would follow a section past
//     them does nothing (0: no limit). The page draws that many sections before the program has asked for any.
// Everything is off while the program is silent.
//
// RELAY_ON_HIGH (Seeder_ESP32.ino) says how the board's relays close: on a HIGH 74HC595 output on the
// Relay24_ESP32, on a LOW PCF8574 pin on the KC868-A32.
// cfg.invertOutputs (PGN 238, byte 8 bit 0; the official module calls it isRelayActiveHigh) turns that
// round: 0 = as built, 1 = inverted.
// ==== shared "relay-level": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// The program sends this setting at start-up and when the machine profile is loaded, so the
// "relay active high" box in its machine settings normally stays unticked.

// The pin level for a function that is on or off, after the board's polarity and the program's setting
static int relayLevel(bool on)
{
    const bool drive = on != (cfg.invertOutputs != 0);
    return (drive == (RELAY_ON_HIGH != 0)) ? HIGH : LOW;
}
// ==== end shared "relay-level"

// The lift's pulses in 200 ms ticks: up to 255 s x 5 = 1275, so 16 bits (8 bits wrapped a time over 51 s round to a short one)
static uint32_t hydEndMs = 0;               // when the lift pulse under way ends
static uint8_t  hydWay = 0;                 // 1 lowering, 2 raising, 0 none under way
static uint8_t  lastTrigger = 0;

// What relay i (0 = relay 1) does: 0 nothing, 1-64 that section, FN_OTHER + 1-5 lift lower, lift raise,
// tramline right, tramline left, geo stop
uint8_t relayFn(uint8_t i)
{
    const uint8_t top = cfg.numSections ? cfg.numSections : MAX_SECTIONS;   // the last section the drill has
    if (cfg.firstSection)
    {
        const uint16_t s = cfg.firstSection + i;
        return s <= top ? s : 0;
    }
    if (i >= 24) return 0;
    const uint8_t p = cfg.pin[i];
    if (p >= PIN_HYD_LOWER && p <= PIN_GEO_STOP) return FN_OTHER + (p - PIN_HYD_LOWER + 1);
    return p <= 16 && p <= top ? p : 0;
}

// The sections this module should drive that no relay follows (noRelayTick says so):
//   - with the program's pin config (first section 0) the module drives the whole drill: the drill's sections
//     (Settings) and any the program has asked for since the start (secTop), less those a relay follows. A hole in
//     the pin config, or sections past 16 (the pin config only knows 1-16).
//   - with the relays in a row (first section 1-64) a second module may drive the other sections: only those the
//     program asks for past the drill's last section (Settings), or all of them when relay 1 is past it.
//   - while other seed drill modules are heard (zPgnPeers.ino), the drill's sections and those asked for are shared out
//     among all of them: the ones no relay follows on any of them (a second module left at "relay 1 follows section 1").
//     A module that goes silent is not counted: the rules above again, so nothing new is said when one is switched off.
uint64_t noRelaySections()
{
    const uint8_t n = cfg.numSections;
    const uint64_t drill = n >= 64 ? ~(uint64_t)0 : ((uint64_t)1 << n) - 1;
    const uint64_t asked = secTop >= 64 ? ~(uint64_t)0 : ((uint64_t)1 << secTop) - 1;
    bool others = false;
    const uint64_t theirs = peerSections(&others);
    if (cfg.firstSection == 0) return (drill | asked) & ~relaySections() & ~theirs;
    if (others) return (drill | asked) & ~relaySections() & ~theirs;
    if (!n) return 0;
    if (cfg.firstSection > n) return drill;
    return asked & ~drill;
}

// Where to put it right, after the warning
const char* noRelayWhere() { return cfg.firstSection ? "module Settings" : "AgOpenWeb Pin config"; }

#if BOARD == BOARD_RELAY24
// The Relay24_ESP32's relays: 24 bits shifted into the chain of three 74HC595 chips, relay 24 first (it ends
// up at the far end, U3 output QH) and relay 1 last (U1 output QA), then one latch pulse moves them all to the
// outputs at once. Written every time: a bit upset by noise on the wires is put right within 50 ms.
// quiet: called from the chip's timer task (the cut-off below), where nothing may be written to the events
// Returns false when a relay did not take it (never here: these chips do not answer).
static bool relaysWrite(uint32_t bits, bool /*quiet*/)
{
    for (int8_t i = NUM_RELAYS - 1; i >= 0; i--)
    {
        digitalWrite(SR_DATA, relayLevel((bits >> i) & 1));
        digitalWrite(SR_CLOCK, HIGH);
        digitalWrite(SR_CLOCK, LOW);
    }
    digitalWrite(SR_LATCH, HIGH);
    digitalWrite(SR_LATCH, LOW);
    return true;
}

void outputsInit()
{
    pinMode(SR_DATA, OUTPUT);
    pinMode(SR_CLOCK, OUTPUT);
    pinMode(SR_LATCH, OUTPUT);
    digitalWrite(SR_CLOCK, LOW);
    digitalWrite(SR_LATCH, LOW);
    relaysWrite(0, false);                                  // every relay off in the chips first,
    pinMode(SR_ENABLE, OUTPUT);
    digitalWrite(SR_ENABLE, LOW);                           // then their outputs on (the board's pull-up held them off)
}

#elif BOARD == BOARD_KC868_A32
// The KC868-A32's relays: eight on each PCF8574 chip, one byte per chip (bit 0 = its first relay). A chip
// is only written when its byte changes, and at 1 Hz anyway (a chip that missed a write catches up).
// quiet: called from the chip's timer task (the cut-off below), where nothing may be written to the events: a chip
// whose answer changed there is said by the loop's next write (chipOk is left as the loop last found it).
// Returns false when a chip did not answer: its relays are as they were.
static int16_t chipSent[4] = { -1, -1, -1, -1 };
static bool    chipOk[4] = { true, true, true, true };
static uint32_t chipRefreshMs = 0;

static bool relaysWrite(uint32_t bits, bool quiet)
{
    bool all = true;
    const bool refresh = millis() - chipRefreshMs >= 1000;
    if (refresh) chipRefreshMs = millis();
    for (uint8_t c = 0; c < 4; c++)
    {
        uint8_t b = 0;
        for (uint8_t k = 0; k < 8; k++) if (relayLevel((bits >> (c * 8 + k)) & 1) == HIGH) b |= 1 << k;
        if (b == chipSent[c] && !refresh) continue;
        Wire.beginTransmission(RELAY_CHIP[c]);
        Wire.write(b);
        const bool ok = Wire.endTransmission() == 0;
        chipSent[c] = ok ? b : -1;
        all &= ok;
        if (quiet) continue;
        if (ok != chipOk[c]) logEvent(ok ? "relays %u-%u answer again" : "relays %u-%u: no answer from their chip (I2C 0x%02X)",
                                      c * 8 + 1, c * 8 + 8, RELAY_CHIP[c]);
        chipOk[c] = ok;
    }
    return all;
}

void outputsInit()
{
    Wire.begin(RELAY_SDA, RELAY_SCL, 100000);
    chipRefreshMs = millis();
    for (uint8_t c = 0; c < 4; c++)                         // quietly: the serial port is not open yet
    {
        Wire.beginTransmission(RELAY_CHIP[c]);
        Wire.write(relayLevel(false) == HIGH ? 0xFF : 0x00);
        Wire.endTransmission();                             // not kept in chipOk: a chip that does not answer from the
    }                                                       // start is then said by the first relaysWrite()
}
#endif

// ==== shared "outputs": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// The relays are written by the loop and, when the loop is late, by the cut-off's timer (cutOffNow): one at a time.
// The loop waits for the lock, which the timer holds for one write; the timer never waits.
#define CUT_OFF_EVERY_MS    50      // the timer looks this often
#define CUT_OFF_LATE_MS     100     // and acts when the loop is this late with its own cut-off
static SemaphoreHandle_t  relayLock = nullptr;
static esp_timer_handle_t cutOffTimer = nullptr;    // nullptr: the chip gave none, the loop alone switches them off
static volatile bool      cutOffFired = false;      // the timer switched the relays off: applyOutputs() says so
static volatile uint32_t  cutOffAtMs = 0, cutOffSilentMs = 0;   // when, and how old the program's last message was
static volatile bool      cutOffAgain = false;      // relays that did not take it: the timer tries them again
static void cutOffRun(void*);

static void relaysSet(uint32_t bits, uint64_t open)
{
    if (relayLock) xSemaphoreTake(relayLock, portMAX_DELAY);
    // the program silent for too long since bits were made (the loop held up just here): the timer has switched them off
    if (bits && millis() - last239Ms >= NO_DATA_TIMEOUT_MS) { bits = 0; open = 0; }
    for (uint8_t i = 0; i < NUM_RELAYS; i++)                // the timer ended the lift (hydEndNow) since bits were made
    {
        const uint8_t f = relayFn(i);
        if ((f == FN_OTHER + 1 && !isLower) || (f == FN_OTHER + 2 && !isRaise)) bits &= ~((uint32_t)1 << i);
    }
    cutOffAgain = !relaysWrite(bits, false);                // the loop held again before it could: the timer tries on
    relayBits = bits;
    sectionsOn = open;
    if (relayLock) xSemaphoreGive(relayLock);
}

// Everything off, whatever the polarity setting says (used before a restart or a program update)
void outputsAllOff() { relaysSet(0, 0); }

// The cut-off of NO_DATA_TIMEOUT_MS is the loop's (applyOutputs), and the loop also answers the web page: a browser
// that sends its request in pieces, or takes an answer slowly over a weak Wi-Fi, can hold it for seconds, and for
// that time the relays stayed as they were. So a timer of the chip looks as well, whatever the loop is doing: a relay
// still on with the program's last message CUT_OFF_LATE_MS past the cut-off means the loop did not get to it, and
// the timer switches every relay off. The program's messages wait for the loop too, so the timer cannot know what
// the program asks meanwhile: it closes, and the loop puts the relays back with the first message it handles.
// Returns true when it switched them off. From the chip's timer task: no events from here.
// sectionsOn has 64 bits: a page being made in the held loop at that very moment can read half of it as it was.
static bool cutOffNow()
{
    if ((!relayBits && !cutOffAgain) || !have239) return false;
    // the message's time before the time now: read the other way round, a message handled between the two reads
    // would be newer than "now", and the difference a huge number
    uint32_t last = last239Ms, now = millis();
    if (now - last < NO_DATA_TIMEOUT_MS + CUT_OFF_LATE_MS) return false;
    if (xSemaphoreTake(relayLock, 0) != pdTRUE) return false;   // the loop is writing them this moment: it is back
    last = last239Ms;                                           // looked at again with the lock held: a message that
    now = millis();                                             // came meanwhile has its relays written after this
    const bool silent = now - last >= NO_DATA_TIMEOUT_MS + CUT_OFF_LATE_MS;
    const bool late = silent && relayBits;
    if (silent && (late || cutOffAgain)) cutOffAgain = !relaysWrite(0, true);
    if (late)
    {
        relayBits = 0;
        sectionsOn = 0;
        cutOffAtMs = now;
        cutOffSilentMs = now - last;
        cutOffFired = true;
    }
    xSemaphoreGive(relayLock);
    return late;
}

// The lift's pulse ends at its time with the loop held too: hydTick looks every 200 ms, and when it is late this opens the
// lift's relays. Not taken (a relay chip that does not answer): again 50 ms later. From the chip's timer task, as cutOffNow.
static void hydEndNow()
{
    if (!(isLower || isRaise) || (int32_t)(millis() - hydEndMs) < 250 || xSemaphoreTake(relayLock, 0) != pdTRUE) return;
    uint32_t bits = relayBits;
    for (uint8_t i = 0; i < NUM_RELAYS; i++)
    {
        const uint8_t f = relayFn(i);
        if (f == FN_OTHER + 1 || f == FN_OTHER + 2) bits &= ~((uint32_t)1 << i);
    }
    if (bits == relayBits || relaysWrite(bits, true))
    {
        relayBits = bits;
        isLower = isRaise = false;
    }
    xSemaphoreGive(relayLock);
}

// At the end of setup(). Without the lock or the timer (no memory) the loop switches them off alone, as before.
void cutOffInit()
{
    relayLock = xSemaphoreCreateMutex();
    esp_timer_create_args_t args = {};
    args.callback = cutOffRun;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "relay cut-off";
    args.skip_unhandled_events = true;                      // late: one look, not all the missed ones in a row
    if (!relayLock || esp_timer_create(&args, &cutOffTimer) != ESP_OK) cutOffTimer = nullptr;
    else if (esp_timer_start_periodic(cutOffTimer, CUT_OFF_EVERY_MS * 1000ULL) != ESP_OK) cutOffTimer = nullptr;
    if (!cutOffTimer) logEvent("no timer for the relays' cut-off: only the loop switches them off when the program is silent");
}

// Every 200 ms: the hydraulic lift pulses, as the official module does them (raise/lower time in s)
void hydTick()
{
    const uint32_t now = millis();
    if (hydLift != lastTrigger && (hydLift == 1 || hydLift == 2))
    {
        lastTrigger = hydLift;
        hydWay = hydLift;
        hydEndMs = now + (hydLift == 1 ? cfg.lowerTime : cfg.raiseTime) * 1000UL;
    }
    // by the clock, not by the calls: counted in calls, a page that held the loop made the pulse longer by that time
    if ((int32_t)(now - hydEndMs) >= 0) hydWay = 0;

    // anything odd, or the program silent: no lift movement
    if ((hydLift != 1 && hydLift != 2) || !linkOk)
    {
        hydWay = 0;
        lastTrigger = 0;
    }
    isLower = cfg.hydEnable && hydWay == 1;
    isRaise = cfg.hydEnable && hydWay == 2;
}

// Every 50 ms and right after a PGN 239 or 229: the relays follow the program
void applyOutputs()
{
    if (cutOffFired)                                        // the loop is back: what the timer did meanwhile
    {
        cutOffFired = false;
        const uint32_t at = cutOffAtMs, silent = cutOffSilentMs;    // the time now is read after these: never before them
        logEvent("loop held: the timer switched the relays off %.1f s ago, %.1f s after the last message",
                 (millis() - at) / 1000.0f, silent / 1000.0f);
    }
    const uint32_t now = millis();
    // Silent for weeks (a module left powered): the messages' times are held at 24 days ago, or as millis() starts again
    // from 0, 49.7 days on, the last one would be "just now" once more and its sections close for 2 s.
    if (now - last239Ms > 0x7FFFFFFF) last239Ms = now - 0x7FFFFFFF;
    if (now - last229Ms > 0x7FFFFFFF) last229Ms = now - 0x7FFFFFFF;
    linkOk = have239 && (now - last239Ms) < NO_DATA_TIMEOUT_MS;
    // after a silence they wait for the next PGN 239: a PGN 229 (the sections alone) brought the old ones back
    if (!linkOk || now - lastOtherMs >= NO_DATA_TIMEOUT_MS) hydLift = tramline = geoStop = 0;

    // sections 17-64 come in PGN 229, which the program sends with every 239 when the tool has more than 16
    const bool fresh229 = have229 && (now - last229Ms) < NO_DATA_TIMEOUT_MS;
    sectionsReq = sections239 | (fresh229 ? sections229 & ~(uint64_t)0xFFFF : 0);
    if (sectionsReq)
    {
        const uint8_t top = 64 - __builtin_clzll(sectionsReq);
        if (top > secTop) secTop = top;
    }

    // With a restart on its way (an update installed, Restart on the page, a setting that needs one) nothing is
    // switched on any more: the program still asks, and in the half second before the restart the relays closed
    // again after an update had opened them all.
    const bool live = linkOk && !restartAtMs;
    const uint64_t req = (live && masterOn) ? sectionsReq : 0;
    const bool other[6] = { false,                          // other[f - FN_OTHER]
                            live && isLower, live && isRaise,
                            live && (tramline & 1), live && (tramline & 2),
                            live && geoStop != 0 };
    uint32_t bits = 0;
    uint64_t open = 0;
    for (uint8_t i = 0; i < NUM_RELAYS; i++)
    {
        const uint8_t f = relayFn(i);
        bool on = false;
        if (f >= 1 && f <= MAX_SECTIONS) on = (req >> (f - 1)) & 1;
        else if (f > FN_OTHER && f <= FN_OTHER + 5) on = other[f - FN_OTHER];
        if (!on) continue;
        bits |= (uint32_t)1 << i;
        if (f <= MAX_SECTIONS) open |= (uint64_t)1 << (f - 1);
    }
    relaysSet(bits, open);
// ==== end shared "outputs"
}

// The chip's timer task, every CUT_OFF_EVERY_MS, whatever the loop is doing
static void cutOffRun(void*) { hydEndNow(); cutOffNow(); }
