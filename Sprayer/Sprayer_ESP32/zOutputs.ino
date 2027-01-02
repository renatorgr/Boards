/* zOutputs.ino - the relays: sections, hydraulic lift, tramline, geo stop.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   Hydraulic lift timing after the official AgOpenGPS Machine_UDP_v5 module by Brian Tee
   (AgOpenGPS-Official/Boards, GPL v3).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Each relay has a function from the program (PGN 236, kept in cfg.pin): a section, the hydraulic
// lift, a tramline side or the geo stop. Everything is off while the program is silent.
//
// RELAY_ON_HIGH (Sprayer_ESP32.ino) says how the relays of the chosen board close: on a HIGH pin
// (ESP32_Relay_X8) or on a LOW pin (the usual relay modules). cfg.invertOutputs (PGN 238, byte 8
// bit 0; the official module calls it isRelayActiveHigh) turns that round: 0 = as built, 1 = inverted.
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
// tramline right, tramline left, geo stop; FN_RATE_UP and FN_RATE_DOWN for the two relays of the regulating valve
// (set on the page), whatever the program's pin config says for them
uint8_t relayFn(uint8_t i)
{
    if (i >= 24) return 0;
    if (rcRelay(i)) return i + 1 == cfg.rcUp ? FN_RATE_UP : FN_RATE_DOWN;
    const uint8_t p = cfg.pin[i];
    if (p >= PIN_HYD_LOWER && p <= PIN_GEO_STOP) return FN_OTHER + (p - PIN_HYD_LOWER + 1);
    return p <= 16 ? p : 0;
}

// The regulating valve's two relays are left alone: only zRateControl.ino drives them.
// quiet: called from the chip's timer task (the cut-off below), where nothing may be written to the events
// Returns false when a relay did not take it (never here: they are pins of the chip).
static bool relaysWrite(uint32_t bits, bool /*quiet*/)
{
    for (uint8_t i = 0; i < NUM_RELAYS; i++)
        if (!rcRelay(i)) digitalWrite(RELAY_PIN[i], relayLevel((bits >> i) & 1));
    return true;
}

void outputsInit()
{
    for (uint8_t i = 0; i < NUM_RELAYS; i++)
    {
        // (the regulating valve's relays by their own level: with the outputs inverted both were on till rcInit, seconds later)
        digitalWrite(RELAY_PIN[i], rcRelay(i) ? rcLevel(i + 1, false) : relayLevel(false));
        pinMode(RELAY_PIN[i], OUTPUT);
    }
#if NUM_VALVE_PINS > 0
    // the regulating valve's motor driver, if there is one on these pins: both inputs LOW (still) from the start
    for (uint8_t i = 0; i < NUM_VALVE_PINS; i++)
    {
        digitalWrite(VALVE_PIN[i], LOW);
        pinMode(VALVE_PIN[i], OUTPUT);
    }
#endif
}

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
    // The time of each relay change, for "what it was doing" (lastRun): here, where the relays are written. A PGN
    // applies them at once (handlePgn), and noted only at the loop's next 50 ms look the record said "none" for a
    // change made a moment before a reset.
    if (relayBits != lastRun.relays)
    {
        lastRun.relays = relayBits;
        lastRun.relayMs = millis();
    }
}

// The chip's timer task, every CUT_OFF_EVERY_MS, whatever the loop is doing. When it switched the relays off: the
// rate's area and litres of this moment end here (zRate.ino), and so does "what it was doing" (lastRun).
static void cutOffRun(void*)
{
    hydEndNow();
    if (!cutOffNow()) return;
    rateCutOff(cutOffAtMs);
    lastRun.relays = 0;
    lastRun.relayMs = cutOffAtMs;
}
