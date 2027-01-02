/* zRateControl.ino - rate control: the module moves a motorised regulating valve so the L/ha follows the target.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Off until it is set up on the page (Settings, Rate control): no valve (cfg.rcUp and cfg.rcDown 0), cfg.rcOn 0.
//
// The valve is a motorised regulating valve with two wires: 12 V one way round turns it one way, the other way round
// turns it back, and with no voltage it stays where it is. Two outputs of the module turn the voltage round (README,
// Rate control). cfg.rcUp and cfg.rcDown say which: 1 to NUM_RELAYS is a relay of the board, the numbers after them
// are the board's valve pins (VALVE_PIN, for a boom that uses every relay).
//   - two valve pins, to the two inputs of a motor driver (an H-bridge module): HIGH on "raise" turns the motor one
//     way, HIGH on "lower" the other, both LOW and it stands still
//   - or two spare relays:
//       relay "raise": COM -> motor wire A, NO -> +12 V, NC -> GND
//       relay "lower": COM -> motor wire B, NO -> +12 V, NC -> GND
//     Both off (or both on): both wires at the same level and the motor stands still. No state shorts the supply.
// Relays that are the valve's are the valve's alone: relayFn() gives them FN_RATE_UP and FN_RATE_DOWN, so no section
// and no other function drives them, and relaysWrite() leaves them to this file. They do not follow the program's
// "relay active high": off is the relay at rest.
//
// At 1 Hz, after the rate is worked out (rcTick):
//   needed L/min = target x km/h x open width / 600
//   have         = the flow meter's L/min, or (cfg.rcBy) the open nozzles' flow at the pressure read, from the chart
//   error        = have / needed - 1
// Inside the band (cfg.rcBand %): nothing. Outside: one pulse towards the target, longer for a bigger error:
// error x the valve's travel time x cfg.rcGain / 10, from RC_MIN_PULSE_MS to RC_MAX_PULSE_MS. After a pulse shorter
// than a second the next second is left out: its flow was measured while the valve moved.
//
// The valve stands still, and a pulse under way is cut (rcGuard, every 50 ms), while: the control is off, the program
// is silent, the master switch is off, every section is closed, a restart or a program update is on its way, the
// sections changed (less than RC_SETTLE_S ago, or since the pulse began), below 1 km/h, with no target or no widths,
// with the sensor it follows missing, and with no pressure or no flow at all (the pump off: it must not wind the
// valve up). A press of + or - on the page is for setting the valve up, standing, with or without the program: of
// those only a restart or an update stops it, and the pressure limits below.
//
// Limits:
//   - never a pulse up within RC_NEAR_LIMIT of the maximum pressure, never down that near the minimum (Settings,
//     Spraying); a pulse under way is cut the moment the pressure gets there (rcPressureNow, at each of the 200
//     pressure reads a second, not by the smoothed one, and from the chip's timer task, so also while the loop is
//     held); above the maximum it lowers, whatever the rate says
//   - a pulse ends by a timer of the chip (esp_timer), not by the loop: a loop that comes late (a page being sent)
//     cannot leave the motor running. The loop looks too (rcGuard): a pulse RC_LATE_MS past its end is ended there
//   - pushing one way for RC_END_FACTOR times the travel without getting there: the valve is at its end. It stops
//     pushing that way and says so
//   - the flow going up while it lowers: the two relays are the wrong way round. The control stops until its
//     settings are saved again, and says so; that is kept in flash, so a restart does not start it again
//   - a pulse down above the maximum pressure is cut when the pressure has gone UP RC_RISE_BAR since it began: with
//     the outputs the wrong way round "lowering" raises, and nothing else would stop that pulse. Two such pulses in
//     a row: the control stops as for the wrong way (the flow would only tell a bar or two later)
//   - the pressure is read for those limits by a timer of the chip; if the chip gave none, the valve is left alone
//   - the flow going down while it raises: the tank is empty, the pump turns slower, or the relays are the wrong way
//     round. It stops raising and says so; it tries again after the sections close and open

#define RC_MIN_PULSE_MS     80      // shorter than this the motor hardly moves
#define RC_MAX_PULSE_MS     1000    // one pulse: up to the next look at the rate
#define RC_JOG_MS           300     // a press of + or - on the page
#define RC_SETTLE_S         2       // seconds after the sections change before the rate is judged
#define RC_NEAR_LIMIT       0.03f   // no pulse towards a pressure limit within 3 % of it
#define RC_PUMP_BAR         0.3f    // less pressure than this with a section open: the pump is off
#define RC_END_FACTOR       1.5f    // pushing one way for this many travel times: the valve is at its end
#define RC_WRONG_MS         2000    // after this much pushing one way...
#define RC_WRONG_PART       0.15f   // ...the flow gone this far the other way: something is wrong
#define RC_LATE_MS          100     // a pulse still on this long after its end: the loop ends it (rcGuard)
#define RC_RISE_BAR         0.3f    // a pulse down above the maximum that raised the pressure this much is cut

static esp_timer_handle_t rcTimer = nullptr;
// what rcTick remembers from one second to the next
static bool     rcSkip = false;             // the second after a short pulse is left out
static int8_t   rcPushDir = 0;              // the way it has been pushing
static uint32_t rcPushMs = 0;               // for how long in all
static float    rcPushFrom = 0;             // and the flow per metre of boom it started from
static bool     rcAtEnd = false;            // that way got nowhere: no more pulses that way
static volatile int8_t rcDir = 0;           // the valve's outputs now: +1 raising, -1 lowering, 0 still
static volatile bool   rcJogging = false;   // the pulse under way is a press on the page (rcGuard leaves it)
static volatile uint32_t rcEndMs = 0;       // when the pulse under way is to end (millis)
static volatile uint32_t rcStillMs = 0;     // when the valve last came to a stop
static bool              rcCounted = false; // the last pulse is in rcPushMs, as long as it was given (rcGiveBack)
static volatile float  rcFromBar = 0;       // the pressure when it began
static uint64_t        rcSections = 0;      // and the sections open then
static volatile bool   rcRose = false;      // a pulse down above the maximum was cut: the pressure went up with it
static bool            rcDownGiven = false; // a pulse down was given since rcTick last looked at rcRose
static uint8_t         rcRoseCount = 0;     // pulses down in a row that raised the pressure above the maximum
static portMUX_TYPE    rcMux = portMUX_INITIALIZER_UNLOCKED;    // the loop and the chip's timer task both set the outputs

// Two outputs can be a valve's: two different ones, both relays or both valve pins (rcOutputsOk is also what the page's
// save and the settings read from flash go by)
bool rcOutputsOk(uint8_t up, uint8_t down)
{
    if (!up && !down) return true;                                              // no valve
    if (!up || !down || up == down || up > RC_OUTPUTS || down > RC_OUTPUTS) return false;
    return (up > NUM_RELAYS) == (down > NUM_RELAYS);
}

static bool rcHasValve() { return cfg.rcUp && rcOutputsOk(cfg.rcUp, cfg.rcDown); }

// Relay i (0 = relay 1) is one of the valve's two
bool rcRelay(uint8_t i) { return rcHasValve() && (i + 1 == cfg.rcUp || i + 1 == cfg.rcDown); }

int8_t rcMoving() { return rcDir; }

// Output n (1 to RC_OUTPUTS): its pin, and the level that switches it on or off. A relay by the board alone
// (RELAY_ON_HIGH), a valve pin on with HIGH.
static uint8_t rcGpio(uint8_t n)
{
#if NUM_VALVE_PINS > 0
    if (n > NUM_RELAYS) return VALVE_PIN[n - NUM_RELAYS - 1];
#endif
    return RELAY_PIN[n - 1];
}
int rcLevel(uint8_t n, bool on) { return (on == (n > NUM_RELAYS || RELAY_ON_HIGH != 0)) ? HIGH : LOW; }
static void rcOut(uint8_t n, bool on) { digitalWrite(rcGpio(n), rcLevel(n, on)); }

// The valve's two outputs: one on for a direction, both off for still. The one to release goes first.
// only: nothing is done unless the valve is going that way now (0: whatever it is doing). The loop and the chip's
// timer task both come here, so the outputs and rcDir change together.
static void rcPins(int8_t dir, int8_t only = 0)
{
    portENTER_CRITICAL(&rcMux);
    if (!dir && rcDir && (!only || rcDir == only)) rcStillMs = millis();
    if (only && rcDir != only) { }
    else if (!rcHasValve()) rcDir = 0;
    else
    {
        if (dir <= 0) rcOut(cfg.rcUp, false);
        if (dir >= 0) rcOut(cfg.rcDown, false);
        if (dir > 0) rcOut(cfg.rcUp, true);
        if (dir < 0) rcOut(cfg.rcDown, true);
        rcDir = dir;
        if (!dir) rcJogging = false;
    }
    portEXIT_CRITICAL(&rcMux);
}

// The valve's relay that is on now, as a bit of the relays, for the page's Relays card (0: still, or the valve is on
// the valve pins)
uint32_t rcRelayBits()
{
    const int8_t dir = rcDir;
    const uint8_t n = dir > 0 ? cfg.rcUp : dir < 0 ? cfg.rcDown : 0;
    return n && n <= NUM_RELAYS ? (uint32_t)1 << (n - 1) : 0;
}

static bool rcPressureOk() { return hasPressure() && !pressureUnplugged; }

// The chip's timers the valve needs: the one that ends a pulse, and, with a pressure sensor, the one that reads the
// pressure for the limits (zSensors.ino). Without them the loop alone would have to end and cut a pulse, and the loop
// can be held: the valve is left alone.
static bool rcTimersOk() { return rcTimer && (!hasPressure() || pressureTimed()); }

// The end of a pulse, from the chip's timer task
static void rcTimerDone(void*) { rcPins(0); }

void rcInit()
{
    esp_timer_create_args_t args = {};
    args.callback = rcTimerDone;
    args.name = "rate valve";
    if (esp_timer_create(&args, &rcTimer) != ESP_OK) rcTimer = nullptr;
    rcPins(0);
    if (!rcTimersOk()) logEvent("rate control: the chip gave no timer for the valve, so the valve is left alone");
}

void rcStop()
{
    if (rcTimer) esp_timer_stop(rcTimer);
    rcPins(0);
}

// Only what the motor ran counts towards the valve's end: pulses cut short one after another, at a pressure limit, by a
// section or by a press on the page, made it "at its end"
static void rcGiveBack()
{
    if (!rcCounted || rcDir) return;
    rcCounted = false;
    const int32_t left = (int32_t)(rcEndMs - rcStillMs);
    if (left > 0) rcPushMs -= rcPushMs < (uint32_t)left ? rcPushMs : (uint32_t)left;
}

// One pulse. Nothing moves unless the timer that ends it is running.
static bool rcPulse(int8_t dir, uint32_t ms, bool jog)
{
    if (!rcHasValve() || !rcTimersOk() || !dir || !ms) return false;
    esp_timer_stop(rcTimer);
    rcPins(0);
    rcGiveBack();
    if (esp_timer_start_once(rcTimer, (uint64_t)ms * 1000) != ESP_OK) return false;
    rcEndMs = millis() + ms;
    rcFromBar = pressureFastBar;
    rcSections = sectionsOn;
    rcJogging = jog;
    rcPins(dir);
    if (!esp_timer_is_active(rcTimer)) rcPins(0);   // held up since it was started: its end came before the motor was on
    rcPulses++;
    if (dir > 0) rcUpMs += ms; else rcDownMs += ms;
    return true;
}

// What stops the valve at once (rcGuard), or nullptr
static const char* rcStopNow()
{
    if (restartAtMs) return "the module is restarting";
    if (Update.isRunning()) return "a program update is running";
    if (!rcTimersOk()) return "no timer from the chip (restart the module)";
    if (!linkOk) return "the program is silent";
    if (!masterOn) return "the master switch is off";
    if (!sectionsOn) return "every section is closed";
    return nullptr;
}

// Why the control waits now, or nullptr when it may judge the rate
static const char* rcWait()
{
    const char* stop = rcStopNow();
    if (stop) return stop;
    if (sinceChange < RC_SETTLE_S) return "the sections just changed";
    if (gpsKmh < MIN_KMH_FOR_RATE) return "stopped";
    if (cfg.targetRate <= 0) return "no target rate (Settings)";
    if (openWidthM <= 0) return "no section widths from the program";
    if (cfg.rcBy == RC_BY_FLOW && !hasFlow()) return "the flow meter is not ticked (Settings)";
    if (cfg.rcBy == RC_BY_FLOW && flowOld) return "the pulses per litre just changed";   // the flow by them is not in yet
    if (cfg.rcBy == RC_BY_PRESSURE && !rcPressureOk()) return "no pressure sensor";
    if (cfg.rcBy == RC_BY_PRESSURE && expectedLpm < 0) return "no nozzle chart values (Settings)";
    // by the flow too: with the sensor's plug off nothing would stop it at the maximum pressure
    if (hasPressure() && pressureUnplugged && cfg.maxBar > 0) return "the pressure sensor is unplugged? (none fitted: untick it in Settings)";
    if (rcPressureOk() && pressureBar < RC_PUMP_BAR) return "no pressure (the pump off?)";
    if (cfg.rcBy == RC_BY_FLOW && flowLpm < NO_FLOW_LPM) return "no flow (the pump off?)";
    return nullptr;
}

// The pressure is at a limit for a pulse this way: within RC_NEAR_LIMIT of the maximum going up, of the minimum
// going down. By the pressure as it is now (pressureFastBar): the smoothed one is half a second behind a moving valve.
static bool rcAtLimit(int8_t dir)
{
    if (!rcPressureOk()) return false;
    if (dir > 0) return cfg.maxBar > 0 && pressureFastBar >= cfg.maxBar * (1 - RC_NEAR_LIMIT);
    return cfg.minBar > 0 && pressureFastBar <= cfg.minBar * (1 + RC_NEAR_LIMIT);
}

// At every read of the pressure (200 Hz, from the chip's timer task: zSensors.ino, peakFeed): any pulse (a press
// on the page too) is cut the moment the pressure reaches the limit it is going towards. Lowering from above the
// maximum goes on.
// From there too, since the loop can be held by them (a program upload is one long call of the web server): a restart
// or an update on its way stops the valve.
void rcPressureNow()
{
    const int8_t dir = rcDir;
    if (!dir) return;
    if (restartAtMs || Update.isRunning()) { rcPins(0, dir); return; }
    if (dir < 0 && rcPressureOk() && cfg.maxBar > 0 && pressureFastBar > cfg.maxBar)
    {
        // lowering from above the maximum goes on, unless the pressure went up with it (RC_RISE_BAR, at the top)
        if (pressureFastBar > rcFromBar + RC_RISE_BAR) { rcRose = true; rcPins(0, dir); }
        return;
    }
    if (rcAtLimit(dir)) rcPins(0, dir);
}

// Every 50 ms, right after the relays are set: a pulse of the control is cut the moment the control would wait
// (rcWait), the sections are not those it began with, or the pressure is gone (the pump off: by the pressure as it
// is now, the smoothed one takes two seconds to say so). A press on the page is left to its 0.3 s, but for a restart
// or an update. A pulse its timer did not end is ended here (it should never be seen; the events say so once).
void rcGuard()
{
    static bool told = false;
    static uint64_t open = 0;
    if (sectionsOn != open) { open = sectionsOn; sectionsMoved = true; }
    rcGiveBack();                                             // (a pulse that ended since the last time, cut or not)
    if (!rcDir) return;
    rcPressureNow();
    if (!rcDir) return;
    if ((int32_t)(millis() - rcEndMs) > RC_LATE_MS)
    {
        rcStop();
        if (!told) logEvent("rate control: a pulse of the valve was not ended by its timer; the module ended it %d ms late", RC_LATE_MS);
        told = true;
        return;
    }
    if (rcJogging) return;
    if (cfg.rcOn && !rcWait() && sectionsOn == rcSections && !(rcPressureOk() && pressureFastBar < RC_PUMP_BAR)) return;
    rcStop();
    rcGiveBack();
}

// The new state. The events keep a pressure limit reached (once a minute at most); working, waiting and on target
// follow each other at every headland and would fill them.
static void rcSet(uint8_t state)
{
    static uint32_t toldMs = 0;
    static bool told = false;
    if (state == rcState) return;
    rcState = state;
    if (state != RC_MAX_BAR && state != RC_MIN_BAR) return;
    const uint32_t now = millis();
    if (told && now - toldMs < 60000UL) return;
    told = true;
    toldMs = now;
    logEvent("rate control: at the %s pressure (%.1f bar) with the rate %.0f %% %s: %s", state == RC_MAX_BAR ? "maximum" : "minimum",
             pressureFastBar, fabsf(rcError), rcError < 0 ? "low" : "high", state == RC_MAX_BAR ? "slow down" : "speed up");
    sendHardwareMessage(state == RC_MAX_BAR ? "Sprayer: rate low at the maximum pressure, slow down" : "Sprayer: rate high at the minimum pressure, speed up", 5, false);
}

// The settings were saved on the page: the valve stands still, its relays are at rest, and a stop for the wrong way
// is forgotten (the relays may have been swapped)
void rcSaved()
{
    rcStop();
    cfg.rcWrong = 0;                        // (apiRcPost saved it so already)
    rcState = RC_NO_VALVE;
    rcError = 0;
    rcSkip = false;
    rcPushDir = 0;
    rcPushMs = 0;
    rcCounted = false;
    rcAtEnd = false;
    rcRose = rcDownGiven = false;
    rcRoseCount = 0;
}

// A value the flow is measured or worked out by was changed (the nozzles, the sensors, the section widths): the push under
// way is judged from here on. Against the flow by the old values, a bigger nozzle typed in while the valve closed read as
// the valve moving the wrong way, and the control stopped itself for good.
void rcFlowChanged() { rcPushDir = 0; }

// The control stops itself for good: the valve moves the wrong way. Kept in flash, until the card is saved again.
static void rcWrongWay()
{
    rcStop();
    rcSet(RC_WRONG_WAY);
    cfg.rcWrong = 1;
    if (!settingsSaveRc()) logEvent("rate control: the stop could NOT be saved (flash): after a restart it would start again; switch it off (Settings)");
    sendHardwareMessage("Sprayer: rate control stopped, valve moves the wrong way", 10, true);
}

// A press of + or - on the page (the direction test, and moving the valve by hand): one short pulse. Never up at the
// maximum pressure. The answer is what is wrong, or nullptr.
const char* rcJog(int8_t dir)
{
    if (!rcHasValve()) return "no valve: set its two outputs first";
    if (restartAtMs || Update.isRunning()) return "the module is restarting";
    if (!rcTimersOk()) return "no timer from the chip: restart the module";
    if (dir > 0 && rcAtLimit(1)) return "the pressure is at the maximum";
    if (!rcPulse(dir, RC_JOG_MS, true)) return "the valve's timer did not start";
    return nullptr;
}

// At 1 Hz, after rateTick()
void rcTick()
{
    rcGiveBack();
    if (!rcHasValve()) { rcState = RC_NO_VALVE; rcError = 0; return; }
    if (cfg.rcWrong) { rcState = RC_WRONG_WAY; rcError = 0; return; }   // until its settings are saved again (kept in flash)
    if (!cfg.rcOn) { rcSet(RC_OFF); rcError = 0; rcSkip = false; rcPushDir = 0; rcAtEnd = false; rcRose = rcDownGiven = false; rcRoseCount = 0; return; }
    // the last pulses down, above the maximum pressure: did the pressure go up with them (rcPressureNow)?
    if (rcRose)
    {
        rcRose = rcDownGiven = false;
        if (++rcRoseCount >= 2)
        {
            logEvent("rate control: lowering above the maximum raised the pressure twice (%.1f bar now): swap the valve's two outputs (Settings)", pressureFastBar);
            rcWrongWay();
            return;
        }
    }
    else if (rcDownGiven) { rcDownGiven = false; rcRoseCount = 0; }
    const char* wait = rcWait();
    if (wait)
    {
        rcWhy = wait;
        rcSet(RC_WAIT);
        rcError = 0;
        rcSkip = false;
        rcPushDir = 0;
        rcAtEnd = false;
        return;
    }

    const float need = cfg.targetRate * gpsKmh * openWidthM / 600.0f;
    const float have = cfg.rcBy == RC_BY_PRESSURE ? expectedLpm : flowLpm;
    const float err = have / need - 1;
    rcError = err * 100;
    const bool hasP = rcPressureOk();
    const float p = pressureBar, band = cfg.rcBand / 100.0f;
    const bool overMax = hasP && cfg.maxBar > 0 && p > cfg.maxBar;

    // which way, and how far off (as a part of the flow: the flow goes with the square root of the pressure)
    int8_t dir = 0;
    float part = 0;
    if (overMax) { dir = -1; part = fmaxf(sqrtf(p / cfg.maxBar) - 1, err); }
    else if (fabsf(err) > band) { dir = err < 0 ? 1 : -1; part = fabsf(err); }

    if (rcSkip) { rcSkip = false; return; }
    if (!dir) { rcSet(RC_HOLD); rcPushDir = 0; rcAtEnd = false; return; }
    if (dir > 0 && rcAtLimit(1)) { rcSet(RC_MAX_BAR); rcPushDir = 0; return; }
    if (dir < 0 && !overMax && rcAtLimit(-1)) { rcSet(RC_MIN_BAR); rcPushDir = 0; return; }

    const float perMetre = have / openWidthM;
    if (dir != rcPushDir) { rcPushDir = dir; rcPushMs = 0; rcPushFrom = perMetre; rcAtEnd = false; }
    if (rcAtEnd) return;                                      // RC_AT_END or RC_FALLING, until the way or the sections change
    if (rcPushMs >= RC_WRONG_MS && rcPushFrom > 0 && dir < 0 && perMetre > rcPushFrom * (1 + RC_WRONG_PART))
    {
        // lowering raised the flow: nothing but the relays the wrong way round does that, and it is the way that
        // raises the pressure, so it stops for good
        logEvent("rate control: lowering took the flow from %.1f to %.1f L/min: swap the valve's two outputs (Settings)", rcPushFrom * openWidthM, have);
        rcWrongWay();
        return;
    }
    if (rcPushMs >= RC_WRONG_MS && rcPushFrom > 0 && dir > 0 && perMetre < rcPushFrom * (1 - RC_WRONG_PART))
    {
        rcAtEnd = true;
        rcSet(RC_FALLING);
        logEvent("rate control: raising, and the flow went from %.1f to %.1f L/min: tank empty, pump slower, or the valve's wires swapped?",
                 rcPushFrom * openWidthM, have);
        sendHardwareMessage("Sprayer: rate control: flow falls while raising (tank?)", 10, true);
        return;
    }
    if (rcPushMs >= cfg.rcTravel * 1000 * RC_END_FACTOR)
    {
        rcAtEnd = true;
        rcSet(RC_AT_END);
        logEvent("rate control: the valve is at its end and the rate is still %.0f %% %s", fabsf(rcError), err < 0 ? "low" : "high");
        char text[61];
        snprintf(text, sizeof(text), "Sprayer: rate valve at its end, rate still %.0f %% %s", fabsf(rcError), err < 0 ? "low" : "high");
        sendHardwareMessage(text, 10, true);
        return;
    }

    if (rcDir && rcJogging) return;                           // a press of + or - is moving it: the operator's 0.3 s first
    float ms = part * cfg.rcTravel * 1000 * cfg.rcGain / 10;
    if (ms < RC_MIN_PULSE_MS) ms = RC_MIN_PULSE_MS;
    if (ms > RC_MAX_PULSE_MS) ms = RC_MAX_PULSE_MS;
    if (!rcPulse(dir, (uint32_t)ms, false)) return;
    if (dir < 0) rcDownGiven = true;
    rcPushMs += (uint32_t)ms;
    rcCounted = true;
    rcSkip = ms < RC_MAX_PULSE_MS;
    rcSet(dir > 0 ? RC_UP : RC_DOWN);
}
