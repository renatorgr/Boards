/* zSensors.ino - pressure sensor, flow meter (and the litres applied, kept in flash), optional master switch.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The ESP32 pins take 3.3 V at most, so both 5 V sensors go through a divider (10k in series, then to GND):
//   pressure sensor 0.5-4.5 V, 10k to GND (0.5)  ->  0.25-2.25 V on GPIO 34 (ADC, where it is most accurate)
//   flow meter pulses 0-5 V, 22k to GND (0.69)    ->  0-3.4 V on GPIO 35 (counted by an interrupt; the high
//       level stays above the ESP32's 2.5 V threshold even if the meter has its own pull-up)
// cfg.pressureDivider is that 0.5; change it on the web page if other resistors are used.
// A sensor the page says is not fitted (cfg.sensors) reads 0: without the sensor and
// its divider the pin floats and would show made-up pressure or pulses.

static volatile uint32_t flowPulses = 0;
static volatile uint32_t flowPulsesEver = 0;    // every pulse counted since the start, never set back (flowPulsesSoFar)
static volatile uint32_t appliedPulses = 0;     // of those, the ones that came while the flow counts as applied
static volatile bool     flowApplied = false;   // a section open, or closed less than FLOW_AFTER_CLOSE_S ago (noteSectionsOpen)
static volatile uint32_t flowEdgeUs = 0;        // the last edge on the flow wire, counted or not
static volatile uint32_t flowNoise = 0;         // edges that came too soon after the one before: noise, not flow
static volatile uint32_t flowGapUs = FLOW_MIN_GAP_US;   // "too soon", from the meter's pulses per litre (flowGap)

// Each falling edge on the flow wire. An edge that comes less than flowGapUs after the one before is noise on the wire
// (a coil switching, a supply dip), not water: the YF-S201 gives 225 pulses a second at most, one every 4.4 ms. On
// 4 Dec 2026, 44 edges came within 1-2 ms as the module stopped; such a burst counted as 44 pulses (litres, the flow,
// an alarm). Now it counts as one at most. Every edge, noise too, still goes in lastRun: a burst before a restart
// says what happened.
static void IRAM_ATTR flowIsr()
{
    const uint32_t us = micros();
    lastRun.isr++;                                          // lastRun: kept through a reset (Sprayer_ESP32.ino)
    lastRun.isrUs = us;                                     // when: a burst of noise comes in a ms or two
    const bool tooSoon = us - flowEdgeUs < flowGapUs;
    flowEdgeUs = us;
    if (tooSoon) { flowNoise = flowNoise + 1; return; }
    flowPulses = flowPulses + 1;
    flowPulsesEver = flowPulsesEver + 1;
    if (flowApplied) appliedPulses = appliedPulses + 1;
}

// The gap that tells noise from water: half the time between two pulses of this meter (cfg.pulsesPerLitre) at
// FLOW_MAX_LPM, and FLOW_MIN_GAP_US at most. So a meter with many pulses per litre never has real pulses left out
// below FLOW_MAX_LPM, whatever its pulses per litre (2 us for the 100 000 the page takes at most).
static uint32_t flowGap()
{
    const float us = 60.0e6f / (cfg.pulsesPerLitre * FLOW_MAX_LPM) / 2;
    return us >= FLOW_MIN_GAP_US ? FLOW_MIN_GAP_US : (uint32_t)us;
}

// The pulses counted since the start (the noise left out, as in the litres), read at any moment and never set back:
// zRate.ino takes the litres of each 50 ms from it, and the flow meter test (zSensorTest.ino) counts from it, so
// "Total back to 0" in the middle of a test and the end of a second do not change what the test counted
uint32_t flowPulsesSoFar() { return flowPulsesEver; }

void sensorsInit()
{
    analogSetPinAttenuation(PRESSURE_PIN, ADC_11db);        // up to about 3.1 V
    pinMode(FLOW_PIN, INPUT);                               // the divider holds the pin, no pull-up needed
    flowGapUs = flowGap();
    attachInterrupt(digitalPinToInterrupt(FLOW_PIN), flowIsr, FALLING);
#if USE_MASTER_SWITCH
    analogSetPinAttenuation(MASTER_PIN, ADC_11db);
#endif
}

// The pressure at the sensor now, bar (never below 0), and the sensor's own volts
static float pressureRead(float* volts)
{
    const float v = analogReadMilliVolts(PRESSURE_PIN) / 1000.0f / cfg.pressureDivider;    // back to the sensor's own volts
    if (volts) *volts = v;
    const float bar = (v - 0.5f) / 4.0f * cfg.pressureMaxBar;
    return bar > 0 ? bar : 0;
}

// 20 times a second
void readSensors()
{
    if (cfg.sensors & SENSOR_PRESSURE)
    {
        const float bar = pressureRead(&sensorVolts);
        pressureBar += (bar - pressureBar) * 0.1f;          // smoothed so it does not jump
    }
    else
    {
        sensorVolts = 0;
        pressureBar = 0;
    }

#if USE_MASTER_SWITCH
    masterOn = analogReadMilliVolts(MASTER_PIN) > 1000;     // about 6 V at the switch with 47k / 10k
#else
    masterOn = true;                                        // the master switch cuts the valves' 12 V in the wiring
#endif
}

// Every pass of the loop, PEAK_EVERY_MS apart (200 times a second): the highest pressure. pressureBar, which the page
// and the alarms use, is read 20 times a second and smoothed over about half a second, so the short rise as the valves
// close does not show in it: on 4 Dec 2026 it said 7.0-7.6 bar with the sections closed, on valves made for 8 bar, and
// nothing said how high the pressure really went. Here each read counts as it is. The middle one of the last three is
// taken, so one read that jumps (noise on the wire) is left out: a rise has to last 10 ms to count.
// Kept: the highest since the start or since the page forgot it, with when and whether a section was open then; and
// the highest of the last second, for the high pressure alarm (pressurePeakTake).
static float peakSecond = 0;

void pressurePeakTick()
{
    static uint32_t lastMs = 0;
    static float r1 = 0, r2 = 0;                            // the two reads before this one
    const uint32_t now = millis();
    if (now - lastMs < PEAK_EVERY_MS) return;
    lastMs = now;
    if (!(cfg.sensors & SENSOR_PRESSURE)) { r1 = r2 = peakSecond = pressurePeakBar = 0; return; }
    const float r = pressureRead(nullptr);
    const float mid = r1 > r2 ? (r > r1 ? r1 : r > r2 ? r : r2) : (r > r2 ? r2 : r > r1 ? r : r1);
    r1 = r2;
    r2 = r;
    if (mid > peakSecond) peakSecond = mid;
    if (mid <= pressurePeakBar) return;
    pressurePeakBar = mid;
    pressurePeakAtMs = now;
    pressurePeakOpen = sectionsOn != 0;
}

// The highest pressure since the last call (once a second, rateTick)
float pressurePeakTake()
{
    const float bar = peakSecond;
    peakSecond = 0;
    return bar;
}

// "Forget" on the page: the highest pressure starts again from what it is now
void pressurePeakForget()
{
    pressurePeakBar = 0;
    pressurePeakAtMs = millis();
    pressurePeakOpen = sectionsOn != 0;
}

// Once a second: a pressure sensor ticked on the page that reads under 0.3 V three seconds in a row is not there
// (unplugged, a cut wire, no 5 V): a 0.5-4.5 V sensor gives 0.5 V at 0 bar. The log says it when it changes; the alarm
// message on the program's screen and the page say "pressure sensor unplugged?" instead of "low pressure 0.0 bar".
void sensorsTick()
{
    static uint8_t lowFor = 0;
    const bool low = (cfg.sensors & SENSOR_PRESSURE) && sensorVolts < 0.3f;
    lowFor = !low ? 0 : lowFor < 3 ? lowFor + 1 : 3;
    const bool unplugged = lowFor >= 3;
    if (unplugged == pressureUnplugged) return;
    pressureUnplugged = unplugged;
    if (unplugged) logEvent("pressure sensor reads %.2f V: unplugged? (a 0.5-4.5 V sensor gives 0.5 V at 0 bar)", sensorVolts);
    else logEvent("pressure sensor reads %.2f V again", sensorVolts);
}

static uint32_t sectionsOpenAtMs = 0;  // the last time a section was open
static bool     sectionsOpenSeen = false;   // and that was less than FLOW_AFTER_CLOSE_S ago

// 20 times a second, right after the relays are set: whether the flow meter's pulses count as applied from now on.
// Each pulse is taken by what was so when it came (flowIsr), not by what is so at the end of the second.
void noteSectionsOpen()
{
    const uint32_t now = millis();
    if (sectionsOn)
    {
        sectionsOpenAtMs = now;
        sectionsOpenSeen = true;
    }
    else if (sectionsOpenSeen && now - sectionsOpenAtMs > FLOW_AFTER_CLOSE_S * 1000UL)
        sectionsOpenSeen = false;                           // forgotten, so it never looks recent after millis() goes round
    flowApplied = sectionsOpenSeen;
}

// Once a second, with the noise edges of that second: the events say it, once a minute at most, so a wire that picks up
// the coils (the section valves, the boom's hydraulic valves) can be told from the water
static void noiseTick(uint32_t noise)
{
    static uint32_t untold = 0, toldMs = 0;
    static bool toldOnce = false;
    flowNoiseTotal += noise;
    untold += noise;
    const uint32_t now = millis();
    if (!untold || (toldOnce && now - toldMs < 60000UL)) return;
    logEvent("flow wire: %lu noise pulses left out (too close together for water: a coil switching, a supply dip?)",
             (unsigned long)untold);
    untold = 0;
    toldMs = now;
    toldOnce = true;
}

// Once a second.
// Only what goes out of the nozzles is applied: the litres count while a section is open and for FLOW_AFTER_CLOSE_S
// after the last one closes (the valves closing). With every section closed the meter still turns when the water runs
// back through it to the tank (the pump slowing with the hoses at 6-7 bar), with a tap open or a leak: on 22 Nov 2026
// that added litres at the end of a job with nothing sprayed. The alarm "flow with the sections off" tells about it.
// The pulses count everything the meter gives (the flow meter's own count), not the noise flowIsr leaves out.
// The flow is the litres over the time since the last call, as measured, however long: the loop can come late (a page
// being sent), and a second taken as 1000 ms when it was 1300 read 30 % too much flow for that second. Only the first
// call after a start has no time before it, and is taken as a second. A call that comes less than FLOW_MIN_MS after
// the one before (flowCalibSet) keeps the flow as it was: two or three pulses in a few ms say nothing.
#define FLOW_MIN_MS 200
static uint32_t flowAtMs = 0;           // the last call
static bool     flowTimed = false;      // there was one

void updateFlow()
{
    noInterrupts();
    uint32_t n = flowPulses, applied = appliedPulses, noise = flowNoise;
    flowPulses = 0;
    appliedPulses = 0;
    flowNoise = 0;
    interrupts();
    if (!(cfg.sensors & SENSOR_FLOW)) n = applied = noise = 0;
    flowGapUs = flowGap();                                  // the sensors may have been changed on the page

    const uint32_t now = millis(), ms = flowTimed ? now - flowAtMs : 1000;
    static float    held = 0;                               // the litres of a call that came too soon go in the next flow
    static uint32_t heldMs = 0;
    lastRun.pulsesLastS = n;                                // kept through a reset (what it was doing)
    totalLitres += applied / cfg.pulsesPerLitre;
    totalPulses += n;
    noiseTick(noise);
    flowAtMs = now;
    flowTimed = true;
    held += n / cfg.pulsesPerLitre;
    heldMs += ms;
    if (heldMs < FLOW_MIN_MS) return;
    flowLpm = held * 60000.0f / heldMs;
    held = 0;
    heldMs = 0;
}

// A new pulses per litre from the page (the Sensors card). The pulses that came so far are counted with the value they
// came under, and the gap that tells noise from water follows the new value at once: flowIsr took the old gap until the
// next second, and that second's litres were worked out with the new value.
void flowCalibSet(float pulsesPerLitre)
{
    updateFlow();
    cfg.pulsesPerLitre = pulsesPerLitre;
    flowGapUs = flowGap();
}

// The litres applied (and the flow pulses) are kept in flash, in their own namespace so the settings are not written
// again each time: the flow meter's count used to start from 0 at every start, so a module that restarted by itself
// in the middle of a job (a drop of the supply voltage) lost the job's litres. Saved every TOTAL_SAVE_S while they
// change, when they are set to 0, and before a restart that is asked for; a power cut loses TOTAL_SAVE_S at most.
// The litres go in as whole centilitres: two 32-bit numbers take two entries of the flash's table, where the core keeps
// a float as a blob (three). About 2900 saves on a day of 8 h spraying; the flash's wear levelling spreads them over its
// pages, so it lasts decades.
static float    savedLitres = 0;
static uint32_t savedPulses = 0;
static uint32_t savedAtMs = 0;

void totalLoad()
{
    prefs.begin("total", true);
    totalLitres = prefs.getUInt("cl", 0) / 100.0f;
    totalPulses = prefs.getUInt("pulses", 0);
    prefs.end();
    savedLitres = totalLitres;
    savedPulses = totalPulses;
    savedAtMs = millis();
}

void totalSave()
{
    if (totalLitres == savedLitres && totalPulses == savedPulses) return;   // nothing new: the flash is left alone
    const float cl = totalLitres * 100.0f;
    prefs.begin("total", false);
    prefs.putUInt("cl", cl > 0 && cl < 4.0e9f ? (uint32_t)lroundf(cl) : 0);
    prefs.putUInt("pulses", totalPulses);
    prefs.end();
    savedLitres = totalLitres;
    savedPulses = totalPulses;
    savedAtMs = millis();
}

// Once a second
void totalTick()
{
    if (millis() - savedAtMs >= TOTAL_SAVE_S * 1000UL) totalSave();
}
