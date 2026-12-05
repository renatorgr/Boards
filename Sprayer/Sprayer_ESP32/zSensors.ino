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
static volatile uint32_t appliedPulses = 0;     // of those, the ones that came while the flow counts as applied
static volatile bool     flowApplied = false;   // a section open, or closed less than FLOW_AFTER_CLOSE_S ago (noteSectionsOpen)
static uint32_t          flowPulsesAll = 0;     // every pulse since the start, never set to 0 (the flow meter test)

static void IRAM_ATTR flowIsr()
{
    flowPulses++;
    if (flowApplied) appliedPulses++;
    lastRun.isr++;                                          // lastRun: kept through a reset (Sprayer_ESP32.ino)
    lastRun.isrUs = micros();                               // when: a burst of noise comes in a ms or two
}

void sensorsInit()
{
    analogSetPinAttenuation(PRESSURE_PIN, ADC_11db);        // up to about 3.1 V
    pinMode(FLOW_PIN, INPUT);                               // the divider holds the pin, no pull-up needed
    attachInterrupt(digitalPinToInterrupt(FLOW_PIN), flowIsr, FALLING);
#if USE_MASTER_SWITCH
    analogSetPinAttenuation(MASTER_PIN, ADC_11db);
#endif
}

// 20 times a second
void readSensors()
{
    if (cfg.sensors & SENSOR_PRESSURE)
    {
        const uint32_t mv = analogReadMilliVolts(PRESSURE_PIN);
        sensorVolts = mv / 1000.0f / cfg.pressureDivider;  // back to the sensor's own volts
        float bar = (sensorVolts - 0.5f) / 4.0f * cfg.pressureMaxBar;
        if (bar < 0) bar = 0;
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

// Once a second.
// Only what goes out of the nozzles is applied: the litres count while a section is open and for FLOW_AFTER_CLOSE_S
// after the last one closes (the valves closing). With every section closed the meter still turns when the water runs
// back through it to the tank (the pump slowing with the hoses at 6-7 bar), with a tap open or a leak: on 22 Nov 2026
// that added litres at the end of a job with nothing sprayed. The alarm "flow with the sections off" tells about it.
// The pulses count everything the meter gives (the flow meter's own count).
void updateFlow()
{
    noInterrupts();
    uint32_t n = flowPulses, applied = appliedPulses;
    flowPulses = 0;
    appliedPulses = 0;
    interrupts();
    if (!(cfg.sensors & SENSOR_FLOW)) n = applied = 0;

    lastRun.pulsesLastS = n;                                // kept through a reset (what it was doing)
    const float litres = n / cfg.pulsesPerLitre;            // litres in this second
    flowLpm = litres * 60.0f;
    totalLitres += applied / cfg.pulsesPerLitre;
    totalPulses += n;
    flowPulsesAll += n;
}

// Every pulse the meter gave since the start, those of this second too: the flow meter test (zSensorTest.ino) counts from
// it, so "Total back to 0" in the middle of a test and the end of a second do not change what the test counted
uint32_t flowPulsesSoFar()
{
    noInterrupts();
    const uint32_t n = flowPulsesAll + flowPulses;
    interrupts();
    return n;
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
