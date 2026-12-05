/* zRate.ino - application rate (L/ha), the pressure for the target rate, and the sprayer alarms.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The sums and the alarm rules are those of SprayerService and the sprayer strip in the AgOpenWeb fork
   (renatorgr/AgOpenWeb, branch implements-extras), so the module and the program agree.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Once a second, after the flow of the last second is known:
//   open width   = the widths (PGN 235) of the sections the relays have open
//   open nozzles = per open section, its width / nozzle spacing, rounded
//   L/ha         = the litres through the meter over the area the open sections covered in the same time: the last
//                  two seconds, each 50 ms of them with its own open width and speed (rateArea). Not below 1 km/h
//                  (stopped) or without the widths. It was the flow of the last second over the width open at its end:
//                  a section closing took the litres of the whole boom over the width left, and the L/ha jumped (half
//                  the boom: twice the rate) for a second or two after every section change.
//   expected     = open nozzles x nozzle flow x sqrt(pressure / chart pressure): flow grows with the square root
//                  of the pressure
//   needed bar   = the pressure that gives the target: chart pressure x (L/min needed / (nozzles x nozzle flow))^2,
//                  or from the flow and pressure measured when the nozzle flow is 0
//   hint km/h    = when the needed pressure is above the maximum (or below the minimum): the speed that gives
//                  the target at that limit, km/h x sqrt(limit / needed)
// An alarm comes on once it has lasted ALARM_CONFIRM_S seconds, and the flow is not checked for as long again
// after the sections change, while the valves open and the flow meter catches up.
// The events say each alarm with its numbers (the flow against the flow expected: on 4 Dec 2026 "flow too low" came on
// 72 times and nothing said by how much), and a high pressure alarm that is over says how long it lasted and how high
// the pressure went (the highest read of zSensors.ino pressurePeakTick, not the smoothed pressure).

#define MIN_KMH_FOR_RATE    1.0f    // below this the tractor counts as stopped: no L/ha
#define NO_FLOW_LPM         0.5f    // less than this counts as no flow (the flow meter's noise)
#define RATE_MIN_OPEN_MS    250     // no L/ha for a second with a section open for less than this
#define RATE_WHOLE_MS       900     // a section open this long in a second: open all through it (the loop's 50 ms steps)

static uint8_t  alarmHeld[5];       // seconds in a row per alarm bit
static uint64_t lastOpen = ~(uint64_t)0;
static uint8_t  sinceChange = 0;
static float    areaNow = 0;        // m2 the open sections covered since the last rateTick (rateArea)
static uint32_t openMsNow = 0;      // and for how long a section was open while moving, ms
static float    areaWas = 0, litresWas = 0;     // the second before, when a section was open all through it
static float    highPeak = 0;       // the highest pressure while it is over the maximum (the high pressure alarm)
static uint32_t highSinceMs = 0;    // and when it went over
static float    peakWas[2];         // the highest pressure of each of the two seconds before

static bool hasPressure() { return cfg.sensors & SENSOR_PRESSURE; }
static bool hasFlow()     { return cfg.sensors & SENSOR_FLOW; }

// The width (m) of the open sections, from the widths the program sent (PGN 235), and their nozzles
static float openWidth(uint16_t* nozzles)
{
    float width = 0;
    uint16_t n = 0;
    for (uint8_t i = 0; i < MAX_TOOL_SECTIONS && i < cfg.toolSections; i++)
    {
        if (!((sectionsOn >> i) & 1)) continue;
        const float w = cfg.sectionCm[i] / 100.0f;
        width += w;
        if (cfg.nozzleSpacing > 0) n += (uint16_t)lroundf(w / cfg.nozzleSpacing);
    }
    if (nozzles) *nozzles = n;
    return width;
}

// Every 50 ms, right after the relays are set: the area the open sections covered since the last call, at the speed
// the program sends (PGN 239). Nothing while stopped (below MIN_KMH_FOR_RATE), as for the L/ha. A loop that came late
// (a page being sent) still counts the time, as the flow meter's litres do; 5 s at most.
void rateArea()
{
    static uint32_t lastMs = 0;
    static bool started = false;
    const uint32_t now = millis(), ms = now - lastMs;
    lastMs = now;
    const bool first = !started;
    started = true;
    const float kmh = linkOk ? gpsKmh : 0, width = openWidth(nullptr);
    if (first || kmh < MIN_KMH_FOR_RATE || width <= 0) return;
    const uint32_t took = ms < 5000 ? ms : 5000;
    areaNow += kmh / 3.6f * (took / 1000.0f) * width;
    openMsNow += took;
}

void rateTick()
{
    // the open sections' width and nozzles
    uint16_t nozzles = 0;
    const float width = openWidth(&nozzles);
    openWidthM = width;
    openNozzles = nozzles > 255 ? 255 : nozzles;

    // The litres and the area of this second, with those of the second before when a section was open all through
    // that one: a second with every section closed for part of it also has the litres of the valves closing (and of
    // water running back), which are not on its area.
    const float areaS = areaNow, litresS = hasFlow() ? flowLitresLast : 0;
    const uint32_t openMs = openMsNow;
    areaNow = 0;
    openMsNow = 0;
    const float area = areaS + areaWas, litres = litresS + litresWas;
    const bool whole = openMs >= RATE_WHOLE_MS;
    areaWas = whole ? areaS : 0;
    litresWas = whole ? litresS : 0;

    const float p = hasPressure() ? pressureBar : 0;
    const bool chart = cfg.nozzleFlow > 0 && cfg.nozzleBar > 0;
    expectedLpm = chart && hasPressure() && nozzles ? nozzles * cfg.nozzleFlow * sqrtf(p / cfg.nozzleBar) : -1;

    // actual rate, and the pressure that gives the target at this speed
    const float kmh = linkOk ? gpsKmh : 0;
    const bool moving = kmh >= MIN_KMH_FOR_RATE && width > 0;
    // RATE_MIN_OPEN_MS of this second open at least: a section opened in its last few ms gives too few litres to tell
    rateLha = moving && hasFlow() && openMs >= RATE_MIN_OPEN_MS && area > 0 ? litres * 10000.0f / area : -1;
    needBar = -1;
    hintKmh = -1;
    if (moving && cfg.targetRate > 0)
    {
        const float needLpm = cfg.targetRate * kmh * width / 600.0f;
        if (chart && nozzles) needBar = cfg.nozzleBar * powf(needLpm / (nozzles * cfg.nozzleFlow), 2);
        else if (hasFlow() && hasPressure() && flowLpm > NO_FLOW_LPM && p > 0) needBar = p * powf(needLpm / flowLpm, 2);
        if (needBar > 0 && cfg.maxBar > 0 && needBar > cfg.maxBar) hintKmh = kmh * sqrtf(cfg.maxBar / needBar);
        else if (needBar > 0 && cfg.minBar > 0 && needBar < cfg.minBar) hintKmh = kmh * sqrtf(cfg.minBar / needBar);
    }

    // alarms
    if (sectionsOn != lastOpen) sinceChange = 0;
    else if (sinceChange < 255) sinceChange++;
    lastOpen = sectionsOn;
    const bool settled = sinceChange >= ALARM_CONFIRM_S;
    const bool spraying = sectionsOn != 0;
    const float tol = (cfg.flowTolerance < 1 ? 1 : cfg.flowTolerance) / 100.0f;
    uint8_t raw = 0;
    if (hasPressure() && spraying && cfg.minBar > 0 && p < cfg.minBar) raw |= ALARM_PRESSURE_LOW;
    if (hasPressure() && cfg.maxBar > 0 && p > cfg.maxBar) raw |= ALARM_PRESSURE_HIGH;
    if (hasFlow() && spraying && settled && expectedLpm > NO_FLOW_LPM)
    {
        if (flowLpm < expectedLpm * (1 - tol)) raw |= ALARM_FLOW_LOW;
        else if (flowLpm > expectedLpm * (1 + tol)) raw |= ALARM_FLOW_HIGH;
    }
    if (hasFlow() && !spraying && settled && flowLpm > NO_FLOW_LPM) raw |= ALARM_FLOW_CLOSED;

    uint8_t on = 0;
    for (uint8_t b = 0; b < 5; b++)
    {
        const uint8_t bit = 1 << b;
        alarmHeld[b] = (raw & bit) ? (alarmHeld[b] < 255 ? alarmHeld[b] + 1 : 255) : 0;
        if (alarmHeld[b] >= ALARM_CONFIRM_S) on |= bit;
    }
    const uint8_t fresh = on & ~sprayAlarms;
    if (fresh)
    {
        char t[88] = "", v[48];
        if (fresh & ALARM_PRESSURE_LOW)  { snprintf(v, sizeof(v), "low pressure %.1f bar, ", p); strlcat(t, v, sizeof(t)); }
        if (fresh & ALARM_PRESSURE_HIGH) { snprintf(v, sizeof(v), "high pressure %.1f bar, ", p); strlcat(t, v, sizeof(t)); }
        if (fresh & ALARM_FLOW_LOW)      { snprintf(v, sizeof(v), "flow too low %.1f of %.1f L/min, ", flowLpm, expectedLpm); strlcat(t, v, sizeof(t)); }
        if (fresh & ALARM_FLOW_HIGH)     { snprintf(v, sizeof(v), "flow too high %.1f of %.1f L/min, ", flowLpm, expectedLpm); strlcat(t, v, sizeof(t)); }
        if (fresh & ALARM_FLOW_CLOSED)   { snprintf(v, sizeof(v), "flow with the sections off %.1f L/min, ", flowLpm); strlcat(t, v, sizeof(t)); }
        const size_t n = strlen(t);
        if (n >= 2) t[n - 2] = '\0';                        // the last ", "
        logEvent("alarm: %s", t);
    }

    // The high pressure alarm: the highest read from the second the pressure went over the maximum, with the two
    // seconds before (the smoothed pressure goes over the maximum a moment after the rise of the valves closing).
    // Once the alarm is over the events say it, and the program is told with the next "alarms over" (zPgn.ino).
    const float peak = pressurePeakTake();
    const uint8_t over = alarmHeld[1];                      // seconds over the maximum (bit 1: ALARM_PRESSURE_HIGH)
    if (over == 1)
    {
        highPeak = fmaxf(peak, fmaxf(peakWas[0], peakWas[1]));
        highSinceMs = millis();
    }
    else if (peak > highPeak && (over || (sprayAlarms & ALARM_PRESSURE_HIGH))) highPeak = peak;
    if ((sprayAlarms & ALARM_PRESSURE_HIGH) && !(on & ALARM_PRESSURE_HIGH))
    {
        pressureReached = highPeak;
        logEvent("high pressure over after %lu s: it reached %.1f bar", (unsigned long)((millis() - highSinceMs) / 1000), highPeak);
    }
    peakWas[1] = peakWas[0];
    peakWas[0] = peak;
    sprayAlarms = on;
}
