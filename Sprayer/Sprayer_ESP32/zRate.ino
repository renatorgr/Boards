/* zRate.ino - application rate (L/ha), the pressure for the target rate, and the sprayer alarms.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The sums and the alarm rules are those of SprayerService and the sprayer strip in the AgOpenWeb fork
   (renatorgr/AgOpenWeb, branch implements-extras), so the module and the program agree.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// At 1 Hz, after the flow of the last second is known:
//   open width   = the widths (PGN 235) of the sections the relays have open
//   open nozzles = per open section, its width / nozzle spacing, rounded
//   L/ha         = the litres through the meter over the area the open sections covered in the same time: the last
//                  two seconds, each 50 ms of them with its own open width, speed and litres (rateArea). Not below
//                  1 km/h (stopped), without the widths, or in a second with a section open for less than
//                  RATE_MIN_OPEN_MS (PGN 161 then goes without its DDI 2). It was the flow of the last second over the width open at its end:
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
#define RATE_MIN_OPEN_MS    250     // no L/ha for a second with a section open for less than this: too few litres to tell
#define RATE_KEEP_MS        2000    // a second that holds more than this much open time is not kept as "the second before"

static uint8_t  alarmHeld[5];       // seconds in a row per alarm bit
static uint64_t lastOpen = ~(uint64_t)0;
static uint8_t  sinceChange = 0;
static bool     sectionsMoved = false;      // rcGuard saw them change since the last rateTick: closed and open again between two of them
static float    areaNow = 0;        // m2 the open sections covered since the last rateTick (rateArea)
static float    litresNow = 0;      // the litres that came through the meter in those same moments
static uint32_t openMsNow = 0;      // and for how long a section was open while moving, ms
static float    areaWas = 0, litresWas = 0;     // the same of the second before
static float    highPeak = 0;       // the highest pressure while it is over the maximum (the high pressure alarm)
static uint32_t highSinceMs = 0;    // and when it went over
static float    peakWas[2];         // the highest pressure of each of the two seconds before
static bool     highAgain = false;  // the highest started again in the middle of a high pressure alarm (ratePeakForget)

// The pressure calibration changed (zSensors.ino pressureCalibChanged): the high pressure alarm's highest starts again.
// In the middle of an alarm, what the alarm's end tells is only what was read with the new calibration (rateTick).
void ratePeakForget()
{
    highPeak = 0;
    peakWas[0] = peakWas[1] = 0;
    highAgain = (sprayAlarms & ALARM_PRESSURE_HIGH) != 0;
}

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

// The cut-off's timer switched every relay off with the loop held (zOutputs.ino cutOffRun, from the chip's timer
// task): when, and the flow meter's pulses up to then, for rateArea(). The first one counts until rateArea() has
// taken it: with a second one before that, the time between the two is left out, its area and its litres alike.
static volatile bool     cutSeen = false;
static volatile uint32_t cutMs = 0, cutPulses = 0;
void rateCutOff(uint32_t ms)
{
    if (cutSeen) return;
    cutMs = ms;
    cutPulses = flowPulsesSoFar();
    cutSeen = true;
}

// Every 50 ms, right after the relays are set: the area the open sections covered since the last call, and the litres
// that came through the meter in the same time (the pulses counted so far, zSensors.ino). The time since the last call
// had the sections as they were set then, and the speed between the one the program sent then and the one it sends
// now; so a call that comes late (a page being sent) still gives that time its own width and speed, and its own
// litres. Time below MIN_KMH_FOR_RATE (stopped) or with every section closed counts neither area nor litres: the L/ha
// is the litres over the area of the same moments. A time that began or ended below MIN_KMH_FOR_RATE counts as
// stopped, whole: how much of it was above is not known. Without a flow meter nothing is added up, so a flow meter
// ticked on the page while spraying starts from that moment, not with area that had no litres.
void rateArea()
{
    static uint32_t lastMs = 0, lastPulses = 0;
    static bool started = false;
    static float kmhWas = 0, widthWas = 0;
    const uint32_t now = millis(), pulses = flowPulsesSoFar();
    uint32_t ms = now - lastMs, came = pulses - lastPulses;
    if (cutSeen)
    {
        // The cut-off's timer closed the sections since the last call (rateCutOff): they were open until then, so the
        // time and the litres of this call are those up to there. What came after it, with the sections closed (and
        // open again, if the loop opened them before this call), counts neither area nor litres.
        const uint32_t openMs = cutMs - lastMs, openPulses = cutPulses - lastPulses;
        if (openMs <= ms && openPulses <= came) { ms = openMs; came = openPulses; }
        cutSeen = false;
    }
    lastMs = now;
    lastPulses = pulses;
    const float kmhNow = linkOk ? gpsKmh : 0, widthNow = openWidth(nullptr);
    const float kmh = (kmhWas + kmhNow) / 2, slowest = fminf(kmhWas, kmhNow), width = widthWas;
    kmhWas = kmhNow;
    widthWas = widthNow;
    const bool first = !started;
    started = true;
    if (first || !hasFlow() || slowest < MIN_KMH_FOR_RATE || width <= 0) return;
    areaNow += kmh / 3.6f * (ms / 1000.0f) * width;
    litresNow += came / cfg.pulsesPerLitre;
    openMsNow += ms;
}

void rateTick()
{
    // the open sections' width and nozzles
    uint16_t nozzles = 0;
    const float width = openWidth(&nozzles);
    openWidthM = width;
    openNozzles = nozzles > 255 ? 255 : nozzles;

    // the litres and the area of this second, with those of the second before
    const float areaS = areaNow, litresS = litresNow;
    const uint32_t openMs = openMsNow;
    areaNow = 0;
    litresNow = 0;
    openMsNow = 0;
    const float area = areaS + areaWas, litres = litresS + litresWas;
    areaWas = areaS;
    litresWas = litresS;
    // A "second" that holds much more than a second (the loop was held for a while) is used now, with the second
    // before it, and not kept: as the second before of the next rate it would outweigh the new second, and the rate
    // would go on showing the time the module was held. The same for what a held loop left of the second it began in.
    static uint32_t lastTickMs = 0;
    const uint32_t tickMs = millis(), sinceTick = tickMs - lastTickMs;
    lastTickMs = tickMs;
    if (openMs > RATE_KEEP_MS || sinceTick > RATE_KEEP_MS) areaWas = litresWas = 0;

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
    if (sectionsOn != lastOpen || sectionsMoved) sinceChange = 0;
    else if (sinceChange < 255) sinceChange++;
    lastOpen = sectionsOn;
    sectionsMoved = false;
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
    // seconds before. The pressure the alarm goes by is smoothed (readSensors: a twentieth of the way 20 times a
    // second, so 95 % of a rise after 1.5 s): after the rise of the valves closing it goes over the maximum up to a
    // second and a half later, and this runs at 1 Hz. A shorter look back would leave that rise out.
    // Once the alarm is over the events say it, and the program is told (zPgn.ino sendAlarmMessage). One not told yet
    // (the program away) is kept, and the higher of the two stays if another alarm ends meanwhile.
    const float peak = pressurePeakTake();
    const uint8_t over = alarmHeld[1];                      // seconds over the maximum (bit 1: ALARM_PRESSURE_HIGH)
    if (over == 1)
    {
        highPeak = fmaxf(peak, fmaxf(peakWas[0], peakWas[1]));
        highSinceMs = millis();
        highAgain = false;
    }
    else if (peak > highPeak && (over || (sprayAlarms & ALARM_PRESSURE_HIGH))) highPeak = peak;
    if ((sprayAlarms & ALARM_PRESSURE_HIGH) && !(on & ALARM_PRESSURE_HIGH))
    {
        const unsigned long s = (millis() - highSinceMs) / 1000;
        // The pressure sensor's settings were changed while the alarm was on, and nothing read with the new ones is
        // over the maximum: the change ended the alarm (the sensor unticked, or another range). There is no "it
        // reached" to tell: the reads of before were forgotten, and those of now are not a high pressure.
        if (highAgain && highPeak <= cfg.maxBar) logEvent("high pressure over after %lu s: the pressure sensor's settings were changed", s);
        else
        {
            pressureReached = fmaxf(pressureReached, highPeak);
            logEvent("high pressure over after %lu s: it reached %.1f bar", s, highPeak);
        }
        highAgain = false;
    }
    peakWas[1] = peakWas[0];
    peakWas[0] = peak;
    sprayAlarms = on;
}
