/* zSensorTest.ino - the flow meter test: the pulses counted for litres measured by hand give the pulses per litre.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// A YF-S201 gives about 450 pulses a litre, but its count changes with the flow: a number measured with one nozzle into
// a bucket is not right at the flow of the whole boom. The test counts every pulse the meter gives from Start to Stop,
// sections open or closed (flowPulsesSoFar, zSensors.ino: "Total back to 0" does not change it); the operator measures
// the litres that went through (the tank emptied through the boom and filled again with 20 L cans, or a bucket) and
// types them. The module works out pulses / litres and puts it in use only with "Use this value". Every test saved is
// kept in flash, used or not (FLOW_TESTS_KEPT, the newest first): with its time, pulses, seconds, litres, average
// pressure and the value in use before it, so a value measured is never thrown away (README "Calibrating the flow meter").
// A restart in the middle of a test loses that test: it is counted in memory only.

struct FlowTest
{
    char     at[20];        // when it started, by the page's clock ("2026-12-05 14:30"); "" if the page sent none
    uint32_t pulses;        // the pulses counted from Start to Stop
    uint32_t seconds;       // how long it ran
    float    litres;        // the litres the operator measured
    float    bar;           // the average pressure while it ran; -1 with no pressure sensor reading
    float    pplBefore;     // the pulses per litre in use when it was saved
    uint8_t  used;          // 1: "Use this value" was pressed
};

static FlowTest flowTests[FLOW_TESTS_KEPT];
static uint8_t  flowTestCount = 0;
static float    flowTestUsedPpl = 0;        // the pulses per litre the last "Use this value" put in use; 0: none yet

// The test running, or stopped and waiting for the litres
static bool     ftRunning = false, ftDone = false;
static uint32_t ftStartPulses = 0, ftStartMs = 0;
static uint32_t ftPulses = 0, ftSeconds = 0;            // set at Stop
static float    ftBarSum = 0;
static uint32_t ftBarN = 0;
static char     ftAt[20] = "";

void flowTestLoad()
{
    prefs.begin("flowtest", true);
    const size_t len = prefs.getBytesLength("list");
    flowTestCount = 0;
    if (len > 0 && len % sizeof(FlowTest) == 0 && len <= sizeof(flowTests))
    {
        prefs.getBytes("list", flowTests, len);
        flowTestCount = len / sizeof(FlowTest);
        for (uint8_t i = 0; i < flowTestCount; i++) flowTests[i].at[sizeof(flowTests[i].at) - 1] = 0;
    }
    flowTestUsedPpl = prefs.getFloat("used", 0);
    prefs.end();
}

static void flowTestsSave()
{
    prefs.begin("flowtest", false);
    prefs.putBytes("list", flowTests, flowTestCount * sizeof(FlowTest));
    prefs.putFloat("used", flowTestUsedPpl);
    prefs.end();
}

static void flowTestClear()
{
    ftRunning = ftDone = false;
    ftPulses = ftSeconds = 0;
    ftBarSum = 0;
    ftBarN = 0;
    ftAt[0] = 0;
}

static uint32_t ftPulsesNow() { return ftRunning ? flowPulsesSoFar() - ftStartPulses : ftPulses; }
static uint32_t ftSecondsNow() { return ftRunning ? (millis() - ftStartMs + 500) / 1000 : ftSeconds; }
static float    ftBar() { return ftBarN ? ftBarSum / ftBarN : -1; }

// Once a second, after updateFlow and sensorsTick: the pressure while the test runs. A flow meter unticked on the page
// ends the test (its pin is no longer read as a meter).
void flowTestTick()
{
    if (!ftRunning) return;
    if (!(cfg.sensors & SENSOR_FLOW))
    {
        logEvent("flow meter test cancelled: the flow meter is no longer ticked as fitted");
        flowTestClear();
        return;
    }
    if ((cfg.sensors & SENSOR_PRESSURE) && !pressureUnplugged)
    {
        ftBarSum += pressureBar;
        ftBarN++;
    }
}

// Is the pulses per litre in use the value a flow meter test put there? Kept apart from the list (a test used drops off
// it after ten newer ones). A value typed in the Sensors card afterwards is not a test's: false again (the card sends
// the value with one decimal, so the same value saved again there still counts).
bool flowMeterTested()
{
    return flowTestUsedPpl > 0 && fabsf(cfg.pulsesPerLitre - flowTestUsedPpl) < 0.1f;
}

// For /api/status: the test running or waiting for its litres
String flowTestJson()
{
    String j = "{\"run\":" + String(ftRunning ? "true" : "false") + ",\"done\":" + String(ftDone ? "true" : "false");
    j += ",\"pulses\":" + String(ftPulsesNow()) + ",\"s\":" + String(ftSecondsNow()) + ",\"bar\":" + jsonNum(ftBar(), 2);
    j += ",\"at\":" + jsonStr(ftAt) + ",\"kept\":" + String(flowTestCount) + ",\"tested\":" + String(flowMeterTested() ? "true" : "false") + "}";
    return j;
}

// The tests kept, the newest first
void apiFlowTestsGet()
{
    String j = "{\"tests\":[";
    for (uint8_t i = 0; i < flowTestCount; i++)
    {
        const FlowTest& t = flowTests[i];
        if (i) j += ",";
        j += "{\"at\":" + jsonStr(t.at) + ",\"pulses\":" + String(t.pulses) + ",\"s\":" + String(t.seconds);
        j += ",\"l\":" + String(t.litres, 2) + ",\"ppl\":" + String(t.litres > 0 ? t.pulses / t.litres : 0, 1);
        j += ",\"bar\":" + jsonNum(t.bar, 2) + ",\"before\":" + String(t.pplBefore, 1) + ",\"used\":" + String(t.used ? "true" : "false") + "}";
    }
    sendJson(j + "]}");
}

// do=start (at=the page's clock), stop, cancel, save (litres=, use=1 to put the result in use)
void apiFlowTestPost()
{
    if (!passwordOk()) return;
    const String what = server.arg("do");
    if (what == "start")
    {
        if (!(cfg.sensors & SENSOR_FLOW)) { sendError(400, "the flow meter is not ticked as fitted (Sensors)"); return; }
        if (ftRunning) { sendError(400, "a test is already running"); return; }
        if (ftDone) { sendError(400, "the last test waits for its litres: save it or cancel it first"); return; }
        flowTestClear();
        const String at = server.arg("at");
        if (printable(at, 0, sizeof(ftAt) - 1)) strncpy(ftAt, at.c_str(), sizeof(ftAt) - 1);
        ftAt[sizeof(ftAt) - 1] = 0;
        ftStartPulses = flowPulsesSoFar();
        ftStartMs = millis();
        ftRunning = true;
        logEvent("flow meter test started%s%s", ftAt[0] ? " at " : "", ftAt);
    }
    else if (what == "stop")
    {
        if (!ftRunning) { sendError(400, "no test running"); return; }
        ftPulses = ftPulsesNow();
        ftSeconds = ftSecondsNow();
        ftRunning = false;
        ftDone = true;
        logEvent("flow meter test stopped: %lu pulses in %lu s", (unsigned long)ftPulses, (unsigned long)ftSeconds);
    }
    else if (what == "cancel")
    {
        if (!ftRunning && !ftDone) { sendError(400, "no test to cancel"); return; }
        logEvent("flow meter test cancelled: %lu pulses in %lu s not kept", (unsigned long)ftPulsesNow(), (unsigned long)ftSecondsNow());
        flowTestClear();
    }
    else if (what == "save")
    {
        if (!ftDone) { sendError(400, "no test to save: start one and stop it first"); return; }
        float litres;
        if (!argFloat("litres", 0.1f, 10000, litres)) { sendError(400, "litres measured: 0.1 to 10000"); return; }
        if (ftPulses == 0) { sendError(400, "the meter counted no pulses: is it wired, and did the liquid go through it?"); return; }
        const float ppl = ftPulses / litres;
        if (!(ppl > 1 && ppl < 100000)) { sendError(400, "that gives under 1 or over 100000 pulses per litre: check the litres"); return; }
        const bool use = server.arg("use") == "1";

        FlowTest t = {};
        strncpy(t.at, ftAt, sizeof(t.at) - 1);
        t.pulses = ftPulses;
        t.seconds = ftSeconds;
        t.litres = litres;
        t.bar = ftBar();
        t.pplBefore = cfg.pulsesPerLitre;
        t.used = use ? 1 : 0;
        if (flowTestCount < FLOW_TESTS_KEPT) flowTestCount++;
        for (uint8_t i = flowTestCount - 1; i > 0; i--) flowTests[i] = flowTests[i - 1];   // the oldest drops off the end
        flowTests[0] = t;
        if (use) flowTestUsedPpl = ppl;
        flowTestsSave();

        if (use)
        {
            flowCalibSet(ppl);                              // the pulses so far with the value they came under
            settingsSave();
        }
        // short: a line of the events holds 95 characters with its time (the seconds and the pressure are in the list of tests)
        logEvent("flow meter test: %lu pulses / %.2f L = %.1f pulses/L, %s (was %.1f)", (unsigned long)t.pulses, litres, ppl,
                 use ? "now in use" : "not used", t.pplBefore);
        flowTestClear();
        sendJson("{\"ok\":true,\"ppl\":" + String(ppl, 1) + ",\"used\":" + String(use ? "true" : "false") + "}");
        return;
    }
    else { sendError(400, "do: start, stop, cancel or save"); return; }
    sendJson("{\"ok\":true,\"ft\":" + flowTestJson() + "}");
}
