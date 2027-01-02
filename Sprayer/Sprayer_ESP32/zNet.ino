/* zNet.ino - Wi-Fi (own network + the tractor's network), the web page and its API, program update.
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   Same pattern as the XIAO program of the AiO v4.5 boards (Firmware/v4.5_AiO_WEB/v4.5_XIAO_ESP32).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Own network "Sprayer-xxxx" at 192.168.4.1 (apIp(): 192.168.40.1 when the tractor network is 192.168.4.x), always on
// (a phone that joins it gets the page by itself).
// Tractor network (the router AgOpenWeb's tablet uses): joined with a fixed IP <subnet>.123 (the last number
// can be changed on the page, for a second module), which is where the program looks for the machine module.
// Changes on the page need the own network's password.
//
// GET  /              the page                       GET  /api/status    everything the page shows
// GET  /api/settings  Wi-Fi + sensors + calibration  POST /api/wifi      Wi-Fi settings + subnet, then restart
// POST /api/calib     sensors fitted + calibration   POST /api/total     total litres back to 0
// POST /api/spray     target rate, nozzles, pressure limits, flow tolerance
// GET  /api/scan      the Wi-Fi networks around      POST /api/restart
// POST /api/update    a new program (.bin), then restart

static bool updateAuth = false;

// The module's fixed IP on the tractor network
IPAddress moduleIp() { return IPAddress(cfg.subnet[0], cfg.subnet[1], cfg.subnet[2], cfg.ipLast); }

// ==== shared "wifi-why": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// Why the tractor's Wi-Fi was not joined: the reason of the last "disconnected" the Wi-Fi driver gave (set in its own task)
static volatile uint8_t staReason = 0;

static void onStaEvent(WiFiEvent_t event, WiFiEventInfo_t info)
{
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) staReason = info.wifi_sta_disconnected.reason;
    else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) staReason = 0;
}

// That reason in words, for the page and the log ("" while joined, or nothing known yet)
static const char* staWhy()
{
    const uint8_t r = staReason;
    if (!cfg.staOn || staUp() || !r) return "";
    if (r == WIFI_REASON_NO_AP_FOUND || r == 212) return "no network of that name in range";   // 212: IDF 5, too weak
    // 210, 211 (IDF 5): the name was heard, but with another kind of security than what was typed asks for
    if (r == 210 || r == 211)
        return cfg.staPass.length() ? "that network takes no password, or another kind" : "that network asks for a password";
    if (r == WIFI_REASON_AUTH_FAIL || r == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT || r == WIFI_REASON_HANDSHAKE_TIMEOUT)
        return "the password looks wrong";
    if (r == WIFI_REASON_BEACON_TIMEOUT) return "the signal was lost";
    return "the network did not let it in";
}

// At 1 Hz (wifiWatch): the reason in the log when it changes
static void staWhyTick()
{
    static const char* told = "";
    const char* why = staWhy();
    if (why == told) return;
    told = why;
    if (*why) logEvent("tractor network '%s' not joined: %s", cfg.staSsid.c_str(), why);
}

// At 1 Hz (wifiWatch): not joined for STA_RETRY_MS, tried again. The core joins again by itself after most failures (STA.cpp,
// _is_staReconnectableReason), not after every one: refused (202, a weak signal does it too) or heard too weak or with another
// security (210 to 212), it tries no more, and the module stayed off the network until it was started again. Not in the middle
// of the page's search, nor joined and waiting for its address (idle): it would be dropped. With a try under way it
// changes nothing.
#define STA_RETRY_MS 30000UL
static void staRetry()
{
    static uint32_t sinceMs = 0;
    const uint32_t now = millis();
    if (!cfg.staOn || !cfg.staSsid.length() || staUp()) { sinceMs = now; return; }
    if (now - sinceMs < STA_RETRY_MS || WiFi.scanComplete() == WIFI_SCAN_RUNNING || WiFi.status() == WL_IDLE_STATUS) return;
    sinceMs = now;
    WiFi.reconnect();
}
// ==== end shared "wifi-why"

// ---------------------------------------------------------------- Wi-Fi
void wifiStart()
{
    WiFi.persistent(false);
    WiFi.setHostname(cfg.host.c_str());
    const bool sta = cfg.staOn && cfg.staSsid.length() > 0;
    WiFi.mode(sta ? WIFI_AP_STA : WIFI_AP);
    WiFi.softAPConfig(apIp(), apIp(), IPAddress(255, 255, 255, 0));
    WiFi.softAP(cfg.apSsid.c_str(), cfg.apPass.c_str());
    if (sta)
    {
        const IPAddress gw(cfg.subnet[0], cfg.subnet[1], cfg.subnet[2], 1);
        WiFi.config(moduleIp(), gw, IPAddress(255, 255, 255, 0), gw);
        WiFi.setAutoReconnect(true);
        WiFi.onEvent(onStaEvent);                           // why it was not joined (staWhy)
        WiFi.begin(cfg.staSsid.c_str(), cfg.staPass.c_str());
    }
    dns.setErrorReplyCode(DNSReplyCode::NoError);
    dns.start(53, "*", WiFi.softAPIP());                    // every name -> this page (captive page)
    if (MDNS.begin(cfg.host.c_str()))
    {
        MDNS.setInstanceName(cfg.apSsid);                   // the name in AgOpenWeb's list: the own network's, unique to this module
        MDNS.addService("http", "tcp", 80);                 // the page, for the AgOpenWeb fork's "Search the network"
        MDNS.addService("aowcard", "tcp", 80);              // the official AgOpenWeb add-on card announcement (Docs/ADD_ON_CARDS.md)
        MDNS.addServiceTxt("aowcard", "tcp", "v", "1");     //   TXT v=1 is required, path says where the page is
        MDNS.addServiceTxt("aowcard", "tcp", "path", "/");
    }
    logEvent("own network '%s' at %s%s", cfg.apSsid.c_str(), apIp().toString().c_str(), sta ? ", joining the tractor network" : ", tractor network not set");
}

// At 1 Hz: say when the tractor network comes and goes
void wifiWatch()
{
    staWhyTick();
    staRetry();
    const bool up = staUp();
    if (up == staWasUp) return;
    staWasUp = up;
    if (up) logEvent("joined '%s', IP %s, %d dBm", cfg.staSsid.c_str(), WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
    else if (cfg.staOn) logEvent("lost the tractor network '%s'", cfg.staSsid.c_str());
}

// ==== shared "web-helpers": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// ---------------------------------------------------------------- web helpers
static void sendJson(const String& body, int code = 200)
{
    server.sendHeader("Cache-Control", "no-store");
    server.send(code, "application/json", body);
}

static void sendError(int code, const char* msg)
{
    sendJson(String("{\"ok\":false,\"error\":\"") + msg + "\"}", code);
}

static bool passwordOk()
{
    if (server.arg("pw") == cfg.apPass) return true;
    sendError(403, "wrong password");
    return false;
}

static String jsonStr(const String& s)
{
    String o = "\"";
    for (size_t i = 0; i < s.length(); i++)
    {
        const char c = s[i];
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if ((uint8_t)c < 0x20) o += ' ';
        else o += c;
    }
    return o + "\"";
}

// Sections 1-64 as hex digits for the page, section 1 = the lowest bit ("7ffff" = sections 1-19)
static String jsonHex(uint64_t v)
{
    char b[20];
    if (v >> 32) snprintf(b, sizeof(b), "\"%lx%08lx\"", (unsigned long)(v >> 32), (unsigned long)(v & 0xFFFFFFFF));
    else snprintf(b, sizeof(b), "\"%lx\"", (unsigned long)v);
    return String(b);
}
// ==== end shared "web-helpers"

// A number for the JSON with d decimals; -1 for "none" (a NaN would break the JSON)
static String jsonNum(float v, uint8_t d)
{
    return isfinite(v) && v >= 0 ? String(v, (unsigned int)d) : String("-1");
}

// A number lo..hi in the request (digits and one dot), else false
static bool argFloat(const char* name, float lo, float hi, float& out)
{
    const String a = server.arg(name);
    if (a.length() < 1 || a.length() > 8) return false;
    uint8_t dots = 0, digits = 0;
    for (size_t i = 0; i < a.length(); i++)
    {
        if (a[i] == '.') { if (++dots > 1) return false; }
        else if (a[i] < '0' || a[i] > '9') return false;
        else digits++;
    }
    if (!digits) return false;                              // "." alone read as 0
    out = a.toFloat();
    return out >= lo && out <= hi;
}

// ==== shared "request-helpers": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// A whole number lo..hi in the request (only digits), else false
static bool argNumber(const char* name, long lo, long hi, long& out)
{
    const String a = server.arg(name);
    if (a.length() < 1 || a.length() > 5) return false;
    for (size_t i = 0; i < a.length(); i++) if (a[i] < '0' || a[i] > '9') return false;
    out = a.toInt();
    return out >= lo && out <= hi;
}

// A name for http://<name>.local/: 1-24 letters, digits and '-', not at the start or the end (no space)
static bool hostName(const String& s)
{
    if (s.length() < 1 || s.length() > 24 || s[0] == '-' || s[s.length() - 1] == '-') return false;
    for (size_t i = 0; i < s.length(); i++) if (!isalnum((unsigned char)s[i]) && s[i] != '-') return false;
    return true;
}

static bool printable(const String& s, size_t lo, size_t hi)
{
    if (s.length() < lo || s.length() > hi) return false;
    for (size_t i = 0; i < s.length(); i++) if ((uint8_t)s[i] < 0x20 || (uint8_t)s[i] > 0x7E) return false;
    return true;
}

// Requests on the own network for any other host name (phones checking for internet) go to the page
static bool captiveRedirect()
{
    if (!(server.client().localIP() == WiFi.softAPIP())) return false;
    String h = server.hostHeader();
    h.toLowerCase();
    const String own = apIp().toString();
    if (h.length() == 0 || h == own || h == cfg.host + ".local") return false;
    server.sendHeader("Location", String("http://") + own + "/", true);
    server.send(302, "text/plain", "");
    return true;
}
// ==== end shared "request-helpers"

// ---------------------------------------------------------------- web answers
static void apiStatus()
{
    const uint32_t now = millis();
    String j;
    j.reserve(2000);
    // one text in the program image: the page (before it installs a .bin) and build.py (firmware.json) find in it
    // which program, version and build a .bin is, and the board in the line below; keep both as they are
    j += "{\"fw\":\"" FW_NAME "\",\"ver\":\"" FW_VERSION "\",\"built\":\"" __DATE__ " " __TIME__ "\"";
    j += ",\"board\":\"" BOARD_NAME "\"";
    j += ",\"kind\":\"Sprayer\"";                     // which implement the module drives (the seed drill's says "Seeder")
    j += ",\"up\":" + String(now / 1000) + ",\"heap\":" + String(ESP.getFreeHeap());
    j += ",\"start\":" + jsonStr(startWhy) + ",\"startBad\":" + String(startUnexpected ? "true" : "false");
    j += ",\"startCode\":" + String(startCode);      // the chip's own reset code (9, 16: the "other" watchdog's moment)
    // what the module was doing before a start nobody asked for (lastRunRead), null when there is nothing to say
    if (beforeKept)
    {
        const LastRun& b = lastRunBefore;
        j += ",\"before\":{\"up\":" + String(b.upS) + ",\"at\":" + jsonStr(STEP_NAME[b.step]);
        j += ",\"flowPerS\":" + String(b.pulsesLastS) + ",\"flowAfter\":" + String(b.isr - b.isrAtPass);
        const long us = flowAfterUs(b);                 // ms from the loop's last pass to the last of those pulses
        j += ",\"flowAfterMs\":" + (us < 0 ? String("null") : String(us / 1000.0f, 1));
        j += ",\"heapMin\":" + String(b.heapMin) + ",\"rssi\":" + String(b.rssi) + ",\"apCl\":" + String(b.apClients);
        j += ",\"relays\":" + String(b.relays) + ",\"alarms\":" + String(b.alarms);
        j += ",\"task0\":" + jsonStr(b.task0) + ",\"task1\":" + jsonStr(b.task1);   // the task watchdog's, "" none
        // ms from the last relay change to the loop's last pass, and from that pass to core 0's last idle moment
        j += ",\"relaysMs\":" + (b.relayMs ? String(relaysBeforePass(b)) : String("null"));
        j += ",\"core0Ms\":" + (b.core0Ms ? String(core0FromPass(b)) : String("null")) + "}";
    }
    else j += ",\"before\":null";
    // the crash record the chip keeps in flash (crashRead), null when there is none
    if (crash.state == CRASH_NONE) j += ",\"crash\":null";
    else
    {
        j += ",\"crash\":{\"new\":" + String(crash.isNew ? "true" : "false");
        if (crash.state == CRASH_DAMAGED) j += ",\"damaged\":true}";
        else
        {
            char pc[12];
            snprintf(pc, sizeof(pc), "0x%08lx", (unsigned long)crash.pc);
            String bt;
            for (uint8_t i = 0; i < crash.depth; i++)
            {
                char a[12];
                snprintf(a, sizeof(a), "0x%08lx", (unsigned long)crash.bt[i]);
                if (i) bt += ' ';
                bt += a;
            }
            j += ",\"damaged\":false,\"task\":" + jsonStr(crash.task) + ",\"why\":" + jsonStr(crash.why);
            j += ",\"pc\":\"" + String(pc) + "\",\"bt\":\"" + bt + "\",\"prog\":" + jsonStr(crash.prog);
            j += ",\"same\":" + String(crash.same ? "true" : "false") + "}";
        }
    }
    j += ",\"name\":" + jsonStr(moduleName());

    j += ",\"wifi\":{\"ap\":" + jsonStr(cfg.apSsid) + ",\"apIp\":" + jsonStr(apIp().toString()) + ",\"apCl\":" + String(WiFi.softAPgetStationNum());
    j += ",\"staOn\":" + String(cfg.staOn ? "true" : "false") + ",\"sta\":" + jsonStr(cfg.staSsid);
    j += ",\"up\":" + String(staUp() ? "true" : "false");
    j += ",\"ip\":" + jsonStr(staUp() ? moduleIp().toString() : String("")) + ",\"ipLast\":" + String(cfg.ipLast);
    j += ",\"rssi\":" + String(staUp() ? WiFi.RSSI() : 0) + ",\"host\":" + jsonStr(cfg.host) + ",\"why\":" + jsonStr(staWhy());
    j += ",\"subnet\":\"" + String(cfg.subnet[0]) + "." + String(cfg.subnet[1]) + "." + String(cfg.subnet[2]) + "\"}";

    j += ",\"aog\":{\"link\":" + String(linkOk ? "true" : "false") + ",\"via\":" + jsonStr(viaGateway ? gatewayIp().toString() : String(""));
    j += ",\"ago239\":" + String(have239 ? (long)((now - last239Ms) / 1000) : -1);
    j += ",\"agoHello\":" + String(haveHello ? (long)((now - lastHelloMs) / 1000) : -1);
    j += ",\"kmh\":" + String(gpsKmh, 1) + ",\"hyd\":" + String(hydLift) + ",\"tram\":" + String(tramline);
    j += ",\"geo\":" + String(geoStop) + ",\"uturn\":" + String(uTurn) + ",\"req\":" + jsonHex(sectionsReq);
    j += ",\"secTop\":" + String(secTop) + ",\"ago229\":" + String(have229 ? (long)((now - last229Ms) / 1000) : -1);
    j += ",\"n239\":" + String(count239) + ",\"n229\":" + String(count229);
    j += ",\"nHello\":" + String(countHello) + ",\"crcErr\":" + String(countCrcErr) + ",\"beside\":" + String(countBeside);
    j += ",\"invert\":" + String(cfg.invertOutputs) + ",\"hydEn\":" + String(cfg.hydEnable);
    j += ",\"raise\":" + String(cfg.raiseTime) + ",\"lower\":" + String(cfg.lowerTime) + "}";

    j += ",\"out\":{\"bits\":" + String(relayBits | rcRelayBits()) + ",\"on\":" + jsonHex(sectionsOn) + ",\"noRelay\":" + jsonHex(noRelay);
    j += ",\"onHigh\":" + String(RELAY_ON_HIGH ? "true" : "false") + ",\"fn\":[";
    for (uint8_t i = 0; i < NUM_RELAYS; i++) { if (i) j += ","; j += String(relayFn(i)); }
    j += "]}";
    j += ",\"peers\":" + peersJson();             // the other modules heard (zPgnPeers.ino)

    j += ",\"spr\":{\"bar\":" + String(pressureBar, 2) + ",\"lpm\":" + String(flowLpm, 2) + ",\"total\":" + String(totalLitres, 1);
    j += ",\"master\":" + String(masterOn ? "true" : "false") + ",\"volts\":" + String(sensorVolts, 2) + ",\"pulses\":" + String(totalPulses);
    j += ",\"unplugged\":" + String(pressureUnplugged ? "true" : "false");
    j += ",\"noise\":" + String(flowNoiseTotal);        // edges on the flow wire left out as noise (zSensors.ino)
    // the highest pressure read (pressurePeakTick), how long ago, and whether a section was open then
    float peakBar;
    uint32_t peakAtMs;
    bool peakOpen;
    pressurePeakRead(&peakBar, &peakAtMs, &peakOpen);
    // millis() again: the timer task may have set a time after this function's "now", and now - that would wrap
    j += ",\"peak\":" + String(peakBar, 2) + ",\"peakAgo\":" + String((millis() - peakAtMs) / 1000);
    j += ",\"peakOpen\":" + String(peakOpen ? "true" : "false") + "}";

    j += ",\"cal\":{\"sensors\":" + String(cfg.sensors) + ",\"ppl\":" + String(cfg.pulsesPerLitre, 1) + ",\"pmax\":" + String(cfg.pressureMaxBar, 1) + ",\"pdiv\":" + String(cfg.pressureDivider, 3) + "}";
    j += ",\"ft\":" + flowTestJson();          // the flow meter test (zSensorTest.ino)

    // the rate and the alarms (zRate.ino; -1 = none), the spraying settings, the tool's sections (PGN 235)
    j += ",\"rate\":{\"lha\":" + jsonNum(rateLha, 1) + ",\"target\":" + jsonNum(cfg.targetRate, 0);
    j += ",\"needBar\":" + jsonNum(needBar, 2) + ",\"hintKmh\":" + jsonNum(hintKmh, 1);
    j += ",\"width\":" + String(openWidthM, 2) + ",\"nozzles\":" + String(openNozzles) + ",\"expected\":" + jsonNum(expectedLpm, 2);
    j += ",\"alarms\":" + String(sprayAlarms) + ",\"minBar\":" + String(cfg.minBar, 1) + ",\"maxBar\":" + String(cfg.maxBar, 1) + "}";
    // rate control (zRateControl.ino): its settings, what it is doing (RC_*), the rate against the target as it sees it
    // (%), the valve's relays now (1 raising, -1 lowering), and the pulses given since the start
    j += ",\"rc\":{\"on\":" + String(cfg.rcOn) + ",\"up\":" + String(cfg.rcUp) + ",\"down\":" + String(cfg.rcDown) + ",\"by\":" + String(cfg.rcBy);
    j += ",\"state\":" + String(rcState) + ",\"why\":" + jsonStr(rcState == RC_WAIT ? rcWhy : "") + ",\"err\":" + String(rcError, 1);
    j += ",\"dir\":" + String(rcMoving()) + ",\"pulses\":" + String(rcPulses) + ",\"upMs\":" + String(rcUpMs) + ",\"downMs\":" + String(rcDownMs) + "}";
    j += ",\"tool\":{\"n\":" + String(cfg.toolSections) + ",\"n235\":" + String(count235) + ",\"cm\":[";
    for (uint8_t i = 0; i < MAX_TOOL_SECTIONS && i < cfg.toolSections; i++) { if (i) j += ","; j += String(cfg.sectionCm[i]); }
    j += "]}";

    // ==== shared "status-log": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
    j += ",\"log\":[";
    bool first = true;
    for (uint8_t k = 0; k < 12; k++)
    {
        const char* line = eventLog[(eventNext + k) % EVENT_LINES];
        if (!line[0]) continue;
        if (!first) j += ",";
        first = false;
        j += jsonStr(line);
    }
    j += "]}";
    sendJson(j);
    // ==== end shared "status-log"
}

static void apiSettingsGet()
{
    String j = "{\"apSsid\":" + jsonStr(cfg.apSsid) + ",\"staOn\":" + String(cfg.staOn ? "true" : "false");
    j += ",\"staSsid\":" + jsonStr(cfg.staSsid) + ",\"staPassSet\":" + String(cfg.staPass.length() ? "true" : "false");
    j += ",\"host\":" + jsonStr(cfg.host) + ",\"sensors\":" + String(cfg.sensors) + ",\"ppl\":" + String(cfg.pulsesPerLitre, 1);
    j += ",\"ipLast\":" + String(cfg.ipLast);
    j += ",\"subnet\":\"" + String(cfg.subnet[0]) + "." + String(cfg.subnet[1]) + "." + String(cfg.subnet[2]) + "\"";
    j += ",\"pmax\":" + String(cfg.pressureMaxBar, 1) + ",\"pdiv\":" + String(cfg.pressureDivider, 3);
    j += ",\"rate\":" + String(cfg.targetRate, 0) + ",\"nzSp\":" + String(cfg.nozzleSpacing, 2) + ",\"nzFl\":" + String(cfg.nozzleFlow, 2);
    j += ",\"nzBar\":" + String(cfg.nozzleBar, 1) + ",\"pLow\":" + String(cfg.minBar, 1) + ",\"pHigh\":" + String(cfg.maxBar, 1);
    j += ",\"fTol\":" + String(cfg.flowTolerance);
    j += ",\"rcOn\":" + String(cfg.rcOn) + ",\"rcUp\":" + String(cfg.rcUp) + ",\"rcDown\":" + String(cfg.rcDown) + ",\"rcBy\":" + String(cfg.rcBy);
    j += ",\"rcBand\":" + String(cfg.rcBand) + ",\"rcGain\":" + String(cfg.rcGain) + ",\"rcTravel\":" + String(cfg.rcTravel, 1);
    j += ",\"relays\":" + String(NUM_RELAYS) + ",\"valvePins\":[";         // what the valve can be on (the page's two lists)
#if NUM_VALVE_PINS > 0
    for (uint8_t i = 0; i < NUM_VALVE_PINS; i++) j += String(i ? "," : "") + String(VALVE_PIN[i]);
#endif
    j += "]}";
    sendJson(j);
}

// ==== shared "network-settings-post": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// "192.168.1" -> the three numbers; false when it is not three numbers 0-255
static bool parseSubnet(const String& text, uint8_t out[3])
{
    int part = 0, value = -1;
    for (size_t i = 0; i <= text.length(); i++)
    {
        const char c = i < text.length() ? text[i] : '.';
        if (c >= '0' && c <= '9') { value = (value < 0 ? 0 : value * 10) + (c - '0'); if (value > 255) return false; }
        else if (c == '.') { if (value < 0 || part == 3) return false; out[part++] = value; value = -1; }
        else return false;
    }
    return part == 3;
}

// A subnet a module can be on: not one that starts with 0, 127 (the device itself) or 224 and above (not for devices).
// Saved, the module started at an address nothing reaches, and only its own network's page could put it right.
static bool subnetUsable(const uint8_t s[3])
{
    return s[0] != 0 && s[0] != 127 && s[0] < 224;
}

// A Wi-Fi network's name as its router gives it: 1 to 32 bytes with no control characters. Letters with accents and
// other alphabets (UTF-8) are taken as they are: a name picked from the list of networks heard was refused.
static bool networkName(const String& s)
{
    if (s.length() < 1 || s.length() > 32) return false;
    for (size_t i = 0; i < s.length(); i++) if ((uint8_t)s[i] < 0x20 || (uint8_t)s[i] == 0x7F) return false;
    return true;
}

static void apiWifiPost()
{
    if (!passwordOk()) return;
    Settings s = cfg;
    s.apSsid = server.arg("apSsid");
    if (!printable(s.apSsid, 1, 32)) { sendError(400, "own network name: 1 to 32 characters"); return; }
    const String apPass = server.arg("apPass");
    if (apPass.length() && !printable(apPass, 8, 63)) { sendError(400, "own network password: 8 to 63 characters"); return; }
    if (apPass.length()) s.apPass = apPass;
    s.staOn = server.arg("staOn") == "1";
    s.staSsid = server.arg("staSsid");
    if (s.staOn && !networkName(s.staSsid)) { sendError(400, "tractor network name: 1 to 32 characters (a letter with an accent counts as 2)"); return; }
    const String staPass = server.arg("staPass");
    if (staPass.length() && !printable(staPass, 8, 63)) { sendError(400, "tractor network password: 8 to 63 characters"); return; }
    if (staPass.length() || s.staSsid != cfg.staSsid) s.staPass = staPass;
    s.host = server.arg("host");
    if (!hostName(s.host)) { sendError(400, "name: 1 to 24 letters, digits or -, no spaces"); return; }
    if (!parseSubnet(server.arg("subnet"), s.subnet) || !subnetUsable(s.subnet))
    {
        sendError(400, "subnet: three numbers, like 192.168.1 (the first 1 to 223, not 127)");
        return;
    }
    long ipLast = cfg.ipLast;
    if (server.hasArg("ipLast") && !argNumber("ipLast", 2, 254, ipLast)) { sendError(400, "module IP last number: 2 to 254"); return; }
    // .126 is the AiO steer module and .130 an AiO board on an implement: two devices at one address lose each other
    if (ipLast == 126 || ipLast == 130) { sendError(400, "module IP last number: 126 and 130 are the AiO boards' own"); return; }
    s.ipLast = ipLast;
    const Settings was = cfg;
    cfg = s;
    if (!settingsSave())                                    // the old ones again, in flash too: never a new name with an old password
    {
        cfg = was;
        sendError(500, settingsSave() ? "not saved: the module's memory did not take it. Save again"
                                      : "not saved whole: the module's memory is failing. Save again before it is switched off");
        return;
    }
    logEvent("network settings saved from the page, restarting");
    sendJson("{\"ok\":true,\"restart\":true}");
    restartAtMs = millis() + 500;
}

// GET /api/scan: the Wi-Fi networks the module hears, as on the XIAO page. The first call starts a search in the
// background and answers {"busy":true}; the page asks again until the list comes: {"busy":false,"list":[{"s":name,
// "r":dBm,"c":channel,"open":true|false}]}, strongest first, each name once. No password: it changes nothing.
static int8_t scanState = -2;             // -2 not started, -1 running

static void apiScan()
{
    const int16_t n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) { sendJson("{\"busy\":true}"); return; }
    if (n >= 0 && scanState == -1)
    {
        String j = "{\"busy\":false,\"list\":[";
        bool first = true;
        for (int i = 0; i < n; i++)
        {
            const String ssid = WiFi.SSID(i);
            if (ssid.length() == 0) continue;
            bool dup = false;
            for (int k = 0; k < i; k++) if (WiFi.SSID(k) == ssid) dup = true;   // strongest first (sorted)
            if (dup) continue;
            if (!first) j += ',';
            first = false;
            j += "{\"s\":" + jsonStr(ssid) + ",\"r\":" + String((int)WiFi.RSSI(i)) + ",\"c\":" + String((int)WiFi.channel(i)) +
                 ",\"open\":" + String(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
        }
        j += "]}";
        WiFi.scanDelete();
        scanState = -2;
        sendJson(j);
        return;
    }
    WiFi.scanNetworks(true);              // in the background; the page asks again
    scanState = -1;
    sendJson("{\"busy\":true}");
}
// ==== end shared "network-settings-post"

// The cards below: a page sends only what was changed on it, so one left open with older values does not put them back
// over those saved meanwhile (the maximum pressure, the automatic control, a flow meter test's pulses per litre). What
// does not come stays as it is.
static bool optNumber(const char* name, long lo, long hi, long& out) { return !server.hasArg(name) || argNumber(name, lo, hi, out); }
static bool optFloat(const char* name, float lo, float hi, float& out) { return !server.hasArg(name) || argFloat(name, lo, hi, out); }

// The Sensors card
static void apiCalibPost()
{
    if (!passwordOk()) return;
    const float ppl = server.hasArg("ppl") ? server.arg("ppl").toFloat() : cfg.pulsesPerLitre;
    const float pmax = server.hasArg("pmax") ? server.arg("pmax").toFloat() : cfg.pressureMaxBar;
    const float pdiv = server.hasArg("pdiv") ? server.arg("pdiv").toFloat() : cfg.pressureDivider;
    long sensors = cfg.sensors;
    if (!optNumber("sensors", 0, SENSOR_PRESSURE | SENSOR_FLOW, sensors)) { sendError(400, "sensors: 0 to 3"); return; }
    if (!(ppl > 1 && ppl < 100000)) { sendError(400, "pulses per litre: 1 to 100000"); return; }
    if (!(pmax > 0.5f && pmax < 100)) { sendError(400, "sensor range: 0.5 to 100 bar"); return; }
    if (!(pdiv > 0.1f && pdiv <= 1)) { sendError(400, "divider: 0.1 to 1"); return; }
    if (ppl != cfg.pulsesPerLitre)
    {
        if (flowTestRunning()) { sendError(400, "a flow meter test is running: stop or cancel it before changing the pulses per litre"); return; }
        flowTestValueTyped();                               // from here on the value is not a flow meter test's
    }
    flowCalibSet(ppl);                                      // the pulses so far with the value they came under
    const bool pressureChanged = pmax != cfg.pressureMaxBar || pdiv != cfg.pressureDivider || ((sensors ^ cfg.sensors) & SENSOR_PRESSURE);
    cfg.sensors = sensors;
    cfg.pressureMaxBar = pmax;
    cfg.pressureDivider = pdiv;
    if (pressureChanged) pressureCalibChanged();            // no pressure of the old calibration is kept beside the new
    const bool kept = settingsSave();
    static const char* const FITTED[] = { "no sensors", "pressure sensor", "flow meter", "pressure sensor + flow meter" };
    logEvent("%s: %s, %.1f pulses/L, %.1f bar sensor, divider %.3f", kept ? "saved" : "in use", FITTED[cfg.sensors], ppl, pmax, pdiv);
    if (!kept) { sendError(500, "in use, but the module's memory did not keep it: save it again"); return; }
    sendJson("{\"ok\":true}");
}

// The spraying settings (Settings tab): target rate, nozzles, pressure limits, flow tolerance
static void apiSprayPost()
{
    if (!passwordOk()) return;
    float rate = cfg.targetRate, nzSp = cfg.nozzleSpacing, nzFl = cfg.nozzleFlow, nzBar = cfg.nozzleBar, pLow = cfg.minBar, pHigh = cfg.maxBar,
          fTol = cfg.flowTolerance;
    if (!optFloat("rate", 0, 2000, rate))     { sendError(400, "target rate: 0 to 2000 L/ha"); return; }
    if (!optFloat("nzSp", 0, 5, nzSp))        { sendError(400, "nozzle spacing: 0 to 5 m"); return; }
    if (!optFloat("nzFl", 0, 50, nzFl))       { sendError(400, "nozzle flow: 0 to 50 L/min"); return; }
    if (!optFloat("nzBar", 0.1f, 50, nzBar))  { sendError(400, "chart pressure: 0.1 to 50 bar"); return; }
    if (!optFloat("pLow", 0, 50, pLow))       { sendError(400, "minimum pressure: 0 to 50 bar"); return; }
    if (!optFloat("pHigh", 0, 50, pHigh))     { sendError(400, "maximum pressure: 0 to 50 bar"); return; }
    if (pHigh > 0 && pLow >= pHigh)           { sendError(400, "the minimum pressure must be below the maximum"); return; }
    if (!optFloat("fTol", 1, 100, fTol))      { sendError(400, "flow tolerance: 1 to 100 %"); return; }
    cfg.targetRate = rate;
    cfg.nozzleSpacing = nzSp;
    cfg.nozzleFlow = nzFl;
    cfg.nozzleBar = nzBar;
    cfg.minBar = pLow;
    cfg.maxBar = pHigh;
    cfg.flowTolerance = (uint8_t)lroundf(fTol);
    rcFlowChanged();
    const bool kept = settingsSave();
    logEvent("%s: target %.0f L/ha, nozzles every %.2f m, %.2f L/min at %.1f bar, %.1f-%.1f bar, flow +-%u %%",
             kept ? "saved" : "in use", rate, nzSp, nzFl, nzBar, pLow, pHigh, cfg.flowTolerance);
    if (!kept) { sendError(500, "in use, but the module's memory did not keep it: save it again"); return; }
    sendJson("{\"ok\":true}");
}

static void apiTotalPost()
{
    if (!passwordOk()) return;
    const bool kept = totalReset();
    logEvent(kept ? "total set to 0 from the page" : "total set to 0 from the page, but the module's memory did not take it: a restart brings the old one back");
    if (!kept) { sendError(500, "set to 0, but the module's memory did not take it: press it again"); return; }
    sendJson("{\"ok\":true}");
}

// Rate control (Settings tab): the regulating valve's two relays, what the control follows, and on or off.
// On is refused without what it needs, so it never sits there doing nothing with no word about it.
static void apiRcPost()
{
    if (!passwordOk()) return;
    long on = cfg.rcOn, up = cfg.rcUp, down = cfg.rcDown, by = cfg.rcBy, band = cfg.rcBand, gain = cfg.rcGain;
    float travel = cfg.rcTravel;
    if (!optNumber("on", 0, 1, on))            { sendError(400, "automatic: 0 or 1"); return; }
    if (!optNumber("up", 0, RC_OUTPUTS, up) || !optNumber("down", 0, RC_OUTPUTS, down))
                                               { sendError(400, "the valve: two outputs of this board, or none and none for no valve"); return; }
    if (!up != !down || (up && up == down))    { sendError(400, "the valve needs two different outputs (none and none: no valve)"); return; }
    if (!rcOutputsOk((uint8_t)up, (uint8_t)down)) { sendError(400, "the valve goes on two relays or on the two valve pins, not one of each"); return; }
    if (!optNumber("by", 0, RC_BY_PRESSURE, by)) { sendError(400, "follows: 0 the flow meter, 1 the pressure"); return; }
    if (!optNumber("band", 1, 20, band))       { sendError(400, "hold within: 1 to 20 %"); return; }
    if (!optNumber("gain", 1, 10, gain))       { sendError(400, "response: 1 to 10"); return; }
    if (!optFloat("travel", 2, 60, travel))    { sendError(400, "valve travel: 2 to 60 s"); return; }
    if (on && !up)                             { sendError(400, "automatic needs the valve's two outputs"); return; }
    if (on && cfg.targetRate <= 0)             { sendError(400, "automatic needs a target rate (Spraying card)"); return; }
    if (on && by == RC_BY_FLOW && !(cfg.sensors & SENSOR_FLOW))
                                               { sendError(400, "following the flow meter needs it ticked (Sensors card)"); return; }
    if (on && by == RC_BY_PRESSURE && !((cfg.sensors & SENSOR_PRESSURE) && cfg.nozzleFlow > 0 && cfg.nozzleSpacing > 0))
                                               { sendError(400, "following the pressure needs the sensor and the nozzle values"); return; }
    rcStop();                                               // before the relays change hands
    cfg.rcWrong = 0;                                        // saved again: a stop for the wrong way is over
    cfg.rcOn = (uint8_t)on;
    cfg.rcUp = (uint8_t)up;
    cfg.rcDown = (uint8_t)down;
    cfg.rcBy = (uint8_t)by;
    cfg.rcBand = (uint8_t)band;
    cfg.rcGain = (uint8_t)gain;
    cfg.rcTravel = travel;
    rcSaved();                                              // the new pair at rest before the flash write: one that was a section's stayed on through it
    const bool kept = settingsSave();
    if (!up) logEvent("%s: rate control, no valve", kept ? "saved" : "in use");
    else logEvent("%s: rate control %s, valve on %s %ld (raise) and %ld (lower), by %s, within %ld %%, %.0f s, response %ld",
                  kept ? "saved" : "in use", on ? "on" : "off", up > NUM_RELAYS ? "outputs" : "relays", up, down, by == RC_BY_FLOW ? "flow" : "pressure", band, travel, gain);
    if (!kept) { sendError(500, "in use, but the module's memory did not keep it: save it again"); return; }
    sendJson("{\"ok\":true}");
}

// + and - beside the valve on the page: one short pulse (the direction test, and moving the valve by hand)
static void apiRcMovePost()
{
    if (!passwordOk()) return;
    const String d = server.arg("dir");
    if (d != "up" && d != "down") { sendError(400, "dir: up or down"); return; }
    const char* bad = rcJog(d == "up" ? 1 : -1);
    if (bad) { sendError(409, bad); return; }
    sendJson("{\"ok\":true}");
}

// "Forget" beside the highest pressure on the page: it starts again from the pressure there is now
static void apiPeakPost()
{
    if (!passwordOk()) return;
    pressurePeakForget();
    logEvent("highest pressure forgotten from the page");
    sendJson("{\"ok\":true}");
}

// ==== shared "restart-update": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
static void apiRestartPost()
{
    if (!passwordOk()) return;
    logEvent("restart from the page");
    sendJson("{\"ok\":true,\"restart\":true}");
    restartAtMs = millis() + 500;
}

// Which program an uploaded .bin holds: its status answer starts {"fw":"<name>","ver":" (the page and build.py read it
// the same way). Looked for in the upload's pieces as they come, one byte at a time. Another program's name, and not
// this one's, refuses the file: the page already refuses it, this also covers a file sent some other way.
static uint8_t updHead = 0, updNameLen = 0, updTail = 0;
static char    updName[24], updOther[24];
static bool    updOwn = false;

static void updScan(const uint8_t* b, size_t n)
{
    static const char HEAD[] = "{\"fw\":\"", TAIL[] = "\",\"ver\":\"";
    for (size_t i = 0; i < n; i++)
    {
        const char c = (char)b[i];
        if (updHead < sizeof(HEAD) - 1)                     // looking for {"fw":"
        {
            updHead = c == HEAD[updHead] ? updHead + 1 : c == HEAD[0] ? 1 : 0;
            updNameLen = updTail = 0;
            continue;
        }
        if (!updTail && updNameLen < sizeof(updName) - 1 && (isalnum((unsigned char)c) || c == '_'))
        {
            updName[updNameLen++] = c;                      // the name
            continue;
        }
        if (updNameLen && c == TAIL[updTail])               // then ","ver":"
        {
            if (++updTail < sizeof(TAIL) - 1) continue;
            updName[updNameLen] = '\0';
            if (!strcmp(updName, FW_NAME)) updOwn = true;
            else if (!updOther[0]) strlcpy(updOther, updName, sizeof(updOther));
        }
        updHead = c == HEAD[0] ? 1 : 0;                     // not it, or done: the next one
    }
}

static bool updWrongProgram() { return updOther[0] && !updOwn; }

// POST /api/update-check, pw=: would an update start? Asked by the page before it sends (or downloads) a .bin, so a
// wrong password is told at once in the install box, not after the whole file has gone up. Nothing is changed.
static void apiUpdateCheck()
{
    if (!passwordOk()) return;
    sendJson("{\"ok\":true}");
}

// A new program (.bin from the Arduino IDE: Sketch > Export compiled binary), password in the URL
static void apiUpdateDone()
{
    if (!updateAuth) { sendError(403, "wrong password"); return; }
    if (updWrongProgram())
    {
        char m[96];
        snprintf(m, sizeof(m), "this file is the %s program, not %s: the old program stays", updOther, FW_NAME);
        sendError(400, m);
        return;
    }
    if (Update.hasError()) { sendError(500, "update failed, the old program stays"); return; }
    sendJson("{\"ok\":true,\"restart\":true}");
    restartAtMs = millis() + 500;
}

static void apiUpdateUpload()
{
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START)
    {
        updateAuth = server.arg("pw") == cfg.apPass;
        updHead = updNameLen = updTail = 0;
        updOther[0] = '\0';
        updOwn = false;
        if (!updateAuth) return;
        if (Update.isRunning()) Update.abort();             // one before it that never came to its end
        outputsAllOff();
        logEvent("program update: %s", up.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) logEvent("update: no room");
    }
    else if (up.status == UPLOAD_FILE_WRITE)
    {
        if (updateAuth) updScan(up.buf, up.currentSize);
        if (updateAuth && Update.write(up.buf, up.currentSize) != up.currentSize) logEvent("update: write failed");
    }
    else if (up.status == UPLOAD_FILE_END)
    {
        if (updateAuth && updWrongProgram())
        {
            Update.abort();
            logEvent("update refused: the file is the %s program, not %s", updOther, FW_NAME);
        }
        else if (updateAuth && Update.end(true)) logEvent("update: %u bytes written, restarting", (unsigned)up.totalSize);
        else if (updateAuth) logEvent("update: failed");
    }
    else if (up.status == UPLOAD_FILE_ABORTED && updateAuth)    // the phone went, or its Wi-Fi: not left half open
    {
        Update.abort();
        logEvent("update broken off after %u bytes, the old program stays", (unsigned)up.totalSize);
    }
}

static void notFound()
{
    if (captiveRedirect()) return;
    server.send(404, "text/plain", "not found");
}
// ==== end shared "restart-update"

void webStart()
{
    server.on("/", HTTP_GET, []() {
        if (captiveRedirect()) return;
        server.sendHeader("Cache-Control", "no-store");
        server.send_P(200, "text/html", SPRAYER_PAGE);
    });
    server.on("/api/status", HTTP_GET, apiStatus);
    server.on("/api/settings", HTTP_GET, apiSettingsGet);
    server.on("/api/wifi", HTTP_POST, apiWifiPost);
    server.on("/api/scan", HTTP_GET, apiScan);
    server.on("/api/calib", HTTP_POST, apiCalibPost);
    server.on("/api/spray", HTTP_POST, apiSprayPost);
    server.on("/api/total", HTTP_POST, apiTotalPost);
    server.on("/api/flowtest", HTTP_POST, apiFlowTestPost);
    server.on("/api/flowtests", HTTP_GET, apiFlowTestsGet);
    server.on("/api/peak", HTTP_POST, apiPeakPost);
    server.on("/api/rc", HTTP_POST, apiRcPost);
    server.on("/api/rc/move", HTTP_POST, apiRcMovePost);
    server.on("/api/restart", HTTP_POST, apiRestartPost);
    server.on("/api/update-check", HTTP_POST, apiUpdateCheck);
    server.on("/api/update", HTTP_POST, apiUpdateDone, apiUpdateUpload);
    server.onNotFound(notFound);
    server.enableDelay(false);      // the loop rests 1 ms itself (STEP_REST), so a restart record says where it was
    server.begin();
}
