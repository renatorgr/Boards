/* zSettings.ino - the settings kept in the ESP32's flash (Preferences).
   Part of the sprayer section controller (folder Sprayer of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// What is kept: the two Wi-Fi networks, the host name, the program's subnet (PGN 201) and the module IP's
// last number, the machine config (PGN 238), the output functions (PGN 236), the sensors fitted and their
// calibration, the spraying settings and the tool's section widths (PGN 235). Anything missing in flash keeps the
// default from the Settings struct in Sprayer_ESP32.ino.

String defaultApSsid()
{
    const uint64_t mac = ESP.getEfuseMac();
    char b[20];
    snprintf(b, sizeof(b), "Sprayer-%02X%02X", (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));
    return String(b);
}

// The module's name on the network: its own Wi-Fi network's name ("Sprayer-xxxx" unless changed on the page), the mDNS
// instance name AgOpenWeb's add-on card list shows, so one module can be told from another (zNet.ino)
String moduleName() { return cfg.apSsid; }

void settingsLoad()
{
    Settings d;                                             // the defaults
    prefs.begin("sprayer", true);
    // ==== shared "settings-wifi-load": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
    cfg.apSsid  = prefs.getString("apSsid", defaultApSsid());
    cfg.apPass  = prefs.getString("apPass", DEFAULT_AP_PASS);
    cfg.staOn   = prefs.getBool("staOn", false);
    cfg.staSsid = prefs.getString("staSsid", "");
    cfg.staPass = prefs.getString("staPass", "");
    cfg.host    = prefs.getString("host", DEFAULT_HOST);
    if (prefs.getBytesLength("subnet") == 3) prefs.getBytes("subnet", cfg.subnet, 3);
    cfg.ipLast       = prefs.getUChar("ipLast", d.ipLast);
    // ==== end shared "settings-wifi-load"
    cfg.raiseTime     = prefs.getUChar("raise", d.raiseTime);
    cfg.lowerTime     = prefs.getUChar("lower", d.lowerTime);
    cfg.hydEnable     = prefs.getUChar("hyd", d.hydEnable);
    cfg.invertOutputs = prefs.getUChar("invert", d.invertOutputs);
    cfg.user1 = prefs.getUChar("user1", 0);
    cfg.user2 = prefs.getUChar("user2", 0);
    cfg.user3 = prefs.getUChar("user3", 0);
    cfg.user4 = prefs.getUChar("user4", 0);
    if (prefs.getBytesLength("pins") == 24) prefs.getBytes("pins", cfg.pin, 24);
    cfg.sensors         = prefs.getUChar("sensors", d.sensors);
    cfg.pulsesPerLitre  = prefs.getFloat("ppl", d.pulsesPerLitre);
    cfg.pressureMaxBar  = prefs.getFloat("pmax", d.pressureMaxBar);
    cfg.pressureDivider = prefs.getFloat("pdiv", d.pressureDivider);
    cfg.targetRate      = prefs.getFloat("rate", d.targetRate);
    cfg.nozzleSpacing   = prefs.getFloat("nzSp", d.nozzleSpacing);
    cfg.nozzleFlow      = prefs.getFloat("nzFl", d.nozzleFlow);
    cfg.nozzleBar       = prefs.getFloat("nzBar", d.nozzleBar);
    cfg.minBar          = prefs.getFloat("pLow", d.minBar);
    cfg.maxBar          = prefs.getFloat("pHigh", d.maxBar);
    const uint32_t lim  = prefs.getUInt("pLim", 0);         // the last whole pair
    cfg.flowTolerance   = prefs.getUChar("fTol", d.flowTolerance);
    // the valve's outputs, automatic on or off, what it follows and a stop for the wrong way: one value, so a power
    // cut in the middle of a save cannot leave a new output with an old one, or automatic on with them
    const uint32_t rc   = prefs.getUInt("rc", 0);
    cfg.rcOn            = rc & 1;
    cfg.rcWrong         = (rc >> 1) & 1;
    cfg.rcBy            = (rc >> 2) & 1;
    cfg.rcUp            = (rc >> 8) & 0xFF;
    cfg.rcDown          = (rc >> 16) & 0xFF;
    cfg.rcBand          = prefs.getUChar("rcBand", d.rcBand);
    cfg.rcGain          = prefs.getUChar("rcGain", d.rcGain);
    cfg.rcTravel        = prefs.getFloat("rcTravel", d.rcTravel);
    cfg.toolSections    = prefs.getUChar("secN", 0);
    if (prefs.getBytesLength("secCm") == sizeof(cfg.sectionCm)) prefs.getBytes("secCm", cfg.sectionCm, sizeof(cfg.sectionCm));
    prefs.end();

    // never let a bad value through
    if (cfg.apSsid.length() < 1 || cfg.apSsid.length() > 32) cfg.apSsid = defaultApSsid();
    if (cfg.apPass.length() < 8 || cfg.apPass.length() > 63) cfg.apPass = DEFAULT_AP_PASS;
    if (cfg.host.length() < 1 || cfg.host.length() > 24)    cfg.host = DEFAULT_HOST;
    if (!(cfg.pulsesPerLitre > 1 && cfg.pulsesPerLitre < 100000)) cfg.pulsesPerLitre = d.pulsesPerLitre;
    if (!(cfg.pressureMaxBar > 0.5f && cfg.pressureMaxBar < 100))  cfg.pressureMaxBar = d.pressureMaxBar;
    if (!(cfg.pressureDivider > 0.1f && cfg.pressureDivider <= 1)) cfg.pressureDivider = d.pressureDivider;
    if (cfg.ipLast < 2 || cfg.ipLast > 254) cfg.ipLast = d.ipLast;
    if (cfg.invertOutputs > 1) cfg.invertOutputs = d.invertOutputs;   // only 0 or 1 is saved: anything else = as built
    if (!(cfg.targetRate >= 0 && cfg.targetRate <= 2000))  cfg.targetRate = d.targetRate;
    if (!(cfg.nozzleSpacing >= 0 && cfg.nozzleSpacing <= 5)) cfg.nozzleSpacing = d.nozzleSpacing;
    if (!(cfg.nozzleFlow >= 0 && cfg.nozzleFlow <= 50))    cfg.nozzleFlow = d.nozzleFlow;
    if (!(cfg.nozzleBar > 0 && cfg.nozzleBar <= 50))       cfg.nozzleBar = d.nozzleBar;
    if (!(cfg.minBar >= 0 && cfg.minBar <= 50))            cfg.minBar = d.minBar;
    if (!(cfg.maxBar >= 0 && cfg.maxBar <= 50))            cfg.maxBar = d.maxBar;
    if (cfg.maxBar > 0 && cfg.minBar >= cfg.maxBar)         // a save cut short: the new minimum with the old maximum
    {
        const float low = (lim & 0xFFFF) / 100.0f, high = (lim >> 16) / 100.0f;
        const bool pair = lim && high <= 50 && (high == 0 || low < high);
        cfg.minBar = pair ? low : d.minBar;
        cfg.maxBar = pair ? high : d.maxBar;
    }
    if (cfg.flowTolerance < 1 || cfg.flowTolerance > 100)  cfg.flowTolerance = d.flowTolerance;
    cfg.sensors &= SENSOR_PRESSURE | SENSOR_FLOW;
    // rate control: two different relays of this board or no valve at all, and never on without a valve
    if (!rcOutputsOk(cfg.rcUp, cfg.rcDown)) cfg.rcUp = cfg.rcDown = 0;
    if (!cfg.rcUp) cfg.rcOn = cfg.rcWrong = 0;
    if (cfg.rcBand < 1 || cfg.rcBand > 20) cfg.rcBand = d.rcBand;
    if (cfg.rcGain < 1 || cfg.rcGain > 10) cfg.rcGain = d.rcGain;
    if (!(cfg.rcTravel >= 2 && cfg.rcTravel <= 60)) cfg.rcTravel = d.rcTravel;
    for (uint8_t i = 0; i < 24; i++) if (cfg.pin[i] > PIN_GEO_STOP) cfg.pin[i] = 0;
}

// The rate control's settings that go together, as one value (settingsLoad takes it apart)
static uint32_t rcPacked()
{
    return (cfg.rcOn ? 1u : 0u) | (cfg.rcWrong ? 2u : 0u) | (cfg.rcBy ? 4u : 0u) | ((uint32_t)cfg.rcUp << 8) | ((uint32_t)cfg.rcDown << 16);
}

// The two pressure limits as one value, in hundredths of a bar, for settingsLoad: a power cut in the middle of a save left
// a new minimum with an old maximum under it, and both alarms on at once
static uint32_t limitsPacked() { return (uint32_t)lroundf(cfg.minBar * 100) | (uint32_t)lroundf(cfg.maxBar * 100) << 16; }

// Only that value (the control stopped itself: the valve moved the wrong way), and whether flash took it
bool settingsSaveRc()
{
    prefs.begin("sprayer", false);
    const bool ok = prefs.putUInt("rc", rcPacked()) == sizeof(uint32_t);
    prefs.end();
    return ok;
}

// ==== shared "settings-kept": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
// Did flash keep what is saved? Each value's own answer: one refused (flash full or worn; a name or a list needs more
// room than a number) and the save was not kept. The page said "saved" and the old settings came back at the next start.
// A value flash already has is not written again, and counts as kept.
static bool saveKept;                                       // the save under way: nothing refused so far
static void keepByte(const char* key, uint8_t v)                     { if (prefs.putUChar(key, v) != 1) saveKept = false; }
static void keepText(const char* key, const String& v)
{
    const size_t n = prefs.putString(key, v);               // 0 for an empty text kept, and for one refused: that one is read back
    if (n != v.length() || (!n && prefs.getString(key, "?").length())) saveKept = false;
}
static void keepBytes(const char* key, const uint8_t* v, size_t n)   { if (prefs.putBytes(key, v, n) != n) saveKept = false; }
static bool saveEnd()
{
    prefs.end();
    if (!saveKept) logEvent("settings NOT saved: the module's memory (flash) did not take them all");
    return saveKept;
}
// ==== end shared "settings-kept"
static void keepFloat(const char* key, float v)                      { if (prefs.putFloat(key, v) != sizeof(v)) saveKept = false; }
static void keepUInt(const char* key, uint32_t v)                    { if (prefs.putUInt(key, v) != sizeof(v)) saveKept = false; }

bool settingsSave()
{
    saveKept = true;
    prefs.begin("sprayer", false);
    // ==== shared "settings-wifi-save": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
    keepText("apSsid", cfg.apSsid);
    keepText("apPass", cfg.apPass);
    keepByte("staOn", cfg.staOn ? 1 : 0);
    keepText("staSsid", cfg.staSsid);
    keepText("staPass", cfg.staPass);
    keepText("host", cfg.host);
    keepBytes("subnet", cfg.subnet, 3);
    keepByte("ipLast", cfg.ipLast);
    // ==== end shared "settings-wifi-save"
    keepByte("raise", cfg.raiseTime);
    keepByte("lower", cfg.lowerTime);
    keepByte("hyd", cfg.hydEnable);
    keepByte("invert", cfg.invertOutputs);
    keepByte("user1", cfg.user1);
    keepByte("user2", cfg.user2);
    keepByte("user3", cfg.user3);
    keepByte("user4", cfg.user4);
    keepBytes("pins", cfg.pin, 24);
    keepByte("sensors", cfg.sensors);
    keepFloat("ppl", cfg.pulsesPerLitre);
    keepFloat("pmax", cfg.pressureMaxBar);
    keepFloat("pdiv", cfg.pressureDivider);
    keepFloat("rate", cfg.targetRate);
    keepFloat("nzSp", cfg.nozzleSpacing);
    keepFloat("nzFl", cfg.nozzleFlow);
    keepFloat("nzBar", cfg.nozzleBar);
    keepFloat("pLow", cfg.minBar);
    keepFloat("pHigh", cfg.maxBar);
    keepUInt("pLim", limitsPacked());                  // after them: until it is written, the pair of before
    keepByte("fTol", cfg.flowTolerance);
    keepUInt("rc", rcPacked());
    keepByte("rcBand", cfg.rcBand);
    keepByte("rcGain", cfg.rcGain);
    keepFloat("rcTravel", cfg.rcTravel);
    keepByte("secN", cfg.toolSections);
    keepBytes("secCm", (const uint8_t*)cfg.sectionCm, sizeof(cfg.sectionCm));
    return saveEnd();
}

// Only the pulses per litre, and whether flash took it: the flow meter test saves its value in checked steps
// (zSensorTest.ino); settingsSave writes the same key with everything else
bool settingsSavePpl(float pulsesPerLitre)
{
    prefs.begin("sprayer", false);
    const bool ok = prefs.putFloat("ppl", pulsesPerLitre) == sizeof(float);
    prefs.end();
    return ok;
}

// Only the Wi-Fi settings and the host name go back to the defaults (a forgotten password); the
// program's config, the output functions and the calibration stay
// ==== shared "settings-reset-wifi": the same in Sprayer_ESP32 and Seeder_ESP32 (change both; check_shared_blocks.py compares them)
void settingsResetWifi()
{
    cfg.apSsid  = defaultApSsid();
    cfg.apPass  = DEFAULT_AP_PASS;
    cfg.staOn   = false;
    cfg.staSsid = "";
    cfg.staPass = "";
    cfg.host    = DEFAULT_HOST;
    settingsSave();
}
// ==== end shared "settings-reset-wifi"
