/* zSettings.ino - settings from the web page, kept in the EEPROM.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zSettings.ino
// Settings that can be changed from the web page (zWeb.ino) without reprogramming the Teensy.
// Stored in the Teensy's EEPROM at SETTINGS_EEPROM_ADDR, away from the AgOpenGPS steer settings
// (addresses 0-63, Autosteer.ino). Firmware updates from the web page keep the EEPROM.
//
// The defaults come from the #defines at the top of zHandlers.ino. A blank or damaged EEPROM
// block (first start, other firmware) gives the defaults.

#include "zSettings.h"   // the WebSettings struct (included first by the main .ino)

WebSettings cfg;                  // the settings in use
bool        cfgFromEeprom = false;
bool        settingsAutoSetNow = false;  // this start switched older settings to the automatic mode

static void settingsDefaults(WebSettings& s)
{
    memset(&s, 0, sizeof(s));
    s.magic              = SETTINGS_MAGIC;
    s.version            = SETTINGS_VERSION;
    s.outputMode         = OUT_AUTO;      // automatic
    s.classicNoDual      = 0;
    s.hprAcceptFloat     = HPR_ACCEPT_FLOAT;
    s.epochWaitMs        = EPOCH_WAIT_MS;
    s.tm171SwapRollPitch = TM171_SWAP_ROLL_PITCH;
    s.tm171YawSign       = TM171_YAW_SIGN;
    s.xiaoOff            = GPS2_AUTO; // automatic: the XIAO's or the second F9P's, whichever is found (zDualF9P.ino)
    s.autoSet            = 1;
    s.wasCheckOff        = 0;         // WAS check on
    s.wdtOff             = 0;         // hardware watchdog on
    s.simMode            = 0;         // simulator mode off: the GPS goes to the program
    s.steerMinKmhX10     = STEER_MIN_KMH_X10;
    s.steerMaxKmh        = STEER_MAX_KMH;
    s.softStartX10ms     = SOFT_START_X10MS;
    s.currentKickX10ms   = CURRENT_KICK_X10MS;
    s.steerLoop100       = STEER_LOOP_100;
}

static uint8_t settingsChecksumN(const uint8_t* p, size_t n)
{
    uint8_t sum = 0x5A;
    for (size_t i = 0; i < n; i++) sum = (uint8_t)((sum << 1) | (sum >> 7)) ^ p[i];
    return sum;
}

static uint8_t settingsChecksum(const WebSettings& s)
{
    return settingsChecksumN((const uint8_t*)&s, offsetof(WebSettings, checksum));
}

// A version 1 block (builds up to 20 Oct 2026): the same fields up to simMode (bytes 0-14), then reserved
// (15) and the checksum (16). Its settings are kept; the version 2 ones get their defaults.
#define SETTINGS_V1_FIELDS   15
#define SETTINGS_V1_CHECKSUM 16
static bool settingsFromV1(WebSettings& s)
{
    uint8_t b[SETTINGS_V1_CHECKSUM + 1];
    EEPROM.get(SETTINGS_EEPROM_ADDR, b);
    const uint16_t magic = (uint16_t)(b[0] | (b[1] << 8));
    if (magic != SETTINGS_MAGIC || b[2] != 1 || b[SETTINGS_V1_CHECKSUM] != settingsChecksumN(b, SETTINGS_V1_CHECKSUM)) return false;
    settingsDefaults(s);
    memcpy(&s, b, SETTINGS_V1_FIELDS);
    s.version = SETTINGS_VERSION;
    return true;
}

// Values out of range are replaced by the default (never trust what is in the EEPROM).
static void settingsSanitize(WebSettings& s)
{
    WebSettings d;
    settingsDefaults(d);
    if (s.outputMode > OUT_AUTO)                                     s.outputMode = d.outputMode;
    if (s.classicNoDual > 1)                                         s.classicNoDual = d.classicNoDual;
    if (s.hprAcceptFloat > 1)                                        s.hprAcceptFloat = d.hprAcceptFloat;
    if (s.epochWaitMs < 20 || s.epochWaitMs > 100)                   s.epochWaitMs = d.epochWaitMs;
    if (s.tm171SwapRollPitch > 1)                                    s.tm171SwapRollPitch = d.tm171SwapRollPitch;
    if (s.tm171YawSign != 0 && s.tm171YawSign != 1 && s.tm171YawSign != -1) s.tm171YawSign = d.tm171YawSign;
    if (s.xiaoOff != GPS2_OFF)                                       s.xiaoOff = GPS2_AUTO;   // (GPS2_F9P: found by itself now)
    if (s.autoSet > 1)                                               s.autoSet = 1;
    if (s.wasCheckOff > 1)                                           s.wasCheckOff = d.wasCheckOff;
    if (s.wdtOff > 1)                                                s.wdtOff = d.wdtOff;
    if (s.umSingle > 1)                                              s.umSingle = d.umSingle;
    if (s.simMode > 1)                                               s.simMode = d.simMode;
    if (s.steerMinKmhX10 < 1 || s.steerMinKmhX10 > 30)               s.steerMinKmhX10 = d.steerMinKmhX10;
    if (s.steerMaxKmh < 5 || s.steerMaxKmh > 40)                     s.steerMaxKmh = d.steerMaxKmh;
    if (s.softStartX10ms > 100)                                      s.softStartX10ms = d.softStartX10ms;
    if (s.currentKickX10ms > 200)                                    s.currentKickX10ms = d.currentKickX10ms;
    if (s.steerLoop100 > 1)                                          s.steerLoop100 = d.steerLoop100;
}

// Side effects of the settings on the running firmware. yawChanged: the TM171 yaw direction
// setting changed (or start-up) - learn / align it again.
void settingsApply(bool yawChanged)
{
    if (!yawChanged) return;
    // TM171 yaw direction: forced, or learned again from the dual heading
    yawSign       = (cfg.tm171YawSign == 0) ? 1.0f : (float)cfg.tm171YawSign;
    yawSignLocked = (cfg.tm171YawSign != 0);
    signHaveLast  = false;
    signCorr      = 0;
    signMag       = 0;
    signSrc       = '-';
    offsetSeeded  = false;            // re-align the TM171 heading (next dual epoch, or the GPS course)
    offsetFrom    = '-';
}

void settingsLoad()
{
    WebSettings s;
    EEPROM.get(SETTINGS_EEPROM_ADDR, s);
    bool fromV1 = false;
    if (!(s.magic == SETTINGS_MAGIC && s.version == SETTINGS_VERSION && s.checksum == settingsChecksum(s)))
        fromV1 = settingsFromV1(s);
    if (fromV1 || (s.magic == SETTINGS_MAGIC && s.version == SETTINGS_VERSION && s.checksum == settingsChecksum(s)))
    {
        settingsSanitize(s);
        cfg = s;
        cfgFromEeprom = true;
        // settings saved by an older build, from before the automatic mode - the output mode becomes automatic, once (it can be
        // set back to AgOpenWeb or AgOpenGPS on the web page, and stays so)
        if (!cfg.autoSet)
        {
            cfg.outputMode = OUT_AUTO;
            cfg.autoSet    = 1;
            settingsSave();
            settingsAutoSetNow = true;
        }
        if (fromV1) settingsSave();       // kept as a version 2 block from now on
    }
    else
    {
        settingsDefaults(cfg);
        cfgFromEeprom = false;
    }
    settingsApply(true);
    noteLoad();                       // the installation note, its own place in the EEPROM
    roleLoad();                       // tractor or implement, its own place too (zSettings.h)
    ledModeLoad();                    // the LED meanings, their own place too (zSettings.h)
    wasFromLoad();                    // where the wheel angle comes from, its own place too (zSettings.h)
    port3Load();                      // the radio port: the radio or the wheel's TM171, its own place too (zSettings.h)
    keyaSoftLoad();
    tractorLoad();                    // a steer-ready tractor's brand, its own place too (zSettings.h)
    startDirLoad();                   // the start direction test on or off, its own place too (zStartDir.ino)
}

void settingsSave()
{
    cfg.magic    = SETTINGS_MAGIC;
    cfg.version  = SETTINGS_VERSION;
    cfg.checksum = settingsChecksum(cfg);
    EEPROM.put(SETTINGS_EEPROM_ADDR, cfg);
    cfgFromEeprom = true;
}

// ---------------------------------------------------------------- the installation note (zSettings.h)
char cfgNote[NOTE_MAX + 1] = "";

// Only text is kept (tabs and line breaks too): a blank EEPROM, or one written by another firmware, gives an empty note.
static bool noteCharOk(uint8_t c) { return c >= 0x20 || c == '\n' || c == '\r' || c == '\t'; }

void noteLoad()
{
    cfgNote[0] = '\0';
    uint16_t magic = 0, len = 0;
    EEPROM.get(NOTE_EEPROM_ADDR, magic);
    EEPROM.get(NOTE_EEPROM_ADDR + 2, len);
    if (magic != NOTE_MAGIC || len > NOTE_MAX) return;
    for (uint16_t i = 0; i < len; i++)
    {
        const uint8_t c = EEPROM.read(NOTE_EEPROM_ADDR + 4 + i);
        if (!noteCharOk(c)) { cfgNote[0] = '\0'; return; }
        cfgNote[i] = (char)c;
    }
    cfgNote[len] = '\0';
}

// The text as typed, n bytes. EEPROM.update writes only the bytes that change (the EEPROM wears with writes).
bool noteSave(const char* text, size_t n)
{
    if (n > NOTE_MAX) return false;
    for (size_t i = 0; i < n; i++) if (!noteCharOk((uint8_t)text[i])) return false;
    const uint16_t magic = NOTE_MAGIC, len = (uint16_t)n;
    EEPROM.put(NOTE_EEPROM_ADDR, magic);
    EEPROM.put(NOTE_EEPROM_ADDR + 2, len);
    for (size_t i = 0; i < n; i++) EEPROM.update(NOTE_EEPROM_ADDR + 4 + i, (uint8_t)text[i]);
    memcpy(cfgNote, text, n);
    cfgNote[n] = '\0';
    return true;
}

// ---------------------------------------------------------------- the module's role (zSettings.h, README "Implement mode")
uint8_t roleNow   = ROLE_TRACTOR;
uint8_t roleSaved = ROLE_TRACTOR;

// One of the two records (zSettings.h): whole and right, with its sequence number and role.
static bool roleRecord(uint8_t slot, uint8_t& seq, uint8_t& role)
{
    const int a = ROLE_EEPROM_ADDR + slot * ROLE_RECORD_GAP;
    uint8_t b[5];
    for (uint8_t i = 0; i < 5; i++) b[i] = EEPROM.read(a + i);
    if ((uint16_t)(b[0] | (b[1] << 8)) != ROLE_MAGIC || b[3] > ROLE_IMPLEMENT || b[4] != (uint8_t)(b[3] ^ b[2] ^ 0xA5)) return false;
    seq = b[2];
    role = b[3];
    return true;
}

// The newer of the two records (-1 none): its slot, sequence and role.
static int roleNewest(uint8_t& seq, uint8_t& role)
{
    uint8_t s0 = 0, r0 = 0, s1 = 0, r1 = 0;
    const bool ok0 = roleRecord(0, s0, r0), ok1 = roleRecord(1, s1, r1);
    if (ok0 && (!ok1 || (int8_t)(s0 - s1) > 0)) { seq = s0; role = r0; return 0; }
    if (ok1) { seq = s1; role = r1; return 1; }
    return -1;
}

// No record, or two damaged ones, or what another firmware wrote there: a tractor's module, as every build before this one.
FLASHMEM void roleLoad()
{
    uint8_t seq = 0, role = ROLE_TRACTOR;
    roleNow = roleSaved = roleNewest(seq, role) >= 0 ? role : ROLE_TRACTOR;
}

// Written over the older record, its first magic byte cleared first and written last: until then the newer record stands,
// so a power cut in the middle keeps the role saved before (the page's "Saved" comes after the last write).
FLASHMEM void roleSave(uint8_t role)
{
    if (role > ROLE_IMPLEMENT) return;
    uint8_t seq = 0, old = ROLE_TRACTOR;
    const int newest = roleNewest(seq, old);
    const int a = ROLE_EEPROM_ADDR + (newest == 0 ? 1 : 0) * ROLE_RECORD_GAP;
    const uint8_t next = newest >= 0 ? (uint8_t)(seq + 1) : 1;
    EEPROM.update(a, 0);
    EEPROM.update(a + 1, (uint8_t)(ROLE_MAGIC >> 8));
    EEPROM.update(a + 2, next);
    EEPROM.update(a + 3, role);
    EEPROM.update(a + 4, (uint8_t)(role ^ next ^ 0xA5));
    EEPROM.update(a, (uint8_t)(ROLE_MAGIC & 0xFF));
    roleSaved = role;
}

// ---------------------------------------------------------------- one-byte choices in a record of their own (zSettings.h)
// [magic, 2 bytes][value][value ^ 0xA5]. A blank record, a damaged one or what another firmware wrote there: 0, the default.
FLASHMEM static uint8_t choiceLoad(int addr, uint16_t magic, uint8_t highest)
{
    uint8_t b[4];
    for (uint8_t i = 0; i < 4; i++) b[i] = EEPROM.read(addr + i);
    const bool ok = (uint16_t)(b[0] | (b[1] << 8)) == magic && b[2] <= highest && b[3] == (uint8_t)(b[2] ^ 0xA5);
    return ok ? b[2] : 0;
}

// The first magic byte cleared first and written last, so a power cut in the middle leaves a record that reads as the default
FLASHMEM static void choiceSave(int addr, uint16_t magic, uint8_t value)
{
    EEPROM.update(addr, 0);
    EEPROM.update(addr + 1, (uint8_t)(magic >> 8));
    EEPROM.update(addr + 2, value);
    EEPROM.update(addr + 3, (uint8_t)(value ^ 0xA5));
    EEPROM.update(addr, (uint8_t)(magic & 0xFF));
}

// The LED meanings (README "LEDs"). Written only on a change
uint8_t ledMode = LED_MODE_V26;

FLASHMEM void ledModeLoad() { ledMode = choiceLoad(LEDMODE_EEPROM_ADDR, LEDMODE_MAGIC, LED_MODE_OLD); }

FLASHMEM void ledModeSave(uint8_t mode)
{
    if (mode > LED_MODE_OLD || mode == ledMode) return;   // (no record reads as the default: nothing to write for it)
    choiceSave(LEDMODE_EEPROM_ADDR, LEDMODE_MAGIC, mode);
    ledMode = mode;
}

// Where the wheel angle comes from (README "Wheel IMU"). Written only on a change
uint8_t wasFrom = WAS_FROM_SENSOR;

FLASHMEM void wasFromLoad() { wasFrom = choiceLoad(WASFROM_EEPROM_ADDR, WASFROM_MAGIC, WAS_FROM_IMU); }

FLASHMEM void wasFromSave(uint8_t from)
{
    if (from > WAS_FROM_IMU || from == wasFrom) return;
    choiceSave(WASFROM_EEPROM_ADDR, WASFROM_MAGIC, from);
    wasFrom = from;
}

// What is wired to the radio port (README "Wheel IMU"). Written only on a change
uint8_t port3 = PORT3_RADIO;

FLASHMEM void port3Load() { port3 = choiceLoad(PORT3_EEPROM_ADDR, PORT3_MAGIC, PORT3_WHEEL_TM171); }

FLASHMEM void port3Save(uint8_t what)
{
    if (what > PORT3_WHEEL_TM171 || what == port3) return;
    choiceSave(PORT3_EEPROM_ADDR, PORT3_MAGIC, what);
    port3 = what;
}

// A Keya soft near the set point (README "A Keya that shakes on the line"). Written only on a change
uint8_t keyaSoft = 0;

FLASHMEM void keyaSoftLoad() { keyaSoft = choiceLoad(KEYASOFT_EEPROM_ADDR, KEYASOFT_MAGIC, KEYASOFT_MOST); }

FLASHMEM void keyaSoftSave(uint8_t step)
{
    if (step > KEYASOFT_MOST || step == keyaSoft) return;
    choiceSave(KEYASOFT_EEPROM_ADDR, KEYASOFT_MAGIC, step);
    keyaSoft = step;
}

// A tractor steered through its own CAN bus (README "Steer-ready tractors"). Written only on a change
uint8_t tractorBrand = TB_NONE;

FLASHMEM void tractorLoad() { tractorBrand = choiceLoad(TRACTOR_EEPROM_ADDR, TRACTOR_MAGIC, TB_COUNT - 1); }

FLASHMEM void tractorSave(uint8_t brand)
{
    if (brand >= TB_COUNT || brand == tractorBrand) return;
    choiceSave(TRACTOR_EEPROM_ADDR, TRACTOR_MAGIC, brand);
    tractorBrand = brand;
}
