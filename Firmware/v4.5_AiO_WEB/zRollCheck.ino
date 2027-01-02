/* zRollCheck.ino - the roll check: the IMU's roll against the roll of the two antennas.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr. The idea (the IMU roll against the dual-antenna roll while the
   dual solution is RTK fixed) comes from DanielSGAB's TFF firmware (TFF-TeensyFlexibleFirmware-for-AgOpenGPS, GPL v3,
   its "Auto Roll Adjust", which corrects the IMU roll by itself); here it only warns. Written anew here.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zRollCheck.ino
// Two antennas side by side (a UM982, or a second F9P) measure the tractor's roll from their height difference (the HPR
// pitch field, the RELPOSNED down component): noisy, but it never drifts. The IMU's roll is what goes to the program.
// The difference between the two stays the same as long as neither the IMU (the AiO box) nor the antennas move. On 10 Dec
// 2026 the box had tipped about 6 deg in the cab: the roll sent to the program was 6 deg off, the tractor and the seed
// drill ran about 25 cm to one side, and only the drill's gaps and overlaps showed it. This check learns the difference
// and warns on the program's screen (PGN 221), the web page and the Messages when it changes:
//   1. Direction: the IMU's roll may count the other way round (its mounting; the program's Roll invert is not sent to the
//      module). Learned from how the two move together on side slopes: both must swing by ROLLCHK_SIGN_MIN_SD and
//      follow each other (correlation ROLLCHK_SIGN_MIN_CORR) over at least ROLLCHK_SIGN_MIN_N seconds.
//   2. The normal difference (antennas minus IMU): the mean over ROLLCHK_REF_S seconds, saved in the EEPROM with the
//      direction (ROLLCHK_EEPROM_ADDR), so the check works right after the next start. A spread above ROLLCHK_REF_MAX_SD
//      means the two do not follow each other: not saved, tried again (ROLLCHK_REF_TRIES times, then given up until the
//      next start or Learn again).
//   3. Then: the difference averaged over about ROLLCHK_EMA_S seconds; more than ROLLCHK_WARN_DEG away from the saved one for
//      ROLLCHK_WARN_S seconds = the warning, again every ROLLCHK_REPEAT_MS on the program's screen while seconds still
//      count; back within ROLLCHK_OK_DEG for ROLLCHK_OK_S seconds = OK again.
// A second counts only with at least ROLLCHK_MIN_SHARE of its epochs good: the dual heading RTK fixed (QF 4), the IMU
// sending and not frozen, slower than ROLLCHK_MAX_KMH and turning slower than ROLLCHK_MAX_TURN_DPS (an IMU's roll
// leans in a turn and on a bumpy road). Standing still counts too.
// The texts are in flash (PSTR): on the Teensy 4.1 a string constant otherwise takes RAM1, which the stack needs.
// Only a warning: the roll sent to the program is never changed, and autosteer goes on. "Learn again" on the web page
// (Dual-antenna heading card) forgets both after the IMU or the antennas were moved on purpose. The saved values are for
// one IMU and one way of reading it (the TM171 axes swapped or not): another one is learned anew.
// Antennas one behind the other measure the pitch, not the roll: the two never follow each other, so the direction is
// never learned and the check keeps waiting.

#define ROLLCHK_EEPROM_ADDR    264      // after the LED record (256-259); the note starts at 1024
#define ROLLCHK_MAGIC          0x5243   // "RC"
#define ROLLCHK_VERSION        1
#define ROLLCHK_MAX_KMH        20.0f    // faster: road bumps
#define ROLLCHK_MAX_TURN_DPS   2.0f     // the dual heading turning faster than this (deg/s): the IMU's roll leans in turns
#define ROLLCHK_MIN_SHARE      0.8f     // share of a second's epochs that must be good for the second to count
#define ROLLCHK_SIGN_MIN_N     60       // seconds before the direction can be decided
#define ROLLCHK_SIGN_MIN_SD    1.0f     // both rolls must swing at least this much (deg, standard deviation)
#define ROLLCHK_SIGN_MIN_CORR  0.8f     // and follow each other at least this well (|correlation|)
#define ROLLCHK_SIGN_MAX_N     3600     // an hour of seconds without a decision: start counting afresh
#define ROLLCHK_REF_S          180      // seconds averaged for the normal difference
#define ROLLCHK_REF_MAX_SD     1.0f     // the difference may spread this much (deg) over those seconds
#define ROLLCHK_REF_TRIES      3        // spread too large this many times: given up until the next start or Learn again
#define ROLLCHK_EMA_S          60       // the difference is averaged over about this many seconds
#define ROLLCHK_WARN_DEG       1.5f     // this far from the normal difference (about 8 cm across at 3 m antenna height)...
#define ROLLCHK_WARN_S         60       // ...for this many counted seconds: warning
#define ROLLCHK_OK_DEG         1.0f     // back within this...
#define ROLLCHK_OK_S           60       // ...for this many counted seconds: OK again
#define ROLLCHK_REPEAT_MS      60000    // the warning on the program's screen again this often
#define ROLLCHK_FRESH_MS       10000    // ...while a second counted this recently

enum RollCheckPhase : uint8_t
{
    RCK_DIRECTION = 0,  // learning which way the IMU's roll counts
    RCK_REFERENCE = 1,  // learning the normal difference
    RCK_CHECKING  = 2,  // comparing (rollCheckWarn says whether they differ)
    RCK_NOT_POSSIBLE = 3 // the two do not follow each other (ROLLCHK_REF_TRIES spreads too large)
};

// The record in the EEPROM. check = the sum of the bytes before it ^ 0xA5; a blank, damaged or half-written record
// (a power cut) does not read and the check learns again.
struct RollCheckRecord
{
    uint16_t magic;
    uint8_t  version;
    int8_t   sign;          // +1: the IMU's roll counts the same way as the antennas', -1: the other way
    uint8_t  imu;           // imuType when learned (zImu.h)
    uint8_t  swap;          // the TM171 axes swapped when learned (cfg.tm171SwapRollPitch xor the program's Use Y axis)
    uint16_t seconds;       // seconds averaged
    float    ref;           // antennas minus sign * IMU, deg
    float    spread;        // its standard deviation, deg
    uint8_t  check;
};

uint8_t  rollCheckPhase  = RCK_DIRECTION;
bool     rollCheckWarn   = false;    // the IMU's roll and the antennas' differ from the normal (web page, zWeb.ino)
uint32_t rollCheckWarnN  = 0;        // warnings since start-up
int8_t   rollCheckSign   = 0;        // 0 = not known yet
float    rollCheckRef    = 0;        // the normal difference, deg
float    rollCheckSpread = 0;
bool     rollCheckSaved  = false;    // the direction and the difference came from the EEPROM (this start)
float    rollCheckDev    = 0;        // the averaged difference now minus the normal one, deg
bool     rollCheckDevOk  = false;    // rollCheckDev means something (checking, and a second has counted)
float    rollCheckImu    = 0, rollCheckAnt = 0;   // the last second counted: the IMU's roll and the antennas', deg
uint32_t rollCheckSecs   = 0;        // seconds counted since start-up
uint32_t rollCheckLastMs = 0;        // when the last second counted (0 = never)
uint16_t rollCheckN      = 0;        // seconds counted in the phase now (the page's "x of y")
static uint8_t  rckRefFails = 0;
static bool     rckLoaded = false;
static double   rckSx = 0, rckSy = 0, rckSxx = 0, rckSyy = 0, rckSxy = 0;   // direction: the sums
static double   rckSd = 0, rckSdd = 0;                                       // reference: the sums
static float    rckEma = 0;
static bool     rckEmaInit = false;
static uint16_t rckBadS = 0, rckOkS = 0;
static uint32_t rckMsgMs = 0;
// the second being counted
static uint32_t rckBinMs = 0;
static uint8_t  rckBinAll = 0, rckBinOk = 0;
static float    rckBinImu = 0, rckBinAnt = 0;
// the turn rate from the dual heading, epoch to epoch
static float    rckPrevHdg = 0;
static uint32_t rckPrevMs = 0;
static int8_t   rckSwapUsed = -1;   // the TM171 axes swapped (1) or not (0) for what is learned now
static uint8_t  rckSavedImu = 0;    // the IMU the saved difference is for (rollCheckSaved)
static bool     rckSaveDue = false; // learned, to be saved once the steering outputs are off (rollCheckEpoch)

static bool rckSwapNow() { return (cfg.tm171SwapRollPitch != 0) != (steerConfig.IsUseY_Axis != 0); }

// (bytes, not the struct: the prototypes the Arduino IDE writes go above the struct)
FLASHMEM static uint8_t rckSum(const uint8_t* p)
{
    uint8_t s = 0;
    for (size_t k = 0; k < offsetof(RollCheckRecord, check); k++) s += p[k];
    return (uint8_t)(s ^ 0xA5);
}

FLASHMEM static void rckStartOver()
{
    rollCheckPhase = RCK_DIRECTION;
    rollCheckWarn  = false;
    rollCheckSign  = 0;
    rollCheckRef   = rollCheckSpread = rollCheckDev = 0;
    rollCheckDevOk = false;
    rollCheckSaved = false;
    rollCheckN     = 0;
    rckRefFails    = 0;
    rckSx = rckSy = rckSxx = rckSyy = rckSxy = rckSd = rckSdd = 0;
    rckEmaInit = false;
    rckBadS = rckOkS = 0;
    rckSaveDue = false;
    rckBinMs = 0;                       // the second under way is not counted for what is learned now
    rollCheckLastMs = 0;
}

// From setup() (and once more if it was never called): the saved direction and difference, if they are for this IMU
FLASHMEM void rollCheckLoad()
{
    if (rckLoaded) return;
    rckLoaded = true;
    rckStartOver();
    rckSwapUsed = rckSwapNow() ? 1 : 0;
    RollCheckRecord r;
    EEPROM.get(ROLLCHK_EEPROM_ADDR, r);
    if (r.magic != ROLLCHK_MAGIC || r.version != ROLLCHK_VERSION || r.check != rckSum((const uint8_t*)&r)) return;   // none (yet)
    if ((r.sign != 1 && r.sign != -1) || isnan(r.ref) || fabsf(r.ref) > 45.0f) return;
    // (the axis is a setting, known with no IMU heard yet; another IMU is looked for again in rollCheckEpoch)
    if ((imuType != IMU_NONE && r.imu != imuType) || r.swap != (rckSwapNow() ? 1 : 0))
    {
        StatusLog.line(PSTR("[boot] Roll check: the saved difference was for another IMU or another way of reading it: learning again"));
        return;
    }
    rollCheckSign   = r.sign;
    rollCheckRef    = r.ref;
    rollCheckSpread = r.spread;
    rollCheckSaved  = true;
    rckSavedImu     = r.imu;
    rollCheckPhase  = RCK_CHECKING;
    StatusLog.line(PSTR("[boot] Roll check: the IMU's roll counts %s the antennas', antennas minus IMU %+.2f deg (saved)"),
                   r.sign > 0 ? PSTR("the same way as") : PSTR("the other way round from"), r.ref);
}

FLASHMEM static void rckSave()
{
    RollCheckRecord r;
    memset(&r, 0, sizeof(r));
    r.magic   = ROLLCHK_MAGIC;
    r.version = ROLLCHK_VERSION;
    r.sign    = rollCheckSign;
    r.imu     = (uint8_t)imuType;
    r.swap    = rckSwapNow() ? 1 : 0;
    r.seconds = ROLLCHK_REF_S;
    r.ref     = rollCheckRef;
    r.spread  = rollCheckSpread;
    r.check   = rckSum((const uint8_t*)&r);
    EEPROM.put(ROLLCHK_EEPROM_ADDR, r);              // EEPROM.put writes only the bytes that changed
}

// The web page's "Learn again" (zWeb.ino): the IMU or the antennas were moved on purpose
FLASHMEM void rollCheckRelearn()
{
    rollCheckLoad();
    const bool had = rollCheckPhase != RCK_DIRECTION || rollCheckSaved;
    rckStartOver();
    for (size_t k = 0; k < sizeof(RollCheckRecord); k++) EEPROM.update(ROLLCHK_EEPROM_ADDR + k, 0xFF);   // blank: reads as none
    StatusLog.line(PSTR("[web] Roll check: learning again (which way the IMU's roll counts, then the normal difference)%s"),
                   had ? "; the saved values are forgotten" : "");
}

// One second counted: imu = the IMU's roll, ant = the antennas' (both averaged over the second)
FLASHMEM static void rckSecond(float imu, float ant, uint32_t now)
{
    rollCheckImu = imu;
    rollCheckAnt = ant;
    rollCheckSecs++;
    rollCheckLastMs = msStamp(now);
    if (rollCheckPhase == RCK_DIRECTION)
    {
        rckSx += imu; rckSy += ant; rckSxx += (double)imu * imu; rckSyy += (double)ant * ant; rckSxy += (double)imu * ant;
        rollCheckN++;
        if (rollCheckN < ROLLCHK_SIGN_MIN_N) return;
        const double n = rollCheckN;
        const double vx = rckSxx / n - (rckSx / n) * (rckSx / n), vy = rckSyy / n - (rckSy / n) * (rckSy / n);
        const double cxy = rckSxy / n - (rckSx / n) * (rckSy / n);
        const double sdx = vx > 0 ? sqrt(vx) : 0, sdy = vy > 0 ? sqrt(vy) : 0;
        const double corr = (sdx > 0 && sdy > 0) ? cxy / (sdx * sdy) : 0;
        if (sdx >= ROLLCHK_SIGN_MIN_SD && sdy >= ROLLCHK_SIGN_MIN_SD && fabs(corr) >= ROLLCHK_SIGN_MIN_CORR)
        {
            rollCheckSign  = corr > 0 ? 1 : -1;
            rollCheckPhase = RCK_REFERENCE;
            StatusLog.line(PSTR("[status] Roll check: the IMU's roll counts %s the antennas' (correlation %+.2f over %u s, swings %.1f / %.1f deg); now the normal difference, %u s"),
                           rollCheckSign > 0 ? PSTR("the same way as") : PSTR("the other way round from"), corr, (unsigned)rollCheckN, sdx, sdy, (unsigned)ROLLCHK_REF_S);
            rollCheckN = 0;
            rckSd = rckSdd = 0;
        }
        else if (rollCheckN >= ROLLCHK_SIGN_MAX_N)
        {
            rollCheckN = 0;                                 // an hour without enough side slope: count afresh
            rckSx = rckSy = rckSxx = rckSyy = rckSxy = 0;
        }
        return;
    }
    const float d = ant - rollCheckSign * imu;
    if (rollCheckPhase == RCK_REFERENCE)
    {
        rckSd += d; rckSdd += (double)d * d;
        rollCheckN++;
        if (rollCheckN < ROLLCHK_REF_S) return;
        const double n = rollCheckN, mean = rckSd / n, var = rckSdd / n - mean * mean;
        const float sd = var > 0 ? (float)sqrt(var) : 0.0f;
        rollCheckN = 0;
        rckSd = rckSdd = 0;
        if (sd > ROLLCHK_REF_MAX_SD)
        {
            rckRefFails++;
            if (rckRefFails >= ROLLCHK_REF_TRIES)
            {
                rollCheckPhase = RCK_NOT_POSSIBLE;
                StatusLog.line(PSTR("[status] Roll check: NOT POSSIBLE - the IMU's roll and the antennas' do not follow each other (spread %.1f deg, %u times). Antennas one behind the other? Off until Learn again or the next start"),
                               sd, (unsigned)rckRefFails);
            }
            else StatusLog.line(PSTR("[status] Roll check: the IMU's roll and the antennas' do not follow each other well enough (spread %.1f deg over %u s): trying again"),
                                sd, (unsigned)ROLLCHK_REF_S);
            return;
        }
        rollCheckRef    = (float)mean;
        rollCheckSpread = sd;
        rollCheckPhase  = RCK_CHECKING;
        rckSaveDue = true;
        StatusLog.line(PSTR("[status] Roll check: learned (saved once the steering is off) - antennas minus IMU %+.2f deg (spread %.2f over %u s); from now on a change of more than %.1f deg is told"),
                       rollCheckRef, sd, (unsigned)ROLLCHK_REF_S, ROLLCHK_WARN_DEG);
        return;
    }
    if (rollCheckPhase != RCK_CHECKING) return;
    if (!rckEmaInit) { rckEma = d; rckEmaInit = true; }
    else rckEma += (d - rckEma) / (float)ROLLCHK_EMA_S;
    rollCheckDev   = rckEma - rollCheckRef;
    rollCheckDevOk = true;
    const float a = fabsf(rollCheckDev);
    if (!rollCheckWarn)
    {
        rckBadS = (a > ROLLCHK_WARN_DEG) ? rckBadS + 1 : 0;
        if (rckBadS >= ROLLCHK_WARN_S)
        {
            rollCheckWarn = true;
            rollCheckWarnN++;
            rckOkS = 0;
            rckMsgMs = now - ROLLCHK_REPEAT_MS;              // the first message at once (rollCheckEpoch)
            StatusLog.line(PSTR("[status] Roll check: WARNING - the IMU's roll is %.1f deg away from the antennas' (difference %+.2f, normal %+.2f): the AiO box (the IMU) or an antenna has moved; the roll sent to the program is off by about that much"),
                           a, rckEma, rollCheckRef);
        }
    }
    else
    {
        rckOkS = (a < ROLLCHK_OK_DEG) ? rckOkS + 1 : 0;
        if (rckOkS >= ROLLCHK_OK_S)
        {
            rollCheckWarn = false;
            rckBadS = 0;
            StatusLog.line(PSTR("[status] Roll check: OK again (%.1f deg from the normal difference)"), a);
            hwMessage(PSTR("Roll check OK again"), 5, false);
        }
    }
}

// From gnssProcess() (zHandlers.ino), once per epoch: imuRoll = the roll this epoch sends to the program (r)
FLASHMEM void rollCheckEpoch(uint32_t now, float imuRoll)
{
    if (!rckLoaded) rollCheckLoad();
    const int8_t sw = rckSwapNow() ? 1 : 0;
    if (sw != rckSwapUsed)
    {
        // the program's Use Y axis changed (PGN 251): the IMU's roll is another axis now
        rckSwapUsed = sw;
        if (rollCheckPhase != RCK_DIRECTION || rollCheckN > 0)
            StatusLog.line(PSTR("[status] Roll check: the IMU's roll is read from the other axis now (Use Y axis): learning again"));
        rckStartOver();
    }
    // found only after the saved difference was read (a TM171 is heard some time after the start), and it is another IMU
    if (rollCheckSaved && imuType != IMU_NONE && imuType != rckSavedImu)
    {
        StatusLog.line(PSTR("[status] Roll check: the saved difference was for another IMU: learning again"));
        rckStartOver();
    }
    // The Teensy's EEPROM is in its flash: a write may have to erase a piece of it first, up to 0.4 s with everything held
    // up, the motor or the valve too. So not while it steers.
    if (rckSaveDue && imuOutputsOff()) { rckSaveDue = false; rckSave(); }
    // this epoch: good for the check?
    bool good = epochDual && epochHprQf == 4 && epochTmOk && !imuFrozen && imuType != IMU_NONE && lastSpeedKmh < ROLLCHK_MAX_KMH
             && isfinite(imuRoll) && isfinite(epochDualRoll);    // (one that is no number would stay in the averages for good)
    if (epochDual)
    {
        const uint32_t dt = now - rckPrevMs;
        if (rckPrevMs == 0 || dt == 0 || dt > 300) good = false;    // no heading just before: the turn rate is not known
        else if (fabsf(wrap180(dualHeading - rckPrevHdg)) * 1000.0f / (float)dt > ROLLCHK_MAX_TURN_DPS) good = false;
        rckPrevHdg = dualHeading;
        rckPrevMs  = msStamp(now);
    }
    else rckPrevMs = 0;
    if (rollCheckPhase == RCK_NOT_POSSIBLE) good = false;

    // the second ends: it counts with enough good epochs
    if (rckBinMs == 0 || now - rckBinMs >= 1000)
    {
        // (one that the receiver's silence ended is old: not counted as now)
        if (rckBinMs != 0 && now - rckBinMs < 2000 && rckBinOk >= 3 && rckBinOk >= ROLLCHK_MIN_SHARE * rckBinAll)
            rckSecond(rckBinImu / rckBinOk, rckBinAnt / rckBinOk, now);
        rckBinMs  = msStamp(now);
        rckBinAll = rckBinOk = 0;
        rckBinImu = rckBinAnt = 0;
    }
    if (rckBinAll < 255) rckBinAll++;
    if (good && rckBinOk < 255) { rckBinOk++; rckBinImu += imuRoll; rckBinAnt += epochDualRoll; }

    // the warning on the program's screen, while seconds still count
    if (rollCheckWarn && rollCheckLastMs != 0 && now - rollCheckLastMs < ROLLCHK_FRESH_MS && now - rckMsgMs >= ROLLCHK_REPEAT_MS)
    {
        rckMsgMs = now;
        char t[64];
        snprintf(t, sizeof(t), PSTR("Roll check: IMU %.1f deg off the antennas. Box moved?"), fabsf(rollCheckDev));
        hwMessage(t, 10, true);
    }
}

// The web page (zWeb.ino, in "dual"); the keys in flash too (PSTR)
FLASHMEM void rollCheckJson(Json& j)
{
    j.obj(PSTR("rck"));
    j.i(PSTR("phase"), rollCheckPhase);
    j.bo(PSTR("warn"), rollCheckWarn);
    j.u(PSTR("warnN"), rollCheckWarnN);
    j.i(PSTR("sign"), rollCheckSign);
    j.num(PSTR("ref"), rollCheckRef, 2);
    j.num(PSTR("spread"), rollCheckSpread, 2);
    j.bo(PSTR("saved"), rollCheckSaved);
    if (rollCheckDevOk) j.num(PSTR("dev"), rollCheckDev, 2);
    j.i(PSTR("n"), rollCheckN);
    j.i(PSTR("need"), rollCheckPhase == RCK_DIRECTION ? ROLLCHK_SIGN_MIN_N : rollCheckPhase == RCK_REFERENCE ? ROLLCHK_REF_S : 0);
    j.u(PSTR("secs"), rollCheckSecs);
    j.i(PSTR("ago"), rollCheckLastMs ? (long)((millis() - rollCheckLastMs) / 1000) : -1);
    if (rollCheckLastMs) { j.num(PSTR("imu"), rollCheckImu, 2); j.num(PSTR("ant"), rollCheckAnt, 2); }
    j.close();
}
