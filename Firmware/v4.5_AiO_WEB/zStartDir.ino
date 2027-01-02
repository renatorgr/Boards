/* zStartDir.ino - the start direction test: forward or reverse at a start from standstill, from the IMU's accelerometer.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zStartDir.ino
// With one antenna the program takes the first metres after the app starts for forward (AgOpenWeb's
// GpsHeadingFusionService and AgOpenGPS the same): a tractor that backs out of the shed first is 180 deg out until the
// driver turns it round on the map. The IMU's accelerometer feels which way the tractor speeds up. This test only
// MEASURES: at each start from standstill it works out forward, reverse or "can't tell" from the accelerometer and,
// with two antennas, compares that with the truth (the GPS course against the dual heading). Nothing goes to the
// program and nothing changes the heading. Off by definition (README "Start direction test").
//
// Where the samples come from: the TM171's raw data output (object 41: gyro, accelerometer, magnetometer), which this
// test switches on for the session (TM171.ino, tm171RawLoop: never saved to its flash), or the LSM6DSK320X's output
// registers (zImu.ino, lsmRawRead). The BNO085 sends no raw data here.
//
// The method, at each start:
//   1. Standing still: the GPS speed under SDIR_STILL_MPS for SDIR_STILL_MS.
//   2. The start: the first epoch at SDIR_MOVE_MPS or more. The zero is the mean of the samples from SDIR_ZERO_FROM_MS
//      to SDIR_ZERO_TO_MS before it (gravity, the sensor's bias, how the box is mounted), and the speed is added up
//      from SDIR_PRE_MS before it (the receiver sees 0.1 m/s a little after the wheels turn).
//   3. Up is the zero's direction; forward is the IMU's X axis (Y with the axes swapped: Use Y axis in the program
//      xor Swap roll and pitch on the page) made level; left = up x forward. The acceleration forward is
//      (sample - zero) . forward, put in m/s2 by the zero's size (1 g), plus g times the nose-down turn since the start
//      (the gyro added up about the left axis): a tractor whose rear squats as it pulls away tips the accelerometer
//      nose up, and part of gravity would read as speeding up.
//   4. At each epoch from SDIR_MOVE_MPS, the speed added up (v) against the GPS speed (s): k = sum(v s) / sum(s s).
//      At SDIR_DECIDE_MPS (1.5 km/h, where AgOpenWeb takes its first heading) the sign of k is the answer, if its size
//      is SDIR_K_MIN to SDIR_K_MAX (the accelerometer agrees with the GPS); else "can't tell". SDIR_MAX_MS without
//      getting there: "too slow a start".
// Which way the IMU's forward axis points (the box turned round) is not known here: the page counts the starts that
// agree with the truth and those that are the other way round. All one way = it works; mixed = it does not.
// Gyro units: object 41 is documented in rad/s; the test checks it against the IMU's own yaw in turns
// (sdirGyroCheck) and uses deg/s if that is what turns out. The accelerometer's unit does not matter (the zero is 1 g).
// The samples are in RAM2 (DMAMEM); the texts in flash (PSTR): RAM1 is the code's and the stack's.

#define SDIR_EEPROM_ADDR    296      // after the tractor brand (292-295); the note starts at 1024
#define SDIR_MAGIC          0x5344   // "SD"
#define SDIR_N              512      // samples kept (20 s at 25 Hz, 5 s at 100 Hz)
#define SDIR_STILL_MPS      0.10f    // standing still below this GPS speed...
#define SDIR_STILL_MS       3000     // ...for this long before a start counts
#define SDIR_MOVE_MPS       0.10f    // the start: the first epoch at this speed or more
#define SDIR_STOP_MPS       0.05f    // back under this before deciding: stopped again (not a start)
#define SDIR_ZERO_FROM_MS   3000     // the zero: the samples from this long before the start...
#define SDIR_ZERO_TO_MS     2000     // ...to this long before it
#define SDIR_PRE_MS         2000     // the speed is added up from this long before the start
#define SDIR_ZERO_MIN_N     8        // samples needed for the zero
#define SDIR_DECIDE_MPS     0.42f    // 1.5 km/h: decide
#define SDIR_K_MIN          0.5f     // the accelerometer's speed must be this to...
#define SDIR_K_MAX          1.5f     // ...this times the GPS speed
#define SDIR_MAX_MS         10000    // longer from the start without getting to SDIR_DECIDE_MPS: too slow a start
#define SDIR_TRUTH_MS       10000    // the truth (two antennas) waited for this long after the answer
#define SDIR_GAP_MS         200      // two samples further apart: samples missing
#define SDIR_MAX_TILT_RAD   0.2f     // the nose turned up or down more than this (11 deg) since the start: not a start on the level
#define SDIR_G              9.80665f
#define SDIR_GYRO_BLOCK_MS  2000     // the gyro's unit: its turn about up against the IMU's yaw over this long...
#define SDIR_GYRO_MIN_DEG   15.0f    // ...when the yaw turned at least this much

enum StartDirState : uint8_t { SDS_OFF = 0, SDS_NO_DATA, SDS_WAIT_STILL, SDS_READY, SDS_MEASURING, SDS_TRUTH };
enum StartDirWhy : uint8_t { SDW_NONE = 0, SDW_SLOW, SDW_MISMATCH, SDW_GAP, SDW_ZERO, SDW_ORDER, SDW_AXIS, SDW_TILT };

DMAMEM static SdirSample sdirBuf[SDIR_N];                    // SdirSample: zImu.h
static uint16_t sdirHead = 0, sdirCount = 0;                  // the next place written, how many are there

uint8_t  startDirOn    = 0;          // the page's choice (its own EEPROM record)
static bool sdirLoaded = false;
uint8_t  startDirState = SDS_OFF;
static uint32_t sdirLastSampleMs = 0, sdirRateMs = 0, sdirRateN = 0;
uint32_t startDirRate = 0;           // samples, Hz (the page)
static uint32_t sdirStillMs = 0;     // standing still since (0 = moving)
static uint32_t sdirTrigMs = 0;      // the start (0 = none)
static uint32_t sdirDecideMs = 0;

// the zero and the sums of a start
static float sdirUp[3], sdirFwd[3], sdirLeft[3], sdirW0[3], sdirG0 = 0, sdirScale = 1, sdirGyroScale = 1;
static bool  sdirSwapped = false;    // the accelerometer was in the first triple
static float sdirV = 0, sdirV0 = 0, sdirVl = 0;             // speed forward, forward without the tilt correction, to the left
static float sdirTilt = 0, sdirTiltF = 0, sdirTiltMax = 0;   // the turn since the start about the left axis (nose down +), the forward one
static float sdirSvs = 0, sdirSvs0 = 0, sdirSss = 0;
static uint8_t  sdirEpochs = 0;
static uint32_t sdirPrevTs = 0, sdirPrevMs = 0, sdirFirstMs = 0, sdirFirstTs = 0, sdirLastMs = 0, sdirLastTs = 0;
static bool     sdirIntegrating = false, sdirHavePrev = false;
static uint8_t  sdirTimeBase = 0;     // 0 the IMU's microseconds, 1 its milliseconds, 2 the arrival (millis)
static uint8_t  sdirAbortWhy = SDW_NONE;

// the gyro's unit, checked against the IMU's yaw in turns
static float    sdirGyroInt = 0, sdirYawSum = 0, sdirYawPrev = 0;
static uint32_t sdirGyroBlockMs = 0, sdirGyroPrevTs = 0;
static bool     sdirGyroHave = false;
uint8_t  startDirGyroUnit = 0;        // 0 not checked yet (rad/s taken), 1 rad/s, 2 deg/s, 3 neither
uint16_t startDirGyroTurns = 0;
float    startDirGyroRatio = 0;       // the yaw's degrees over the gyro's units in the last turn checked

// the last result and the counts
struct StartDirResult
{
    int8_t   dir;       // +1 the forward axis's way, -1 the other way, 0 can't tell
    uint8_t  why;       // StartDirWhy when dir is 0
    int8_t   truth;     // +1 forward, -1 reverse (two antennas), 0 not known
    float    k, k0;     // the accelerometer's speed over the GPS speed (k0: without the tilt correction)
    float    ang;       // the direction of the speed added up, degrees from the forward axis (+ left)
    float    tiltDeg;   // the nose-down turn at the answer
    float    g0;        // the zero's size in the IMU's own unit
    float    secs;      // from the start to the answer
    uint8_t  timeBase;
    bool     swapped;
};
static StartDirResult sdirLast;
static bool     sdirHaveLast = false;
static uint32_t sdirLastAtMs = 0;
uint16_t startDirN = 0, startDirFwd = 0, startDirRev = 0, startDirUnk = 0, startDirSame = 0, startDirOpp = 0, startDirNoTruth = 0, startDirFalse = 0;

static float sdirDot(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static bool  sdirGLike(float m) { return (m > 0.5f && m < 1.5f) || (m > 5.0f && m < 15.0f); }   // 1 g in g or in m/s2

FLASHMEM void startDirLoad()
{
    startDirOn = choiceLoad(SDIR_EEPROM_ADDR, SDIR_MAGIC, 1);
    sdirLoaded = true;
}

// The page (zWeb.ino, /api/imu act=startdir): saved and used at once
FLASHMEM void startDirSet(bool on)
{
    if (!sdirLoaded) startDirLoad();
    if ((uint8_t)on == startDirOn) return;
    choiceSave(SDIR_EEPROM_ADDR, SDIR_MAGIC, on ? 1 : 0);
    startDirOn = on ? 1 : 0;
    StatusLog.line(on ? PSTR("[web] Start direction test: on (it measures each start from standstill; nothing goes to the program)")
                      : PSTR("[web] Start direction test: off"));
}

// TM171.ino: the TM171's raw data output is wanted (switched on for the session while this is true)
bool startDirWantsTm171Raw()
{
    if (!sdirLoaded) startDirLoad();
    return startDirOn && imuType == IMU_TM171;
}

// zImu.ino: the LSM6DSK320X's output registers are wanted
bool startDirWantsLsmRaw()
{
    if (!sdirLoaded) startDirLoad();
    return startDirOn && imuType == IMU_LSM_I2C;
}

static void sdirClearStart()
{
    sdirTrigMs = 0;
    sdirIntegrating = false;
    sdirHavePrev = false;
    sdirV = sdirV0 = sdirVl = sdirTilt = sdirTiltF = sdirTiltMax = 0;
    sdirSvs = sdirSvs0 = sdirSss = 0;
    sdirEpochs = 0;
    sdirAbortWhy = SDW_NONE;
}

// The time between two samples in seconds; < 0 when they are too far apart
static float sdirDt(const SdirSample& s)
{
    float dt;
    if (sdirTimeBase == 0)      dt = (float)(uint32_t)(s.ts - sdirPrevTs) * 1e-6f;
    else if (sdirTimeBase == 1) dt = (float)(uint32_t)(s.ts - sdirPrevTs) * 1e-3f;
    else                        dt = (float)(uint32_t)(s.ms - sdirPrevMs) * 1e-3f;
    if (dt > SDIR_GAP_MS * 1e-3f || (uint32_t)(s.ms - sdirPrevMs) > SDIR_GAP_MS) return -1.0f;
    return dt;
}

// One sample into the sums of a start
static void sdirIntegrate(const SdirSample& s)
{
    if (!sdirHavePrev)
    {
        sdirHavePrev = true;
        sdirPrevTs = s.ts; sdirPrevMs = s.ms;
        sdirFirstTs = s.ts; sdirFirstMs = s.ms;
        return;
    }
    const float dt = sdirDt(s);
    if (dt < 0.0f) { sdirAbortWhy = SDW_GAP; sdirIntegrating = false; return; }
    sdirPrevTs = s.ts; sdirPrevMs = s.ms;
    sdirLastTs = s.ts; sdirLastMs = s.ms;
    if (dt == 0.0f) return;
    const float* acc  = sdirSwapped ? s.u : s.w;
    const float* gyro = sdirSwapped ? s.w : s.u;
    float d[3], om[3];
    for (uint8_t i = 0; i < 3; i++) { d[i] = acc[i] - sdirUp[i] * sdirG0; om[i] = (gyro[i] - sdirW0[i]) * sdirGyroScale; }
    // the turn since the start about the left axis (nose down +) and the forward one
    sdirTilt  += sdirDot(om, sdirLeft) * dt;
    sdirTiltF += sdirDot(om, sdirFwd) * dt;
    if (fabsf(sdirTilt) > sdirTiltMax) sdirTiltMax = fabsf(sdirTilt);
    const float af0 = sdirDot(d, sdirFwd) * sdirScale;
    const float af  = af0 + SDIR_G * sdirTilt;
    const float al  = sdirDot(d, sdirLeft) * sdirScale - SDIR_G * sdirTiltF;
    sdirV0 += af0 * dt;
    sdirV  += af * dt;
    sdirVl += al * dt;
}

// The zero over the samples from SDIR_ZERO_FROM_MS to SDIR_ZERO_TO_MS before the start, and the time base; then the
// samples from SDIR_PRE_MS before the start into the sums. False (with sdirAbortWhy) when it can't be done.
FLASHMEM static bool sdirStartSums(uint32_t trigMs)
{
    float u[3] = { 0, 0, 0 }, w[3] = { 0, 0, 0 };
    uint16_t n = 0;
    uint32_t tsA = 0, tsB = 0, msA = 0, msB = 0;
    const uint16_t first = (uint16_t)((sdirHead + SDIR_N - sdirCount) % SDIR_N);
    for (uint16_t k = 0; k < sdirCount; k++)
    {
        const SdirSample& s = sdirBuf[(first + k) % SDIR_N];
        const int32_t before = (int32_t)(trigMs - s.ms);
        if (before > SDIR_ZERO_FROM_MS || before < SDIR_ZERO_TO_MS) continue;
        if (n == 0) { tsA = s.ts; msA = s.ms; }
        tsB = s.ts; msB = s.ms;
        for (uint8_t i = 0; i < 3; i++) { u[i] += s.u[i]; w[i] += s.w[i]; }
        n++;
    }
    if (n < SDIR_ZERO_MIN_N || msB == msA) { sdirAbortWhy = SDW_ZERO; return false; }
    for (uint8_t i = 0; i < 3; i++) { u[i] /= n; w[i] /= n; }
    // which triple is the accelerometer: about 1 g (or 9.8 m/s2) standing still, the gyro about 0
    const float nu = sqrtf(sdirDot(u, u)), nw = sqrtf(sdirDot(w, w));
    if (sdirGLike(nw) && nu < 0.3f * nw)      sdirSwapped = false;
    else if (sdirGLike(nu) && nw < 0.3f * nu) sdirSwapped = true;
    else { sdirAbortWhy = SDW_ORDER; return false; }
    const float* a0 = sdirSwapped ? u : w;
    const float* g0 = sdirSwapped ? w : u;
    sdirG0 = sdirSwapped ? nu : nw;
    sdirScale = SDIR_G / sdirG0;
    for (uint8_t i = 0; i < 3; i++) { sdirUp[i] = a0[i] / sdirG0; sdirW0[i] = g0[i]; }
    // forward: X (Y with the axes swapped) made level
    const bool swapAxes = ((cfg.tm171SwapRollPitch != 0) != (steerConfig.IsUseY_Axis != 0));
    const float ax[3] = { swapAxes ? 0.0f : 1.0f, swapAxes ? 1.0f : 0.0f, 0.0f };
    const float up = sdirDot(ax, sdirUp);
    float f[3] = { ax[0] - up * sdirUp[0], ax[1] - up * sdirUp[1], ax[2] - up * sdirUp[2] };
    const float nf = sqrtf(sdirDot(f, f));
    if (nf < 0.5f) { sdirAbortWhy = SDW_AXIS; return false; }
    for (uint8_t i = 0; i < 3; i++) sdirFwd[i] = f[i] / nf;
    sdirLeft[0] = sdirUp[1] * sdirFwd[2] - sdirUp[2] * sdirFwd[1];
    sdirLeft[1] = sdirUp[2] * sdirFwd[0] - sdirUp[0] * sdirFwd[2];
    sdirLeft[2] = sdirUp[0] * sdirFwd[1] - sdirUp[1] * sdirFwd[0];
    // the time base: the IMU's own time stamps in microseconds or milliseconds, else the arrival
    const float msSpan = (float)(msB - msA), tsSpan = (float)(uint32_t)(tsB - tsA);
    if (tsSpan > 0.7f * 1000.0f * msSpan && tsSpan < 1.4f * 1000.0f * msSpan) sdirTimeBase = 0;
    else if (tsSpan > 0.7f * msSpan && tsSpan < 1.4f * msSpan)                sdirTimeBase = 1;
    else                                                                     sdirTimeBase = 2;
    sdirGyroScale = startDirGyroUnit == 2 ? (float)DEG_TO_RAD : 1.0f;
    // the samples from SDIR_PRE_MS before the start
    sdirV = sdirV0 = sdirVl = sdirTilt = sdirTiltF = sdirTiltMax = 0;
    sdirHavePrev = false;
    sdirIntegrating = true;
    for (uint16_t k = 0; k < sdirCount && sdirIntegrating; k++)
    {
        const SdirSample& s = sdirBuf[(first + k) % SDIR_N];
        if ((int32_t)(trigMs - s.ms) > SDIR_PRE_MS) continue;
        sdirIntegrate(s);
    }
    if (!sdirIntegrating) return false;            // a gap (sdirAbortWhy set)
    return true;
}

// The gyro's unit: its turn about up against the IMU's yaw (degrees) over SDIR_GYRO_BLOCK_MS. About 57 = rad/s, about
// 1 = deg/s. Only while the tractor turns (SDIR_GYRO_MIN_DEG), on every sample, any time the test is on.
static void sdirGyroCheck(const SdirSample& s)
{
    const float* acc  = sdirSwapped ? s.u : s.w;              // as found at the last start (the documented order until then)
    const float* gyro = sdirSwapped ? s.w : s.u;
    const float na = sqrtf(sdirDot(acc, acc));
    const float yaw = YawV.fValue;
    if (!sdirGyroHave || !(na > 0.0f) || (uint32_t)(s.ms - sdirGyroBlockMs) > 5 * SDIR_GYRO_BLOCK_MS)
    {
        sdirGyroHave = true;
        sdirGyroInt = sdirYawSum = 0;
        sdirYawPrev = yaw;
        sdirGyroPrevTs = s.ms;
        sdirGyroBlockMs = s.ms;
        return;
    }
    const float dt = (float)(uint32_t)(s.ms - sdirGyroPrevTs) * 1e-3f;
    sdirGyroPrevTs = s.ms;
    if (dt > SDIR_GAP_MS * 1e-3f) { sdirGyroHave = false; return; }
    sdirGyroInt += sdirDot(gyro, acc) / na * dt;          // about up (the accelerometer's direction)
    sdirYawSum  += wrap180(yaw - sdirYawPrev);
    sdirYawPrev = yaw;
    if ((uint32_t)(s.ms - sdirGyroBlockMs) < SDIR_GYRO_BLOCK_MS) return;
    if (fabsf(sdirYawSum) >= SDIR_GYRO_MIN_DEG && fabsf(sdirGyroInt) > 1e-6f)
    {
        const float ratio = fabsf(sdirYawSum / sdirGyroInt);
        startDirGyroRatio = ratio;
        const uint8_t unit = (ratio > 40.0f && ratio < 80.0f) ? 1 : (ratio > 0.7f && ratio < 1.4f) ? 2 : 3;
        if (startDirGyroTurns < 65535) startDirGyroTurns++;
        if (unit != startDirGyroUnit)
        {
            startDirGyroUnit = unit;
            StatusLog.line(PSTR("[status] Start direction test: the gyro counts in %s (its turn against the IMU's yaw: %.1f)"),
                           unit == 1 ? PSTR("rad/s") : unit == 2 ? PSTR("deg/s") : PSTR("an unknown unit"), ratio);
        }
    }
    sdirGyroInt = sdirYawSum = 0;
    sdirGyroBlockMs = s.ms;
}

// A sample: the TM171 (object 41) or the LSM6DSK320X. u, w: the two triples as sent (gyro, accelerometer)
static void sdirSample(uint32_t ms, uint32_t ts, const float* u, const float* w)
{
    for (uint8_t i = 0; i < 3; i++) if (!isfinite(u[i]) || !isfinite(w[i])) return;
    SdirSample& s = sdirBuf[sdirHead];
    s.ms = ms; s.ts = ts;
    for (uint8_t i = 0; i < 3; i++) { s.u[i] = u[i]; s.w[i] = w[i]; }
    sdirHead = (uint16_t)((sdirHead + 1) % SDIR_N);
    if (sdirCount < SDIR_N) sdirCount++;
    sdirLastSampleMs = msStamp(ms);
    sdirRateN++;
    if (sdirIntegrating) sdirIntegrate(s);
    sdirGyroCheck(s);
}

// TM171.ino: object 41 (Raw_GYRO_ACC_MAG), its content: time stamp u32, gyro x y z, accelerometer x y z, magnetometer
// x y z (floats, low byte first)
void startDirTm171Raw(const uint8_t* p)
{
    if (!startDirOn) return;
    uint32_t ts;
    float u[3], w[3];
    memcpy(&ts, p, 4);
    memcpy(u, p + 4, 12);
    memcpy(w, p + 16, 12);
    sdirSample(millis(), ts, u, w);
}

// zImu.ino: the LSM6DSK320X's gyro (rad/s) and accelerometer (g), read now
void startDirLsmRaw(const float* gyro, const float* acc)
{
    if (!startDirOn) return;
    sdirSample(millis(), micros(), gyro, acc);
}

FLASHMEM static void sdirResult(int8_t dir, uint8_t why, uint32_t now)
{
    sdirLast.dir = dir;
    sdirLast.why = why;
    sdirLast.truth = 0;
    sdirLast.k = sdirSss > 0 ? sdirSvs / sdirSss : 0;
    sdirLast.k0 = sdirSss > 0 ? sdirSvs0 / sdirSss : 0;
    sdirLast.ang = (sdirV != 0 || sdirVl != 0) ? atan2f(sdirVl, sdirV) * (float)RAD_TO_DEG : 0;
    sdirLast.tiltDeg = sdirTilt * (float)RAD_TO_DEG;
    sdirLast.g0 = sdirG0;
    sdirLast.secs = (float)(now - sdirTrigMs) / 1000.0f;
    sdirLast.timeBase = sdirTimeBase;
    sdirLast.swapped = sdirSwapped;
    sdirHaveLast = true;
    sdirLastAtMs = msStamp(now);
    sdirDecideMs = msStamp(now);
    startDirN++;
    if (dir > 0) startDirFwd++; else if (dir < 0) startDirRev++; else startDirUnk++;
}

static const char* sdirWhyText(uint8_t why)
{
    switch (why)
    {
        case SDW_SLOW:     return PSTR("too slow a start");
        case SDW_MISMATCH: return PSTR("the accelerometer's speed does not match the GPS's");
        case SDW_GAP:      return PSTR("IMU samples missing");
        case SDW_ZERO:     return PSTR("too few IMU samples before the start");
        case SDW_ORDER:    return PSTR("the accelerometer is not where expected in the IMU's data");
        case SDW_AXIS:     return PSTR("the IMU's forward axis is not level");
        case SDW_TILT:     return PSTR("the tractor tipped too much");
        default:           return "";
    }
}

// The start's line in the log, once the truth is known or given up
FLASHMEM static void sdirLog()
{
    const StartDirResult& r = sdirLast;
    char t[200];
    if (r.dir != 0)
        snprintf(t, sizeof(t), PSTR("[status] Start direction test: %s the IMU's forward axis (k %.2f, without the tilt %.2f, %.0f deg, tilt %.1f deg, %.1f s)"),
                 r.dir > 0 ? PSTR("along") : PSTR("against"), r.k, r.k0, r.ang, r.tiltDeg, r.secs);
    else
        snprintf(t, sizeof(t), PSTR("[status] Start direction test: can't tell, %s (k %.2f, without the tilt %.2f, %.1f s)"), sdirWhyText(r.why), r.k, r.k0, r.secs);
    StatusLog.line(PSTR("%s; two antennas: %s%s"), t, r.truth > 0 ? PSTR("forward") : r.truth < 0 ? PSTR("reverse") : PSTR("not known"),
                   (r.dir != 0 && r.truth != 0) ? (r.dir == r.truth ? PSTR(" (same way)") : PSTR(" (the other way round)")) : "");
}

FLASHMEM static void sdirTruthDone(int8_t truth)
{
    sdirLast.truth = truth;
    if (sdirLast.dir != 0)
    {
        if (truth == 0) startDirNoTruth++;
        else if (truth == sdirLast.dir) startDirSame++;
        else startDirOpp++;
    }
    sdirLog();
    startDirState = SDS_WAIT_STILL;
    sdirStillMs = 0;
    sdirDecideMs = 0;
}

// From gnssProcess() (zHandlers.ino), once per epoch
FLASHMEM void startDirEpoch(uint32_t now)
{
    if (!sdirLoaded) startDirLoad();
    if (now - sdirRateMs >= 1000) { startDirRate = sdirRateN * 1000 / (now - sdirRateMs); sdirRateMs = now; sdirRateN = 0; }
    // positions missing: nobody saw whether it stood still meanwhile
    static uint32_t epochMs = 0;
    const bool gap = now - epochMs > 2000;                  // (a receiver at 1 Hz is a little over 1000 ms now and then)
    epochMs = now;
    const bool data = sdirLastSampleMs != 0 && now - sdirLastSampleMs < 1000;
    if (!startDirOn || (imuType != IMU_TM171 && imuType != IMU_LSM_I2C))
    {
        startDirState = SDS_OFF;
        sdirClearStart();
        sdirStillMs = 0;
        return;
    }
    const float s = lastSpeedKmh / 3.6f;
    if (startDirState == SDS_TRUTH)
    {
        // the truth: the GPS course against the dual heading, once the tractor has gone COURSE_MIN_DIST_M
        float course, kmh, turn;
        if (epochDual && gpsCourse(course, kmh, turn))
        {
            const float d = fabsf(wrap180(course - dualHeading));
            if (d < COURSE_FWD_DEG)      { sdirTruthDone(1);  return; }
            else if (d > COURSE_REV_DEG) { sdirTruthDone(-1); return; }
        }
        if (now - sdirDecideMs > SDIR_TRUTH_MS || s < SDIR_STOP_MPS) sdirTruthDone(0);
        return;
    }
    if (!data)
    {
        if (startDirState == SDS_MEASURING) sdirClearStart();
        startDirState = SDS_NO_DATA;
        sdirStillMs = 0;
        return;
    }
    if (startDirState == SDS_OFF || startDirState == SDS_NO_DATA) startDirState = SDS_WAIT_STILL;

    if (startDirState == SDS_MEASURING)
    {
        if (sdirAbortWhy != SDW_NONE) { const uint8_t w = sdirAbortWhy; sdirResult(0, w, now); sdirClearStart(); startDirState = SDS_TRUTH; return; }
        if (s < SDIR_STOP_MPS)
        {
            // stopped again before deciding: the GPS speed's noise, or a nudge. Not a start; the standing still goes on
            if (startDirFalse < 65535) startDirFalse++;
            sdirClearStart();
            startDirState = SDS_READY;
            return;
        }
        if (s >= SDIR_MOVE_MPS)
        {
            sdirSvs  += sdirV * s;
            sdirSvs0 += sdirV0 * s;
            sdirSss  += s * s;
            if (sdirEpochs < 255) sdirEpochs++;
        }
        // too long (the GPS may have been silent meanwhile), or the last sample too old: nothing is decided from them
        if (now - sdirTrigMs > SDIR_MAX_MS) { sdirResult(0, SDW_SLOW, now); sdirClearStart(); startDirState = SDS_TRUTH; return; }
        if (now - sdirLastSampleMs > SDIR_GAP_MS) { sdirResult(0, SDW_GAP, now); sdirClearStart(); startDirState = SDS_TRUTH; return; }
        if (sdirTiltMax > SDIR_MAX_TILT_RAD) { sdirResult(0, SDW_TILT, now); sdirClearStart(); startDirState = SDS_TRUTH; return; }
        if (s >= SDIR_DECIDE_MPS && sdirEpochs >= 2)
        {
            const float k = sdirSvs / sdirSss;
            const float ak = fabsf(k);
            if (ak >= SDIR_K_MIN && ak <= SDIR_K_MAX) sdirResult(k > 0 ? 1 : -1, SDW_NONE, now);
            else                                      sdirResult(0, SDW_MISMATCH, now);
            sdirClearStart();
            startDirState = SDS_TRUTH;
        }
        return;
    }

    // waiting: standing still long enough, then a start
    if (gap) { sdirStillMs = 0; startDirState = SDS_WAIT_STILL; }
    if (s < SDIR_STILL_MPS)
    {
        if (sdirStillMs == 0) sdirStillMs = msStamp(now);
        if (now - sdirStillMs >= SDIR_STILL_MS) startDirState = SDS_READY;
        return;
    }
    if (startDirState != SDS_READY) { sdirStillMs = 0; startDirState = SDS_WAIT_STILL; return; }
    // the start
    sdirClearStart();
    sdirTrigMs = msStamp(now);
    sdirStillMs = 0;
    startDirState = SDS_MEASURING;
    if (!sdirStartSums(sdirTrigMs))
    {
        const uint8_t w = sdirAbortWhy;
        sdirResult(0, w, now);
        sdirClearStart();
        startDirState = SDS_TRUTH;
        return;
    }
    if (s >= SDIR_MOVE_MPS) { sdirSvs += sdirV * s; sdirSvs0 += sdirV0 * s; sdirSss += s * s; sdirEpochs = 1; }
}

static const char* sdirStateName(uint8_t st)
{
    switch (st)
    {
        case SDS_NO_DATA:    return PSTR("noData");
        case SDS_WAIT_STILL: return PSTR("waitStill");
        case SDS_READY:      return PSTR("ready");
        case SDS_MEASURING:  return PSTR("measuring");
        case SDS_TRUTH:      return PSTR("truth");
        default:             return PSTR("off");
    }
}

// The web page (zWeb.ino, in "tm"); the keys in flash too (PSTR)
FLASHMEM void startDirJson(Json& j)
{
    if (!sdirLoaded) startDirLoad();
    j.obj(PSTR("sdir"));
    j.bo(PSTR("on"), startDirOn);
    j.str(PSTR("st"), sdirStateName(startDirState));
    j.u(PSTR("rate"), startDirRate);
    j.bo(PSTR("can"), imuType == IMU_TM171 || imuType == IMU_LSM_I2C);
    if (imuType == IMU_TM171) tm171RawJson(j);
    j.i(PSTR("gyro"), startDirGyroUnit);
    j.u(PSTR("gyroN"), startDirGyroTurns);
    if (startDirGyroTurns) j.num(PSTR("gyroR"), startDirGyroRatio, 1);
    j.u(PSTR("n"), startDirN);
    j.u(PSTR("fwd"), startDirFwd);
    j.u(PSTR("rev"), startDirRev);
    j.u(PSTR("unk"), startDirUnk);
    j.u(PSTR("same"), startDirSame);
    j.u(PSTR("opp"), startDirOpp);
    j.u(PSTR("noTruth"), startDirNoTruth);
    j.u(PSTR("false"), startDirFalse);
    if (sdirHaveLast)
    {
        const StartDirResult& r = sdirLast;
        j.obj(PSTR("last"));
        j.i(PSTR("dir"), r.dir);
        j.str(PSTR("why"), sdirWhyText(r.why));
        j.i(PSTR("truth"), startDirState == SDS_TRUTH ? 2 : r.truth);   // 2: still waiting for it
        j.num(PSTR("k"), r.k, 2);
        j.num(PSTR("k0"), r.k0, 2);
        j.num(PSTR("ang"), r.ang, 0);
        j.num(PSTR("tilt"), r.tiltDeg, 1);
        j.num(PSTR("g0"), r.g0, 2);
        j.num(PSTR("secs"), r.secs, 1);
        j.str(PSTR("time"), r.timeBase == 0 ? PSTR("us") : r.timeBase == 1 ? PSTR("ms") : PSTR("arrival"));
        j.bo(PSTR("swapped"), r.swapped);
        j.i(PSTR("ago"), (long)((millis() - sdirLastAtMs) / 1000));
        j.close();
    }
    j.close();
}
