/* zWheelImu.ino - the wheel IMU: an IMU on the steered wheel's knuckle (the node in Firmware/WheelImu_Node) as a
   second wheel angle next to the WAS. Test only ("shadow mode"): shown on the page and kept for 5 minutes, never used
   to steer.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr. The method (the wheel angle is the wheel IMU's yaw minus the tractor
   IMU's yaw, both added up from their changes, the changes left out while the tractor stands) is the one of
   MarekJarczewwski's dual-IMU WAS for AgOpenGPS and of its port in NikName227/AOG_v4_Firmware_WebConfig, whose CAN frame
   the node sends; neither has a licence, so only the ideas are used, no code. Learning the zero, each side's scale and
   the drift per turn from the GPS is this firmware's own.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zWheelImu.ino
// README "Wheel IMU (test)" says what it is for and how to fit it. In short:
//  - the node sends its IMU's yaw (the board's own chip, or a TM171 wired to it; byte 7 says which) up to 100 times a
//    second (CAN id 0x300, KeyaCANBUS.ino hands it here); the
//    tractor's own IMU (Serial5, zImu.ino) gives the tractor's yaw. Both turn with the tractor; only the wheel IMU turns
//    with the wheels too. So the difference of their changes, added up, is the wheel angle plus a constant (the zero)
//    plus the two IMUs' drift.
//  - the direction: the node may be fitted the other way up. Driving a turn, the wheel IMU turns with the tractor, so the
//    sign of its changes against the tractor IMU's tells it (wimuTractor). The tractor IMU's own direction against the
//    heading is the one zHandlers.ino learns (yawSign).
//  - the zero comes from the GPS: driving steadily, the tractor's turn rate at its speed gives the wheel angle
//    (bicycle model: tan(angle) = wheelbase x turn rate / speed), about 0 driving straight (wimuUpdate).
//  - the same reference, in gentle turns, gives each side's scale: the wheel IMU is on one wheel, which turns more than
//    the middle of the axle inside a turn and less outside (Ackermann).
//  - the two IMUs' gyros never agree exactly: a U-turn moves the zero by up to about a degree. The change of the zero
//    after each turn of 90 deg or more gives that drift per degree of turn, for each way, and then it is put in as the
//    tractor turns.
//  - standing (GPS speed under 0.5 km/h), the tractor IMU's changes are drift and are left out; so are the wheel IMU's,
//    unless the wheels are being turned.
// Every 0.1 s the angles go into a 5-minute history (RAM2) that the page saves as a CSV file (wimuCsv). Nothing here
// touches the steering: Autosteer.ino still steers by the WAS (or the Keya), as without the node.

#define WIMU_LOST_MS          200     // no frame from the node for this long: lost
#define WIMU_JUMP_DEG         45.0f   // a tractor IMU yaw step no tractor turns between two samples: a new start
#define WIMU_KN_JUMP_DEG      2.0f    // the wheel IMU's yaw may change by this...
#define WIMU_KN_JUMP_DPS      120.0f  // ...plus this much a second (the tractor's turn and the wheels' together): more
                                      // is no turn (its IMU restarted, a bad frame): a new start
#define WIMU_STILL_KMH        0.5f    // slower than this (GPS speed): standing
#define WIMU_TURNING_DPS      0.5f    // standing, the wheel IMU turning faster than this: the wheels are being turned
#define WIMU_TRACTOR_FRESH_MS 300     // the tractor IMU's yaw (as zHandlers.ino, TM171_FRESH_MS)
#define WIMU_GPS_FRESH_MS     1000
#define WIMU_LEARN_KMH        2.0f    // the GPS reference from this speed, forward only
#define WIMU_REF_MAX_DEG      15.0f   // and up to this angle (sharper turns: the tyres slip more than the model says)
#define WIMU_STEADY_DEG       0.4f    // the reference's quick and slow averages this close: driving steadily
#define WIMU_ZERO_BAND_DEG    3.0f    // the zero is learned while the reference is within this of straight...
#define WIMU_ZERO_TAU_S       20.0f   // ...following it this slowly once sure,
#define WIMU_ZERO_FAST_S      3.0f    // ...this quickly at the start, after a loss and for 10 s after a turn
#define WIMU_ZERO_SURE_S      20.0f   // seconds of learning before the zero is sure (5 s: usable)
#define WIMU_ZERO_USE_S       5.0f
#define WIMU_SCALE_FROM_DEG   4.0f    // each side's scale is learned in turns beyond this
#define WIMU_SCALE_TAU_S      20.0f
#define WIMU_TURN_DEG         90.0f   // a turn this big measures the drift per turn...
#define WIMU_DRIFT_WAIT_S     6.0f    // ...from the zero's change in the first 6 s of learning after it
#define WIMU_DRIFT_MAX        0.01f   // degrees of angle per degree of turn (3.6 deg per 360 deg)
#define WIMU_SIGN_DEG         60.0f   // degrees of turn before the node's direction is decided
#define WIMU_RATE_SETTLE_MS   500     // after a gap in the tractor IMU's yaw, its turn rate is used again after this
#define WIMU_SAY_MS           10000   // the lost / back lines at most this often
#define WIMU_HIST_N           3000    // the history: 5 minutes...
#define WIMU_CSV_ROWS         120     // rows in one /api/wimu page (wimuCsv)
#define WIMU_CSV_LINE         80      // the longest CSV line: row 10, time 13, 6 x 7 ("-327.68"), flags 3, 8 commas, \n = 77
#define WIMU_HIST_MS          100     // ...at 10 rows a second
#define WIMU_NONE             INT16_MIN   // a history value not known

enum WimuState : uint8_t
{
    WS_LOST = 0,        // no frame from the node
    WS_NODE_IMU,        // the node says its IMU sends nothing
    WS_TRACTOR_IMU,     // no yaw from the tractor IMU, or its direction against the heading not learned yet
    WS_DIRECTION,       // which way the node turns: drive a turn
    WS_ZERO,            // the zero: drive straight above 2 km/h
    WS_READY
};

// ---- the node
static bool     wHeard = false;           // a frame ever
static uint32_t wLastMs = 0;              // the last frame (stamp)
static bool     wLost = true;
static uint32_t wLostCount = 0, wSayMs = 0;
static bool     wLostSaid = false;        // "lost" was said: say "back" too
static bool     wValid = false, wValidSaid = true;   // the node's "valid" bit (its IMU sends)
static int8_t   wSrc = -1;                // its IMU, from byte 7 of its valid frames: 0 a TM171, 1 the board's chip, -1 not known
static uint32_t wFrames = 0, wFramesSec = 0, wFps = 0, wSecMs = 0;
static uint32_t wMissed = 0, wJumps = 0, wShort = 0;
static uint8_t  wSeq = 0;
static bool     wSeqHave = false;
static uint8_t  wQos = 7;
static bool     wInfoHave = false;        // its once-a-second frame (0x301)
static uint32_t wInfoMs = 0;
static uint8_t  wVer = 0, wImuHz = 0, wTxFail = 0;
static uint16_t wImuBad = 0, wUpMin = 0;

// ---- the sums
static bool     kHave = false;            // a wheel IMU yaw to take the next change from
static float    kYaw = 0, kRate = 0;
static uint32_t kMs = 0;
static double   kSum = 0, cSum = 0;       // the wheel IMU's and the tractor IMU's changes, added up (degrees)
static double   kAcc = 0;                 // the wheel IMU's change since the tractor IMU's last yaw (for the direction)
static bool     cHave = false;
static float    cYaw = 0;
static uint32_t cUs = 0, cSeen = 0;       // the tractor IMU's last yaw: when (micros), and imuYawUs then
static float    cRateH = 0;               // the tractor's turn rate, + = to the right (deg/s), smoothed
static uint32_t cGoodMs = 0;              // stamp: its yaw has come without a gap since then (0 = not since the last gap)
static float    cSign = 0;                // the tractor IMU's direction (yawSign) the learned values go with (0 = none yet)
static int8_t   knRel = 0;                // +1 the node turns the same way as the tractor IMU, -1 the other way, 0 not known
static float    sCorr = 0, sMag = 0;

// ---- learned (lost at a restart: learned again in the first minutes of driving)
static float    zero = 0, zeroS = 0;      // degrees; seconds learned since the start or the last loss
static bool     zeroEver = false;
static float    kL = 1.0f, kR = 1.0f, kLs = 0, kRs = 0;   // each side's scale, and seconds learned
static float    eL = 0, eR = 0;           // drift per degree of turn, turning left / right
static uint32_t driftN = 0;
static float    turnAcc = 0;              // heading turned since the zero was last learned
static bool     drMeas = false;           // measuring the drift of the turn just made
static float    drZero0 = 0, drTurn = 0, drS = 0;
static uint32_t afterTurnMs = 0;          // stamp: zero learning started again after a turn

// ---- the filters and the result
static bool     fHave = false;
static float    yF = 0, refF = 0, refS = 0;
static float    wAngle = 0, wRef = 0;     // + = to the right, as the WAS
static bool     wOk = false, wRefOk = false, wLearnZero = false, wLearnScale = false;
static uint8_t  wState = WS_LOST;

// ---- the history (RAM2: RAM1 is the code's and the stack's, firmware CLAUDE.md gotcha 13)
struct WimuRow
{
    uint32_t ms;
    int16_t  was, imu, ref, set, kmh, zero;   // degrees x 100 (kmh x 10, minus in reverse)
    uint8_t  flags;                           // bits: 0 ok, 1 zero learning, 2 scale learning, 3 steering, 4 standing,
    uint8_t  wrap;                            //       5 lost, 6 reference. wrap: millis() wrapped so often before ms
};
DMAMEM static WimuRow wHist[WIMU_HIST_N];
static uint32_t wHistN = 0;               // rows written since start-up (the last WIMU_HIST_N are kept)
static uint32_t wHistMs = 0;
static uint32_t wHistLastMs = 0;           // ms of the row before, and how often millis() wrapped (every 49.7 days)
static uint8_t  wHistWrap = 0;

// (unsigned: an age never reads as negative, even after weeks without a fix)
FLASHMEM static bool wimuGpsFresh(uint32_t now) { return ggaMs != 0 && (uint32_t)(now - ggaMs) < (uint32_t)WIMU_GPS_FRESH_MS; }
FLASHMEM static bool wimuStill(uint32_t now)    { return wimuGpsFresh(now) && lastSpeedKmh < WIMU_STILL_KMH; }

FLASHMEM static void wimuSay(const char* text, bool always)
{
    const uint32_t now = millis();
    if (!always && wSayMs && now - wSayMs < WIMU_SAY_MS) return;
    wSayMs = msStamp(now);
    StatusLog.line("%s", text);
}

// The node's IMU in the Messages
FLASHMEM static const char* wimuSrcText() { return wSrc == 1 ? "its board's IMU chip" : wSrc == 0 ? "its TM171" : "its IMU"; }

// A yaw was lost (the node's: no frames, its IMU silent, a jump; or the tractor IMU's: a gap, a jump): the wheels or
// the tractor may have turned meanwhile, so the sums are off by that much. The zero is learned again (quickly) before
// the angle counts as known; nothing old is shown as current meanwhile.
FLASHMEM static void wimuForget()
{
    kHave = false;
    zeroEver = false;
    zeroS = 0;
    drMeas = false;
    turnAcc = 0;                                    // (a turn made meanwhile is not measured for its drift)
    fHave = false;
    wOk = false;
    wRefOk = wLearnZero = wLearnScale = false;
    if (wState == WS_READY) wState = WS_ZERO;
}

// The angle means something: the zero learned at least once since the sums were last forgotten (page, history)
FLASHMEM static bool wimuKnown() { return wState >= WS_ZERO && kHave && zeroS > 0.0f; }

// The tractor IMU's direction changed (learned, or set on the Settings page): everything learned went with the old one
// (its right and left too). All of it is learned again.
FLASHMEM static void wimuRelearn()
{
    wimuForget();
    kL = kR = 1.0f;
    kLs = kRs = 0;
    eL = eR = 0;
    driftN = 0;
}

// The tractor IMU's new yaw (any IMU: TM171.ino and zImu.ino stamp imuYawUs when they set YawV)
FLASHMEM static void wimuTractor(uint32_t now)
{
    if (imuYawUs == cSeen) return;
    cSeen = imuYawUs;
    const float y = YawV.fValue;
    if (!cHave) { cHave = true; cYaw = y; cUs = cSeen; kAcc = 0; return; }
    const float dt = (float)(cSeen - cUs) * 1e-6f;
    float d = wrap180(y - cYaw);
    cYaw = y;
    cUs = cSeen;
    if (dt <= 0.0f || dt * 1000.0f > (float)WIMU_TRACTOR_FRESH_MS || fabsf(d) > WIMU_JUMP_DEG)
    {
        // a gap (as long as wimuUpdate() calls stale) or a glitch: from here on. The turn in it is not trusted in the
        // sum, and the turn rate is old
        kAcc = 0;
        cRateH = 0;
        cGoodMs = 0;
        wimuForget();
        return;
    }
    if (cGoodMs == 0) cGoodMs = msStamp(now);
    if (wimuStill(now)) d = 0.0f;                                                    // standing: drift, not a turn
    cSum += d;
    const float dH = yawSign * d;                                                    // + = to the right
    cRateH += (dH / dt - cRateH) * fminf(1.0f, dt / 0.2f);
    if (knRel != 0 && yawSignLocked) zero += (dH >= 0.0f ? eR : eL) * dH;           // the drift per turn, as learned
    turnAcc += dH;
    // the node's direction: in a turn the wheel IMU turns with the tractor (the wheels' own turn is small beside it).
    // Only intervals the node measured count (its IMU sending, on the bus): a silent node is no vote against
    if (knRel == 0 && lastSpeedKmh > 1.0f && fabsf(d) >= 0.02f && kAcc != 0.0 && wValid && !wLost && kHave)
    {
        sCorr += (kAcc * d > 0) ? fabsf(d) : -fabsf(d);
        sMag  += fabsf(d);
        if (sMag >= WIMU_SIGN_DEG)
        {
            if (fabsf(sCorr) > 0.6f * sMag)
            {
                knRel = sCorr > 0 ? 1 : -1;
                wimuSay(knRel > 0 ? "[status] Wheel IMU: the node turns the same way as the tractor's IMU"
                                  : "[status] Wheel IMU: the node turns the other way from the tractor's IMU (fitted upside down?): taken into account", true);
            }
            else if (sMag > 360.0f) { sCorr = 0; sMag = 0; }
        }
    }
    kAcc = 0;
}

// The angle, the GPS reference and the learning, after each wheel IMU yaw. dt: seconds since the one before (0 = none)
FLASHMEM static void wimuUpdate(uint32_t now, float dt)
{
    wLearnZero = wLearnScale = false;
    // (its yaw itself fresh: a TM171 sending only its status frames keeps TM171lastData fresh, not the yaw)
    const bool tractorOk = cHave && TM171DataSeen && TM171lastData < WIMU_TRACTOR_FRESH_MS && yawSignLocked &&
                           (uint32_t)(micros() - cUs) < (uint32_t)WIMU_TRACTOR_FRESH_MS * 1000u;
    if (!tractorOk) { wState = WS_TRACTOR_IMU; wOk = false; fHave = false; wRefOk = false; return; }
    if (yawSign != cSign) { if (cSign != 0) wimuRelearn(); cSign = yawSign; }
    if (knRel == 0) { wState = WS_DIRECTION; wOk = false; fHave = false; wRefOk = false; return; }

    // the angle before the zero, + = right; the tractor IMU's yaw can be 40 ms old (25 Hz): its turn since then is
    // taken from its rate, or the angle would wobble in a turn
    float since = (float)(micros() - cUs) * 1e-6f;
    if (since < 0.0f) since = 0.0f;
    if (since > 0.06f) since = 0.06f;
    const float y = yawSign * (float)((double)knRel * kSum - cSum) - cRateH * since;
    const float x = y - zero;
    wAngle = x * (x >= 0.0f ? kR : kL);

    // the GPS reference: the wheel angle the tractor's turn rate gives at its speed (forward, steady, not too sharp)
    wRefOk = wimuGpsFresh(now) && lastSpeedKmh >= WIMU_LEARN_KMH && workingDir > 0 && wheelbaseM > 0.5f &&
             cGoodMs != 0 && now - cGoodMs >= WIMU_RATE_SETTLE_MS;          // (its turn rate settled after a gap)
    if (wRefOk)
    {
        wRef = atanf(cRateH * (float)DEG_TO_RAD * wheelbaseM / (lastSpeedKmh / 3.6f)) * (float)RAD_TO_DEG;
        if (fabsf(wRef) > WIMU_REF_MAX_DEG) wRefOk = false;
    }
    if (!wRefOk || dt <= 0.0f) { fHave = false; }
    else
    {
        if (dt > 0.1f) dt = 0.1f;
        if (!fHave) { yF = y; refF = refS = wRef; fHave = true; }
        yF   += (y - yF) * fminf(1.0f, dt / 0.3f);
        refF += (wRef - refF) * fminf(1.0f, dt / 0.3f);
        refS += (wRef - refS) * fminf(1.0f, dt / 1.5f);
        const bool  steady = fabsf(refF - refS) < WIMU_STEADY_DEG;
        const float xF = yF - zero;
        const float kNow = xF >= 0.0f ? kR : kL;
        if (steady && fabsf(refF) < WIMU_ZERO_BAND_DEG)
        {
            // the zero; after a turn, its change over the next seconds is the turn's drift
            wLearnZero = true;
            if (fabsf(turnAcc) >= WIMU_TURN_DEG)
            {
                drMeas = zeroS >= WIMU_ZERO_SURE_S;          // (the first learning is not a drift)
                drTurn = turnAcc;
                drZero0 = zero;
                drS = 0;
                afterTurnMs = msStamp(now);
            }
            turnAcc = 0;
            const bool fast = zeroS < WIMU_ZERO_SURE_S || (afterTurnMs != 0 && now - afterTurnMs < 10000);
            if (zeroS <= 0.0f) zero = yF - refF / kNow;    // learned from scratch (start, or after a lost yaw): from
            else                                              // here, not from the old zero (it can be the whole missed turn off)
                zero += (yF - refF / kNow - zero) * fminf(1.0f, dt / (fast ? WIMU_ZERO_FAST_S : WIMU_ZERO_TAU_S));
            zeroS = fminf(zeroS + dt, 3600.0f);
            if (zeroS >= WIMU_ZERO_USE_S && !zeroEver)
            {
                zeroEver = true;
                wimuSay("[status] Wheel IMU: zero learned from the GPS (test only: not used to steer)", true);
            }
            if (drMeas && (drS += dt) >= WIMU_DRIFT_WAIT_S)
            {
                float& e = drTurn > 0.0f ? eR : eL;
                e += 0.5f * (zero - drZero0) / drTurn;      // half of what it shows: a few turns settle it
                if (e > WIMU_DRIFT_MAX) e = WIMU_DRIFT_MAX;
                if (e < -WIMU_DRIFT_MAX) e = -WIMU_DRIFT_MAX;
                drMeas = false;
                driftN++;
            }
        }
        else if (steady && zeroS >= WIMU_ZERO_USE_S && fabsf(refF) >= WIMU_SCALE_FROM_DEG && fabsf(xF) >= 0.5f * WIMU_SCALE_FROM_DEG &&
                 (refF > 0.0f) == (xF > 0.0f))
        {
            wLearnScale = true;
            float ratio = refF / xF;
            if (ratio < 0.7f) ratio = 0.7f;
            if (ratio > 1.4f) ratio = 1.4f;
            float& k  = xF > 0.0f ? kR : kL;
            float& ks = xF > 0.0f ? kRs : kLs;
            k += (ratio - k) * fminf(1.0f, dt / WIMU_SCALE_TAU_S);
            ks = fminf(ks + dt, 3600.0f);
        }
    }
    wOk = zeroEver;
    wState = zeroEver ? WS_READY : WS_ZERO;
}

// A standard CAN frame (KeyaCANBUS.ino). True when it was the wheel IMU's.
FLASHMEM bool wimuFrame(uint32_t id, const uint8_t* b, uint8_t len, uint32_t now)
{
    if (id != WIMU_CAN_YAW && id != WIMU_CAN_INFO) return false;
    if (!wHeard)
    {
        wHeard = true;
        if (implementMode()) StatusLog.line("[status] Wheel IMU node heard on the CAN bus: not used, this module is an implement's GPS (no steering)");
        else StatusLog.line("[status] Wheel IMU node heard on the CAN bus (id 0x300): test only, its wheel angle is shown on the page, not used to steer");
    }
    if (implementMode()) return true;
    if (len < 8) { wShort++; return true; }
    if (id == WIMU_CAN_INFO)
    {
        wInfoHave = true;
        wInfoMs = msStamp(now);
        wVer = b[0];
        wImuHz = b[1];
        wImuBad = (uint16_t)(b[2] << 8 | b[3]);
        wQos = b[4] & 7;
        wUpMin = (uint16_t)(b[5] << 8 | b[6]);
        wTxFail = b[7];
        return true;
    }
    wLastMs = msStamp(now);
    wFrames++;
    wFramesSec++;
    uint8_t gap = 0;                    // frames missed just before this one
    if (wSeqHave) { gap = (uint8_t)(b[5] - wSeq - 1); if (gap >= 128) gap = 0; wMissed += gap; }
    wSeq = b[5];
    wSeqHave = true;
    wQos = b[6] & 7;
    if (wLost)
    {
        wLost = false;
        if (wLostSaid) { wLostSaid = false; wimuSay("[status] Wheel IMU node back on the CAN bus", true); }
        wimuForget();
    }
    wValid = (b[4] & 1) != 0;
    // its IMU (node v2; v1 sends 0, a TM171). The node chooses one at power-up and sends 0 while it is still choosing,
    // so only valid frames tell. Another IMU than before (the node restarted with its chip, or with a TM171 plugged
    // in): it may be fitted another way up, and its scale and drift are its own, so all of it is learned again.
    if (wValid && b[7] <= 1 && (int8_t)b[7] != wSrc)
    {
        const bool changed = wSrc >= 0;
        wSrc = (int8_t)b[7];
        if (changed)
        {
            knRel = 0;
            sCorr = sMag = 0;
            wimuRelearn();
            char t[128];
            snprintf(t, sizeof(t), "[status] Wheel IMU node: now %s (another IMU): all learned again, which way it turns too", wimuSrcText());
            wimuSay(t, true);
        }
    }
    if (wValid != wValidSaid)
    {
        wValidSaid = wValid;
        char t[128];
        if (wValid) snprintf(t, sizeof(t), "[status] Wheel IMU node: %s sends again", wimuSrcText());
        else snprintf(t, sizeof(t), "[status] Wheel IMU node: %s sends nothing%s", wimuSrcText(), wSrc == 1 ? "" : " (its wire or power?)");
        wimuSay(t, false);
    }
    if (!wValid) { wimuForget(); wState = WS_NODE_IMU; return true; }

    wimuTractor(now);                   // the tractor IMU's latest yaw first: both sums as fresh as they can be
    const float yaw = (float)(int16_t)(b[0] << 8 | b[1]) * 0.01f;
    kRate = (float)(int16_t)(b[2] << 8 | b[3]) * 0.01f;
    float dt = 0;
    if (kHave)
    {
        dt = (float)(now - kMs) * 0.001f;
        float d = wrap180(yaw - kYaw);
        // (the time the change took: at least 20 ms a frame, missed ones too, as frames can wait in the CAN controller)
        const float took = fmaxf(dt, 0.02f * (float)(gap + 1));
        if (fabsf(d) > WIMU_KN_JUMP_DEG + WIMU_KN_JUMP_DPS * took) { wJumps++; wimuForget(); d = 0.0f; dt = 0; }   // from the new yaw on
        else if (wimuStill(now) && fabsf(kRate) < WIMU_TURNING_DPS) d = 0.0f;         // standing, wheels still: drift
        kSum += d;
        kAcc += d;
    }
    kYaw = yaw;
    kMs = now;
    kHave = true;
    wimuUpdate(now, dt);
    return true;
}

FLASHMEM static int16_t wimuCent(float v, float scale)
{
    if (!isfinite(v)) return WIMU_NONE;
    const float s = v * scale;
    if (s > 32767.0f) return 32767;
    if (s < -32767.0f) return -32767;
    return (int16_t)lroundf(s);
}

FLASHMEM void wimuLoop(uint32_t now)
{
    if (!wHeard || implementMode()) return;
    if (imuYawUs != cSeen) wimuTractor(now);   // (a new tractor IMU yaw: the work is in the flash, RAM1 is short)
    if (!wLost && tmElapsed(now, wLastMs, WIMU_LOST_MS))
    {
        wLost = true;
        wimuForget();
        wState = WS_LOST;
        wLostCount++;
        if (!wLostSaid) { wLostSaid = true; wimuSay("[status] Wheel IMU node lost (no frame for 0.2 s): its CAN cable or power?", false); }
    }
    if (now - wSecMs >= 1000) { wSecMs = now; wFps = wFramesSec; wFramesSec = 0; }
    if (now - wHistMs >= WIMU_HIST_MS)
    {
        wHistMs = now;
        if (now < wHistLastMs) wHistWrap++;            // (the CSV's time goes on counting up, not back to 0)
        wHistLastMs = now;
        WimuRow& r = wHist[wHistN % WIMU_HIST_N];
        const bool known = wimuKnown();
        r.ms    = now;
        r.was   = wimuCent(steerAngleActual, 100.0f);
        r.imu   = known ? wimuCent(wAngle, 100.0f) : WIMU_NONE;
        r.ref   = wRefOk ? wimuCent(wRef, 100.0f) : WIMU_NONE;
        r.set   = wimuCent(steerAngleSetPoint, 100.0f);
        r.kmh   = wimuCent(lastSpeedKmh * (workingDir < 0 ? -1.0f : 1.0f), 10.0f);
        r.zero  = known ? wimuCent(zero, 100.0f) : WIMU_NONE;
        r.flags = (wOk ? 1 : 0) | (wLearnZero ? 2 : 0) | (wLearnScale ? 4 : 0) | (watchdogTimer < WATCHDOG_THRESHOLD ? 8 : 0) |
                  (wimuStill(now) ? 16 : 0) | (wLost ? 32 : 0) | (wRefOk ? 64 : 0);
        r.wrap  = wHistWrap;
        wHistN++;
    }
}

// ---------------------------------------------------------------- web page
FLASHMEM static const char* wimuStateName(uint8_t s)
{
    switch (s)
    {
        case WS_LOST:        return "lost";
        case WS_NODE_IMU:    return "nodeImu";
        case WS_TRACTOR_IMU: return "tractorImu";
        case WS_DIRECTION:   return "direction";
        case WS_ZERO:        return "zero";
        case WS_READY:       return "ready";
        default:             return "?";
    }
}

FLASHMEM void wimuJson(Json& j, uint32_t now)
{
    j.obj("wimu");
    j.bo("heard", wHeard);
    if (wHeard)
    {
        j.bo("impl", implementMode());
        j.bo("lost", wLost);
        j.i("ago", (long)(now - wLastMs));
        j.str("state", wimuStateName(wState));
        j.bo("known", wimuKnown());
        j.num("angle", wAngle, 2);
        j.bo("ok", wOk);
        j.num("diff", wAngle - steerAngleActual, 2);   // against the WAS (or the Keya's angle) as Autosteer.ino has it
        j.num("ref", wRef, 2);
        j.bo("refOk", wRefOk);
        j.num("zero", zero, 2);
        j.num("zeroS", zeroS, 0);
        j.num("kL", kL, 3);
        j.num("kR", kR, 3);
        j.num("kLs", kLs, 0);
        j.num("kRs", kRs, 0);
        j.num("dL", eL * 360.0f, 2);                   // drift per 360 deg of turn, turning left / right
        j.num("dR", eR * 360.0f, 2);
        j.u("dN", driftN);
        j.i("dir", knRel);
        j.u("fps", wFps);
        j.u("frames", wFrames);
        j.u("missed", wMissed);
        j.u("jumps", wJumps);
        j.u("lostN", wLostCount);
        j.u("short", wShort);
        j.u("qos", wQos);
        j.i("src", wSrc);                              // its IMU: 0 a TM171, 1 the board's chip, -1 not known yet
        if (wInfoHave)
        {
            j.u("ver", wVer);
            j.u("imuHz", wImuHz);
            j.u("imuBad", wImuBad);
            j.u("upMin", wUpMin);
            j.u("txFail", wTxFail);
            j.i("infoAgo", (long)(now - wInfoMs));
        }
        j.u("rows", wHistN < WIMU_HIST_N ? wHistN : WIMU_HIST_N);
    }
    j.close();
}

// "12.34" from hundredths, "" when not known
FLASHMEM static char* wimuPutU(char* p, uint32_t v)
{
    char t[10];
    int i = 0;
    do { t[i++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (i) *p++ = t[--i];
    return p;
}

// A row's time: ms, plus 2^32 for each time millis() wrapped before it (64-bit sums only then: they are slow)
FLASHMEM static char* wimuPutMs(char* p, uint8_t wrap, uint32_t ms)
{
    if (!wrap) return wimuPutU(p, ms);
    uint64_t v = ((uint64_t)wrap << 32) | ms;
    char t[20];
    int i = 0;
    do { t[i++] = (char)('0' + (int)(v % 10)); v /= 10; } while (v);
    while (i) *p++ = t[--i];
    return p;
}

// v / div (100: two decimals, 10: one), nothing for WIMU_NONE. By hand, not snprintf: a page of rows is quick
FLASHMEM static char* wimuPutDec(char* p, int16_t v, int div)
{
    if (v == WIMU_NONE) return p;
    int a = v;
    if (a < 0) { *p++ = '-'; a = -a; }
    p = wimuPutU(p, (uint32_t)(a / div));
    *p++ = '.';
    const int f = a % div;
    if (div == 100) { *p++ = (char)('0' + f / 10); *p++ = (char)('0' + f % 10); }
    else *p++ = (char)('0' + f);
    return p;
}

// The history from row `from` on, one CSV line each: row, ms, was, imu, gps, set, kmh, zero, flags. At most
// WIMU_CSV_ROWS a call (about 5 kB, a fraction of a millisecond), so a page asked while steering never holds the loop
FLASHMEM size_t wimuCsv(uint32_t from, char* out, size_t cap, uint32_t* next)
{
    const uint32_t oldest = wHistN > WIMU_HIST_N ? wHistN - WIMU_HIST_N : 0;
    if (from < oldest) from = oldest;
    if (from > wHistN)                       // a row not written yet: the module restarted since it gave that number.
    {                                        // "next" goes back to its last row: the page knows its file is cut short
        if (cap) out[0] = '\0';
        *next = wHistN;
        return 0;
    }
    size_t n = 0;
    uint32_t r = from;
    for (; r < wHistN && r - from < WIMU_CSV_ROWS; r++)
    {
        if (n + WIMU_CSV_LINE + 1 > cap) break;                 // (a line is never longer)
        const WimuRow& w = wHist[r % WIMU_HIST_N];
        char* p = out + n;
        p = wimuPutU(p, r);                    *p++ = ',';
        p = wimuPutMs(p, w.wrap, w.ms);        *p++ = ',';
        p = wimuPutDec(p, w.was, 100);         *p++ = ',';
        p = wimuPutDec(p, w.imu, 100);         *p++ = ',';
        p = wimuPutDec(p, w.ref, 100);         *p++ = ',';
        p = wimuPutDec(p, w.set, 100);         *p++ = ',';
        p = wimuPutDec(p, w.kmh, 10);          *p++ = ',';
        p = wimuPutDec(p, w.zero, 100);        *p++ = ',';
        p = wimuPutU(p, (uint32_t)w.flags);    *p++ = '\n';
        n = (size_t)(p - out);
    }
    if (cap) out[n] = '\0';
    *next = r;
    return n;
}
