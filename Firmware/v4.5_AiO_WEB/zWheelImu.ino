/* zWheelImu.ino - the wheel IMU: an IMU on the steered wheel's knuckle (the node in Firmware/WheelImu_Node, or a TM171
   wired straight to the radio port) as a wheel angle sensor. By default a test next to the WAS: shown on the page and kept for 5 minutes, not used to steer.
   Chosen on the page (Settings, Steering, "Wheel angle from"), autosteer steers by it instead of the WAS.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr. The method (the wheel angle is the wheel IMU's yaw minus the tractor
   IMU's yaw, both added up from their changes, the changes left out while the tractor stands) is the one of
   MarekJarczewwski's dual-IMU WAS for AgOpenGPS and of its port in NikName227/AOG_v4_Firmware_WebConfig, whose CAN frame
   the node sends; neither has a licence, so only the ideas are used, no code. Learning the zero, each side's scale and
   the drift per turn from the GPS, and the check against the GPS while it steers, are this firmware's own.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zWheelImu.ino
// README "Wheel IMU" says what it is for and how to fit it. In short:
//  - the node sends its IMU's yaw (the board's own chip, or a TM171 or BNO085 wired to it; byte 7 says which) at up to
//    100 Hz (CAN id 0x300, KeyaCANBUS.ino hands it here). A TM171 on the radio port (Serial3), chosen on the Settings tab
//    (wheelOnPort3(), zSettings.h), needs no node: wimuPort3Poll() reads it and hands each yaw on as the node would, so
//    all that follows is the same for both. The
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
// Every 0.1 s the angles go into a 5-minute history (RAM2) that the page saves as a CSV file (wimuCsv).
//
// As the wheel angle sensor (wasIsImu(), zSettings.h; else nothing here touches the steering: Autosteer.ino steers by the
// WAS or the Keya, as without the node):
//  - autosteer is blocked until the angle is known (WS_READY: the node's direction from a turn, the zero from
//    WIMU_ZERO_USE_M driven straight), after every start, and again when it is lost: no frame for WIMU_LOST_MS, the
//    node's IMU silent, the tractor IMU's yaw missing or frozen, a jump in either yaw. A steer switch left on must be seen
//    off before it steers (wimuSteerCheck), as after a WAS fault.
//  - the angle is compared with the one the GPS heading gives (zHandlers.ino wheelAngleFromHeading; with two antennas no
//    IMU is in that heading): too far off for WIMU_ODD_MS while driving, it goes off too (wimuOdd). An IMU that came off
//    the knuckle, or a tractor IMU that stopped turning, shows there.
//  - nothing of the program's WAS settings is used: no counts per degree, no Invert WAS, no Ackermann, and no WAS offset
//    ("Zero WAS" pressed while it steers would turn the wheels at once; it is only said that it does nothing).
//
// How it is fitted and set is checked before the angle counts as known, in the same turn and straight stretch:
//  - the node's yaw must turn as much as the tractor does (WS_FLAT: it stands on its side);
//  - the tractor IMU must turn the way the GPS track does (WS_TRACTOR_SIGN: its yaw direction set wrong by hand);
//  - the angle in the turn, once the zero is known, must be about the one the tractor's turn rate gives (wimuFitCheck):
//    about 0 = the node turns with the tractor, not with the wheels (WS_NOT_WHEEL); the other way = the two IMUs are
//    swapped (WS_SWAPPED). It is checked once: a yaw lost later only needs the straight stretch.
// The new texts are in flash (PSTR): on the Teensy 4.1 a string constant otherwise takes RAM1, which the stack needs.

#define WIMU_LOST_MS          200     // no frame from the node (no byte from a TM171 on the radio port) for this long: lost
#define WIMU_PORT_START_MS    1000    // the radio port: bytes for this long and never a yaw: not a TM171...
#define WIMU_PORT_RADIO_MS    1500    // ...and the pause between such bytes (a base's corrections come at 1 Hz)
#define WIMU_PORT_NOYAW_MS    50      // "no yaw" is handed on this often meanwhile, so that it does not count as lost
#define WIMU_JUMP_DEG         2.0f    // the tractor IMU's yaw may change by this...
#define WIMU_JUMP_DPS         60.0f   // ...plus this much a second (no tractor turns faster), over the samples together (a
                                      // correction in small steps too): more is no turn: a new start
#define WIMU_KN_JUMP_DEG      2.0f    // the wheel IMU's yaw may change by this...
#define WIMU_KN_JUMP_DPS      120.0f  // ...plus this much a second (the tractor's turn and the wheels' together), in one
                                      // sample and over them together: more is no turn (its IMU restarted, a bad frame, a
                                      // correction in small steps): a new start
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
#define WIMU_ZERO_USE_M       5.0f    // ...and metres driven meanwhile before it is usable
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
#define WIMU_HIST_MS          100     // ...rows at 10 Hz
#define WIMU_NONE             INT16_MIN   // a history value not known
#define WIMU_ODD_KMH          3.0f    // steering by it: compared with the angle from the GPS heading above this speed,
#define WIMU_ODD_AVG_S        1.0f    // ...both averaged over this (the GPS one is noisy and a few tenths late)...
#define WIMU_ODD_DEG          8.0f    // ...too far apart: more than this, and in a sharp turn more than this part of the
#define WIMU_ODD_PART         0.7f    // angle (on soft ground the front wheels slide and the tractor turns less than they say)
#define WIMU_ODD_MS           1500    // ...for this long: off
#define WIMU_FIT_KMH          3.0f    // the turn that checks how it is fitted: from this speed,
#define WIMU_FIT_DEG          8.0f    // ...with the wheels turned at least this much by the tractor's turn rate,
#define WIMU_FIT_AVG_S        0.7f    // ...averaged over this
#define WIMU_FIT_MIN          0.4f    // its angle there against that one: from this... (a wheelbase set at half or twice
#define WIMU_FIT_MAX          2.5f    // ...to this   the tractor's, or the front wheels sliding, stay inside)
#define WIMU_SIGN_DPS         1.5f    // the node's direction is learned while the tractor turns faster than this (its IMU's
                                      // tremor on a straight road is no turn: it added up to "the node stands on its side")
#define WIMU_VOTE_S           0.1f    // the tractor IMU's yaws wait this long for the wheel IMU's next one
#define WIMU_FLAT_DEG         120.0f  // the tractor turned this much and the node's yaw hardly: it stands on its side
#define WIMU_TRACK_STEP       10.0f   // the GPS track against the tractor IMU, in steps of this many degrees...
#define WIMU_TRACK_DEG        45.0f   // ...judged after this many
#define WIMU_BACK_M           50.0f   // driven "backwards" this far: the two antennas swapped?
#define WIMU_SCALE_OUT_S      10.0f   // the scale beyond its limits this long: the wheelbase wrong?
#define WIMU_WAS_FAR_DEG      12.0f   // the WAS steers: this far from the wheel IMU...
#define WIMU_WAS_FAR_S        5.0f    // ...for this long: it is said (never acted on)

enum WimuState : uint8_t
{
    WS_LOST = 0,        // no frame from the node
    WS_NODE_IMU,        // the node says its IMU sends nothing
    WS_TRACTOR_IMU,     // no yaw from the tractor IMU
    WS_DIRECTION,       // drive a turn: which way both IMUs turn, and how the node is fitted
    WS_ZERO,            // the zero: drive straight above 2 km/h
    WS_READY,
    // only as wimuBlockWhy (why autosteer went off), after which the state is WS_ZERO again:
    WS_YAW_LOST,        // a gap or a jump in the node's yaw or the tractor IMU's
    WS_ODD,             // the angle did not match the GPS's
    // found wrong while learning (states again):
    WS_NO_TRACTOR_IMU,  // the tractor has no IMU of its own
    WS_FLAT,            // the node's yaw does not follow the turns
    WS_NOT_WHEEL,       // it turns with the tractor, not with the wheels
    WS_SWAPPED,         // the tractor's IMU is on the wheel and the node on the tractor
    WS_TRACTOR_SIGN,    // the tractor IMU turns against the GPS track
    WS_BACKWARDS,       // the GPS heading says it only drives backwards
    WS_NO_GPS,          // no position
    WS_COUNT
};

// ---- the node
static bool     wHeard = false;           // a frame ever
static uint32_t wLastMs = 0;              // the last frame (stamp)
static bool     wLost = true;
static uint32_t wLostCount = 0, wSayMs = 0;
static bool     wLostSaid = false;        // "lost" was said: say "back" too
static bool     wValid = false, wValidSaid = true;   // the node's "valid" bit (its IMU sends)
static int8_t   wSrc = -1;                // its IMU, from byte 7 of its valid frames: 0 a TM171, 1 the board's chip, 2 a BNO085, -1 not known
static uint32_t wFrames = 0, wFramesSec = 0, wFps = 0, wSecMs = 0;
static uint32_t wMissed = 0, wJumps = 0, wShort = 0;
static uint8_t  wSeq = 0;
static bool     wSeqHave = false;
static uint8_t  wQos = 7;
static bool     wInfoHave = false;        // its health frame (0x301, 1 Hz)
static uint32_t wInfoMs = 0;
static uint8_t  wVer = 0, wImuHz = 0, wTxFail = 0;
static uint16_t wImuBad = 0, wUpMin = 0;

// ---- a TM171 on the radio port instead (wheelOnPort3())
static uint8_t  tFr[64];                  // the frame being read
static uint8_t  tPos = 0;
static bool     tBytes = false;           // bytes arrive
static uint32_t tFirstMs = 0, tByteMs = 0;   // since when, and the last one
static uint32_t tYawMs = 0, tYawUs = 0;   // its last yaw (0 = none since the bytes began)
static float    tYaw = 0, tRate = 0;
static uint8_t  tQos = 7, tSeq = 0;
static uint32_t tNoYawMs = 0, tBad = 0;   // the last "no yaw" handed on; frames damaged on the way
static bool     tSaid = false, tNodeSaid = false;   // heard; a node heard on the CAN bus as well
static uint8_t  tSniff = 0;               // yaws heard on the port while it is set for the radio

// ---- the sums
static bool     kHave = false;            // a wheel IMU yaw to take the next change from
static float    kYaw = 0, kRate = 0;
static uint32_t kMs = 0;
static double   kSum = 0, cSum = 0;       // the wheel IMU's and the tractor IMU's changes, added up (degrees)
static double   kAcc = 0;                 // the wheel IMU's change since the tractor IMU's last yaw (for the direction)
static float    cAcc = 0, cAccS = 0;      // the tractor IMU's since the wheel IMU's last one, and the seconds of it
static bool     cHave = false;
static float    cYaw = 0;
static uint32_t cUs = 0, cSeen = 0;       // the tractor IMU's last yaw: when (micros), and imuYawUs then
static float    cRate = 0;                // the tractor IMU's turn rate as it comes (deg/s), smoothed (x yawSign: + = to the right)
static float    cRoom = WIMU_JUMP_DEG;    // the change its yaw may still make without being a jump (deg, wimuTractor)
static float    kRoom = WIMU_KN_JUMP_DEG; // the same for the wheel IMU's (wimuTake)
static uint32_t cGoodMs = 0;              // stamp: its yaw has come without a gap since then (0 = not since the last gap)
static float    cSign = 0;                // the tractor IMU's direction (yawSign) the learned values go with (0 = none yet)
static int8_t   knRel = 0;                // +1 the node turns the same way as the tractor IMU, -1 the other way, 0 not known
static float    sCorr = 0, sMag = 0;      // votes for / against, and degrees turned
static float    sTurn = 0;                // the node's turn with the tractor's (minus: against it)
static bool     wFlat = false;            // it did not turn with the tractor: on its side

// ---- how it is fitted and set (checked in the first turn, kept until a restart or another IMU)
static bool     tHave = false;            // the GPS track against the tractor IMU: a step started
static float    tTrack = 0, tAbs = 0, tSame = 0;   // its track, degrees turned, and the tractor IMU's turn with it
static double   tSum = 0;
static uint32_t tSeen = 0;
static int8_t   tProof = 0;               // 1 the tractor IMU turns with the track, -1 against it
static bool     fitHave = false;          // the sharpest steady turn since the yaws last ran without a gap:
static float    fitRef = 0, fitAvg = 0;   // ...the wheel angle from the turn rate there (and its running average)
static double   fitK = 0, fitC = 0;       // ...and the two sums there. All of them as the IMUs give them: neither one's
                                          //    direction needs to be known yet, so the first turn serves for all
static bool     fitDir = false;           // ...forward or reverse was known there
static uint8_t  wFit = 0;                 // 1 its angle there was the wheels', else what is wrong (WimuState), 0 not checked
static float    backM = 0;                // metres driven "backwards" since the last forward ones
static float    outS = 0, farS = 0;       // seconds the scale was beyond its limits; the WAS far from the wheel IMU
static bool     outSaid = false, farSaid = false;
static uint8_t  wFaultSaid = 0;           // the last of those faults said

// ---- learned (lost at a restart: learned again in the first minutes of driving)
static float    zero = 0, zeroS = 0;      // degrees; seconds learned since the start or the last loss
static float    zeroM = 0;                // ...and the metres driven meanwhile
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

// ---- as the wheel angle sensor (wasIsImu())
bool            wimuBlock = false;        // autosteer blocked: the angle not known, or not yet since the steer switch was off
uint8_t         wimuBlockWhy = WS_LOST;   // why it last went off by it
static bool     oddHave = false;          // the comparison with the GPS's angle running
static float    oddA = 0, oddG = 0;       // both averaged
static uint32_t oddMs = 0, oddLoopMs = 0; // stamp: too far apart since then; the last loop
static uint32_t wOddN = 0;                // times it went off by it
static bool     hallOk = false;           // a WAS still fitted, its voltage in range...
static float    hallDeg = 0;              // ...and its angle, with the program's settings

// ---- the history (RAM2: RAM1 is the code's and the stack's, firmware CLAUDE.md gotcha 13)
struct WimuRow
{
    uint32_t ms;
    int16_t  was, imu, ref, set, kmh, zero;   // degrees x 100 (kmh x 10, minus in reverse)
    uint8_t  flags;                           // bits: 0 ok, 1 zero learning, 2 scale learning, 3 steering, 4 standing,
                                              //       5 lost, 6 reference, 7 the wheel IMU is the wheel angle sensor
    uint8_t  wrap;                            // millis() wrapped so often before ms
};
DMAMEM static WimuRow wHist[WIMU_HIST_N];
static uint32_t wHistN = 0;               // rows written since start-up (the last WIMU_HIST_N are kept)
static uint32_t wHistMs = 0;
static uint32_t wHistLastMs = 0;           // ms of the row before, and how often millis() wrapped (every 49.7 days)
static uint8_t  wHistWrap = 0;

// A position, not just sentences: without a fix the receiver leaves the speed empty, which reads as 0, and a tractor that
// goes on turning would count as standing (its turn not added: the wheel angle wrong by all of it).
// (unsigned: an age never reads as negative, even after weeks without a fix)
FLASHMEM static bool wimuGpsFresh(uint32_t now)
{
    return ggaMs != 0 && (uint32_t)(now - ggaMs) < (uint32_t)WIMU_GPS_FRESH_MS && fixQuality[0] != '0' && fixQuality[0] != '\0';
}
FLASHMEM static bool wimuStill(uint32_t now)    { return wimuGpsFresh(now) && lastSpeedKmh < WIMU_STILL_KMH; }

FLASHMEM static void wimuSay(const char* text, bool always)
{
    const uint32_t now = millis();
    if (!always && wSayMs && now - wSayMs < WIMU_SAY_MS) return;
    wSayMs = msStamp(now);
    StatusLog.line("%s", text);
}

// Which one it is, in the Messages
FLASHMEM static const char* wimuWho() { return wheelOnPort3() ? PSTR("Wheel TM171 on the radio port") : PSTR("Wheel IMU node"); }

// The node's IMU in the Messages
FLASHMEM static const char* wimuSrcText() { return wSrc == 1 ? "its board's IMU chip" : wSrc == 0 ? "its TM171" : wSrc == 2 ? PSTR("its BNO085") : "its IMU"; }

// A yaw was lost (the node's: no frames, its IMU silent, a jump; or the tractor IMU's: a gap, a jump): the wheels or
// the tractor may have turned meanwhile, so the sums are off by that much. The zero is learned again (quickly) before
// the angle counts as known; nothing old is shown as current meanwhile.
FLASHMEM static void wimuForget()
{
    kHave = false;
    zeroEver = false;
    zeroS = zeroM = 0;
    drMeas = false;
    turnAcc = 0;                                    // (a turn made meanwhile is not measured for its drift)
    fHave = fitHave = tHave = false;
    wOk = false;
    wRefOk = wLearnZero = wLearnScale = false;
    if (wState == WS_READY) wState = WS_ZERO;
}

// The angle means something: the zero learned at least once since the sums were last forgotten (page, history)
FLASHMEM static bool wimuKnown() { return wState > WS_TRACTOR_IMU && wState != WS_NO_TRACTOR_IMU && knRel != 0 && kHave && zeroS > 0.0f; }

// The tractor IMU's direction changed (learned, or set on the Settings page): everything learned went with the old one
// (its right and left too). All of it is learned again.
FLASHMEM static void wimuRelearn()
{
    wimuForget();
    kL = kR = 1.0f;
    kLs = kRs = 0;
    eL = eR = 0;
    driftN = 0;
    wFit = 0;                                       // (how it is fitted and set is checked again too)
    tProof = 0;
    tAbs = tSame = 0;
    outS = 0;
    outSaid = false;
}

// For the tractor's direction with one antenna (zHandlers.ino dirCheck): how the node is fitted has been checked, and
// "forward and reverse were the wrong way round": what was learned meanwhile had its signs from the wrong one
FLASHMEM bool wimuFitted() { return wFit == 1; }
FLASHMEM void wimuDirTurned() { wimuRelearn(); wFaultSaid = 0; }

// The tractor IMU's new yaw (any IMU: TM171.ino and zImu.ino stamp imuYawUs when they set YawV)
FLASHMEM static void wimuTractor(uint32_t now)
{
    if (imuYawUs == cSeen) return;
    cSeen = imuYawUs;
    const float y = YawV.fValue;
    if (!cHave) { cHave = true; cYaw = y; cUs = cSeen; kAcc = 0; cAcc = cAccS = 0; return; }
    const float dt = (float)(cSeen - cUs) * 1e-6f;
    float d = wrap180(y - cYaw);
    cYaw = y;
    cUs = cSeen;
    // What the yaw may still change by: it fills at the fastest turn, and every sample takes its change out of it. (At least
    // 0.04 s of turn: samples can wait while the loop is busy, and then come together.) Standing, a change is none of the
    // tractor's and takes nothing: one put right there left no room for the first sample on the move
    const bool still = wimuStill(now);
    if (still) cRoom = WIMU_JUMP_DEG;
    else cRoom = fminf(cRoom + WIMU_JUMP_DPS * dt, WIMU_JUMP_DEG + WIMU_JUMP_DPS * fmaxf(dt, 0.04f)) - fabsf(d);
    if (dt <= 0.0f || dt * 1000.0f > (float)WIMU_TRACTOR_FRESH_MS || cRoom < 0.0f)
    {
        cRoom = WIMU_JUMP_DEG;
        // a gap (as long as wimuUpdate() calls stale) or a glitch: from here on. The turn in it is not trusted in the
        // sum, and the turn rate is old
        kAcc = 0;
        cAcc = cAccS = 0;
        cRate = 0;
        cGoodMs = 0;
        wimuForget();
        return;
    }
    if (cGoodMs == 0) cGoodMs = msStamp(now);
    if (still) d = 0.0f;                                                             // standing: drift, not a turn
    cSum += d;
    const float dH = yawSign * d;                                                    // + = to the right
    cRate += (d / dt - cRate) * fminf(1.0f, dt / 0.2f);
    if (knRel != 0 && yawSignLocked) zero += (dH >= 0.0f ? eR : eL) * dH;           // the drift per turn, as learned
    turnAcc += dH;
    // the node's direction: in a turn the wheel IMU turns with the tractor (the wheels' own turn is small beside it).
    // Only intervals the node measured count (its IMU sending, on the bus): a silent node is no vote against. The slower
    // of the two sets the pace: a TM171 on the radio port (25 Hz) beside a tractor IMU at 100 Hz has a new yaw at one in
    // four of the tractor's, and the turn of all four goes with it
    cAcc += d;
    const bool turning = knRel == 0 && lastSpeedKmh > 1.0f && fabsf(cRate) >= WIMU_SIGN_DPS && wValid && !wLost && kHave;
    if (turning && kAcc == 0.0 && (cAccS += dt) < WIMU_VOTE_S) return;
    if (turning && fabsf(cAcc) >= 0.02f && kAcc != 0.0)
    {
        sCorr += (kAcc * cAcc > 0) ? fabsf(cAcc) : -fabsf(cAcc);
        sMag  += fabsf(cAcc);
        sTurn += cAcc > 0.0f ? (float)kAcc : -(float)kAcc;
        if (sMag >= WIMU_SIGN_DEG)
        {
            if (sMag >= WIMU_FLAT_DEG && fabsf(sTurn) < 0.3f * sMag) wFlat = true;
            if (fabsf(sCorr) > 0.6f * sMag && fabsf(sTurn) > 0.5f * sMag && (sCorr > 0) == (sTurn > 0))
            {
                wFlat = false;
                knRel = sCorr > 0 ? 1 : -1;
                wimuSay(knRel > 0 ? PSTR("[status] Wheel IMU: it turns the same way as the tractor's IMU")
                                  : PSTR("[status] Wheel IMU: it turns the other way from the tractor's IMU (fitted upside down?): taken into account"), true);
            }
            else if (sMag > 360.0f) { sCorr = sMag = sTurn = 0; }
        }
    }
    kAcc = 0;
    cAcc = cAccS = 0;
}

// The tractor IMU's turns against the GPS track's (each new VTG), which knows nothing of any IMU: a yaw direction set
// wrong by hand turns the wheel angle and the angle it is compared with alike, and nothing else would show it.
FLASHMEM static void wimuTrackCheck(uint32_t now)
{
    if (vtgMs == tSeen) return;
    tSeen = vtgMs;
    if (vtgTrack[0] == '\0' || !wimuGpsFresh(now) || lastSpeedKmh < WIMU_LEARN_KMH || cGoodMs == 0) { tHave = false; return; }
    const float track = atof(vtgTrack);
    if (tHave)
    {
        const float d = wrap180(track - tTrack);
        if (fabsf(d) < WIMU_TRACK_STEP) return;
        if (fabsf(d) < 90.0f)                                       // (more: it changed between forward and reverse)
        {
            const float imu = (float)(cSum - tSum);                 // (as it comes: its direction is put in below)
            tAbs  += fabsf(d);
            tSame += d > 0.0f ? imu : -imu;
            if (tAbs > 180.0f) { tAbs *= 0.5f; tSame *= 0.5f; }     // the last turns count most
        }
    }
    tHave  = true;
    tTrack = track;
    tSum   = cSum;
}

// Each turn as the two IMUs and the GPS give it, before anything of their directions is known: the track against the
// tractor IMU, and the sharpest steady part with the wheel angle that the tractor's turn rate gives there.
FLASHMEM static void wimuTurnNote(uint32_t now, float dt, float since)
{
    wimuTrackCheck(now);
    const bool gps = wimuGpsFresh(now) && dt > 0.0f && wheelbaseM > 0.5f;
    if (gps && lastSpeedKmh >= WIMU_LEARN_KMH) backM = workingDir < 0 && epochDual ? backM + lastSpeedKmh / 3.6f * dt : 0.0f;
    // forward or reverse not known then (one antenna, the IMU's heading not aligned yet): it was the same way as the
    // straight stretch that follows only if the tractor did not stop in between
    if (fitHave && !fitDir && wimuStill(now)) fitHave = false;
    if (!gps || wFit == 1 || lastSpeedKmh < WIMU_FIT_KMH || workingDir < 0 || cGoodMs == 0 || now - cGoodMs < WIMU_RATE_SETTLE_MS) { fitAvg = 0; return; }
    const float ref = atanf(cRate * (float)DEG_TO_RAD * wheelbaseM / (lastSpeedKmh / 3.6f)) * (float)RAD_TO_DEG;
    fitAvg += (ref - fitAvg) * fminf(1.0f, dt / WIMU_FIT_AVG_S);
    if (fabsf(fitAvg) < WIMU_FIT_DEG || fabsf(ref - fitAvg) > 3.0f || (fitHave && fabsf(fitAvg) <= fabsf(fitRef))) return;
    fitHave = true;
    fitDir  = epochDual || tmHeadingUsable();
    fitRef  = fitAvg;
    fitK    = kSum;
    fitC    = cSum + cRate * since;
}

// Where the node is fitted: its angle in the sharpest steady turn, once the zero is known, against the wheel angle the
// tractor's turn rate gave there. On the knuckle the two are about the same.
FLASHMEM static void wimuFitCheck()
{
    if (!fitHave || wFit == 1 || tProof <= 0) return;
    const float x = yawSign * (float)((double)knRel * fitK - fitC) - zero, ref = yawSign * fitRef;
    const float part = x / ref;
    fitHave = false;                                                // (found wrong: the next turn is checked again)
    wFit = part >= WIMU_FIT_MIN && part <= WIMU_FIT_MAX ? 1 : part <= -WIMU_FIT_MIN ? (uint8_t)WS_SWAPPED : (uint8_t)WS_NOT_WHEEL;
    if (wFit == 1) return;
    char t[160];
    snprintf(t, sizeof(t), PSTR("[status] Wheel IMU: in a turn with the wheels at about %.0f deg (by the tractor's turn rate) it gave %.0f deg"), ref, x);
    wimuSay(t, true);
}

// The state while the angle is not known yet: what is wrong, or what it still waits for
FLASHMEM static uint8_t wimuWaitState(uint32_t now)
{
    if (tProof < 0) return WS_TRACTOR_SIGN;
    if (wFit > 1) return wFit;
    if (wFlat && knRel == 0) return WS_FLAT;
    if (backM > WIMU_BACK_M) return WS_BACKWARDS;
    if (!wimuGpsFresh(now)) return WS_NO_GPS;
    if (!yawSignLocked || knRel == 0 || (wFit == 0 && (tProof == 0 || !fitHave))) return WS_DIRECTION;
    return WS_ZERO;
}

// A fault found while learning, said once when it is found: in the Messages, and on the program's screen when it steers
FLASHMEM static void wimuFaultSay()
{
    if (wState == WS_READY) wFaultSaid = 0;
    if (wState < WS_NO_TRACTOR_IMU || wState == WS_NO_GPS || wState == wFaultSaid) return;
    wFaultSaid = wState;
    StatusLog.line(PSTR("[status] Wheel IMU: %s"), wimuStateText(wState));
    if (wasIsImu()) hwMessage(wimuStateText(wState), 6, true);
}

// The angle, the GPS reference and the learning, after each wheel IMU yaw. dt: seconds since the one before (0 = none)
FLASHMEM static void wimuUpdate(uint32_t now, float dt)
{
    wLearnZero = wLearnScale = false;
    // (and the sum's own last yaw fresh: with nothing in it yet, or its loop held, TM171lastData alone does not say so)
    const bool tractorOk = cHave && TM171DataSeen && TM171lastData < WIMU_TRACTOR_FRESH_MS && !imuFrozen &&
                           (uint32_t)(micros() - cUs) < (uint32_t)WIMU_TRACTOR_FRESH_MS * 1000u;
    if (!tractorOk)
    {
        if (imuFrozen) wimuForget();      // its yaw stood still while the tractor drove on: a turn made meanwhile may not be in it
        wState = TM171DataSeen ? WS_TRACTOR_IMU : WS_NO_TRACTOR_IMU;
        wOk = fHave = wRefOk = tHave = fitHave = false;
        return;
    }
    // the tractor IMU's yaw can be 40 ms old (25 Hz): its turn since then is taken from its rate, or the angle would
    // wobble in a turn
    float since = (float)(micros() - cUs) * 1e-6f;
    if (since < 0.0f) since = 0.0f;
    if (since > 0.06f) since = 0.06f;
    wimuTurnNote(now, dt, since);
    if (!yawSignLocked) { wState = wimuWaitState(now); wOk = fHave = wRefOk = false; wimuFaultSay(); return; }
    if (yawSign != cSign) { if (cSign != 0) wimuRelearn(); cSign = yawSign; }
    if (tAbs >= WIMU_TRACK_DEG) tProof = yawSign * tSame > 0.5f * tAbs ? 1 : -1;
    if (knRel == 0) { wState = wimuWaitState(now); wOk = fHave = wRefOk = false; wimuFaultSay(); return; }

    // the angle before the zero, + = right
    const float rateH = yawSign * cRate;                                 // the tractor's turn rate, + = to the right
    const float y = yawSign * (float)((double)knRel * kSum - cSum) - rateH * since;
    const float x = y - zero;
    wAngle = x * (x >= 0.0f ? kR : kL);

    // the GPS reference: the wheel angle the tractor's turn rate gives at its speed (forward, steady, not too sharp)
    wRefOk = wimuGpsFresh(now) && lastSpeedKmh >= WIMU_LEARN_KMH && workingDir > 0 && wheelbaseM > 0.5f &&
             cGoodMs != 0 && now - cGoodMs >= WIMU_RATE_SETTLE_MS;          // (its turn rate settled after a gap)
    if (wRefOk)
    {
        wRef = atanf(rateH * (float)DEG_TO_RAD * wheelbaseM / (lastSpeedKmh / 3.6f)) * (float)RAD_TO_DEG;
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
            zeroM = fminf(zeroM + lastSpeedKmh / 3.6f * dt, 9999.0f);
            if (zeroS >= WIMU_ZERO_USE_S && zeroM >= WIMU_ZERO_USE_M) wimuFitCheck();
            if (zeroS >= WIMU_ZERO_USE_S && zeroM >= WIMU_ZERO_USE_M && !zeroEver && wFit == 1)
            {
                zeroEver = true;
                wimuSay(wasIsImu() ? PSTR("[status] Wheel IMU: zero learned from the GPS, its angle is known - autosteer can be engaged")
                                   : PSTR("[status] Wheel IMU: zero learned from the GPS (test only: not used to steer)"), true);
                if (wasIsImu())
                {
                    // a steer switch left on keeps it blocked until it is turned off (wimuSteerCheck): say so
                    if (steerConfig.SteerSwitch && digitalRead(STEERSW_PIN) == LOW) hwMessage(PSTR("Wheel IMU ready: steer switch off and on"), 5, false);
                    else hwMessage(PSTR("Wheel IMU ready: autosteer can be engaged"), 3, false);
                }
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
            outS = ratio < 0.7f || ratio > 1.4f ? outS + dt : fmaxf(0.0f, outS - dt);
            if (outS >= WIMU_SCALE_OUT_S && !outSaid && wFit == 1)
            {
                outSaid = true;
                StatusLog.line(PSTR("[status] Wheel IMU: in gentle turns the GPS gives %.0f %% of its angle: is the wheelbase (%.2f m) right in the program's vehicle settings?"),
                               ratio * 100.0f, wheelbaseM);
                hwMessage(PSTR("Wheel IMU and GPS do not agree: check the wheelbase"), 6, true);
            }
            if (ratio < 0.7f) ratio = 0.7f;
            if (ratio > 1.4f) ratio = 1.4f;
            float& k  = xF > 0.0f ? kR : kL;
            float& ks = xF > 0.0f ? kRs : kLs;
            k += (ratio - k) * fminf(1.0f, dt / WIMU_SCALE_TAU_S);
            ks = fminf(ks + dt, 3600.0f);
        }
    }
    wOk = zeroEver;
    wState = zeroEver ? (uint8_t)WS_READY : wimuWaitState(now);
    wimuFaultSay();

    // the WAS steers and reads far from the wheel IMU: said once (a WAS plug out whose input floats inside the range)
    if (wasIsImu() || !wOk || kzBlock || cfg.wasCheckOff || lastSpeedKmh < WIMU_LEARN_KMH || fabsf(wAngle - steerAngleActual) < WIMU_WAS_FAR_DEG) farS = 0;
    else if ((farS += dt) >= WIMU_WAS_FAR_S && !farSaid)
    {
        farSaid = true;
        StatusLog.line(PSTR("[status] The WAS reads %.0f deg and the wheel IMU %.0f deg: is the WAS unplugged, or not calibrated? To steer by the wheel IMU choose it on this page: Settings, Steering, Wheel angle from"),
                       steerAngleActual, wAngle);
        hwMessage(PSTR("WAS and wheel IMU do not agree: is the WAS unplugged?"), 6, true);
    }
}

// One yaw of the wheel IMU: the 8 bytes of the node's frame (Firmware/WheelImu_Node), or the same made here from a TM171 on
// the radio port: yaw and its rate in hundredths (big end first), bit 0 = valid, a counter, the QoS, which IMU
FLASHMEM static void wimuTake(const uint8_t* b, uint32_t now)
{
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
        if (wLostSaid) { wLostSaid = false; wimuSay(wheelOnPort3() ? PSTR("[status] Wheel TM171 back on the radio port") : PSTR("[status] Wheel IMU node back on the CAN bus"), true); }
        wimuForget();
    }
    wValid = (b[4] & 1) != 0;
    // its IMU (node v2; v1 sends 0, a TM171). The node chooses one at power-up and sends 0 while it is still choosing,
    // so only valid frames tell. Another IMU than before (the node restarted with its chip, or with another plugged
    // in): it may be fitted another way up, and its scale and drift are its own, so all of it is learned again.
    if (wValid && b[7] <= 2 && (int8_t)b[7] != wSrc)
    {
        const bool changed = wSrc >= 0;
        wSrc = (int8_t)b[7];
        if (changed)
        {
            knRel = 0;
            sCorr = sMag = sTurn = 0;
            wFlat = false;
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
        if (wheelOnPort3()) snprintf(t, sizeof(t), "[status] %s: %s", wimuWho(), wValid ? PSTR("its yaw arrives") : PSTR("bytes arrive, but no yaw (a correction radio wired there?)"));
        else if (wValid) snprintf(t, sizeof(t), "[status] Wheel IMU node: %s sends again", wimuSrcText());
        else snprintf(t, sizeof(t), "[status] Wheel IMU node: %s sends nothing%s", wimuSrcText(), wSrc == 1 ? "" : " (its wire or power?)");
        wimuSay(t, false);
    }
    if (!wValid) { wimuForget(); wState = WS_NODE_IMU; return; }

    wimuTractor(now);                   // the tractor IMU's latest yaw first: both sums as fresh as they can be
    const float yaw = (float)(int16_t)(b[0] << 8 | b[1]) * 0.01f;
    kRate = (float)(int16_t)(b[2] << 8 | b[3]) * 0.01f;
    float dt = 0;
    if (kHave)
    {
        dt = (float)(now - kMs) * 0.001f;
        float d = wrap180(yaw - kYaw);
        // (the time the change took: at least 20 ms a frame, missed ones too, as frames can wait in the CAN controller; a
        // TM171 on the radio port sends at 25 Hz, and its bytes can wait too)
        const float took = fmaxf(dt, (wheelOnPort3() ? 0.04f : 0.02f) * (float)(gap + 1));
        // And over the frames together, as the tractor's (cRoom): it fills by the time between two frames, never less than
        // 10 ms, as those that waited come all at once (the first of them has the time of all). Each frame with its whole
        // allowance, a yaw put right 2 degrees at a time was the wheels turned 40 degrees in 0.2 s. A TM171 on the radio port
        // the same: one set to 100 Hz had the 40 ms of one at 25 Hz for each of its frames.
        kRoom = fminf(kRoom + WIMU_KN_JUMP_DPS * fmaxf(dt, 0.01f * (float)(gap + 1)),
                      WIMU_KN_JUMP_DEG + WIMU_KN_JUMP_DPS * fmaxf(took, 0.04f)) - fabsf(d);
        if (kRoom < 0.0f || fabsf(d) > WIMU_KN_JUMP_DEG + WIMU_KN_JUMP_DPS * took)                                 // from the new yaw on
        {
            wJumps++;
            wimuForget();
            kRoom = WIMU_KN_JUMP_DEG;
            d = 0.0f;
            dt = 0;
        }
        else if (wimuStill(now) && fabsf(kRate) < WIMU_TURNING_DPS) d = 0.0f;         // standing, wheels still: drift
        kSum += d;
        kAcc += d;
    }
    kYaw = yaw;
    kMs = now;
    kHave = true;
    wimuUpdate(now, dt);
}

// A standard CAN frame (KeyaCANBUS.ino). True when it was the wheel IMU's.
FLASHMEM bool wimuFrame(uint32_t id, const uint8_t* b, uint8_t len, uint32_t now)
{
    if (id != WIMU_CAN_YAW && id != WIMU_CAN_INFO) return false;
    if (wheelOnPort3())                 // one wheel IMU at a time: the one chosen on the Settings tab
    {
        if (!tNodeSaid) StatusLog.line(PSTR("[status] Wheel IMU node heard on the CAN bus: not used, the radio port is set for the wheel's TM171 (Settings tab)"));
        tNodeSaid = true;
        return true;
    }
    if (!wHeard)
    {
        wHeard = true;
        if (implementMode()) StatusLog.line("[status] Wheel IMU node heard on the CAN bus: not used, this module is an implement's GPS (no steering)");
        else if (wasIsImu()) StatusLog.line(PSTR("[status] Wheel IMU node heard on the CAN bus (id 0x300): autosteer steers by it once a turn and a straight stretch have set its angle"));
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
    wimuTake(b, now);
    return true;
}

// ---------------------------------------------------------------- a TM171 on the radio port (Serial3), with no node
// It sends by itself at 115200, the port's own speed: roll, pitch and yaw at about 25 Hz, its status at 1 Hz. Frames:
// AA 55, the length, the payload, a checksum (TM171.ino reads the tractor's own the same way).

// A byte: true when it ended a good frame with a yaw in it
FLASHMEM static bool wimuPort3Byte(uint8_t c)
{
    if (tPos == 0) { if (c == 0xAA) tFr[tPos++] = c; return false; }
    if (tPos == 1) { if (c == 0x55) tFr[tPos++] = c; else if (c != 0xAA) tPos = 0; return false; }
    if (tPos == 2 && (c < 4 || c + 5 > (int)sizeof(tFr))) { tBad++; tPos = 0; return false; }
    tFr[tPos++] = c;
    if (tPos < tFr[2] + 5) return false;
    const uint8_t n = tPos;
    tPos = 0;
    if (!GoodCRC(tFr, n)) { tBad++; return false; }
    if (tFr[3] == 22 && tFr[2] >= 4 + 11) tQos = tFr[17] & 7;      // its status
    if (tFr[3] != 35 || tFr[2] < 4 + 16) return false;             // roll, pitch and yaw: a time stamp and 3 floats
    float y;
    memcpy(&y, tFr + 19, sizeof(y));
    if (!isfinite(y) || fabsf(y) > 360.0f) { tBad++; return false; }
    const uint32_t us = micros();
    const float dt = (us - tYawUs) * 1e-6f;
    if (tYawMs == 0) tRate = 0;
    else if (dt > 0.002f && dt < 0.5f) tRate = wrap180(y - tYaw) / dt;
    tYaw = wrap180(y);
    tYawUs = us;
    return true;
}

FLASHMEM static void wimuPort3Take(bool valid, uint32_t now)
{
    wHeard = true;
    if (valid && !tSaid)
    {
        tSaid = true;
        StatusLog.line(wasIsImu() ? PSTR("[status] Wheel TM171 heard on the radio port (Serial3): autosteer steers by it once a turn and a straight stretch have set its angle")
                                  : PSTR("[status] Wheel TM171 heard on the radio port (Serial3): test only, its wheel angle is shown on the page, not used to steer"));
    }
    const int16_t yaw = (int16_t)lroundf(tYaw * 100.0f), rate = valid ? (int16_t)lroundf(constrain(tRate, -300.0f, 300.0f) * 100.0f) : 0;
    const uint8_t b[8] = { (uint8_t)(yaw >> 8), (uint8_t)yaw, (uint8_t)(rate >> 8), (uint8_t)rate, (uint8_t)(valid ? 1 : 0), tSeq++, tQos, 0 };
    wimuTake(b, now);
}

// The bytes that have come: from wimuLoop(), and while setup() waits for a Keya. Nothing at all for WIMU_LOST_MS is a lost
// wheel IMU, as with the node (wimuLoop). Bytes with no yaw among them (a radio wired there, its output changed) count as
// an IMU that sends nothing
FLASHMEM void wimuPort3Poll(uint32_t now)
{
    if (!wheelOnPort3()) return;
    int n = SerialRTK.available();
    if (n > 256) n = 256;                              // (the rest in the next loop)
    if (n > 0)
    {
        if (!tBytes) { tBytes = true; tFirstMs = msStamp(now); tYawMs = 0; }
        tByteMs = msStamp(now);
    }
    for (; n > 0; n--)
        if (wimuPort3Byte((uint8_t)SerialRTK.read())) { tYawMs = msStamp(now); wimuPort3Take(true, now); }
    if (!tBytes) return;
    if (tmElapsed(now, tByteMs, tYawMs ? WIMU_LOST_MS : WIMU_PORT_RADIO_MS)) { tBytes = false; tPos = 0; return; }
    if (tYawMs && !tmElapsed(tByteMs, tYawMs, WIMU_LOST_MS / 2)) return;   // (the last bytes came with the last yaw: all stopped)
    if (tmElapsed(now, tYawMs ? tYawMs : tFirstMs, tYawMs ? WIMU_LOST_MS : WIMU_PORT_START_MS) && now - tNoYawMs >= WIMU_PORT_NOYAW_MS)
    {
        tNoYawMs = now;
        wimuPort3Take(false, now);
    }
}

// The port set for the radio: a TM171 wired there is told once, as its bytes go to the GPS receiver like corrections
FLASHMEM void wimuPort3Sniff(const uint8_t* d, int n)
{
    if (tSniff >= 3 || implementMode()) return;
    for (int i = 0; i < n && tSniff < 3; i++)
        if (wimuPort3Byte(d[i]) && ++tSniff == 3)
            StatusLog.line(PSTR("[status] A TM171 sends on the radio port (Serial3), and the port is set for a correction radio: for the wheel's TM171, change Radio port on the Settings tab"));
}

// The choice changed on the page: another IMU or none, so nothing learned with the one before counts
FLASHMEM void wimuPort3Changed()
{
    while (SerialRTK.available() > 0) SerialRTK.read();
    tPos = tSniff = 0;
    tBytes = tSaid = tNodeSaid = false;
    tYawMs = tBad = 0;
    tQos = 7;
    wHeard = wLostSaid = wValid = wSeqHave = wInfoHave = false;
    wLost = wValidSaid = true;
    wSrc = -1;
    wQos = 7;
    wFps = wFramesSec = wFrames = wMissed = wJumps = wShort = wLostCount = 0;
    knRel = 0;
    sCorr = sMag = sTurn = 0;
    wFlat = false;
    wimuRelearn();
    wState = WS_LOST;
}

// ---------------------------------------------------------------- as the wheel angle sensor (Autosteer.ino, wasIsImu())
// The names of WimuState for the program's screen (60 characters; 45 for those that also follow "Autosteer off: ") and the
// Messages. A table of characters in flash: a switch of returns would be a table of pointers in RAM1 (gcc's CSWTCH).
static const char WIMU_WHY[WS_COUNT][60] PROGMEM = {
    "wheel IMU not on the CAN bus (cable, power?)",
    "wheel IMU: the node's IMU sends nothing",
    "no yaw from the tractor IMU (wire, power?)",
    "wheel IMU: drive a turn of 90 deg or more",
    "wheel IMU: drive straight 5 m (its zero)",
    "",
    "wheel IMU: a gap or a jump in an IMU's yaw",
    "wheel IMU does not match the GPS (loose?)",
    "the wheel IMU needs the tractor's own IMU: none found",
    "wheel IMU does not see the turns: fit it lying flat",
    "wheel IMU does not turn with the wheels: on the knuckle?",
    "the wheel IMU and the tractor's IMU are swapped",
    "tractor IMU against the GPS: wrong yaw direction set",
    "GPS says the tractor drives backwards: antennas swapped?",
    "wheel IMU: waits for the GPS (no position)"};

static const char WIMU_WHY_PORT[2][48] PROGMEM = {          // the first two with a TM171 on the radio port
    "no yaw from the wheel's TM171 (wire, power?)",
    "wheel TM171: no yaw (a radio on its port?)"};

const char* wimuStateText(uint8_t why)
{
    if (why >= WS_COUNT) why = WS_LOST;
    return why <= WS_NODE_IMU && wheelOnPort3() ? WIMU_WHY_PORT[why] : WIMU_WHY[why];
}

// Its angle against the one the GPS heading gives, driving forward: true when they stay too far apart
FLASHMEM static bool wimuOdd(uint32_t now)
{
    const uint32_t gap = now - oddLoopMs;
    oddLoopMs = now;
    if (!wimuGpsFresh(now) || !wheelAngleGPSOk || lastSpeedKmh < WIMU_ODD_KMH || workingDir < 0) { oddHave = false; return false; }
    if (!oddHave || gap > 200) { oddHave = true; oddA = wAngle; oddG = wheelAngleGPS; oddMs = 0; return false; }
    const float k = (float)gap * 0.001f / WIMU_ODD_AVG_S;
    oddA += (wAngle - oddA) * k;
    oddG += (wheelAngleGPS - oddG) * k;
    if (fabsf(oddA - oddG) <= fmaxf(WIMU_ODD_DEG, WIMU_ODD_PART * fabsf(oddA))) { oddMs = 0; return false; }
    if (!oddMs) oddMs = msStamp(now);
    return now - oddMs >= WIMU_ODD_MS;
}

// Every steering loop (40 or 100 Hz). True: autosteer must stay off. Like the Keya's zero (zKeyaZero.ino): blocked while
// the angle is not known and, with a steer switch, until the switch has been seen off.
FLASHMEM bool wimuSteerCheck(bool used)
{
    static bool    offHave = false;       // the program's WAS offset, to say that it does nothing when it is changed
    static int16_t off = 0;
    if (!used) { wimuBlock = oddHave = offHave = false; return false; }
    const uint32_t now = millis();
    if (offHave && off != steerSettings.wasOffset)
    {
        StatusLog.line(PSTR("[status] The program's WAS offset was changed: not used, the wheel IMU finds straight ahead by the GPS"));
        hwMessage(PSTR("WAS offset not used: the wheel IMU finds its zero itself"), 5, false);
    }
    offHave = true;
    off = steerSettings.wasOffset;
    // (its age here too, not only in wimuLoop(): an old angle is never steered by, whatever held the loop)
    bool known = wOk && !wLost && !tmElapsed(now, wLastMs, WIMU_LOST_MS);
    uint8_t why = wState == WS_READY ? (uint8_t)WS_LOST : wState;
    if (known && wimuOdd(now))
    {
        StatusLog.line(PSTR("[status] Wheel IMU: %.1f deg while the GPS heading gives %.1f deg, for %.1f s: an IMU loose or stopped? - autosteer blocked until its zero is learned again (drive straight)"),
                       oddA, oddG, WIMU_ODD_MS / 1000.0f);
        wOddN++;
        why = WS_ODD;
        known = false;
        wimuForget();
    }
    if (!known)
    {
        oddHave = false;
        if (!wimuBlock) wimuBlockWhy = why == WS_ZERO ? (uint8_t)WS_YAW_LOST : why;   // (its zero is only forgotten by those)
        wimuBlock = true;
    }
    else if (wimuBlock && (!steerConfig.SteerSwitch || digitalRead(STEERSW_PIN) == HIGH)) wimuBlock = false;
    return wimuBlock;
}

float wimuSteerAngle() { return (wState == WS_ZERO || wState == WS_READY) && wimuKnown() ? wAngle : 0.0f; }

FLASHMEM const char* wimuBlockText() { return wimuStateText(wOk && !wLost ? (uint8_t)WS_READY : wState); }

FLASHMEM bool wimuFault() { return wasIsImu() && (wLost || !wValid || wState == WS_TRACTOR_IMU || wState == WS_NO_TRACTOR_IMU); }

// A WAS still fitted while the wheel IMU steers: its angle as Autosteer.ino computes it, for the page and the history (so
// the two can be compared). Without one the open input reads anything
FLASHMEM void wimuWasNote(int16_t raw)
{
    wasRaw   = raw;
    wasVolts = raw * WAS_V_PER_COUNT;
    hallOk   = wasVolts >= WAS_LOW_V && wasVolts <= WAS_HIGH_V;
    const float pos = (float)(raw - 6805);
    hallDeg = steerConfig.InvertWAS ? (pos - steerSettings.wasOffset) / -wasCpd() : (pos + steerSettings.wasOffset) / wasCpd();
    if (hallDeg < 0) hallDeg *= steerSettings.AckermanFix;
}

// The choice changed on the page: the zero is learned again, on the straight the user drives next, before it steers; a Keya
// without a WAS too, as its zero was not followed meanwhile
FLASHMEM void wimuFromChanged()
{
    wimuForget();
    keyaZeroForget(PSTR("the wheel angle sensor was changed on the web page"));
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
    wimuPort3Poll(now);
    if (!wHeard || implementMode()) return;
    if (imuYawUs != cSeen) wimuTractor(now);   // (a new tractor IMU yaw: the work is in the flash, RAM1 is short)
    if (!wLost && tmElapsed(now, wLastMs, WIMU_LOST_MS))
    {
        wLost = true;
        wimuForget();
        wState = WS_LOST;
        wLostCount++;
        if (!wLostSaid) { wLostSaid = true; wimuSay(wheelOnPort3() ? PSTR("[status] Wheel TM171 on the radio port lost (nothing for 0.2 s): its wire or power?")
                                                                              : PSTR("[status] Wheel IMU node lost (no frame for 0.2 s): its CAN cable or power?"), false); }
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
        r.was   = !wasIsImu() ? wimuCent(steerAngleActual, 100.0f) : hallOk ? wimuCent(hallDeg, 100.0f) : WIMU_NONE;
        r.imu   = known ? wimuCent(wAngle, 100.0f) : WIMU_NONE;
        r.ref   = wRefOk ? wimuCent(wRef, 100.0f) : WIMU_NONE;
        r.set   = wimuCent(steerAngleSetPoint, 100.0f);
        r.kmh   = wimuCent(lastSpeedKmh * (workingDir < 0 ? -1.0f : 1.0f), 10.0f);
        r.zero  = known ? wimuCent(zero, 100.0f) : WIMU_NONE;
        r.flags = (wOk ? 1 : 0) | (wLearnZero ? 2 : 0) | (wLearnScale ? 4 : 0) | (watchdogTimer < WATCHDOG_THRESHOLD ? 8 : 0) |
                  (wimuStill(now) ? 16 : 0) | (wLost ? 32 : 0) | (wRefOk ? 64 : 0) | (wasIsImu() ? 128 : 0);
        r.wrap  = wHistWrap;
        wHistN++;
    }
}

// ---------------------------------------------------------------- web page
static const char WIMU_NAMES[WS_COUNT][14] PROGMEM = {"lost", "nodeImu", "tractorImu", "direction", "zero", "ready", "yawLost", "odd",
    "noTractorImu", "flat", "notWheel", "swapped", "tractorSign", "backwards", "noGps"};

FLASHMEM void wimuJson(Json& j, uint32_t now)
{
    j.obj("wimu");
    j.bo("heard", wHeard);
    j.bo(PSTR("port"), wheelOnPort3());                // it is a TM171 on the radio port, not a node
    if (wHeard)
    {
        j.bo("impl", implementMode());
        j.bo("lost", wLost);
        j.i("ago", (long)(now - wLastMs));
        j.str("state", WIMU_NAMES[wState < WS_COUNT ? wState : (uint8_t)WS_LOST]);
        j.str(PSTR("text"), wimuStateText(wState));    // what it waits for or what is wrong, in words ("": ready)
        j.bo(PSTR("fit"), wFit == 1);                  // checked in a turn: on the knuckle, the right way
        j.bo("known", wimuKnown());
        j.num("angle", wAngle, 2);
        j.bo("ok", wOk);
        j.num("diff", wAngle - (wasIsImu() ? hallDeg : steerAngleActual), 2);   // against the WAS (or the Keya's angle) as Autosteer.ino has it
        if (wasIsImu())                                // a WAS still fitted, read but not used
        {
            j.bo(PSTR("wasOk"), hallOk);
            j.num(PSTR("was"), hallDeg, 2);
            j.u(PSTR("odd"), wOddN);
        }
        j.num("ref", wRef, 2);
        j.bo("refOk", wRefOk);
        j.num("zero", zero, 2);
        j.num("zeroS", zeroS, 0);
        j.num(PSTR("zeroM"), zeroM, 0);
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
        j.i("src", wSrc);                              // its IMU: 0 a TM171, 1 the board's chip, 2 a BNO085, -1 not known yet
        if (wInfoHave)
        {
            j.u("ver", wVer);
            j.u("imuHz", wImuHz);
            j.u("imuBad", wImuBad);
            j.u("upMin", wUpMin);
            j.u("txFail", wTxFail);
            j.i("infoAgo", (long)(now - wInfoMs));
        }
        if (wheelOnPort3()) j.u(PSTR("bad"), tBad);     // the frames damaged on the way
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
