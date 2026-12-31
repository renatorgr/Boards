/* zKeyaZero.ino - the wheel zero of a Keya motor used without a WAS.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr. The idea (find where the wheels point straight while the tractor
   drives straight, and keep autosteer off until then) comes from the Keya auto-zero of Flodu81's AIO_ECU_Keya_WasKeyaFiltre
   and its port in DanielSGAB's TFF firmware; none of their code is used (Flodu81's has no licence). Written anew here.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zKeyaZero.ino
// A Keya with the WAS on "Differential" in AgOpenWeb (no WAS on the board, Autosteer.ino keyaWas): the wheel angle is the
// motor's position / counts per degree. The Keya counts its position from where the motor was when it got its power, so
// that position says nothing about where straight ahead is. Until 21 Dec 2026 the firmware took the power-up position
// as straight ahead and corrected it slowly from the GPS: with the wheels turned at power-up, autosteer could start with
// the angle several degrees wrong. Now:
//   1. No zero yet (start-up, or the Keya's heartbeat was lost: it may have lost its power and its count): autosteer is
//      blocked, and the program's screen says to drive straight when it asks to steer.
//   2. The zero is found while driving forward above KZ_MIN_KMH with the steering wheel still (the motor's angle within
//      KZ_STEADY_DEG) for KZ_WINDOW_M (and at least KZ_WINDOW_MIN_MS): the wheel angle from the GPS heading
//      (zHandlers.ino, the turn rate of the dual heading or the aligned IMU heading and the speed) averaged over that
//      distance must be within KZ_STRAIGHT_DEG, and the zero is the difference between the two averages. Each epoch
//      counts by the distance it covered, so the average of the GPS angle is the wheelbase x the heading's change over
//      the whole stretch / its length: the noise of each epoch cancels, and what is left is the heading's error at
//      the two ends over the length driven. A distance, not a time: the same error (about 0.2 deg with a dual
//      heading over 5 m) at any speed.
//   3. Then the zero follows the GPS wheel angle slowly (time constant KZ_FOLLOW_S, forward, within KZ_FOLLOW_MAX_DEG),
//      as before, for the motor's slow slip.
//   4. "The wheels are straight now" on the web page sets it at once (autosteer off).
// AgOpenWeb's Invert WAS on, as in the AiO firmware: nothing is learned from the GPS (only the button sets the zero).
// The texts are in flash (PSTR): on the Teensy 4.1 a string constant otherwise takes RAM1, which the stack needs.

#define KZ_MIN_KMH          2.5f    // the zero is found and followed above this GPS speed
#define KZ_WINDOW_M         5.0f    // driving straight and steady this far finds it (7 s at 2.5 km/h, 2 s at 9 km/h)
#define KZ_WINDOW_MIN_MS    2000    // ...and at least this long
#define KZ_WINDOW_MIN_N     8       // with at least this many GPS epochs
#define KZ_STEADY_DEG       1.0f    // the motor's angle may move this much in the window (wheel degrees)
#define KZ_STRAIGHT_DEG     2.0f    // the window's average GPS wheel angle within this: straight
#define KZ_EPOCH_GAP_MS     500     // epochs further apart start the window again
#define KZ_FOLLOW_S         20.0f   // then the zero follows the GPS wheel angle with this time constant
#define KZ_FOLLOW_MAX_DEG   10.0f   // ...while the wheel angle is within this

enum KeyaZeroWait : uint8_t
{
    KZW_SLOW = 0,       // slower than KZ_MIN_KMH (0: the variable stays out of the initialised RAM1 data)
    KZW_REVERSE,        // reversing
    KZW_HEADING,        // no heading turning believably (no dual heading, no aligned IMU)
    KZW_TURNING,        // the window's average GPS wheel angle is not straight
    KZW_MOVING,         // the steering wheel moves
    KZW_INVERT,         // Invert WAS on in the program: only the button
    KZW_DRIVING,        // driving straight: the window is filling
    KZW_NONE            // (found)
};

bool     kzKnown     = false;   // the zero is known since the Keya's last heartbeat loss
bool     kzBlock     = false;   // autosteer blocked by it
float    kzOffset    = 0;       // degrees added to the motor's angle
uint8_t  kzHow       = 0;       // 1 found driving straight, 2 the web page's button
uint32_t kzAtMs      = 0;       // when it was found (msStamp)
float    kzAtOffset  = 0;       // its value then (the page shows how far it has followed since)
uint32_t kzFound     = 0;       // times found since start-up
uint32_t kzForgotten = 0;       // times forgotten
uint8_t  kzWait      = KZW_SLOW;  // why it is not found yet
float    kzErr       = 0;       // after: the GPS wheel angle minus ours, averaged (deg)
static uint32_t kzWinMs = 0, kzPrevMs = 0;
static uint16_t kzWinN  = 0;
static float    kzSumG = 0, kzSumM = 0, kzMinM = 0, kzMaxM = 0, kzDist = 0;   // sums weighted by metres, metres

// The Keya used as the wheel angle sensor (Autosteer.ino keyaWas); not while the wheel IMU is (zWheelImu.ino)
static bool keyaAsWas() { return isKeya && !steerConfig.SingleInputWAS && !wasIsImu() && !implementMode(); }   // (an implement steers nothing)

// The motor's angle: its position (plus the program's WAS offset) / counts per degree, as Autosteer.ino computes it
static float keyaMotorAngle()
{
    return (float)(keyaSteeringPosition + steerSettings.wasOffset) / steerSettings.steerSensorCounts;
}

// A GPS wheel angle on the motor's scale: the steering loop takes a left angle times the program's Ackermann % after the
// zero. Compared as it is, a long bend to the left moved a right zero with any Ackermann but 100 %. left: by an angle with no
// noise (the average, ours). By each epoch's own sign only the noise to the left was scaled, and the zero moved on a straight.
static float onMotorScale(float gps, bool left)
{
    return left && steerSettings.AckermanFix > 0.1f ? gps / steerSettings.AckermanFix : gps;
}

// The steering loop (Autosteer.ino): the wheel angle from the motor's angle
float keyaZeroAngle(float motorAngle)
{
    return motorAngle + kzOffset;
}

FLASHMEM static void kzFoundNow(uint8_t how, float offset, uint32_t now, float kmh, float metres, float secs)
{
    kzOffset   = offset;
    kzAtOffset = offset;
    kzKnown    = true;
    kzHow      = how;
    kzAtMs     = msStamp(now);
    kzFound++;
    kzWait     = KZW_NONE;
    kzErr      = 0;
    if (how == 1)
    {
        StatusLog.line(PSTR("[status] Keya wheel zero found driving straight (%.1f m in %.1f s, %.1f km/h): %+.1f deg on the motor's angle - autosteer can be engaged"),
                       metres, secs, kmh, offset);
        // a steer switch left on keeps it blocked until it is turned off (keyaZeroCheck): say so
        if (steerConfig.SteerSwitch && digitalRead(STEERSW_PIN) == LOW) hwMessage(PSTR("Keya zero found: steer switch off and on"), 5, false);
        else hwMessage(PSTR("Keya wheel zero found: autosteer can be engaged"), 3, false);
    }
    else StatusLog.line(PSTR("[web] Keya wheel zero set on the web page (the wheels straight): %+.1f deg on the motor's angle"), offset);
}

// The Keya's heartbeat was lost (KeyaCANBUS.ino keyaCheck): it may have lost its power and started counting from 0 again
FLASHMEM void keyaZeroForget(const char* why)
{
    kzWinN = 0;
    if (!kzKnown) { kzWait = KZW_SLOW; return; }
    kzKnown = false;
    kzForgotten++;
    kzWait = KZW_SLOW;
    if (keyaAsWas()) StatusLog.line(PSTR("[status] Keya wheel zero forgotten (%s): autosteer blocked until it is found again (drive straight)"), why);
}

// Forward and reverse were the wrong way round (zHandlers.ino dirCheck, one antenna): a zero found while the tractor was
// backed out has its bend's sign wrong, up to twice KZ_STRAIGHT_DEG off. One set on the web page is kept.
FLASHMEM void keyaZeroDirTurned()
{
    if (kzHow == 1) keyaZeroForget(PSTR("forward and reverse were the wrong way round"));
    else kzWinN = 0;
}

// Web page: "The wheels are straight now" (zWeb.ino, only with autosteer off). False (and why) when not possible.
FLASHMEM bool keyaZeroSetNow(const char** why)
{
    if (!keyaAsWas()) { *why = PSTR("only for a Keya without a WAS (the WAS on Differential in the program)"); return false; }
    if (keyaLost)     { *why = PSTR("the Keya does not answer"); return false; }
    keyaZeroCheck(true);         // counts per degree changed since the last steering pass: the old zero put right first, not this one after
    kzFoundNow(2, -keyaMotorAngle(), millis(), lastSpeedKmh, 0, 0);
    return true;
}

// Every GPS epoch (zHandlers.ino), after the wheel angle from the heading
FLASHMEM void keyaZeroEpoch(uint32_t now)
{
    if (!keyaAsWas() || keyaLost) { kzWinN = 0; kzPrevMs = 0; return; }
    const uint32_t gap = kzPrevMs ? now - kzPrevMs : 0;
    kzPrevMs = now;
    uint8_t bad = KZW_NONE;
    if (steerConfig.InvertWAS)                    bad = KZW_INVERT;
    else if (!wheelAngleGPSOk)                    bad = lastSpeedKmh < KZ_MIN_KMH ? KZW_SLOW : KZW_HEADING;
    else if (lastSpeedKmh < KZ_MIN_KMH)           bad = KZW_SLOW;
    else if (workingDir < 0)                      bad = KZW_REVERSE;
    const float m = keyaMotorAngle();
    if (kzKnown)
    {
        // follow slowly (as the AiO firmware did, now per GPS epoch and only forward, near straight)
        if (bad != KZW_NONE || gap == 0 || gap > KZ_EPOCH_GAP_MS || fabsf(m + kzOffset) > KZ_FOLLOW_MAX_DEG) return;
        const float ours = m + kzOffset;
        const float diff = onMotorScale(wheelAngleGPS, ours < 0) - ours;
        const float k    = (gap / 1000.0f) / KZ_FOLLOW_S;
        kzOffset += diff * k;
        kzErr = kzErr * 0.95f + diff * 0.05f;
        return;
    }
    if (bad != KZW_NONE) { kzWait = bad; kzWinN = 0; return; }
    if (gap > KZ_EPOCH_GAP_MS) kzWinN = 0;
    // the steering wheel moved: start again from here (the page says why for half a second)
    if (kzWinN > 0 && (fmaxf(kzMaxM, m) - fminf(kzMinM, m)) > KZ_STEADY_DEG) { kzWait = KZW_MOVING; kzWinN = 0; }
    // the first epoch only starts the stretch; each later one counts by the metres since the one before (its GPS angle
    // is the heading's change over those metres)
    const float ds = kzWinN == 0 ? 0.0f : lastSpeedKmh / 3.6f * (gap / 1000.0f);
    if (kzWinN == 0) { kzWinMs = now; kzSumG = 0; kzSumM = 0; kzDist = 0; kzMinM = m; kzMaxM = m; }
    kzSumG += wheelAngleGPS * ds;
    kzSumM += m * ds;
    kzDist += ds;
    kzMinM = fminf(kzMinM, m);
    kzMaxM = fmaxf(kzMaxM, m);
    kzWinN++;
    if ((kzWait != KZW_MOVING && kzWait != KZW_TURNING) || now - kzWinMs >= 500) kzWait = KZW_DRIVING;
    if (kzDist < KZ_WINDOW_M || now - kzWinMs < KZ_WINDOW_MIN_MS || kzWinN < KZ_WINDOW_MIN_N) return;
    const float g = kzSumG / kzDist, mm = kzSumM / kzDist;
    if (fabsf(g) > KZ_STRAIGHT_DEG) { kzWait = KZW_TURNING; kzWinN = 0; return; }
    kzFoundNow(1, onMotorScale(g, g < 0) - mm, now, lastSpeedKmh, kzDist, (now - kzWinMs) / 1000.0f);
}

// The steering loop (40 or 100 Hz, Autosteer.ino), with "the Keya is the wheel angle sensor". True: autosteer must stay
// off. Like the Keya check (KeyaCANBUS.ino): blocked while the zero is not known and, with a steer switch, until the
// switch has been seen off (so autosteer does not start by itself when the zero is found).
bool keyaZeroCheck(bool keyaWas)
{
    // the program's counts per degree changed: the zero was found with the old ones (the angle where it was found stays 0)
    static float counts = 0;
    const float c = steerSettings.steerSensorCounts;
    if (c > 0 && c != counts)
    {
        if (kzKnown && counts > 0) { kzOffset *= counts / c; kzAtOffset *= counts / c; }
        counts = c;
    }
    if (!keyaWas) { kzBlock = false; return false; }
    if (!kzKnown) kzBlock = true;
    else if (kzBlock && (!steerConfig.SteerSwitch || digitalRead(STEERSW_PIN) == HIGH)) kzBlock = false;
    return kzBlock;
}

// Its names for the page, in the order of KeyaZeroWait. A table of characters in flash: a switch of returns would be a
// table of pointers in RAM1 (gcc's CSWTCH).
static const char KZW_NAMES[][8] PROGMEM = {"slow", "reverse", "heading", "turning", "moving", "invert", "driving", ""};

// Web page: the steering card (inside "keya", KeyaCANBUS.ino keyaJson)
FLASHMEM void keyaZeroJson(Json& j, uint32_t now)
{
    j.obj(PSTR("zero"));
    j.bo(PSTR("known"), kzKnown);
    j.bo(PSTR("block"), kzBlock);
    j.i(PSTR("how"), kzHow);
    j.i(PSTR("ago"), kzKnown ? (long)((now - kzAtMs) / 1000) : -1);   // s
    j.num(PSTR("off"), kzOffset, 2);
    j.num(PSTR("moved"), kzKnown ? kzOffset - kzAtOffset : 0, 2);       // followed since found
    j.num(PSTR("err"), kzErr, 2);
    j.str(PSTR("wait"), KZW_NAMES[kzKnown || kzWait > KZW_NONE ? KZW_NONE : kzWait]);
    j.num(PSTR("fill"), !kzKnown && kzWinN ? kzDist : 0, 1);            // metres of the stretch so far
    j.num(PSTR("need"), KZ_WINDOW_M, 0);
    j.u(PSTR("found"), kzFound);
    j.u(PSTR("forgot"), kzForgotten);
    j.close();
}
