/* AutosteerPID.ino - steering PID, the left / right balance and output (Cytron, IBT2, Danfoss, Keya).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   From the AgOpenGPS AiO v4 Teensy firmware (AgOpenGPS project), as in
   Balázs Gunics' fork of the AgOpenGPS boards (github.com/gunicsba/agopengps_boards, firmware V4.1).
   Change by Claude (Anthropic) 2026 for renatorgr (v4.5_AiO_WEB): the Keya gets its speed and
   enable / disable as in the AiO firmware 27.04.2025 (SteerKeya, KeyaCANBUS.ino).
   The soft start (steerRamp) is after the one of the AgOpenGPS AiO 26 firmware (AutosteerProcessor.cpp, GPL v3).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Soft start (web page, Settings > Steering; off by default). When autosteer engages, the output
// rises from 0 to the PID value over the time set; on a hard step (from about minPWM to about
// highPWM) or a reversal it rises again over half that time. Linear, as the AiO 26 default.
static uint8_t  rampMode = 0;      // 0 = steering off, 1 = soft start, 2 = soft step / reversal, 3 = normal
static uint32_t rampMs   = 0;      // when the ramp began
static int16_t  rampLast = 0;      // the PID value of the last loop (before the ramp)

// Autosteer.ino, steering off: the next engage starts with the soft start
void steerRampReset()
{
    rampMode = 0;
    rampLast = 0;
}

// sideLo: the Min To Move of the side driven to (steerSideMin; a Keya set soft: what it gets of it), the least the ramp gives
static int16_t steerRamp(int16_t pwm, int16_t sideLo)
{
    const uint32_t startMs = (uint32_t)cfg.softStartX10ms * 10;
    if (startMs == 0) { rampMode = 3; rampLast = pwm; return pwm; }
    const uint32_t now = millis();
    const int16_t hi = steerSettings.highPWM, lo = steerSettings.minPWM;
    if (rampMode == 0) { rampMode = 1; rampMs = now; }
    else if (rampMode == 3)
    {
        const int16_t th = (hi - lo) / 3;
        const bool hardStep = abs(pwm) > hi - th && abs(rampLast) < lo + th;
        const bool reversal = ((rampLast > 0 && pwm < 0) || (rampLast < 0 && pwm > 0)) && abs(pwm) > lo + 20;
        if (hardStep || reversal) { rampMode = 2; rampMs = now; }
    }
    rampLast = pwm;
    if (rampMode == 3) return pwm;
    const uint32_t dur = rampMode == 1 ? startMs : startMs / 2;
    const uint32_t el  = now - rampMs;
    if (el >= dur) { rampMode = 3; return pwm; }
    int16_t out = (int16_t)((float)pwm * (float)el / (float)dur);
    // keep at least that side's Min To Move, so the valve / motor moves at all during the ramp (a side with an extra
    // Min To Move was held under it, at the setting's, for the start of the ramp)
    const int16_t floorPwm = abs(pwm) < sideLo ? abs(pwm) : sideLo;
    if (pwm != 0 && abs(out) < floorPwm) out = pwm > 0 ? floorPwm : -floorPwm;
    return out;
}

// Left / right balance (README "Left / right balance"). A steering can turn faster one way at the same output (a
// single-rod cylinder: less oil fills the rod side) or need more to start one way (a valve's spool). AgOpenWeb's
// steer wizard measures both sides and sends the two values in PGN 251 (Autosteer.ino). The side is the way the
// WHEELS are driven, before the motor direction: the PID's output + = the angle must go down = to the left.
// With both at 0 every output is as before, bit for bit.
#define SIDE_LIMIT 50

static int8_t sideClamp(int8_t v) { return v > SIDE_LIMIT ? SIDE_LIMIT : v < -SIDE_LIMIT ? -SIDE_LIMIT : v; }

// PGN 251 bytes 10 and 11: kept within -50..50, a line in the Messages when they change (not time-critical: in flash)
FLASHMEM void steerSideTake(int8_t balance, int8_t minExtra)
{
    const int8_t b = sideClamp(balance), m = sideClamp(minExtra);
    if (b == sideBalance && m == sideMinExtra) return;
    sideBalance = b;
    sideMinExtra = m;
    char bal[64] = "", min[48] = "";
    if (b) snprintf(bal, sizeof(bal), "the %s side driven at %d %% above its Min To Move", b < 0 ? "left" : "right", 100 - abs(b));
    if (m) snprintf(min, sizeof(min), "the %s side's Min To Move +%d", m < 0 ? "left" : "right", abs(m));
    if (!b && !m)
        StatusLog.line("[status] Left / right balance: both sides the same");
    else
        StatusLog.line("[status] Left / right balance from the program: %s%s%s%s", bal, b && m ? ", " : "", min,
                       b != balance || m != minExtra ? " (limited to 50)" : "");
}

// The Min To Move of the side the wheels are driven to (toRight: to the right)
int16_t steerSideMin(bool toRight)
{
    const int extra = toRight ? sideMinExtra : -sideMinExtra;
    const int m = steerSettings.minPWM + (extra > 0 ? extra : 0);
    return m > 255 ? 255 : m;
}

// The share (%) of the drive above Min To Move that side gets
int16_t steerSidePct(bool toRight)
{
    const int b = toRight ? sideBalance : -sideBalance;
    return b > 0 ? 100 - b : 100;
}

// The most that side is driven: the Max Limit, less the balance (never more)
int16_t steerSideMax(bool toRight)
{
    const int16_t hi = steerSettings.highPWM, lo = steerSideMin(toRight);
    if (hi <= lo) return hi;
    return lo + (int16_t)(((int32_t)(hi - lo) * steerSidePct(toRight) + 50) / 100);
}

// AiO_WEB: a Keya soft near the set point (Settings tab, off by default; README "A Keya that shakes on the line"). A Keya
// turns at any speed it is asked for, so its whole Min To Move either side of the set point throws the wheels from one side
// to the other. With a step chosen, Min To Move comes in little by little: none at the set point, all of it from the step's
// error on. Only a Keya: a valve below its Min To Move does not turn the wheels at all, they would stop short of the angle
unsigned keyaSoftX10() { return keyaSoft == 1 ? 5 : keyaSoft == 2 ? 10 : keyaSoft == 3 ? 20 : keyaSoft == 4 ? 30 : 0; }
static int16_t keyaSoftMin(int16_t sideMin, float error)
{
    const float within = isKeya ? keyaSoftX10() * 0.1f : 0.0f;
    return error < within ? (int16_t)((float)sideMin * error / within + 0.5f) : sideMin;
}

void calcSteeringPID(void)
{
    // AiO_WEB: a tractor steered through its own CAN bus: the step of the commanded curve instead (zTractorCan.ino)
    if (tractorSteer()) { pwmDrive = pwmAsk = tcanPid(steerAngleError); return; }

    //Proportional only
    pValue = steerSettings.Kp * steerAngleError;
    // AiO_WEB: within 16 bits, or a high gain with a wild set point (Kp 255, 130 degrees off) drove the wheels the other way
    pwmDrive = (int16_t)constrain(pValue, -32000.0f, 32000.0f);

    errorAbs = abs(steerAngleError);
    int16_t newMax = 0;

    // AiO_WEB: the Min To Move of the side the wheels are driven to (left / right balance, above); its low PWM and
    // slope near the set point as PGN 252 makes them from the setting (Min x 1.2), so a side that needs more to
    // start is not held under it there
    const bool toRight = pwmDrive < 0;
    const int16_t sideMin = steerSideMin(toRight);
    float lowSide = steerSettings.lowPWM, perDegSide = highLowPerDeg;
    if (sideMin != steerSettings.minPWM)
    {
        const float t = (float)sideMin * 1.2f;
        lowSide = t < 255 ? (float)(uint8_t)t : 255.0f;
        perDegSide = ((float)steerSettings.highPWM - lowSide) / LOW_HIGH_DEGREES;
    }

    if (errorAbs < LOW_HIGH_DEGREES)
    {
        newMax = (errorAbs * perDegSide) + lowSide;
    }
    else newMax = steerSettings.highPWM;
    // AiO_WEB: never above the Max Limit. With Min To Move above it the low PWM (Min x 1.2) is above it too, and the
    // PWM went up to that (215 with Max Limit 100; Teensy harness, min-above-max-pwm)
    if (newMax > steerSettings.highPWM) newMax = steerSettings.highPWM;

    //add min throttle factor so no delay from motor resistance.
    const int16_t minNow = keyaSoftMin(sideMin, errorAbs);    // AiO_WEB: all of it, but for a Keya set soft near the set point
    if (pwmDrive < 0) pwmDrive -= minNow;
    else if (pwmDrive > 0) pwmDrive += minNow;

    //Serial.print(newMax); //The actual steering angle in degrees
    //Serial.print(",");

    //limit the pwm drive
    if (pwmDrive > newMax) pwmDrive = newMax;
    if (pwmDrive < -newMax) pwmDrive = -newMax;

    // AiO_WEB: the side that turns faster gets only its share of the drive above its Min To Move, so both sides
    // answer alike; it only ever lowers the output (left / right balance, above)
    const int16_t sidePct = steerSidePct(toRight);
    if (sidePct < 100 && pwmDrive != 0)
    {
        int16_t mag = abs(pwmDrive);
        if (mag > minNow) mag = minNow + (int16_t)(((int32_t)(mag - minNow) * sidePct + 50) / 100);
        pwmDrive = toRight ? -mag : mag;
    }

    pwmDrive = steerRamp(pwmDrive, minNow);     // AiO_WEB: soft start (off by default)
    // AiO_WEB: after a WAS jump, the first push is a short test the wheel angle must follow (zSafety.ino)
    pwmDrive = wasTestPush(pwmDrive, steerAngleActual, steerAngleSetPoint);
    pwmAsk = pwmDrive;                 // AiO_WEB: before the direction and the Danfoss scale (zSafety.ino steerStuckCheck)

    if (steerConfig.MotorDriveDirection) pwmDrive *= -1;

    if (steerConfig.IsDanfoss && !isKeya)    // AiO_WEB: a Keya with the program's Danfoss still ticked turned one way at half speed, on the line too
    {
        // Danfoss: PWM 25% On = Left Position max  (below Valve=Center)
        // Danfoss: PWM 50% On = Center Position
        // Danfoss: PWM 75% On = Right Position max (above Valve=Center)
        pwmDrive = (constrain(pwmDrive, -250, 250));

        // Calculations below make sure pwmDrive values are between 65 and 190
        // This means they are always positive, so in motorDrive, no need to check for
        // steerConfig.isDanfoss anymore
        pwmDrive = pwmDrive >> 2; // Divide by 4
        pwmDrive += 128;          // add Center Pos.

        // pwmDrive now lies in the range [65 ... 190], which would be great for an ideal opamp
        // However the TLC081IP is not ideal. Approximating from fig 4, 5 TI datasheet, @Vdd=12v, T=@40Celcius, 0 current
        // Voh=11.08 volts, Vol=0.185v
        // (11.08/12)*255=235.45
        // (0.185/12)*255=3.93
        // output now lies in the range [67 ... 205], the center position is now 136
        //pwmDrive = (map(pwmDrive, 4, 235, 0, 255));
    }
}

//#########################################################################################

void motorDrive(void)
{
	// Used with Cytron MD30C Driver
	// Steering Motor
	// Dir + PWM Signal
	if (tractorSteer()) {
		// AiO_WEB: the command on the tractor's CAN bus, "steer" or "do not steer" (zTractorCan.ino); the board's own
		// valve / motor output stays off
		tcanDrive(pwmDrive, keyaIntendToSteer);
		pwmDisplay = pwmDrive < 0 ? -pwmDrive : pwmDrive;
	}
	else if (isKeya) {
		// AiO_WEB: the AiO firmware's Keya (KeyaCANBUS.ino): speed, and enable / disable
		SteerKeya(pwmDrive, keyaIntendToSteer);
		pwmDisplay = pwmDrive < 0 ? -pwmDrive : pwmDrive;
	}
	else if (steerConfig.CytronDriver)
	{
		// Cytron MD30C Driver Dir + PWM Signal
		if (pwmDrive >= 0)
		{
			bitSet(PORTD, 4);  //set the correct direction
		}
		else
		{
			bitClear(PORTD, 4);
			pwmDrive = -1 * pwmDrive;
		}

		//write out the 0 to 255 value
		analogWrite(PWM1_LPWM, pwmDrive);
		pwmDisplay = pwmDrive;
	}
	else
	{
		// IBT 2 Driver Dir1 connected to BOTH enables
		// PWM Left + PWM Right Signal

		if (pwmDrive > 0)
		{
			analogWrite(PWM2_RPWM, 0);//Turn off before other one on
			analogWrite(PWM1_LPWM, pwmDrive);
		}
		else
		{
			pwmDrive = -1 * pwmDrive;
			analogWrite(PWM1_LPWM, 0);//Turn off before other one on
			analogWrite(PWM2_RPWM, pwmDrive);
		}

		pwmDisplay = pwmDrive;
	}
}
