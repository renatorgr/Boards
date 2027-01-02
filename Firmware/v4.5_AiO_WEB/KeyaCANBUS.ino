/* KeyaCANBUS.ino - Keya motor on the CAN bus (Teensy CAN3).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   From the AgOpenGPS AiO v4 Teensy firmware (zCANBUS.ino of
   AIO_v4_Firmware_Keya_CANBUS_HPR_Dual_27.04.2025, AgOpenGPS project, GPL v3): the commands and
   their responses, the heartbeat (motor position, speed, current, faults), the motor slip used as the
   kickout sensor, SteerKeya() and keyaCommand().
   Changes by Claude (Anthropic) 2026 for renatorgr (v4.5_AiO_WEB): the names the rest of this
   firmware uses (isKeya, disableKeyaSteer), the motor current and the faults kept for the web page,
   the motor current smoothed as the kickout sensor (the scale of the AiO 26 firmware, GPL v3),
   the faults reported once in the [status] messages and as the reason autosteer went off
   (zSafety.ino) instead of being printed on every heartbeat; no prints on the USB serial while steering;
   the fault name "less phase" written "phase loss"; up to 4 frames read a pass, the standard (11-bit) ones handed to
   the wheel IMU (zWheelImu.ino), every one counted for the CAN tab (zCanMonitor.ino).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// KeyaCANBUS.ino
// The Keya is found by its heartbeat (CAN id 0x07000001, every 20 ms), at any time after start-up.
// Its heartbeat gives: bytes 0-1 the motor position (cumulative angle), 2-3 its speed, 4-5 its
// current, 6-7 its fault bits. Autosteer.ino uses:
//   - the motor current as the kickout sensor (the program's "Current Turn"): a driver who holds the wheel
//     stalls the motor and its current rises, while its speed error stays too small to count as slip.
//     keyaAmps is the heartbeat's current (whole amps) smoothed; x KEYA_AMPS_X (Autosteer.ino) it is on the
//     program's 0-255 scale, compared with the program's limit;
//   - the motor slip as a second kickout: when the wheel is turned against the motor, or faster than it was
//     told, keyaSlip is above 0;
//   - the motor position as the wheel angle when AgOpenGPS has the WAS on "differential" (no WAS on
//     the board): position / counts per degree, plus a zero found driving straight and then corrected slowly by
//     the wheel angle measured from the GPS heading (zKeyaZero.ino, zHandlers.ino);
//   - a fault (over / under voltage, over current, stall, hall, ...) turns autosteer off;
//   - no heartbeat for KEYA_LOST_MS (CAN cable or plug loose, no power to the motor) turns autosteer off
//     and blocks it until the heartbeat is back (keyaCheck, below).

#define KEYA_LOST_MS 500        // as in the AiO 26 firmware (the Keya sends every 20 ms)
#define KEYA_GAP_MS  150        // a gap this long, and its position at 0 after it: it was without power

// The current is smoothed per heartbeat, as in the AiO 26 firmware (KeyaCANDriver.h): the Keya reports whole
// amps, and one high reading (the motor starting, a reversal) must not look like a held wheel. 0.9 of the
// old value per heartbeat: about 0.2 s to follow a change. (KEYA_AMPS_X, its scale, is in Autosteer.ino.)
#define KEYA_AMPS_KEEP 0.9f

#ifndef lowByte
#define lowByte(w) ((uint8_t)((w) & 0xFF))
#define highByte(w) ((uint8_t)((w) >> 8))
#endif

// templates for commands with matching responses, only need first 4 bytes
uint8_t keyaDisableCommand[] = { 0x23, 0x0C, 0x20, 0x01 };
uint8_t keyaDisableResponse[] = { 0x60, 0x0C, 0x20, 0x00 };

uint8_t keyaEnableCommand[] = { 0x23, 0x0D, 0x20, 0x01 };
uint8_t keyaEnableResponse[] = { 0x60, 0x0D, 0x20, 0x00 };

uint8_t keyaSpeedCommand[] = { 0x23, 0x00, 0x20, 0x01 };
uint8_t keyaSpeedResponse[] = { 0x60, 0x00, 0x20, 0x00 };

uint8_t keyaCurrentQuery[] = { 0x40, 0x00, 0x21, 0x01 };
uint8_t keyaCurrentResponse[] = { 0x60, 0x00, 0x21, 0x01 };

uint8_t keyaFaultQuery[] = { 0x40, 0x12, 0x21, 0x01 };
uint8_t keyaFaultResponse[] = { 0x60, 0x12, 0x21, 0x01 };

uint8_t keyaVoltageQuery[] = { 0x40, 0x0D, 0x21, 0x02 };
uint8_t keyaVoltageResponse[] = { 0x60, 0x0D, 0x21, 0x02 };

uint8_t keyaTemperatureQuery[] = { 0x40, 0x0F, 0x21, 0x01 };
uint8_t keyaTemperatureResponse[] = { 0x60, 0x0F, 0x21, 0x01 };

uint8_t keyaVersionQuery[] = { 0x40, 0x01, 0x11, 0x11 };
uint8_t keyaVersionResponse[] = { 0x60, 0x01, 0x11, 0x11 };

uint8_t keyaEncoderResponse[] = { 0x60, 0x04, 0x21, 0x01 };

uint8_t keyaEncoderSpeedResponse[] = { 0x60, 0x03, 0x21, 0x01 };

uint64_t KeyaID = 0x06000001; // 0x01 is default ID

// What the Keya said last: keyaSteeringPosition, keyaSlip, ... (in the main .ino, which comes before
// Autosteer.ino)

void CAN_Setup()
{
	Keya_Bus.begin();
	Keya_Bus.setBaudRate(250000);
}

// The names of the fault bits (byte 7 bits 1-7, byte 6 bits 0-7)
static void keyaFaultText(uint16_t f, char* out, size_t n)
{
	static const char* const B7[8] = {nullptr, "over voltage", "hardware protection", "E2PROM", "under voltage", "N/A", "over current", "mode failure"};
	static const char* const B6[8] = {"phase loss", "motor stall", "reserved", "hall failure", "current sensing", "no RS232 steer command", "no CAN steer command", "motor stalled"};
	out[0] = '\0';
	for (uint8_t b = 1; b < 8; b++)
		if (f & (1u << b)) { size_t k = strlen(out); snprintf(out + k, n - k, "%s%s", k ? ", " : "", B7[b]); }
	for (uint8_t b = 0; b < 8; b++)
		if (f & (1u << (8 + b))) { size_t k = strlen(out); snprintf(out + k, n - k, "%s%s", k ? ", " : "", B6[b]); }
}

void KeyaBus_Receive()
{
    CAN_message_t KeyaBusReceiveData;
    // AiO_WEB: up to 4 frames a pass: the bus may carry the wheel IMU node too (frames at 100 Hz next to the Keya's
    // at 50 Hz; zWheelImu.ino), whose standard 11-bit frames go there
    for (uint8_t f = 0; f < 4 && Keya_Bus.read(KeyaBusReceiveData); f++)
    {
        // every frame counted by its identifier for the web page's CAN tab (zCanMonitor.ino; it only listens)
        canMonitorFrame(KeyaBusReceiveData.id, KeyaBusReceiveData.flags.extended, KeyaBusReceiveData.len, KeyaBusReceiveData.buf,
                        KeyaBusReceiveData.flags.overrun, millis());
        KeyaBusReceiveData.flags.overrun = 0;       // (read() only ever sets it)
        if (!KeyaBusReceiveData.flags.extended)
        {
            wimuFrame(KeyaBusReceiveData.id, KeyaBusReceiveData.buf, KeyaBusReceiveData.len, millis());
            continue;
        }
        // a steer-ready tractor's own steering, with its brand chosen on the web page (zTractorCan.ino)
        tcanFrame(KeyaBusReceiveData.id, KeyaBusReceiveData.buf, KeyaBusReceiveData.len, millis());
        // Heartbeat: a whole one only. Cut short, or a remote frame, its bytes are not the motor's: a module with no Keya
        // would take one for found until its next start, and steer by it
        if (KeyaBusReceiveData.id == 0x07000001 && KeyaBusReceiveData.len == 8 && !KeyaBusReceiveData.flags.remote)
        {
            const uint32_t beatGap = isKeya ? millis() - keyaHeartbeatMs : 0;
            const int16_t  posWas  = keyaSteeringPosition;
            keyaHeartbeatMs = millis();
            keyaHeartbeats++;

            if (!isKeya)
            {
                if (implementMode()) StatusLog.line("[status] Keya motor heard on the CAN bus: not used, this module is an implement's GPS (no steering)");
                else StatusLog.line("[status] Keya motor found on the CAN bus (heartbeat): steering by the Keya");
                steerPinsOff();          // the board's own output as it was driven until now would stay on: motorDrive() goes to the Keya only
                isKeya = true;
            }
            // 0-1 - Cumulative value of angle (360 def / circle)
            // 2-3 - Motor speed, signed int eg -500 or 500
            // 4-5 - Motor current
            // 6-7 - Control_Close (error code)

            keyaSteeringPosition = (int16_t)((int16_t)KeyaBusReceiveData.buf[0] << 8 | (int16_t)KeyaBusReceiveData.buf[1]) * -1;
            // without its power for less than KEYA_LOST_MS: it counts from 0 again, and a Keya without a WAS has lost its zero
            if (beatGap >= KEYA_GAP_MS && steerSettings.steerSensorCounts > 0
                && fabsf((float)keyaSteeringPosition / steerSettings.steerSensorCounts) < 0.5f
                && fabsf((float)(posWas - keyaSteeringPosition) / steerSettings.steerSensorCounts) > 1.0f)
                keyaZeroForget(PSTR("the Keya counts from 0 again: its power was gone for a moment"));
            keyaCurrentActualSpeed = (int16_t)((int16_t)KeyaBusReceiveData.buf[2] << 8 | (int16_t)KeyaBusReceiveData.buf[3]);
            keyaCurrent = (int16_t)((int16_t)KeyaBusReceiveData.buf[4] << 8 | (int16_t)KeyaBusReceiveData.buf[5]);
            // the kickout by current (Autosteer.ino): the size of the current, smoothed
            keyaAmps = keyaAmps * KEYA_AMPS_KEEP + (float)abs((int)keyaCurrent) * (1.0f - KEYA_AMPS_KEEP);

            int16_t error = abs(keyaCurrentActualSpeed - keyaCurrentSetSpeed);
            static int16_t counter = 0;

            if (error > abs(keyaCurrentSetSpeed) + 10)
            {
                if (counter++ >= 8)
                {
                    keyaSlip = abs(abs(keyaCurrentSetSpeed) - error);
                }
            }
            else
            {
                keyaSlip = 0;
                counter = 0;
            }

            // check if there's any motor diag/error data: autosteer off. An implement's GPS steers nothing and does not
            // use the motor (its heartbeat line says so): its faults are not told as an autosteer stop.
            const uint16_t faults = ((uint16_t)KeyaBusReceiveData.buf[6] << 8) | (KeyaBusReceiveData.buf[7] & 0xFE);
            if (faults != (keyaFaults & 0xFFFE) && !implementMode())
            {
                if (faults)
                {
                    char t[160];
                    keyaFaultText(faults, t, sizeof(t));
                    StatusLog.line("[status] Keya motor fault: %s - autosteer off", t);
                }
                else StatusLog.line("[status] Keya motor: faults cleared");
            }
            keyaFaults = faults | (KeyaBusReceiveData.buf[7] & 1);
            if (faults)
            {
                if (steerSwitch == 0 && !implementMode()) steerKick(SO_KEYA_FAULT, faults);
                steerSwitch = 1;
                currentState = 1;
                previous = 0;
            }
        }
    }
}

void SteerKeya(int steerSpeed, bool intendToSteer)
{
    if (isKeya)
    {
        int16_t actualSpeed;

        if (intendToSteer)
        {
            actualSpeed = steerSpeed * 3.9;
        }
        else
        {
            keyaCommand(keyaDisableCommand);
            actualSpeed = 0;
        }

        keyaCurrentSetSpeed = actualSpeed * 0.1;

        CAN_message_t KeyaBusSendData;
        KeyaBusSendData.id = KeyaID;
        KeyaBusSendData.flags.extended = true;
        KeyaBusSendData.len = 8;
        memcpy(KeyaBusSendData.buf, keyaSpeedCommand, 4);
        if (steerSpeed < 0)
        {
            KeyaBusSendData.buf[4] = highByte(actualSpeed);
            KeyaBusSendData.buf[5] = lowByte(actualSpeed);
            KeyaBusSendData.buf[6] = 0xff;
            KeyaBusSendData.buf[7] = 0xff;
        }
        else
        {
            KeyaBusSendData.buf[4] = highByte(actualSpeed);
            KeyaBusSendData.buf[5] = lowByte(actualSpeed);
            KeyaBusSendData.buf[6] = 0x00;
            KeyaBusSendData.buf[7] = 0x00;
        }
        Keya_Bus.write(KeyaBusSendData);

        if(intendToSteer) keyaCommand(keyaEnableCommand);
    }
}

// only issue one query at a time, wait for respone
void keyaCommand(uint8_t command[])
{
    if (isKeya)
    {
        CAN_message_t KeyaBusSendData;
        KeyaBusSendData.id = KeyaID;
        KeyaBusSendData.flags.extended = true;
        KeyaBusSendData.len = 8;
        memcpy(KeyaBusSendData.buf, command, 4);
        memset(KeyaBusSendData.buf + 4, 0, 4);
        Keya_Bus.write(KeyaBusSendData);
    }
}

// Called from the steering loop (40 or 100 Hz, Autosteer.ino). True: autosteer must stay off. Like the WAS check
// (zSafety.ino): blocked while there is no heartbeat and, with a steer switch, until the switch has been seen
// off (so autosteer does not come back by itself when the cable is plugged in again).
bool     keyaLost      = false;   // no heartbeat now
bool     keyaBlock     = false;   // autosteer blocked by it
uint32_t keyaLostCount = 0;

bool keyaCheck()
{
    if (!isKeya) return false;                        // (isKeya only after a first heartbeat: keyaHeartbeatMs is set)
    const bool lostNow = millis() - keyaHeartbeatMs > KEYA_LOST_MS;
    if (lostNow && !keyaLost)
    {
        keyaLost  = true;
        keyaBlock = true;
        keyaLostCount++;
        keyaSlip  = 0;                                // (its last value would trip the kickout when it comes back)
        keyaAmps  = 0;                                // (the same for the current: it is not read while there is no heartbeat)
        StatusLog.line("[status] Keya motor: no heartbeat for %u ms (CAN cable, plug, motor power?) - autosteer off and blocked",
                       (unsigned)KEYA_LOST_MS);
        hwMessage("Keya not responding (CAN cable?): autosteer off", 8, true);
        keyaZeroForget(PSTR("the Keya's heartbeat was lost: it may have counted from 0 again"));   // without a WAS (zKeyaZero.ino)
    }
    else if (!lostNow && keyaLost)
    {
        keyaLost = false;
        const bool switchStillOn = steerConfig.SteerSwitch && digitalRead(STEERSW_PIN) == LOW;
        StatusLog.line("[status] Keya motor: heartbeat back%s",
                       switchStillOn ? " - turn the steer switch off and on again to engage autosteer" : " - autosteer can be engaged again");
    }
    if (keyaBlock && !keyaLost && (!steerConfig.SteerSwitch || digitalRead(STEERSW_PIN) == HIGH)) keyaBlock = false;
    // (a fault still there does not block: each press enables the motor until its next heartbeat, 20 ms, which stops it and says
    // why; that enable may be what clears a fault the Keya holds)
    return keyaBlock;
}

// Motor off (autosteer off, firmware update, ...)
void disableKeyaSteer()
{
    SteerKeya(0, false);
}

// Web page: the steering card (zWeb.ino)
FLASHMEM void keyaJson(Json& j)
{
    const uint32_t now = millis();
    char t[160];
    keyaFaultText(keyaFaults & 0xFFFE, t, sizeof(t));
    j.obj("keya");
    j.bo("found", isKeya);
    j.bo("lost", keyaLost);
    j.bo("block", keyaBlock);
    j.u("lostCount", keyaLostCount);
    j.i("ago", keyaHeartbeats ? (long)(now - keyaHeartbeatMs) : -1);   // ms
    j.i("pos", keyaSteeringPosition);
    j.i("speed", keyaCurrentActualSpeed);
    j.i("set", keyaCurrentSetSpeed);
    j.i("current", keyaCurrent);               // as the Keya sends it: whole amps, signed
    j.num("amps", keyaAmps, 1);                // smoothed, without the sign: what the kickout compares
    j.num("slip", keyaSlip, 0);
    j.str("faults", t);
    j.num("gpsWas", wheelAngleGPS, 1);         // wheel angle from the GPS heading (zHandlers.ino)
    j.bo("gpsWasOk", wheelAngleGPSOk);
    keyaZeroJson(j, now);                      // its wheel zero, without a WAS (zKeyaZero.ino)
    j.close();
}
