/* zImu.ino - which IMU is there (TM171, BNO085 or LSM6DSK320X), the BNO085 and the LSM6DSK320X.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr. The BNO085 is read as in the AgOpenGPS
   AiO v4 Teensy firmware (AIO_v4_Firmware_Keya_CANBUS_HPR_Dual_27.04.2025, AgOpenGPS project):
   first in RVC mode on Serial5 (BNO_RVC.cpp, frame format of the Adafruit BNO08x RVC library), then
   on I2C with the BNO08x_AOG library (SparkFun BNO080 library), with the same roll / pitch / heading
   conventions.
   The LSM6DSK320X's registers, set-up steps and half-precision quaternion follow ST's lsm6dsk320x-pid driver
   (Copyright (c) 2019 / 2025 STMicroelectronics, BSD 3-Clause licence); the code is written anew here.
   The frozen-IMU check (imuFreezeCheck) takes its idea from NikName227's AOG_v4_Firmware_WebConfig firmware
   (no licence there); written anew here.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zImu.ino
// At start-up (imuSetup), in this order:
//   1. Serial5 at 115200 for IMU_DETECT_MS: a TM171 (packets AA 55 ..., CRC16) or a BNO085 in RVC
//      mode (frames AA AA ..., 19 bytes, 100 Hz). The TM171 sits where the BNO085 module goes
//      on the AiO v4.5 boards, on the same Serial5 (jumper SJ1 joins the BNO085's SDA / TX to RX5).
//   2. If neither: a TM171 at its other baud rates (tm171ScanBaud, TM171.ino); found, Serial5 stays at
//      that rate and the web page offers "Fix TM171 setup".
//   3. If none: a BNO085 on I2C (Wire, pins 18 / 19), address 0x4A then 0x4B.
//   4. If none: an ST LSM6DSK320X on I2C (the AiO_Micro45_IMU board in the BNO085 slot), 0x6A then 0x6B.
// Whatever it finds fills the same values (roll, pitch, yaw), so the heading alignment, the yaw
// direction learning and the output (zHandlers.ino) work the same with any of them.
// With none found, the firmware keeps listening on Serial5 and asking on I2C: a TM171 / BNO085 that starts later
// is picked up then.
// BNO085 conventions (as in the AiO firmware): RVC: roll = its pitch, pitch = its roll; I2C (game
// rotation vector): roll about X, pitch about Y; the yaw turns clockwise, like a heading. The LSM6DSK320X's
// own fusion (SFLP game rotation vector) is read the same way: the board puts its axes where the BNO085's are. "Use Y
// axis" in the program and "Swap roll and pitch" on the web page swap roll and pitch as with the
// TM171. The yaw direction is learned (or set on the web page) as with the TM171.

#include "zImu.h"
#include "BNO08x_AOG.h"

#define IMU_DETECT_MS      1500    // listening on Serial5 at start-up
#define RVC_FRAMES_NEEDED  3       // BNO085 RVC frames with a good checksum before it counts as found
#define BNO_READ_MS        10      // I2C: polled this often (it reports every BNO_REPORT_MS)
#define BNO_REPORT_MS      20
#define BNO_RESTART_MS     3000    // I2C BNO085 silent this long, autosteer off: started again
#define BNO_RESTART_EVERY  10000   // ...at most this often

uint8_t imuType    = IMU_NONE;
uint8_t imuBnoAddr = 0;

static uint32_t rvcGood = 0, rvcBad = 0;
static uint8_t  rvcBuf[19];
static uint8_t  rvcPos = 0;
static BNO080   bno08x;
uint32_t imuSilentMs = 0;              // its longest silence since gnssProcess() last took it: it may have restarted (zHandlers.ino)
static uint32_t imuStartMs = 0;        // an IMU on I2C set up: its silence counts from here, and its old values stay old
static uint32_t bnoReadMs = 0, bnoRestartMs = 0, bnoRestarts = 0;
static uint8_t  bnoProbeAddr = 0, bnoRetries = 0;      // I2C address that answered at boot but not as a BNO085; tries from the loop
static uint32_t bnoRetryMs = 0;
#define BNO_RETRIES        3       // ...this many, BNO_RESTART_EVERY apart, autosteer off; then one every BNO_LATE_MS
#define BNO_LATE_MS        60000

// LSM6DSK320X registers (ST's lsm6dsk320x_reg.h). FUNC_CFG_ACCESS bit 7 opens the embedded functions' bank, where
// the sensor fusion (SFLP) has its settings and its quaternion; every other register is in the main bank.
#define LSM_FUNC_CFG       0x01    // bit 7: embedded bank, bit 2: software power-on reset (then 30 ms)
#define LSM_WHO_AM_I       0x0F
#define LSM_ID             0x75    // what WHO_AM_I reads on an LSM6DSK320X
#define LSM_CTRL1          0x10    // accelerometer: bits 0-3 rate, bits 4-6 mode (0 = high performance)
#define LSM_CTRL2          0x11    // gyro: the same
#define LSM_CTRL3          0x12    // bit 6 BDU (both bytes of a value from the same sample), bit 2 IF_INC (address + 1)
#define LSM_CTRL6          0x15    // bits 0-2: gyro full scale (2 = 500 dps)
#define LSM_CTRL8          0x17    // bits 0-1: accelerometer full scale (2 = 8 g)
#define LSM_EMB_EN_A       0x04    // embedded bank: bit 1 SFLP game rotation vector on
#define LSM_SFLP_ODR       0x5E    // embedded bank: bits 3-5 its rate (3 = 120 Hz); the other bits keep their value
#define LSM_EMB_INIT_A     0x66    // embedded bank: bit 1 starts the SFLP afresh
#define LSM_QUAT           0x2A    // embedded bank: W, X, Y, Z, half-precision floats, low byte first (8 bytes)
#define LSM_OUTX_L_G       0x22    // main bank: gyro X, Y, Z then accelerometer X, Y, Z, 16-bit, low byte first (12 bytes)
#define LSM_GYRO_DPS_LSB   0.0175f   // 500 dps full scale
#define LSM_ACC_G_LSB      0.000244f // 8 g full scale
#define LSM_RAW_MS         40      // the start direction test's samples (zStartDir.ino): 25 Hz, as the TM171's
#define LSM_ODR_240HZ      0x07
#define LSM_SFLP_120HZ     3
#define LSM_READ_MS        10      // polled this often (the fusion gives 120 Hz)
static uint32_t lsmReadMs = 0, lsmRestartMs = 0, lsmRestarts = 0, lsmRawMs = 0;
static uint8_t  lsmAddr = 0, lsmWho = 0;

// AiO_WEB: a frozen IMU (imuFreezeCheck)
#define IMU_FREEZE_MS      3000    // roll and heading unchanged this long while driving = frozen
#define IMU_FREEZE_KMH     2.0f    // ...driving: above this speed (the program's, or the receiver's with RTK)
#define IMU_FREEZE_REPEAT  8000    // the message on the program's screen again this often while it stays frozen
#define IMU_FREEZE_POLL    100     // the values are compared this often
#define IMU_FRESH_MS       500     // packets must be arriving (a silent IMU is another fault: "no data")
#define IMU_SPEED_FRESH_MS 1000    // the receiver's speed older than this (it went silent) is not "driving"
bool     imuFrozen      = false;
uint32_t imuFrozenCount = 0;
static uint32_t frzPollMs = 0, frzSameMs = 0, frzMsgMs = 0;
static float    frzRoll = 0, frzYaw = 0;
static bool     frzInit = false;

const char* imuName()
{
    return imuType == IMU_TM171 ? "TM171" : (imuType == IMU_BNO_RVC || imuType == IMU_BNO_I2C) ? "BNO085"
         : imuType == IMU_LSM_I2C ? "LSM6DSK320X" : "IMU";
}

const char* imuWhere()
{
    static char w[12];
    switch (imuType)
    {
        case IMU_TM171:   return "Serial5";
        case IMU_BNO_RVC: return "Serial5 (RVC)";
        case IMU_BNO_I2C:
        case IMU_LSM_I2C: snprintf(w, sizeof(w), "I2C 0x%02X", imuBnoAddr); return w;
        default:          return "";
    }
}

uint32_t imuErrors()
{
    return imuType == IMU_BNO_RVC ? rvcBad : imuType == IMU_BNO_I2C ? bnoRestarts : imuType == IMU_LSM_I2C ? lsmRestarts : TM171crcErrors;
}

// ---------------------------------------------------------------- BNO085, RVC mode (Serial5)
// AA AA, index, yaw, pitch, roll (int16, 0.01 deg), 3 accelerations, 3 reserved bytes, checksum
// (sum of the 16 bytes after AA AA). use = put the values in (only once it is the IMU found).
static bool rvcByte(uint8_t b, bool use)
{
    if (rvcPos == 0) { if (b == 0xAA) rvcBuf[rvcPos++] = b; return false; }
    if (rvcPos == 1) { if (b == 0xAA) rvcBuf[rvcPos++] = b; else rvcPos = 0; return false; }
    rvcBuf[rvcPos++] = b;
    if (rvcPos < sizeof(rvcBuf)) return false;
    rvcPos = 0;
    uint8_t sum = 0;
    for (uint8_t k = 2; k < 18; k++) sum += rvcBuf[k];
    if (sum != rvcBuf[18]) { rvcBad++; return false; }
    rvcGood++;
    if (use)
    {
        const int16_t yaw   = (int16_t)(rvcBuf[3] | (rvcBuf[4] << 8));
        const int16_t pitch = (int16_t)(rvcBuf[5] | (rvcBuf[6] << 8));
        const int16_t roll  = (int16_t)(rvcBuf[7] | (rvcBuf[8] << 8));
        YawV.fValue   = yaw * 0.01f;
        RollV.fValue  = pitch * 0.01f;        // the AiO firmware: roll = the RVC pitch (X axis mounting)
        PitchV.fValue = roll * 0.01f;
        imuYawUs      = micros();
        TM171lastData = 0;
        TM171DataSeen = true;
    }
    return true;
}

// Setting an IMU up on I2C holds the loop up (the BNO085 half a second, up to a second and a half): only with the steering
// outputs off already. "The program asked for no steering" alone is not that: they go off at the next pass of the steering
// loop, and an IMU silent for 3 s was set up first, the valve or the motor turning on meanwhile as it was (1 Jan 2027).
// Off for a second: a Keya and a tractor's own steering are switched off by a CAN frame, which may have to be sent again.
#define IMU_OFF_MS         1000
static uint32_t imuSteerMs = 0;        // steering last seen (imuProcess, each loop)
static bool imuOutputsOff() { return millis() - imuSteerMs >= IMU_OFF_MS; }
static uint8_t imuI2cFails = 0;         // reads in a row an IMU on I2C did not answer (imuI2cEvery)

// ---------------------------------------------------------------- BNO085 on I2C
static bool bnoStart(uint8_t addr)
{
    // begin() resets the BNO085 and asks for its product ID once. A BNO085 that kept running while the
    // Teensy restarted (a software restart or an update, no power cut) can answer that first query
    // late or with another packet: up to 3 tries, 200 ms apart.
    bool ok = false;
    bno08x.i2cWaitMs = 100;         // it may be coming out of its reset
    for (uint8_t t = 0; t < 3 && !ok; t++)
    {
        if (t) { wdtFeed(); netDelay(200); wdtFeed(); }       // (the network goes on: from the loop too)
        ok = bno08x.begin(addr, Wire);
        // begin() reads one packet after asking for the product ID. A BNO085 that was running on sends
        // what it had queued first (a report, its reset notice): the product ID comes in a later packet.
        for (uint8_t k = 0; k < 6 && !ok; k++)
        {
            wdtFeed();
            if (!bno08x.receivePacket()) break;             // nothing more within the library's timeout
            ok = bno08x.shtpData[0] == SHTP_REPORT_PRODUCT_ID_RESPONSE;
        }
    }
    if (!ok) return false;
    Wire.setClock(400000);
    wdtFeed();
    netDelay(300);
    wdtFeed();
    bno08x.enableGameRotationVector(BNO_REPORT_MS);
    imuStartMs = msStamp(millis()); // "silent for 3 s" counts from now, not from the Teensy's start (bnoWatch)
    return true;
}

FLASHMEM static bool bnoProbe()
{
    Wire.begin();
    static const uint8_t ADDR[] = {0x4A, 0x4B};
    for (uint8_t a : ADDR)
    {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() != 0) continue;          // nothing answers there
        if (bnoStart(a)) { imuType = IMU_BNO_I2C; imuBnoAddr = a; return true; }
        bnoProbeAddr = a;                                   // tried again from the loop (bnoRetry)
        bnoRetryMs = msStamp(millis());
        StatusLog.line(PSTR("[boot] IMU: something answers on I2C 0x%02X (pins 18 / 19), but not as a BNO085: %u more tries, %u s apart"), a,
                       (unsigned)BNO_RETRIES, (unsigned)(BNO_RESTART_EVERY / 1000));
    }
    return false;
}

// No IMU found, but something answered on I2C at boot: a BNO085 that kept running while the Teensy
// restarted (a software restart, an update) can be out of step with begin() for a while. Tried again
// from loop() a few times, with autosteer off (bnoStart holds the loop up to about 1.5 s), and then now and then.
static void bnoRetry()
{
    if (!bnoProbeAddr || !imuOutputsOff()) return;
    const uint32_t now = millis();
    if (now - bnoRetryMs < (bnoRetries < BNO_RETRIES ? BNO_RESTART_EVERY : BNO_LATE_MS)) return;
    bnoRetryMs = msStamp(now);
    if (bnoRetries <= BNO_RETRIES) bnoRetries++;
    if (bnoStart(bnoProbeAddr))
    {
        imuType = IMU_BNO_I2C;
        imuBnoAddr = bnoProbeAddr;
        bnoReadMs = now;
        StatusLog.line("[status] IMU: BNO085 on I2C 0x%02X answers now", imuBnoAddr);
    }
    else if (bnoRetries == BNO_RETRIES)
        StatusLog.line(PSTR("[status] IMU: I2C 0x%02X still does not answer as a BNO085 after %u more tries: no roll and no IMU heading (power off and on, or Serial5); tried again every minute"),
                       bnoProbeAddr, (unsigned)BNO_RETRIES);
}

// Game rotation vector (quaternion) -> roll, pitch, yaw in degrees, as in the AiO firmware (BNO085 and LSM6DSK320X)
static void quatToImu(float qw, float qx, float qy, float qz, float norm)
{
    qw /= norm; qx /= norm; qy /= norm; qz /= norm;
    const float ysqr = qy * qy;
    const float t3 = 2.0f * (qw * qz + qx * qy);
    const float t4 = 1.0f - 2.0f * (ysqr + qz * qz);
    float t2 = 2.0f * (qw * qy - qz * qx);
    if (t2 > 1.0f)  t2 = 1.0f;
    if (t2 < -1.0f) t2 = -1.0f;
    const float t0 = 2.0f * (qw * qx + qy * qz);
    const float t1 = 1.0f - 2.0f * (qx * qx + ysqr);
    YawV.fValue   = -atan2f(t3, t4) * (float)RAD_TO_DEG;      // clockwise, like a heading
    RollV.fValue  = atan2f(t0, t1) * (float)RAD_TO_DEG;       // about X
    PitchV.fValue = asinf(t2) * (float)RAD_TO_DEG;            // about Y
    imuYawUs      = micros();
    TM171lastData = 0;
    TM171DataSeen = true;
}

static void bnoRead()
{
    bno08x.i2cWaitMs = 0;                                    // what does not come at once does not come: the steering waits behind this
    const bool report = bno08x.dataAvailable();
    imuI2cFails = bno08x.i2cFails;                           // (no new report is an answer too)
    if (!report) return;
    float qx, qy, qz, qw, acr;
    uint8_t ac;
    bno08x.getQuat(qx, qy, qz, qw, acr, ac);
    const float norm = sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
    if (norm < 0.5f) return;                                 // not a rotation
    quatToImu(qw, qx, qy, qz, norm);
}

// A BNO085 that stops reporting (it reset itself, a loose wire) is started again, but only with
// autosteer off: starting it stops the loop for half a second (up to about a second and a half when it
// needs the three tries of bnoStart).
static void bnoWatch()
{
    const uint32_t now = millis();
    if (TM171lastData < BNO_RESTART_MS || now - imuStartMs < BNO_RESTART_MS || !imuOutputsOff()) return;
    if (bnoRestartMs && now - bnoRestartMs < BNO_RESTART_EVERY) return;
    bnoRestartMs = msStamp(now);
    bnoRestarts++;
    const bool ok = bnoStart(imuBnoAddr);
    StatusLog.line("[status] IMU: BNO085 (I2C 0x%02X) silent for %u s, started again: %s", imuBnoAddr, (unsigned)(BNO_RESTART_MS / 1000),
                   ok ? "it answers" : "NO ANSWER (wire? power?)");
}

// ---------------------------------------------------------------- LSM6DSK320X on I2C
// The chip fuses its gyro and accelerometer itself (SFLP: a game rotation vector, no magnetometer) and keeps the
// result as a quaternion in four half-precision floats; the Teensy reads them every LSM_READ_MS.
static bool lsmWrite(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(lsmAddr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool lsmRegs(uint8_t reg, uint8_t* buf, uint8_t n)
{
    Wire.beginTransmission(lsmAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;     // repeated start, then read
    if (Wire.requestFrom(lsmAddr, n) != n) return false;
    for (uint8_t k = 0; k < n; k++) buf[k] = (uint8_t)Wire.read();
    return true;
}

// Read, change some bits, write back (bits outside mask keep the value the chip has)
static bool lsmBits(uint8_t reg, uint8_t mask, uint8_t bits)
{
    uint8_t v;
    return lsmRegs(reg, &v, 1) && lsmWrite(reg, (uint8_t)((v & ~mask) | (bits & mask)));
}

// Half-precision float (1 sign, 5 exponent, 10 fraction bits) -> float; infinity and NaN come back as NaN
static float lsmHalf(uint16_t h)
{
    const int e = (h >> 10) & 0x1F, m = h & 0x3FF;
    float v = e == 0 ? m * (1.0f / 16777216.0f)                 // tiny: m x 2^-24
            : e == 31 ? NAN : ldexpf(1.0f + m / 1024.0f, e - 15);
    return (h & 0x8000) ? -v : v;
}

// The chip from its power-on state: accelerometer and gyro at 240 Hz (8 g, 500 dps: a tractor's shocks), the fusion
// at 120 Hz. About 35 ms (the reset's 30 ms wait).
static bool lsmStart(uint8_t addr)
{
    lsmAddr = addr;
    lsmWho = 0;
    lsmWrite(LSM_FUNC_CFG, 0x00);                           // the main bank (a Teensy restart between lsmRead's two writes)
    if (!lsmRegs(LSM_WHO_AM_I, &lsmWho, 1) || lsmWho != LSM_ID) return false;
    lsmWrite(LSM_FUNC_CFG, 0x04);                           // software power-on reset: every register as from power-up
    wdtFeed();
    netDelay(30);
    wdtFeed();
    uint8_t who = 0;
    bool ok = lsmRegs(LSM_WHO_AM_I, &who, 1) && who == LSM_ID
           && lsmWrite(LSM_CTRL3, 0x44)                     // BDU, IF_INC
           && lsmBits(LSM_CTRL6, 0x07, 2)                   // 500 dps
           && lsmBits(LSM_CTRL8, 0x03, 2)                   // 8 g
           && lsmWrite(LSM_CTRL1, LSM_ODR_240HZ)            // high performance, 240 Hz
           && lsmWrite(LSM_CTRL2, LSM_ODR_240HZ)
           && lsmWrite(LSM_FUNC_CFG, 0x80)                  // the embedded bank
           && lsmBits(LSM_SFLP_ODR, 0x38, LSM_SFLP_120HZ << 3)
           && lsmBits(LSM_EMB_EN_A, 0x02, 0x02)             // game rotation vector on
           && lsmBits(LSM_EMB_INIT_A, 0x02, 0x02);          // ...from a fresh start
    ok = lsmWrite(LSM_FUNC_CFG, 0x00) && ok;                // back to the main bank, whatever happened
    if (!ok) return false;
    Wire.setClock(400000);
    lsmReadMs = millis();
    imuStartMs = msStamp(millis());                         // "silent for 3 s" counts from now (lsmWatch)
    return true;
}

FLASHMEM static bool lsmProbe()
{
    Wire.begin();
    static const uint8_t ADDR[] = {0x6A, 0x6B};
    for (uint8_t a : ADDR)
    {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() != 0) continue;          // nothing answers there
        if (lsmStart(a)) { imuType = IMU_LSM_I2C; imuBnoAddr = a; return true; }
        StatusLog.line(PSTR("[boot] IMU: something answers on I2C 0x%02X (pins 18 / 19), but not as an LSM6DSK320X (WHO_AM_I 0x%02X, not 0x%02X)"),
                       a, lsmWho, LSM_ID);
    }
    return false;
}

// No IMU found at the start, and nothing answered on I2C then (its plug out, or its power later than the Teensy's): its
// addresses are asked again every IMU_LOOK_MS with autosteer off, as Serial5 is listened to. Only the address, which takes
// a few tenths of a ms; an IMU that answers is set up, which holds the loop up for half a second (bnoStart).
#define IMU_LOOK_MS        5000
FLASHMEM static void imuLook()
{
    static uint32_t lookMs = 0;
    static bool other[2] = { false, false };                    // another chip answers at 0x6A, 0x6B: left alone from then on
    static bool lsmSaid = false;
    const uint32_t now = millis();
    if (!imuOutputsOff() || now - lookMs < IMU_LOOK_MS) return;
    lookMs = now;
    static const uint8_t ADDR[] = {0x4A, 0x4B, 0x6A, 0x6B};     // the BNO085's two, the LSM6DSK320X's two
    for (uint8_t a : ADDR)
    {
        const bool bno = a < 0x50;
        if (bno ? bnoProbeAddr != 0 : other[a - 0x6A]) continue;    // (bnoRetry's, or not an IMU)
        Wire.beginTransmission(a);
        const uint8_t r = Wire.endTransmission();
        if (r == 4) return;                                     // the bus does not work (held low): not once for each
        if (r != 0) continue;                                   // nobody there
        if (bno ? bnoStart(a) : lsmStart(a))
        {
            imuType = bno ? IMU_BNO_I2C : IMU_LSM_I2C;
            imuBnoAddr = a;
            bnoReadMs = millis();
            return;
        }
        // (an LSM6DSK320X that did not take its settings, or a chip that did not say what it is, is tried again)
        if (!bno) other[a - 0x6A] = lsmWho != 0 && lsmWho != LSM_ID;
        if (bno || !lsmSaid)
            StatusLog.line(PSTR("[status] IMU: something answers on I2C 0x%02X (pins 18 / 19), but not as %s"), a,
                           bno ? "a BNO085 yet: tried again" : other[a - 0x6A] ? "an LSM6DSK320X" : "an LSM6DSK320X yet: tried again");
        if (!bno) lsmSaid = true;
        if (bno) { bnoProbeAddr = a; bnoRetryMs = msStamp(millis()); return; }
    }
}

// How often an IMU on I2C is asked. Three tries in a row with no answer, or silent for a second (its wires, a bus held low): only now
// and then, as each try can wait for the bus, and the steering waits with it
static uint32_t imuI2cEvery(uint32_t ms) { return TM171lastData > 1000 || imuI2cFails >= 3 ? 250 : ms; }

static bool lsmMain = true;             // the chip is back in its main bank: lsmRawRead's registers are others in the embedded one
static void lsmRead()
{
    uint8_t b[8];
    const bool ok = lsmWrite(LSM_FUNC_CFG, 0x80) && lsmRegs(LSM_QUAT, b, sizeof(b));
    lsmMain = (ok || imuI2cFails == 0) && lsmWrite(LSM_FUNC_CFG, 0x00);   // (not again on a bus that does not answer)
    imuI2cFails = ok ? 0 : imuI2cFails < 255 ? imuI2cFails + 1 : 255;
    if (!ok) return;                                        // no answer: lsmWatch starts it again after 3 s
    float q[4];
    for (uint8_t k = 0; k < 4; k++) q[k] = lsmHalf((uint16_t)(b[2 * k] | (b[2 * k + 1] << 8)));
    const float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!(norm > 0.9f && norm < 1.1f)) return;              // not a rotation (all zero after a reset of the chip; NaN)
    quatToImu(q[0], q[1], q[2], q[3], norm);
}

// The gyro and the accelerometer as measured, for the start direction test (zStartDir.ino), only while it is on: 12 more
// bytes on I2C every LSM_RAW_MS, in the main bank (lsmRead leaves it there)
FLASHMEM void lsmRawRead()
{
    if (!startDirWantsLsmRaw() || imuI2cFails || !lsmMain) return;   // (nor on a bus that does not answer)
    const uint32_t now = millis();
    if (now - lsmRawMs < LSM_RAW_MS) return;
    lsmRawMs = now;
    uint8_t b[12];
    if (!lsmRegs(LSM_OUTX_L_G, b, sizeof(b))) return;
    float gyro[3], acc[3];
    for (uint8_t k = 0; k < 3; k++)
    {
        gyro[k] = (int16_t)(b[2 * k] | (b[2 * k + 1] << 8)) * LSM_GYRO_DPS_LSB * (float)DEG_TO_RAD;
        acc[k]  = (int16_t)(b[6 + 2 * k] | (b[6 + 2 * k + 1] << 8)) * LSM_ACC_G_LSB;
    }
    startDirLsmRaw(gyro, acc);
}

// Silent (no answer, or zeros: it lost its settings in a power dip) for BNO_RESTART_MS with autosteer off: set up again
static void lsmWatch()
{
    const uint32_t now = millis();
    if (TM171lastData < BNO_RESTART_MS || now - imuStartMs < BNO_RESTART_MS || !imuOutputsOff()) return;
    if (lsmRestartMs && now - lsmRestartMs < BNO_RESTART_EVERY) return;
    lsmRestartMs = msStamp(now);
    lsmRestarts++;
    const bool ok = lsmStart(imuBnoAddr);
    StatusLog.line("[status] IMU: LSM6DSK320X (I2C 0x%02X) silent for %u s, started again: %s", imuBnoAddr, (unsigned)(BNO_RESTART_MS / 1000),
                   ok ? "it answers" : "NO ANSWER (wire? power? SJ1 on I2C-SDA0?)");
}

// ---------------------------------------------------------------- frozen IMU
// A sensor can hang and keep sending the same packet: the "no data" checks do not see it, and the roll sent to
// the program stays at an old value. Driving above IMU_FREEZE_KMH the roll and heading change with every packet
// (the vibration alone does it), so values exactly the same for IMU_FREEZE_MS mean a frozen IMU. Only a warning
// (the program's screen, PGN 221, and the web page): the program decides what it does with the roll, autosteer
// goes on. Standing still nothing is counted and the state stays. On a bench with the program's simulator
// driving and the IMU lying still the warning shows: that is the test; move the IMU and it clears.
static void imuFreezeCheck()
{
    const uint32_t now = millis();
    if (now - frzPollMs < IMU_FREEZE_POLL) return;
    frzPollMs = now;
    if (imuType == IMU_NONE || !TM171DataSeen || TM171lastData >= IMU_FRESH_MS)   // no IMU, or silent: the other checks say so
    {
        frzInit = false;
        if (imuFrozen) { imuFrozen = false; StatusLog.line("[status] IMU: %s stopped sending while frozen", imuName()); }
        return;
    }
    const float r = RollV.fValue, y = YawV.fValue;
    const bool changed = !frzInit || r != frzRoll || y != frzYaw;
    frzRoll = r; frzYaw = y; frzInit = true;
    if (changed)
    {
        frzSameMs = now;
        if (imuFrozen)
        {
            imuFrozen = false;
            StatusLog.line("[status] IMU: %s OK again, roll and heading change", imuName());
            hwMessage("IMU OK again", 5, false);
        }
        return;
    }
    // A speed counts only while it still arrives: the program's (programKmh(), Autosteer.ino), and the receiver's with
    // a position in the last second. The last speed of a program closed while driving stayed, and a parked tractor's
    // IMU, its values steady, was called frozen (Teensy harness, imu-still-parked)
    const bool rtk     = fixQuality[0] == '4' || fixQuality[0] == '5';
    const bool aogKmh  = programKmh() > IMU_FREEZE_KMH;
    const bool rxKmh   = rtk && ggaMs != 0 && now - ggaMs < IMU_SPEED_FRESH_MS && lastSpeedKmh > IMU_FREEZE_KMH;
    const bool moving  = aogKmh || rxKmh;
    if (!moving) { frzSameMs = now; return; }                 // standing still the values may well stay the same
    if (!imuFrozen && now - frzSameMs >= IMU_FREEZE_MS)
    {
        imuFrozen = true;
        imuFrozenCount++;
        frzMsgMs = now - IMU_FREEZE_REPEAT;                     // the first message at once
        StatusLog.line("[status] IMU: %s FROZEN - roll %.2f and heading %.2f unchanged for %u s at %.1f km/h: check the IMU (power, cable, a restart); the roll sent to the program is stale",
                       imuName(), r, y, (unsigned)(IMU_FREEZE_MS / 1000), aogKmh ? gpsSpeed : lastSpeedKmh);
    }
    if (imuFrozen && now - frzMsgMs >= IMU_FREEZE_REPEAT)
    {
        frzMsgMs = now;
        hwMessage("IMU frozen: roll/heading unchanged 3 s - check the IMU", 10, true);
    }
}

// ---------------------------------------------------------------- detection
// Serial5 bytes to both parsers until one of them is sure
static void imuListen()
{
    while (SerialImu->available())
    {
        const uint8_t b = SerialImu->read();
        TM171byte(b);
        rvcByte(b, false);
        if (TM171goodPackets > 0)          { imuType = IMU_TM171;   break; }
        if (rvcGood >= RVC_FRAMES_NEEDED)  { imuType = IMU_BNO_RVC; break; }
    }
}

FLASHMEM void imuSetup()
{
    SerialImu = &Serial5;
    TM171setup();                                           // 115200, larger buffers (the BNO085 RVC uses the same)
    while (SerialImu->available()) SerialImu->read();
    TM171DataSeen = false;
    TM171lastData = 0;
    const uint32_t t0 = millis();
    while (imuType == IMU_NONE && millis() - t0 < IMU_DETECT_MS)
    {
        imuListen();
        delay(1);
    }
    if (imuType == IMU_NONE && tm171ScanBaud()) imuType = IMU_TM171;   // a TM171 at another baud rate (TM171.ino)
    if (imuType == IMU_NONE) bnoProbe();
    if (imuType == IMU_NONE) lsmProbe();
    switch (imuType)
    {
        case IMU_TM171:
            if (tm171Baud == 115200) StatusLog.println(PSTR("[boot] IMU: TM171 on Serial5"));
            else StatusLog.line(PSTR("[boot] IMU: TM171 on Serial5 at %lu baud (not 115200: IMU tab, Fix TM171 setup)"), (unsigned long)tm171Baud);
            break;
        case IMU_BNO_RVC: StatusLog.println(PSTR("[boot] IMU: BNO085 on Serial5 (RVC mode)")); break;
        case IMU_BNO_I2C: StatusLog.line(PSTR("[boot] IMU: BNO085 on I2C 0x%02X (pins 18 / 19)"), imuBnoAddr); bnoReadMs = millis(); break;
        case IMU_LSM_I2C: StatusLog.line(PSTR("[boot] IMU: LSM6DSK320X on I2C 0x%02X (pins 18 / 19)"), imuBnoAddr); break;
        default:
            StatusLog.println(PSTR("[boot] IMU NOT detected: no TM171 or BNO085 on Serial5, no BNO085 or LSM6DSK320X on I2C - no roll, no IMU heading (still looking for one)"));
            StatusLog.println(PSTR("[boot] IMU: an I2C IMU in the BNO085 slot needs, on the AiO, SJ1 on I2C-SDA0 (not RVC-RX5) and SLC bridged"));
    }
}

// From loop()
void imuProcess()
{
    if (watchdogTimer < WATCHDOG_THRESHOLD || keyaIntendToSteer) imuSteerMs = millis();
    // How long it was silent (gnssProcess looks at it when it is back), before what came while the loop was held up is
    // read too: its first new message puts the time to 0, and a restart in that time was not seen. Here it may be only the
    // loop that was held up, so it never counts as more than its zero is kept for: then only a jump of its heading tells
    const uint32_t upTo = min((uint32_t)TM171lastData, (uint32_t)IMU_ZERO_KEPT_MS);
    if (TM171DataSeen && upTo > imuSilentMs) imuSilentMs = upTo;
    switch (imuType)
    {
        case IMU_TM171:
            TM171process();
            tm171CalibLoop();                               // the gyro calibration from the web page (TM171.ino)
            tm171SettingLoop();                             // the settings from the web page (TM171.ino)
            break;
        case IMU_BNO_RVC:
            while (SerialImu->available()) rvcByte(SerialImu->read(), true);
            break;
        case IMU_BNO_I2C:
            if (millis() - bnoReadMs >= imuI2cEvery(BNO_READ_MS)) { bnoReadMs = millis(); bnoRead(); }
            bnoWatch();
            break;
        case IMU_LSM_I2C:
            if (millis() - lsmReadMs >= imuI2cEvery(LSM_READ_MS)) { lsmReadMs = millis(); lsmRead(); }
            lsmRawRead();                                   // the start direction test only (zStartDir.ino)
            lsmWatch();
            break;
        default:                                            // none yet: one may start later on Serial5, or answer on I2C
            imuListen();
            if (imuType == IMU_NONE) imuLook();
            if (imuType != IMU_NONE)
                StatusLog.line("[status] IMU: %s found on %s (it started after the Teensy)", imuName(), imuWhere());
            else bnoRetry();
            break;
    }
    if (TM171DataSeen && TM171lastData > imuSilentMs) imuSilentMs = TM171lastData;
    imuFreezeCheck();
}
