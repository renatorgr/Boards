/* WheelImu_Node.ino - the wheel IMU node: the wheel IMU board (WheelImu_Board) on the steered wheel's knuckle, its IMU's
   yaw sent on the CAN bus. The IMU is the board's own LSM6DSK320X, or a TM171 or a BNO085 on the board's J5.
   Part of the wheel IMU node that goes with the Teensy firmware AiO_WEB (Firmware/v4.5_AiO_WEB, zWheelImu.ino).
   Written 2026 by Claude (Anthropic) for renatorgr. The CAN frame (id 0x300, 250 kbit/s) is the one of the wheel IMU
   node in NikName227/AOG_v4_Firmware_WebConfig, so either firmware can read this node (only the layout is taken from
   there, no code: that repository has no licence). The TM171's frames: SYD Dynamics TransducerM user guide
   (EasyProtocol). The BNO085's frames: its UART-RVC mode, as the Teensy firmware's zImu.ino reads them. The LSM6DSK320X's registers and set-up steps follow ST's lsm6dsk320x-pid driver (BSD 3-Clause,
   Copyright (c) 2019 STMicroelectronics; no code copied), as the Teensy firmware's zImu.ino does.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// WheelImu_Node.ino
// What the node does (README.md in this folder): it reads its IMU's yaw and sends each one in a CAN frame. The AiO
// board's Teensy takes the tractor's own IMU yaw from it and gets the wheel angle (zWheelImu.ino). The node does no
// sums of the angle: it only passes the yaw on, quickly.
//
// Which IMU (chosen once, in the first 3 s after power-up, and kept until the next power-up):
//  - a TM171, or a BNO085 in UART-RVC mode, on J5 that sends in those 3 s;
//  - otherwise the board's own LSM6DSK320X (U3, on SPI), read at 100 Hz;
//  - neither (the board's IMU does not answer): the first of them that does, later. The board's IMU is asked again every 2 s.
// One IMU for a whole run: two IMUs on one knuckle can turn opposite ways (one fitted upside down), and the Teensy learns
// that way only once.
//
// CAN id 0x300 (standard 11 bits), 8 bytes, for every yaw (100 Hz), and at least every 20 ms (then with "valid"
// off while the IMU is silent):
//   bytes 0-1  yaw x 100 (hundredths of a degree), signed, big-endian, -18000..18000
//   bytes 2-3  yaw rate x 100 (hundredths of a degree a second), signed, big-endian
//   byte 4     bit 0: valid (a yaw from the IMU in the last 100 ms); other bits 0
//   byte 5     a counter, +1 every frame (the Teensy counts the frames that did not arrive)
//   byte 6     the TM171's quality figure (QoS, 0..5; 7 = not received, and always 7 with another IMU)
//   byte 7     the IMU: 0 a TM171, 1 the board's LSM6DSK320X (node v2; v1 sent 0), 2 a BNO085 (node v3)
// (NikName227's firmware reads bytes 0-4 and leaves 5-7 alone.)
// CAN id 0x301 at 1 Hz: byte 0 the node's version, 1 the IMU's yaws in the last second (its rate, Hz), 2-3 bad
// readings since start-up (TM171 or BNO085 frames with a bad checksum, or the board's IMU not answering; big-endian), 4 QoS, 5-6
// minutes since start-up (big-endian), 7 CAN frames that could not be sent in the last second.
//
// The board's ESP32-C3 pins (WheelImu_Board README, "ESP32-C3 pins"; the same chip and pins as a XIAO ESP32-C3, so the
// Arduino IDE's board XIAO_ESP32C3 builds it): CAN TX GPIO6, RX GPIO7 (TJA1051); TM171 TXD -> GPIO20, GPIO21 -> its RXD
// (not needed to read it); status LED GPIO3 (LED2); the IMU on SPI: GPIO10 SCK, GPIO8 MISO, GPIO9 MOSI, GPIO5 CS.

#include <Arduino.h>
#include <SPI.h>
#include "driver/twai.h"

#if !CONFIG_IDF_TARGET_ESP32C3
#error "This program is for the wheel IMU board's ESP32-C3 (Arduino IDE: board XIAO_ESP32C3)"
#endif

#define NODE_VERSION    4
#define IMU_BAUD        115200      // the TM171's UART (AgOpenGPS set-up); a BNO085's in RVC mode is the same, fixed
#define IMU_RX_PIN      20          // <- the TM171's or BNO085's TXD (J5)
#define IMU_TX_PIN      21          // -> TM171 RXD (J5)
#define CAN_TX_PIN      6           // -> TJA1051 TXD
#define CAN_RX_PIN      7           // <- TJA1051 RXD
#define LED_PIN         3           // status LED (LED2): see ledShow()
#define CAN_ID_YAW      0x300
#define CAN_ID_INFO     0x301
#define IMU_FRESH_MS    100         // a yaw older than this is not "valid"
#define SEND_EVERY_MS   20          // a frame at least this often, also while the IMU is silent
#define INFO_EVERY_MS   1000
#define CHOOSE_MS       3000        // a TM171 or BNO085 that sends within this after power-up is the node's IMU

enum ImuSource : uint8_t { SRC_TM171 = 0, SRC_CHIP = 1, SRC_BNO = 2 };   // as sent in byte 7 of 0x300
static uint8_t  src = SRC_TM171;
static bool     chosen = false;

// The yaw sent, whichever IMU gives it
static uint32_t imuBad = 0;             // bad readings: frames on J5 with a bad checksum (or too long); the chip not answering
static uint32_t imuYawCount = 0;        // yaws since start-up
static float    yawDeg = 0, yawRateDps = 0;
static uint32_t yawMs = 0;              // when the last yaw came (0 = never, or none to count on: invalid)
static uint8_t  qos = 7;                // the TM171's; 7 = no status frame yet, or another IMU

static float wrap180(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// ---------------------------------------------------------------- the TM171 (EasyProtocol)
// Frame: AA 55, length L (4 + content), 4 bytes of payload information (byte 3 of the frame: the object, 35 = roll-pitch-
// yaw, 22 = status), the content, a Modbus CRC-16 of the length and the payload (little-endian). Roll-pitch-yaw content:
// a 4-byte time stamp, then roll, pitch, yaw as little-endian floats (degrees): yaw at frame byte 19. Status content:
// a 4-byte time stamp, the temperature (float), then the system status, its bits 0-2 the QoS (frame byte 17).
static uint8_t  fr[64];
static uint8_t  frPos = 0;
static uint32_t tmYaws = 0;             // the TM171's yaw frames since start-up (used or not)
static uint32_t tmUs = 0;

static uint16_t modbusCrc(const uint8_t* p, size_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--)
    {
        crc ^= *p++;
        for (uint8_t b = 0; b < 8; b++) crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
    }
    return crc;
}

static float leFloat(const uint8_t* p)
{
    float f;
    memcpy(&f, p, 4);                   // the ESP32 is little-endian too
    return f;
}

static void imuFrame()
{
    const uint8_t obj = fr[3];
    if (obj == 35 && fr[2] >= 4 + 16)                     // roll-pitch-yaw: time stamp + 3 floats
    {
        const float y = leFloat(fr + 19);
        if (!isfinite(y) || y < -360.0f || y > 360.0f) { imuBad++; return; }
        tmYaws++;
        if (src != SRC_TM171) return;                     // the board's IMU was chosen: a TM171 plugged in later waits
        const uint32_t us = micros();
        if (yawMs != 0)
        {
            const float dt = (us - tmUs) * 1e-6f;
            if (dt > 0.002f && dt < 0.5f) yawRateDps = wrap180(y - yawDeg) / dt;
        }
        yawDeg = wrap180(y);
        tmUs = us;
        yawMs = millis();
        if (yawMs == 0) yawMs = 1;                        // (0 means "never")
        imuYawCount++;
    }
    else if (obj == 22 && fr[2] >= 4 + 11 && src == SRC_TM171)   // status: its QoS
        qos = fr[17] & 0x07;
}

// one byte from the TM171; true when it completed a good frame
static bool imuByte(uint8_t b)
{
    if (frPos == 0) { if (b == 0xAA) fr[frPos++] = b; return false; }
    if (frPos == 1) { if (b == 0x55) fr[frPos++] = b; else frPos = (b == 0xAA) ? 1 : 0; return false; }
    if (frPos == 2)
    {
        if (b < 4 || (size_t)b + 5 > sizeof(fr)) { if (src == SRC_TM171) imuBad++; frPos = 0; return false; }
        fr[frPos++] = b;
        return false;
    }
    fr[frPos++] = b;
    if (frPos < fr[2] + 5) return false;
    const size_t n = frPos;
    frPos = 0;
    const uint16_t crc = modbusCrc(fr + 2, n - 4);       // the length byte and the payload
    if (crc != (uint16_t)(fr[n - 2] | (fr[n - 1] << 8))) { if (src == SRC_TM171) imuBad++; return false; }
    imuFrame();
    return true;
}

// ---------------------------------------------------------------- a BNO085 in UART-RVC mode (its pin P0 at 3.3 V)
// frames at 100 Hz of 19 bytes: AA AA, an index, yaw, pitch, roll (little-endian, hundredths of a degree), three
// accelerations, 3 other bytes, the sum of the 16 bytes after AA AA. It sends no rate: taken from the yaws of the last
// 0.1 s, as one step of 0.01 deg between two frames would read 1 deg/s (the Teensy takes a rate above 0.5 deg/s,
// standing, for wheels being turned).
#define RVC_FRAMES_NEEDED  3            // good frames before it counts as found
#define RVC_RATE_N         10           // yaws back for the rate
static uint8_t  rvc[19];
static uint8_t  rvcPos = 0;
static uint32_t rvcGood = 0;            // good frames since start-up (used or not)
static float    rvcYaw[RVC_RATE_N];
static uint32_t rvcUs[RVC_RATE_N];
static uint8_t  rvcN = 0, rvcAt = 0;    // yaws kept, and where the next one goes (the oldest, once all are kept)

static void rvcByte(uint8_t b)
{
    if (rvcPos < 2) { if (b == 0xAA) rvc[rvcPos++] = b; else rvcPos = 0; return; }
    rvc[rvcPos++] = b;
    if (rvcPos < sizeof(rvc)) return;
    rvcPos = 0;
    uint8_t sum = 0;
    for (uint8_t k = 2; k < 18; k++) sum += rvc[k];
    const int16_t raw = (int16_t)(rvc[3] | (rvc[4] << 8));
    if (sum != rvc[18] || raw < -18000 || raw > 18000) { if (src == SRC_BNO) imuBad++; return; }
    rvcGood++;
    if (src != SRC_BNO) return;                           // not the IMU used: only counted
    const float y = raw * 0.01f;
    const uint32_t us = micros();
    if (rvcN && us - rvcUs[(rvcAt + RVC_RATE_N - 1) % RVC_RATE_N] > IMU_FRESH_MS * 1000UL) rvcN = rvcAt = 0;   // a gap: afresh
    if (rvcN)
    {
        const uint8_t old = rvcN < RVC_RATE_N ? 0 : rvcAt;
        const float dt = (us - rvcUs[old]) * 1e-6f;
        if (dt > 0.002f) yawRateDps = wrap180(y - rvcYaw[old]) / dt;
    }
    else yawRateDps = 0;
    rvcYaw[rvcAt] = y;
    rvcUs[rvcAt] = us;
    rvcAt = (rvcAt + 1) % RVC_RATE_N;
    if (rvcN < RVC_RATE_N) rvcN++;
    yawDeg = y;
    yawMs = millis();
    if (yawMs == 0) yawMs = 1;
    imuYawCount++;
}

// ---------------------------------------------------------------- the board's IMU: ST LSM6DSK320X on SPI
// The chip fuses its gyro and accelerometer itself (SFLP: a game rotation vector, no magnetometer) and keeps the result
// as a quaternion in four half-precision floats, at 120 Hz; read every CHIP_READ_MS. The yaw comes from the
// quaternion; its rate from the gyro (less the bias the fusion has learned), turned to the vertical: a rate taken from
// the quaternion's steps (about 0.05 deg each) would read several degrees a second at rest, and the Teensy takes a
// rate above 0.5 deg/s, standing, for wheels being turned.
#define CHIP_SCK        10
#define CHIP_MISO       8           // a strapping pin, held high on the board (R6)
#define CHIP_MOSI       9           // the BOOT pin, held high on the board (R8)
#define CHIP_CS         5
#define CHIP_SPI_HZ     8000000     // the chip takes up to 10 MHz
#define CHIP_READ_MS    10
#define CHIP_SETTLE_MS  1000        // after a start, the fusion's first second is not sent (its tilt still settles)
#define CHIP_BAD_MS     500         // no good reading for this long: started again...
#define CHIP_CHECK_MS   1000        // ...and its settings are read back this often
#define CHIP_RESTART_MS 2000        // at most one start this often

// Registers (ST's lsm6dsk320x_reg.h). FUNC_CFG_ACCESS bit 7 opens the embedded functions' bank, where the fusion is.
#define LSM_FUNC_CFG    0x01        // bit 7: embedded bank, bit 2: software power-on reset (then 30 ms)
#define LSM_IF_CFG      0x03        // bit 0: I2C and I3C off (SPI only)
#define LSM_WHO_AM_I    0x0F
#define LSM_ID          0x75        // what WHO_AM_I reads on an LSM6DSK320X
#define LSM_CTRL1       0x10        // accelerometer: bits 0-3 rate, bits 4-6 mode (0 = high performance)
#define LSM_CTRL2       0x11        // gyro: the same
#define LSM_CTRL3       0x12        // bit 6 BDU (both bytes of a value from the same sample), bit 2 IF_INC (address + 1)
#define LSM_CTRL6       0x15        // bits 0-2: gyro full scale (2 = 500 dps)
#define LSM_CTRL8       0x17        // bits 0-1: accelerometer full scale (3 = 16 g: a knuckle's shocks)
#define LSM_OUTX_L_G    0x22        // gyro X, Y, Z, low byte first (6 bytes)
#define LSM_ODR_240HZ   0x07
#define LSM_EMB_EN_A    0x04        // embedded bank: bit 1 SFLP game rotation vector on
#define LSM_GBIAS       0x18        // embedded bank: the gyro bias the fusion learned, X, Y, Z (6 bytes, 4.375 mdps a bit)
#define LSM_QUAT        0x2A        // embedded bank: W, X, Y, Z, half-precision floats, low byte first (8 bytes)
#define LSM_SFLP_ODR    0x5E        // embedded bank: bits 3-5 its rate (3 = 120 Hz); the other bits keep their value
#define LSM_EMB_INIT_A  0x66        // embedded bank: bit 1 starts the SFLP afresh
#define LSM_SFLP_120HZ  3
#define LSM_GYRO_DPS    0.0175f     // a bit at 500 dps
#define LSM_GBIAS_DPS   0.004375f

static bool     chipFound = false;      // it answered at power-up
static uint32_t chipStarts = 0;
static uint8_t  chipWho = 0;            // what its WHO_AM_I read last

static bool     chipOk = false;         // set up, its settings read back right
static uint32_t chipStartMs = 0, chipReadMs = 0, chipGoodMs = 0, chipCheckMs = 0;
static const SPISettings chipSpi(CHIP_SPI_HZ, MSBFIRST, SPI_MODE3);

static void chipRegs(uint8_t reg, uint8_t* buf, uint8_t n)
{
    SPI.beginTransaction(chipSpi);
    digitalWrite(CHIP_CS, LOW);
    SPI.transfer((uint8_t)(reg | 0x80));                  // bit 7: read
    for (uint8_t k = 0; k < n; k++) buf[k] = SPI.transfer(0);
    digitalWrite(CHIP_CS, HIGH);
    SPI.endTransaction();
}

static uint8_t chipReg(uint8_t reg)
{
    uint8_t v = 0;
    chipRegs(reg, &v, 1);
    return v;
}

static void chipWrite(uint8_t reg, uint8_t val)
{
    SPI.beginTransaction(chipSpi);
    digitalWrite(CHIP_CS, LOW);
    SPI.transfer((uint8_t)(reg & 0x7F));
    SPI.transfer(val);
    digitalWrite(CHIP_CS, HIGH);
    SPI.endTransaction();
}

// Read, change some bits, write back (bits outside mask keep the value the chip has)
static void chipBits(uint8_t reg, uint8_t mask, uint8_t bits)
{
    chipWrite(reg, (uint8_t)((chipReg(reg) & ~mask) | (bits & mask)));
}

// Half-precision float (1 sign, 5 exponent, 10 fraction bits) -> float; infinity and NaN come back as NaN
static float chipHalf(uint16_t h)
{
    const int e = (h >> 10) & 0x1F, m = h & 0x3FF;
    const float v = e == 0 ? m * (1.0f / 16777216.0f)     // tiny: m x 2^-24
                  : e == 31 ? NAN : ldexpf(1.0f + m / 1024.0f, e - 15);
    return (h & 0x8000) ? -v : v;
}

static int16_t le16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }

// The chip from its power-on state: accelerometer and gyro at 240 Hz (16 g, 500 dps), the fusion at 120 Hz. About
// 35 ms (the reset's 30 ms wait). True when it answered and its settings read back.
static bool chipStart()
{
    chipStarts++;
    chipStartMs = chipGoodMs = chipCheckMs = millis();
    chipWrite(LSM_FUNC_CFG, 0x00);                        // the main bank (a node restart between chipRead's bank writes)
    chipWho = chipReg(LSM_WHO_AM_I);
    if (chipWho != LSM_ID) return chipOk = false;
    chipWrite(LSM_FUNC_CFG, 0x04);                        // software power-on reset: every register as from power-up
    delay(30);
    chipBits(LSM_IF_CFG, 0x01, 0x01);                     // SPI only: I2C off (its pins carry SPI)
    chipWrite(LSM_CTRL3, 0x44);                           // BDU, IF_INC
    chipBits(LSM_CTRL6, 0x07, 2);                         // 500 dps
    chipBits(LSM_CTRL8, 0x03, 3);                         // 16 g
    chipWrite(LSM_CTRL1, LSM_ODR_240HZ);                  // high performance, 240 Hz
    chipWrite(LSM_CTRL2, LSM_ODR_240HZ);
    chipWrite(LSM_FUNC_CFG, 0x80);                        // the embedded bank
    chipBits(LSM_SFLP_ODR, 0x38, LSM_SFLP_120HZ << 3);
    chipBits(LSM_EMB_EN_A, 0x02, 0x02);                   // game rotation vector on
    chipBits(LSM_EMB_INIT_A, 0x02, 0x02);                 // ...from a fresh start
    const bool fusion = (chipReg(LSM_EMB_EN_A) & 0x02) != 0;
    chipWrite(LSM_FUNC_CFG, 0x00);                        // back to the main bank
    chipWho = chipReg(LSM_WHO_AM_I);
    chipOk = fusion && chipWho == LSM_ID && chipReg(LSM_CTRL1) == LSM_ODR_240HZ && chipReg(LSM_CTRL2) == LSM_ODR_240HZ;
    return chipOk;
}

// At power-up: does the board's IMU answer? If not (a fault: it is soldered on), the pins are let go and the node waits
// for a TM171 (GPIO9 is the BOOT button too).
static void chipProbe()
{
    pinMode(CHIP_CS, OUTPUT);
    digitalWrite(CHIP_CS, HIGH);
    SPI.begin(CHIP_SCK, CHIP_MISO, CHIP_MOSI, -1);
    chipFound = chipStart();
    if (chipFound) return;
    SPI.end();
    pinMode(CHIP_CS, INPUT);
    pinMode(CHIP_MOSI, INPUT);
    pinMode(CHIP_SCK, INPUT);
}

// One reading: the quaternion, the gyro and the fusion's gyro bias. A quaternion that is no rotation (all zero: the chip
// lost its settings in a power dip; NaN) is a bad reading.
static void chipRead(uint32_t now)
{
    uint8_t g[6], gb[6], q[8];
    chipRegs(LSM_OUTX_L_G, g, sizeof(g));
    chipWrite(LSM_FUNC_CFG, 0x80);
    chipRegs(LSM_GBIAS, gb, sizeof(gb));
    chipRegs(LSM_QUAT, q, sizeof(q));
    chipWrite(LSM_FUNC_CFG, 0x00);                        // always back to the main bank
    float w = chipHalf((uint16_t)le16(q)), x = chipHalf((uint16_t)le16(q + 2)), y = chipHalf((uint16_t)le16(q + 4)),
          z = chipHalf((uint16_t)le16(q + 6));
    const float norm = sqrtf(w * w + x * x + y * y + z * z);
    if (!(norm > 0.9f && norm < 1.1f)) { imuBad++; return; }
    w /= norm; x /= norm; y /= norm; z /= norm;
    chipGoodMs = now;
    if (now - chipStartMs < CHIP_SETTLE_MS) return;
    // yaw as zImu.ino turns a quaternion into one: clockwise, like a heading
    const float yaw = -atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * (float)RAD_TO_DEG;
    // the vertical in the chip's axes (the rotation's third row): the gyro along it is the turn about the vertical,
    // whichever face of the board is up (anticlockwise seen from above: the yaw's sign the other way)
    const float ux = 2.0f * (x * z - w * y), uy = 2.0f * (y * z + w * x), uz = 1.0f - 2.0f * (x * x + y * y);
    float bx = le16(gb) * LSM_GBIAS_DPS, by = le16(gb + 2) * LSM_GBIAS_DPS, bz = le16(gb + 4) * LSM_GBIAS_DPS;
    if (fabsf(bx) > 10.0f || fabsf(by) > 10.0f || fabsf(bz) > 10.0f) bx = by = bz = 0;   // (not a bias: left out)
    const float up = (le16(g) * LSM_GYRO_DPS - bx) * ux + (le16(g + 2) * LSM_GYRO_DPS - by) * uy +
                     (le16(g + 4) * LSM_GYRO_DPS - bz) * uz;
    yawDeg = wrap180(yaw);
    yawRateDps = -up;
    yawMs = now;
    if (yawMs == 0) yawMs = 1;
    imuYawCount++;
}

// ---------------------------------------------------------------- the CAN bus (the ESP32's TWAI controller)
static bool     canUp = false;
static uint32_t canQueued = 0, canFail = 0, canFailSec = 0, canBusOff = 0, canStarts = 0, canTryMs = 0;
static uint8_t  seq = 0;

static bool canStart()
{
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
    g.tx_queue_len = 8;
    g.rx_queue_len = 8;
    g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;
    const twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
    const twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    canStarts++;
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK) { twai_stop(); twai_driver_uninstall(); }   // (still installed: a failed restart)
    if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
    if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
    return true;
}

// The controller did not start (canStart false): tried again every 2 s, and said on the USB serial each time.
static void canRetry(uint32_t now)
{
    if (canUp || now - canTryMs < 2000) return;
    canTryMs = now;
    canUp = canStart();
    Serial.printf("CAN start, try %lu: %s\n", (unsigned long)canStarts, canUp ? "started" : "NOT STARTED: check the TJA1051 and its 3.3 V");
}

// A frame into the controller's queue. Never waits: with nobody on the bus to acknowledge (the AiO board off, a wire
// off) the queue fills and the frame is counted as not sent; the yaw of the next frame is newer anyway. A frame
// queued is not sent yet: it waits for a receiver's acknowledgement (the status line shows how many wait).
static void canSend(uint32_t id, const uint8_t* d)
{
    if (!canUp) { canFail++; canFailSec++; return; }
    twai_message_t m = {};
    m.identifier = id;
    m.data_length_code = 8;
    memcpy(m.data, d, 8);
    if (twai_transmit(&m, 0) == ESP_OK) canQueued++;      // (queued: sent once a receiver acknowledges it)
    else { canFail++; canFailSec++; }
}

// The controller would not go on (its recovery or its start refused): stopped, and started again by canRetry() in 2 s.
static void canStop(const char* why)
{
    twai_stop();                    // (refused when it is not running: bus off or stopped already)
    twai_driver_uninstall();        // (refused while it recovers: canStart() tries again)
    canUp = false;
    canTryMs = millis();
    Serial.printf("CAN %s: started again in 2 s\n", why);
}

// Bus off (too many errors: a wire touching another, no termination): the controller stops itself. Start the
// recovery, and start it again once it has recovered; if either is refused, it is started from scratch.
static void canWatch()
{
    if (!canUp) return;
    uint32_t a = 0;
    if (twai_read_alerts(&a, 0) != ESP_OK) return;
    if (a & TWAI_ALERT_BUS_OFF)
    {
        canBusOff++;
        if (twai_initiate_recovery() != ESP_OK) { canStop("bus off, recovery refused"); return; }
    }
    if ((a & TWAI_ALERT_BUS_RECOVERED) && twai_start() != ESP_OK) { canStop("recovered, start refused"); return; }
    twai_message_t m;
    while (twai_receive(&m, 0) == ESP_OK) {}                // nothing for the node on the bus: emptied, not read
}

static void put16(uint8_t* p, int32_t v)
{
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    p[0] = (uint8_t)((uint16_t)v >> 8);
    p[1] = (uint8_t)v;
}

static bool yawValid(uint32_t now) { return yawMs != 0 && now - yawMs < IMU_FRESH_MS; }

static void sendYaw(uint32_t now)
{
    uint8_t d[8] = { 0 };
    const bool valid = yawValid(now);
    put16(d, (int32_t)lroundf(yawDeg * 100.0f));
    put16(d + 2, valid ? (int32_t)lroundf(yawRateDps * 100.0f) : 0);
    d[4] = valid ? 1 : 0;
    d[5] = seq++;
    d[6] = qos;
    d[7] = src;
    canSend(CAN_ID_YAW, d);
}

// The chosen board IMU: read every CHIP_READ_MS, its settings checked every CHIP_CHECK_MS. Silent for CHIP_BAD_MS, or
// its settings gone (a power dip puts them back to the power-up values): started again, at most every CHIP_RESTART_MS.
static uint32_t chipRestartMs = 0;

static void chipLoop(uint32_t now)
{
    if (chipOk && now - chipReadMs >= CHIP_READ_MS) { chipReadMs = now; chipRead(now); }
    bool bad = !chipOk || now - chipGoodMs >= CHIP_BAD_MS;
    if (!bad && now - chipCheckMs >= CHIP_CHECK_MS)
    {
        chipCheckMs = now;
        if (chipReg(LSM_WHO_AM_I) != LSM_ID || chipReg(LSM_CTRL1) != LSM_ODR_240HZ) { imuBad++; bad = true; }
    }
    if (!bad || now - chipRestartMs < CHIP_RESTART_MS) return;
    chipRestartMs = now;
    const bool ok = chipStart();
    // the fusion starts afresh, its yaw from another zero: one frame "not valid" at once, so the Teensy starts again
    // with it too (and none valid until CHIP_SETTLE_MS has gone)
    yawMs = 0;
    sendYaw(millis());
    Serial.printf("Board IMU (LSM6DSK320X) silent or reset: started again, start %lu: %s\n", (unsigned long)chipStarts,
                  ok ? "it answers" : "NO ANSWER");
}

// Once: the IMU on J5 that sends in the first CHOOSE_MS, a TM171 or a BNO085, is the node's; without one, the board's
// IMU if it answers. With neither, whichever comes first later: one on J5, or the board's, asked again every 2 s (asked
// only at power-up, a board whose IMU was slow to start then had none until its power was taken off and on).
static void choose(uint32_t now)
{
    if (chosen) return;
    if (tmYaws > 0) Serial.println("IMU used: the TM171 (it sends)");
    else if (rvcGood >= RVC_FRAMES_NEEDED) { src = SRC_BNO; Serial.println("IMU used: the BNO085 (it sends, UART-RVC)"); }
    else if (now < CHOOSE_MS) return;
    else if (chipFound) { src = SRC_CHIP; Serial.println("IMU used: the board's LSM6DSK320X (nothing on J5 sent in the first 3 s)"); }
    else
    {
        static bool said = false;
        if (!said) Serial.println("IMU: nothing sends on J5 and the board's IMU does not answer: waiting for one of them");
        said = true;
        if (now - chipStartMs >= CHIP_RESTART_MS) chipProbe();
        return;
    }
    chosen = true;
    if (src == SRC_TM171) return;
    yawMs = 0;
    qos = 7;
    imuBad = 0;                                           // (bytes from an empty J5, or not a TM171's: none of this IMU's)
}

// The status LED (LED2): on = the IMU sends and the AiO board takes the frames; slow blink
// (at 1 Hz) = the IMU sends but nobody on the CAN bus takes the frames; quick blink (5 Hz) = no yaw.
static bool canOk = false;              // the last second's frames all went into the controller (someone acknowledges)

static void ledShow(uint32_t now)
{
    bool on = true;
    if (!yawValid(now)) on = (now / 100) % 2;
    else if (!canOk)    on = (now / 500) % 2;
    digitalWrite(LED_PIN, on ? HIGH : LOW);
}

// ---------------------------------------------------------------- set-up and loop
static uint32_t lastSendMs = 0, lastInfoMs = 0, lastCount = 0, rateHz = 0;

void setup()
{
    Serial.begin(115200);                                   // USB: a status line at 1 Hz, for the bench
    pinMode(LED_PIN, OUTPUT);
    Serial1.begin(IMU_BAUD, SERIAL_8N1, IMU_RX_PIN, IMU_TX_PIN);
    chipProbe();
    canUp = canStart();
    canTryMs = millis();
    enableLoopWDT();                                        // the core restarts the node if loop() stops for 5 s
    char chip[64];
    if (chipFound) snprintf(chip, sizeof(chip), "LSM6DSK320X found");
    else snprintf(chip, sizeof(chip), "NOT FOUND (WHO_AM_I 0x%02X, not 0x%02X)", chipWho, LSM_ID);
    Serial.printf("Wheel IMU node v%d: board IMU %s, J5 (TM171 or BNO085) at %d baud, CAN at 250 kbit/s (%s)\n",
                  NODE_VERSION, chip, IMU_BAUD, canUp ? "started" : "NOT STARTED");
}

void loop()
{
    while (Serial1.available())
    {
        const uint8_t b = (uint8_t)Serial1.read();
        if (!chosen || src == SRC_TM171) imuByte(b);
        if (!chosen || src == SRC_BNO) rvcByte(b);
    }
    const uint32_t now = millis();
    choose(now);
    if (src == SRC_CHIP) chipLoop(now);
    // a new yaw goes at once (the Teensy compares it with the tractor's IMU, so it must not wait); without one, a
    // frame every SEND_EVERY_MS says the node is there
    if (imuYawCount != lastCount || now - lastSendMs >= SEND_EVERY_MS)
    {
        lastCount = imuYawCount;
        lastSendMs = now;
        sendYaw(now);
    }
    canWatch();
    canRetry(now);
    ledShow(now);
    if (now - lastInfoMs >= INFO_EVERY_MS)
    {
        lastInfoMs = now;
        static uint32_t countSec = 0;
        rateHz = imuYawCount - countSec;
        countSec = imuYawCount;
        uint8_t d[8] = { 0 };
        d[0] = NODE_VERSION;
        d[1] = rateHz > 255 ? 255 : (uint8_t)rateHz;
        const uint32_t bad = imuBad > 65535 ? 65535 : imuBad;
        d[2] = (uint8_t)(bad >> 8); d[3] = (uint8_t)bad;
        d[4] = qos;
        const uint32_t mins = now / 60000;
        d[5] = (uint8_t)((mins > 65535 ? 65535 : mins) >> 8); d[6] = (uint8_t)(mins > 65535 ? 65535 : mins);
        d[7] = canFailSec > 255 ? 255 : (uint8_t)canFailSec;
        canOk = canUp && canFailSec == 0;
        canFailSec = 0;
        canSend(CAN_ID_INFO, d);
        // queued: into the controller; waiting: not acknowledged yet (8 = the queue full: nobody acknowledges)
        twai_status_info_t st = {};
        const uint32_t waiting = (canUp && twai_get_status_info(&st) == ESP_OK) ? st.msgs_to_tx : 0;
        if (src == SRC_CHIP)
            Serial.printf("yaw %.2f deg, %.2f deg/s, board IMU %lu Hz, starts %lu, bad readings %lu",
                          yawDeg, yawRateDps, (unsigned long)rateHz, (unsigned long)chipStarts, (unsigned long)imuBad);
        else if (src == SRC_BNO)
            Serial.printf("yaw %.2f deg, %.2f deg/s, BNO085 %lu Hz, bad frames %lu",
                          yawDeg, yawRateDps, (unsigned long)rateHz, (unsigned long)imuBad);
        else
            Serial.printf("yaw %.2f deg, %.2f deg/s, TM171 %lu Hz, QoS %u, bad frames %lu",
                          yawDeg, yawRateDps, (unsigned long)rateHz, qos, (unsigned long)imuBad);
        Serial.printf(" | CAN queued %lu, waiting %lu, not sent %lu, bus off %lu\n", (unsigned long)canQueued,
                      (unsigned long)waiting, (unsigned long)canFail, (unsigned long)canBusOff);
    }
}
