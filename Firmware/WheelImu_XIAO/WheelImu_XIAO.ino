/* WheelImu_XIAO.ino - the wheel IMU node: a TM171 on the steered wheel's knuckle, its yaw sent on the CAN bus.
   Part of the wheel IMU node that goes with the Teensy firmware AiO_WEB (Firmware/v4.5_AiO_WEB, zWheelImu.ino).
   Written 2026 by Claude (Anthropic) for renatorgr. The CAN frame (id 0x300, 250 kbit/s) is the one of the wheel IMU
   node in NikName227/AOG_v4_Firmware_WebConfig, so either firmware can read this node (only the layout is taken from
   there, no code: that repository has no licence). The TM171's frames: SYD Dynamics TransducerM user guide
   (EasyProtocol).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// WheelImu_XIAO.ino
// What the node does (README.md in this folder): it reads the TM171's roll-pitch-yaw frames on Serial1 and sends,
// for each one, a CAN frame with the yaw. The AiO board's Teensy takes the tractor's own IMU yaw from it and gets
// the wheel angle (zWheelImu.ino). The node does no sums of its own: it only passes the yaw on, quickly.
//
// CAN id 0x300 (standard 11 bits), 8 bytes, for every TM171 yaw (100 a second with the TM171 at 100 Hz), and at
// least every 20 ms (then with "valid" off while the TM171 is silent):
//   bytes 0-1  yaw x 100 (hundredths of a degree), signed, big-endian, -18000..18000
//   bytes 2-3  yaw rate x 100 (hundredths of a degree a second), signed, big-endian
//   byte 4     bit 0: valid (a yaw from the TM171 in the last 100 ms); other bits 0
//   byte 5     a counter, +1 every frame (the Teensy counts the frames that did not arrive)
//   byte 6     the TM171's quality figure (QoS, 0..5; 7 = not received)
//   byte 7     0
// (NikName227's firmware reads bytes 0-4 and leaves 5-7 alone.)
// CAN id 0x301 once a second: byte 0 the node's version, 1 the TM171's yaw frames in the last second (its rate, Hz),
// 2-3 TM171 frames with a bad checksum since start-up (big-endian), 4 QoS, 5-6 minutes since start-up (big-endian),
// 7 CAN frames that could not be sent in the last second.
//
// Wiring (README.md): TM171 TXD -> D7, TM171 RXD <- D6 (not needed to read it), CAN transceiver (SN65HVD230, 3.3 V)
// CTX <- D4, CRX -> D5. The same pins on a XIAO ESP32C3 and a XIAO ESP32S3.

#include <Arduino.h>
#include "driver/twai.h"

#define NODE_VERSION    1
#define IMU_BAUD        115200      // the TM171's UART (AgOpenGPS set-up)
#define IMU_RX_PIN      D7          // <- TM171 TXD
#define IMU_TX_PIN      D6          // -> TM171 RXD
#define CAN_TX_PIN      D4          // -> transceiver CTX (D)
#define CAN_RX_PIN      D5          // <- transceiver CRX (R)
#define CAN_ID_YAW      0x300
#define CAN_ID_INFO     0x301
#define IMU_FRESH_MS    100         // a yaw older than this is not "valid"
#define SEND_EVERY_MS   20          // a frame at least this often, also while the TM171 is silent
#define INFO_EVERY_MS   1000

// ---------------------------------------------------------------- the TM171 (EasyProtocol)
// Frame: AA 55, length L (4 + content), 4 bytes of payload information (byte 3 of the frame: the object, 35 = roll-pitch-
// yaw, 22 = status), the content, a Modbus CRC-16 of the length and the payload (little-endian). Roll-pitch-yaw content:
// a 4-byte time stamp, then roll, pitch, yaw as little-endian floats (degrees): yaw at frame byte 19. Status content:
// a 4-byte time stamp, the temperature (float), then the system status, its bits 0-2 the QoS (frame byte 17).
static uint8_t  fr[64];
static uint8_t  frPos = 0;
static uint32_t imuBad = 0;             // frames with a bad checksum or too long
static uint32_t imuYawCount = 0;        // yaw frames since start-up
static float    yawDeg = 0, yawRateDps = 0;
static uint32_t yawMs = 0;              // when the last yaw came (0 = never)
static uint32_t yawUs = 0;
static uint8_t  qos = 7;                // 7 = no status frame yet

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

static float wrap180(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void imuFrame()
{
    const uint8_t obj = fr[3];
    if (obj == 35 && fr[2] >= 4 + 16)                     // roll-pitch-yaw: time stamp + 3 floats
    {
        const float y = leFloat(fr + 19);
        if (!isfinite(y) || y < -360.0f || y > 360.0f) { imuBad++; return; }
        const uint32_t us = micros();
        if (yawMs != 0)
        {
            const float dt = (us - yawUs) * 1e-6f;
            if (dt > 0.002f && dt < 0.5f) yawRateDps = wrap180(y - yawDeg) / dt;
        }
        yawDeg = wrap180(y);
        yawUs = us;
        yawMs = millis();
        if (yawMs == 0) yawMs = 1;                        // (0 means "never")
        imuYawCount++;
    }
    else if (obj == 22 && fr[2] >= 4 + 11)                // status: its QoS
        qos = fr[17] & 0x07;
}

// one byte from the TM171; true when it completed a good frame
static bool imuByte(uint8_t b)
{
    if (frPos == 0) { if (b == 0xAA) fr[frPos++] = b; return false; }
    if (frPos == 1) { if (b == 0x55) fr[frPos++] = b; else frPos = (b == 0xAA) ? 1 : 0; return false; }
    if (frPos == 2)
    {
        if (b < 4 || (size_t)b + 5 > sizeof(fr)) { imuBad++; frPos = 0; return false; }
        fr[frPos++] = b;
        return false;
    }
    fr[frPos++] = b;
    if (frPos < fr[2] + 5) return false;
    const size_t n = frPos;
    frPos = 0;
    const uint16_t crc = modbusCrc(fr + 2, n - 4);       // the length byte and the payload
    if (crc != (uint16_t)(fr[n - 2] | (fr[n - 1] << 8))) { imuBad++; return false; }
    imuFrame();
    return true;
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
    Serial.printf("CAN start, try %lu: %s\n", (unsigned long)canStarts, canUp ? "started" : "NOT STARTED: check the pins (D4 / D5)");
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

static void sendYaw(uint32_t now)
{
    uint8_t d[8] = { 0 };
    const bool valid = yawMs != 0 && now - yawMs < IMU_FRESH_MS;
    put16(d, (int32_t)lroundf(yawDeg * 100.0f));
    put16(d + 2, valid ? (int32_t)lroundf(yawRateDps * 100.0f) : 0);
    d[4] = valid ? 1 : 0;
    d[5] = seq++;
    d[6] = qos;
    canSend(CAN_ID_YAW, d);
}

// ---------------------------------------------------------------- set-up and loop
static uint32_t lastSendMs = 0, lastInfoMs = 0, lastCount = 0, rateHz = 0;

void setup()
{
    Serial.begin(115200);                                   // USB: one status line a second, for the bench
    Serial1.begin(IMU_BAUD, SERIAL_8N1, IMU_RX_PIN, IMU_TX_PIN);
    canUp = canStart();
    canTryMs = millis();
    enableLoopWDT();                                        // the core restarts the node if loop() stops for 5 s
    Serial.printf("Wheel IMU node v%d: TM171 on D7 at %d baud, CAN on D4 / D5 at 250 kbit/s (%s)\n", NODE_VERSION, IMU_BAUD,
                  canUp ? "started" : "NOT STARTED: check the pins");
}

void loop()
{
    while (Serial1.available()) imuByte((uint8_t)Serial1.read());
    const uint32_t now = millis();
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
        canFailSec = 0;
        canSend(CAN_ID_INFO, d);
        // queued: into the controller; waiting: not acknowledged yet (8 = the queue full: nobody acknowledges)
        twai_status_info_t st = {};
        const uint32_t waiting = (canUp && twai_get_status_info(&st) == ESP_OK) ? st.msgs_to_tx : 0;
        Serial.printf("yaw %.2f deg, %.2f deg/s, TM171 %lu Hz, QoS %u, bad frames %lu | CAN queued %lu, waiting %lu, not sent %lu, bus off %lu\n",
                      yawDeg, yawRateDps, (unsigned long)rateHz, qos, (unsigned long)imuBad, (unsigned long)canQueued,
                      (unsigned long)waiting, (unsigned long)canFail, (unsigned long)canBusOff);
    }
}
