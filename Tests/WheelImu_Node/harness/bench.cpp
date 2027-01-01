/* harness/bench.cpp - the bench: time, the IMUs, the CAN controller
   Part of the wheel IMU node's test harness (folder Tests/WheelImu_Node of the Boards repository).
   Written 2027 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "bench.h"
#include "Arduino.h"
#include "SPI.h"
#include "driver/twai.h"
#include <dlfcn.h>
#include <cstdlib>

namespace bench
{
World* W = nullptr;

std::string fmt(const char* format, ...)
{
    char b[1024];
    va_list a;
    va_start(a, format);
    vsnprintf(b, sizeof(b), format, a);
    va_end(a);
    return b;
}

static float wrap(double a) { a = std::fmod(a, 360.0); return (float)(a > 180 ? a - 360 : a < -180 ? a + 360 : a); }

// ---------------------------------------------------------------- the LSM6DSK320X
void Chip::powerOn()
{
    memset(main, 0, sizeof(main));
    memset(emb, 0, sizeof(emb));
    main[0x0F] = 0x75;
    emb[0x5E] = 0x0B;                               // (its power-on value has other bits set)
    fusion = false;
    resetUntil = 0;
}

static uint16_t half(float f)
{
    const uint16_t sign = std::signbit(f) ? 0x8000 : 0;
    f = fabsf(f);
    if (f < 6.0e-5f) return (uint16_t)(sign | (uint16_t)lroundf(f * 16777216.0f));
    int e;
    const float m = frexpf(f, &e);                  // m 0.5..1
    long frac = lroundf((m * 2 - 1) * 1024);
    e += 14;
    if (frac == 1024) { frac = 0; e++; }
    return (uint16_t)(sign | (e << 10) | frac);
}

uint8_t Chip::read(uint8_t r)
{
    const bool bank = main[0x01] & 0x80;
    if (r == 0x01 || !bank)
    {
        if (r >= 0x22 && r < 0x28 && (main[0x11] & 0x0F))
        {
            // the gyro: the knuckle's turn about the vertical (clockwise +, so minus about "up"), and its bias
            const float up = -(float)W->rate * (upsideDown ? -1.0f : 1.0f);
            const float dps[3] = { biasDps[0], biasDps[1], biasDps[2] + up };
            const int16_t v = (int16_t)lroundf(dps[(r - 0x22) / 2] / 0.0175f);
            return (r & 1) ? (uint8_t)((uint16_t)v >> 8) : (uint8_t)v;
        }
        return main[r];
    }
    if (!fusion) return emb[r];
    if (r >= 0x18 && r < 0x1E)
    {
        const int16_t v = (int16_t)lroundf(biasDps[(r - 0x18) / 2] / 0.004375f);
        return (r & 1) ? (uint8_t)((uint16_t)v >> 8) : (uint8_t)v;
    }
    if (r >= 0x2A && r < 0x32)
    {
        // turned about the vertical from where the fusion started (anticlockwise +), lying on its back or its face
        const float a = -(float)wrap(W->yaw - zero) * 0.5f / (float)RAD_TO_DEG;
        const float q[4] = { upsideDown ? 0 : cosf(a), upsideDown ? cosf(a) : 0, upsideDown ? sinf(a) : 0, upsideDown ? 0 : sinf(a) };
        const uint16_t h = half(q[(r - 0x2A) / 2]);
        return (r & 1) ? (uint8_t)(h >> 8) : (uint8_t)h;
    }
    return emb[r];
}

void Chip::write(uint8_t r, uint8_t v)
{
    if (r == 0x01)
    {
        if (v & 0x04) { powerOn(); resetUntil = W->now + 0.025; return; }
        main[r] = v;
        return;
    }
    if (!(main[0x01] & 0x80)) { if (r != 0x0F) main[r] = v; return; }
    if (r == 0x66 && (v & 0x02)) { zero = W->yaw; v &= 0xFD; }
    emb[r] = v;
    const bool on = emb[0x04] & 0x02;
    if (on && !fusion) zero = W->yaw;
    fusion = on;
}

uint8_t Chip::transfer(uint8_t out)
{
    if (cs || !powered || !answers || W->now < resetUntil) { first = false; return 0xFF; }
    if (first) { first = false; reading = out & 0x80; reg = out & 0x7F; return 0; }
    const uint8_t r = reg;
    reg = (uint8_t)((reg + 1) & 0x7F);
    if (reading) return read(r);
    write(r, out);
    return 0;
}

// ---------------------------------------------------------------- the world
World::World() { W = this; drive = [](double) { return 0.0; }; }
World::~World() { power(false); W = nullptr; }

void World::power(bool on)
{
    if (!on)
    {
        if (lib_) dlclose(lib_);
        lib_ = nullptr;
        up = led = false;
        can = NotInstalled;
        tx.clear();
        rx.clear();
        alerts = 0;
        return;
    }
    const char* dir = getenv("WIMU_LIB_DIR");
    lib_ = dlopen((std::string(dir ? dir : "build") + "/node.so").c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!lib_) { fprintf(stderr, "%s\n", dlerror()); exit(2); }
    setup_ = (void (*)())dlsym(lib_, "node_setup");
    loop_ = (void (*)())dlsym(lib_, "node_loop");
    chip.powerOn();                                 // (the chip is on the board: its power is the node's)
    j5Start();                                      // (and so is the one on J5)
    up = true;
    upAt = now;
    setup_();
}

void World::j5Start() { nextJ5_ = now + 0.5; j5Zero = yaw; }

void World::run(double seconds)
{
    for (const double until = now + seconds; now < until - 1e-9;)
    {
        tick();
        if (!up) continue;
        const double t = now;
        loop_();
        if (now - t > longestLoop) longestLoop = now - t;
    }
}

static void put(std::vector<uint8_t>& b, float f) { uint8_t x[4]; memcpy(x, &f, 4); b.insert(b.end(), x, x + 4); }

// A TM171's frame: AA 55, the length, 4 bytes that say what it is, the content, a Modbus CRC
static std::vector<uint8_t> tmFrame(uint8_t object, const std::vector<uint8_t>& content)
{
    std::vector<uint8_t> f = { 0xAA, 0x55, (uint8_t)(content.size() + 4), object, 0xAC, 0x21, 0x00 };
    f.insert(f.end(), content.begin(), content.end());
    uint16_t crc = 0xFFFF;
    for (size_t i = 2; i < f.size(); i++)
        for (int b = (crc ^= f[i], 0); b < 8; b++) crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
    f.push_back((uint8_t)crc);
    f.push_back((uint8_t)(crc >> 8));
    return f;
}

void World::j5Send(const std::vector<uint8_t>& b)
{
    for (uint8_t x : b) if (rx.size() < 256) rx.push_back(j5Errors && rnd() % 50 == 0 ? (uint8_t)(x ^ (1 << rnd() % 8)) : x);
}

void World::tick()
{
    now += 0.001;
    const double r = drive(now);
    if (fabs(r - rate) > 1e-6) steadySince = now;
    rate = r;
    yaw += rate * 0.001;
    past.push_back(yaw);

    // J5
    const double y = (j5UpsideDown ? -1 : 1) * (yaw - j5Zero);
    if (j5Noise) { for (int i = 0; i < 3; i++) if (rx.size() < 256) rx.push_back((uint8_t)rnd()); }
    else if (j5 != J5::Nothing && !j5Off && now >= nextJ5_ - 1e-6)
    {
        nextJ5_ = now + (j5 == J5::Bno085 ? 0.01 : 1 / j5Hz);
        if (j5 == J5::TM171)
        {
            std::vector<uint8_t> c;
            put(c, (float)now); put(c, 1.2f); put(c, -0.4f); put(c, wrap(y));
            j5Send(tmFrame(35, c));
            if (now - lastQos_ >= 1)
            {
                lastQos_ = now;
                c.clear();
                put(c, (float)now); put(c, 31.5f);
                for (uint8_t x : { 0, 0, 4, 0 }) c.push_back(x);
                j5Send(tmFrame(22, c));
            }
        }
        else
        {
            uint8_t f[19] = { 0xAA, 0xAA };
            f[2] = (uint8_t)(now * 100);
            const int16_t v[3] = { (int16_t)lroundf(wrap(y) * 100), 120, -40 };
            for (int i = 0; i < 3; i++) { f[3 + i * 2] = (uint8_t)v[i]; f[4 + i * 2] = (uint8_t)((uint16_t)v[i] >> 8); }
            for (int i = 2; i < 18; i++) f[18] = (uint8_t)(f[18] + f[i]);
            j5Send({ f, f + 19 });
        }
    }

    // the CAN bus: two frames a ms at most, each only with somebody to acknowledge it
    if (can == Running && canShort && !tx.empty())
    {
        if (errSince < 0) errSince = now;
        if (now - errSince > 0.02) { can = BusOff; alerts |= TWAI_ALERT_BUS_OFF; errSince = -1; }
    }
    else errSince = -1;
    if (can == Running && !canShort && !aioOff)
        for (int i = 0; i < 2 && !tx.empty(); i++)
        {
            Frame f = tx.front();
            tx.pop_front();
            f.at = now;
            if (heard) heard(f);
        }
    if (can == Recovering)
    {
        if (canShort) recoverSince = now;
        else if (now - recoverSince > 0.006) { can = Stopped; alerts |= TWAI_ALERT_BUS_RECOVERED; }
    }
}
}

// ---------------------------------------------------------------- what the program calls
using bench::W;
UsbSerial Serial;
Uart Serial1;
SpiBus SPI;

uint32_t millis() { return (uint32_t)((W->now - W->upAt) * 1000 + 0.5); }
uint32_t micros() { return (uint32_t)((W->now - W->upAt) * 1000000 + 0.5); }
void delay(uint32_t ms) { while (ms--) W->tick(); }
void pinMode(uint8_t, uint8_t) {}
void enableLoopWDT() { W->wdt = true; }
void digitalWrite(uint8_t pin, uint8_t v)
{
    if (pin == 3 && W->led != (v != 0)) { W->led = v != 0; W->ledLog.push_back({ W->now, W->led }); }
    if (pin == 5) { W->chip.cs = v != 0; W->chip.first = true; }
}
void UsbSerial::printf(const char* format, ...)
{
    char b[512];
    va_list a;
    va_start(a, format);
    vsnprintf(b, sizeof(b), format, a);
    va_end(a);
    W->said += b;
}
void Uart::begin(unsigned long, uint32_t, int, int) {}
int Uart::available() { return (int)W->rx.size(); }
int Uart::read() { if (W->rx.empty()) return -1; const uint8_t b = W->rx.front(); W->rx.pop_front(); return b; }
void SpiBus::begin(int, int, int, int) {}
void SpiBus::end() {}
uint8_t SpiBus::transfer(uint8_t out) { return W->chip.transfer(out); }

esp_err_t twai_driver_install(const twai_general_config_t* g, const twai_timing_config_t* t, const twai_filter_config_t*)
{
    if (W->can != W->NotInstalled) return ESP_ERR_INVALID_STATE;
    if (W->installRefused || t->bitrate != 250000) return ESP_FAIL;
    W->can = W->Stopped;
    W->queueLen = (int)g->tx_queue_len;
    W->alerts = 0;
    return ESP_OK;
}
esp_err_t twai_driver_uninstall()
{
    if (W->can != W->Stopped && W->can != W->BusOff) return ESP_ERR_INVALID_STATE;
    W->can = W->NotInstalled;
    W->tx.clear();
    return ESP_OK;
}
esp_err_t twai_start() { if (W->can != W->Stopped) return ESP_ERR_INVALID_STATE; W->can = W->Running; W->tx.clear(); return ESP_OK; }
esp_err_t twai_stop() { if (W->can != W->Running) return ESP_ERR_INVALID_STATE; W->can = W->Stopped; W->tx.clear(); return ESP_OK; }
esp_err_t twai_transmit(const twai_message_t* m, uint32_t)
{
    if (W->can != W->Running) return ESP_ERR_INVALID_STATE;
    if ((int)W->tx.size() > W->queueLen) return ESP_ERR_TIMEOUT;        // (one in the controller, the others in the queue)
    bench::Frame f = { m->identifier, {}, 0 };
    memcpy(f.d, m->data, 8);
    W->tx.push_back(f);
    return ESP_OK;
}
esp_err_t twai_receive(twai_message_t*, uint32_t) { return ESP_ERR_TIMEOUT; }
esp_err_t twai_read_alerts(uint32_t* a, uint32_t)
{
    if (W->can == W->NotInstalled) return ESP_ERR_INVALID_STATE;
    if (!W->alerts) return ESP_ERR_TIMEOUT;
    *a = W->alerts;
    W->alerts = 0;
    return ESP_OK;
}
esp_err_t twai_initiate_recovery() { if (W->can != W->BusOff) return ESP_ERR_INVALID_STATE; W->can = W->Recovering; W->recoverSince = W->now; W->tx.clear(); return ESP_OK; }
esp_err_t twai_get_status_info(twai_status_info_t* s) { if (W->can == W->NotInstalled) return ESP_ERR_INVALID_STATE; s->msgs_to_tx = (uint32_t)W->tx.size(); return ESP_OK; }
