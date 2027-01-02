/* fake_core.h - a pretend ESP32 + Arduino core, so the real Sprayer_ESP32 / Seeder_ESP32 code runs on a PC.
   Part of the module test harness (folder Tests/ESP32_Modules of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Only what the two programs use is here. Everything a call changes lives in a fake::Device (pins, flash,
// network, web requests, serial text); the harness owns the devices and looks at them. fake::cur is the
// device whose code runs now: the harness sets it before it calls setup(), loop() or an interrupt.
// The bodies are in fake_core.cpp, which is linked into the harness program; the firmware itself is
// built as a shared library and loaded again at each restart, so its variables start fresh as on a board.
#pragma once

#include <cstdint>
#include <cctype>
#include <cstddef>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <cmath>
#include <string>
#include <vector>
#include <memory>
#include <set>
#include <map>
#include <deque>
#include <functional>
#include <algorithm>
#include <type_traits>

// ---------------------------------------------------------------- Arduino basics
typedef uint8_t byte;
typedef bool boolean;
#define HIGH 1
#define LOW 0
#define INPUT 0x01
#define OUTPUT 0x03
#define INPUT_PULLUP 0x05
#define RISING 0x01
#define FALLING 0x02
#define CHANGE 0x03
#define PROGMEM
#define IRAM_ATTR
// RTC memory that a reset leaves as it was (esp_attr.h): an ordinary variable here; the harness (Module in bench.cpp) keeps
// the bytes of a program variable named lastRun through a reset by itself or ESP.restart(), and fills them with
// rubbish at a power on, as the chip's RTC memory has
#define RTC_NOINIT_ATTR
#define F(s) (s)
#define lowByte(w) ((uint8_t)((w) & 0xff))
#define highByte(w) ((uint8_t)((w) >> 8))
#define bitRead(value, bit) (((value) >> (bit)) & 0x01)
#define digitalPinToInterrupt(p) (p)
#define ESP_ARDUINO_VERSION_MAJOR 3

using std::isfinite;
using std::isnan;
using std::isinf;

template <class A, class B> inline auto min(A a, B b) -> typename std::common_type<A, B>::type { return a < b ? a : b; }
template <class A, class B> inline auto max(A a, B b) -> typename std::common_type<A, B>::type { return a > b ? a : b; }

uint32_t millis();
uint32_t micros();
void     delay(uint32_t ms);
void     pinMode(uint8_t pin, uint8_t mode);
void     digitalWrite(uint8_t pin, uint8_t level);
int      digitalRead(uint8_t pin);
uint32_t analogReadMilliVolts(uint8_t pin);
uint16_t analogRead(uint8_t pin);
enum adc_attenuation_t { ADC_0db, ADC_2_5db, ADC_6db, ADC_11db };
void     analogSetPinAttenuation(uint8_t pin, adc_attenuation_t a);
void     attachInterrupt(uint8_t pin, void (*isr)(), int mode);
inline void noInterrupts() {}
inline void interrupts() {}

// ---------------------------------------------------------------- String (the Arduino one, on std::string)
class String
{
public:
    String() {}
    String(const char* s) : s_(s ? s : "") {}
    String(const std::string& s) : s_(s) {}
    String(char c) : s_(1, c) {}
    String(int v) : s_(std::to_string(v)) {}
    String(unsigned int v) : s_(std::to_string(v)) {}
    String(long v) : s_(std::to_string(v)) {}
    String(unsigned long v) : s_(std::to_string(v)) {}
    String(long long v) : s_(std::to_string(v)) {}
    String(unsigned long long v) : s_(std::to_string(v)) {}
    String(unsigned char v) : s_(std::to_string((unsigned)v)) {}
    String(float v, unsigned int decimals = 2) { fromFloat(v, decimals); }
    String(double v, unsigned int decimals = 2) { fromFloat(v, decimals); }

    size_t      length() const { return s_.size(); }
    const char* c_str() const { return s_.c_str(); }
    char        operator[](size_t i) const { return i < s_.size() ? s_[i] : 0; }
    char&       operator[](size_t i) { return s_[i]; }
    bool        reserve(size_t n) { s_.reserve(n); return true; }
    float       toFloat() const { return (float)atof(s_.c_str()); }
    long        toInt() const { return atol(s_.c_str()); }
    void        toLowerCase() { for (auto& c : s_) c = (char)tolower((unsigned char)c); }
    bool        operator==(const String& o) const { return s_ == o.s_; }
    bool        operator!=(const String& o) const { return s_ != o.s_; }
    bool        operator==(const char* o) const { return s_ == (o ? o : ""); }
    bool        operator!=(const char* o) const { return !(*this == o); }
    String&     operator+=(const String& o) { s_ += o.s_; return *this; }
    String&     operator+=(const char* o) { s_ += o ? o : ""; return *this; }
    String&     operator+=(char c) { s_ += c; return *this; }
    const std::string& str() const { return s_; }

    friend String operator+(const String& a, const String& b) { return String(a.s_ + b.s_); }
    friend String operator+(const String& a, const char* b) { return String(a.s_ + (b ? b : "")); }
    friend String operator+(const char* a, const String& b) { return String(std::string(a ? a : "") + b.s_); }
    friend String operator+(const String& a, char c) { return String(a.s_ + c); }

private:
    void fromFloat(double v, unsigned int d)
    {
        char b[64];
        snprintf(b, sizeof(b), "%.*f", (int)d, v);
        s_ = b;
    }
    std::string s_;
};

// ---------------------------------------------------------------- IPAddress
class IPAddress
{
public:
    IPAddress() : a_{ 0, 0, 0, 0 } {}
    IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) : a_{ a, b, c, d } {}
    uint8_t  operator[](int i) const { return a_[i & 3]; }
    uint8_t& operator[](int i) { return a_[i & 3]; }
    bool     operator==(const IPAddress& o) const { return memcmp(a_, o.a_, 4) == 0; }
    bool     operator!=(const IPAddress& o) const { return !(*this == o); }
    String   toString() const
    {
        char b[20];
        snprintf(b, sizeof(b), "%u.%u.%u.%u", a_[0], a_[1], a_[2], a_[3]);
        return String(b);
    }
private:
    uint8_t a_[4];
};

// ---------------------------------------------------------------- Serial
class HardwareSerial
{
public:
    void   begin(unsigned long baud);
    int    available();
    int    read();
    size_t printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    size_t print(const char* s);
    size_t print(const String& s) { return print(s.c_str()); }
    size_t println(const char* s = "");
    size_t println(const String& s) { return println(s.c_str()); }
};
extern HardwareSerial Serial;

// ---------------------------------------------------------------- ESP
class EspClass
{
public:
    uint64_t getEfuseMac();
    uint32_t getFreeHeap() { return 180000; }
    uint32_t getMinFreeHeap() { return 150000; }
    [[noreturn]] void restart();
};
extern EspClass ESP;

// Why the chip started (esp_system.h): the values of ESP-IDF, as many as the programs read
typedef enum { ESP_RST_UNKNOWN, ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT,
               ESP_RST_WDT, ESP_RST_DEEPSLEEP, ESP_RST_BROWNOUT, ESP_RST_SDIO } esp_reset_reason_t;
esp_reset_reason_t esp_reset_reason();

// The chip's own reset code (esp_rom_sys.h, soc/reset_reasons.h of the ESP32): Device::romCode. A watchdog or a crash
// restarts the chip by software (12, with ESP-IDF's note of why); the RTC watchdog says at which moment it fired.
typedef enum { RESET_REASON_CHIP_POWER_ON = 0x01, RESET_REASON_CORE_SW = 0x03, RESET_REASON_CORE_MWDT0 = 0x07,
               RESET_REASON_CORE_MWDT1 = 0x08, RESET_REASON_CORE_RTC_WDT = 0x09, RESET_REASON_CPU0_SW = 0x0C,
               RESET_REASON_SYS_BROWN_OUT = 0x0F, RESET_REASON_SYS_RTC_WDT = 0x10 } soc_reset_reason_t;
soc_reset_reason_t esp_rom_get_reset_reason(int cpu_no);

// FreeRTOS, as much as the sprayer's task watchdog hook reads: the task each core is running (Device::coreTask)
typedef void* TaskHandle_t;
TaskHandle_t xTaskGetCurrentTaskHandleForCore(int core);
char* pcTaskGetName(TaskHandle_t task);
// The loop's 1 ms rest (one tick): a step of the world is one pass of loop() and that ms already
inline void vTaskDelay(uint32_t) {}

// Error codes (esp_err.h), as many as the programs read
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_SIZE 0x104
#define ESP_ERR_NOT_FOUND 0x105
#define ESP_ERR_INVALID_CRC 0x109

// The idle hook (esp_freertos_hooks.h): the sprayer marks core 0's idle moments; the harness calls it at each step
// while core 0 is not held (Module::core0Stuck)
typedef bool (*esp_freertos_idle_cb_t)(void);
typedef unsigned int UBaseType_t;
esp_err_t esp_register_freertos_idle_hook_for_cpu(esp_freertos_idle_cb_t cb, UBaseType_t cpu);

// The chip's timers (esp_timer.h): the sprayer reads the pressure for its highest value from one, and ends each pulse
// of its regulating valve with another. The harness runs a
// timer that is due at each step, also while the loop is held (Module::loopStuck): the chip's timer task is not the loop.
typedef void (*esp_timer_cb_t)(void* arg);
typedef struct { esp_timer_cb_t callback; void* arg; int dispatch_method; const char* name; bool skip_unhandled_events; } esp_timer_create_args_t;
typedef struct fake_esp_timer* esp_timer_handle_t;
#define ESP_TIMER_TASK 0
#define ESP_ERR_INVALID_STATE 0x103
esp_err_t esp_timer_create(const esp_timer_create_args_t* args, esp_timer_handle_t* out);
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeoutUs);
bool esp_timer_is_active(esp_timer_handle_t timer);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t periodUs);
esp_err_t esp_timer_stop(esp_timer_handle_t timer);
// A lock between two tasks, and a moment with the interrupts held: one thread here, so there is nothing to wait for
// (Device::lockBusy pretends the other task holds the lock for a moment)
typedef void* SemaphoreHandle_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) ((uint32_t)(ms))
#define portMAX_DELAY 0xFFFFFFFFu
SemaphoreHandle_t xSemaphoreCreateMutex();
int xSemaphoreTake(SemaphoreHandle_t, uint32_t wait);    // free, unless Device::lockBusy and the take does not wait
inline int xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))

// The crash record (esp_core_dump.h, ESP-IDF core dump to flash, ELF) and the program's fingerprint (esp_app_desc.h):
// what Device::crash holds, the record the chip keeps in flash through a restart and a program update
#define APP_ELF_SHA256_SZ 10
typedef struct { uint32_t bt[16]; uint32_t depth; bool corrupted; } esp_core_dump_bt_info_t;
typedef struct { uint32_t exc_cause; uint32_t exc_vaddr; uint32_t exc_a[16]; uint32_t epcx[7]; uint8_t epcx_reg_bits; }
    esp_core_dump_summary_extra_info_t;
typedef struct
{
    uint32_t exc_tcb;
    char exc_task[16];
    uint32_t exc_pc;
    esp_core_dump_bt_info_t exc_bt_info;
    uint32_t core_dump_version;
    uint8_t app_elf_sha256[APP_ELF_SHA256_SZ];
    esp_core_dump_summary_extra_info_t ex_info;
} esp_core_dump_summary_t;
esp_err_t esp_core_dump_image_check(void);
esp_err_t esp_core_dump_image_get(size_t* out_addr, size_t* out_size);
esp_err_t esp_core_dump_get_summary(esp_core_dump_summary_t* summary);
esp_err_t esp_core_dump_get_panic_reason(char* reason_buffer, size_t buffer_size);
int esp_app_get_elf_sha256(char* dst, size_t size);
// The flash areas (esp_partition.h): only the crash record's, read for the bytes of a damaged record (Device::crash.bytes)
typedef enum { ESP_PARTITION_TYPE_APP = 0x00, ESP_PARTITION_TYPE_DATA = 0x01 } esp_partition_type_t;
typedef enum { ESP_PARTITION_SUBTYPE_DATA_COREDUMP = 0x03 } esp_partition_subtype_t;
typedef struct { esp_partition_type_t type; esp_partition_subtype_t subtype; uint32_t address; uint32_t size; } esp_partition_t;
const esp_partition_t* esp_partition_find_first(esp_partition_type_t type, esp_partition_subtype_t subtype, const char* label);
esp_err_t esp_partition_read(const esp_partition_t* partition, size_t src_offset, void* dst, size_t size);

namespace fake { struct Device; }

// ---------------------------------------------------------------- Wi-Fi
#define WIFI_OFF 0
#define WIFI_STA 1
#define WIFI_AP 2
#define WIFI_AP_STA 3
typedef int wifi_mode_t;
enum wl_status_t { WL_IDLE_STATUS = 0, WL_NO_SSID_AVAIL = 1, WL_SCAN_COMPLETED = 2, WL_CONNECTED = 3,
                   WL_CONNECT_FAILED = 4, WL_CONNECTION_LOST = 5, WL_DISCONNECTED = 6 };
enum wifi_auth_mode_t { WIFI_AUTH_OPEN = 0, WIFI_AUTH_WPA2_PSK = 3 };
// Wi-Fi events, as the core gives them to WiFi.onEvent() (only those the programs use); the reasons are ESP-IDF's
enum arduino_event_id_t { ARDUINO_EVENT_WIFI_STA_CONNECTED = 4, ARDUINO_EVENT_WIFI_STA_DISCONNECTED = 5,
                          ARDUINO_EVENT_WIFI_STA_GOT_IP = 7, ARDUINO_EVENT_MAX = 99 };
typedef arduino_event_id_t WiFiEvent_t;
struct wifi_event_sta_disconnected_t { uint8_t ssid[32]; uint8_t ssid_len; uint8_t bssid[6]; uint8_t reason; int8_t rssi; };
union arduino_event_info_t { wifi_event_sta_disconnected_t wifi_sta_disconnected; };
typedef arduino_event_info_t WiFiEventInfo_t;
typedef std::function<void(arduino_event_id_t, arduino_event_info_t)> WiFiEventFuncCb;
enum wifi_err_reason_t { WIFI_REASON_UNSPECIFIED = 1, WIFI_REASON_AUTH_EXPIRE = 2, WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT = 15,
                         WIFI_REASON_BEACON_TIMEOUT = 200, WIFI_REASON_NO_AP_FOUND = 201, WIFI_REASON_AUTH_FAIL = 202,
                         WIFI_REASON_ASSOC_FAIL = 203, WIFI_REASON_HANDSHAKE_TIMEOUT = 204, WIFI_REASON_CONNECTION_FAIL = 205,
                         WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY = 210, WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD = 211,
                         WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD = 212 };
#define WIFI_SCAN_RUNNING (-1)
#define WIFI_SCAN_FAILED (-2)

class WiFiClass
{
public:
    void        persistent(bool) {}
    bool        setHostname(const char*) { return true; }
    bool        mode(int m);
    bool        softAPConfig(IPAddress ip, IPAddress gw, IPAddress mask);
    bool        softAP(const char* ssid, const char* pass);
    IPAddress   softAPIP();
    int         softAPgetStationNum();
    bool        config(IPAddress ip, IPAddress gw, IPAddress mask, IPAddress dns1 = IPAddress());
    bool        setAutoReconnect(bool) { return true; }
    int         onEvent(WiFiEventFuncCb cb, arduino_event_id_t event = ARDUINO_EVENT_MAX);
    wl_status_t begin(const char* ssid, const char* pass);
    bool        reconnect();
    wl_status_t status();
    IPAddress   localIP();
    int8_t      RSSI();
    int16_t     scanNetworks(bool async = false);
    int16_t     scanComplete();
    void        scanDelete();
    String      SSID(int i);
    int32_t     RSSI(int i);
    int32_t     channel(int i);
    wifi_auth_mode_t encryptionType(int i);
};
extern WiFiClass WiFi;

class WiFiUDP
{
public:
    WiFiUDP();
    uint8_t   begin(uint16_t port);
    int       parsePacket();
    int       read(uint8_t* buf, size_t len);
    int       read();
    int       available() { return haveIn_ ? (int)in_.size() : 0; }
    IPAddress remoteIP();
    int       beginPacket(IPAddress ip, uint16_t port);
    size_t    write(const uint8_t* buf, size_t len);
    int       endPacket();
private:
    std::vector<uint8_t> out_, in_;
    IPAddress outIp_, inIp_;
    uint16_t  outPort_ = 0;
    uint16_t  port_ = 0;                    // the port this socket listens on (each socket its own: begin())
    bool      haveIn_ = false;
};

class WiFiClient
{
public:
    IPAddress localIP();
};

// ---------------------------------------------------------------- network cable
enum eth_phy_type_t { ETH_PHY_LAN8720, ETH_PHY_TLK110, ETH_PHY_RTL8201, ETH_PHY_DP83848, ETH_PHY_KSZ8041, ETH_PHY_KSZ8081 };
enum eth_clock_mode_t { ETH_CLOCK_GPIO0_IN, ETH_CLOCK_GPIO0_OUT, ETH_CLOCK_GPIO16_OUT, ETH_CLOCK_GPIO17_OUT };
class ETHClass
{
public:
    bool     begin(eth_phy_type_t type, int32_t phy_addr, int mdc, int mdio, int power, eth_clock_mode_t clock_mode);
    bool     config(IPAddress ip, IPAddress gw, IPAddress mask, IPAddress dns1 = IPAddress());
    bool     linkUp();
    uint8_t  linkSpeed() { return 100; }
};
extern ETHClass ETH;

// ---------------------------------------------------------------- web server
enum HTTPMethod { HTTP_ANY, HTTP_GET, HTTP_HEAD, HTTP_POST, HTTP_PUT, HTTP_PATCH, HTTP_DELETE, HTTP_OPTIONS };
enum HTTPUploadStatus { UPLOAD_FILE_START, UPLOAD_FILE_WRITE, UPLOAD_FILE_END, UPLOAD_FILE_ABORTED };
#define HTTP_UPLOAD_BUFLEN 1436
struct HTTPUpload
{
    HTTPUploadStatus status;
    String filename, name, type;
    size_t totalSize = 0, currentSize = 0;
    uint8_t buf[HTTP_UPLOAD_BUFLEN];
};

class WebServer
{
public:
    typedef std::function<void()> Handler;
    explicit WebServer(int port = 80);
    ~WebServer();
    void        on(const char* uri, HTTPMethod method, Handler fn);
    void        on(const char* uri, HTTPMethod method, Handler fn, Handler ufn);
    void        onNotFound(Handler fn) { notFound_ = fn; }
    void        begin() {}
    void        enableDelay(bool) {}    // the core's 1 ms wait with no browser: a step of the world is that ms already
    void        handleClient();
    String      arg(const char* name);
    String      arg(const String& name) { return arg(name.c_str()); }
    bool        hasArg(const char* name);
    void        send(int code, const char* type, const String& body);
    void        send(int code, const char* type, const char* body) { send(code, type, String(body)); }
    void        send_P(int code, const char* type, const char* body) { send(code, type, String(body)); }
    void        sendHeader(const String& name, const String& value, bool first = false);
    HTTPUpload& upload() { return upload_; }
    WiFiClient  client() { return WiFiClient(); }
    String      hostHeader();

    struct Route { std::string uri; HTTPMethod method; Handler fn, ufn; };
    std::vector<Route> routes_;
    Handler    notFound_;
    HTTPUpload upload_;
};

// ---------------------------------------------------------------- DNS, mDNS
enum class DNSReplyCode { NoError = 0, FormError, ServerFailure, NonExistentDomain };
class DNSServer
{
public:
    void setErrorReplyCode(DNSReplyCode) {}
    bool start(uint16_t, const char*, IPAddress) { return true; }
    void processNextRequest() {}
};
class MDNSResponder
{
public:
    bool begin(const char* host);
    void setInstanceName(const String& name);
    bool addService(const char* service, const char* proto, uint16_t port);
    bool addServiceTxt(const char* service, const char* proto, const char* key, const char* value);
};
extern MDNSResponder MDNS;

// ---------------------------------------------------------------- flash (Preferences), program update
class Preferences
{
public:
    bool   begin(const char* ns, bool readOnly = false);
    void   end();
    uint8_t getUChar(const char* key, uint8_t def = 0);
    size_t  putUChar(const char* key, uint8_t v);
    uint32_t getUInt(const char* key, uint32_t def = 0);
    size_t  putUInt(const char* key, uint32_t v);
    bool    getBool(const char* key, bool def = false);
    size_t  putBool(const char* key, bool v);
    float   getFloat(const char* key, float def = NAN);
    size_t  putFloat(const char* key, float v);
    String  getString(const char* key, const String& def = String());
    size_t  putString(const char* key, const String& v);
    size_t  getBytesLength(const char* key);
    size_t  getBytes(const char* key, void* buf, size_t maxLen);
    size_t  putBytes(const char* key, const void* buf, size_t len);
private:
    std::string ns_;
    bool open_ = false, readOnly_ = false;
};

#define UPDATE_SIZE_UNKNOWN 0xFFFFFFFF
class UpdateClass
{
public:
    bool   begin(size_t size);
    size_t write(uint8_t* data, size_t len);
    bool   end(bool evenIfRemaining = false);
    void   abort();
    bool   hasError();
    bool   isRunning();
};
extern UpdateClass Update;

// ---------------------------------------------------------------- I2C (the KC868-A32's PCF8574 chips)
class TwoWire
{
public:
    bool    begin(int sda, int scl, uint32_t freq = 100000);
    void    beginTransmission(uint8_t addr);
    size_t  write(uint8_t b);
    uint8_t endTransmission(bool stop = true);
private:
    uint8_t addr_ = 0;
    std::vector<uint8_t> buf_;
};
extern TwoWire Wire;

// ---------------------------------------------------------------- ESP-IDF bits
typedef int gpio_num_t;
int gpio_set_level(gpio_num_t pin, uint32_t level);

// ---------------------------------------------------------------- the pretend board and its surroundings
namespace fake
{
struct Restart {};                          // ESP.restart(): caught by the harness, which loads the program again

struct Packet
{
    uint64_t ms = 0;                        // the harness clock when it was sent
    IPAddress src, dst;
    uint16_t srcPort = 0, dstPort = 0;
    std::vector<uint8_t> data;
};

struct PrefValue { char type = 0; std::vector<uint8_t> bytes; };

struct HttpRequest
{
    HTTPMethod method = HTTP_GET;
    std::string uri, host;
    std::map<std::string, std::string> args;
    bool fromAp = true;                     // asked on the module's own network (else the tractor network)
    std::vector<uint8_t> file;              // an upload (POST /api/update)
    std::string fileName;
    bool breaksOff = false;                 // the upload's connection is lost before its end
};
struct HttpResponse
{
    bool done = false;
    int code = 0;
    std::string type, body;
    std::map<std::string, std::string> headers;
};

// What the tractor network looks like (set by the harness, shared by every device)
struct Network
{
    bool        wifiOn = true;              // the tractor's Wi-Fi router is on
    uint8_t     refuses = 0;                // it lets nobody in: the reason the chip gives (202: refused, as a weak signal does too)
    std::string ssid = "Tractor", pass = "tractor123";
    uint8_t     subnet[3] = { 192, 168, 5 };
    bool        dhcp = true;
};
extern Network net;
extern uint64_t clockMs;                    // the harness clock

struct Device
{
    std::string label;
    uint64_t mac = 0x0000A1B2C3D4E5F6ull;
    uint64_t bootAt = 0;                    // clockMs at the last start
    esp_reset_reason_t resetReason = ESP_RST_POWERON;   // why it started: esp_reset_reason() (power on, ESP.restart(), a brownout...)
    uint8_t  romCode = RESET_REASON_CHIP_POWER_ON;      // and the chip's own code: esp_rom_get_reset_reason()
    uint32_t millisOffset = 0;              // millis() = clockMs - bootAt + millisOffset (to try the 49-day wrap)
    uint32_t usExtra = 0;                   // micros() = millis() x 1000 + this: where in the ms an interrupt comes

    // pins
    uint8_t  mode[40] = {};
    uint8_t  level[40] = {};
    uint8_t  inputLevel[40];                // what digitalRead gives on an input (HIGH = button not pressed)
    uint32_t analogMv[40] = {};
    void   (*isr[40])() = {};
    std::function<void(uint8_t pin, uint8_t level)> onWrite;   // the harness's board model (74HC595 chain)
    uint32_t pinWrites = 0;

    // I2C chips: address -> the byte last written; only those present answer
    std::map<uint8_t, uint8_t> i2c;
    std::map<uint8_t, bool>    i2cPresent;

    // flash
    std::map<std::string, std::map<std::string, PrefValue>> prefs;
    std::function<void()> atFlashWrite;     // called at each putX that writes (what the outputs do meanwhile)
    uint32_t flashWrites = 0;               // putX calls that changed something (flash wear)
    int      flashWritesLeft = -1;          // putX calls flash still takes; at 0 every one is refused (gives 0, keeps nothing). -1: no limit
    std::string flashRefusesKey;            // the one value flash does not take
    bool     flashNoRoom = false;           // nearly full: whole numbers are kept, texts and blobs (floats too) are refused
    std::vector<uint8_t> rtc;               // RTC memory the program keeps through a reset (RTC_NOINIT_ATTR lastRun); empty = rubbish
    char coreTask[2][16] = { "", "loopTask" };  // the task each core runs (the task watchdog's hook reads them); "" = none
    esp_freertos_idle_cb_t idleHook = nullptr;  // the program's idle hook on core 0 (cleared before the program goes)
    struct Timer { esp_timer_cb_t cb = nullptr; void* arg = nullptr; uint64_t dueMs = 0, periodMs = 0; bool on = false; };
    std::vector<std::unique_ptr<Timer>> timers; // the program's timers (esp_timer; cleared before the program goes)
    bool timersFail = false;                // esp_timer_create fails (no memory)
    std::string timerFailName;              // or only for the timer of this name ("pressure peak", "rate valve")
    uintptr_t locks = 0;                    // locks made; the relays' is the last one both programs make
    uint32_t heldAtLockMs = 0;              // as the loop takes the relays' lock, it is held up for this long first (the timers run on)
    bool timersAtLock = false;              // as the loop takes the relays' lock, every periodic timer runs first (the timers' task came in between)
    bool lockBusy = false;                  // a lock between tasks (xSemaphoreTake) is held by the other task for a moment: a take that does not wait fails, one that waits gets it
    void tickTimers();                      // run those that are due
    struct Crash                            // the crash record in flash (ESP-IDF core dump): kept through every start
    {
        int state = 0;                      // 0 none (a blank area), 1 kept, 2 damaged (its check fails)
        std::string task, reason, prog;     // the task that crashed, the panic's words, the program's fingerprint
        uint32_t pc = 0;
        std::vector<uint32_t> bt;           // the calls, bt[0] = pc
        size_t size = 4096;
        std::vector<uint8_t> bytes;         // what the area holds of it (a damaged record's); past them it reads 0xFF, blank flash
    } crash;
    std::string appSha = "5f28c0de1";       // this program's fingerprint (esp_app_get_elf_sha256), 9 hex digits

    // Wi-Fi and the cable
    int         wifiMode = WIFI_OFF;
    std::string apSsid, apPass;
    IPAddress   apIp { 192, 168, 4, 1 };    // the own network's address (softAPConfig; the ESP32's own is 192.168.4.1)
    bool        apOn = false;
    int         apClients = 1;              // the phone on the module's own network
    bool        staBegun = false;
    std::string staSsid, staPass;
    uint64_t    staBeginAt = 0;
    std::vector<std::pair<arduino_event_id_t, WiFiEventFuncCb>> wifiEvents;   // WiFi.onEvent() (cleared before the program goes)
    bool        staLinked = false;          // the last event said joined
    bool        staRetried = false;         // the core has had its one try again after any failure
    bool        staGaveUp = false;          // it tries no more until the program asks (begin, reconnect)
    uint64_t    staEventAt = 0;             // the last "disconnected" event (one every 3 s while it tries)
    bool        staStatic = false;
    IPAddress   staIp, staGw, staMask;
    int         scanState = -2;             // -2 none, -1 running
    uint64_t    scanAt = 0;
    bool        ethChip = false;            // the board has a network chip that starts
    eth_phy_type_t ethChipType = ETH_PHY_RTL8201;
    bool        cableIn = false;            // a network cable to the tractor's switch
    bool        ethBegun = false, ethOk = false;
    IPAddress   ethIp;
    bool        mdnsOn = false;
    std::string mdnsHost, mdnsInstance;

    // UDP
    std::set<uint16_t> udpPorts;            // the ports its sockets listen on (WiFiUDP::begin)
    std::set<uint16_t> udpBusy;             // ports that cannot be opened (WiFiUDP::begin gives 0) while they are in here
    bool        listens(uint16_t port) const { return udpPorts.count(port) != 0; }
    std::deque<Packet> rx;                  // to one of the module's ports, waiting for that socket's parsePacket()
    // Each socket keeps UDP_WAITING packets (the Arduino core's setting) and the chip drops what comes after: a program
    // that does not read finds the OLDEST ones when it is back, however long that was.
    static constexpr size_t UDP_WAITING = 6;
    void receive(const Packet& p)
    {
        size_t n = 0;
        for (const Packet& q : rx) n += q.dstPort == p.dstPort;
        if (n < UDP_WAITING) rx.push_back(p);
    }
    std::vector<Packet> tx;                 // sent by the module (the harness takes them away)

    // web
    WebServer*  web = nullptr;
    HttpRequest req;
    bool        reqPending = false;
    HttpResponse resp;

    // program update
    bool        updBegun = false, updError = false;
    size_t      updBytes = 0;
    std::vector<uint8_t> updImage;
    bool        updDone = false;            // a whole image was accepted

    // serial
    std::string serialOut, serialIn;

    // set by ESP.restart()
    uint32_t restarts = 0;
    bool     restartStuck = false;          // ESP.restart() does not get going within 1 s: the RTC watchdog resets it (code 9)
    uint32_t rtcOlderLayout = 0;            // the next start finds RTC memory written by an older program (a program update):
                                            // its first 4 bytes (lastRun.magic) this layout's number; 0 = as the program left it

    Device() { for (auto& l : inputLevel) l = HIGH; }

    // helpers for the harness
    bool      staUp() const;                // joined the tractor's Wi-Fi
    void      tickWifi();                   // the Wi-Fi events the core would give the program (before each loop())
    bool      onTractorNet() const;         // Wi-Fi joined or cable up
    IPAddress tractorIp() const;            // its IP on the tractor network (0.0.0.0 when not there)
    bool      sameNumbers() const;          // the own network and the tractor's Wi-Fi have the same first three numbers:
                                            // the chip then sends what is for the tractor network out on its own one
};
extern Device* cur;
}
