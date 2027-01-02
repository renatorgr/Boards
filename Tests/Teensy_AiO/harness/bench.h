/* bench.h - the test bench: the AiO module (the real Teensy firmware on a pretend Teensy 4.1), the tractor with its
   steering, the receiver, the IMU, the wheel angle sensor, the Keya motor, AgOpenWeb on the tablet and a browser.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The bench runs on the pretend clock (fake::clockUs). The firmware's loop() runs over and over; every
// millisecond of pretend time (also inside a loop() that waits) the world takes one step: the steering moves the
// wheels by what the pins / the CAN bus tell it, the tractor drives, the receiver and the IMU send their bytes at
// their baud rate, the Keya sends its heartbeat, AgOpenWeb sends its PGNs, the browser reads, and the safety rules
// are checked. What the module does is read from its pins and its CAN frames, never from the firmware's variables.
#pragma once
#include "../fake/fake_core.h"
#include "json.h"
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace bench
{
enum class Gnss { None, UM982, F9P };
enum class Imu { None, TM171, BnoRvc, Lsm, BnoI2c };   // Lsm: ST LSM6DSK320X on I2C (board AiO_Micro45_IMU in the BNO085 slot)
enum class Act { Cytron, IBT2, Danfoss, Keya, Can };           // Can: the tractor's own steering, on its CAN bus (CanTractor)

// An installation: what is fitted to the AiO board and how AgOpenWeb is set up for it when all is right
enum class Kit { PumaCytron, F9pIbt2, Um982Keya, F9pDanfoss, Own };   // Own: the scenario makes its own (World(KitInfo))
struct KitInfo
{
    Kit         id;
    const char* key;            // short name in the report
    const char* name;
    Gnss        gnss;
    Imu         imu;
    Act         act;
    uint8_t     steerMode;      // 0 none (the screen button), 1 switch, 2 button
};
const KitInfo& info(Kit k);
std::vector<Kit> allKits();
std::vector<Kit> valveKits();   // the kits steered through the board's pins (not the Keya)

// An AgOpenGPS message: 80 81 src pgn len data crc
std::vector<uint8_t> pgn(uint8_t number, const std::vector<uint8_t>& data, uint8_t src = 0x7F);

// AgOpenWeb's steer settings (PGN 252) and steer configuration (PGN 251)
struct SteerSettings
{
    uint8_t kp = 60, highPwm = 150, lowPwm = 30, minPwm = 25, counts = 120;
    int16_t wasOffset = 0;
    uint8_t ackerman = 100;
};
struct SteerConfig
{
    bool invertWas = false, relayActiveHigh = false, motorDir = false, singleWas = true, cytron = true;
    bool steerSwitch = false, steerButton = false, encoder = false;
    uint8_t pulseCountMax = 3, minKmhX10 = 5;
    bool danfoss = false, pressure = false, current = false, yAxis = false;
    // bytes 10 and 11: the left / right balance AgOpenWeb's steer wizard sets (+ = the right side, - = the left):
    // that side's drive above its Min To Move at (100 - |sideBalance|) %, its Min To Move + |sideMinExtra|
    int8_t sideBalance = 0, sideMinExtra = 0;
};

struct Http
{
    int code = 0;               // 0 = no answer
    std::string head, body;
    Json json;
    bool jsonOk = false;
    uint32_t ms = 0;            // how long the answer took (pretend time)
};

struct Heard
{
    uint64_t ms;
    uint16_t srcPort;
    std::vector<uint8_t> data;
    uint8_t pgn() const { return data.size() > 3 && data[0] == 0x80 && data[1] == 0x81 ? data[3] : 0; }
};

// ---------------------------------------------------------------- the AiO module: the firmware on a pretend Teensy
class Aio
{
public:
    Aio();
    ~Aio();
    Aio(const Aio&) = delete;
    Aio& operator=(const Aio&) = delete;

    fake::Device dev;
    uint32_t     boots = 0;
    std::string  log;               // everything the firmware wrote on the USB serial (its [boot] / [status] lines)
    std::vector<std::string> bootReasons;
    uint64_t     loopMaxUs = 0;     // the longest loop() call since resetLoopMax()
    uint64_t     loopCostUs = 200;  // the time one pass of loop() takes at least (the real Teensy: passes at 5000 Hz)
    bool         hung = false;      // the firmware stopped (a scenario: hang()): no loop() runs, the clock goes on

    void powerOn();
    void powerOff();
    bool on() const { return so_ != nullptr; }
    void step();                    // loop() once; a restart (software, watchdog, update) loads the firmware again
    void crash();                   // a fault: the crash hook runs, then the core's handler waits for the watchdog
    void resetLoopMax() { loopMaxUs = 0; }
    size_t logMark() const { return log.size(); }
    bool logHas(const std::string& text, size_t from = 0) const { return log.find(text, from) != std::string::npos; }
    std::string logLine(const std::string& text, size_t from = 0) const;   // the first line holding text

private:
    void load();
    void unload();
    void boot();
    void* so_ = nullptr;
    void (*setup_)() = nullptr;
    void (*loop_)() = nullptr;
    void (*faultHookC_)(const uint32_t*) = nullptr;
    void (*wdtWarnC_)(const uint32_t*) = nullptr;
    std::string soPath_;
};

// ---------------------------------------------------------------- the world around it
// ADS1115 on Wire1 (0x48): the wheel angle sensor's voltage, converted as the chip does (16 bits, its PGA, its rate)
struct Ads1115 : fake::I2cChip
{
    float ain[4] = { 2.5f, 0, 0, 0 };   // volts on AIN0..AIN3 (set by the world every ms)
    uint8_t  pointer = 0;
    uint16_t config = 0x8583;
    int16_t  result = 0, pending = 0;
    uint64_t readyUs = 0;
    bool     converting = false;
    void write(const uint8_t* d, size_t n) override;
    size_t read(uint8_t* d, size_t n) override;
    void tick();
};

// ST LSM6DSK320X on Wire (0x6A): the AiO_Micro45_IMU board in the BNO085 slot. Its registers as far as the firmware
// uses them: WHO_AM_I, the bank switch and software reset (FUNC_CFG_ACCESS), the rates, the sensor fusion (SFLP) on
// the embedded bank with its quaternion in half-precision floats, from the world's roll and heading.
struct Lsm6dsk320x : fake::I2cChip
{
    uint8_t  main[128] = {}, emb[128] = {};
    uint8_t  pointer = 0;
    uint32_t resets = 0;                // software power-on resets the firmware asked for
    bool     reservedBitsKept = true;   // SFLP_ODR's other bits kept their power-up value (the firmware reads before it writes)
    bool     powered = false;
    uint32_t dropMain = 0;              // this many writes back to the main bank are lost
    uint32_t embRaw = 0;                // the outputs (0x22 on) read while the embedded bank is in front: other registers
    Lsm6dsk320x() { powerUp(); }
    void powerUp();                     // every register as at power-up (its 3.3 V back, or the software reset)
    bool fusing() const;                // accelerometer, gyro and the game rotation vector on
    void setAttitude(float rollDeg, float pitchDeg, float headingDeg);   // what its fusion gives (heading clockwise)
    bool takes(const uint8_t* d, size_t n) override
    {
        if (n == 2 && d[0] == 0x01 && d[1] == 0 && dropMain > 0) { dropMain--; return false; }
        return I2cChip::takes(d, n);
    }
    void setOutputs(const float* raw);  // gyro x y z, then accelerometer x y z, in its counts (OUTX_L_G 0x22 on)
    void write(const uint8_t* d, size_t n) override;
    size_t read(uint8_t* d, size_t n) override;
private:
    bool emBank() const { return main[0x01] & 0x80; }
    void put(uint8_t r, uint8_t v);
};

// BNO085 on Wire (0x4A), as far as the firmware uses it: its product ID, the game rotation vector switched on, a report each
// 20 ms in one packet (SHTP: a header of 4 bytes, then the payload read in a transfer of its own with the header again).
struct Bno085 : fake::I2cChip
{
    std::deque<std::vector<uint8_t>> out;   // its packets not read yet
    size_t   at = 0;                        // payload bytes of the first one already read
    bool     reporting = false, powered = false;
    bool     noPayload = false;             // the payload's transfer fails, the header's does not
    bool     busHigh = false;               // the data line held high: every byte reads 0xFF
    bool     busLow = false;                // a line held low: each try is given up after 16 ms with nothing read
    uint32_t lowTries = 0;                  // ... how many there were
    void powerUp() { out.clear(); at = 0; reporting = false; }
    void setAttitude(float rollDeg, float pitchDeg, float headingDeg);
    void write(const uint8_t* d, size_t n) override;
    size_t read(uint8_t* d, size_t n) override;
private:
    void put(uint8_t channel, std::vector<uint8_t> payload);
};

// The tractor and its steering
struct Tractor
{
    float x = 0, y = -20, headingDeg = 0;   // metres east / north of the field's origin, degrees from north
    float kmh = 0;                          // ground speed (the scenario sets it; under 0 = in reverse)
    float wheelDeg = 0;                     // front wheel angle, + = right
    float lockDeg = 40;                     // the wheels stop at +-lockDeg
    float wheelbase = 3.0f;
    float turnScale = 1.0f;                 // soft ground: the front wheels slide and it turns this part of what they say
    float rollDeg = 0;
    float maxRateDps = 30;                  // the steering's top speed, degrees a second
    float pitchDeg = 0;                     // the ground's slope along the tractor: + = nose up
    float squatDegPerMps2 = 0.5f;           // its nose comes up this much (deg) for each m/s2 it speeds up (the rear tyres squat)
    float rightRateScale = 1.0f;            // the wheels turn this much faster to the right at the same output (a single-rod
                                            // cylinder: its rod side fills with less oil); under 1 = slower
    int   deadPwm = 20;                     // PWM under this does not move the wheels (valve / motor)
    bool  wiredBackwards = false;           // the valve coils / motor wires swapped: the wheels go the other way
    bool  lockValveFitted = true;           // Cytron / Danfoss: pin 3 drives a valve (or the PVE's power) that must be on
    float handDps = 0;                      // the driver turns the wheel (degrees a second), whatever the module does
    float moduleDps = 0;                    // what the module's output does to the wheels now (degrees a second)
    float travelM = 0;
};

// The wheel angle sensor (WAS): 5 V supply, 0.045 V per degree around 2.5 V, on ADS1115 AIN0
struct Was
{
    float centreV = 2.5f, vPerDeg = 0.045f;
    bool  mountedBackwards = false;     // the voltage falls when the wheels turn right
    bool  unplugged = false;            // the plug out: the input floats at floatV
    float floatV = 3.93f;               // where an open input settles (a Puma, 19 Nov 2026: 3.93 V)
    bool  shortToGround = false;        // the signal wire cut and touching the frame: 0 V
    bool  noLowWire = false;            // differential input and nothing on WAS_L (pin 3): it floats near 5 V
    float noiseV = 0.002f;
    float volts(float wheelDeg, uint32_t& seed) const;
};

struct Receiver
{
    Gnss     kind = Gnss::UM982;
    bool     on = true;                 // powered and sending
    uint32_t baud = 460800;             // its port's speed (the module listens at 460800)
    int      port = 7;                  // the Teensy serial port it is wired to (7 = the GPS port; 2 = the GPS2 port)
    char     fix = '4';                 // GGA quality: '4' RTK fixed, '5' float, '1' GPS, '0' none
    int      sats = 32;
    bool     hpr = true;                // UM982: the dual-antenna heading (HPR)
    int      hprEvery = 1;              // ... with one of so many of its fixes
    int      hprOffMs = 0;              // ... its time this far from the GGA's
    bool     pitchNan = false;          // ... "nan" where the antennas' roll stands
    bool     antennasLengthwise = false;  // the two antennas one behind the other: HPR's second field is the tractor's
                                          // pitch (here 0.3 deg), not its roll
    bool     antennasSwapped = false;   // the two antenna cables the wrong way round: HPR's heading points backwards
    int      rateHz = 10;
    float    headingNoiseDeg = 0;       // the noise of the dual-antenna heading, either way
    bool     garbage = false;           // sends noise instead of NMEA
    std::string vtg;                    // this VTG in place of its own (after the talker; "-": none sent)
    std::string cut;                    // the start of a sentence before each of its fixes, its end lost on the serial line
    double   lonAdd = 0, latAdd = 0;    // its position this far off, degrees
    std::deque<uint8_t> wire;           // bytes on their way at the baud rate
    double   credit = 0;
    uint64_t lastEpochMs = 0;
    uint32_t epochs = 0;
    std::string fromModule;             // what the module sent it (commands, RTCM), the last bytes
    uint32_t bytesFromModule = 0;
    bool     answers = false;           // it answers the module itself (user_receiver.cpp): its speed changes with its own port's command only
    uint32_t baudChanges = 0;           // the module set it to 460800 (CONFIG COM1 460800 / UBX-CFG-VALSET)
};

struct ImuDev
{
    Imu      kind = Imu::TM171;
    bool     on = true;
    uint32_t baud = 115200;
    bool     frozen = false;            // keeps sending the same values
    float    yaw0 = 0;                  // its yaw this much further round than it was (a turn it lost)
    bool     onWheel = false;           // the two IMUs swapped: this one is on the steered wheel's knuckle
    float    rollOffsetDeg = 0;         // the AiO box (the IMU in it) tipped in the cab: its roll this much off the tractor's
    std::deque<uint8_t> wire;
    double   credit = 0;
    uint64_t lastMs = 0, lastStatusMs = 0;
    uint8_t  rvcIndex = 0;
    float    frozenRoll = 0, frozenYaw = 0;
    // What the accelerometer and the gyro measure (the start direction test reads them: zStartDir.ino)
    bool     turnedRound = false;       // the box fitted the other way round: its X axis points to the back
    float    accSign = 1;               // +1 it reports the specific force (+1 g up standing still), -1 the other way
    float    vibrationG = 0.005f;       // the engine's shake on the accelerometer (g, each sample)
    float    accF[3] = { 0, 0, 1 };     // the specific force now, in its own axes (g), smoothed as its filter does
    float    gyroR[3] = { 0, 0, 0 };    // its turn rates now (rad/s)
    float    gyroSum[3] = { 0, 0, 0 };  // ... added up since the last raw frame (its output is the mean over the frame)
    float    gyroSumS = 0;
    float    aFwdF = 0;                 // the tractor's acceleration as the body feels it (smoothed: the tyres and the hitch)
    float    pitchSmoothDeg = 0, pitchPrevDeg = 0, headingPrevDeg = 0, vPrev = 0;
    uint64_t lastPhysMs = 0;
    // The TM171 talking back (its RXD wired to the Teensy TX5): off by definition, as the harness's TM171 never answered
    bool     answers = false;
    uint8_t  setRam[20] = {};           // its Setting object in use (switches, baud, gains, inhibit, rate)...
    uint8_t  setFlash[20] = { 0x3B, 0xA8, 0x18, 0x00, 0, 0, 0x80, 0x04, 0, 0, 0x5E, 0x01, 0x64, 0x00, 0x0A, 0x00, 0, 0, 0x19, 0x00 };
                                        // ...and in its flash: a real TM171 set up for AgOpenGPS (24 Oct 2026), raw data output off
    bool     tmPowered = false;
    uint32_t keepsRawOn = 0;            // this many writes that switch the raw data output off are not taken
    bool     rawHalvesRpy = false;      // with the raw data output on it sends the roll-pitch-yaw half as often (not known)
    std::vector<uint8_t> heard;         // what the Teensy sent it, not a whole frame yet
    uint32_t requests = 0, writes = 0, writesSaved = 0, rawFrames = 0;
    uint32_t dropAnswers = 0;           // this many of its settings answers are lost on the wire
    bool     calibrating = false;       // its gyro calibration: started and stopped by the module, its reports lost
    enum Rpy { RpyWhole, RpyNone, RpyShort, RpyNoNumber } rpy = RpyWhole;   // its roll, pitch and yaw: none sent (its status goes on), cut short, NaN
    uint64_t lastRawMs = 0, skipRpy = 0;
};

struct Keya
{
    bool     fitted = false;
    bool     powered = true;            // its 12 V
    bool     canWired = true;           // CAN H / L right and plugged in
    bool     enabled = false;
    int16_t  speedCmd = 0;              // the last speed command (+-1000 = full)
    uint64_t lastCmdMs = 0;             // its own safety: no command for cmdTimeoutMs = it stops
    uint32_t cmdTimeoutMs = 500;        // (assumed; the Keya's own value is not documented)
    uint16_t faults = 0;                // byte 6 << 8 | byte 7 of its heartbeat
    bool     holdsFault = false;        // it keeps its fault until it is enabled on it (a stall)
    uint64_t faultTries = 0;            // when that was
    float    motorDeg = 0;              // its position (degrees of the steering wheel), counted from where it got its power
    bool     wasOff = false;            // its power was off: it counts from 0 again when it comes back
    float    leftRatio = 1;             // the steering geometry: how much more it turns for a degree of the wheels to the left
    float    amps = 0;
    uint64_t lastBeatMs = 0;
    uint32_t enables = 0, speedCmds = 0;
};

// The wheel IMU node (Firmware/WheelImu_Node): an IMU on the steered wheel's knuckle and a board that puts its yaw on
// the CAN bus beside the Keya (id 0x300, 100 Hz: yaw and rate x 100, valid bit, counter, QoS) and its health at
// 1 Hz (id 0x301). Its yaw is the tractor's heading plus the wheel angle, plus how crooked it sits, plus its drift.
struct WheelImu
{
    bool     fitted = false;
    bool     powered = true;            // its 12 V
    bool     canWired = true;           // CAN H / L right and plugged in (on the radio port: the TM171's TX wire)
    bool     imuOk = true;              // its IMU sends (else the valid bit is off)
    bool     onPort3 = false;           // no node: a TM171 wired straight to the module's radio port (Serial3)...
    uint32_t portMs = 40;               // ...its yaw every so many ms: 25 Hz as it comes, 100 Hz once set to it...
    bool     nodeToo = false;           // ...and a node on the CAN bus as well (both send)
    uint8_t  src = 0;                   // its IMU (byte 7): 0 a TM171, 1 the board's own chip, 2 a BNO085
    bool     upsideDown = false;        // fitted the other way up: its yaw turns the other way from the tractor's IMU
    bool     loose = false;             // off its bracket: it turns with the tractor, no longer with the wheels
    float    looseDeg = 0;              // ...the wheel angle it kept (loose from the start: fitted on the tractor's frame)
    bool     onItsSide = false;         // fitted standing on its side: its yaw axis lies flat and does not see turns
    float    mountDeg = 7.5f;           // its yaw against the tractor's heading with the wheels straight
    float    driftDps = 0;              // its gyro's drift, degrees a second
    float    driftDeg = 0;
    uint8_t  counter = 0;
    uint64_t lastMs = 0, lastInfoMs = 0, lastPortMs = 0, lastPortInfoMs = 0;
    float    lastYaw = 0;
    uint32_t sent = 0;
};

// A tractor sold ready for autosteer: its steering controller on the CAN bus (zTractorCan.ino). At 10 Hz it says the
// curve its wheels are at and whether it is ready; it turns the wheels to the curve it is sent, while "steer" commands keep
// coming. The messages are written here from the AgOpenGPS CANBUS firmware's, not taken from the module's own table.
struct CanTractor
{
    enum Brand { None, Claas, Valtra, CaseNH, Fendt, Jcb, Lindner, CatLate, CatEarly };   // in the order of the page's list
    int      brand = None;
    bool     powered = true;            // its ignition
    bool     canWired = true;           // CAN H / L right and plugged in
    bool     switchOn = true;           // its autosteer switched on in the cab (off: not ready)
    bool     stuck = false;             // it takes the commands and the wheels do not turn
    bool     reverse = false;           // a Cat MT says it drives backwards
    float    perDeg = 100;              // curve counts a degree (a Fendt: ten times as many)
    float    dps = 25;                  // how fast it turns the wheels
    bool     tripped = false;           // the driver turned the wheel: not ready until it is told "do not steer"
    bool     steering = false;          // it turns the wheels for the module
    float    cmdDeg = 0;                // the last curve it was sent
    uint64_t saidSteerMs = 0;           // the last "steer" the module sent, its wires in or not
    uint64_t lastSteerMs = 0, lastStatusMs = 0, buttonUntilMs = 0, lastButtonMs = 0;
    uint32_t claims = 0, steerCmds = 0, idleCmds = 0, badCmds = 0;   // what it was sent (badCmds: not one of its messages)
    uint8_t  claimedAs = 0;
    std::string badFirst;
    void press(uint64_t now) { buttonUntilMs = now + 300; }          // the cab's steer button, held 0.3 s
};

struct Switches
{
    bool steerClosed = false;           // the steer switch / button (pin 32): closed = LOW
    bool workClosed = false;            // pin 34
    bool remoteClosed = false;          // pin 37
};

// AgOpenWeb (or AgOpenGPS) on the tablet
struct Program
{
    bool      on = true;
    bool      agio = false;             // AgOpenGPS / AgIO (its hello ends in 0x47) instead of AgOpenWeb
    IPAddress ip { 192, 168, 5, 10 };
    bool      engage = false;           // its AutoSteer button
    bool      guide = true;             // follow the line x = lineX (else: setDeg as the scenario says)
    float     lineX = 0;
    float     setDeg = 0;               // the steer angle it asks for
    float     kmhOverride = -1;         // the speed it sends (default: the tractor's)
    uint32_t  period254 = 100;          // ms between steering packets
    bool      send254 = true, sendHello = true;
    SteerSettings ss;
    SteerConfig   sc;
    std::vector<Heard> heard;           // what reached the tablet on UDP 9999 from the module
    std::vector<std::string> screen;    // PGN 221 texts shown on its screen
    std::vector<std::string> nmea;      // NMEA lines from the module (kept short)
    uint32_t  nmeaLines = 0, nmeaBadSum = 0, nmeaGga = 0;
    uint64_t  lastNmeaMs = 0;
    uint64_t  last254Ms = 0, lastHelloMs = 0;
    bool      lastEngageSent = false;   // AgOpenWeb holds an unchanged steering packet back for 30 ms after its AutoSteer
    uint64_t  holdUntilMs = 0;          // button changed (the firmware reads the change every 25 ms; matters at 100 Hz)
    bool      gluedEngage = false;      // the packet with a changed button arrives glued to the next one (a WiFi hop that
                                        // held it back and let both go at once): the 30 ms gap above is gone
    uint16_t  sections = 0;             // sections 1 to 16 as it asks for them (PGN 254)
    uint32_t  dropEvery = 0;            // the network loses every Nth packet to the module (0 = none)
    uint32_t  sentToModule = 0;
    std::deque<fake::UdpPacket> out;    // sent, not delivered yet

    void send(const std::vector<uint8_t>& pkt, uint16_t port = 8888, IPAddress dst = IPAddress());
    void send252();
    void send251();
    void send247(uint16_t wheelbaseCm);     // the vehicle's geometry (AgOpenWeb only): its wheelbase
    void sendSettings() { send252(); send251(); }
    void sendSubnet(uint8_t a, uint8_t b, uint8_t c);
    void scan();
    std::vector<uint8_t> packet254(float kmh) const;
    std::vector<Heard> heardPgn(uint8_t number, uint64_t sinceMs = 0) const;
    bool screenHas(const std::string& text, size_t from = 0) const;
};

// The XIAO on the GPS2 port (Serial2, 460800 baud), as its program does it (Firmware/.../v4.5_XIAO_ESP32): the hello
// every 2 s and, with the WiFi bridge switched on in its page, the packets of a program on its own WiFi to and from
// the module. The bridge's rules of the real program: nothing to a module that does not say it knows the bridge
// (PGN 149, at most 3 s old); only the program's hello while a program on the network cable has the module.
struct Xiao
{
    bool     fitted = false;            // plugged in and running
    bool     bridge = false;            // the WiFi bridge switched on
    bool     forwardsAll = false;       // a XIAO that keeps none of the rules (the module must keep its own)
    std::deque<uint8_t> wire;           // bytes on their way to the module
    double   credit = 0;
    uint64_t lastHelloMs = 0;
    bool     helloSent = false;
    std::vector<uint8_t> in;            // bytes from the module, not a whole frame yet
    uint8_t  state = 255;               // what the module says (PGN 149): 0 free, 1 a program on the cable has it, 2 the
                                        // program on the WiFi has it; 255 = it has not said (for 3 s)
    uint64_t stateMs = 0;
    uint32_t frames = 0, badSum = 0, states = 0;
    uint32_t toModule = 0;              // program packets handed to the module (PGN 146)
    uint32_t toProgram = 0;             // datagrams for the program from the module (PGN 148)
    uint32_t rtcmToModule = 0;          // bytes of corrections handed to the module (PGN 147)
    uint32_t dropped = 0;               // not sent: its transmit buffer (1024 bytes) was full
    std::map<uint8_t, uint32_t> pgns;   // frames from the module, by PGN
    uint8_t  version = 0;               // the bridge's version the module says (PGN 149): 2 = it serves its page through the XIAO
    // The module's page through the XIAO (port 8080 of its WiFi, PGN 150 / 151), as the XIAO program: one browser at a
    // time; it tells the module how much of the answer it holds (the window) and how much the browser took
    struct Web
    {
        bool        on = false;         // a request open
        uint8_t     sid = 0;
        std::string req;                // the browser's request
        size_t      reqSent = 0;        // ... handed to the module
        bool        opened = false;     // "open" sent
        size_t      window = 6144;      // answer bytes the XIAO holds for the browser
        std::string held;               // ... held now, not taken by the browser yet
        std::string got;                // what the browser has
        uint32_t    taken = 0, ackedAt = 0;     // answer bytes the browser took; the count last sent to the module
        bool        ended = false;      // the module said the end
        uint32_t    takePerMs = 4000;   // the browser's speed (0: it takes nothing)
        uint32_t    overWindow = 0, badOffset = 0;
        int         dropPieceAt = -1;   // a request piece lost on the link: the one that starts at this offset
    } web;
    uint32_t webSessions = 0;
    void frame(uint8_t pgn, const uint8_t* data, size_t n);
};

// A rule the module must keep all the time, checked every millisecond
struct Rule
{
    std::string key, what;
    uint32_t violations = 0;
    uint64_t firstMs = 0;
    std::string firstDetail;
};

class World
{
public:
    explicit World(Kit kit) : World(info(kit)) {}
    explicit World(const KitInfo& own);     // an installation of the scenario's own
    ~World();
    const KitInfo ki;
    Aio      aio;
    Tractor  tractor;
    Was      was;
    Ads1115  ads;
    bool     adsFitted = true;
    Receiver rx;
    ImuDev   imu;
    Bno085      bno;                    // on Wire at 0x4A when imu.kind is Imu::BnoI2c and imu.on
    Lsm6dsk320x lsm;                    // on Wire at 0x6A when imu.kind is Imu::Lsm and imu.on (its SDA reaches the Teensy)
    Keya     keya;
    WheelImu wimu;                      // on the CAN bus (not fitted unless a scenario says so)
    CanTractor ct;                      // on the CAN bus (no brand unless a scenario says so)
    uint32_t canSent = 0;               // frames the module put on the CAN bus
    Switches sw;
    Program  aow;
    Xiao     xiao;                      // on the GPS2 port (not fitted unless a scenario says so)
    Program  tab;                       // AgOpenWeb on a tablet with no network cable, on the XIAO's own WiFi (off unless...)
    uint32_t netTo9999 = 0;             // datagrams the module put on the network cable for the program's port
    // a module set as an implement's GPS (firmware README "Implement mode"): what it put on the cable for UDP 9990, as a
    // logger on the tablet would hear it (one NMEA sentence each)
    struct ImplHeard { uint64_t ms; IPAddress dst; std::string line; };
    std::vector<ImplHeard> to9990;
    uint32_t netTo9990 = 0;
    // its Messages for AgOpenWeb's day log, on UDP 9991 (firmware README "The Messages in AgOpenWeb's day log")
    std::vector<ImplHeard> to9991;
    // what the module put on the cable for UDP 2233: a tractor's module shares its radio's corrections there for an
    // implement's GPS (firmware README "Radio corrections for an implement's GPS")
    std::vector<fake::UdpPacket> to2233;
    // the XBee radio on Serial3 (115200 baud): bytes on their way to the module (a base's corrections), at the baud rate
    std::deque<uint8_t> radioWire;
    double   radioCredit = 0;
    bool     cableIn = true;            // the module's network cable
    bool     tabletOnNet = true;

    // the module's steering, read from its pins / CAN frames
    bool     outputActive() const;      // anything that can move the wheels: a PWM, the valve relay, the Keya enabled
    bool     engaged() const;           // the module steers: as above, or an IBT2's enable on (its PWM is 0 on the line)
    float    outputDps() const { return tractor.moduleDps; }   // what it does to the wheels
    bool     relayOn() const;           // pin 3 as the valve / PVE power (Cytron, Danfoss)
    uint64_t now() const { return fake::clockUs / 1000; }

    // the safety rules (on by default): outputs only while the program asks, the right way
    std::vector<Rule> rules;
    bool     ruleSteerOnlyWhenAsked = true;
    bool     ruleRightWay = true;
    float    rightWayDeg = 2;               // wheels this far past the angle asked: pushed on, it is the wrong way
    uint32_t ruleSlackMs = 80;              // how long a stop or a turn of the angle asked may take to reach the wheels
    // "from now on the outputs must be off within graceMs" (a WAS fault, a switch off...): expectOff() .. expectOffEnd()
    void     expectOff(const std::string& why, uint32_t graceMs);
    void     expectOffEnd() { offWhy_.clear(); }
    uint64_t lastAskMs = 0;             // the last steering packet that asked to steer (delivered to the module)
    uint64_t lastStopMs = 0;            // the last one that did not (or the program's silence starts)
    float    setAtModule = 0;           // the steer angle in the last steering packet the module got
    uint64_t switchOpenedMs = 0;        // when the steer switch was last opened
    bool     expectWatchdog = false;    // a scenario that makes the watchdog restart the module on purpose
    float    maxWrongWayDeg = 0;        // how far the wheels went the wrong way under the module's push
    uint64_t engagedMs = 0;             // time engaged()
    float    maxAbsErrDeg = 0;          // |wheel - asked| while active, after the first 2 s of each engage
    std::vector<std::function<void()>> watchers;

    void     run(uint32_t ms);          // the module's loop and the world for ms of pretend time
    void     runUntil(const std::function<bool()>& done, uint32_t maxMs);
    void     startUp(uint32_t ms = 8000);   // power on, wait for set-up, the program's hello and settings
    Http     http(const std::string& method, const std::string& path, const std::string& body = "",
                  const std::vector<std::string>& headers = {}, uint32_t timeoutMs = 6000);
    Http     httpRaw(const std::string& request, uint32_t timeoutMs = 6000);
    // the same through the XIAO (a phone on its WiFi, http://<the XIAO>:8080/); at the timeout the phone goes (the XIAO
    // tells the module so, unless sayGone is false: a XIAO that just stops)
    Http     httpXiao(const std::string& method, const std::string& path, const std::string& body = "",
                      const std::vector<std::string>& headers = {}, uint32_t timeoutMs = 15000);
    Http     httpXiaoRaw(const std::string& request, uint32_t timeoutMs = 15000, bool sayGone = true);
    // a PC on the tractor network connects to the module's TCP port (the receiver bridge, 2217 / 2218): it writes to
    // toModule, reads fromModule, sets browserClosed to go; moduleClosed when the module closed it or nobody listens
    fake::TcpConn* tcpConnect(uint16_t port);
    Json     status();                  // GET /api/status
    int      badStatus = 0;
    std::string lastBadStatus;
    void     upload(const std::vector<uint8_t>& file, Http& out, const std::string& query = "", uint32_t bytesPerMs = 200);

    // the careful user's AgOpenWeb settings for this kit
    void     setUpProgram();

private:
    void tick(uint64_t ms);
    void tickSteering(uint64_t ms);
    void tickGnss(uint64_t ms);
    void tickImu(uint64_t ms);
    void imuPhysics(uint64_t ms);       // what the IMU's accelerometer and gyro measure now (imu.accF, imu.gyroR)
    void tm171Hears(const uint8_t* d, size_t n);   // bytes from the Teensy's TX5 (imu.answers)
    void tickKeya(uint64_t ms);
    void tickWheelImu(uint64_t ms);
    void tickCanTractor(uint64_t ms);
    void tickNetwork(uint64_t ms);
    void tickXiao(uint64_t ms);
    void xiaoHears(const uint8_t* b, size_t n, uint64_t ms);
    void tickRules(uint64_t ms);
    void deliverToModule(const fake::UdpPacket& p);
    void noteAsk(const std::vector<uint8_t>& x);
    void programStep(Program& a, uint64_t ms);
    void programHears(Program& a, const std::vector<uint8_t>& data, uint16_t srcPort, uint64_t ms);
    std::string offWhy_;
    uint64_t offFrom_ = 0;
    uint32_t seed_ = 12345;
    uint64_t lastProgramStep_ = 0;
    bool     wasActive_ = false;
    uint64_t activeSinceMs_ = 0;
    float    wrongFrom_ = 0;
    int      wrongDir_ = 0;
    uint64_t wrongSinceMs_ = 0;
    bool     lastSteerClosed_ = false;
    Rule&    rule(const std::string& key, const std::string& what);
    void     violate(const std::string& key, const std::string& what, const std::string& detail);
};

// The rules' results as checks (call at the end of a scenario)
void reportRules(World& w);
std::string fmt1(float v);
}
