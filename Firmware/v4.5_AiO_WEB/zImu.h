/* zImu.h - shared names for the IMU detection, the BNO085 and the LSM6DSK320X (zImu.ino).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zImu.h
// Included at the top of the main .ino, so every .ino file (and the automatic function
// prototypes) can use these names.
#ifndef ZIMU_H
#define ZIMU_H

#include <stdint.h>

// The IMU found at start-up (or later on Serial5). All of them fill the same values
// (TM171.ino: RollV, PitchV, YawV, TM171lastData, TM171DataSeen), so the rest of the firmware
// works the same with any of them.
enum ImuType : uint8_t
{
    IMU_NONE = 0,
    IMU_TM171,      // TM171 on Serial5 (115200)
    IMU_BNO_RVC,    // BNO085 in RVC mode on Serial5 (115200, 100 Hz)
    IMU_BNO_I2C,    // BNO085 on I2C (Wire, pins 18 / 19, address 0x4A or 0x4B)
    IMU_LSM_I2C     // ST LSM6DSK320X on I2C (Wire, address 0x6A or 0x6B): board AiO_Micro45_IMU in the BNO085 slot
};

extern uint8_t imuType;
extern uint8_t imuBnoAddr;  // the I2C IMU's address (BNO085 or LSM6DSK320X)
extern uint32_t imuSilentMs;   // the IMU's longest silence since gnssProcess() last took it (zImu.ino)
extern uint32_t imuYawUs;   // micros() when the IMU's yaw (YawV) was last set (TM171.ino, zImu.ino; used by zWheelImu.ino)

// AiO_WEB: TM171 gyro calibration from the web page (TM171.ino)
enum TmCalib : uint8_t
{
    TMC_IDLE = 0,
    TMC_STARTING,   // start command sent, waiting for the TM171's "started" report
    TMC_RUNNING,    // the TM171 collects data (TM171_CALIB_S seconds)
    TMC_FINISHING,  // finish command sent, waiting for the result
    TMC_OK,         // succeeded (kept until the TM171 loses power)
    TMC_FAILED,     // the TM171 rejected the data (it moved, too much vibration)
    TMC_NO_ANSWER,  // nothing came back (the TX5 wire?)
    TMC_ABORTED     // stopped: web page, autosteer on, the tractor moving
};
enum TmCalibKind : uint8_t { TMC_KIND_GYRO = 0, TMC_KIND_INSTALL = 1 };   // RAM, or saved in the TM171's flash
extern uint8_t  tmCalibState, tmCalibKind;
extern uint32_t tmCalibDoneMs, tmCalibCount;
bool        tm171CalibStart(uint8_t kind, const char** why);
void        tm171CalibStop(const char* why);
void        tm171CalibLoop();
void        tm171CalibReport(uint8_t type, uint8_t ctrl);
int         tm171CalibLeft();
const char* tmCalibName(uint8_t s);

// AiO_WEB: the TM171's settings from the web page (TM171.ino)
struct TmSetForm
{
    bool     mag, gyroErr, selfAdapt, status, save;
    uint8_t  boot;            // 0 auto, 1 static, 2 dynamic
    uint16_t accGain, magGain; // x 0.01
    uint16_t odr;             // output data rate, Hz (25 for AgOpenGPS)
    uint16_t baud100;         // UART baud rate / 100 (1152 = 115200); 0 = keep as read
};
extern uint32_t tm171Baud;
bool        tm171ScanBaud();
const char* tm171SetupWhy();
bool        tm171NoWire();
bool        tm171FixSetup(const char** why);
extern uint32_t TM171rpyRate;
void tm171SettingRead();
bool tm171SettingWrite(const TmSetForm& f, const char** why);
void tm171SettingLoop();
void tm171SettingJson(Json& j);

void        imuSetup();
void        imuProcess();
const char* imuName();      // "TM171", "BNO085", "LSM6DSK320X", "IMU" (none found)
const char* imuWhere();     // "Serial5", "Serial5 (RVC)", "I2C 0x4A", "I2C 0x6A", ""
uint32_t    imuErrors();    // bad packets (TM171 CRC, BNO085 RVC checksum) or restarts (BNO085 / LSM6DSK320X on I2C)
// AiO_WEB, 3 Nov 2026: an IMU that keeps sending the same roll and heading while the tractor drives (zImu.ino imuFreezeCheck)
extern bool     imuFrozen;        // roll and heading unchanged for IMU_FREEZE_MS while moving (web page, zWeb.ino)
extern uint32_t imuFrozenCount;   // how many times since start-up

// AiO_WEB: the start direction test (zStartDir.ino, README "Start direction test"): forward or reverse at a start from
// standstill, from the IMU's accelerometer; it only measures. The samples: the TM171's raw data output (object 41,
// TM171.ino) or the LSM6DSK320X's output registers (zImu.ino)
struct SdirSample { uint32_t ms, ts; float u[3], w[3]; };   // arrival (millis), the IMU's time stamp; u the first triple sent (gyro), w the second (accelerometer)
extern uint8_t startDirOn;
void startDirLoad();
void startDirSet(bool on);
bool startDirWantsTm171Raw();      // TM171.ino: switch the raw data output on for the session
bool startDirWantsLsmRaw();        // zImu.ino: read the LSM6DSK320X's gyro and accelerometer
void startDirTm171Raw(const uint8_t* content);
void startDirLsmRaw(const float* gyro, const float* acc);
void startDirEpoch(uint32_t now);  // zHandlers.ino gnssProcess(), once per epoch
void startDirJson(Json& j);
void tm171RawLoop();               // TM171.ino: the raw data output on or off as the test wants
void tm171RawJson(Json& j);
void lsmRawRead();                 // zImu.ino

#endif
