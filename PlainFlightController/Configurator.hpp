/* 
* Copyright (c) 2025, 2026 P.Cook (alias 'plainFlight')
*
* This file is part of the PlainFlightController distribution (https://github.com/plainFlight/plainFlightController).
* 
* This program is free software: you can redistribute it and/or modify  
* it under the terms of the GNU General Public License as published by  
* the Free Software Foundation, version 3.
*
* This program is distributed in the hope that it will be useful, but 
* WITHOUT ANY WARRANTY; without even the implied warranty of 
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU 
* General Public License for more details.
*
* You should have received a copy of the GNU General Public License 
* along with this program. If not, see <http://www.gnu.org/licenses/>.
*/

/**
* @file   Configurator.hpp
* @brief  This class contains methods that controls the configurator, including FileSystem and WifiConfig.
*/

#pragma once

#include <ArduinoJson.h>
#include "WifiConfig.hpp"
#include "FileSystem.hpp"
#include "PIDF.hpp"
#include "Config.hpp"
#include "InternalConfig.hpp"
#include "Settings.hpp"
#include "RxBase.hpp"


class Configurator
{
  public:
    Configurator();
    ~Configurator(){};
    bool begin();
    void operate();
    bool readConfig();
    bool writeConfig();
    bool consumeEscCalibrationRequest();

    PIDF::Gains const * const getPitchGains() const {return &m_fileData.gains.pitch;};
    PIDF::Gains const * const getRollGains() const {return &m_fileData.gains.roll;};
    PIDF::Gains const * const getYawGains() const {return &m_fileData.gains.yaw;};
    FileSystem::Rates const * const getRates() const {return &m_fileData.rates;};
    FileSystem::MaxAngle const * const getMaxAngles() const {return &m_fileData.maxAngle;};
    const int32_t getPitchRate() const {return m_fileData.rates.pitch;};
    const int32_t getRollRate() const {return m_fileData.rates.roll;};
    const int32_t getYawRate() const {return m_fileData.rates.yaw;};
    const int32_t getMaxPitchAngle() const {return m_fileData.maxAngle.pitch;};
    const int32_t getMaxRollAngle() const {return m_fileData.maxAngle.roll;};
    const float getPitchTrim() const {return m_fileData.levelTrim.pitch;};
    const float getRollTrim() const {return m_fileData.levelTrim.roll;};
    const float getYawTrim() const {return m_fileData.levelTrim.yaw;};
    FileSystem::ServoTrims const * const getServoTrims() const {return &m_fileData.servoTrim;};
    const float getBatteryScaler() const {return m_fileData.batteryScaler;};
    FileSystem::AutoLaunch  const * const getAutoLaunch() const {return &m_fileData.autoLaunch;};
    const char* getBoardName() const {return m_boardName;};

    void updateBatteryVoltage(const float batteryVoltage) {m_batteryVoltage = batteryVoltage;};
    void updateImuAngles(const float pitch, const float roll, const float yaw) {m_pitch = pitch; m_roll = roll; m_yaw = yaw;};
    void updateRcData(RxBase::RxPacket const * const rcData) {m_rcData = *rcData;};
    int32_t getPitchMaxPTerm(){return m_gainExtent.pitch.pGain.max;}
    int32_t getPitchMinPTerm(){return m_gainExtent.pitch.pGain.min;}
    int32_t getPitchMaxDTerm(){return m_gainExtent.pitch.dGain.max;}
    int32_t getPitchMinDTerm(){return m_gainExtent.pitch.dGain.min;}
    int32_t getRollMaxPTerm(){return m_gainExtent.roll.pGain.max;}
    int32_t getRollMinPTerm(){return m_gainExtent.roll.pGain.min;}
    int32_t getRollMaxDTerm(){return m_gainExtent.roll.dGain.max;}
    int32_t getRollMinDTerm(){return m_gainExtent.roll.dGain.min;}
    

    /**
    * @brief  Sets the build identity shown on the Status page, for example a git hash.
    * @param  text  Build identity. When it is not set, or is empty, the line is left off the page.
    * @note   Nothing in the firmware calls this, so by default the Build line is not shown.
    *         A sketch can call it in setup(), for example with a git hash supplied by its build.
    */
    static void setBuildIdentity(const char* const text){WifiConfig::setBuildIdentity(text);};

  private:
    //The following structures are used to store the limits of gains.
    struct Limits
    {
      int32_t min{};
      int32_t max{};
    };

    struct GainLimits
    {
      Limits pGain;
      Limits dGain;
    };

    struct AxisLimits
    {
      GainLimits pitch;
      GainLimits roll;
    };

    static constexpr char KEY_SCHEMA[] = "Schema";
    static constexpr char KEY_BOARD[] = "Board";
    static constexpr char KEY_CALIBRATE_ESC[] = "Calibrate ESC";
    static constexpr uint32_t BOARD_NAME_SIZE = InternalConfig::BOARD_NAME_MAX_LENGTH + 8U;  //"-", 6 hex digits and the terminator

    void applyDefault(const Settings::Row& row);
    bool readSetting(const Settings::Row& row, JsonVariantConst fileValue);
    void calculateGainLimits();

    //Rates are limited to below the gyro range, see InternalConfig::MAX_RATE_DEGS_SECOND
    static constexpr float MAX_RATE = static_cast<float>(InternalConfig::MAX_RATE_DEGS_SECOND);
    static constexpr float MIN_RATE = 10.0f;
    static constexpr float rateDefault(const float rate) {return (rate < MAX_RATE) ? rate : MAX_RATE;};

    FileSystem::NonVolatileData m_fileData = {};

    /**
    * @brief  Every setting in the settings file. Defaults are applied from here at start-up.
    * @note   Every default must be inside its own limits and safe to fly at every gyro range, because a value
    *         outside the limits in the file loads the default at boot. Every value between min and max must
    *         also be safe to fly, because the web page accepts any of them. A max angle of 0 divides by zero,
    *         and a rate of 0 gives no stick authority, so neither is allowed.
    * @note   A change to a key or a scale needs a new Settings::SCHEMA.
    * @note   The web page shows the settings of each group in the order of the rows here.
    */

    static constexpr uint32_t SETTINGS_COUNT = 35U;   //Must equal the number of rows, otherwise compiling fails

    using Group = Settings::Group;
    const Settings::Row m_settings[SETTINGS_COUNT] = {
      //key            label                    group               storage                                     default             min       max      decimals  scale
      {"Pitch P",      "P",                     Group::PITCH,       &m_fileData.gains.pitch.p,                  25.0f,             0.0f,      200.0f,     0,     1},
      {"Pitch I",      "I",                     Group::PITCH,       &m_fileData.gains.pitch.i,                  50.0f,             0.0f,      500.0f,     0,     1},
      {"Pitch D",      "D",                     Group::PITCH,       &m_fileData.gains.pitch.d,                  0.0f,              -200.0f,   200.0f,     0,     10},
      {"Pitch F",      "F",                     Group::PITCH,       &m_fileData.gains.pitch.ff,                 18.0f,             0.0f,      50.0f,      0,     1},
      {"Roll P",       "P",                     Group::ROLL,        &m_fileData.gains.roll.p,                   25.0f,             0.0f,      200.0f,     0,     1},
      {"Roll I",       "I",                     Group::ROLL,        &m_fileData.gains.roll.i,                   50.0f,             0.0f,      500.0f,     0,     1},
      {"Roll D",       "D",                     Group::ROLL,        &m_fileData.gains.roll.d,                   0.0f,              -200.0f,   200.0f,     0,     10},
      {"Roll F",       "F",                     Group::ROLL,        &m_fileData.gains.roll.ff,                  18.0f,             0.0f,      50.0f,      0,     1},
      {"Yaw P",        "P",                     Group::YAW,         &m_fileData.gains.yaw.p,                    25.0f,             0.0f,      200.0f,     0,     1},
      {"Yaw I",        "I",                     Group::YAW,         &m_fileData.gains.yaw.i,                    50.0f,             0.0f,      500.0f,     0,     1},
      {"Yaw D",        "D",                     Group::YAW,         &m_fileData.gains.yaw.d,                    0.0f,              -200.0f,   200.0f,     0,     10},
      {"Yaw F",        "F",                     Group::YAW,         &m_fileData.gains.yaw.ff,                   10.0f,             0.0f,      50.0f,      0,     1},
      {"Pitch P-TPA",  "P-Pitch",               Group::TPA,         &m_fileData.gains.pitch.pTPA,               0.0f,              -1.0f,     0.0f,       1,     1},
      {"Pitch D-TPA",  "D-Pitch",               Group::TPA,         &m_fileData.gains.pitch.dTPA,               0.0f,              0.0f,      1.0f,       1,     1},
      {"Roll P-TPA",   "P-Roll",                Group::TPA,         &m_fileData.gains.roll.pTPA,                0.0f,              -1.0f,     0.0f,       1,     1},
      {"Roll D-TPA",   "D-Roll",                Group::TPA,         &m_fileData.gains.roll.dTPA,                0.0f,              0.0f,      1.0f,       1,     1},
      {"Pitch Rate",   "Pitch (deg/s)",         Group::RATES,       &m_fileData.rates.pitch,                    rateDefault(200),  MIN_RATE,  MAX_RATE,   0,     100},
      {"Roll Rate",    "Roll (deg/s)",          Group::RATES,       &m_fileData.rates.roll,                     rateDefault(200),  MIN_RATE,  MAX_RATE,   0,     100},
      {"Yaw Rate",     "Yaw (deg/s)",           Group::RATES,       &m_fileData.rates.yaw,                      rateDefault(150),  MIN_RATE,  MAX_RATE,   0,     100},
      {"Pitch Angle",  "Pitch (degrees)",       Group::MAX_ANGLES,  &m_fileData.maxAngle.pitch,                 55.0f,             1.0f,      90.0f,      0,     100},
      {"Roll Angle",   "Roll (degrees)",        Group::MAX_ANGLES,  &m_fileData.maxAngle.roll,                  55.0f,             1.0f,      90.0f,      0,     100},
      {"Pitch Trim",   "Pitch (degrees)",       Group::LEVEL_TRIMS, &m_fileData.levelTrim.pitch,                0.0f,              -25.0f,    25.0f,      1,     1},
      {"Roll Trim",    "Roll (degrees)",        Group::LEVEL_TRIMS, &m_fileData.levelTrim.roll,                 0.0f,              -25.0f,    25.0f,      1,     1},
      {"Yaw Trim",     "Yaw (degrees)",         Group::LEVEL_TRIMS, &m_fileData.levelTrim.yaw,                  0.0f,              -25.0f,    25.0f,      1,     1},
      {"Servo1 Trim",  "Servo 1",               Group::SERVO_TRIMS, &m_fileData.servoTrim.servo1,               0.0f,              -200.0f,   200.0f,     0,     1},
      {"Servo2 Trim",  "Servo 2",               Group::SERVO_TRIMS, &m_fileData.servoTrim.servo2,               0.0f,              -200.0f,   200.0f,     0,     1},
      {"Servo3 Trim",  "Servo 3",               Group::SERVO_TRIMS, &m_fileData.servoTrim.servo3,               0.0f,              -200.0f,   200.0f,     0,     1},
      {"Servo4 Trim",  "Servo 4",               Group::SERVO_TRIMS, &m_fileData.servoTrim.servo4,               0.0f,              -200.0f,   200.0f,     0,     1},
      {"Batt Scale",   "Scaler",                Group::BATTERY,     &m_fileData.batteryScaler,                  0.00357f,          0.0f,      0.05f,      5,     1},
      {"Idle Time",    "Idle Up (s)",           Group::LAUNCH,      &m_fileData.autoLaunch.idleUpDuration,      3.0f,              1.0f,      5.0f,       0,     1000},
      {"Throttle Time","Ramp Up (s)",           Group::LAUNCH,      &m_fileData.autoLaunch.throttleUpDuration,  3.0f,              1.0f,      5.0f,       0,     1000},
      {"Climb Time",   "Climb (s)",             Group::LAUNCH,      &m_fileData.autoLaunch.climbDuration,       8.0f,              1.0f,      10.0f,      0,     1000},
      {"Climb Angle",  "Climb (degrees)",       Group::LAUNCH,      &m_fileData.autoLaunch.climbAngle,          15.0f,             0.0f,      45.0f,      0,     100},
      {"Idle Throttle","Idle Throttle (%)",     Group::LAUNCH,      &m_fileData.autoLaunch.idleThrottle,        10.0f,             0.0f,      10.0f,      0,     1},
      {"Climb Throttle","Climb Throttle (%)",   Group::LAUNCH,      &m_fileData.autoLaunch.climbThrottle,       80.0f,             10.0f,     100.0f,     0,     1},
    };

    bool m_loadedDefault[SETTINGS_COUNT] = {};   //Settings that were missing or not valid in the file at boot, listed on the web page

    char m_boardName[BOARD_NAME_SIZE] = {0};   //Unique board name, built in begin()
    bool m_calibrateEsc = false;    //ESC calibration requested from the web page, run at the next power-up
    float m_batteryVoltage = 0.0f;
    float m_pitch          = 0.0f;
    float m_roll           = 0.0f;
    float m_yaw            = 0.0f;
    RxBase::RxPacket m_rcData = {true, true, {0}};
    AxisLimits m_gainExtent = {0};

    //Objects
    WifiConfig wifi = WifiConfig(m_settings, SETTINGS_COUNT, m_loadedDefault, m_boardName, &m_batteryVoltage, &m_pitch, &m_roll, &m_yaw, &m_rcData, &m_calibrateEsc);
    FileSystem fileSys;
};
