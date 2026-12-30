/*
* Copyright (c) 2026 P.Cook (alias 'plainFlight')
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
* @file   InternalConfig.hpp
* @brief  Header to hold internal configuration data that is used throughout the program.
*/

#pragma once

#include <string_view>
#include "Config.hpp"
#include "CommonTypes.hpp"
#include "ChannelValidation.hpp"
#include "PinValidation.hpp"

/**
 * @namespace InternalConfig
 * @brief Derived configuration flags and architectural logic.
 */
namespace InternalConfig
{
  static constexpr bool isFixedWing(ModelType type)
  {
    switch (type)
    {
      case ModelType::PLANE_FULL_HOUSE:
      case ModelType::PLANE_FULL_HOUSE_V_TAIL:
      case ModelType::PLANE_ADVANCED_RUDDER_ELEVATOR:
      case ModelType::PLANE_RUDDER_ELEVATOR:
      case ModelType::PLANE_V_TAIL:
      case ModelType::PLANE_FLYING_WING:
        return true;
      default:
        return false;
    }
  }

  static constexpr bool isMulticopter(ModelType type)
  {
    switch (type)
    {
      case ModelType::QUAD_X_COPTER:
      case ModelType::QUAD_P_COPTER:
      case ModelType::BI_COPTER:
      case ModelType::CHINOOK_COPTER:
      case ModelType::TRI_COPTER:
      case ModelType::DUAL_COPTER:
      case ModelType::SINGLE_COPTER:
        return true;
      default:
        return false;
    }
  }

static constexpr HardwareSerial* resolveUart(SerialPort port)
  {
    switch (port)
    {
      case SerialPort::SERIAL_PORT_1: return &Serial0;
      case SerialPort::SERIAL_PORT_2: return &Serial1;
      default:                        return nullptr;
    }
  }

  // Pin argument for HardwareSerial::begin(): PIN_NONE becomes -1, which attaches no pin.
  static constexpr int8_t uartPin(uint8_t pin)
  {
    return (pin == BoardConfig::PIN_NONE) ? -1 : static_cast<int8_t>(pin);
  }

  static constexpr int8_t resolveRxPin(SerialPort port)
  {
    return uartPin(PinValidation::boardRxPin(port));
  }

  static constexpr int8_t resolveTxPin(SerialPort port)
  {
    return uartPin(PinValidation::boardTxPin(port));
  }

  // Receivers that never transmit leave their TX pin free.
  static constexpr int8_t RECEIVER_TX_PIN =
    PinValidation::RECEIVER_USES_TX ? resolveTxPin(Config::RECEIVER_SERIAL_PORT) : -1;

  static constexpr int32_t gyroRateDegsSecond(GyroRate rate)
  {
    switch (rate)
    {
      case GyroRate::IS_125_DEGS_SECOND:  return 125;
      case GyroRate::IS_250_DEGS_SECOND:  return 250;
      case GyroRate::IS_500_DEGS_SECOND:  return 500;
      case GyroRate::IS_1000_DEGS_SECOND: return 1000;
      case GyroRate::IS_2000_DEGS_SECOND: return 2000;
      default:                            return 0;
    }
  }

  // Highest rate (degrees/second) the configurator accepts: 90% of the selected gyro range, leaving
  // headroom so that overshoot beyond the demanded rate is still measured by the gyro.
  static constexpr int32_t MAX_RATE_DEGS_SECOND = (gyroRateDegsSecond(Config::GYRO_RATE) * 9) / 10;
      
  static constexpr bool TELEMETRY_ACTIVE = (Config::TELEMETRY_TYPE != TelemetryType::NONE);

  static_assert(!Config::USE_BATTERY_TELEMETRY || TELEMETRY_ACTIVE,
    "Configuration Error: USE_BATTERY_TELEMETRY needs TELEMETRY_TYPE other than NONE.");

  static constexpr HardwareSerial* const GNSS_UART = resolveUart(Config::GNSS_SERIAL_PORT);

  // Serial port conflict check of the only two-UART clash possible.
  static_assert((Config::GNSS_TYPE == GnssType::NONE)
                || (Config::GNSS_SERIAL_PORT != Config::RECEIVER_SERIAL_PORT),
    "Configuration Error: GNSS_SERIAL_PORT clashes with RECEIVER_SERIAL_PORT.");

    // Public architectural flags derived from user Config
  static constexpr bool MODEL_IS_FIXED_WING  = isFixedWing(Config::MODEL_TYPE);
  static constexpr bool MODEL_IS_MULTICOPTER = isMulticopter(Config::MODEL_TYPE);

  // Verify that every model is categorized
  static_assert(MODEL_IS_FIXED_WING != MODEL_IS_MULTICOPTER,
    "Architectural Error: ModelType must be assigned to exactly ONE category (Fixed Wing or Multicopter).");

  // Derived counts for outputs
  static constexpr uint8_t NUMBER_SERVOS =
    static_cast<uint8_t>(sizeof(Config::SERVO_PINS) / sizeof(Config::SERVO_PINS[0]));
  static constexpr uint8_t NUMBER_MOTORS =
    static_cast<uint8_t>(sizeof(Config::MOTOR_PINS) / sizeof(Config::MOTOR_PINS[0]));
  static constexpr uint8_t NUMBER_PASS_THROUGH =
    static_cast<uint8_t>(sizeof(Config::PASS_THROUGH_PINS) / sizeof(Config::PASS_THROUGH_PINS[0]));

  static_assert((NUMBER_SERVOS + NUMBER_MOTORS + NUMBER_PASS_THROUGH) <= 8U,
    "Configuration Error: Combined total of servos, motors and pass through channels cannot exceed 8.");

  // Battery telemetry transmit periods (milliseconds)
  static constexpr uint32_t TELEMETRY_BATTERY_PERIOD_MS      = 500U;  // 2Hz

  // Battery telemetry transmit periods (milliseconds)
  static constexpr uint32_t TELEMETRY_GNSS_PERIOD_MS      = 200U;  // 5Hz

  // ARM and MODE assignment checks
  static_assert(Config::ARM_CHANNEL != RcChannelName::NONE,
    "Configuration Error: ARM_CHANNEL must be assigned to a channel.");
  static_assert(Config::MODE_CHANNEL != RcChannelName::NONE,
    "Configuration Error: MODE_CHANNEL must be assigned to a channel.");

  // Check channel assigned when feature is enabled
  static_assert(!Config::USE_FLAPS || (Config::FLAPS_CHANNEL != RcChannelName::NONE),
    "Configuration Error: USE_FLAPS is enabled but FLAPS_CHANNEL is not assigned.");
  static_assert(!Config::USE_HEADING_HOLD || (Config::HEADING_HOLD_CHANNEL != RcChannelName::NONE),
    "Configuration Error: USE_HEADING_HOLD is enabled but HEADING_HOLD_CHANNEL is not assigned.");
  static_assert(!Config::USE_PROP_HANG_MODE || (Config::PROP_HANG_CHANNEL != RcChannelName::NONE),
    "Configuration Error: USE_PROP_HANG_MODE is enabled but PROP_HANG_CHANNEL is not assigned.");
  static_assert(!Config::USE_AUTO_LAUNCH || (Config::AUTO_LAUNCH != RcChannelName::NONE),
    "Configuration Error: USE_AUTO_LAUNCH is enabled but AUTO_LAUNCH is not assigned.");

  // Check feature enabled when channel is assigned
  static_assert(Config::USE_FLAPS || (Config::FLAPS_CHANNEL == RcChannelName::NONE),
    "Configuration Error: FLAPS_CHANNEL is assigned but USE_FLAPS is not enabled.");
  static_assert(Config::USE_HEADING_HOLD || (Config::HEADING_HOLD_CHANNEL == RcChannelName::NONE),
    "Configuration Error: HEADING_HOLD_CHANNEL is assigned but USE_HEADING_HOLD is not enabled.");
  static_assert(Config::USE_PROP_HANG_MODE || (Config::PROP_HANG_CHANNEL == RcChannelName::NONE),
    "Configuration Error: PROP_HANG_CHANNEL is assigned but USE_PROP_HANG_MODE is not enabled.");
  static_assert(Config::USE_AUTO_LAUNCH || (Config::AUTO_LAUNCH == RcChannelName::NONE),
    "Configuration Error: AUTO_LAUNCH is assigned but USE_AUTO_LAUNCH is not enabled.");

  // Duplicate channel assignment check
  static_assert(!ChannelValidation::channelIsDuplicated(),
    "Configuration Error: Two or more RC functions and/or PassThrough are assigned to the same channel.");
    
  // Only allow pass-through on AUX channels as pass-through doesn't use CHANNEL_MAP
  static_assert(ChannelValidation::passThroughChannelsValid(),
    "Configuration Error: PASS_THROUGH_PINS channels must be AUX1 to AUX14.");

  // Board name: set, and short enough for the WiFi network name
  static constexpr uint32_t BOARD_NAME_MAX_LENGTH = 8U;
  static_assert((Config::ESP32S3.NAME != nullptr) && (std::string_view(Config::ESP32S3.NAME).size() >= 1U)
    && (std::string_view(Config::ESP32S3.NAME).size() <= BOARD_NAME_MAX_LENGTH),
    "Configuration Error: the board's NAME must be 1 to 8 characters.");

  // Board definition: every pin usable on the ESP32S3, battery on an ADC pin (also covers a board defined in Config.hpp)
  static_assert(BoardConfig::boardIsValid(Config::ESP32S3),
    "Configuration Error: the board uses a GPIO the ESP32S3 cannot use for IO, or BATTERY_ADC is not an ADC pin (GPIO1-20).");

  // Pins needed by every build
  static_assert((Config::ESP32S3.I2C_SDA != BoardConfig::PIN_NONE) && (Config::ESP32S3.I2C_SCL != BoardConfig::PIN_NONE)
    && (Config::ESP32S3.LED_ON_BOARD != BoardConfig::PIN_NONE) && (Config::ESP32S3.BATTERY_ADC != BoardConfig::PIN_NONE),
    "Configuration Error: the board must define I2C_SDA, I2C_SCL, LED_ON_BOARD and BATTERY_ADC.");

  // Pins needed by the selected features
  static_assert(!PinValidation::outputPinIsMissing(),
    "Configuration Error: SERVO_PINS, MOTOR_PINS or PASS_THROUGH_PINS uses an output this board does not have.");
  static_assert(!PinValidation::RECEIVER_USES_UART
    || (PinValidation::boardRxPin(Config::RECEIVER_SERIAL_PORT) != BoardConfig::PIN_NONE),
    "Configuration Error: RECEIVER_SERIAL_PORT has no RX pin on this board.");
  static_assert(!PinValidation::RECEIVER_USES_TX
    || (PinValidation::boardTxPin(Config::RECEIVER_SERIAL_PORT) != BoardConfig::PIN_NONE),
    "Configuration Error: the receiver needs a TX pin (CRSF telemetry or SRXL2) but RECEIVER_SERIAL_PORT has none on this board. For CRSF without telemetry set TELEMETRY_TYPE to NONE.");
  static_assert(!PinValidation::GNSS_ACTIVE
    || ((PinValidation::boardRxPin(Config::GNSS_SERIAL_PORT) != BoardConfig::PIN_NONE)
        && (PinValidation::boardTxPin(Config::GNSS_SERIAL_PORT) != BoardConfig::PIN_NONE)),
    "Configuration Error: GNSS_SERIAL_PORT does not have both RX and TX pins on this board.");
  static_assert(!Config::USE_EXTERNAL_LED || (Config::ESP32S3.LED_EXTERNAL != BoardConfig::PIN_NONE),
    "Configuration Error: USE_EXTERNAL_LED is enabled but this board has no LED_EXTERNAL pin.");

  // Pin collision check
  static_assert(!PinValidation::pinIsDuplicated(),
    "Configuration Error: two functions use the same GPIO. Check the outputs, serial ports, I2C, LEDs and battery pin.");
    
// Ensure that Monitor is globally enabled if a Monitor is used
  static_assert(Config::USE_MONITOR || (Config::MONITOR_SOURCE == MonitorSource::NONE),
    "Configuration Error: MONITOR_SOURCE needs USE_MONITOR set to true.");

  // Ensure that auto launch is only used with fixed wing models
  static_assert((MODEL_IS_MULTICOPTER && (!Config::USE_AUTO_LAUNCH)) || MODEL_IS_FIXED_WING,
    "Configuration Error: USE_AUTO_LAUNCH only usable with fixed wing models.");

  // Heading hold cannot be used with PLANE_ADVANCED_RUDDER_ELEVATOR as yaw i-gain will fight roll commands.
  static_assert((Config::MODEL_TYPE != ModelType::PLANE_ADVANCED_RUDDER_ELEVATOR) || (!Config::USE_HEADING_HOLD),
    "Configuration Error: PLANE_ADVANCED_RUDDER_ELEVATOR cannot use HEADING_HOLD feature.");

  // Heading hold cannot be used with PLANE_RUDDER_ELEVATOR as yaw i-gain will fight roll commands.
  static_assert((Config::MODEL_TYPE != ModelType::PLANE_RUDDER_ELEVATOR) || (!Config::USE_HEADING_HOLD),
    "Configuration Error: PLANE_RUDDER_ELEVATOR cannot use HEADING_HOLD feature.");
  //==========================================================================
  // BUILD SETTINGS
  //==========================================================================

  // PlainFlightController firmware version string.
  static constexpr char SOFTWARE_VERSION[]                   = "V3.x.dev";

  // USB serial baud rate and receiver UART port.
  static constexpr uint32_t USB_BAUD                         = 500000U;

}//Namespace InternalConfig end.
