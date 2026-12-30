/* 
* Original file by D. Gamble (Github: Cyberslug)
*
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
* @file   PinValidation.hpp
* @brief  Compile-time checks that the pins this build uses exist on the board and are not shared.
*/
#pragma once

#include "CommonTypes.hpp"
#include "Config.hpp"


/**
 * @namespace PinValidation
 */
namespace PinValidation
{
  static constexpr uint8_t PIN_NONE = BoardConfig::PIN_NONE;

  /**
  * @brief  Board RX pin of a serial port.
  * @return GPIO number, or PIN_NONE if the port has no pin on this board or uses no UART.
  */
  static constexpr uint8_t boardRxPin(SerialPort port)
  {
    switch (port)
    {
      case SerialPort::SERIAL_PORT_1: return Config::ESP32S3.SERIAL_PORT_1_RX;
      case SerialPort::SERIAL_PORT_2: return Config::ESP32S3.SERIAL_PORT_2_RX;
      default:                        return PIN_NONE;
    }
  }

  /**
  * @brief  Board TX pin of a serial port.
  * @return GPIO number, or PIN_NONE if the port has no pin on this board or uses no UART.
  */
  static constexpr uint8_t boardTxPin(SerialPort port)
  {
    switch (port)
    {
      case SerialPort::SERIAL_PORT_1: return Config::ESP32S3.SERIAL_PORT_1_TX;
      case SerialPort::SERIAL_PORT_2: return Config::ESP32S3.SERIAL_PORT_2_TX;
      default:                        return PIN_NONE;
    }
  }

  // The receiver transmits only for SRXL2 (handshakes) and CRSF with telemetry. SBUS and iBus are receive only.
  static constexpr bool RECEIVER_USES_TX = (Config::RECEIVER_TYPE == ReceiverType::SRXL2)
    || ((Config::RECEIVER_TYPE == ReceiverType::CRSF) && (Config::TELEMETRY_TYPE != TelemetryType::NONE));

  static constexpr bool RECEIVER_USES_UART = (Config::RECEIVER_SERIAL_PORT != SerialPort::NOT_APPLICABLE);
  static constexpr bool GNSS_ACTIVE = (Config::GNSS_TYPE != GnssType::NONE);

  // Derived directly from Config.hpp, the same technique as ChannelValidation, so that
  // this file does not need to include InternalConfig.hpp.
  static constexpr uint32_t SERVO_COUNT = sizeof(Config::SERVO_PINS) / sizeof(Config::SERVO_PINS[0]);
  static constexpr uint32_t MOTOR_COUNT = sizeof(Config::MOTOR_PINS) / sizeof(Config::MOTOR_PINS[0]);
  static constexpr uint32_t PASS_THROUGH_COUNT = sizeof(Config::PASS_THROUGH_PINS) / sizeof(Config::PASS_THROUGH_PINS[0]);

  // Outputs plus I2C (2), onboard LED, battery, receiver (2), GNSS (2) and external LED.
  static constexpr uint32_t MAX_USED_PINS = SERVO_COUNT + MOTOR_COUNT + PASS_THROUGH_COUNT + 9U;

  /**
  * @brief  Confirms every servo, motor and pass-through output exists on this board.
  * @return true if any output is PIN_NONE, false otherwise.
  */
  static constexpr bool outputPinIsMissing()
  {
    for (const uint8_t pin : Config::SERVO_PINS)
    {
      if (pin == PIN_NONE) { return true; }
    }
    for (const uint8_t pin : Config::MOTOR_PINS)
    {
      if (pin == PIN_NONE) { return true; }
    }
    for (const PassThroughStruct& passThrough : Config::PASS_THROUGH_PINS)
    {
      if (passThrough.outputPin == PIN_NONE) { return true; }
    }
    return false;
  }

  /**
  * @brief  The GPIOs used by this build.
  * @note   Pins of unused functions are left out, so a GPIO may serve different
  *         functions in different builds.
  */
  struct UsedPins
  {
    uint8_t pin[MAX_USED_PINS] = {};
    uint32_t count = 0U;
  };

  static constexpr UsedPins usedPins()
  {
    UsedPins used;

    for (const uint8_t pin : Config::SERVO_PINS)
    {
      used.pin[used.count++] = pin;
    }
    for (const uint8_t pin : Config::MOTOR_PINS)
    {
      used.pin[used.count++] = pin;
    }
    for (const PassThroughStruct& passThrough : Config::PASS_THROUGH_PINS)
    {
      used.pin[used.count++] = passThrough.outputPin;
    }

    used.pin[used.count++] = Config::ESP32S3.I2C_SDA;
    used.pin[used.count++] = Config::ESP32S3.I2C_SCL;
    used.pin[used.count++] = Config::ESP32S3.LED_ON_BOARD;
    used.pin[used.count++] = Config::ESP32S3.BATTERY_ADC;

    if (RECEIVER_USES_UART)
    {
      used.pin[used.count++] = boardRxPin(Config::RECEIVER_SERIAL_PORT);
    }
    if (RECEIVER_USES_TX)
    {
      used.pin[used.count++] = boardTxPin(Config::RECEIVER_SERIAL_PORT);
    }
    if (GNSS_ACTIVE)
    {
      used.pin[used.count++] = boardRxPin(Config::GNSS_SERIAL_PORT);
      used.pin[used.count++] = boardTxPin(Config::GNSS_SERIAL_PORT);
    }
    if (Config::USE_EXTERNAL_LED)
    {
      used.pin[used.count++] = Config::ESP32S3.LED_EXTERNAL;
    }
    return used;
  }

  /**
  * @brief  Checks whether this build already uses a GPIO.
  * @note   For code outside the core that claims pins of its own, e.g. a logging hook.
  * @return true if the pin is used, false otherwise (always false for PIN_NONE).
  */
  static constexpr bool pinIsUsed(const uint8_t pin)
  {
    const UsedPins used = usedPins();

    for (uint32_t i = 0U; i < used.count; i++)
    {
      if ((pin != PIN_NONE) && (used.pin[i] == pin))
      {
        return true;
      }
    }
    return false;
  }

  /**
  * @brief  Confirms no two functions used by this build share a GPIO.
  * @note   PIN_NONE entries are skipped here and reported by the missing pin checks instead.
  * @return true if any two used pins collide, false otherwise.
  */
  static constexpr bool pinIsDuplicated()
  {
    const UsedPins used = usedPins();

    for (uint32_t i = 0U; i < used.count; i++)
    {
      for (uint32_t j = (i + 1U); j < used.count; j++)
      {
        if ((used.pin[i] != PIN_NONE) && (used.pin[i] == used.pin[j]))
        {
          return true;
        }
      }
    }
    return false;
  }
}
