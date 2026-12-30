/* 
* Copyright (c) 2025 P.Cook (alias 'plainFlight')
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
* @file   BoardConfig.hpp
* @brief  This module contains structures that define different ESP32S3 boards.
*/
#pragma once


namespace BoardConfig
{

/**
* @brief  Pin value for a function the board does not have, or does not break out.
* @note   Builds that use a function whose pin is PIN_NONE fail with a configuration error.
*/
static constexpr uint8_t PIN_NONE = 0xFFU;


/**
* @brief  Structure representing all IO used by Plain Flight Controller.
* @note   Some boards may have additional spare IO.
*/
struct Board
{
  const char* NAME;                     //Short board name, used at the start of the board's unique name.
  //LEDC channel pins used for servos/motors.
  const uint8_t OUTPUT_1                = PIN_NONE;
  const uint8_t OUTPUT_2                = PIN_NONE;
  const uint8_t OUTPUT_3                = PIN_NONE;
  const uint8_t OUTPUT_4                = PIN_NONE;
  const uint8_t OUTPUT_5                = PIN_NONE;
  const uint8_t OUTPUT_6                = PIN_NONE;
  const uint8_t OUTPUT_7                = PIN_NONE;
  const uint8_t OUTPUT_8                = PIN_NONE;
  //Other IO pins
  const uint8_t LED_ON_BOARD            = PIN_NONE;
  const uint8_t I2C_SDA                 = PIN_NONE;
  const uint8_t I2C_SCL                 = PIN_NONE;
  const uint8_t SERIAL_PORT_1_RX        = PIN_NONE;
  const uint8_t SERIAL_PORT_1_TX        = PIN_NONE;
  const uint8_t SERIAL_PORT_2_RX        = PIN_NONE;
  const uint8_t SERIAL_PORT_2_TX        = PIN_NONE;
  const uint8_t LED_EXTERNAL            = PIN_NONE;
  const uint8_t BATTERY_ADC             = PIN_NONE;
  //Options
  const bool SINK_ONBOARD_LED           = false;  //Set true to sink onboard LED, false to source onboard LED. 
  const bool HAS_NEOPIXEL               = false;  //When using a board with a Neopixel i.e. WS2812 or equivalent.
  const bool SWAP_NEOPIXEL_RGB_TO_GRB   = false;  //If your neopixel ordering is green-red-blue then set this to true.
  const bool HAS_OCTAL_PSRAM            = false;  //Set true if module has octal flash or PSRAM which use GPIO33-37
};


/**
* @brief  Checks a pin is PIN_NONE or a GPIO that the ESP32S3 can use for IO.
* @note   Not usable: GPIO19/20 (USB, used for the serial monitor), GPIO22-25 (do not exist),
*         GPIO26-32 (SPI flash), and GPIO33-37 on modules with octal flash or PSRAM (e.g. XIAO).
* @return true if the pin can be used, false otherwise.
*/
static constexpr bool isUsablePin(const uint8_t pin, const bool hasOctalPsram)
{
  const bool isOctalPin = (pin >= 33U) && (pin <= 37U);

  return (pin == PIN_NONE) || (pin <= 18U) || (pin == 21U) || (isOctalPin && !hasOctalPsram)
    || ((pin >= 38U) && (pin <= 48U));
}


/**
* @brief  Checks every pin of a board is usable and the battery pin is an ADC pin (GPIO1-20).
* @return true if the board definition is valid, false otherwise.
*/
static constexpr bool boardIsValid(const Board& board)
{
  const uint8_t pins[] =
  {
    board.OUTPUT_1, board.OUTPUT_2, board.OUTPUT_3, board.OUTPUT_4,
    board.OUTPUT_5, board.OUTPUT_6, board.OUTPUT_7, board.OUTPUT_8,
    board.LED_ON_BOARD, board.I2C_SDA, board.I2C_SCL,
    board.SERIAL_PORT_1_RX, board.SERIAL_PORT_1_TX,
    board.SERIAL_PORT_2_RX, board.SERIAL_PORT_2_TX,
    board.LED_EXTERNAL, board.BATTERY_ADC
  };

  for (const uint8_t pin : pins)
  {
    if (!isUsablePin(pin, board.HAS_OCTAL_PSRAM))
    {
      return false;
    }
  }
  return (board.BATTERY_ADC == PIN_NONE) || ((board.BATTERY_ADC >= 1U) && (board.BATTERY_ADC <= 20U));
}  


  /**
  * @brief Structure representing the standard IO map for ESP32S3-XIAO by Seed Studio.
  * @note Insufficient pins for GPS. GPIO10-13 reach only the J3 connector.
  *       D6 (GPIO43) is the UART TX pad, used here for the external LED, so CRSF telemetry is
  *       not available unless SERIAL_PORT_1_TX is set to 43U and USE_EXTERNAL_LED is false.
  */
  static constexpr Board XIAO = 
  {
    .NAME               = "XIAO",
    //LEDC channel pins used for servos/motors.
    .OUTPUT_1           = 1U, //GPIO1 = D0
    .OUTPUT_2           = 2U, //GPIO2 = D1
    .OUTPUT_3           = 3U, //GPIO3 = D2
    .OUTPUT_4           = 4U, //GPIO4 = D3
    .OUTPUT_5           = 7U, //GPIO7 = D8
    .OUTPUT_6           = 8U, //GPIO8 = D9
    .OUTPUT_7           = PIN_NONE, //GPI10 = On J3 connector
    .OUTPUT_8           = PIN_NONE, //GPI11 = On J3 connector
    //Other IO pins
    .LED_ON_BOARD       = 21U,//GPIO21
    .I2C_SDA            = 5U, //GPIO5 = D4
    .I2C_SCL            = 6U, //GPIO6 = D5
    .SERIAL_PORT_1_RX   = 44U,//GPIO44 = D7
    .SERIAL_PORT_1_TX   = PIN_NONE, //D6 (GPIO43) used for LED_EXTERNAL. See note above.
    .SERIAL_PORT_2_RX   = PIN_NONE, //GPIO11 = On J3 connector
    .SERIAL_PORT_2_TX   = PIN_NONE, //GPIO12 = On J3 connector
    .LED_EXTERNAL       = 43U, //GPIO43 = D6
    .BATTERY_ADC        = 9U, //GPIO9 = D10
    //Options
    .SINK_ONBOARD_LED         = true,   //Set true to sink onboard LED, false to source onboard LED. 
    .HAS_NEOPIXEL             = false,  //When using a board with a Neopixel i.e. WS2812 or equivalent.
    .SWAP_NEOPIXEL_RGB_TO_GRB = false,  //If your neopixel ordering is green-red-blue then set this to true.
    .HAS_OCTAL_PSRAM          = true,   //ESP32-S3R8: octal PSRAM uses GPIO33-37.
  };


  /**
  * @brief Structure representing the standard IO map for ESP32S3-ZERO by Waveshare.
  */
  static constexpr Board ZERO = 
  {
    .NAME               = "ZERO",
    //LEDC channel pins used for servos/motors.
    .OUTPUT_1           = 1U,   //GPIO1 
    .OUTPUT_2           = 2U,   //GPIO2
    .OUTPUT_3           = 3U,   //GPIO3
    .OUTPUT_4           = 4U,   //GPIO4
    .OUTPUT_5           = 5U,   //GPIO5
    .OUTPUT_6           = 6U,   //GPIO6
    .OUTPUT_7           = 7U,   //GPIO7
    .OUTPUT_8           = 8U,   //GPIO8
    //Other IO pins
    .LED_ON_BOARD       = 21U,  //GPIO21
    .I2C_SDA            = 9U,   //GPIO9
    .I2C_SCL            = 10U,  //GPIO10
    .SERIAL_PORT_1_RX   = 44U,  //GPIO44
    .SERIAL_PORT_1_TX   = 43U,  //GPIO43
    .SERIAL_PORT_2_RX   = 11U,  //GPIO11
    .SERIAL_PORT_2_TX   = 12U,  //GPIO12
    .LED_EXTERNAL       = 14U,  //GPIO14
    .BATTERY_ADC        = 13U,  //GPIO13
    //GPIO 14, 15, 16, 17, 18, 38, 39, 40, 41, 42, 45 spare
    //Options
    .SINK_ONBOARD_LED         = false,  //Set true to sink onboard LED, false to source onboard LED. 
    .HAS_NEOPIXEL             = true,   //When using a board with a Neopixel i.e. WS2812 or equivalent.
    .SWAP_NEOPIXEL_RGB_TO_GRB = true,   //If your neopixel ordering is green-red-blue then set this to true.
  };


  /**
  * @brief Structure representing the standard IO map for ESP32S3-TINY by Waveshare.
  */
  static constexpr Board TINY = 
  {
    .NAME               = "TINY",
    //LEDC channel pins used for servos/motors.
    .OUTPUT_1           = 1U,   //GPIO1 
    .OUTPUT_2           = 2U,   //GPIO2
    .OUTPUT_3           = 3U,   //GPIO3
    .OUTPUT_4           = 4U,   //GPIO4
    .OUTPUT_5           = 5U,   //GPIO5
    .OUTPUT_6           = 6U,   //GPIO6
    .OUTPUT_7           = 7U,   //GPIO7
    .OUTPUT_8           = 8U,   //GPIO8
    //Other IO pins
    .LED_ON_BOARD       = 38U,  //GPIO38
    .I2C_SDA            = 18U,  //GPIO18
    .I2C_SCL            = 17U,  //GPIO17
    .SERIAL_PORT_1_RX   = 44U,  //GPIO44
    .SERIAL_PORT_1_TX   = 43U,  //GPIO43
    .SERIAL_PORT_2_RX   = 11U,  //GPIO11
    .SERIAL_PORT_2_TX   = 12U,  //GPIO12
    .LED_EXTERNAL       = 14U,  //GPIO14
    .BATTERY_ADC        = 13U,  //GPIO13
    //GPIO 9, 10, 15, 16, 21, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 45, 47, 48 spare
    //Options
    .SINK_ONBOARD_LED         = false,  //Set true to sink onboard LED, false to source onboard LED. 
    .HAS_NEOPIXEL             = true,   //When using a board with a Neopixel i.e. WS2812 or equivalent.
    .SWAP_NEOPIXEL_RGB_TO_GRB = true,   //If your neopixel ordering is green-red-blue then set this to true.
  };

/**
* @brief Structure representing the standard IO map for the Waveshare module carrier board by Cyberslug.
*        Rev 0.0 is currently under test
*/
static constexpr Board WSMC = 
{
  .NAME               = "WSMC",
  //LEDC channel pins used for servos/motors.
  .OUTPUT_1           = 1U,   //GPIO1 
  .OUTPUT_2           = 2U,   //GPIO2
  .OUTPUT_3           = 3U,   //GPIO3
  .OUTPUT_4           = 4U,   //GPIO4
  .OUTPUT_5           = 5U,   //GPIO5
  .OUTPUT_6           = 6U,   //GPIO6
  .OUTPUT_7           = 7U,   //GPIO07
  .OUTPUT_8           = 8U,   //GPIO08
  //Other IO pins
  .LED_ON_BOARD       = 21U,  //GPIO21
  .I2C_SDA            = 9U,   //GPIO09
  .I2C_SCL            = 10U,  //GPIO10
  .SERIAL_PORT_1_RX   = 44U,  //GPIO44
  .SERIAL_PORT_1_TX   = 43U,  //GPIO43
  .SERIAL_PORT_2_RX   = 11U,  //GPIO11
  .SERIAL_PORT_2_TX   = 12U,  //GPIO12
  .LED_EXTERNAL       = PIN_NONE,
  .BATTERY_ADC        = 13U,  //GPIO13
  //GPIO 15, 17, 18, 38, 39, 40, 41, 42, 45 spare
  //Options
  .SINK_ONBOARD_LED         = false,  //Set true to sink onboard LED, false to source onboard LED. 
  .HAS_NEOPIXEL             = true,   //When using a board with a Neopixel i.e. WS2812 or equivalent.
  .SWAP_NEOPIXEL_RGB_TO_GRB = true,  //If your neopixel ordering is green-red-blue then set this to true.
};

static_assert(boardIsValid(XIAO), "Board Error: XIAO uses an unusable GPIO or BATTERY_ADC is not an ADC pin.");
static_assert(boardIsValid(ZERO), "Board Error: ZERO uses an unusable GPIO or BATTERY_ADC is not an ADC pin.");
static_assert(boardIsValid(TINY), "Board Error: TINY uses an unusable GPIO or BATTERY_ADC is not an ADC pin.");
static_assert(boardIsValid(WSMC), "Board Error: WSMC uses an unusable GPIO or BATTERY_ADC is not an ADC pin.");
}//Namespace BoardConfig end.
