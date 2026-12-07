/*
* Original File Author: D. Gamble (Github: Cyberslug)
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
* @file   Settings.hpp
* @brief  Describes one setting held in the settings file, and the unit conversion and range checks applied to it.
*/
#pragma once

#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <cstdlib>

namespace Settings
{
  /**
  * @brief  Version of the settings file layout, written to the file as "Schema".
  * @note   Increase it only when an existing key is renamed or removed, or when its units or scale change.
  *         Adding a key does not need a new version.
  *         A file with no "Schema" key is schema 0, which has the same keys and units as schema 1.
  */
  static constexpr uint32_t SCHEMA = 1U;

  /**
  * @brief  The groups of settings, each shown on the web page as one fieldset with its own Save button.
  * @note   The ordering of Group must match that of the 'GroupInfo GROUPS[]' in HTML.hpp.
  */
  enum class Group : uint32_t
  {
    PITCH = 0U,
    ROLL,
    YAW,
    TPA,
    RATES,
    MAX_ANGLES,
    LEVEL_TRIMS,
    SERVO_TRIMS,
    BATTERY,
    LAUNCH,
    COUNT     //Number of groups, not a group
  };

  /**
  * @brief  Where a setting is stored: a whole number or a decimal. Exactly one of the pointers is set.
  * @note   There is no default constructor, so a table row left out of an initialiser fails to compile.
  */
  struct Storage
  {
    /**
    * @brief  Stores the setting as an unsigned whole number.
    * @param  value  Where the whole number is held.
    */
    constexpr Storage(uint32_t* const value) : uintValue(value), intValue(nullptr), floatValue(nullptr) {}

    /**
    * @brief  Stores the setting as a signed whole number.
    * @param  value  Where the whole number is held.
    */
    constexpr Storage(int32_t* const value) : uintValue(nullptr), intValue(value), floatValue(nullptr) {}

    /**
    * @brief  Stores the setting as a decimal.
    * @param  value  Where the decimal is held.
    */
    constexpr Storage(float* const value) : uintValue(nullptr), intValue(nullptr), floatValue(value) {}

    uint32_t* const uintValue;
    int32_t* const intValue;
    float* const floatValue;
  };

  /**
  * @brief  One setting. Default and limits are in the units shown on the web page.
  * @note   Stored value = shown value x scale.
  */
  struct Row
  {
    const char* key;      //Key in the settings file, and the name of its field on the web page
    const char* label;    //Text shown next to the field on the web page
    Group group;
    Storage storage;
    float defaultValue;
    float min;
    float max;
    int32_t decimals;     //Decimal places shown on the web page. The step of the + and - buttons is 1 in the last place
    int32_t scale;
  };

  /**
  * @brief  Converts a shown value to a stored unsigned whole number, rounded to the nearest.
  * @note   Without rounding 0.29 x 100 would truncate to 28.
  * @param  shown  Value in the units shown on the web page.
  * @param  scale  Multiplier from shown units to stored units.
  * @return Stored value, shown x scale rounded to the nearest whole number.
  */
  inline uint32_t toStoredUint(const float shown, const int32_t scale)
  {
    return static_cast<uint32_t>(std::lround(shown * static_cast<float>(scale)));
  }

  /**
  * @brief  Converts a shown value to a stored signed whole number, rounded to the nearest.
  * @note   Without rounding 0.29 x 100 would truncate to 28.
  * @param  shown  Value in the units shown on the web page.
  * @param  scale  Multiplier from shown units to stored units.
  * @return Stored value, shown x scale rounded to the nearest whole number.
  */
  inline int32_t toStoredInt(const float shown, const int32_t scale)
  {
    return static_cast<int32_t>(std::lround(shown * static_cast<float>(scale)));
  }

  /**
  * @brief  Converts a shown value to a stored decimal.
  * @param  shown  Value in the units shown on the web page.
  * @param  scale  Multiplier from shown units to stored units.
  * @return Stored value, shown x scale.
  */
  inline float toStoredFloat(const float shown, const int32_t scale)
  {
    return shown * static_cast<float>(scale);
  }

  /**
  * @brief  Converts a stored value to the units shown on the web page.
  * @param  storage  Where the value is stored.
  * @param  scale    Multiplier from shown units to stored units.
  * @return Shown value, stored / scale.
  */
  inline float toShown(const Storage& storage, const int32_t scale)
  {
    //const float stored = (nullptr != storage.intValue) ? static_cast<float>(*storage.intValue) : *storage.floatValue;

    float stored;

    if (nullptr != storage.uintValue)
    {
      stored = static_cast<float>(*storage.uintValue);
    }
    else if (nullptr != storage.intValue)
    {
      stored = static_cast<float>(*storage.intValue);
    }
    else
    {
      stored = *storage.floatValue;
    }

    return stored / static_cast<float>(scale);
  }

  /**
  * @brief  The step of the + and - buttons on the web page, 1 in the last decimal place shown.
  * @param  decimals  Decimal places shown.
  * @return 1 for 0 decimals, 0.1 for 1 decimal and so on.
  */
  inline float stepOf(const int32_t decimals)
  {
    float step = 1.0f;
    for (int32_t i = 0; i < decimals; i++)
    {
      step /= 10.0f;
    }
    return step;
  }

  /**
  * @brief  Reads a number sent from the web page.
  * @param  text   Text received.
  * @param  value  Receives the number when the text is valid. Unchanged otherwise.
  * @return true when the whole text is a finite number, false otherwise.
  * @note   strtof() accepts "nan" and "inf", so a result that is not finite is treated as text that is not a number.
  */
  inline bool parseValue(const char* const text, float* const value)
  {
    char* end = nullptr;
    const float parsed = std::strtof(text, &end);
    const bool ok = (end != text) && ('\0' == *end) && std::isfinite(parsed);

    if (ok)
    {
      *value = parsed;
    }
    return ok;
  }

  /**
  * @brief  True when min <= value <= max.
  * @param  value  Value to check.
  * @param  min    Lowest allowed value.
  * @param  max    Highest allowed value.
  * @return true if value is within min and max inclusive, false otherwise.
  */
  inline bool isInRange(const uint32_t value, const uint32_t min, const uint32_t max)
  {
    return (value >= min) && (value <= max);
  }

  /**
  * @brief  True when min <= value <= max.
  * @param  value  Value to check.
  * @param  min    Lowest allowed value.
  * @param  max    Highest allowed value.
  * @return true if value is within min and max inclusive, false otherwise.
  */
  inline bool isInRange(const int32_t value, const int32_t min, const int32_t max)
  {
    return (value >= min) && (value <= max);
  }

  /**
  * @brief  True when min <= value <= max.
  * @note   False for NaN, as every comparison with NaN is false.
  * @param  value  Value to check.
  * @param  min    Lowest allowed value.
  * @param  max    Highest allowed value.
  * @return true if value is within min and max inclusive, false otherwise.
  */
  inline bool isInRange(const float value, const float min, const float max)
  {
    return (value >= min) && (value <= max);
  }

  /**
  * @brief  Writes the board's unique name, the short board name and the last 3 bytes of the factory MAC, e.g. "XIAO-3F2A1C".
  * @param  name        Buffer for the name.
  * @param  size        Size of the buffer.
  * @param  shortName   Short board name.
  * @param  factoryMac  Factory MAC as returned by ESP.getEfuseMac(). Its first byte is the low-order byte.
  * @note   The first 3 bytes of a MAC identify the vendor, so only the last 3 differ between boards.
  */
  inline void makeBoardName(char* const name, const size_t size, const char* const shortName, const uint64_t factoryMac)
  {
    const unsigned int mac3 = static_cast<unsigned int>((factoryMac >> 24) & 0xFFU);
    const unsigned int mac4 = static_cast<unsigned int>((factoryMac >> 32) & 0xFFU);
    const unsigned int mac5 = static_cast<unsigned int>((factoryMac >> 40) & 0xFFU);

    (void)snprintf(name, size, "%s-%02X%02X%02X", shortName, mac3, mac4, mac5);
  }
}
