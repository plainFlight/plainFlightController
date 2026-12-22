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
* @file   DemandProcessor.hpp
* @brief  This class handles RC commands and makes them into meaningful control demands.
*/
#pragma once

#include <cstdint>
#include <Arduino.h>
#include "Utilities.hpp"
#include "RxBase.hpp"
#include "TelemetryManager.hpp"
#include "ReceiverBearer.hpp"  // instantiates receiver and telemetry bearers
#include "Config.hpp"
#include "Configurator.hpp"
#include "FileSystem.hpp"


/**
* @class  DemandProcessor
* @note   Inherits Utilities class.
*/

class DemandProcessor : public Utilities
{
public:
  enum class FlightState : uint8_t
  {
    //Note: Changing the order of these will have bad consequences
    PASS_THROUGH = 0U,
    RATE,
    SELF_LEVELLED,
    ACRO_TRAINER,
    PROP_HANG,
    WAITING_TO_DISARM,
    AP_WIFI,
    FAULTED,
    CALIBRATE,
    DISARMED,
    FAILSAFE,
    AUTO_LAUNCH,
  };

  struct Demands
  {
    int32_t pitch;
    int32_t roll;
    int32_t yaw;
    int32_t throttle;
    int32_t flaps;
    bool armed;
    bool headingHold;
    bool propHang;
    bool autoLaunch;
  };

  //Constants
  static constexpr Demands DEFAULT_DEMANDS = {
      //Used to force outputs to known states
      RxBase::MID_NORMALISED,   //pitch
      RxBase::MID_NORMALISED,   //Roll
      RxBase::MID_NORMALISED,   //Yaw
      RxBase::MIN_NORMALISED,   //Throttle
      RxBase::MIN_NORMALISED,   //Flaps
      false,                    //Armed
      false,                    //Heading Hold
      false,                    //Prop Hang
  };

  DemandProcessor();
  ~DemandProcessor();
  void begin();
  void process(FlightState* const flightState,
                FlightState* const lastFlightState,
                FileSystem::Rates const * const rates,
                FileSystem::MaxAngle const * const maxAngle,
                FileSystem::AutoLaunch const * const autoLaunchConfig);
  bool inFailsafeState();
  bool inNeedToDisarmState();
  FlightState getOperatingMode();
  FlightState getDemandedFlightModeFixedWing();
  FlightState getDemandedFlightModeMultiCopter();
  bool isArmed() const;
  bool throttleIsHigh() const;
  bool headingHoldActive() const;
  bool propHangActive() const;

  /**
  * @brief  Returns the telemetry interface if the active receiver supports it.
  * @return Pointer to ITelemetry implementation, or nullptr.
  */
  ITelemetry* getTelemetry() const { return m_telemetry; };

  Demands const * const getDemands() const {return &m_demand;};
  RxBase::RxPacket const * const getNormalisedRcData() const {return &m_normalisedData;};

  /**
  * @brief  Reports whether the last call to process() took in a new receiver packet.
  * @return true if a new receiver packet was processed, false otherwise.
  */
  bool hasNewRxPacket() const {return m_newRxPacket;};

  /**
  * @brief  Read-only access to the active receiver, e.g. for link quality.
  * @return Pointer to the active receiver.
  */
  RxBase const * getReceiver() const {return radioCtrl;};

private:
  static constexpr uint32_t EXIT_AUTO_LAUNCH_VALUE = 1500U; //Centi degrees - TX stick deflection to force exit auto launch sequence.

  void decodeOperatingMode(FlightState* const flightState, FlightState* const lastFlightState, FileSystem::AutoLaunch const * const autoLaunchConfig);
  void decodeStickPositions(FlightState const* const flightState, FileSystem::Rates const* const rates, FileSystem::MaxAngle const* const maxAngle);
  bool wifiApDemanded();

  //Variables
  RxBase::RxPacket m_normalisedData = {0};
  Demands m_demand = DEFAULT_DEMANDS;
  bool m_throttleHigh = false;
  bool m_newRxPacket = false;

  //Objects
  RxBase* radioCtrl = nullptr;
  ITelemetry* m_telemetry = nullptr;
  CTimer autoLaunchTimer = CTimer(0U);
};
