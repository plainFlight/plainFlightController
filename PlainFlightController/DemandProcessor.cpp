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
* @file   DemandProcessor.cpp
* @brief  This class handles RC commands and makes them into meaningful control demands.
*/

#include "DemandProcessor.hpp"
#include "InternalConfig.hpp"


/**
* @brief    DemandProcessor constructor   
*/
DemandProcessor::DemandProcessor()
{
  // Instantiation code receiver protocols
  ReceiverBearer::create(&radioCtrl, &m_telemetry);
}


/**
* @brief    DemandProcessor destructor   
*/
DemandProcessor::~DemandProcessor()
{
  delete radioCtrl;
  radioCtrl = nullptr;
}


/**
* @brief    Initialise class objects and data that cannot be done at instantiation.
*/
void
DemandProcessor::begin()
{
  radioCtrl->begin();
  m_normalisedData = radioCtrl->getData();  // Copy across initial data state i.e. failsafe flag state
}

/**
* @brief    Processes RC data to determine operating mode and any drive demands.
* @param    flightState   Pointer to the current flight state.
* @param    lastFlightState   Pointer to the previous flight state.
* @param    rates Pass pointer for the saved rates
* @param    maxAngle Pass pointer for the saved max angles
* @param    autoLaunchConfig  Pass pointer for parameters used by auto launch.
*/
void
DemandProcessor::process(FlightState* const flightState,
                         FlightState* const lastFlightState,
                         FileSystem::Rates const * const rates,
                         FileSystem::MaxAngle const * const maxAngle,
                         FileSystem::AutoLaunch const * const autoLaunchConfig)
{
  m_newRxPacket = radioCtrl->getDemands();

  if (m_newRxPacket)  //Rx processing
  {
    //New Rx packet received so process it
    m_normalisedData = radioCtrl->getData();
    decodeOperatingMode(flightState, lastFlightState, autoLaunchConfig);
    decodeStickPositions(flightState, rates, maxAngle);
  }
  else
  {
    decodeOperatingMode(flightState, lastFlightState, autoLaunchConfig);
  }
}


/**
* @brief    Decode transmitter stick positions into meaningful demands.
* @param    flightState   Pointer to the current flight state.
*/
void
DemandProcessor::decodeStickPositions(FlightState const* const flightState, FileSystem::Rates const* const rates, FileSystem::MaxAngle const* const maxAngle)
{
  //Normalise stick commands to signed values that we can work with
  m_demand.pitch = radioCtrl->getChannel<RcChannelName::PITCH>(m_normalisedData);

  if (Config::TX_DEADBAND_NORM > abs(m_demand.pitch))
  {
    m_demand.pitch = 0;
  }

  m_demand.roll = radioCtrl->getChannel<RcChannelName::ROLL>(m_normalisedData);

  if (Config::TX_DEADBAND_NORM > abs(m_demand.roll))
  {
    m_demand.roll = 0;
  }

  m_demand.yaw = radioCtrl->getChannel<RcChannelName::YAW>(m_normalisedData);

  if (Config::TX_DEADBAND_NORM > abs(m_demand.yaw))
  {
    m_demand.yaw = 0;
  }

  m_demand.throttle = radioCtrl->getChannel<RcChannelName::THROTTLE>(m_normalisedData);
  
  if constexpr (Config::USE_FLAPS)
  {
    m_demand.flaps = radioCtrl->getChannel<Config::FLAPS_CHANNEL>(m_normalisedData);
  }

  switch (*flightState)
  {
  case FlightState::ACRO_TRAINER:
    //Acro trainer uses degrees per sec, when levelling the angle demands are zero.
    //Intentional fall through
  case FlightState::RATE:
    //Map control inputs to degrees per second.
    m_demand.pitch = map32(m_demand.pitch, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -rates->pitch, rates->pitch);
    m_demand.roll = map32(m_demand.roll, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -rates->roll, rates->roll);
    m_demand.yaw = map32(m_demand.yaw, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -rates->yaw, rates->yaw);
    break;

  case FlightState::SELF_LEVELLED://Fall through
  case FlightState::AUTO_LAUNCH:
    //Map control inputs to degrees.
    m_demand.pitch = map32(m_demand.pitch, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -maxAngle->pitch, maxAngle->pitch);
    m_demand.roll = map32(m_demand.roll, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -maxAngle->roll, maxAngle->roll);
    //Yaw still works in degrees per second.
    m_demand.yaw = map32(m_demand.yaw, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -rates->yaw, rates->yaw);
    break;

  case FlightState::PROP_HANG:
    //Map control inputs to degrees.
    m_demand.pitch = map32(m_demand.pitch, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -maxAngle->pitch, maxAngle->pitch);
    if constexpr (Config::PROP_HANG_TAIL_SITTER_MODE)
    {
      //Roll works in rate mode
      m_demand.roll = map32(m_demand.roll, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -maxAngle->roll, maxAngle->roll);
      //Yaw set to max roll angle
      m_demand.yaw = map32(m_demand.yaw, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -rates->roll, rates->roll);
    }
    else
    {
      //Roll works in rate mode
      m_demand.roll = map32(m_demand.roll, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -rates->roll, rates->roll);
      //Yaw set to max roll angle
      m_demand.yaw = map32(m_demand.yaw, RxBase::MIN_NORMALISED, RxBase::MAX_NORMALISED, -maxAngle->roll, maxAngle->roll);
    }
    break;

  case FlightState::FAILSAFE:
    m_demand = DEFAULT_DEMANDS;
    break;

  default:
    //Assume pass through for all other states.
    break;
  }
}


/**
* @brief  Determines what state the radio control system is in  
* @param    flightState   Pointer to the current flight state.
* @param    lastFlightState   Pointer to the previous flight state.
* @param    autoLaunchConfig
*/
void
DemandProcessor::decodeOperatingMode(FlightState* const flightState, FlightState* const lastFlightState, FileSystem::AutoLaunch const * const autoLaunchConfig)
{
  FlightState demandedFlightState = *flightState;
  m_demand.armed = RxBase::isSwitchHigh(radioCtrl->getChannel<Config::ARM_CHANNEL>(m_normalisedData));
  m_throttleHigh = (RxBase::LOW_THROTTLE_NORM < radioCtrl->getChannel<RcChannelName::THROTTLE>(m_normalisedData));
  // Check headinHold and propHang each pass to ensure state is correctly reflected when disarmed
  if constexpr(Config::USE_HEADING_HOLD)
  {
    m_demand.headingHold = RxBase::isSwitchHigh(radioCtrl->getChannel<Config::HEADING_HOLD_CHANNEL>(m_normalisedData));
  }

  if constexpr(Config::USE_PROP_HANG_MODE)
  {
    m_demand.propHang = RxBase::isSwitchHigh(radioCtrl->getChannel<Config::PROP_HANG_CHANNEL>(m_normalisedData));
  }

  if constexpr(Config::USE_AUTO_LAUNCH)
  {
    m_demand.autoLaunch = RxBase::isSwitchHigh(radioCtrl->getChannel<Config::AUTO_LAUNCH>(m_normalisedData));
  }

  if ((FlightState::CALIBRATE == demandedFlightState) || (FlightState::FAULTED == demandedFlightState))
  {
    ; //Let calibration complete, or maintain the faulted state
  }
  else if (radioCtrl->hasLostCommunications() || m_normalisedData.failsafe)
  {
    demandedFlightState = FlightState::FAILSAFE;
  }
  else if (((FlightState::FAILSAFE == *lastFlightState)
          || (FlightState::CALIBRATE == *lastFlightState) 
          || (FlightState::WAITING_TO_DISARM == *flightState))
           && m_demand.armed)
  {
    //Failsafe set, or no longer set but Tx armed when exiting failsafe
    demandedFlightState = FlightState::WAITING_TO_DISARM;
  }
  else if (m_demand.armed && m_demand.autoLaunch && (FlightState::DISARMED == *lastFlightState))
  {
    //Auto launch start
    //Note: Auto launch is allowed to start if the throttle is high.
    const uint64_t autoLaunchTotalDuration = static_cast<uint64_t>(autoLaunchConfig->idleUpDuration + autoLaunchConfig->throttleUpDuration + autoLaunchConfig->climbDuration);
    autoLaunchTimer.set(autoLaunchTotalDuration);
    demandedFlightState = FlightState::AUTO_LAUNCH;
  }
  else if (m_demand.armed && m_demand.autoLaunch && (FlightState::AUTO_LAUNCH == *flightState))
  {
    //Doing auto launch
    //Note: Auto launch is allowed to start if the throttle is high.
    if ((CTimer::State::EXPIRED == autoLaunchTimer.getState())        //Timer has expired
      || (abs(m_demand.pitch) > EXIT_AUTO_LAUNCH_VALUE) || (abs(m_demand.roll) > EXIT_AUTO_LAUNCH_VALUE))     //pitch roll sticks were moved
    {
      //Launch timer has expired so determine what mode to enter on leaving auto launch.
      if constexpr(InternalConfig::MODEL_IS_FIXED_WING)
      {
        demandedFlightState = getDemandedFlightModeFixedWing();
      }
      else
      {
        demandedFlightState = getDemandedFlightModeMultiCopter();
      }
    }
    else
    {
      demandedFlightState = FlightState::AUTO_LAUNCH;
    }

  }
  else if (m_demand.armed)
  {
    DemandProcessor::FlightState demandedFlightMode;

    if constexpr(InternalConfig::MODEL_IS_FIXED_WING)
    {
      demandedFlightMode = getDemandedFlightModeFixedWing();
    }
    else
    {
      demandedFlightMode = getDemandedFlightModeMultiCopter();
    }

    //If throttle is high and last state not a normal flight mode then wait to disarm, otherwise allow demanded flight state
    demandedFlightState = (m_throttleHigh 
                          && (*lastFlightState > FlightState::PROP_HANG) 
                          && (FlightState::AUTO_LAUNCH != *lastFlightState)) 
                          ? FlightState::WAITING_TO_DISARM : demandedFlightMode;
  }
  else if (wifiApDemanded() && ((!m_demand.autoLaunch) || (m_demand.autoLaunch && (FlightState::AP_WIFI == demandedFlightState))))
  {
    //Only enter WiFi if auto launch is not set, unless auto launch was set after wifi entered.
    demandedFlightState = FlightState::AP_WIFI;
  }
  else if (FlightState::AP_WIFI == demandedFlightState)
  {
    //Wifi no longer demanded so reset processor to force clean start and file read.
    ESP.restart();
  }
  else
  {
    if (FlightState::DISARMED != *flightState)
    {
      demandedFlightState = FlightState::DISARMED;
    }
  }

  if (*flightState != demandedFlightState)
  {
    *lastFlightState = *flightState;
    *flightState = demandedFlightState;
  }
}


/**
* @brief  Determines if the throttle is not low.  
* @return True when throttle is high.
*/
bool
DemandProcessor::throttleIsHigh() const
{
  return m_throttleHigh;
}


/**
* @brief  Determines if wifi configurator mode is being demanded 
* @return True when disamred and throttle is high.
*/
bool
DemandProcessor::wifiApDemanded()
{
  return ((!m_demand.armed) && RxBase::isSwitchHigh(radioCtrl->getChannel<RcChannelName::THROTTLE>(m_normalisedData)));
}


/**
* @brief    Indicates the RC demanded state of the arming switch.
* @return   True when Tx is armed.
*/
bool
DemandProcessor::isArmed() const
{
  return m_demand.armed;
}


/**
* @brief    Determines the RC demanded flight mode for fixed wing aircraft.  
* @return   FlightState   The demanded flight state.
*/
DemandProcessor::FlightState
DemandProcessor::getDemandedFlightModeFixedWing()
{
  if constexpr(Config::USE_PROP_HANG_MODE)
  {
    if (m_demand.propHang)
    {
      return FlightState::PROP_HANG;
    }
  }

  const RxBase::SwitchPosition modeSwitchPosition = RxBase::getSwitch3Position(radioCtrl->getChannel<Config::MODE_CHANNEL>(m_normalisedData));

  switch (modeSwitchPosition)
  {
  case RxBase::SwitchPosition::SW_HIGH:
  {
    if constexpr (Config::USE_ACRO_TRAINER)
    {
      return FlightState::ACRO_TRAINER;
    }
    else
    {
      return FlightState::SELF_LEVELLED;
    }
  }
  break;

  case RxBase::SwitchPosition::SW_MID:
    return FlightState::RATE;
    break;

  default:  //Intentional fall through
  case RxBase::SwitchPosition::SW_LOW:
    return FlightState::PASS_THROUGH;
    break;
  }
}


/**
* @brief    Determines the RC demanded flight mode for multicopter aircraft.  
* @return   FlightState   The demanded flight state.
*/
DemandProcessor::FlightState
DemandProcessor::getDemandedFlightModeMultiCopter()
{
  RxBase::SwitchPosition switchPosition = RxBase::getSwitch3Position(radioCtrl->getChannel<Config::MODE_CHANNEL>(m_normalisedData));

  switch (switchPosition)
  {
  case RxBase::SwitchPosition::SW_HIGH:
    return FlightState::SELF_LEVELLED;
    break;

  case RxBase::SwitchPosition::SW_MID:
    return FlightState::ACRO_TRAINER;
    break;

  default:  //Intentional fall through
  case RxBase::SwitchPosition::SW_LOW:
    return FlightState::RATE;
    break;
  }
}


/**
* @brief    Gets the heading hold demand.    
* @return   True when switch is high.
*/
bool
DemandProcessor::headingHoldActive() const
{
  return m_demand.headingHold;
}


/**
* @brief    Gets the prop hanging mode demand.    
* @return   True when switch is high.
*/
bool
DemandProcessor::propHangActive() const
{
  return m_demand.propHang;
}


/**
* @brief    Indicates the failsafe state.    
* @return   Returns true if Rx has entered failsafe
*/
bool
DemandProcessor::inFailsafeState()
{
  return m_normalisedData.failsafe;
}
