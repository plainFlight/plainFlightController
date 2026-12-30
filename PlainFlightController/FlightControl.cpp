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
* @file   FlightControl.cpp
* @brief  This class contains methods to operate the flight controller.
*/

#include "FlightControl.hpp"
#include "InternalConfig.hpp"
#include "Monitor.hpp"


static constexpr uint32_t WARM_START_MARKER = 0x57524D53U;   //A value unlikely to be found in memory at power-up
RTC_NOINIT_ATTR static uint32_t warmStartMarker;             //Kept through a restart, random after a power-up

/**
* @brief  Detects whether the board has just been powered up.
* @return True after a power-up, false after a restart (software, watchdog or panic).
* @note   Sets the marker, so it must be called only once per boot.
*/
static bool isColdStart()
{
  const bool cold = (WARM_START_MARKER != warmStartMarker);
  warmStartMarker = WARM_START_MARKER;
  return cold;
}


/**
* @brief  Starts the flight control process  
*/
void
FlightControl::begin()
{
  modelConfig();

  Serial.begin(InternalConfig::USB_BAUD);
  if (Serial)
  {
    delay(3000);  //Need to wait by this magic number or some console data will be lost while PC is connecting.
    Serial.print("PlainFlightController: ");
    Serial.println(InternalConfig::SOFTWARE_VERSION);
  }

  myModel->begin(); //Sets the models servo/pass-through outputs, motor outputs stay silent until startMotors()

  if (!config.begin())
  {
    Serial.println("Config not ok! rebooting...");
    delay(3000);
    ESP.restart();
  }

  //Only at power-up: after a restart the ESCs are already powered and armed, so full throttle would spin the motors.
  const bool calibrateEsc = isColdStart() && config.consumeEscCalibrationRequest();

  if (calibrateEsc)
  {
    if constexpr(Config::ESP32S3.HAS_NEOPIXEL)
    {
      statusLedNeopixel.setSolid(LedSequences::RED);
    }
    else
    {
      statusLed.setSolid(LedSequences::RED);
    }

    if constexpr(Config::USE_EXTERNAL_LED)
    {
      externLed.setSolid(LedSequences::RED);
    }
  }

  myModel->startMotors(calibrateEsc);

  if constexpr(Config::ESP32S3.HAS_NEOPIXEL)
  {
    statusLedNeopixel.begin();
  }
  else
  {
    statusLed.begin();
  }

  if constexpr(Config::USE_EXTERNAL_LED)
  {
    externLed.begin();
  }

  imu.begin();
  imu.setMadgwickWeighting(IMU::MADGWICK_WARM_UP_WEIGHTING);
  imuData = imu.getImuData();

  if (imu.isFaulted())
  {
    Serial.println("Faulted");
    m_flightState = DemandProcessor::FlightState::FAULTED;
  }
  else
  {
    Serial.print("Board: ");
    Serial.println(config.getBoardName());

    rc.begin();
    batteryMonitor.begin(config.getBatteryScaler());

    if constexpr (Config::USE_BATTERY_TELEMETRY || (Config::GNSS_TYPE != GnssType::NONE))
    {
      if constexpr (Config::GNSS_TYPE != GnssType::NONE)  // The only function of GNSS is for telemetry
      {
        gnss.beginSafe(*InternalConfig::GNSS_UART, 
                        InternalConfig::resolveRxPin(Config::GNSS_SERIAL_PORT), 
                        InternalConfig::resolveTxPin(Config::GNSS_SERIAL_PORT));
      }
      telemetryManager.begin(rc.getTelemetry(), 
          InternalConfig::TELEMETRY_BATTERY_PERIOD_MS, 
          InternalConfig::TELEMETRY_GNSS_PERIOD_MS);
    }
  }

  yawPIDF.iTermDisable();     //Yaw I-gain is only enabled during heading hold mode.
  Monitor::beginAll(*this);
  (void)loopRateControl();    //Start the loop timer here so the first IMU update sees correct loop time.
}


/**
* @brief  Instantiates the model type  
*/
void
FlightControl::modelConfig()
{
  if constexpr(Config::MODEL_TYPE == ModelType::PLANE_FULL_HOUSE)
  {
    myModel = new PlaneFullHouse();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::PLANE_FULL_HOUSE_V_TAIL)
  {
    myModel = new PlaneFullHouseVTail();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::PLANE_ADVANCED_RUDDER_ELEVATOR)
  {
    myModel = new PlaneAdvancedRudderElevator();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::PLANE_RUDDER_ELEVATOR)
  {
    myModel = new PlaneRudderElevator();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::PLANE_V_TAIL)
  {
    myModel = new PlaneVTail();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::PLANE_FLYING_WING)
  {
    myModel = new PlaneFlyingWing();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::QUAD_X_COPTER)
  {
    myModel = new QuadXCopter();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::QUAD_P_COPTER)
  {
    myModel = new QuadPlusCopter();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::BI_COPTER)
  {
    myModel = new BiCopter();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::CHINOOK_COPTER)
  {
    myModel = new ChinookCopter();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::TRI_COPTER)
  {
    myModel = new TriCopter();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::DUAL_COPTER)
  {
    myModel = new DualCopter();
  }
  else if constexpr(Config::MODEL_TYPE == ModelType::SINGLE_COPTER)
  {
    myModel = new SingleCopter();
  }
}


/**
* @brief  Runs the flight control process  
*/
void
FlightControl::operate()
{
  const float timedelta = loopRateControl();
  imu.operate(timedelta, &m_flightState);
  rc.process(&m_flightState, &m_lastFlightState, config.getRates(), config.getMaxAngles(), config.getAutoLaunch());
  checkStateChange();
  batteryMonitor.operate();

  // GPS is only gathered and sent when hardware is actually fitted.
  // When GNSS_TYPE == NONE the compiler eliminates this entire block.
  if constexpr (Config::GNSS_TYPE != GnssType::NONE)
  {
    gnss.update();
    
    if (gnss.hasNewData())
    {
      gnss.getData(m_lastGnss);
      telemetryManager.updateGnss(m_lastGnss);
    }
  }
  if constexpr (Config::USE_BATTERY_TELEMETRY)
  {
    telemetryManager.updateBattery(batteryMonitor.getVoltage());
  }

  if constexpr(Config::ESP32S3.HAS_NEOPIXEL)
  {
    statusLedNeopixel.operate(static_cast<uint32_t>(m_flightState));
  }
  else
  {
    statusLed.operate(static_cast<uint32_t>(m_flightState));
  }

  if constexpr(Config::USE_EXTERNAL_LED)
  {
    externLed.operate(static_cast<uint32_t>(m_flightState));
  }

  if (!imu.isOk())
  {
    m_flightState = DemandProcessor::FlightState::FAULTED;
  }

  switch (m_flightState)
  {
  case DemandProcessor::FlightState::CALIBRATE:
    doCalibrateState();
    break;

  case DemandProcessor::FlightState::WAITING_TO_DISARM:
  case DemandProcessor::FlightState::DISARMED:
    doDisarmedState();
    break;

  default://Intentional fall through
  case DemandProcessor::FlightState::PASS_THROUGH:
    doPassThroughState();
    break;

  case DemandProcessor::FlightState::RATE:
    doRateState();
    break;

  case DemandProcessor::FlightState::FAILSAFE:
    doFailSafeState();
    break;

  case DemandProcessor::FlightState::SELF_LEVELLED:
    doLevelledState();
    break;

  case DemandProcessor::FlightState::ACRO_TRAINER:
    doAcroTrainerState();
    break;

  case DemandProcessor::FlightState::AP_WIFI:
    doWifiApState();
    break;

  case DemandProcessor::FlightState::FAULTED:
    doFaultedState();
    break;

  case DemandProcessor::FlightState::PROP_HANG:
    doPropHangState();
    break;

  case DemandProcessor::FlightState::AUTO_LAUNCH:
    doAutoLaunchState();
    break;
  }

  Monitor::updateAll(*this);
}


/**
* @brief  Allows the gyro to calibrate and Madgwick filter to gain position.
*/
void
FlightControl::doCalibrateState()
{
  if (imu.calibrateGyro())
  {
    //Complete so set madgwick to flight weighting...
    imu.setMadgwickWeighting(IMU::MADGWICK_FLIGHT_WEIGHTING);
    //Determine next state to go to...
    m_flightState = (rc.isArmed()) ? DemandProcessor::FlightState::WAITING_TO_DISARM : DemandProcessor::FlightState::DISARMED;
  }

  myModel->servoMixer(rc.getDemands(), config.getServoTrims());
  myModel->motorMixer(&DemandProcessor::DEFAULT_DEMANDS);  //Ensure motors do not operate
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());
}


/**
* @brief  Defines what is done when disarmed.
*/
void
FlightControl::doDisarmedState()
{
  myModel->servoMixer(rc.getDemands(), config.getServoTrims());
  myModel->motorMixer(&DemandProcessor::DEFAULT_DEMANDS);  //Ensure motors do not operate
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());
}


/**
* @brief  Defines what is done when in pass through mode.
*/
void
FlightControl::doPassThroughState()
{
  DemandProcessor::Demands demands = *rc.getDemands();
  myModel->servoMixer(&demands, config.getServoTrims());

  if constexpr(Config::USE_LOW_VOLTS_CUT_OFF)
  {
    demands.throttle = batteryMonitor.limitThrottle(demands.throttle, rc.throttleIsHigh(), RxBase::MIN_NORMALISED);
  }

  myModel->motorMixer(&demands);
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());
}


/**
* @brief  Defines what is done when in gyro rate mode.
*/
void
FlightControl::doRateState()
{
  DemandProcessor::Demands demands = *rc.getDemands();
  processPIDF(&demands);
  myModel->servoRateMixer(&demands, config.getServoTrims());

  if constexpr(Config::USE_LOW_VOLTS_CUT_OFF)
  {
    demands.throttle = batteryMonitor.limitThrottle(demands.throttle, rc.throttleIsHigh(), RxBase::MIN_NORMALISED);
  }

  myModel->motorRateMixer(&demands);
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());
}


/**
* @brief  Defines what is done when in self levelled mode.
*/
void
FlightControl::doFailSafeState()
{
  if constexpr (InternalConfig::MODEL_IS_MULTICOPTER)
  {
    //TODO - auto level & reduce throttle rather than just drop
    //For multicopters default demands to stop all motors from spinning.
    //Multicopters will fall out of the sky upon failsafe.
    myModel->servoMixer(&DemandProcessor::DEFAULT_DEMANDS, config.getServoTrims());
    myModel->motorMixer(&DemandProcessor::DEFAULT_DEMANDS);
    myModel->handlePassThroughChannels(rc.getNormalisedRcData());
  }
  else
  {
    doLevelledState();
  }
}


/**
* @brief  Defines what is done when in self levelled mode.
*/
void
FlightControl::doLevelledState()
{
  DemandProcessor::Demands demands = *rc.getDemands();

  //Angle demand is the error/difference between the stick demand and attitude of the model
  int32_t rollDemand = demands.roll - static_cast<int32_t>(((imuData->roll + config.getRollTrim()) * 100.0f));
  //Map error/difference from angle to degrees per second to produce roll rate
  rollDemand = map32(rollDemand, -config.getMaxRollAngle(), config.getMaxRollAngle(), -config.getRollRate(), config.getRollRate());
  demands.roll = constrain(rollDemand, -config.getRollRate(), config.getRollRate());
  //Repeat calculations for pitch...
  int32_t pitchDemand = demands.pitch - static_cast<int32_t>(((imuData->pitch + config.getPitchTrim()) * 100.0f));
  pitchDemand = map32(pitchDemand, -config.getMaxPitchAngle(), config.getMaxPitchAngle(), -config.getPitchRate(), config.getPitchRate());
  demands.pitch = constrain(pitchDemand, -config.getPitchRate(), config.getPitchRate());

  processPIDF(&demands);
  myModel->servoRateMixer(&demands, config.getServoTrims());

  if constexpr(Config::USE_LOW_VOLTS_CUT_OFF)
  {
    demands.throttle = batteryMonitor.limitThrottle(demands.throttle, rc.throttleIsHigh(), RxBase::MIN_NORMALISED);
  }

  myModel->motorRateMixer(&demands);  
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());
}


/**
* @brief  Defines what is done when in acro trainer mode.
* @note   When pitch and roll are centred we self level otherwise we operate in rate mode.
* @note   When sticks become centred the control system gets a step response, as a result we purposely use ACRO_TRAINER_LEVEL_RATE to limit...
* @note   ... how quickly we recover otherwise our normal flight gains can cause overshoot due to the step response. This overshoot can exceed...
* @note   ...the gyro degs/sec setting and clip the gyro response in turn screwing up the Madgwick filter level reference...
* @note   ...This is more of a problem with multicopters motors that can respond very quickly.
*/
void
FlightControl::doAcroTrainerState()
{
  DemandProcessor::Demands demands = *rc.getDemands();

  if ((0 == demands.pitch) && (0 == demands.roll))
  {
    //Sticks are centred so self level
    DemandProcessor::Demands demands = *rc.getDemands();

    //Angle demand is the error/difference between the stick demand and attitude of the model
    int32_t rollDemand = demands.roll - static_cast<int32_t>(((imuData->roll + config.getRollTrim()) * 100.0f));
    //Map error/difference from angle to degrees per second to produce roll rate
    rollDemand = map32(rollDemand, -config.getMaxRollAngle(), config.getMaxRollAngle(), -ACRO_TRAINER_RECOVERY_RATE, ACRO_TRAINER_RECOVERY_RATE);
    demands.roll = constrain(rollDemand, -ACRO_TRAINER_RECOVERY_RATE, ACRO_TRAINER_RECOVERY_RATE);

    //Repeat calculations for pitch...
    int32_t pitchDemand = demands.pitch - static_cast<int32_t>(((imuData->pitch + config.getPitchTrim()) * 100.0f));
    pitchDemand = map32(pitchDemand, -config.getMaxPitchAngle(), config.getMaxPitchAngle(), -ACRO_TRAINER_RECOVERY_RATE, ACRO_TRAINER_RECOVERY_RATE);
    demands.pitch = constrain(pitchDemand, -ACRO_TRAINER_RECOVERY_RATE, ACRO_TRAINER_RECOVERY_RATE);

    processPIDF(&demands);
    myModel->servoRateMixer(&demands, config.getServoTrims());

    if constexpr(Config::USE_LOW_VOLTS_CUT_OFF)
    {
      demands.throttle = batteryMonitor.limitThrottle(demands.throttle, rc.throttleIsHigh(), RxBase::MIN_NORMALISED);
    }

    myModel->motorRateMixer(&demands);    
    myModel->handlePassThroughChannels(rc.getNormalisedRcData());
  }
  else
  {
    doRateState();
  }
}


/**
* @brief  Defines what is done when in prop hanging state.
*/
void
FlightControl::doPropHangState()
{
  DemandProcessor::Demands demands = *rc.getDemands();

  if constexpr(Config::PROP_HANG_TAIL_SITTER_MODE)
  {
    //Swap roll and yaw controls for prop hanging.
    int32_t rollDemand;

    if (Config::PROP_HANG_REVERSE_ROLL_DEMAND)
    {
      rollDemand = -demands.roll - static_cast<int32_t>(((imuData->yaw + config.getYawTrim()) * 100.0f));
    }
    else
    {
      rollDemand = demands.roll - static_cast<int32_t>(((imuData->yaw + config.getYawTrim()) * 100.0f));
    }

    if constexpr(Config::PROP_HANG_REVERSE_YAW_DEMAND)
    {
      demands.yaw = -demands.yaw;
    }

    demands.roll = demands.yaw;
    //Angle demand is the error/difference between the stick demand and attitude of the model
    //Map error/difference from angle to degrees per second to produce roll rate
    rollDemand = map32(rollDemand, -config.getMaxRollAngle(), config.getMaxRollAngle(), -config.getYawRate(), config.getYawRate());
    demands.yaw = constrain(rollDemand, -config.getYawRate(), config.getYawRate());
    //Repeat calculations for pitch...
    int32_t pitchDemand = demands.pitch - static_cast<int32_t>(((imuData->pitch + config.getPitchTrim()) * 100.0f));
    pitchDemand = map32(pitchDemand, -config.getMaxPitchAngle(), config.getMaxPitchAngle(), -config.getPitchRate(), config.getPitchRate());
    demands.pitch = constrain(pitchDemand, -config.getPitchRate(), config.getPitchRate());
  }
  else
  {
    //Angle demand is the error/difference between the stick demand and attitude of the model
    int32_t yawDemand = demands.yaw - static_cast<int32_t>(((imuData->yaw + config.getYawTrim()) * 100.0f));
    //Map error/difference from angle to degrees per second to produce roll rate
    yawDemand = map32(yawDemand, -config.getMaxRollAngle(), config.getMaxRollAngle(), -config.getYawRate(), config.getYawRate());
    demands.yaw = constrain(yawDemand, -config.getYawRate(), config.getYawRate());
    //Repeat calculations for pitch...
    int32_t pitchDemand = demands.pitch - static_cast<int32_t>(((imuData->pitch + config.getPitchTrim()) * 100.0f));
    pitchDemand = map32(pitchDemand, -config.getMaxPitchAngle(), config.getMaxPitchAngle(), -config.getPitchRate(), config.getPitchRate());
    demands.pitch = constrain(pitchDemand, -config.getPitchRate(), config.getPitchRate());
  }

  processPIDF(&demands);
  myModel->servoRateMixer(&demands, config.getServoTrims());

  if constexpr(Config::USE_LOW_VOLTS_CUT_OFF)
  {
    demands.throttle = batteryMonitor.limitThrottle(demands.throttle, rc.throttleIsHigh(), RxBase::MIN_NORMALISED);
  }

  myModel->motorRateMixer(&demands);  
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());
}


/**
* @brief  Defines what is done when in wifi configurator mode.
*/
void
FlightControl::doWifiApState()
{
  myModel->servoMixer(&DemandProcessor::DEFAULT_DEMANDS, config.getServoTrims());
  myModel->motorMixer(&DemandProcessor::DEFAULT_DEMANDS);  
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());

  batteryMonitor.setVoltageScaler(config.getBatteryScaler());
  config.updateBatteryVoltage(batteryMonitor.getVoltage());
  config.updateImuAngles((imuData->pitch + config.getPitchTrim()), (imuData->roll + config.getRollTrim()), (imuData->yaw + config.getYawTrim()));
  config.updateRcData(rc.getNormalisedRcData());
  config.operate();
}


/**
* @brief  Defines what is done when faulted.
* @note   Only gets here from I2C read error, model will operate in pass through with no throttle.
* @note   If using mutlicopter then you are going to fall out of the sky !
*/
void
FlightControl::doFaultedState()
{  
  //bad things happened
  const DemandProcessor::Demands demands = *rc.getDemands();
  myModel->servoMixer(&demands, config.getServoTrims());
  myModel->motorMixer(&DemandProcessor::DEFAULT_DEMANDS);  
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());

  if (imu.isOk() && (!imu.isFaulted()) && (CTimer::State::EXPIRED == faultRecoveryTimer.getState()))
  {
    //Allow recovery if IMU is ok and we have held fault state for the set time.
    m_flightState = DemandProcessor::FlightState::PASS_THROUGH;
  }
}


/**
* @brief  Handles the auto launch sequence and climb.
* @note   Auto launch uses a self-levelled mode but pitch is used to force a set climb angle.
* @note   Throtlle is handled by the auto launch state machine.
*/
void 
FlightControl::doAutoLaunchState()
{
  FileSystem::AutoLaunch const * const autoLaunch = config.getAutoLaunch();
  DemandProcessor::Demands demands = *rc.getDemands();

  //calculate auto launch throttle
  autoLaunchThrottleStateMachine(autoLaunch);
  demands.throttle = static_cast<int32_t>(m_autoLaunchThrottle);

  //Angle demand is the error/difference between the stick demand and attitude of the model
  int32_t rollDemand = demands.roll - static_cast<int32_t>(((imuData->roll + config.getRollTrim()) * 100.0f));
  //Map error/difference from angle to degrees per second to produce roll rate
  rollDemand = map32(rollDemand, -config.getMaxRollAngle(), config.getMaxRollAngle(), -config.getRollRate(), config.getRollRate());
  demands.roll = constrain(rollDemand, -config.getRollRate(), config.getRollRate());
  
  //Calculations for pitch climb angle
  demands.pitch = -static_cast<int32_t>(autoLaunch->climbAngle);
  int32_t pitchDemand = demands.pitch - static_cast<int32_t>(((imuData->pitch + config.getPitchTrim()) * 100.0f));
  pitchDemand = map32(pitchDemand, -config.getMaxPitchAngle(), config.getMaxPitchAngle(), -config.getPitchRate(), config.getPitchRate());
  demands.pitch = constrain(pitchDemand, -config.getPitchRate(), config.getPitchRate());

  processPIDF(&demands);
  myModel->servoRateMixer(&demands, config.getServoTrims());
  myModel->motorRateMixer(&demands);  
  myModel->handlePassThroughChannels(rc.getNormalisedRcData());
}



/**
* @brief  Calculates auto launch parameters based on saved data.
* @param  autoLaunch Pointer to saved launch parameters.
*/
void
FlightControl::calcAutoLaunchParameters(FileSystem::AutoLaunch const * const autoLaunch)
{
  autoLaunchParams.launchThrottle = (static_cast<float>(RxBase::MAX_NORMALISED - RxBase::MIN_NORMALISED) * static_cast<float>(autoLaunch->climbThrottle)) / 100.0f;
  autoLaunchParams.launchMaxThrottle = autoLaunchParams.launchThrottle - static_cast<float>(RxBase::MAX_NORMALISED);
  autoLaunchParams.idleUpThrottle = (static_cast<float>(RxBase::MAX_NORMALISED - RxBase::MIN_NORMALISED) * static_cast<float>(autoLaunch->idleThrottle)) / 100.0f;
  autoLaunchParams.idleUpMaxThrottle = static_cast<float>(RxBase::MIN_NORMALISED) + autoLaunchParams.idleUpThrottle;
  autoLaunchParams.throttleUpStepSize = (autoLaunchParams.launchThrottle - autoLaunchParams.idleUpThrottle) / static_cast<float>(autoLaunch->throttleUpDuration);
}


/**
* @brief  Handles the throttle states and ramps for auto launch.
* @param  autoLaunch Pointer to saved launch parameters.
* @note   Throttle idles up and holds for defined period at defined %age, 
* @note   then ramps up to launch throttle over defined period, 
* @note   then holds throttle at a %age of throttle set for climb out period.
*/
void 
FlightControl::autoLaunchThrottleStateMachine(FileSystem::AutoLaunch const * const autoLaunch)
{  
  switch (m_autoLaunchState)
  {
    default: //Fall through
    case AutoLaunchState::IDLE: 
      m_autoLaunchThrottle = static_cast<float>(RxBase::MIN_NORMALISED);
      break;

    case AutoLaunchState::IDLE_UP: 

      if (CTimer::State::EXPIRED == autoLaunchTimer.getState())
      {
        autoLaunchTimer.set(autoLaunch->throttleUpDuration);
        m_autoLaunchState = AutoLaunchState::THROTTLE_UP;
      }
      else
      {
        m_autoLaunchThrottle = autoLaunchParams.idleUpMaxThrottle;
      }
      break;

    case AutoLaunchState::THROTTLE_UP: 
      
      if (CTimer::State::EXPIRED == autoLaunchTimer.getState())
      { 
        autoLaunchTimer.set(autoLaunch->climbDuration);
        //Entering climb out so enable i-gain.
        pitchPIDF.iTermEnable();
        rollPIDF.iTermEnable();
        m_autoLaunchState = AutoLaunchState::CLIMB_OUT;
      }
      else
      {        
        m_autoLaunchThrottle = (autoLaunchParams.launchMaxThrottle >  m_autoLaunchThrottle) ? (m_autoLaunchThrottle + autoLaunchParams.throttleUpStepSize) : autoLaunchParams.launchMaxThrottle; 
      }
      break;

    case AutoLaunchState::CLIMB_OUT: 

      if (CTimer::State::EXPIRED == autoLaunchTimer.getState())
      {
        m_autoLaunchState = AutoLaunchState::IDLE;
        m_autoLaunchThrottle = static_cast<float>(RxBase::MIN_NORMALISED);
      }
      else
      {
        m_autoLaunchThrottle = autoLaunchParams.launchMaxThrottle;
      }
      break;
  }
}


/**
* @brief  When flight state changes i gain is zeroed out.
*/
void
FlightControl::checkStateChange()
{
  if (m_flightState != m_lastFlightState)
  {
    //Flight state has just changed 
    rollPIDF.iTermReset();
    pitchPIDF.iTermReset();
    yawPIDF.iTermReset();

    if constexpr(Config::USE_AUTO_LAUNCH)
    {
      if (DemandProcessor::FlightState::AUTO_LAUNCH == m_lastFlightState)
      {
        //We have just left auto launch state so ensure i-gain is back on.
        pitchPIDF.iTermEnable();
        rollPIDF.iTermEnable();
      }
      else if (DemandProcessor::FlightState::AUTO_LAUNCH == m_flightState)
      {
        //Auto launch just started so configure start sequence.
        m_autoLaunchState = AutoLaunchState::IDLE_UP;
        FileSystem::AutoLaunch const * const autoLaunch = config.getAutoLaunch();
        calcAutoLaunchParameters(autoLaunch);
        autoLaunchTimer.set(autoLaunch->idleUpDuration);
        pitchPIDF.iTermDisable();
        rollPIDF.iTermDisable();
      }
    }
    
    if (DemandProcessor::FlightState::FAULTED == m_flightState)
    {
      //Just entered faulted state so set recovery timer.
      faultRecoveryTimer.set(FAULT_STATE_TIMOUT);
    }

    m_lastFlightState = m_flightState;
  }
}


/**
* @brief  Processes pitch, roll and yaw PIDF's.
* @param  demands Structure of demand upon the system
* @param  roll  demand
* @param  yaw   demand
*/
void
FlightControl::processPIDF(DemandProcessor::Demands * const demands)
{
  PIDF::Gains rollGains = *config.getRollGains();
  PIDF::Gains pitchGains = *config.getPitchGains();

  //Calculate throttle based P gain attenuation.
  rollGains.p = throttleAttenuation(demands->throttle, rollGains.pTPA, rollGains.p, config.getRollMinPTerm(), config.getRollMaxPTerm());  
  pitchGains.p = throttleAttenuation(demands->throttle, pitchGains.pTPA, pitchGains.p, config.getPitchMinPTerm(), config.getPitchMaxPTerm());  

  //Calculate throttle based D gain damping.  
  rollGains.d = throttleAttenuation(demands->throttle, rollGains.dTPA, rollGains.d, config.getRollMinDTerm(), config.getRollMaxDTerm());  
  pitchGains.d = throttleAttenuation(demands->throttle, pitchGains.dTPA, pitchGains.d, config.getPitchMinDTerm(), config.getPitchMaxDTerm());

  //Calculate PIDs for each axis.
  demands->pitch = pitchPIDF.pidfController(demands->pitch, static_cast<int32_t>(imuData->sensor.gyro_Y * 100.0f), &pitchGains);
  demands->roll = rollPIDF.pidfController(demands->roll, static_cast<int32_t>(imuData->sensor.gyro_X * 100.0f), &rollGains);
  float gyro_Z = imuData->sensor.gyro_Z;

  if constexpr(InternalConfig::MODEL_IS_MULTICOPTER)
  {
    //Multicopter only
    demands->yaw = yawPIDF.pidfController(demands->yaw, static_cast<int32_t>(gyro_Z * 100.0f));
  }
  else
  {
    //Fixed wing only
    if constexpr(Config::USE_HEADING_HOLD || Config::USE_AUTO_LAUNCH)
    {
      if (rc.headingHoldActive() || rc.propHangActive() || (DemandProcessor::FlightState::AUTO_LAUNCH == m_flightState))
      {
        //Apply i gain to yaw
        yawPIDF.iTermEnable();
        demands->yaw = yawPIDF.pidfController(demands->yaw, static_cast<int32_t>(gyro_Z * 100.0f));
        yawPIDF.iTermDisable();
      }
      else
      {
        //Do not apply i gain to yaw
        demands->yaw = yawPIDF.pidfController(demands->yaw, static_cast<int32_t>(gyro_Z * 100.0f));
      }
    }
    else
    {
      //Never apply i gain to yaw
      demands->yaw = yawPIDF.pidfController(demands->yaw, static_cast<int32_t>(gyro_Z * 100.0f));
    }
  }
}


/**
* @brief Adjust gain on throttle position to assist dampening of speed oscillations.
* @note  -ve attenuation decreases gain, +ve attenuation increases gain.
* @param throttle     The demanded throttle.
* @param attenuation  The damping required as set in configurator.
* @param gain         The D gain for the axis.
* @param gainMin      The minimum allowed gain value.
* @param gainMax      The maximum allowed gain value.
*/
int32_t 
FlightControl::throttleAttenuation(const int32_t throttle, const float attenuation, const int32_t gain, const int32_t gainMin, const int32_t gainMax)
{
  constexpr float THROTTLE_FACTOR = 1.0f / static_cast<float>(RxBase::MAX_NORMALISED - RxBase::MIN_NORMALISED);

  const float attenuationCalc = (static_cast<float>(throttle + RxBase::MAX_NORMALISED) * THROTTLE_FACTOR) * static_cast<float>(gain) * attenuation; 
  auto attenuatedGain = static_cast<int32_t>(std::lround(static_cast<float>(gain) + attenuationCalc));
  attenuatedGain = constrain(attenuatedGain, gainMin, gainMax);

  return attenuatedGain;
}
