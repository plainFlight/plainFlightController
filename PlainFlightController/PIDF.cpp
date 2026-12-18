/* 
* Copyright (c) 2023,2025 P.Cook (alias 'plainFlight')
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

/*
* PIDF class.
*/

#include "PIDF.hpp"
#include <Arduino.h>



/**
* @brief    Calculates the PIDF.
* @param    setPoint  The demanded position.
* @param    actualPoint   The actual position.
* @param    gains   Pointer to structure of gains for this PIDF calculation.
*/
int32_t 
PIDF::pidfController(const int32_t setPoint, const int32_t actualPoint, const Gains* const gains)
{
  m_setPoint = setPoint;
  m_error = setPoint - actualPoint;

  //P Term calculations
  m_pTerm = static_cast<int64_t>(m_error) * static_cast<int64_t>(gains->p);

  if (m_iTermIsEnabled)
  {
    m_iTerm += (static_cast<int64_t>(m_error) * static_cast<int64_t>(gains->i)) / I_TERM_DENOMINATOR;

    if (abs(m_iTerm) > I_WIND_UP_LIMIT)
    {
      //Limit iTerm to what we need
      m_iTerm = (0 > m_iTerm) ? 0 - I_WIND_UP_LIMIT : I_WIND_UP_LIMIT;
    }
  }
  else
  {
    m_iTerm = 0;
  }

  //D term calculations
  if (0 < gains->d)
  {
    //Positive D gain gives 'D On Error' calculation - Damps gyro measurement but has side effect of adding Tx stick accelerations.
    m_dTerm = (static_cast<int64_t>(m_error) - static_cast<int64_t>(m_dLastError)) * static_cast<int64_t>(gains->d);
    m_dLastError = static_cast<int64_t>(m_error);
  }
  else
  {
    //Negative D gain gives 'D On Measurement' calculation - Damps gyro measurement only.
    m_dTerm = (static_cast<int64_t>(actualPoint) - static_cast<int64_t>(m_dLastError)) * static_cast<int64_t>(gains->d);
    m_dLastError = static_cast<int64_t>(actualPoint); 
  }

  if (abs(m_dTerm) > m_dTermMaxLimit)
  {
    if (0 > m_dTerm)
    {
      //dTerm gone negative
      m_dTerm = 0 - m_dTermMaxLimit;
    }
    else
    {
      m_dTerm = m_dTermMaxLimit;
    }
  } 

  m_fTerm = static_cast<int64_t>(setPoint * gains->ff);

  //Sum PID terms
  m_pidTerm =  (m_pTerm + m_iTerm + m_dTerm + m_fTerm) / PIDF_TERM_DENOMINATOR; 
  const int32_t pidTerm = static_cast<int32_t>(constrain(m_pidTerm, -PIDF_MAX_LIMIT, PIDF_MAX_LIMIT));
      
  return pidTerm;
}


/**
* @brief    Calculates the PIDF.
* @param    setPoint  The demanded position.
* @param    actualPoint   The actual position.
*/
int32_t 
PIDF::pidfController(const int32_t setPoint, const int32_t actualPoint)
{
  return pidfController(setPoint, actualPoint, m_defaultGains);
}


/**
* @brief    Output from the most recent pidfController() call, after limiting.
* @return   Limited PIDF output.
*/
int32_t
PIDF::getOutput() const
{
  return static_cast<int32_t>(constrain(m_pidTerm, -PIDF_MAX_LIMIT, PIDF_MAX_LIMIT));
}
