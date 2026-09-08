// ---------------------------------------------------------------------------
//
//! @file       
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the trajectory helper for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cmath>
#include <algorithm>

#include "trajectory_helper.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

bool TrajectoryHelper::init(double way, double velStart, double velEnd, double velMax, double accMax, double decMax)
{
  m_totalWay = way;
  m_velMax = velMax;
  m_velStart = velStart;
  m_velEnd = velEnd;
  m_accMax = accMax;
  m_decMax = decMax;

  if (checkPureAcceleration(way) || checkPureDeceleration(way))
  {
    return true;
  }

  double tAccMax = (velMax - velStart) / accMax;
  m_wayAcc = 0.5 * accMax * tAccMax * tAccMax + velStart * tAccMax;

  double tDecMax = (velMax - velEnd) / decMax;
  m_wayDec = 0.5 * decMax * tDecMax * tDecMax + velEnd * tDecMax;

  if (m_wayAcc + m_wayDec <= way)
  {
    // we have phase with constant velocity
    m_wayConst = way - m_wayAcc - m_wayDec;
    return true;
  }

  // we have just an acceleration and a deceleration phase --> calculate the acceleration time
  double pHalf = velStart / accMax;
  double q = ((velStart*velStart - velEnd*velEnd)/(accMax*decMax) - 2.0*way/accMax)/(1.0 + accMax/decMax);
  double radicand = std::max(pHalf * pHalf - q, 0.0);
  double tAcc = sqrt(radicand) - pHalf;
  m_wayAcc = 0.5*accMax*tAcc*tAcc + velStart*tAcc;
  m_wayDec = way - m_wayAcc;
  m_wayConst = 0.0;

  return true;
}

double TrajectoryHelper::getVel(double way) const
{
  if (way <= m_wayAcc)
  {
    return getVelOfAccPhase(way);
  }

  way -= m_wayAcc;
  if (way < m_wayConst)
  {
    return m_velMax;
  }

  return getVelOfDecPhase(way - m_wayConst);
}

double motion::core::job::TrajectoryHelper::getTotalWay() const
{
  return m_totalWay;
}

double TrajectoryHelper::getVelOfAccPhase(double way) const
{
  double radicand = m_velStart * m_velStart + 2.0 * way * m_accMax;
  return (radicand < 0.0) ? 0.0 : sqrt(radicand);     // handle rounding errors
}

double TrajectoryHelper::getVelOfDecPhase(double way) const
{
  double radicand = m_velEnd * m_velEnd + 2.0 * (m_wayDec - way) * m_decMax;
  return (radicand < 0.0) ? 0.0 : sqrt(radicand);     // handle rounding errors
}

bool TrajectoryHelper::checkPureAcceleration(double totalWay)
{
  double velEnd = getVelOfAccPhase(totalWay);   // end velocity when accelerating the whole way
  if (velEnd > m_velEnd)
  {
    return false;   // no pure acceleration
  }

  // this is a pure acceleration --> set the ways and correct the m_velEnd
  m_wayAcc = totalWay;
  m_wayConst = m_wayDec = 0.0;
  m_velEnd = velEnd;
  return true;
}

bool TrajectoryHelper::checkPureDeceleration(double totalWay)
{
  m_wayDec = totalWay;
  double velStart = getVelOfDecPhase(0.0);   // start velocity when decelerating the whole way
  if (velStart > m_velStart)
  {
    return false;   // no pure deceleration
  }

  // this is a pure deceleration --> set the ways and correct the m_velStart
  m_wayDec = totalWay;
  m_wayConst = m_wayAcc = 0.0;
  m_velStart = velStart;
  return true;
}
