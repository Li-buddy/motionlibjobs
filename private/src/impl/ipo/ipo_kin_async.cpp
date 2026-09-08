// ---------------------------------------------------------------------------
//
//! @file       ipo_kin_async.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2018
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the administration
//! for the instances of the very special interpolator for the KinMoveDirectAsync.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm> // std::max, std::min
#include <cmath>

#include "ipo_kin_async.h"

#include "motion/common/debug_trace.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/base/utility/dynamic_limits_helper.h"
// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::ipo;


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

IpoResult IpoKinAsync::prepare()
{
  return IpoResult::STS_OK;
}

IpoResult IpoKinAsync::execute(const double currentTime, double* position, double* velocity, double* acceleration, double* jerk)
{
  double velSqSum {};
  double accSqSum {};
  double jrkSqSum {};
  for (auto& ipo : m_activeIpo)
  {
    if (ipo.m_active)
    {
      double way;
      double vel;
      double acc;
      double jrk;
      IpoResult result = ipo.m_ipo->execute(currentTime, &way, &vel, &acc, &jrk);
      if (ipoStatusFailed(result))
      {
        m_diag->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_MOVE, DETAILED_DIAG_MATH_ERROR, __FILE__, __FUNCTION__, __LINE__);
        m_diag->setDescriptionFmt("Axis %u; Execution failed. Result 0x0%x", ipo.m_index, static_cast<std::uint32_t>(result));
        return result;
      }
      m_ipoPos[ipo.m_index] = way * ipo.m_dir + ipo.m_basePos;
      ipo.m_lastVel = vel * ipo.m_dir;
      ipo.m_lastAcc = acc * ipo.m_dir;
      velSqSum += vel * vel;
      (acc >= 0.0) ? accSqSum += acc * acc : accSqSum -= acc * acc;
      (jrk >= 0.0) ? jrkSqSum += jrk * jrk : jrkSqSum -= jrk * jrk;
    }
  }

  // now move the coordinates without axes based on the motion of a reference axis
  double refAxsWayFact = 1.0;
  if (m_syncData.m_refAxsIdx != UNSET)
  {
    refAxsWayFact = (m_ipoPos[m_syncData.m_refAxsIdx] - m_startPos[m_syncData.m_refAxsIdx]) /
      (m_targPos[m_syncData.m_refAxsIdx] - m_startPos[m_syncData.m_refAxsIdx]);
  }
  for (auto syncIdx : m_syncData.m_coordIdx)
  {
    m_ipoPos[syncIdx] = refAxsWayFact * (m_targPos[syncIdx] - m_startPos[syncIdx]) + m_startPos[syncIdx];
  }

  *position = determineWayToTarget(m_ipoPos);
  *velocity = sqrt(velSqSum);
  (accSqSum >= 0.0) ? *acceleration = sqrt(accSqSum) : *acceleration = -sqrt(-accSqSum);
  (jrkSqSum >= 0.0) ? *jerk = sqrt(jrkSqSum) : *jerk = -sqrt(-jrkSqSum);
  return IpoResult::STS_OK;
}

double IpoKinAsync::getTotalTime() const
{
   return m_totalTime;
}


double IpoKinAsync::getTotalWay() const
{
  return  std::fabs(m_totalWay);
}

double IpoKinAsync::getTotalWaySigned() const
{
  return  m_totalWay;
}

IpoResult IpoKinAsync::init(const double* startPos, const double* targPos, cfg::IAxsCfg* const* axsCfg, const cmd::DynamicLimitsT& dynFact, dia::IDia* diag, double cycleTime)
{
  memcpy(m_startPos, startPos, sizeof(double) * MAX_AXES_PER_KIN);
  memcpy(m_targPos, targPos, sizeof(double) * MAX_AXES_PER_KIN);
  memcpy(m_ipoPos, startPos, sizeof(double) * MAX_AXES_PER_KIN);
  m_diag = diag;


  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    double targetDistAbs = fabs(targPos[i] - startPos[i]);
    if (targetDistAbs < STD_IPO_IN_POS)
    {
      // no (or very short) difference between start and end --> set the target instantly
      m_ipoPos[i] = targPos[i];
      continue;   // done for this axis index
    }

    if (!axsCfg[i])
    {
      // there is a way commanded, but no axis is assigned at this index --> keep track of this
      m_syncData.m_coordIdx.push_back(i);
      continue;   // done for this axis index
    }

    // from here on we have an axis and a way to go --> add an entry to the m_activeIpo vector
    const auto& axsLim = axsCfg[i]->getLim();
    auto ipoType = (fabs(axsLim.m_jerkAcc) < STD_JERK_EPS) && (fabs(axsLim.m_jerkDec) < STD_JERK_EPS) ? motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VA : motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VAJ;
    m_activeIpo.emplace_back();   // add an empty entry in the ipo vector
    auto& newIpo = m_activeIpo.back();
    newIpo.m_index = i;
    newIpo.m_ipo.reset(motion::core::ipo::getIpo(ipoType));

    double acc = axsLim.m_acc * dynFact.m_acc;
    double dec = axsLim.m_dec * dynFact.m_dec;
    double jrkAcc = axsLim.m_jerkAcc * dynFact.m_jrkAcc;
    double jrkDec = axsLim.m_jerkDec * dynFact.m_jrkDec;
    double velNeg = -axsLim.m_velNeg * dynFact.m_vel;
    double velPos = axsLim.m_velPos * dynFact.m_vel;
    double vel = (targPos[i] > startPos[i]) ? velPos : -velNeg;

    motion::core::DynamicLimitsHelper::getMeaningfulLimits(jrkAcc, jrkDec, acc, dec, vel, cycleTime);

    // only set jerk values for VAJ
    if (ipoType == motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VAJ)
    {    
      newIpo.m_ipo->setCmdMaxJerkAcc(jrkAcc);
      newIpo.m_ipo->setCmdMaxJerkDec(jrkDec);
    }
    newIpo.m_baseAcc = acc;
    newIpo.m_ipo->setCmdMaxAcceleration(newIpo.m_baseAcc);
    newIpo.m_ipo->setCmdMaxDeceleration(dec);
    newIpo.m_velLim[0] = velNeg;
    newIpo.m_velLim[1] = velPos;
    newIpo.m_ipo->setCmdMaxVelocity(vel);
    newIpo.m_ipo->setEndVelocity(0.0);
    newIpo.m_ipo->setStartVelocity(0.0);
  }

  // reset internal variables
  m_totalWay = determineWayToTarget(targPos);

  // ... and call the preparation for the first time
  return replan(startPos, 1.0, 1.0, {}, {}, DriveSafetyOperationMode::SOM_NORMAL_MODE); // do not consider drive-SLS at preparation
}

double IpoKinAsync::getVelAxsIpoEff(double velActCmd, double velAxsDriveSLS,
                                    bool flagAxsDriveSLS, DriveSafetyOperationMode safeOpMode) const 
{

  double velAxsIpoEff {velActCmd};

  if (flagAxsDriveSLS)
  {
    if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED)
    {
      velAxsIpoEff = std::min(velActCmd, velAxsDriveSLS);
    }
    else if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_HOLD)
    {
      velAxsIpoEff = 0.0;
    }
  }

  return velAxsIpoEff;
}

IpoResult IpoKinAsync::replan(const double* ipoPos, double velFactor, double accFactor,
                              const std::array<double, MAX_AXES_PER_KIN> & velAxsDriveSLS,
                              const std::array<bool, MAX_AXES_PER_KIN>& flagAxsDriveSLS,
                              DriveSafetyOperationMode safeOpMode)
{
  for (auto& ipo : m_activeIpo)
  {
    double targetDist = m_targPos[ipo.m_index] - ipoPos[ipo.m_index];
    double targetDistAbs = fabs(targetDist);
    ipo.m_active = targetDistAbs > STD_IPO_IN_POS;
    if (ipo.m_active)
    {
      ipo.m_basePos = ipoPos[ipo.m_index];
      ipo.m_dir = targetDist > 0.0 ? 1.0 : -1.0;
      ipo.m_ipo->setTargetIpoDistance(targetDistAbs);
      ipo.m_ipo->activateRecalculation();
      ipo.m_ipo->setStartVelocity(ipo.m_lastVel * ipo.m_dir);
      ipo.m_ipo->setStartAcceleration(ipo.m_lastAcc * ipo.m_dir);
      ipo.m_ipo->setCmdMaxAcceleration(ipo.m_baseAcc * accFactor);

      double velAxsIpoEff = getVelAxsIpoEff(ipo.m_ipo->getCmdMaxVelocity() * velFactor, velAxsDriveSLS[ipo.m_index], flagAxsDriveSLS[ipo.m_index], safeOpMode);
      ipo.m_ipo->setActCmdVelocity(velAxsIpoEff);

      IpoResult result = ipo.m_ipo->prepare();
      if (ipoStatusFailed(result))
      {
        m_diag->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_MOVE, DETAILED_DIAG_MATH_ERROR, __FILE__, __FUNCTION__, __LINE__);
        m_diag->setDescriptionFmt("Axis %u; Preparation failed. Result 0x0%x", ipo.m_index, static_cast<std::uint32_t>(result));
        return result;
      }
    }
  }

  m_totalTime = determineTotalTime();
  return IpoResult::STS_OK;
}

void IpoKinAsync::updatePos(double* ipoPos)
{
  memcpy(ipoPos, m_ipoPos, sizeof(double) * MAX_AXES_PER_KIN);
}

std::vector<double> IpoKinAsync::getAxsFinishTimes() const
{
  std::vector<double> res;
  for (auto& ipo : m_activeIpo)
  {
    if (ipo.m_active)
    {
      res.push_back(ipo.m_ipo->getTotalTime());
    }
  }
  return res;
}

std::vector<motion::core::cmd::KinPose> IpoKinAsync::getAxsFinishPositionsConstVel() const
{
  std::vector<double> ways;
  for (auto& ipo : m_activeIpo)
  {
    if (ipo.m_active)
    {
      ways.push_back(ipo.m_ipo->getTotalWay());
    }
  }

  std::vector<motion::core::cmd::KinPose> res;
  for (const auto& way : ways)
  {
    motion::core::cmd::KinPose pos{};
    memcpy(pos.m_axes, m_startPos, sizeof(double) * MAX_AXES_PER_KIN);
    for (auto& ipo : m_activeIpo)
    {
      if (ipo.m_active)
      {
        double axsWay = std::min(way, ipo.m_ipo->getTotalWay());
        pos.m_axes[ipo.m_index] = axsWay * ipo.m_dir + ipo.m_basePos;
      }
    }
    res.push_back(pos);
  }


  return res;
}

IpoResult motion::core::ipo::IpoKinAsync::setPathStartVel(double pathStartVel)
{
  double normedDir[MAX_AXES_PER_KIN] {};
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    normedDir[i] = (m_targPos[i] - m_startPos[i]) / m_totalWay;
  }

  for (auto& ipo : m_activeIpo)
  {
    double startVel = std::max(std::min(pathStartVel * normedDir[ipo.m_index], ipo.m_velLim[1]), ipo.m_velLim[0]);
    ipo.m_ipo->setStartVelocity(startVel);
    ipo.m_lastVel = startVel;
  }
  return replan(m_startPos, 1.0, 1.0, {}, {}, DriveSafetyOperationMode::SOM_NORMAL_MODE); // do not consider drive-SLS at preparation
}

double IpoKinAsync::determineTotalTime()
{
  auto slowestIndex = UNSET;
  double maxTime {};
  for (auto& ipo : m_activeIpo)
  {
    if (ipo.m_active)
    {
      double time = ipo.m_ipo->getTotalTime();
      if (time > maxTime)
      {
        slowestIndex = ipo.m_index;
        maxTime = time;
      }
    }
  }

  if (!m_syncData.m_isInit && !m_syncData.m_coordIdx.empty())
  {
    m_syncData.m_refAxsIdx = slowestIndex;
    m_syncData.m_isInit = true;     // only initialize this once (in the real preparation, not on replanning because of override change)
  }

  return maxTime;
}

double IpoKinAsync::determineWayToTarget(const double* target)
{
  double way = 0.0;
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    double dif = target[i] - m_startPos[i];
    way += dif * dif;
  }
  return sqrt(way);
}



IIpo *IpoKinAsync::createNew() const
{
  return new IpoKinAsync();
}
