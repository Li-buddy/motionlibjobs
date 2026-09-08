/// @file
///
/// This file is part of the motion library and provides a limit helper for the kin jog functionality
///
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>
#include <cstring>
#include "motion/core/extension/i_kin_data.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/extension/i_axs_cfg.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_safe_zones.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/kinematics/interface/axis_angle.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/kinematics/defines/eigen3_sdk_basic.h"
#include "motion/math/common/math_basic.h"
#include "motion/base/modulo/modulo.h"

#include "kin_jog_limit_helper.h"

#include "motion/common/debug_trace.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;
using namespace motion::core::orientation;

namespace safefmt
{
  // safe sprintf
  template< class ...Args >
  std::string sprintf(const char* fmt, Args && ...args)
  {
    int size = snprintf(nullptr, 0, fmt, args...);
    std::string res;
    res.resize(size);
    snprintf(&res[0], size + 1, fmt, args...);
    return res;
  }
}

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

constexpr double STEP_SIZE_PCS = 0.01;
constexpr double STEP_SIZE_ACS = 0.01;

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobResult KinJogLimitHelper::findValidTargetPose(const cmd::KinPose& startPose, cmd::KinPose& targetPose, bool isAxisJog, RootCause &rootCause)
{
  auto stepIncrementFct {[this, isAxisJog, startPose](double increment, PosPair& newPos, RootCause& rootCause)
                         {return isAxisJog ? stepIncrementACS(increment, startPose, newPos, rootCause) : stepIncrementPCS(increment, startPose, newPos, rootCause);}};

  // interpolate along the path (either PCS or ACS) and check if each step is a valid motion
  std::uint32_t increment = 0;
  PosPair newPose {};
  switch (interpolateAlongPath(newPose, stepIncrementFct, rootCause, increment))
  {
    case KinJogLimitHelperResult::ERROR_ERROR:
      return JobResult::ERR_NOK;  // error occured (diagnosis have already been created)
    case KinJogLimitHelperResult::END_OF_INTERPOLATION:
      targetPose = newPose.m_posPCS;
      if (isAxisJog)
      {
        memcpy(targetPose.m_axes, newPose.m_posACS, sizeof(double) * MAX_AXES_PER_KIN);
      }
      return JobResult::STS_OK;   // interpolation finished without any stop condition
    default:
      break;                    // some stop condition was found -> start iteration to find the exact limit
  }

  // the possible targetPos is in intervall [increment-1, increment], iterate to find the exact limit and return it
  auto res = iterateToLimit(increment, stepIncrementFct, newPose, rootCause);
  if (res == JobResult::STS_OK)
  {
    targetPose = newPose.m_posPCS;
    if (isAxisJog)
    {
      memcpy(targetPose.m_axes, newPose.m_posACS, sizeof(double) * MAX_AXES_PER_KIN);
    }
  }
  return res == JobResult::STS_OK ? JobResult::STS_CHECK_FAILED : res;   // STS_CHECK_FAILED means, there is a stop condition and a message must be generated
}

KinJogLimitHelperResult KinJogLimitHelper::interpolateAlongPath(PosPair& newPose, const StepIncrementFuncPtr& stepIncrementFct, RootCause& rootCause, std::uint32_t& increment)
{
  increment = 0;   // step increment counter (is increased in the loop)
  stepIncrementFct(0, newPose, rootCause);
  while (true)
  {
    auto oldPose = newPose;
    ++increment;
    switch (stepIncrementFct(increment, newPose, rootCause))   // calculate the next position on the path
    {
      case KinJogLimitHelperResult::END_OF_INTERPOLATION:
        // interpolation finished, the whole motion was possible without any stop conditions
        // Important: the stepIncrementFct should return the final position twice!
        //            This is required, that the last step is also checked for valid motion.
        return KinJogLimitHelperResult::END_OF_INTERPOLATION;

      case KinJogLimitHelperResult::ERROR_ERROR:
        // some other error occured (root cause have already been set)
        return KinJogLimitHelperResult::ERROR_ERROR;

      case KinJogLimitHelperResult::NOT_REACHABLE:
        // joint trafo returned NOT_REACHABLE for the new position --> we cannot continue to interpolate
        // provide the last valid PCS position as root cause information
        rootCause = RootCauseTrafoNotReachable {oldPose.m_posPCS};
        return KinJogLimitHelperResult::NOT_REACHABLE;

      default:
        // there is a new position calculated; axes and pose are there and can be checked
        break;
    }

    // We have now an old position and a new position.
    // Check, if the motion from old to new is allowed.
    if (!isMotionGood(oldPose, newPose, rootCause))
    {
      // we reached an kinematics axis limit OR
      // we reached a safe zone or exited a work area
      // --> start iteration to find the exact limit
      return KinJogLimitHelperResult::STOP_CONDITION;
    }
  }
}

KinJogLimitHelperResult KinJogLimitHelper::stepIncrementACS(double increment, const cmd::KinPose& startPose, PosPair& newPose, RootCause& rootCause)
{
  double length = increment * STEP_SIZE_ACS;
  bool endOfInterpolation = length > m_initialIncrement;
  if (endOfInterpolation)
  {
    length = m_initialIncrement;
  }


  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (m_kinAxsCfg->get().m_axsCfg[i] && (m_kinAxsCfg->get().m_axsCfg[i]->getAxisType() == motion::core::cfg::AxsType::ROTATIONAL))
    {
      newPose.m_posACS[i] = startPose.m_axes[i] + m_normedDir[i] * length / m_rotToLinFactor;
    }
    else
    {
      newPose.m_posACS[i] = startPose.m_axes[i] + m_normedDir[i] * length;
    }
  }

  cmd::KinPose tempPoseACS {};
  memcpy(tempPoseACS.m_axes, newPose.m_posACS, sizeof(double) * MAX_AXES_PER_KIN);

  auto trafoRes = m_cmd->runFwdTrafoJobList(tempPoseACS, newPose.m_posPCS, cmd::CoordSys::ACS, cmd::CoordSys::PCS);
  if (jobStatusFailed(trafoRes))
  {
    if (trafoRes == JobResult::ERR_TRAFO_UNREACHABLE)
    {
      return KinJogLimitHelperResult::NOT_REACHABLE;
    }
    rootCause = RootCauseTrafoError {tempPoseACS, true, trafoRes};
    return KinJogLimitHelperResult::ERROR_ERROR;
  }

  return endOfInterpolation ? KinJogLimitHelperResult::END_OF_INTERPOLATION : KinJogLimitHelperResult::OK_OK;
}

KinJogLimitHelperResult KinJogLimitHelper::stepIncrementPCS(double increment, const cmd::KinPose& startPose, PosPair& newPose, RootCause& rootCause)
{
  double length = increment * STEP_SIZE_PCS;
  if (m_factorOriPartOfJogDir > 0.9)
  {
    length = increment * STEP_SIZE_ACS;
  }

  newPose.m_posPCS = startPose;

  bool endOfInterpolation = length > m_initialIncrement;
  if (endOfInterpolation)
  {
    length = m_initialIncrement;
  }

  // position coordinates
  for (std::uint8_t i : m_iterPos)
  {
    newPose.m_posPCS.m_pose.m_pos[i] = startPose.m_pose.m_pos[i] + m_normedDir[i] * length;
  }

  // additional axis
  for (std::uint8_t i : m_iterAxes)
  {
    if (m_kinAxsCfg->get().m_axsCfg[i]->getAxisType() == motion::core::cfg::AxsType::ROTATIONAL)
    {
      newPose.m_posPCS.m_axes[i] = startPose.m_axes[i] + m_normedDir[i] * length / m_rotToLinFactor;
    }
    else
    {
      newPose.m_posPCS.m_axes[i] = startPose.m_axes[i] + m_normedDir[i] * length;
    }
  }

  // orientation
  if (m_iterOri.size() > 0 && m_oriPartInDir)
  {
    // it is:
    // the ori part in dir describes the rotatinal axis (see rot axis of axis angle)
    // the increment converted to degree describes the angle (see angle of axis angle)

    // get axis angle representation of commanded data
    AxisAngle axisAngleJog {};
    double angleJog = length * m_factorOriPartOfJogDir / m_rotToLinFactor;
    axisAngleJog.initFromScalars(m_normedDir[ORI_CRDS_OFFSET], m_normedDir[ORI_CRDS_OFFSET + 1], m_normedDir[ORI_CRDS_OFFSET + 2], angleJog);

    // convert it to quaternion
    Orientation rotation = axisAngleJog.toOrientation();
    cmd::OrientationT rotQuaternion = rotation.getQuaternion();
    // Apply rotation as fixed rotation; multiplication from the left
    newPose.m_posPCS.m_pose.m_ori = rotQuaternion * startPose.m_pose.m_ori;
  }

  cmd::KinPose tempPoseACS {};

  auto trafoRes = m_cmd->runBwdTrafoJobList(newPose.m_posPCS, tempPoseACS, cmd::CoordSys::PCS, cmd::CoordSys::ACS);
  if (jobStatusFailed(trafoRes))
  {
    if (trafoRes == JobResult::ERR_TRAFO_UNREACHABLE)
    {
      return KinJogLimitHelperResult::NOT_REACHABLE;
    }
    rootCause = RootCauseTrafoError {newPose.m_posPCS, false, trafoRes};
    return KinJogLimitHelperResult::ERROR_ERROR;
  }

  memcpy(newPose.m_posACS, tempPoseACS.m_axes, sizeof(double) * MAX_AXES_PER_KIN);
  return endOfInterpolation ? KinJogLimitHelperResult::END_OF_INTERPOLATION : KinJogLimitHelperResult::OK_OK;
}

bool KinJogLimitHelper::isMotionGood(const PosPair& startPose, const PosPair& targetPose, RootCause& rootCause)
{
  // First, we check the motion related to the basic work area (if one is defined).
  // If none is defined, just return COMPLETELY_INSIDE.
  // Note: It might be okay, to be outside the basic work area, when the motion leads back to allowed space.
  auto checkRes = m_safeZonesIF ? m_safeZonesIF->checkMoveForBasicWorkArea(startPose.m_posPCS.m_pose.m_pos, targetPose.m_posPCS.m_pose.m_pos) :
                                  BasicWorkAreaCheck::OK_COMPLETELY_INSIDE;
  switch (checkRes)
  {
    case BasicWorkAreaCheck::OK_COMPLETELY_INSIDE:
      break;
    case BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO:
      break;
    case BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY:
      rootCause = RootCauseSafeZone {m_safeZonesIF->getBasicWorkAreaName(), DETAILED_DIAG_SAFEZONE_BASIC_WORKAREA_LEFT, startPose.m_posPCS};
      return false;
    case BasicWorkAreaCheck::ERR_ERROR:
    default:
      rootCause = RootCauseGenericError {"Error in SafeZone check", DETAILED_DIAG_MATH_ERROR, startPose.m_posPCS};
      return false;
  }
  // is there any axis, that moves outside its limits?
  for (std::uint8_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (m_kinAxsCfg->get().m_axsCfg[i])
    {
      auto workPosStart = startPose.m_posACS[i];
      auto workPosTarg = targetPose.m_posACS[i];

      // we have to map the work pos into modulo range, when its a modulo axis
      if (m_kinAxsCfg->get().m_axsCfg[i]->getAxisModulo())
      {
        workPosStart = modulo::Modulo::calcModulo(workPosStart, m_kinAxsCfg->get().m_axsCfg[i]->getAxisModuloValue());
        workPosTarg = modulo::Modulo::calcModulo(workPosTarg, m_kinAxsCfg->get().m_axsCfg[i]->getAxisModuloValue());
      }

      const motion::core::cfg::AxsLimT& axsLim = m_kinAxsCfg->get().m_axsCfg[i]->getLim();

      if (!(workPosStart < axsLim.m_posMin - geo::STD_GEO_EPS) && !(workPosStart > axsLim.m_posMax + geo::STD_GEO_EPS))
      { // startPos is within limits
        if ((workPosTarg < axsLim.m_posMin - geo::STD_GEO_EPS) || (workPosTarg > axsLim.m_posMax + geo::STD_GEO_EPS))
        {
          // axis moves outside its limits
          rootCause = RootCauseAxsLimit {i, (workPosTarg < axsLim.m_posMin), (workPosTarg < axsLim.m_posMin) ? axsLim.m_posMin : axsLim.m_posMax};
          return false;
        }
        // start and target are within the limits --> continue with next axis
        continue;
      }

      // start is not within the axis limits; do we move more away?
      //if (distToNearerAxisLimit(axis, start.axes) > distToNearerAxisLimit(axis, target.axes))
      if (std::max(std::fabs(workPosStart - axsLim.m_posMin), std::fabs(workPosStart - axsLim.m_posMax))
          < std::max(std::fabs(workPosTarg - axsLim.m_posMin), std::fabs(workPosTarg - axsLim.m_posMax)))
      {
        // axis is outside its limits and moves more away
        rootCause = RootCauseAxsLimit {i, (workPosTarg < axsLim.m_posMin), (workPosTarg < axsLim.m_posMin) ? axsLim.m_posMin : axsLim.m_posMax};
        return false;
      }
    }
  }

  // Finally, check for any safe zone and work area violations.
  // Note, that the basic work area is ignored in this check, because its already handled.
  if (m_safeZonesIF)
  {
    std::uint32_t detailCode = 0;
    std::string safeZoneName = "";
    safe_zones::Uncovered uncovered = {0, 0};

    auto res = m_safeZonesIF->checkLinePCS(startPose.m_posPCS.m_pose.m_pos, targetPose.m_posPCS.m_pose.m_pos, detailCode, safeZoneName, uncovered);
    if (jobStatusFailed(res))
    {
      auto msg = safefmt::sprintf("Error in SafeZone check 0x%x", res);
      rootCause = RootCauseGenericError {msg, DETAILED_DIAG_MATH_ERROR, startPose.m_posPCS};
      return false;
    }
    if (res == JobResult::STS_CHECK_FAILED)
    {
      rootCause = RootCauseSafeZone {safeZoneName, detailCode, startPose.m_posPCS};
      return false;
    }
  }

  return true;   
}

JobResult KinJogLimitHelper::iterateToLimit(std::uint32_t lastIncrement, const StepIncrementFuncPtr& stepIncrementFct, PosPair& finalPose, RootCause& rootCause)
{
  // Abort the loop, when the distance between start and end is very small.
  double start = lastIncrement == 0 ? 0 : lastIncrement - 1;
  double end =   lastIncrement == 0 ? 1 : lastIncrement;

  RootCause rootCauseLocal {};
  stepIncrementFct(start, finalPose, rootCause);

  while (end - start > geo::STD_GEO_EPS)
  {
    // Calculate a "middle" position. This depends on the isAxisJog parameter.
    // isAxisJog == true --> use axis positions
    // isAxisJog == false --> use coordinates and orientation
    double midValue = (start + end) * 0.5;
    PosPair midPose {};
    switch (stepIncrementFct(midValue, midPose, rootCause))   // calculate the next position on the path
    {
      case KinJogLimitHelperResult::ERROR_ERROR:   // error info is in rootCause (set by stepIncrementFct)
        return JobResult::ERR_MATH;

      case KinJogLimitHelperResult::NOT_REACHABLE:   // error info is in rootCause (set by stepIncrementFct)
        end = midValue;
        break;

      default:
        // there is a new position calculated; axes and pose are there and can be checked
        if (isMotionGood(finalPose, midPose, rootCauseLocal))
        {
          start = midValue;
          finalPose = midPose;
        }
        else
        {
          end = midValue;
          rootCause = rootCauseLocal;
        }
        break;
    };
  }
  return JobResult::STS_OK;
}
