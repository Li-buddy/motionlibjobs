// ---------------------------------------------------------------------------
//
//! @file       ipo_kin_async_safe_area.cpp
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
//! This file is part of the motion library and implements some helper functions
//! for the very special interpolator for the KinMoveDirectAsync and the safe area monitoring.
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>

#include "motion/jobs/defines/job_statusdefs.h"

#include "ipo_kin_async_safe_area.h"

#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/common/debug_trace.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::ipo;
using namespace motion::core::job;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

const double TIME_DIFF_IGNORE = 0.01;    ///< ignore all intermediate points for the additional safe zone check, that are 10ms after the start of the motion or 10ms before its end

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobResult IpoKinAsyncSafeArea::calcAdditionalSafeZoneLines(cmd::kin::IKinCmd* kinCmd, const cmd::KinPose& startPCS, const cmd::KinPose& endPCS, IIpoKinAsync& ipo, std::vector<cmd::SafeZoneLineT>& lines, dia::IDia* dia)
{
  // get the time stamps when the single underlaying interpolators are finished
  auto finishTimes = ipo.getAxsFinishTimes();
  for (const auto& endTime : finishTimes)
  {
    auto difTotalTime = fabs(endTime - ipo.getTotalTime());
    if ((endTime > TIME_DIFF_IGNORE) && (difTotalTime > TIME_DIFF_IGNORE))
    {
      // this is some simple heuristics:
      // we require the start of the break ramp of the axis, but this is hard to get.
      // the exact value will be between 50% and 100% of the endTime --> so we just use 75% (which should be good enough)
      double startBrakeRamp = endTime * 0.75;
      cmd::KinPose midPosBrakeRamp;
      cmd::KinPose midPosEnd;
      JobResult res;
      if (jobStatusFailed(res = getPCSPosition(kinCmd, ipo, startBrakeRamp, midPosBrakeRamp, dia)) || jobStatusFailed(res = getPCSPosition(kinCmd, ipo, endTime, midPosEnd, dia)))
      {
        MOTION_CORE_TRACE_ERROR("Can't calculate mid positions");
        return res;
      }

      // finally, add a line to the safe zone check from start to mid pos brake start
      lines.push_back({startPCS, midPosBrakeRamp});
      // ..and a second from mid pos brake start to the mid pos end
      lines.push_back({midPosBrakeRamp, midPosEnd});
      // ..and a third one from mid pos end to the command end
      lines.push_back({midPosEnd, endPCS});
    }
  }

  // now get the positions when the single underlaying interpolators are finished assuming an equal constant velocity
  auto finishPos = ipo.getAxsFinishPositionsConstVel();
  if (!finishPos.empty())
  {
    finishPos.pop_back();       // remove the last entry, because this is the commanded target position
  }
  for (const auto& endPos : finishPos)
  {
    cmd::KinPose endPosPCS;
    auto jobRes = kinCmd->runFwdTrafoJobList(endPos, endPosPCS);
    if (job::jobStatusFailed(jobRes))
    {
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                      (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, kinCmd->toICmd()->getFrame()->getSourceInfo(),
                      __FILE__, __FUNCTION__, __LINE__);
      return jobRes;
    }
    // now add a line to the safe zone check from start to end pos PCS
    lines.push_back({startPCS, endPosPCS});
    // ..and a second one from mid pos end to the command end
    lines.push_back({endPosPCS, endPCS});
  }

  return JobResult::STS_OK;
}

JobResult IpoKinAsyncSafeArea::getPCSPosition(cmd::kin::IKinCmd* kinCmd, IIpoKinAsync& ipo, double time, cmd::KinPose& PCSPos, dia::IDia* dia)
{
  double pos;
  double vel;
  double acc;
  double jrk;
  cmd::KinPose kinPos1;

  // get the kinematics position of a single timestamp
  auto res = ipo.execute(time, &pos, &vel, &acc, &jrk);
  if (ipoStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Execution call failed with 0x0%x; time=%f", static_cast<std::uint32_t>(res), time);
    return JobResult::ERR_MATH;
  }
  ipo.updatePos(kinPos1.m_axes);

  // convert the intermediate position into PCS (because the safe zone check expectes PCS positions)
  auto jobRes = kinCmd->runFwdTrafoJobList(kinPos1, PCSPos);
  if (jobStatusFailed(jobRes))
  {
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                    (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, kinCmd->toICmd()->getFrame()->getSourceInfo(),
                    __FILE__, __FUNCTION__, __LINE__);
  }
  return jobRes;
}
