/// @file
///
/// This implementation file is part of the motion library and implements a helper to callers of the geometry JobList.
///
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>

#include "geo_joblist_helper.h"

#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/defines/job_section_defs.h"

#include "motion/common/debug_trace.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
{

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------
      
// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------
      
// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Implementation of classes and structures
// ---------------------------------------------------------------------------

JobResult GeoJobListHelper::callGeoJobList(double way, double totalWay, cmd::kin::IKinCmd* cmd, std::optional<motion::core::cmd::PoseT>& poseMCS)
{
  if ((way < -motion::core::STD_EPS) || (way > totalWay + motion::core::STD_EPS))
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  const KinematicsPos* readPos {};
  double limWay = std::clamp(way, 0.0, totalWay);
  auto jobRes = cmd->runGeometryJobList(limWay);
  if (job::jobStatusSucceeded(jobRes))
  {
    return jobRes;
  }

  // error handling from here on
  if (jobRes == JobResult::ERR_TRAFO_UNREACHABLE)
  {
    // in case of unreachable position, try to read the pose in MCS at this way (if available)
    KinematicsPos::readWhenAvailable(cmd->toICmd()->getJobDataHandler(), &SectionNameList::g_geometryMCSReady, SectionMatchMode::MATCH_SECTION_BEFORE, readPos);
    if (!readPos)
    {
      MOTION_CORE_TRACE_ERROR("Can't run geometry job list at way %g; no MCSPos available; error 0x%x", way, jobRes);
      return jobRes;
    }

    poseMCS = readPos->get().m_pose;
    MOTION_CORE_TRACE_ERROR("Can't run geometry job list at way %g; MCSPos (%g;%g;%g); MCSOri (%g;%g;%g;%g); error 0x%x", way,
                            readPos->get().m_pose.m_pos.x(), readPos->get().m_pose.m_pos.y(), readPos->get().m_pose.m_pos.z(),
                            readPos->get().m_pose.m_ori.x(), readPos->get().m_pose.m_ori.y(), readPos->get().m_pose.m_ori.z(), readPos->get().m_pose.m_ori.w(),
                            jobRes);
    return jobRes;
  }

  // generic error, when its not handled above
  MOTION_CORE_TRACE_ERROR("Can't run geometry job list at way %g; error 0x%x", way, jobRes);
  return jobRes;
}


} // namespace motion::core::job
