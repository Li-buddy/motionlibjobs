/// @file
///
/// @brief This file is part of the motion library and defines a job object for
/// the radial acceleration limit for kinematics
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <format>

#include "job_obj_radial_acc_limit.h"

#include "motion/jobs/defines/job_section_defs.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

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

motion::core::IAmCreatable *JobObjRadialAccLimit::createNew() const
{
  return new JobObjRadialAccLimit();
}

motion::core::IAmCreatable::IDType JobObjRadialAccLimit::getID() const
{
  return "motion::core::job::JobObjRadialAccLimit";
}

std::string JobObjRadialAccLimit::getJobString() const
{
  auto lim = m_radialAccLimit.get();
  return std::format("radialAccLimit({:g})", lim);
}



JobResult JobObjRadialAccLimit::addJobsToJoblist(job::IJobList* /*jobList*/, job::JobListTypes /*jobListType*/)
{
  return JobResult::ERR_JOBLIST_IS_EMPTY;
}

JobResult JobObjRadialAccLimit::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  return cmd::OptRadialAccLimitData::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjRadialAccLimit", &m_radialAccLimit);
}

JobResult JobObjRadialAccLimit::setJobData(const IContainer* optValues)
{
  auto param = motion::core::cmd::OptRadialAccLimitData::safeCast(optValues);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  m_radialAccLimit = *param;
  return JobResult::STS_OK;
}

const motion::core::IContainer* JobObjRadialAccLimit::getJobData() const
{
  return &m_radialAccLimit;
}
