/// @file
///
/// @brief This file is part of the motion library and implement the job object for the kinematics non buffered commands (start position as well as chasing ipo).
/// 
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/SIGaYw">https://inside-docupedia.bosch.com/confluence/x/SIGaYw</a>
///
/// SPDX-FileCopyrightText: Copyright (c) 2021-2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "job_obj_kin_nonbuffered.h"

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

JobResult JobObjKinNonbuffered::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  auto res1 = m_startPosJobObj.addJobsToJoblist(jobList, jobListType);
  auto res2 = m_chasingJobObj.addJobsToJoblist(jobList, jobListType);
  return jobStatusFailed(res1) ? res1 : res2;
}

JobResult JobObjKinNonbuffered::registerOutputs(IJobDataHandler *handler)
{
  auto res1 = m_startPosJobObj.registerOutputs(handler);
  auto res2 = m_chasingJobObj.registerOutputs(handler);
  return jobStatusFailed(res1) ? res1 : res2;
}

JobResult JobObjKinNonbuffered::registerInputs(IJobDataHandler *handler)
{
  auto res1 = m_startPosJobObj.registerInputs(handler);
  auto res2 = m_chasingJobObj.registerInputs(handler);
  return jobStatusFailed(res1) ? res1 : res2;
}

motion::core::IAmCreatable *JobObjKinNonbuffered::createNew() const
{
  return new JobObjKinNonbuffered();
}

motion::core::IAmCreatable::IDType JobObjKinNonbuffered::getID() const
{
  return "motion::core::job::JobObjKinNonbuffered";
}

std::string JobObjKinNonbuffered::getJobString( ) const
{
  return "nonBufferedCmd";
}
