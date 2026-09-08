// ---------------------------------------------------------------------------
//
//! @file       job_obj_cont_motion.cpp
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
//! This file is part of the motion library and implements the job object for
//! continuous motion over multiple commands.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_list.h"
#include "motion/common/debug_trace.h"

#include "job_obj_cont_motion.h"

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

JobResult JobObjContMotion::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
  {
    JobResult res1 = m_cmdTransition.addJobsToPrepare(jobList);
    JobResult res2 = m_prepZones.addJobsToPrepare(jobList);
    return jobStatusFailed(res1) ? res1 : res2;
  }

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
  case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    return JobResult::ERR_JOBLIST_IS_EMPTY;

  default:
    return JobResult::ERR_JOB_NOT_FOUND;
  }
}

JobResult JobObjContMotion::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult res1 = m_cmdTransition.registerInputs(handler);
  JobResult res2 = m_prepZones.registerInputs(handler);
  return jobStatusFailed(res1) ? res1 : res2;
}

JobResult JobObjContMotion::registerOutputs(IJobDataHandler* handler)
{
  return !handler ? JobResult::ERR_INVALID_POINTER : m_cmdTransition.registerOutputs(handler);
}

std::string JobObjContMotion::getJobString() const
{
  return "contMotion()";
}

motion::core::IAmCreatable* JobObjContMotion::createNew() const
{
  return new JobObjContMotion();
}

motion::core::IAmCreatable::IDType JobObjContMotion::getID() const
{
  return JOB_OBJ_CONT_MOTION_ID;
}

void JobObjContMotion::setCmdStartTransitionVel(double vel)
{
  m_cmdTransition.setCmdStartTransitionVel(vel);
}
