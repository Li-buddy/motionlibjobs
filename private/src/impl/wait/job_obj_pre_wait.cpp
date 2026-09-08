// ---------------------------------------------------------------------------
//
//! @file       job_obj_pre_wait.cpp
//!
//! @author     DC-AE/ENG6
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines the pre-wait object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_pre_wait.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"

#include "motion/core/extension/i_obj.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_data.h"

#include "motion/common/interface/i_dia.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/common/debug_trace.h"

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

JobResult JobObjPreWait::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // job registration for wait
  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] () { return self->clearAndCheckWaitActive(); }, "JobObjPreWait::clearAndCheckWaitActive()", job::SectionNameList::g_preWait.getID());
      break;

    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjPreWait::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult result = IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPreWait::clearAndCheckWaitActive()", m_iObjPtr);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  result = ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPreWait::clearAndCheckWaitActive()", m_cmd);
  if (jobStatusFailed(result))
  {
    return result;
  }

  return JobResult::STS_OK;
}

motion::core::IAmCreatable* JobObjPreWait::createNew() const
{
  return new JobObjPreWait();
}

motion::core::IAmCreatable::IDType JobObjPreWait::getID() const
{
  return "motion::core::job::JobObjPreWait";
}

JobResult JobObjPreWait::clearAndCheckWaitActive()
{
  auto cmd = m_cmd->get()->getFrame();

  cmd::ICmdFrame* preCmd = cmd->getOlder();
  if (!preCmd)
  {
    // no command in preparation buffer, so check active command
    preCmd = m_iObjPtr->get()->getActiveCommand();
  }

  // determine wait if is still active
  if (preCmd->getCmdState() < cmd::CmdState::CMD_STATE_DONE)
  {
    // previous command has not finished, 
    cmd->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::WAIT_ACTIVE, true);
    return JobResult::STS_PRE_WAIT_ACTIVE;
  }

  // clear wait flag
  cmd->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::WAIT_ACTIVE, false);
  auto prepTrigger = motion::jobs::ExtDepMgr::getInstance()->getPreparationTrigger();
  if (prepTrigger)
  {
    //Trigger preparation. After a preWait it could be possible that the preparation do not wakeup. See BUG 673219 Machine stops without Error
    MOTION_CORE_TRACE_MESSAGE("Command PreWait trigger the preparation");
    prepTrigger();
  }

  return JobResult::STS_OK;
}
