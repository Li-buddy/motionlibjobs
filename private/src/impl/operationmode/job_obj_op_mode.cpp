/// @file
///
/// This file is part of the motion library and defines a job object for
/// the operation mode handling of the axis 
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_op_mode.h"

#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"

#include "motion/common/interface/i_capability_mgr.h"
#include "motion/common/interface/i_dia.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/core/extension/i_axisprofile_adapter.h"
#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/extension/i_axs_data.h"
#include "motion/core/extension/i_obj.h"
#include "motion/jobs/interface/i_axs_cmd.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::opmode;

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

motion::core::job::JobResult JobObjOpMode::addJobsToJoblist(motion::core::job::IJobList* jobList, motion::core::job::JobListTypes jobListType)
{
  job::JobResult result = job::JobResult::STS_OK;

  if (!jobList)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    // add joblist
    jobList->addJob([self = this]() { return self->switchOperationMode(); }, "JobObjOpMode::switchOperationMode()", job::SectionNameList::g_preExecOpMode.getID());
    break;

  case job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
  case job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    result = job::JobResult::ERR_JOBLIST_IS_EMPTY;
    break;

  default:
    result = job::JobResult::ERR_JOB_NOT_FOUND;
    break;
  }

  return result;
}

motion::core::job::JobResult JobObjOpMode::registerInputs(motion::core::job::IJobDataHandler *handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  std::vector<job::JobResult> result;

  // written in pre execution jobs
  result.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjOpMode::switchOpMode()", m_iObjPtr));
  result.push_back(TargetAxisOperationMode::registerRead(handler, &job::SectionNameList::g_preExecOpMode, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjOpMode::switchOpMode()", m_targetOperationMode));
  result.push_back(ICmdPtr::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjOpMode::switchOpMode()", m_iCmdPtr));

  auto badRes = std::find_if(result.begin(), result.end(), [](job::JobResult res) { return jobStatusFailed(res); });
  if (badRes == result.end())
  {
    // optional job data (when not available, m_cmdMainDiag is nullptr)
    (void)CmdMainDiagnosis::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjOpMode::switchOpMode()", m_cmdMainDiag);

    m_opModeSwitchTimeout = OpModeSwitchHelper::getDefaultSwitchTimeoutInCycles(m_iObjPtr);
    return job::JobResult::STS_OK;
  }
  return *badRes;
}

motion::core::IAmCreatable *JobObjOpMode::createNew() const
{
  return new JobObjOpMode();
}

motion::core::IAmCreatable::IDType JobObjOpMode::getID() const
{
  return "motion::core::opmode::JobObjOpMode";
}

std::string JobObjOpMode::getJobString() const
{
  return "operationModeSwitch";
}

motion::core::job::JobResult JobObjOpMode::switchOperationMode()
{
  auto objAxs = m_iObjPtr->get()->toIObjAxs();
  auto targetMode = m_targetOperationMode->get();
  
  std::uint32_t cmdMainDiag = m_cmdMainDiag ? m_cmdMainDiag->get() : 0;
  return OpModeSwitchHelper::opModeSwitchWithCheck(objAxs, targetMode, m_context, cmdMainDiag,
                                                   m_iCmdPtr->get()->getFrame()->getSourceInfo(),
                                                   m_iCmdPtr->get()->toIAxsCmd()->getCmdType(), m_opModeSwitchTimeout);
}
