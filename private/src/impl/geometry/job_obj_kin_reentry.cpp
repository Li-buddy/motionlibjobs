/// @file
///
/// @brief This header file is part of the motion library and implements the ReEntry job object
/// to provide the ReEntry aproach point (start, break, end)
/// The jobObject is only used in the command KinCmdCyclicSetPointPCS.
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "job_obj_kin_reentry.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_kin_reentry_data.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/jobs/defines/job_data_defs.h"
// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace ::motion::core::job;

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



JobResult JobObjKinReEntry::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] ()  {  return self->prepareTargetPos(); }, "JobObjKinReEntry::prepareTargetPos()", SectionNameList::g_modifyEndPos.getID());
      break;
    default:
      break;
  }

  return result;
}

JobResult JobObjKinReEntry::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  results.push_back(IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinReEntry::prepareTargetPos()", m_iObjPtr));
  results.push_back(ObjKinData::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinReEntry::prepareTargetPos()", m_kinData));
  results.push_back(ObjKinCfg::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinReEntry::prepareTargetPos()", m_kinCfg));
  results.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_modifyEndPos, SectionMatchMode::MATCH_SECTION_BEFORE,        "JobObjKinReEntry::prepareTargetPos()", m_cmd));
  results.push_back(cmd::kin::KinCmdReentryData::registerRead(handler, &SectionNameList::g_modifyEndPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinReEntry::prepareTargetPos()", m_cmdData));
  results.push_back(IGeometryReadWritePtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinReEntry::prepareTargetPos()", m_iGeoIf));
  results.push_back(motion::core::cmd::DynamicLimits::registerReadMutable(handler, &SectionNameList::g_modifyEndPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinReEntry::prepareTargetPos()", m_cmdDynamicLimits));

  auto badRes = std::find_if(results.begin(), results.end(), [] (JobResult res)
                             {
                               return jobStatusFailed(res);
                             });
  if (badRes != results.end())
  {
    return *badRes;
  }

  return JobResult::STS_OK;

}

motion::core::IAmCreatable* JobObjKinReEntry::createNew() const
{
  return new JobObjKinReEntry();
}

motion::core::IAmCreatable::IDType JobObjKinReEntry::getID() const
{
  return "motion::core::job::JobObjKinReEntry";
}

std::string JobObjKinReEntry::getJobString() const
{
  return "JobObjKinReEntry()";
}

JobResult JobObjKinReEntry::prepareTargetPos()
{
  auto& reEntryData = m_kinData->get()->getReEntryData();

  if (!m_reEntryRequested)
  {
    if (!reEntryData.isReEntryDataValid())
    {
      // no ASUB was started before, so there is no interruption point this command could return to
      MOTION_CORE_TRACE_ERROR("%s", "ReEntry command without valid re-entry data (no ASUB was started before)");
      return job::JobResult::ERR_NOK;
    }

    // Suspend the preparation for this kinematics, because the background thread modifies the command buffers. The
    m_iObjPtr->get()->toIObjKin()->setSuspendPreparationRequest(true);

    // Start the background thread, which re-creates the commands of the storage command buffer, determines the target
    // position of this command and moves the re-created commands back into the standard command buffer.
    reEntryData.requestReEntryCmdRecreation();
    m_reEntryRequested = true;

    // Until the background thread has finished, this command must not be prepared any further.
    return job::JobResult::STS_PRE_WAIT_ACTIVE;
  }

  const auto threadState = reEntryData.getThreadState();

  if (motion::core::data::IKinReEntryData::ThreadState::FAILED == threadState)
  {
    MOTION_CORE_TRACE_ERROR("%s", "ReEntry command failed, because the interrupted commands could not be re-created");
    return job::JobResult::ERR_NOK;
  }

  if (motion::core::data::IKinReEntryData::ThreadState::DONE != threadState)
  {
    // the background thread is still working
    return job::JobResult::STS_PRE_WAIT_ACTIVE;
  }

  // The background thread has finished its work, so its results can be taken over. This job runs in the section
  // MODIFY_END_POS.
  if (jobStatusFailed(determineTargetPos(reEntryData, m_cmdData->get().m_approachPointSelection)))
  {
    MOTION_CORE_TRACE_ERROR("%s", "Approach point selection failed!");
    return job::JobResult::ERR_NOK;
  }

  if (jobStatusFailed(takeOverDynamicLimits(reEntryData)))
  {
    MOTION_CORE_TRACE_WARNING("%s", "DynamicLimits from restart command not available!");
  }
  return job::JobResult::STS_OK;
}

JobResult JobObjKinReEntry::determineTargetPos(motion::core::data::IKinReEntryData &reEntryData, motion::core::cmd::ReEntryApproach approachPoint)
{
  if (!m_iGeoIf)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  if (approachPoint == motion::core::cmd::ReEntryApproach::USE_CONFIGURATION_VALUE)
  {
    approachPoint = m_kinCfg->get()->getKinReentryCfg().getApproachPoint();
  }

  switch (approachPoint)
  {
    case motion::core::cmd::ReEntryApproach::START_POINT:
      m_iGeoIf->get()->setGeoKinPoseEnd(reEntryData.getReEntryTargetKinPosePCS());
      break;
    case motion::core::cmd::ReEntryApproach::INTERRUPTED_POINT://ToDo: implement percent point approach
      m_iGeoIf->get()->setGeoKinPoseEnd(reEntryData.getInterruptedKinPosePCS());
      break;
    case motion::core::cmd::ReEntryApproach::END_POINT:
      m_iGeoIf->get()->setGeoKinPoseEnd(reEntryData.getReEntryTargetKinPosePCS()); // ToDo: set end point pose
      break;
    default:
      MOTION_CORE_TRACE_ERROR("%s", "Invalid approach point selection");
      return JobResult::ERR_NOK;
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinReEntry::takeOverDynamicLimits(const motion::core::data::IKinReEntryData& reEntryData)
{
  auto* restartCmd = reEntryData.getRestartCommandStorage();
  if (restartCmd == nullptr)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // Read the validated dynamic limits directly from the restart command's job data handler.
  // If the restart command does not publish DynamicLimits (e.g. MoveDirect), the result will
  // be an error and we keep the kinematics path limits already set in init().
  const motion::core::cmd::DynamicLimits* limitsPtr = nullptr;
  const auto result = motion::core::cmd::DynamicLimits::readWhenAvailable(
    restartCmd->getJobDataHandler(),
    &job::SectionNameList::g_cmdData,
    job::SectionMatchMode::MATCH_SECTION_EXACT,
    limitsPtr);

  if (job::jobStatusSucceeded(result) && (limitsPtr != nullptr))
  {
    m_cmdDynamicLimits->set(limitsPtr->get());
  }
  return JobResult::STS_OK;
}
