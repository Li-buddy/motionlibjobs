/// @file
///
/// @brief This file is part of the motion library and implemented the start position logic for the job object for the kinematics non buffered commands.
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

#include <algorithm>
#include <cmath>
#include <assert.h>

#include "job_obj_kin_nonbuffered_basic.h"

#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/ext_dep_mgr.h"

#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/math/interface/i_ipo_ivaj.h"

#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_axs_data.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/internal/i_obj_master.h"
#include "motion/core/internal/i_object_manager.h"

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

JobResult JobObjKinNonbufferedBasic::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->changeStartPosJob(); }, "JobObjKinNonbuffered::changeStartPosJob()", SectionNameList::g_initPrep.getID());
    jobList->addJob([self = this]() { return self->changeStartVelJob(); }, "JobObjKinNonbuffered::changeStartVelJob()", SectionNameList::g_dynamicsPreparationInit.getID());
    jobList->addJob([self = this]() { return self->checkStartVelJob(); }, "JobObjKinNonbuffered::checkStartVelJob()", SectionNameList::g_prepAddDynamics.getID());
    break;

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    result = JobResult::ERR_JOBLIST_IS_EMPTY;
    break;

  default:
    result = JobResult::ERR_JOB_NOT_FOUND;
    break;
  }

  return result;
}

JobResult JobObjKinNonbufferedBasic::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;

  // written in execution jobs
  result.push_back(KinStartPos::registerPublish(handler, &SectionNameList::g_modStartPos, "JobObjKinNonbuffered::changeStartPosJob()", &m_immediateStartPosACS));
  result.push_back(RequestedPathVelStart::registerPublish(handler, &SectionNameList::g_dynamicsPreparationInit, "JobObjKinNonbuffered::changeStartVelJob()", &m_pathStartVel));

  return checkResultsVector(result);
}

JobResult JobObjKinNonbufferedBasic::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  const IObjPtr* iObjPtr {};
  const ICmdPtr* iCmd {};

  result.push_back(ObjKinData::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinNonbuffered::changeStartPosJob()", m_kinData));
  result.push_back(KinematicsPos::registerRead(handler, &job::SectionNameList::g_geometryACSReady, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinNonbuffered::changeStartVelJob()", m_geoIpoPos));
  result.push_back(IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinNonbuffered::changeStartVelJob()", iObjPtr));
  result.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinNonbuffered::changeStartVelJob()", iCmd));

  NoBlendingToPrevCmd* noBlendToPrevCmd {};
  (void)NoBlendingToPrevCmd::registerReadMutable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinNonbuffered::registerInputs()", noBlendToPrevCmd);
  if (noBlendToPrevCmd)
  {
    noBlendToPrevCmd->set(true);   // prevent blending to the previous command
  }

  m_iObj = iObjPtr ? iObjPtr->get() : nullptr;
  m_iKinCmd = iCmd ? iCmd->get()->toIKinCmd() : nullptr;

  JobResult jobRes;
  //optional job data. Only non-buffered commands using the IVAJ publish IZoneMgr 
  jobRes = IZoneMgr::readWhenAvailable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, m_iZoneMgr);
  if (jobStatusFailed(jobRes) && (jobRes != motion::core::job::JobResult::ERR_DATA_NEVER_WRITTEN))
  {
    return jobRes;
  }
  return checkResultsVector(result);
}

JobResult JobObjKinNonbufferedBasic::changeStartPosJob()
{
  const double* ipoPos = m_kinData->get()->getIpoPos();
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    m_immediateStartPosACS.getRef().m_axes[i] = ipoPos[i];
  }

  return JobResult::STS_OK;
}

JobResult JobObjKinNonbufferedBasic::changeStartVelJob()
{
  double velVectorIpo[MAX_AXES_PER_KIN] {};
  auto master = m_iObj->getMaster();
  auto objMgr = motion::jobs::ExtDepMgr::getInstance()->getObjectManager();
  for (std::uint32_t idx = 0; idx < MAX_AXES_PER_KIN; ++idx)
  {
    if (master->isSlaveAssigned(idx))
    {
      const char* slaveName = master->getSlaveName(idx);
      IObj* axsObj = objMgr->findObject(slaveName, ObjectType::AXIS);
      if (!axsObj)
      {
        MOTION_CORE_TRACE_ERROR("Did not find the axis %s.", slaveName);
        return JobResult::ERR_NOK;
      }

      velVectorIpo[idx] = axsObj->toIObjAxs()->getData()->getIpoVel();
    }
  }

  auto res = m_iKinCmd->runGeometryJobList(START_DIR_PROBE_LENGTH);
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Could not run geometry JobList. Result: 0x%x", res);
    return JobResult::ERR_NOK;
  }
  double startDir[MAX_AXES_PER_KIN];
  getStartDir(startDir, m_geoIpoPos->get().m_axes);
  std::uint32_t mostDominantAxisIdx = getMostDominantAxisIdx(startDir);
  double maxPathVelStart = 0.0;
  if ((fabs(velVectorIpo[mostDominantAxisIdx]) > STD_EPS) && (fabs(startDir[mostDominantAxisIdx]) > STD_EPS))
  {
    maxPathVelStart = velVectorIpo[mostDominantAxisIdx] / startDir[mostDominantAxisIdx] / std::max(0.1, m_kinData->get()->getOverrideValueUser());
  }
  m_pathStartVel.set(maxPathVelStart);

  return JobResult::STS_OK;
}

std::uint32_t JobObjKinNonbufferedBasic::getMostDominantAxisIdx(const double* axsVal)
{
  std::uint32_t res {};
  double greatestAbsValue {};
  for (std::uint32_t idx = 0; idx < MAX_AXES_PER_KIN; ++idx)
  {
    if (fabs(axsVal[idx]) > greatestAbsValue)
    {
      greatestAbsValue = fabs(axsVal[idx]);
      res = idx;
    }
  }
  return res;
}

void JobObjKinNonbufferedBasic::getStartDir(double* startDir, const double* incPos)
{
  const auto& sp = m_immediateStartPosACS.getRef().m_axes;
  for (std::uint32_t idx = 0; idx < MAX_AXES_PER_KIN; ++idx)
  {
    startDir[idx] = (incPos[idx] - sp[idx]) / START_DIR_PROBE_LENGTH;
  }
}

JobResult JobObjKinNonbufferedBasic::checkStartVelJob()
{
  if (m_iZoneMgr)
  {
    const motion::core::ipo::Zone* zone = m_iZoneMgr->get()->getFirstZoneOfCmd();

    // Bug 610494: Exception non buffered move rel with zero way
    // zone can be nullptr, when there is no way to interpolate (e.g. with a MoveRel(0,0,0))
    if (zone)
    {
      m_pathStartVel.set(std::min(m_pathStartVel.get(), zone->m_limitTrajectory.m_velStart));
    }
  }

  return JobResult::STS_OK;
}
