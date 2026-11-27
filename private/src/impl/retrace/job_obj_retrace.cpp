/// @file
///
/// @brief This header file is part of the motion library and implements the retrace job object
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "job_obj_retrace.h"

#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_kin_retrace_data.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
{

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



JobResult JobObjRetrace::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  if (jobListType != JobListTypes::JOB_JOBLISTTYPE_PREPARATION)
  {
    return JobResult::ERR_JOBLIST_IS_EMPTY;
  }

  return jobList->addJob([self = this]() { return self->logRetracePositionsAndPreventGarbageCollection();
                                         }, "JobObjRetrace::logRetracePositionsAndPreventGarbageCollection()", SectionNameList::g_endOfGeometryPrep.getID());
}

JobResult JobObjRetrace::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<std::pair<motion::core::job::JobResult, std::string>> results;
  results.push_back({ObjKinData::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjRetrace::logRetracePositionsAndPreventGarbageCollection()", m_kinData), "ObjKinData"});
  results.push_back({ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjRetrace::logRetracePositionsAndPreventGarbageCollection()", m_cmd), "ICmdPtr"});

  // There might be no geometry interface available (non-motion command). Just ignore the result of the registration in this case.
  (void)IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjRetrace::logRetracePositionsAndPreventGarbageCollection()", m_iGeoIf);

  return checkResultsVector(results);
}

motion::core::IAmCreatable* JobObjRetrace::createNew() const
{
  return new JobObjRetrace();
}

motion::core::IAmCreatable::IDType JobObjRetrace::getID() const
{
  return "motion::core::job::JobObjRetrace";
}

std::string JobObjRetrace::getJobString() const
{
  return "JobObjRetrace()";
}

JobResult JobObjRetrace::logRetracePositionsAndPreventGarbageCollection()
{
  if (!m_iGeoIf || !m_kinData || !m_cmd)
  {
    return JobResult::STS_OK;
  }

  auto& pointMgr = m_kinData->get()->getRetraceData().getPointMgr();
  if (pointMgr.empty())
  {
    // when no points have been stored yet, store the  start position of the own command (get via geometry interface)
    auto jobRes = storeStartPosition(pointMgr, *m_cmd->get(), *m_iGeoIf->get());
    if (jobStatusFailed(jobRes))
    {
      MOTION_CORE_TRACE_ERROR("Failed to store start pose of command for retrace logging (job result 0x%x)", jobRes);
      return jobRes;
    }
  }


  // when end position of the command (get via geometry interface) is different to the last stored position, store it too
  auto jobRes = storeEndPosition(pointMgr, *m_cmd->get(), *m_iGeoIf->get());
  if (jobStatusFailed(jobRes))
  {
    MOTION_CORE_TRACE_ERROR("Failed to store end pose of command for retrace logging (job result 0x%x)", jobRes);
    return jobRes;
  }


  return job::JobResult::STS_OK;
}

JobResult JobObjRetrace::storeStartPosition(IRetracePointMgr& pointMgr, cmd::ICmd& cmd, IGeometryRead& geoIf)
{
  // read start pose of the command (get via geometry interface)
  motion::core::cmd::KinPose startPose;
  auto jobRes = geoIf.getGeoKinPoseStart(startPose);
  if (jobStatusFailed(jobRes))
  {
    MOTION_CORE_TRACE_ERROR("Failed to get start pose of command for retrace logging (job result 0x%x)", jobRes);
    return jobRes;
  }

  // todo: transform endPose to recording COS (maybe WCS?)

  // store start pose of the command in the retrace point manager (this will also set the flag for PREVENT_GARBAGE_COLLECTION in the command frame)
  pointMgr.addPoint(cmd.getFrame(), startPose.m_pose);

  return job::JobResult::STS_OK;
}

JobResult JobObjRetrace::storeEndPosition(IRetracePointMgr& pointMgr, cmd::ICmd& cmd, IGeometryRead& geoIf)
{
  // read start pose of the command (get via geometry interface)
  motion::core::cmd::KinPose endPose;
  auto jobRes = geoIf.getGeoKinPoseEnd(endPose);
  if (jobStatusFailed(jobRes))
  {
    MOTION_CORE_TRACE_ERROR("Failed to get end pose of command for retrace logging (job result 0x%x)", jobRes);
    return jobRes;
  }

  // todo: transform endPose to recording COS (maybe WCS?)


  // check, if the end pose is different to the last logged pose
  cmd::PoseT lastPose;
  cmd::ICmdFrame* lastCmdFrame;
  if (!pointMgr.getPointAtIdx(pointMgr.getNewestPointIdx(), lastCmdFrame, lastPose))
  {
    MOTION_CORE_TRACE_ERROR("Failed to read the last stored pose of retrace logging");
    return job::JobResult::ERR_DATA_NOT_EXIST;
  }
  if (geo::cmpPoseEql(lastPose, endPose.m_pose))
  {
    // when there is no difference to the last recorded pose, it makes no sense to log this one -> just return with OK
    return job::JobResult::STS_OK;
  }

  // the end pose is different than the last recorded pose -> log this one too (this will also set the flag for PREVENT_GARBAGE_COLLECTION in the command frame)
  pointMgr.addPoint(cmd.getFrame(), endPose.m_pose);

  return job::JobResult::STS_OK;
}



} // namespace motion::core::job
