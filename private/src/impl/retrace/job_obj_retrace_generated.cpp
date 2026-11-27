/// @file
///
/// @brief This header file is part of the motion library and implements the retrace generated job object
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

#include "job_obj_retrace_generated.h"

#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_retrace_point_mgr.h"

#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_kin_retrace_data.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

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



JobResult JobObjRetraceGenerated::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  if (!m_cmdOptParam.get().m_isEndOfPoints ||
      (jobListType != JobListTypes::JOB_JOBLISTTYPE_EXECUTION))
  {
    return JobResult::ERR_JOBLIST_IS_EMPTY;
  }

  return jobList->addJob([self = this]() { return self->checkInterpolationDone(); },
                         "JobObjRetraceGenerated::checkInterpolationDone()", SectionNameList::g_execGeometry.getID());
}

JobResult JobObjRetraceGenerated::checkInterpolationDone()
{
  if (m_firstExecution)
  {
    m_firstExecution = false;
    if (m_kinData)
    {
      cmd::ICmdFrame* cmdFrame {};
      cmd::PoseT pose;
      if (m_kinData->getRetraceData().getPointMgr().getPointAtIdx(m_cmdOptParam.get().m_retracePointIndex.second, cmdFrame, pose))
      {
        // store the command frame of the last retrace point (which points to the original command in the storage buffer),
        // so that it can be used for diagnosis and HMIs
        m_kinData->getRetraceData().setCmdInStorageRelatedToActiveRetraceMoveCmd(cmdFrame);
      }
    }
  }

  if (!m_iGeoIf || !m_ipoLengthExec)
  {
    // should never happen, but just to be sure (this would mean, that the path ends at a non-motion command, so no interpolation is done - but this cannot be)
    return JobResult::STS_OK;
  }

  double ipoLength;
  JobResult res = m_iGeoIf->get()->getGeoIpoLength(ipoLength);
  if (jobStatusFailed(res))
  {
    return res;
  }

  if ((m_ipoLengthExec->get() >= ipoLength - geo::STD_GEO_MIN_CMD_IPO_WAY) && !m_msgGenerated)
  {
    // interpolation done and stop condition occured -> create a message
    // todo: add dedicated diagnosis
    m_diag->setNewDiag(MAIN_DIAG_MOTION_CORE_CMDKIN_JOG_MESSAGE, DETAILED_DIAG_JOG_POS_LIMIT_REACHED, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "End of retrace path");
    m_diag->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    m_msgGenerated = true;
  }

  return JobResult::STS_OK;
}

JobResult JobObjRetraceGenerated::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<std::pair<motion::core::job::JobResult, std::string>> results;
  const IObjPtr* objPtr {};
  results.push_back({IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjRetraceGenerated::registerInputs()", objPtr), "IObjPtr"});
  const ObjKinData* kinDataPtr {};
  results.push_back({ObjKinData::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjRetraceGenerated::registerInputs()", kinDataPtr), "ObjKinData"});
  results.push_back({ICmdPtr::registerRead(handler, &SectionNameList::g_calcTargetPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::calculateJogTargetPos()", m_cmd), "ICmdPtr"});

  // There might be no geometry interface available (non-motion command). Just ignore the result of the registration in this case.
  (void)IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjRetraceGenerated::checkInterpolationDone()", m_iGeoIf);
  (void)InterpolatedLength::registerRead(handler, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjRetraceGenerated::checkInterpolationDone()", m_ipoLengthExec);

  if (objPtr)
  {
    m_diag = objPtr->get()->getDiagnosis();
  }
  if (kinDataPtr)
  {
    m_kinData = kinDataPtr->get();
  }

  return checkResultsVector(results);
}

JobResult JobObjRetraceGenerated::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // outputs of geometry joblist
  return RetracePointIdx::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjRetraceGenerated::registerOutputs()", &m_retracePointIdx);
}

motion::core::IAmCreatable* JobObjRetraceGenerated::createNew() const
{
  return new JobObjRetraceGenerated();
}

motion::core::IAmCreatable::IDType JobObjRetraceGenerated::getID() const
{
  return "motion::core::job::JobObjRetraceGenerated";
}

std::string JobObjRetraceGenerated::getJobString() const
{
  const char* isEndTxt = m_cmdOptParam.get().m_isEndOfPoints ? ", End" : "";
  return std::format("JobObjRetraceGenerated({}/{}{})", m_cmdOptParam.get().m_retracePointIndex.first, m_cmdOptParam.get().m_retracePointIndex.second, isEndTxt);
}

JobResult JobObjRetraceGenerated::setJobData(const motion::core::IContainer* jobData)
{
  auto param = motion::core::cmd::OptRetraceGeneratedData::safeCast(jobData);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // get job object data from container
  m_cmdOptParam = *param;
  m_retracePointIdx.set(m_cmdOptParam.get().m_retracePointIndex);   // provide as JobData (can then be read from other functions)

  return JobResult::STS_OK;
}

const motion::core::IContainer* JobObjRetraceGenerated::getJobData() const
{
  return &m_cmdOptParam;
}



} // namespace motion::core::job
