/// @file
///
/// This file is part of the motion library and implements the job object to
/// modify the resulting path parameter based on a given feedGroup.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cmath>
#include <cassert>
#include "job_obj_feedgroup.h"

#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"

#include "motion/common/debug_trace.h"

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_job_datahandler.h"

#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"

#include "motion/base/defines/motionsystem_defs.h"

#include "motion/common/interface/i_dia.h"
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

JobResult JobObjFeedGroup::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch ( jobListType )
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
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

JobResult JobObjFeedGroup::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  m_iJOFeedGroupPtr.set(this);

  std::vector<JobResult> result;
  result.push_back(IJobObjFeedGroupPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjFeedGroup::registerOutputs()", &m_iJOFeedGroupPtr));
  return checkResultsVector(result);
}

JobResult JobObjFeedGroup::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  const IObjPtr* iObjPtr {};
  JobResult result = IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjFeedGroup::registerInputs()", iObjPtr);
  if (jobStatusFailed(result))
  {
    return result;
  }
  
  // read the feedGroup from the kinematics cfg if the eternal option is active
  if (m_jobContainer.get().m_isEternal)
  {
    assert(iObjPtr); // should always a valid pointer
    assert(iObjPtr->get());

    cfg::FeedGroup feedGroup = iObjPtr->get()->toIObjKin()->getKinCfg()->getFeedGroup();
    //set the cfg parameter as active parameter
    m_jobContainer.getRef().m_feedgroup = feedGroup;
  }

  return result;
}

motion::core::IAmCreatable *JobObjFeedGroup::createNew() const
{
  return new JobObjFeedGroup();
}

motion::core::IAmCreatable::IDType JobObjFeedGroup::getID() const
{
  return "motion::core::job::JobObjFeedGroup";
}


JobResult JobObjFeedGroup::setJobData(const IContainer* jobData)
{
  auto param = motion::core::cmd::OptFeedGroup::safeCast(jobData);
  if (!param)
  {
    MOTION_CORE_TRACE_ERROR("Invalid parameter type! Found %u, expected %u.", jobData ? jobData->getID() : 0, motion::core::cmd::OptFeedGroup::getMyID());
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // save the parameters local
  m_jobContainer = *param;
  return JobResult::STS_OK;
}

JobResult JobObjFeedGroup::checkParameter(const motion::core::IContainer* optValues, dia::IDia* diagnosis) const
{
  auto param = motion::core::cmd::OptFeedGroup::safeCast(optValues);
  if (!param)
  {
    MOTION_CORE_TRACE_ERROR("Invalid parameter type! Found %u, expected %u.", optValues ? optValues->getID() : 0, motion::core::cmd::OptFeedGroup::getMyID());
    return JobResult::ERR_INVALID_PARAMETER;
  }

  //check for an invalid feedGroup
  if (param->get().m_feedgroup >= cfg::FeedGroup::COUNT)
  {
    diagnosis->clear();
    diagnosis->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_GENERAL, DETAILED_DIAG_CMD_OPT_INVALID_PARAM, __FILE__, __FUNCTION__, __LINE__);
    diagnosis->setDescriptionFmt("Invalid feedGroup! Found: %s.", cfg::feedGroupToString(param->get().m_feedgroup));
    return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}


const motion::core::IContainer* JobObjFeedGroup::getJobData() const
{
  return &m_jobContainer;
}

JobResult JobObjFeedGroup::stripKinPose(cmd::KinPose& kinPose)
{
  auto feedgroup = m_ovrFeedGroup.value_or(m_jobContainer.get().m_feedgroup);
  switch (feedgroup)
  {
    case cfg::FeedGroup::FG_XYZ:
      //feedGroup contains position -> reset orientation and axes
      kinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0};
      std::memset(kinPose.m_axes, 0, sizeof(kinPose.m_axes));
      break;
    case cfg::FeedGroup::FG_XYZ_A:
      //feedGroup contains position and axes -> reset orientation
      kinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0};
      break;
    case cfg::FeedGroup::FG_XYZ_O:
      //feedGroup contains position and orientation -> reset axes
      std::memset(kinPose.m_axes, 0, sizeof(kinPose.m_axes));
      break;
    case cfg::FeedGroup::FG_XYZ_O_A:
      //feedGroup contains position, orientation and axes -> do nothing
      break;
    default:
      MOTION_CORE_TRACE_ERROR("Not allowed feedGroup");
      return JobResult::ERR_NOK;
  }
  return JobResult::STS_OK;
}

JobResult JobObjFeedGroup::checkPartOfFeedGroup(bool &isPart, KinPoseSubset const subset) const
{

  auto feedgroup = m_ovrFeedGroup.value_or(m_jobContainer.get().m_feedgroup);

  isPart = false; //initialize with false -> not a part of feedGroup
  switch (subset)
  {
    case KinPoseSubset::POSITION:        ///< just the position values are part of the subset
      isPart = true; //POSITION is part of all feedGroups
      break;
    case KinPoseSubset::ORIENTATION:     ///< just the orientation values are part of the subset
       //check if the feedGroup has orientation values
      if ((feedgroup == cfg::FeedGroup::FG_XYZ_O) || (feedgroup == cfg::FeedGroup::FG_XYZ_O_A))
      {//feedGroup has orientation values
        isPart = true;
      }
      break;
    case KinPoseSubset::ADD_AXES:   //just the additional/auxiliary axes values are part of the subset
      //check if the feedGroup has additional/auxiliary axes
      if ((feedgroup == cfg::FeedGroup::FG_XYZ_A) || (feedgroup == cfg::FeedGroup::FG_XYZ_O_A))
      { //feedGroup has additional/auxiliary axes
        isPart = true;
      }
      break;
    default:
      MOTION_CORE_TRACE_ERROR("Unknown subset type");
      return JobResult::ERR_INVALID_PARAMETER;
  }
  return JobResult::STS_OK;
}

JobResult JobObjFeedGroup::overwriteFeedGroup(cfg::FeedGroup feedGroup)
{
  if (feedGroup != m_jobContainer.get().m_feedgroup)
  {
    m_ovrFeedGroup = feedGroup;
  }
  return JobResult::STS_OK;
}

JobResult JobObjFeedGroup::addToFeedGroup(KinPoseSubset addSubset)
{
  auto feedgroup = m_ovrFeedGroup.value_or(m_jobContainer.get().m_feedgroup);

  switch (feedgroup)
  {
  case cfg::FeedGroup::FG_XYZ:
    if (KinPoseSubset::ADD_AXES == addSubset) feedgroup = cfg::FeedGroup::FG_XYZ_A;
    if (KinPoseSubset::ORIENTATION == addSubset) feedgroup = cfg::FeedGroup::FG_XYZ_O;
    break;

  case cfg::FeedGroup::FG_XYZ_O:
    if (KinPoseSubset::ADD_AXES == addSubset) feedgroup = cfg::FeedGroup::FG_XYZ_O_A;
    break;

  case cfg::FeedGroup::FG_XYZ_A:
    if (KinPoseSubset::ORIENTATION == addSubset) feedgroup = cfg::FeedGroup::FG_XYZ_O_A;
    break;

  case cfg::FeedGroup::FG_XYZ_O_A:
    // nothing to do here, because already complete feedgroup
    break;

  default:
    return JobResult::ERR_NOK;
  }

  return overwriteFeedGroup(feedgroup);
}

std::string JobObjFeedGroup::getJobString() const
{
  if (m_ovrFeedGroup)
  {
    return std::string("feedGroup(") + feedGroupToStringShort(m_jobContainer.get().m_feedgroup) + "[" + feedGroupToStringShort(m_ovrFeedGroup.value()) + "])";
  }
  return std::string("feedGroup(") + feedGroupToStringShort(m_jobContainer.get().m_feedgroup) + ")";
}

JobResult JobObjFeedGroup::mergeFeedGroupToKinPoseInfo(::motion::core::cmd::KinPoseInfo& kinPoseInfo) const
{
  bool isPartOfFG = false;
  checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::POSITION);
  if (!isPartOfFG)
  {
    kinPoseInfo.m_posCap = cmd::PosCap::NO_POS;
  }
  checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::ORIENTATION);
  if (!isPartOfFG)
  {
    kinPoseInfo.m_oriCap = cmd::OriCap::NO_ORI;
  }
  checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::ADD_AXES);
  if (!isPartOfFG)
  {
    for (size_t idx = 0u; idx < MAX_AXES_PER_KIN; ++idx)
    {
      // todo: Question all types or just rot and lin?
      kinPoseInfo.m_axisInfo[idx] = cmd::AxisInfo::NOT_ASSIGNED;
    }
  }
  return JobResult::STS_OK;
}

void JobObjFeedGroup::setFlagExtendedFG(bool flag)
{
  m_flagExtendedFG = flag;
}

bool JobObjFeedGroup::getFlagExtendedFG() const
{
  return m_flagExtendedFG;
}

void JobObjFeedGroup::setFactorExtendedFG(double factor)
{
  m_factorExtendedFG = factor;
}

double JobObjFeedGroup::getFactorExtendedFG() const
{
  return m_factorExtendedFG;
}
