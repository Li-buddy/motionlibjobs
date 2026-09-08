/// @file
///
/// This file is part of the motion library and implements the JobObject for the tool selection (for kinematics command option).
///
/// SPDX-FileCopyrightText: Copyright (C) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_tool_data.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/base/defines/math_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/kinematics/interface/euler_angle.h"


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

JobResult JobObjToolData::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // job registration for tool offset
  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;  
    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjToolData::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  return IToolSelectPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjToolSelect::registerOutputs()", &m_iToolSelectPtr);
}

motion::core::IAmCreatable* JobObjToolData::createNew() const
{
  return new JobObjToolData();
}

motion::core::IAmCreatable::IDType JobObjToolData::getID() const
{
  return "motion::core::job::JobObjToolSelect";
}

std::string JobObjToolData::getJobString() const
{
  return std::string("setToolSelect(") + m_toolData.get().m_orgSetName + ")";
}


JobResult JobObjToolData::setJobData(const motion::core::IContainer* jobData)
{
  auto param = motion::core::cmd::OptTLD::safeCast(jobData);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // get job object data from container
  m_toolData = *param;

  return JobResult::STS_OK;
}

const motion::core::IContainer* JobObjToolData::getJobData() const
{
  return &m_toolData;
}

Eigen::Vector3d motion::core::job::JobObjToolData::getLenghthsVector() const
{
  return m_toolData.get().m_offset;
}

motion::core::cmd::OrientationT motion::core::job::JobObjToolData::getRotation() const
{
  return m_toolData.get().m_rotation;
}

motion::core::cmd::OriCap motion::core::job::JobObjToolData::getRotationCap() const
{
  return m_toolData.get().m_rotationCap;
}

double motion::core::job::JobObjToolData::getRadius() const
{
  return m_toolData.get().m_edgeRadius;
}

motion::core::cfg::ToolDataEdgeOri motion::core::job::JobObjToolData::getEdgeOri() const
{
  return m_toolData.get().m_edgeOri;
}

Eigen::Vector2d motion::core::job::JobObjToolData::getEdgeDir() const
{ 
  return determineEdgeDir(m_toolData.get().m_edgeOri);
}

const std::string& motion::core::job::JobObjToolData::getName()
{
  return m_toolData.get().m_orgSetName;
}

Eigen::Vector2d motion::core::job::JobObjToolData::determineEdgeDir(const motion::core::cfg::ToolDataEdgeOri edgeOri) const
{
  switch (edgeOri)
  {
    case motion::core::cfg::ToolDataEdgeOri::ORI1:
      return {1.0, 1.0};
    case motion::core::cfg::ToolDataEdgeOri::ORI2:
      return {-1.0, 1.0};
    case motion::core::cfg::ToolDataEdgeOri::ORI3:
      return {-1.0, -1.0};
    case motion::core::cfg::ToolDataEdgeOri::ORI4:
      return {1.0, -1.0};
    case motion::core::cfg::ToolDataEdgeOri::ORI5:
      return {1.0, 0.0};
    case motion::core::cfg::ToolDataEdgeOri::ORI6:
      return {0.0, 1.0};
    case motion::core::cfg::ToolDataEdgeOri::ORI7:
      return {-1.0, 0.0};
    case motion::core::cfg::ToolDataEdgeOri::ORI8:
      return {0.0, -1.0};
    case motion::core::cfg::ToolDataEdgeOri::NO_ORI: [[fallthrough]];
    default:
      return {0.0, 0.0};
  }
}
