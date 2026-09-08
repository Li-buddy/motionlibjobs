/// @file
///
/// This file is part of the motion library and implements the job object
/// for linear geometry additional axes.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_geo_linear_add_axes.h"
#include <cmath>
#include <format>

#include "motion/base/defines/ipo_defs.h"
#include "motion/common/debug_trace.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/kinematics/defines/cmd_kin_basic_types.h"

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

// ***********************************************************************
//   Implementation of IAmCreatable interface
// ***********************************************************************

motion::core::IAmCreatable* JobObjGeoLinearAddAxes::createNew() const
{
  return new JobObjGeoLinearAddAxes();
}


motion::core::IAmCreatable::IDType JobObjGeoLinearAddAxes::getID() const
{
  return "motion::core::job::JobObjGeoLinearAddAxes";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeoLinearAddAxes::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult result = JobResult::STS_OK;

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjGeoLinearAddAxes::registerOutputs( IJobDataHandler *handler )
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  JobResult result = IGeoAddAxesPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeoLinearAddAxes::registerOutputs()", &m_iGeoAddAxesPtr);

  return result;
}


JobResult JobObjGeoLinearAddAxes::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  
  JobResult result = IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoLinearAddAxes::registerInputs()", m_iObjPtr);
  if (jobStatusFailed(result))
  {
    return result;
  }

  m_rotToLinFactor = m_iObjPtr->get()->toIObjKin()->getKinCfg()->getRot2LinConversionFactor();

  return JobResult::STS_OK;
}


std::string JobObjGeoLinearAddAxes::getJobString() const
{
  std::string res("geoLinAddAxes(");

  double position[MAX_AXES_PER_KIN] {};
  getGeoAddAxesEnd(position);
  bool first = true;
  for (std::uint32_t i : m_iterAxes)
  {
    if (!first)
    {
      res += ",";
    }
    first = false;
    res += std::format("{}={:g}", cmd::meaningToString(static_cast<cmd::Meaning>(cmd::meaningIndex(cmd::Meaning::AX1) + i)), position[i]);
  }
  return res + ")";
}


// ***********************************************************************
//   Implementation of IGeoAddAxes interface
// ***********************************************************************

JobResult JobObjGeoLinearAddAxes::getGeoAddAxes(double pathWay, double* addAxesPos, PathReference ref)
{
  checkValidGeoData();
  
  if (!m_flagAddAxesMove)
  {
    // no add axes movement at current command
    std::memcpy(addAxesPos, m_startPos, sizeof(double) * MAX_AXES_PER_KIN);
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    pathWay = m_pathWayAddAxes - pathWay;
  }

  for (std::uint32_t i : m_iterAxes)
  {
    if (m_addAxesTypeInfo[i] == motion::core::cmd::AxisInfo::ROT_AXIS)
    {
      addAxesPos[i] = m_startPos[i] + pathWay * m_normedDeriv[i] / m_rotToLinFactor;
    }
    else
    {
      addAxesPos[i] = m_startPos[i] + pathWay * m_normedDeriv[i];
    }
  }

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearAddAxes::getGeoAddAxesStart(double* addAxesPos) const
{
  for (std::uint32_t i : m_iterAxes)
  {
      addAxesPos[i] = m_startPos[i];
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearAddAxes::getGeoAddAxesEnd(double* addAxesPos) const
{
  for (std::uint32_t i : m_iterAxes)
  {
      addAxesPos[i] = m_endPos[i];
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearAddAxes::getGeoAddAxesDeriv(double pathWay, double* deriv, motion::core::math::DerivOrder order, PathReference ref)
{
  checkValidGeoData();
  
  if (order == motion::core::math::DerivOrder::DER_0)
  {
    return getGeoAddAxes(pathWay, deriv, ref);
  }

  if (!m_flagAddAxesMove)
  {
    // no ori movement at current command
    std::memset(deriv, 0, sizeof(double) * MAX_AXES_PER_KIN);
    return JobResult::STS_OK;
  }

  for (std::uint32_t i : m_iterAxes)
  {
      switch (order)
      {
        case motion::core::math::DerivOrder::DER_1:
        {
          if (m_addAxesTypeInfo[i] == motion::core::cmd::AxisInfo::ROT_AXIS)
          {
            deriv[i] = m_normedDeriv[i] / m_rotToLinFactor;
          }
          else
          {
            deriv[i] = m_normedDeriv[i];
          }
          break;
        }
        default:
        {
          deriv[i] = 0.0;
          break;
        }
      }
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearAddAxes::getGeoParamMax(double& pathWayAddAxes)
{
  checkValidGeoData();

  pathWayAddAxes = m_pathWayAddAxes;

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearAddAxes::getGeoAddAxesPathLength(double& wayAddMax)
{
  checkValidGeoData();

  wayAddMax = m_pathWayAddAxes;

  return JobResult::STS_OK;
}


motion::core::job::GeoAddAxesPathType JobObjGeoLinearAddAxes::getGeoAddAxesPathType() const
{
  return m_geoAddAxesPathType;
}


const ::motion::core::cmd::AxisInfo* JobObjGeoLinearAddAxes::getAddAxesTypeInfo() const
{
  return m_addAxesTypeInfo;
}


JobResult JobObjGeoLinearAddAxes::getFlagAddAxesMove(bool& flagAddAxesMove)
{
  checkValidGeoData();

  flagAddAxesMove = m_flagAddAxesMove;

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearAddAxes::setGeoAddAxesStart(const double* newAddAxesPos)
{
  m_dirtyFlag = true;
  m_consistencyCounter++;

  for (std::uint32_t i : m_iterAxes)
  {
    m_startPos[i] = newAddAxesPos[i];
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearAddAxes::setGeoAddAxesEnd(const double* newAddAxesPos)
{
  m_dirtyFlag = true;
  m_consistencyCounter++;

  for (std::uint32_t i : m_iterAxes )
  {
      m_endPos[i] = newAddAxesPos[i];
  }

  return JobResult::STS_OK;
}



void JobObjGeoLinearAddAxes::setAddAxesTypeInfo(const ::motion::core::cmd::AxisInfo* addAxesType)
{
  m_dirtyFlag = true;
  m_consistencyCounter++;
  memcpy(m_addAxesTypeInfo, addAxesType, sizeof(m_addAxesTypeInfo));
  m_iterAxes.clear();
  for (std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; i++)
  {
    if (m_addAxesTypeInfo[i] == ::motion::core::cmd::AxisInfo::LIN_AXIS ||
        m_addAxesTypeInfo[i] == ::motion::core::cmd::AxisInfo::ROT_AXIS)
    {
      m_iterAxes.push_back(i);
    }
  }
}

std::uint32_t JobObjGeoLinearAddAxes::getConsistencyCounter() const
{
  return m_consistencyCounter;
}

void JobObjGeoLinearAddAxes::setDirty()
{
  m_dirtyFlag = true;
}

// ***********************************************************************
//   Helper methods
// ***********************************************************************

void JobObjGeoLinearAddAxes::calcGeoData()
{
  double pathWayAddAxes = 0.0;
  double deltaVector[MAX_AXES_PER_KIN] {};

  // calc path way
  for (std::uint32_t i : m_iterAxes)
  {
    deltaVector[i] = m_endPos[i] - m_startPos[i];
    if (m_addAxesTypeInfo[i] == ::motion::core::cmd::AxisInfo::ROT_AXIS)
    {
      deltaVector[i] *= m_rotToLinFactor;
    }
    
    pathWayAddAxes += deltaVector[i] * deltaVector[i];
  }

  m_pathWayAddAxes = sqrt(pathWayAddAxes);


  // check for zero way
  if (m_pathWayAddAxes < geo::STD_GEO_EPS_WAY)
  {
    m_pathWayAddAxes = 0.0;
    for (std::uint32_t i : m_iterAxes)
    {
      m_normedDeriv[i] = 0.0;
    }
    m_flagAddAxesMove = false;
    return;
  }

  // determine direction
  for (std::uint32_t i : m_iterAxes)
  {
    m_normedDeriv[i] = (deltaVector[i]) / m_pathWayAddAxes;
  }

  // signal explicitly that we have a real movement in add axes
  m_flagAddAxesMove = true;
  return;
}


void JobObjGeoLinearAddAxes::checkValidGeoData()
{
  if (m_dirtyFlag)
  {
    calcGeoData();
    m_dirtyFlag = false;
  }
}

