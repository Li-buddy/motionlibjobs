
/// @file
///
/// This file is part of the motion library and implements the job object
/// for linear position change geometry.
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
#include "job_obj_geo_linear_pos.h"
#include <algorithm>
#include <cmath>
#include <format>

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/kinematics/defines/cmd_kin_basic_types.h"
#include "motion/kinematics/defines/kin_basic_types.h"

#include "motion/common/debug_trace.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace ::motion::core::job;
using namespace ::motion::core::cmd;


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

motion::core::IAmCreatable* JobObjGeoLinearPos::createNew() const
{
  return new JobObjGeoLinearPos();
}


motion::core::IAmCreatable::IDType JobObjGeoLinearPos::getID() const
{
  return "motion::core::job::JobObjGeoLinearPos";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeoLinearPos::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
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

JobResult JobObjGeoLinearPos::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  //override the group geometry parameter. This parameter also has an effect on orientation and additional axes
  GroupParGeometry* groupParGeometry {};
  results.push_back(GroupParGeometry::registerReadMutable(handler, &SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoLinearPos::registerOutputs()", groupParGeometry));

  JobResult res = checkResultsVector(results);
  if (jobStatusFailed(res))
  {
    return res;
  }

  groupParGeometry->getRef() = m_groupParGeometry;

  return JobResult::STS_OK;
}

JobResult JobObjGeoLinearPos::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IGeoPosPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeoLinearPos::registerOutputs()", &m_iGeoPosPtr));
  auto badRes = std::find_if(result.begin(), result.end(), [] (JobResult res) { return jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : JobResult::STS_OK;
}


std::string JobObjGeoLinearPos::getJobString() const
{
  std::string res("geoLinPos(");

  PositionT position;
  bool valueSet = false;
  getGeoPosEnd(position);
  PosCap cap = getPosCapInfo();

  if (posCapHasCoord(cap, POS_CAP_X))
  {
    res += std::format("{}={:g}", meaningToString(Meaning::X), position.x());
    valueSet = true;
  }
  if (posCapHasCoord(cap, POS_CAP_Y))
  {
    if (valueSet) { res += ","; }
    res += std::format("{}={:g}", meaningToString(Meaning::Y), position.y());
    valueSet = true;
  }
  if (posCapHasCoord(cap, POS_CAP_Z))
  {
    if (valueSet) { res += ","; }
    res += std::format("{}={:g}", meaningToString(Meaning::Z), position.z());
  }

  return res + ")";
}


// ***********************************************************************
//   Implementation of IGeoPos interface
// ***********************************************************************

JobResult JobObjGeoLinearPos::getGeoPos(double pathWay, PositionT& pos, PathReference ref)
{
  checkValidGeoData();
  
  if (!m_flagPosMove)
  {
    // no position movement at current command
    pos = m_startPos;
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    pathWay = m_pathWayPos - pathWay;
  }
  pos = m_startPos + pathWay * m_normedDeriv;
  
  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearPos::getGeoPosStart(PositionT& pos) const
{
  pos = m_startPos;

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearPos::getGeoPosEnd(PositionT& pos) const
{
  pos = m_endPos;

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearPos::getGeoPosDeriv(double pathWay, PositionT& deriv, motion::core::math::DerivOrder order, PathReference ref)
{
  checkValidGeoData();

  if (!m_flagPosMove)
  {
    // no position movement at current command
    deriv = (order == math::DerivOrder::DER_0) ? m_startPos : cmd::PositionT {0, 0, 0};
    return JobResult::STS_OK;
  }

  JobResult jobRes {JobResult::STS_OK};
  switch (order)
  {
    case motion::core::math::DerivOrder::DER_0:
    {
      jobRes = getGeoPos(pathWay, deriv, ref);
      break;
    }
    case motion::core::math::DerivOrder::DER_1:
    {
      deriv = m_normedDeriv;
      break;
    }
    default:
    {
      deriv.fill(0.0);
      break;
    }
  }
  return jobRes;
}


GeoPosPathType JobObjGeoLinearPos::getGeoPosPathType() const
{
  return m_geoPosPathType;
}


PosCap JobObjGeoLinearPos::getPosCapInfo() const
{
  return m_posCap;
}


std::uint32_t JobObjGeoLinearPos::getConsistencyCounter() const
{
  return m_consistencyCounter;
}


JobResult JobObjGeoLinearPos::getGeoParamMax(double& pathWayPos)
{
  checkValidGeoData();

  pathWayPos = m_pathWayPos;

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearPos::getGeoPosPathLength(double& wayPosMax)
{
  checkValidGeoData();

  wayPosMax = m_pathWayPos;

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearPos::getFlagPosMove(bool& flagPosMove)
{
  checkValidGeoData();
  flagPosMove = m_flagPosMove;

  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearPos::setGeoPosStart(const PositionT& newPos)
{
  setGeoPos(newPos, m_startPos);
  return JobResult::STS_OK;
}


JobResult JobObjGeoLinearPos::setGeoPosEnd(const PositionT& newPos)
{
  setGeoPos(newPos, m_endPos);
  return JobResult::STS_OK;
}


void JobObjGeoLinearPos::setPosCapInfo(const PosCap posCap)
{
  m_posCap = posCap;
}

void JobObjGeoLinearPos::setDirty()
{
  m_dirtyFlag = true;
}



// ***********************************************************************
//   Helper methods
// ***********************************************************************

void JobObjGeoLinearPos::setGeoPos(const PositionT& newPos, PositionT& destPos)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;

  destPos = {0.0, 0.0, 0.0};
  if (posCapHasCoord(m_posCap, POS_CAP_X))
  {
    destPos.x() = newPos.x();
  }
  if (posCapHasCoord(m_posCap, POS_CAP_Y))
  {
    destPos.y() = newPos.y();
  }
  if (posCapHasCoord(m_posCap, POS_CAP_Z))
  {
    destPos.z() = newPos.z();
  }
}


void JobObjGeoLinearPos::calcGeoData()
{

  // calc path way
  PositionT length3D = m_endPos -  m_startPos;
  m_pathWayPos = length3D.norm();


  // check for zero way
  if (m_pathWayPos < geo::STD_GEO_EPS_WAY)
  {
    m_pathWayPos = 0.0;
    m_normedDeriv.fill(0.0);
    m_flagPosMove = false;
    return;
  }

  // determine direction
  m_normedDeriv = length3D / m_pathWayPos;

  // signal explicitly that we have a real movement in position
  m_flagPosMove = true;
  return;
}


void JobObjGeoLinearPos::checkValidGeoData()
{
  if (m_dirtyFlag)
  {
    calcGeoData();
    m_dirtyFlag = false; 
  }
}
