
/// @file
///
/// This file is part of the motion library and implements the job object
/// geo_poly5_pos using a 5 dimensional polynomial defining the position geometry.
///
/// @SPDX-FileCopyrightText: @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_geo_poly5_pos.h"
#include <algorithm>
#include <format>

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/kinematics/defines/cmd_kin_basic_types.h"

#include "motion/common/debug_trace.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace ::motion::core::job;
using namespace ::motion::core::cmd;
using namespace ::motion::core::math;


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

motion::core::IAmCreatable* JobObjGeoPoly5Pos::createNew() const
{
  return new JobObjGeoPoly5Pos();
}


motion::core::IAmCreatable::IDType JobObjGeoPoly5Pos::getID() const
{
  return "motion::core::job::JobObjGeoPoly5Pos";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeoPoly5Pos::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->calcLinesForSafeZones(); }, "JobObjGeoPoly5Pos::calcLinesForSafeZones()", job::SectionNameList::g_safeZoneMod.getID());
    break;

  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
  case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    return JobResult::ERR_JOBLIST_IS_EMPTY;

  default:
    return JobResult::ERR_JOB_NOT_FOUND;
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IGeoPosPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeoPoly5Pos::registerOutputs()", &m_iGeoPosPtr));

  auto badRes = std::find_if(result.begin(), result.end(), [] (JobResult res) { return jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  std::vector<JobResult> results;
  //override the group geometry parameter. This parameter also has an effect on orientation and additional axes
  GroupParGeometry *groupParGeometry {};
  results.push_back(GroupParGeometry::registerReadMutable(handler, &SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoPoly5Pos::registerOutputs()", groupParGeometry));
  results.push_back(SafeZoneLines::registerReadMutable(handler, &job::SectionNameList::g_safeZoneMod, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjGeoPoly5Pos::calcLinesForSaveZones()", m_safeZoneLines));
  if (job::JobResult::ERR_DATA_NEVER_WRITTEN == results.back())
  {
    // JobResult::ERR_DATA_NEVER_WRITTEN means, that there is no safe zone check in this command -> no calculation of additional line, but also no error
    // therefore, we remove this error code
    results.pop_back();
  }

  JobResult res = checkResultsVector(results);
  if (jobStatusFailed(res))
  {
    return res;
  }
  groupParGeometry->getRef() = m_groupParGeometry;
  return JobResult::STS_OK;
}

std::string JobObjGeoPoly5Pos::getJobString() const
{
  std::string res("insertGeoSplinePos(");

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
JobResult JobObjGeoPoly5Pos::getGeoPos(double curvePar, cmd::PositionT& pos, PathReference ref)
{
  return getGeoPosDeriv(curvePar, pos, math::DerivOrder::DER_0, ref);
}

JobResult JobObjGeoPoly5Pos::getGeoPosStart(PositionT& pos) const
{
  pos = m_startPos;
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::getGeoPosEnd(PositionT& pos) const
{
  pos = m_endPos;
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::getGeoCornerPos(PositionT& pos) const
{
  pos = m_cornerPos;
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::getGeoPosDeriv(double curvePar, PositionT& deriv, math::DerivOrder order, PathReference ref)
{
  if ((order < math::DerivOrder::DER_0) || (order > math::DerivOrder::DER_3))
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (!m_flagPosMove)
  {
    // no position movement at current command
    deriv = (order == math::DerivOrder::DER_0) ? m_startPos : cmd::PositionT {0, 0, 0};
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    curvePar = m_curveParamMax - curvePar;
  }
  
  size_t cnt = 0;
  for (auto &poly : m_polyD5)
  {
    deriv[cnt] = poly.getPointAtCurvePar(curvePar, order);
    cnt++;
  }
  return JobResult::STS_OK;
}


GeoPosPathType JobObjGeoPoly5Pos::getGeoPosPathType() const
{
  return m_geoPosPathType;
}


PosCap JobObjGeoPoly5Pos::getPosCapInfo() const
{
  return m_posCap;
}


std::uint32_t JobObjGeoPoly5Pos::getConsistencyCounter() const
{
  return m_consistencyCounter;
}



JobResult JobObjGeoPoly5Pos::getFlagPosMove(bool& flagPosMove)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  flagPosMove = m_flagPosMove;

  return jobRes;
}


JobResult JobObjGeoPoly5Pos::setGeoPosStart(const PositionT& newPos)
{
  setGeoPos(newPos, m_startPos);
  return JobResult::STS_OK;
}


JobResult JobObjGeoPoly5Pos::setGeoPosEnd(const PositionT& newPos)
{
  setGeoPos(newPos, m_endPos);
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::setGeoCornerPos(const PositionT& newPos)
{
  setGeoPos(newPos, m_cornerPos);
  return JobResult::STS_OK;
}


void JobObjGeoPoly5Pos::setPosCapInfo(const PosCap posCap)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_posCap = posCap;
}

void JobObjGeoPoly5Pos::setDirty()
{
  m_dirtyFlag = true;
}


// ***********************************************************************
//   Helper methods
// ***********************************************************************

void JobObjGeoPoly5Pos::setGeoPos(const PositionT& newPos, PositionT& destPos)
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

JobResult JobObjGeoPoly5Pos::calcPoly()
{
  size_t cnt = 0;
  for (auto &poly5D : m_polyD5)
  {
    std::array<double, motion::core::spline::POLY5_SIZE> boundCond {{}};
    getBoundCond(boundCond, cnt);

    spline::SplineResult splineRes = poly5D.init(m_curveParamMax, boundCond);
    if (spline::splineStatusFailed(splineRes))
    {
      m_flagPosMove = false;
      return (splineRes == spline::SplineResult::ERR_INVALID_PARAM) ? JobResult::ERR_INVALID_PARAMETER : JobResult::ERR_MATH;
    }
    cnt++;
  }

  // determine if there is some position movement
  determineFlagPosMove();

  return JobResult::STS_OK;
}


void JobObjGeoPoly5Pos::getBoundCond(std::array<double, motion::core::spline::POLY5_SIZE>& polyBound, size_t idx) const
{
  // generate 3 start conditions (position, deriv1, deriv2)
  polyBound[0] = m_startPos[idx];
  polyBound[1] = m_geoStartDeriv1[idx];
  polyBound[2] = m_geoStartDeriv2[idx];
  // generate 3 end conditions (position, deriv1, deriv2)
  polyBound[3] = m_endPos[idx];
  polyBound[4] = m_geoEndDeriv1[idx];
  polyBound[5] = m_geoEndDeriv2[idx];
 
  return;
}

JobResult JobObjGeoPoly5Pos::checkValidGeoData()
{
  JobResult jobRes {JobResult::STS_OK};

  if (m_dirtyFlag)
  {
    jobRes = calcPoly();
    if (jobStatusSucceeded(jobRes))
    {
      m_dirtyFlag = false;
    }
  }

  return jobRes;
}

JobResult JobObjGeoPoly5Pos::getGeoParamMax(double& curveParam)
{
  curveParam = m_curveParamMax;
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::getGeoPosPathLength(double& wayPosMax)
{
  wayPosMax = m_curveParamMax; // todo: wrong value; use integral for calculation. Done with PBI 748547
  return JobResult::ERR_FKT_NOT_SUPPORTED;
}


JobResult JobObjGeoPoly5Pos::setGeoParamMax(const double curveParam)
{
  m_curveParamMax = curveParam;
  m_consistencyCounter++;
  m_dirtyFlag = true;
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::setGeoStartDeriv(const math::DerivOrder order, const cmd::PositionT& startDeriv)
{
  switch (order)
  {
    case  math::DerivOrder::DER_1:
      setGeoPos(startDeriv, m_geoStartDeriv1);
      break;
    case  math::DerivOrder::DER_2:
      setGeoPos(startDeriv, m_geoStartDeriv2);
      break;
    default:
      return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5Pos::setGeoEndDeriv(const math::DerivOrder order, const cmd::PositionT& endDeriv)
{
  switch (order)
  {
    case  math::DerivOrder::DER_1:
      setGeoPos(endDeriv, m_geoEndDeriv1);
      break;
    case  math::DerivOrder::DER_2:
      setGeoPos(endDeriv, m_geoEndDeriv2);
      break;
    default:
      return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}

void JobObjGeoPoly5Pos::determineFlagPosMove()
{
  m_flagPosMove = false;
  if (math::cmp(m_curveParamMax, 0.0, math::CmpType::LOW_EQL, geo::STD_GEO_EPS_WAY))
  {
    return;
  }

  for (size_t ixyz = 0; ixyz < m_polyD5.size(); ++ixyz)
  {
    std::array<double, spline::POLY5_SIZE> coeffs {{}};
    m_polyD5[ixyz].getCoefficients(coeffs);
    for (size_t iCoeff = 1; iCoeff < coeffs.size(); ++iCoeff)
    {
      if (math::cmp(coeffs[iCoeff], 0.0, math::CmpType::NOT_EQL, STD_POLY5_POS_COEFF_EPS))
      {
        m_flagPosMove = true;
        return;
      }
    }
  }
  return;
}


JobResult JobObjGeoPoly5Pos::calcLinesForSafeZones()
{

  if (!m_safeZoneLines)
  {
    // there is no safe zone check in this command -> no calculation of additional line
    return JobResult::STS_OK;
  }

  auto& lines = m_safeZoneLines->getRef().m_lines;
  cmd::SafeZoneLineT addLine {};

  if (lines.empty())
  {
    MOTION_CORE_TRACE_ERROR("Vector for safe zone lines is empty!");

    // add line from start pos of poly to end pos of poly
    addLine.m_start.m_pose.m_pos = m_startPos;
    addLine.m_end.m_pose.m_pos = m_endPos;
    lines.push_back(addLine);
  }


  // line from start pos of poly to original corner point
  addLine.m_start.m_pose.m_pos = m_startPos;
  addLine.m_end.m_pose.m_pos = m_cornerPos;
  lines.push_back(addLine);

  // line from original corner point to end pos of poly
  addLine.m_start.m_pose.m_pos = m_cornerPos;
  addLine.m_end.m_pose.m_pos = m_endPos;
  lines.push_back(addLine);


  return job::JobResult::STS_OK;
}
