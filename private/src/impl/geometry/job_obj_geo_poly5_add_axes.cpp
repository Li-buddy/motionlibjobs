/// @file
///
/// This file is part of the motion library and implements the job object
/// geo_poly5_add_axes using a 5 dimensional polynomial defining the additional axes geometry.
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
#include "job_obj_geo_poly5_add_axes.h"
#include <cmath>
#include <format>

#include "motion/base/defines/ipo_defs.h"
#include "motion/common/debug_trace.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/kinematics/defines/cmd_kin_basic_types.h"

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


motion::core::IAmCreatable* JobObjGeoPoly5AddAxes::createNew() const
{
  return new JobObjGeoPoly5AddAxes();
}


motion::core::IAmCreatable::IDType JobObjGeoPoly5AddAxes::getID() const
{
  return "motion::core::job::JobObjGeoPoly5AddAxes";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeoPoly5AddAxes::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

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
      return JobResult::ERR_JOBLIST_IS_EMPTY;

    default:
      return JobResult::ERR_JOB_NOT_FOUND;
  }
}

JobResult JobObjGeoPoly5AddAxes::registerOutputs( IJobDataHandler *handler )
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  JobResult result = IGeoAddAxesPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeoLinearAddAxes::registerOutputs()", &m_iGeoAddAxesPtr);

  return result;
}

JobResult JobObjGeoPoly5AddAxes::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  
  return JobResult::STS_OK;
}

std::string JobObjGeoPoly5AddAxes::getJobString() const
{
  std::string res("insertGeoPoly5AddAxes(");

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

JobResult JobObjGeoPoly5AddAxes::getGeoAddAxes(double curvePar, double* addAxesPos, PathReference ref)
{
  return getGeoAddAxesDeriv(curvePar, addAxesPos, math::DerivOrder::DER_0, ref);
}


JobResult JobObjGeoPoly5AddAxes::getGeoAddAxesStart(double* addAxesPos) const
{
  for (std::uint32_t i : m_iterAxes)
  {
      addAxesPos[i] = m_startPos[i];
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoPoly5AddAxes::getGeoAddAxesEnd(double* addAxesPos) const
{
  for (std::uint32_t i : m_iterAxes)
  {
      addAxesPos[i] = m_endPos[i];
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoPoly5AddAxes::getGeoAddAxesDeriv(double curvePar, double* deriv, math::DerivOrder order, PathReference ref)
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

  if (!m_flagAddAxesMove)
  {
    // no additional axes movement at current command
    if (order == math::DerivOrder::DER_0)
    {
      std::memcpy(deriv, m_startPos.data(), sizeof(double) * MAX_AXES_PER_KIN);
    }
    else
    {
      std::memset(deriv, 0, sizeof(double) * MAX_AXES_PER_KIN);
    }
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    curvePar = m_curveParamMax - curvePar;
  }

  for (size_t i : m_iterAxes)
  {
    deriv[i] = m_polyD5[i].getPointAtCurvePar(curvePar, order);
  }

  return JobResult::STS_OK;
}


GeoAddAxesPathType JobObjGeoPoly5AddAxes::getGeoAddAxesPathType() const
{
  return m_geoAddAxesPathType;
}


const ::motion::core::cmd::AxisInfo* JobObjGeoPoly5AddAxes::getAddAxesTypeInfo() const
{
  return m_addAxesTypeInfo;
}


std::uint32_t JobObjGeoPoly5AddAxes::getConsistencyCounter() const
{
  return m_consistencyCounter;
}


JobResult JobObjGeoPoly5AddAxes::getFlagAddAxesMove(bool& flagAddAxesMove)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  flagAddAxesMove = m_flagAddAxesMove;

  return jobRes;
}


void JobObjGeoPoly5AddAxes::setDirty()
{
  m_dirtyFlag = true;
}

void JobObjGeoPoly5AddAxes::setGeoAddAxes(const double* newAddAxes, double* destAddAxes)
{
  m_dirtyFlag = true;
  m_consistencyCounter++;

  for (std::uint32_t i : m_iterAxes)
  {
    destAddAxes[i] = newAddAxes[i];
  }
}

JobResult JobObjGeoPoly5AddAxes::setGeoAddAxesStart(const double* newAddAxesPos)
{
  setGeoAddAxes(newAddAxesPos, m_startPos.data());
  return JobResult::STS_OK;
}


JobResult JobObjGeoPoly5AddAxes::setGeoAddAxesEnd(const double* newAddAxesPos)
{
  setGeoAddAxes(newAddAxesPos, m_endPos.data());
  return JobResult::STS_OK;
}


void JobObjGeoPoly5AddAxes::setAddAxesTypeInfo(const cmd::AxisInfo* addAxesType)
{
  m_dirtyFlag = true;
  m_consistencyCounter++;
  std::memcpy(m_addAxesTypeInfo, addAxesType, sizeof(m_addAxesTypeInfo));
  m_iterAxes.clear();
  for (std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; i++)
  {
    if (m_addAxesTypeInfo[i] == cmd::AxisInfo::LIN_AXIS ||
        m_addAxesTypeInfo[i] == cmd::AxisInfo::ROT_AXIS)
    {
      m_iterAxes.push_back(i);
    }
  }
}

// ***********************************************************************
//   Helper methods
// ***********************************************************************


JobResult JobObjGeoPoly5AddAxes::calcPoly()
{
  size_t cnt = 0;
  for (auto &poly5D : m_polyD5)
  {
    std::array<double, motion::core::spline::POLY5_SIZE> boundCond {{}};
    getBoundCond(boundCond, cnt);

    spline::SplineResult splineRes = poly5D.init(m_curveParamMax, boundCond);
    if (spline::splineStatusFailed(splineRes))
    {
      m_flagAddAxesMove = false;
      return (splineRes == spline::SplineResult::ERR_INVALID_PARAM) ? JobResult::ERR_INVALID_PARAMETER : JobResult::ERR_MATH;
    }

    cnt++;
  }

  // determine if there is some add axes movement
  determineFlagAddAxesMove();

  return JobResult::STS_OK;
}


void JobObjGeoPoly5AddAxes::getBoundCond(std::array<double, motion::core::spline::POLY5_SIZE>& polyBound, size_t idx) const
{
  auto it = std::find(begin(m_iterAxes), end(m_iterAxes), idx);

  if (it == end(m_iterAxes))
  { //axis not configured
    return;
  }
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


JobResult JobObjGeoPoly5AddAxes::checkValidGeoData()
{
  JobResult jobRes{ JobResult::STS_OK };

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

JobResult JobObjGeoPoly5AddAxes::getGeoParamMax(double& curveParam)
{
  curveParam = m_curveParamMax;
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5AddAxes::getGeoAddAxesPathLength(double& wayAddAxesMax)
{
  wayAddAxesMax = m_curveParamMax; // todo: wrong value; use integral for calculation. Done with PBI 748547
  return JobResult::ERR_FKT_NOT_SUPPORTED;
}

JobResult JobObjGeoPoly5AddAxes::setGeoParamMax(const double curveParam)
{
  m_curveParamMax = curveParam;
  m_dirtyFlag = true;
  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5AddAxes::setGeoStartDeriv(const math::DerivOrder order, const double* startDeriv)
{
  switch (order)
  {
  case  math::DerivOrder::DER_1:
    setGeoAddAxes(startDeriv, m_geoStartDeriv1.data());
    break;
  case  math::DerivOrder::DER_2:
    setGeoAddAxes(startDeriv, m_geoStartDeriv2.data());
    break;
  default:
    return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeoPoly5AddAxes::setGeoEndDeriv(const math::DerivOrder order, const double* endDeriv)
{
  switch (order)
  {
  case  math::DerivOrder::DER_1:
    setGeoAddAxes(endDeriv, m_geoEndDeriv1.data());
    break;
  case  math::DerivOrder::DER_2:
    setGeoAddAxes(endDeriv, m_geoEndDeriv2.data());
    break;
  default:
    return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}

void JobObjGeoPoly5AddAxes::determineFlagAddAxesMove()
{
  m_flagAddAxesMove = false;
  if (math::cmp(m_curveParamMax, 0.0, math::CmpType::LOW_EQL, geo::STD_GEO_EPS_WAY))
  {
    return;
  }

  for (size_t iAxs = 0; iAxs < m_polyD5.size(); ++iAxs)
  {
    std::array<double, spline::POLY5_SIZE> coeffs {{}}; // initialize with double-braces
    m_polyD5[iAxs].getCoefficients(coeffs);
    for (size_t iCoeff = 1; iCoeff < coeffs.size(); ++iCoeff)
    {
      if (math::cmp(coeffs[iCoeff], 0.0, math::CmpType::NOT_EQL, STD_POLY5_ADD_AXES_COEFF_EPS))
      {
        m_flagAddAxesMove = true;
        return;
      }
    }
  }
  return;
}
