
/// @file
///
/// This file is part of the motion library and implements the job object
/// for orientation geometry bspline.
///
/// @copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_geo_bspline_polytrans_ori.h"
#include <cmath>

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"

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

// ***********************************************************************
//   Implementation of IAmCreatable interface
// ***********************************************************************

motion::core::IAmCreatable* JobObjGeoBSplinePolytransOri::createNew() const
{
  return new JobObjGeoBSplinePolytransOri();
}


motion::core::IAmCreatable::IDType JobObjGeoBSplinePolytransOri::getID() const
{
  return "motion::core::job::JobObjGeoBSplinePolytransOri";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeoBSplinePolytransOri::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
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

JobResult JobObjGeoBSplinePolytransOri::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeoBSplinePolytransOri::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  JobResult result = IGeoOriPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeoBSplinePolytransOri::registerOutputs()", &m_iGeoOriPtr);

  return result;
}

std::string JobObjGeoBSplinePolytransOri::getJobString() const
{
  return "geoBSplineOri()";
}


// ***********************************************************************
//   Implementation of IGeoOri interface
// ***********************************************************************

JobResult JobObjGeoBSplinePolytransOri::getGeoOri(double curveParam, ::motion::core::cmd::OrientationT& ori, PathReference ref)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (!m_flagOriMove)
  {
    // no ori movement at current command
    ori = m_startOriDeriv[0];
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    curveParam = m_curveParamMax - curveParam;
  }
  auto res = m_splineIpo->getOri(curveParam, ori);
  if (orientation::orientationStatusFailed(res))
  {
    return JobResult::ERR_NOK;
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoBSplinePolytransOri::getGeoOriStart(::motion::core::cmd::OrientationT& ori) const
{
  ori = m_startOriDeriv[0];
  return JobResult::STS_OK;
}


JobResult JobObjGeoBSplinePolytransOri::getGeoOriEnd(::motion::core::cmd::OrientationT& ori) const
{
  ori = m_endOriDeriv[0];
  return JobResult::STS_OK;
}

JobResult JobObjGeoBSplinePolytransOri::getGeoOriDeriv(double curveParam, motion::core::cmd::OrientationT& deriv, motion::core::math::DerivOrder dervOrder, PathReference ref)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (!m_flagOriMove)
  {
    // no ori movement at current command
    deriv = (dervOrder == math::DerivOrder::DER_0) ? m_startOriDeriv[0] : cmd::OrientationT{0, 0, 0, 0};
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    curveParam = m_curveParamMax - curveParam;
  }
  motion::core::cmd::OriAndOriDerivs oriDeriv;
  auto res = m_splineIpo->getOriDeriv(curveParam, dervOrder, oriDeriv);
  if (orientation::orientationStatusFailed(res))
  {
    return (res == orientation::OrientationResult::ERR_PARAMETER_INVALID) ? JobResult::ERR_INVALID_PARAMETER : JobResult::ERR_NOK;
  }

  switch (dervOrder)
  {
    case math::DerivOrder::DER_0:
      deriv = oriDeriv.m_ori;
      break;
    case math::DerivOrder::DER_1:
      if (oriDeriv.m_oriDerivs.m_oriD1)
      {
        deriv = oriDeriv.m_oriDerivs.m_oriD1.value();
        break;
      }
      return JobResult::ERR_DATA_NOT_EXIST;

    case math::DerivOrder::DER_2:
      if (oriDeriv.m_oriDerivs.m_oriD2)
      {
        deriv = oriDeriv.m_oriDerivs.m_oriD2.value();
        break;
      }
      return JobResult::ERR_DATA_NOT_EXIST;

    case math::DerivOrder::DER_3:
      if (oriDeriv.m_oriDerivs.m_oriD3)
      {
        deriv = oriDeriv.m_oriDerivs.m_oriD3.value();
        break;
      }
      return JobResult::ERR_DATA_NOT_EXIST;
    default:
      return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}


motion::core::job::GeoOriPathType JobObjGeoBSplinePolytransOri::getGeoOriPathType() const
{
  return m_geoOriPathType;
}


::motion::core::cmd::OriCap JobObjGeoBSplinePolytransOri::getOriCapInfo() const
{
  return m_oriCap;
}


std::uint32_t JobObjGeoBSplinePolytransOri::getConsistencyCounter() const
{
  return m_consistencyCounter;
}


JobResult JobObjGeoBSplinePolytransOri::getFlagOriMove(bool& flagOriMove)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  flagOriMove = m_flagOriMove;

  return jobRes;
}


JobResult JobObjGeoBSplinePolytransOri::setGeoOriStart(const ::motion::core::cmd::OrientationT& newOri)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_startOriDeriv[0] = newOri;
  return JobResult::STS_OK;
}


JobResult JobObjGeoBSplinePolytransOri::setGeoOriEnd(const ::motion::core::cmd::OrientationT& newOri)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_endOriDeriv[0] = newOri;
  return JobResult::STS_OK;
}


void JobObjGeoBSplinePolytransOri::setOriCapInfo(const ::motion::core::cmd::OriCap oriCap)
{
  m_oriCap = oriCap;
}

// ***********************************************************************
//   Implementation of IGeoBSplineOri interface
// ***********************************************************************

JobResult JobObjGeoBSplinePolytransOri::getGeoParamMax(double& curveParam)
{
  curveParam = m_curveParamMax;
  return JobResult::STS_OK;
}

JobResult JobObjGeoBSplinePolytransOri::getGeoOriPathLength(double& wayOriMax)
{
  wayOriMax = m_curveParamMax; // todo: wrong value; use integral for calculation. Done with PBI 748547
  return JobResult::ERR_FKT_NOT_SUPPORTED;
}

JobResult JobObjGeoBSplinePolytransOri::setGeoParamMax(const double curveParam)
{
  m_curveParamMax = curveParam;
  m_consistencyCounter++;
  m_dirtyFlag = true;
  return JobResult::STS_OK;
}

JobResult JobObjGeoBSplinePolytransOri::setGeoStartDeriv(const math::DerivOrder order, const cmd::OrientationT& startDeriv)
{
  size_t dervOrder;
  if (!(motion::core::math::convertDerivOrder(order, dervOrder) &&
       (order == math::DerivOrder::DER_0 || order == math::DerivOrder::DER_1 || order == math::DerivOrder::DER_2)))
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }
  m_consistencyCounter++;
  m_dirtyFlag = true;

  m_startOriDeriv[dervOrder] = startDeriv;
  return JobResult::STS_OK;
}

JobResult JobObjGeoBSplinePolytransOri::setGeoEndDeriv(const math::DerivOrder order, const cmd::OrientationT& endDeriv)
{
  size_t dervOrder;
  if (!(motion::core::math::convertDerivOrder(order, dervOrder) &&
       (order == math::DerivOrder::DER_0 || order == math::DerivOrder::DER_1 || order == math::DerivOrder::DER_2)))
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }
  m_consistencyCounter++;
  m_dirtyFlag = true;

  m_endOriDeriv[dervOrder] = endDeriv;
  return JobResult::STS_OK;
}

JobResult JobObjGeoBSplinePolytransOri::getGeoOriDerivAll(double curveParam, motion::core::cmd::OriAndOriDerivs& oriAndOriderivs, PathReference ref)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (!m_flagOriMove)
  {
    // no ori movement at current command
    oriAndOriderivs.m_ori = m_startOriDeriv[0];
    oriAndOriderivs.m_oriDerivs.m_oriD1 = {0, 0, 0, 0};
    oriAndOriderivs.m_oriDerivs.m_oriD2 = {0, 0, 0, 0};
    oriAndOriderivs.m_oriDerivs.m_oriD3 = {0, 0, 0, 0};
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    curveParam = m_curveParamMax - curveParam;
  }

  auto res = m_splineIpo->getOriDeriv(curveParam, motion::core::math::DerivOrder::DER_3, oriAndOriderivs);
  if (orientation::orientationStatusFailed(res))
  {
    return JobResult::ERR_NOK;
  }
  return JobResult::STS_OK;
}

JobResult JobObjGeoBSplinePolytransOri::checkValidGeoData()
{
  JobResult jobRes {JobResult::STS_OK};

  if (m_dirtyFlag)
  {
    jobRes = prepareSplineIpo();
    if (jobStatusSucceeded(jobRes))
    {
      m_dirtyFlag = false;
    }
  }

  return jobRes;
}


JobResult JobObjGeoBSplinePolytransOri::prepareSplineIpo()
{
  m_flagOriMove = false;
  if (checkOriMove())
  {
    std::vector<orientation::OrientationCurveBoundCond> curveBoundCond {};

    parameterizeCurveBoundCond(curveBoundCond);

    auto res = m_splineIpo->prepare(curveBoundCond, m_curveParamMax);
    if (orientation::orientationStatusFailed(res))
    {
      return JobResult::ERR_NOK;
    }
    m_flagOriMove = true;
  }
  
  return JobResult::STS_OK;
}


void JobObjGeoBSplinePolytransOri::parameterizeCurveBoundCond(std::vector<orientation::OrientationCurveBoundCond>& curveBoundCond)
{
  orientation::OrientationCurveBoundCond singleCond; // polyBound;

  // set the 3 start conditions 
  for (size_t i = 0; i <= 2; i++)
  {
    singleCond.m_curvePar = 0.0;
    singleCond.m_deriv = (i==2) ? motion::core::math::DerivOrder::DER_2 : (i == 1) ? motion::core::math::DerivOrder::DER_1 : motion::core::math::DerivOrder::DER_0;
    singleCond.m_value = m_startOriDeriv[i];
    curveBoundCond.push_back(singleCond);
  }

  // set the 3 end conditions 
  for (size_t i = 0; i <= 2; i++)
  {
    singleCond.m_curvePar = m_curveParamMax;
    singleCond.m_deriv = (i == 2) ? motion::core::math::DerivOrder::DER_2 : (i == 1) ? motion::core::math::DerivOrder::DER_1 : motion::core::math::DerivOrder::DER_0;
    singleCond.m_value = m_endOriDeriv[i];
    curveBoundCond.push_back(singleCond);
  }

  return;
}

void JobObjGeoBSplinePolytransOri::setIpoSpline(orientation::IOrientationCurve* ipoSpline)
{
  m_splineIpo.reset(ipoSpline);
  return;
}

bool JobObjGeoBSplinePolytransOri::checkOriMove()
{
  // check if curvePar is to short, if it is we have no ori movement
  bool noCurveParLength = math::cmp(m_curveParamMax, 0.0, math::CmpType::LOW_EQL, geo::STD_GEO_EPS_WAY);

  // check if start and end ori is the same and we have zero start and end derivatives, if it is we have no ori movement
  cmd::OrientationT oriDerivZero {0.0, 0.0, 0.0, 0.0};

  bool oriStartEndEql = geo::cmpOriEql(m_startOriDeriv[0], m_endOriDeriv[0], geo::STD_GEO_EPS);
  bool oriD1StartZero = geo::cmpOriEql(m_startOriDeriv[1], oriDerivZero, geo::STD_GEO_EPS, true);
  bool oriD2StartZero = geo::cmpOriEql(m_startOriDeriv[2], oriDerivZero, geo::STD_GEO_EPS, true);
  bool oriD1EndZero = geo::cmpOriEql(m_endOriDeriv[1], oriDerivZero, geo::STD_GEO_EPS, true);
  bool oriD2EndZero = geo::cmpOriEql(m_endOriDeriv[2], oriDerivZero, geo::STD_GEO_EPS, true);

  bool sameStartEndAndNoDeriv = (oriStartEndEql && oriD1StartZero && oriD2StartZero && oriD1EndZero && oriD2EndZero);

  // invert we have no movement
  return !(noCurveParLength || sameStartEndAndNoDeriv);
}
