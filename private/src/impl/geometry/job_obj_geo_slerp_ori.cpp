
/// @file
///
/// This file is part of the motion library and implements the job object
/// for orientation geometry SLERP.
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
#include "job_obj_geo_slerp_ori.h"
#include <cmath>

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"

#include "motion/common/debug_trace.h"
#include "motion/common/dia.h"
#include "../src/motion/common/diagnosis/motion_core_main_diag.h"
#include "../src/motion/common/diagnosis/motion_core_detailed_diag.h"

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

motion::core::IAmCreatable* JobObjGeoSlerpOri::createNew() const
{
  return new JobObjGeoSlerpOri();
}


motion::core::IAmCreatable::IDType JobObjGeoSlerpOri::getID() const
{
  return "motion::core::job::JobObjGeoSlerpOri";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeoSlerpOri::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult result = JobResult::STS_OK;

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] () { return self->determineOriMode(); }, "JobObjSlerpOri::determineOriMode()", SectionNameList::g_checkGeo.getID());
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
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjGeoSlerpOri::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  results.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoSlerpOri::registerInputs()", m_iObjPtr));
  results.push_back(ICmdPtr::registerRead(handler, &job::SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoSlerpOri::registerInputs()", m_cmd));
  results.push_back(IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoSlerpOri::registerInputs()", m_geoIF));
  results.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_checkGeo, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjGeoSlerpOri::registerInputs()", m_kinAxsCfg));
  results.push_back(OriDir1D::registerRead(handler, &job::SectionNameList::g_getAbsEndPos, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoSlerpOri::registerInputs()", m_oriDir1D));

  // ignore the result here and allow the pointers to be invalid later
  KinStartPos::registerRead(handler, &SectionNameList::g_initJointTrafo, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjGeoSlerpOri::registerInputs()", m_startPosACS);

  JobResult result = checkResultsVector(results);
  if (jobStatusFailed(result))
  {
    return result;
  }

  m_rotToLinFactor = m_iObjPtr->get()->toIObjKin()->getKinCfg()->getRot2LinConversionFactor();

  return JobResult::STS_OK;
}

JobResult JobObjGeoSlerpOri::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  results.push_back(IGeoOriPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeoSlerpOri::registerOutputs()", &m_iGeoOriPtr));
  results.push_back(OriMode1DJD::registerPublish(handler, &job::SectionNameList::g_checkGeo, "JobObjGeoSlerpOri::registerOutputs()", &m_oriMode1D));

  return checkResultsVector(results);
}

std::string JobObjGeoSlerpOri::getJobString() const
{
  return "geoSlerpOri()";
}

bool JobObjGeoSlerpOri::doHintsImplyJump(const TrafoHints& hints) const
{
  if (!m_geoIF || !m_startPosACS || !m_cmd)
  {
    return true; // cannot check, assume jump
  }
  auto geo = m_geoIF->get();
  auto kinPoseInfo = geo->getKinPoseInfo();

  // Check whether these hints imply a jump at path start
  cmd::KinPose startPosePCS;
  if (jobStatusFailed(geo->getGeoKinPoseStart(startPosePCS)))
  {
    return true;
  }
  cmd::KinPose startPoseACSUsingHints;
  if (jobStatusFailed(m_cmd->get()->toIKinCmd()->runBwdTrafoJobListWithAddData(startPosePCS, startPoseACSUsingHints, {.m_hints = hints}, cmd::CoordSys::PCS, cmd::CoordSys::ACS)))
  {
    return true;
  }
  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (kinPoseInfo.m_axisInfo[i] == cmd::AxisInfo::TRAFO_MEMBER)
    {
      if (std::abs(startPoseACSUsingHints.m_axes[i] - m_startPosACS->get().m_axes[i]) > motion::core::STD_EPS)
      {
        return true; // jump detected
      }
    }
  }
  return false; // no jump detected
}

bool JobObjGeoSlerpOri::doesCurrentOriModeRespectAxisLimits() const
{
  if (!m_geoIF || !m_startPosACS)
  { // We cannot confidently set hints when we do not know the original start position
    return false;
  }
  auto geo = m_geoIF->get();
  // find midway pose on path in ACS
  double ipoLength;
  if (jobStatusFailed(geo->getGeoIpoLength(ipoLength)))
  {
    return false;
  }
  cmd::KinPose midwayPosePCS;
  if (jobStatusFailed(geo->getGeoKinPoseFromIpoParam(0.5 * ipoLength, midwayPosePCS)))
  {
    return false;
  }
  cmd::KinPose midwayPoseACS;
  if (jobStatusFailed(m_cmd->get()->toIKinCmd()->runBwdTrafoJobListWithAddData(midwayPosePCS, midwayPoseACS, {.m_hints = TrafoHints()}, cmd::CoordSys::PCS, cmd::CoordSys::ACS)))
  {
    return false;
  }

  // set hints for all trafo members to the midway pose in ACS
  TrafoHints hints {};
  auto kinPoseInfo = geo->getKinPoseInfo();
  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (kinPoseInfo.m_axisInfo[i] == cmd::AxisInfo::TRAFO_MEMBER)
    {
      hints.m_values[i] = midwayPoseACS.m_axes[i];
      hints.m_hintValid[i] = true;
    }
  }

  if (doHintsImplyJump(hints))
  {
    return false; // jump detected, do not set hints
  }

  // find end pose in ACS using the hints
  cmd::KinPose endPosePCS;
  if (jobStatusFailed(geo->getGeoKinPoseEnd(endPosePCS)))
  {
    return false;
  }
  cmd::KinPose endPoseACS;
  if (jobStatusFailed(m_cmd->get()->toIKinCmd()->runBwdTrafoJobListWithAddData(endPosePCS, endPoseACS, {.m_hints = hints}, cmd::CoordSys::PCS, cmd::CoordSys::ACS)))
  {
    return false;
  }

  // determine whether found end pose complies with axis limits
  bool withinLimits {true};
  for (size_t i = 0; i < MAX_AXES_PER_KIN && withinLimits; i++)
  {
    if (kinPoseInfo.m_axisInfo[i] == cmd::AxisInfo::TRAFO_MEMBER)
    {
      withinLimits = withinLimits && m_kinAxsCfg->get().m_axsCfg[i]->getLimPosMin() <= endPoseACS.m_axes[i];
      withinLimits = withinLimits && m_kinAxsCfg->get().m_axsCfg[i]->getLimPosMax() >= endPoseACS.m_axes[i];
    }
  }
  return withinLimits;
}

JobResult JobObjGeoSlerpOri::determineOriMode()
{
  auto userHasSpecifiedDirection = m_oriDir1D->get() == cmd::AddAttributes::NEG_ROT_DIR || m_oriDir1D->get() == cmd::AddAttributes::POS_ROT_DIR;
  auto has1DOrientationCap = (m_oriCap == cmd::OriCap::ORI_1D_X) || (m_oriCap == cmd::OriCap::ORI_1D_Y) || (m_oriCap == cmd::OriCap::ORI_1D_Z);

  // note that the below cases are mutually exclusive, so only one of the following blocks will be executed
  if (userHasSpecifiedDirection && has1DOrientationCap)
  { // use user specified direction
    auto oriMode = m_oriDir1D->get() == cmd::AddAttributes::NEG_ROT_DIR ? cmd::OriMode::NEG_DIR : cmd::OriMode::POS_DIR;
    setOriMode(oriMode);
  }

  if (!userHasSpecifiedDirection && has1DOrientationCap)
  { // find shortest option that works within axis limits
    for (auto oriMode : {cmd::OriMode::DEFAULT, cmd::OriMode::POS_DIR, cmd::OriMode::NEG_DIR}) // this may check the same orientation direction twice if POS is shorter or none work - this is accepted
    {
      setOriMode(oriMode);
      if (doesCurrentOriModeRespectAxisLimits())
      {
        return JobResult::STS_OK;
      }
    }
    setOriMode(cmd::OriMode::DEFAULT);
  }

  if (userHasSpecifiedDirection && !has1DOrientationCap)
  { // user specified directions are only supported for 1d orientation capabilities
    m_iObjPtr->get()->getDiagnosis()->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_GEOMETRY, DETAILED_DIAG_GEO_INVALID_ORI_ATTRIBUTE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
  }

  return JobResult::STS_OK;
}

// ***********************************************************************
//   Implementation of IGeoOri interface
// ***********************************************************************

JobResult JobObjGeoSlerpOri::getGeoOri(double pathWay, ::motion::core::cmd::OrientationT& ori, PathReference ref)
{
  bool flagOriMove {};
  JobResult jobRes = getFlagOriMove(flagOriMove);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }
  if (!flagOriMove)
  {
    // no position movement at current command
    ori = m_slerpIpo->getOriStart();
    return JobResult::STS_OK;
  }

  double angleWay = pathWay / m_rotToLinFactor;
  if (ref == PathReference::PATH_END)
  {
    double angleWayMax = m_slerpIpo->getDeltaAngle();
    angleWay = angleWayMax - angleWay;
  }

  auto oriResult = m_slerpIpo->interpolate(angleWay, ori);
  if (orientation::orientationStatusSucceeded(oriResult))
  {
    return JobResult::STS_OK;
  }

  return JobResult::ERR_MATH;
}


JobResult JobObjGeoSlerpOri::getGeoOriStart(::motion::core::cmd::OrientationT& ori) const
{
  ori = m_slerpIpo->getOriStart();

  return JobResult::STS_OK;
}


JobResult JobObjGeoSlerpOri::getGeoOriEnd(::motion::core::cmd::OrientationT& ori) const
{
  ori = m_slerpIpo->getOriEnd();

  return JobResult::STS_OK;
}


JobResult JobObjGeoSlerpOri::getGeoOriDeriv(double pathWay, ::motion::core::cmd::OrientationT& deriv, motion::core::math::DerivOrder order, PathReference ref)
{
  bool flagOriMove {};
  JobResult jobRes = getFlagOriMove(flagOriMove);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }
  if (!flagOriMove)
  {
    // no position movement at current command
    deriv = (order == math::DerivOrder::DER_0) ? m_slerpIpo->getOriStart() : cmd::OrientationT {0, 0, 0, 0};
    return JobResult::STS_OK;
  }

  double angleWay = pathWay / m_rotToLinFactor;
  if (ref == PathReference::PATH_END)
  {
    double angleWayMax = m_slerpIpo->getDeltaAngle();
    angleWay = angleWayMax - angleWay;
  }

  switch (order)
  {
    case math::DerivOrder::DER_0:
    {
      auto res = m_slerpIpo->interpolate(angleWay, deriv);
      if (orientation::orientationStatusFailed(res))
      {
        return (res == orientation::OrientationResult::ERR_PARAMETER_INVALID) ? JobResult::ERR_INVALID_PARAMETER : JobResult::ERR_NOK;
      }
      break;
    }
    case math::DerivOrder::DER_1:
    {
      std::array <motion::core::cmd::OrientationT, 4> ori {{}};
      auto res = m_slerpIpo->interpolateWithDeriv(angleWay, 1, ori);
      if (orientation::orientationStatusFailed(res))
      {
        return (res == orientation::OrientationResult::ERR_PARAMETER_INVALID) ? JobResult::ERR_INVALID_PARAMETER : JobResult::ERR_NOK;
      }
      if (ori[1].w() == 0.0)
      {
        deriv = ori[1];
        deriv.vec() *= (1.0 / m_rotToLinFactor);
        break;
      }
      return JobResult::ERR_DATA_NOT_EXIST;
    }
    case math::DerivOrder::DER_2:
    case math::DerivOrder::DER_3:
    {
      deriv = {0.0, 0.0, 0.0, 0.0};
      break;
    }
    default:
      return JobResult::ERR_INVALID_PARAMETER;
  }
  return JobResult::STS_OK;
}


JobResult JobObjGeoSlerpOri::getGeoParamMax(double& pathWayPos)
{
  pathWayPos = m_rotToLinFactor * m_slerpIpo->getDeltaAngle();

  return JobResult::STS_OK;
}


JobResult JobObjGeoSlerpOri::getGeoOriPathLength(double& wayOriMax)
{
  wayOriMax = m_rotToLinFactor * m_slerpIpo->getDeltaAngle();

  return JobResult::STS_OK;
}


motion::core::job::GeoOriPathType JobObjGeoSlerpOri::getGeoOriPathType() const
{
  return m_geoOriPathType;
}


::motion::core::cmd::OriCap JobObjGeoSlerpOri::getOriCapInfo() const
{
  return m_oriCap;
}


std::uint32_t JobObjGeoSlerpOri::getConsistencyCounter() const
{
  return m_consistencyCounter;
}


JobResult JobObjGeoSlerpOri::getFlagOriMove(bool& flagOriMove)
{
  double paramMax {};
  JobResult jobRes = getGeoParamMax(paramMax);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  flagOriMove = paramMax >= geo::STD_GEO_EPS_WAY;

  return jobRes;
}


void JobObjGeoSlerpOri::setOriMode(const ::motion::core::cmd::OriMode newOriMode)
{
  m_consistencyCounter++;
  m_slerpIpo->setOriMode(newOriMode);
  m_oriMode1D.set(newOriMode);
}


JobResult JobObjGeoSlerpOri::setGeoOriStart(const ::motion::core::cmd::OrientationT& newOri)
{
  m_consistencyCounter++;
  m_slerpIpo->setOriStart(newOri);

  return JobResult::STS_OK;
}


JobResult JobObjGeoSlerpOri::setGeoOriEnd(const ::motion::core::cmd::OrientationT& newOri)
{
  m_consistencyCounter++;
  m_slerpIpo->setOriEnd(newOri);

  return JobResult::STS_OK;
}


void JobObjGeoSlerpOri::setOriCapInfo(const ::motion::core::cmd::OriCap oriCap)
{
  m_oriCap = oriCap;
}

