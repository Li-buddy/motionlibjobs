/// @file
///
/// This file is part of the motion library and implements the job object
/// for 3d circular position change geometry.
///
/// SPDX-FileCopyrightText: Copyright (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_geo_3d_circular_pos.h"
#include <cmath>
#include <vector>
#include <format>

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/kin_basic_helper.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/core/extension/i_obj.h"
#include "motion/common/dia.h"
#include "motion/base/defines/math_defs.h"

#include "motion/common/debug_trace.h"
#include "../src/motion/common/diagnosis/motion_core_main_diag.h"
#include "../src/motion/common/diagnosis/motion_core_detailed_diag.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace ::motion::core::job;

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

motion::core::IAmCreatable* JobObjGeo3dCircularPos::createNew() const
{
  return new JobObjGeo3dCircularPos();
}


motion::core::IAmCreatable::IDType JobObjGeo3dCircularPos::getID() const
{
  return "motion::core::job::JobObjGeo3dCircularPos";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeo3dCircularPos::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult result = JobResult::STS_OK;

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] () { return self->getIntermediatePoint(); }, "JobObjGeo3dCircularPos::getIntermediatePoint()", SectionNameList::g_checkGeo.getID());
      jobList->addJob([self = this] () { return self->calcLinesForSafeZones(); }, "JobObjGeo3dCircularPos::calcLinesForSafeZones()", SectionNameList::g_safeZoneMod.getID());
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

JobResult JobObjGeo3dCircularPos::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  results.push_back(cmd::CmdCircleDataJD::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo3dCircularPos::getIntermediatePoint()", m_cmd3dCircleData));
  results.push_back(KinCmdTargetCOS::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo3dCircularPos::getIntermediatePoint()", m_cmdTargetCOS));
  results.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo3dCircularPos::getIntermediatePoint()", m_cmd));
  results.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo3dCircularPos::getIntermediatePoint()", m_iObjPtr));
  results.push_back(KinPoseCapMCSJD::registerRead(handler, &SectionNameList::g_commonPrepDataReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::cmdInitTrafo()", m_kinPoseCapMCSPtr));
  results.push_back(KinPoseCapWCSJD::registerRead(handler, &SectionNameList::g_commonPrepDataReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::cmdInitTrafo()", m_kinPoseCapWCSPtr));
  results.push_back(SafeZoneLines::registerReadMutable(handler, &SectionNameList::g_safeZoneMod, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjGeo3dCircularPos::calcLinesForSaveZones()", m_safeZoneLines));
  if (JobResult::ERR_DATA_NEVER_WRITTEN == results.back())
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

  m_cmdTargetCOSInternal = cmdCoordSysToCoordSys(m_cmdTargetCOS->get());

  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult result = IGeoPosPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeo3dCircularPos::registerOutputs()", &m_iGeoPosPtr);
  if (jobStatusFailed(result))
  {
    return result;
  }

  return result;
}


std::string JobObjGeo3dCircularPos::getJobString() const
{
  cmd::PositionT position;
  getGeoPosEnd(position);

  return std::format("geo3dCircularPos({}={:g},{}={:g},{}={:g})",
                     meaningToString(cmd::Meaning::X), position.x(),
                     meaningToString(cmd::Meaning::Y), position.y(),
                     meaningToString(cmd::Meaning::Z), position.z());
}


// ***********************************************************************
//   Implementation of IGeoPos interface
// ***********************************************************************

JobResult JobObjGeo3dCircularPos::getGeoPos(double pathWay, cmd::PositionT& pos, PathReference ref)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (!m_flagPosMove)
  {
    // no position movement at current command
    pos = m_startPos3D;
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    pathWay = m_pathLength - pathWay;
  }
  interpolate3D(pathWay, pos);

  return JobResult::STS_OK;
}


JobResult JobObjGeo3dCircularPos::getGeoPosStart(cmd::PositionT& pos) const
{
  pos = m_startPos3D;

  return JobResult::STS_OK;
}


JobResult JobObjGeo3dCircularPos::getGeoPosEnd(cmd::PositionT& pos) const
{
  pos = m_endPos3D;

  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::getGeoPosDeriv(double pathWay, cmd::PositionT& deriv, math::DerivOrder order, PathReference ref)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (!m_flagPosMove)
  {
    // no position movement at current command
    deriv = (order == math::DerivOrder::DER_0) ? m_startPos3D : cmd::PositionT {0, 0, 0};
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    pathWay = m_pathLength - pathWay;
  }

  switch (order)
  {
    case math::DerivOrder::DER_0:
    {
      jobRes = getGeoPos(pathWay, deriv, PathReference::PATH_START);
      break;
    }
    case math::DerivOrder::DER_1:
    case math::DerivOrder::DER_2:
    case math::DerivOrder::DER_3:
    {
      jobRes = getGeoDeriv(pathWay, deriv, order);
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


JobResult JobObjGeo3dCircularPos::getGeoParamMax(double& paramMax)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  paramMax = m_pathLength;

  return jobRes;
}


JobResult JobObjGeo3dCircularPos::getGeoPosPathLength(double& wayPosMax)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  wayPosMax = m_pathLength;

  return jobRes;
}


GeoPosPathType JobObjGeo3dCircularPos::getGeoPosPathType() const
{
  return m_geoPosPathType;
}


::motion::core::cmd::PosCap JobObjGeo3dCircularPos::getPosCapInfo() const
{
  return m_posCap;
}


std::uint32_t JobObjGeo3dCircularPos::getConsistencyCounter() const
{
  return m_consistencyCounter;
}

JobResult JobObjGeo3dCircularPos::getFlagPosMove(bool& flagPosMove)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  flagPosMove = m_flagPosMove;

  return jobRes;
}

JobResult JobObjGeo3dCircularPos::setGeoPosStart(const cmd::PositionT& newPos)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_startPos3D = newPos;
  return JobResult::STS_OK;
}


JobResult JobObjGeo3dCircularPos::setGeoPosEnd(const cmd::PositionT& newPos)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_endPos3D = newPos;
  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::setGeoPosIntermediate(const cmd::PositionT& newIntermediatePos)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_imdPoint3D = newIntermediatePos;
  return JobResult::STS_OK;
}


void JobObjGeo3dCircularPos::setPosCapInfo(const cmd::PosCap posCap)
{
  m_posCap = posCap;
}

void JobObjGeo3dCircularPos::setDirty()
{
  m_dirtyFlag = true;
}

JobResult JobObjGeo3dCircularPos::getRotationDir(cmd::RotationDirection& rotDir) 
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  rotDir = m_rotDir;

  return jobRes;
}

JobResult JobObjGeo3dCircularPos::getCenterPoint(cmd::PositionT& centerPoint) const
{
  centerPoint = m_centerPoint3D;
  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::getRadius(double& radius) const
{
  radius = m_radius;
  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::getStartAngle(double& startAngle)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  startAngle = m_startAngle;

  return jobRes;
}

JobResult JobObjGeo3dCircularPos::getEndAngle(double& endAngle)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  endAngle = m_endAngle;

  return jobRes;
}

JobResult JobObjGeo3dCircularPos::getRotationAxis(Eigen::Vector3d& rotAxis)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  rotAxis = m_rotAxis3D;

  return jobRes;
}

bool JobObjGeo3dCircularPos::isFullCircle() const
{
  return false;
}

JobResult JobObjGeo3dCircularPos::setCenterPoint(const cmd::PositionT& /*newCenterPoint*/)
{
  return JobResult::ERR_FKT_NOT_SUPPORTED;
}

JobResult JobObjGeo3dCircularPos::setRadius(const double& /*newRadius*/)
{
  return JobResult::ERR_FKT_NOT_SUPPORTED;
}

void JobObjGeo3dCircularPos::deleteFullCircle()
{
}

JobResult JobObjGeo3dCircularPos::setRotationDirection(const motion::core::cmd::RotationDirection& /*rotationDirection*/)
{
  return JobResult::ERR_FKT_NOT_SUPPORTED;
}

// *************************************************************************
// Job methods
// *************************************************************************

JobResult JobObjGeo3dCircularPos::selectPosCap(cmd::kin::CmdTargetCOS targetCOS, cmd::PosCap& posCap)
{
  // Only PCS, MCS, WCS and CCS are supported as target COS. Select the matching
  // position capability: PCS/MCS use the MCS cap, WCS/CCS use the WCS cap.
  switch (targetCOS)
  {
    case cmd::kin::CmdTargetCOS::PCS:
    case cmd::kin::CmdTargetCOS::MCS:
      posCap = m_kinPoseCapMCSPtr->get().m_posCap;
      return JobResult::STS_OK;
    case cmd::kin::CmdTargetCOS::WCS:
    case cmd::kin::CmdTargetCOS::CCS:
      posCap = m_kinPoseCapWCSPtr->get().m_posCap;
      return JobResult::STS_OK;
    default:
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                              "Unsupported target coordinate system for the circle intermediate point: targetCOS = %u (only PCS, MCS, WCS and CCS are supported).",
                              static_cast<std::uint32_t>(targetCOS));
      m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_INVALID_PARAMETER;
  }
}

JobResult JobObjGeo3dCircularPos::handleEmptyCircleData()
{
  if (!geo::comparePositionTEqual(m_startPos3D, m_endPos3D, geo::STD_GEO_EPS))
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "No circle parameters commanded, but start and end position differ: start = (%g, %g, %g), end = (%g, %g, %g).",
                            m_startPos3D.x(), m_startPos3D.y(), m_startPos3D.z(),
                            m_endPos3D.x(), m_endPos3D.y(), m_endPos3D.z());
    m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    return JobResult::ERR_INVALID_PARAMETER;
  }

  m_isRealCircle = false;
  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::transformToPCS(const cmd::PositionT& posInSourceCOS, cmd::PositionT& posInPCS, cmd::kin::CmdTargetCOS sourceCOS)
{
  cmd::KinPose kinPoseSourceCOS {}, kinPosePCS {};
  kinPoseSourceCOS.m_pose.m_pos = posInSourceCOS;

  const JobResult jobRes = m_cmd->get()->toIKinCmd()->runFwdTrafoJobList(kinPoseSourceCOS, kinPosePCS, cmdCoordSysToCoordSys(sourceCOS), cmd::CoordSys::PCS);
  if (job::jobStatusFailed(jobRes))
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                            (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_cmd->get()->getFrame()->getSourceInfo(),
                            __FILE__, __FUNCTION__, __LINE__);
    m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    return jobRes;
  }

  posInPCS = kinPosePCS.m_pose.m_pos;
  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::transformFromPCS(const cmd::PositionT& posInPCS, cmd::PositionT& posInTargetCOS, cmd::kin::CmdTargetCOS targetCOS)
{
  cmd::KinPose kinPosePCS {}, kinPoseTargetCOS {};
  kinPosePCS.m_pose.m_pos = posInPCS;

  const JobResult jobRes = m_cmd->get()->toIKinCmd()->runBwdTrafoJobList(kinPosePCS, kinPoseTargetCOS, cmd::CoordSys::PCS, cmdCoordSysToCoordSys(targetCOS));
  if (job::jobStatusFailed(jobRes))
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_BWD_TRAFO_JOBLIST,
                            (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_cmd->get()->getFrame()->getSourceInfo(),
                            __FILE__, __FUNCTION__, __LINE__);
    m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    return jobRes;
  }

  posInTargetCOS = kinPoseTargetCOS.m_pose.m_pos;
  return JobResult::STS_OK;
}

bool JobObjGeo3dCircularPos::hasIncrementalIpCoordinate(const cmd::CmdCircleData& circleData)
{
  for (std::uint32_t i = 0; i < circleData.m_size; i++)
  {
    const auto& extMeaning = circleData.m_data[i].m_extCircleMeaning;
    const bool isIpCoordinate = (extMeaning.m_meaning == cmd::CircleMeaning::IP_X) ||
                                (extMeaning.m_meaning == cmd::CircleMeaning::IP_Y) ||
                                (extMeaning.m_meaning == cmd::CircleMeaning::IP_Z);
    if (isIpCoordinate && (extMeaning.m_attribute == cmd::AddAttributes::INCR_VALUE))
    {
      return true;
    }
  }

  return false;
}

JobResult JobObjGeo3dCircularPos::extractIntermediatePoint(const cmd::PositionT& startPosInTargetCOS, cmd::PositionT& imdPointTargetCOS, std::uint8_t (&checkImdPoint)[3])
{
  const auto& circleData = m_cmd3dCircleData->get();

  for (std::uint32_t i = 0; i < circleData.m_size; i++)
  {
    const auto& entry = circleData.m_data[i];
    const bool isIncr = (entry.m_extCircleMeaning.m_attribute == cmd::AddAttributes::INCR_VALUE);
    switch (entry.m_extCircleMeaning.m_meaning)
    {
      case motion::core::cmd::CircleMeaning::IP_X:
        checkImdPoint[0] += 1;
        imdPointTargetCOS.x() = entry.m_value + (isIncr ? startPosInTargetCOS.x() : 0.0);
        break;
      case motion::core::cmd::CircleMeaning::IP_Y:
        checkImdPoint[1] += 1;
        imdPointTargetCOS.y() = entry.m_value + (isIncr ? startPosInTargetCOS.y() : 0.0);
        break;
      case motion::core::cmd::CircleMeaning::IP_Z:
        checkImdPoint[2] += 1;
        imdPointTargetCOS.z() = entry.m_value + (isIncr ? startPosInTargetCOS.z() : 0.0);
        break;
      default:
        m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                                "Unsupported circle parameter at index %u for the intermediate point: circleMeaning = %u, value = %g (only IP_X, IP_Y and IP_Z are supported).",
                                i, static_cast<std::uint32_t>(entry.m_extCircleMeaning.m_meaning), entry.m_value);
        m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
        return JobResult::ERR_NOK;
    }
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::getIntermediatePoint()
{
  std::uint8_t checkImdPoint[3] = {0, 0, 0};
  ::motion::core::cmd::PositionT imdPointTargetCOS {};
  m_diagnosis = m_iObjPtr->get()->getDiagnosis();
  m_isRealCircle = true;
  m_flagInitDone = false;

  const cmd::kin::CmdTargetCOS targetCOS = m_cmdTargetCOS->get();
  const bool isPCS = (targetCOS == cmd::kin::CmdTargetCOS::PCS);

  cmd::PosCap posCap {};
  JobResult jobRes = selectPosCap(targetCOS, posCap);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // Cache the circle data reference to avoid repeated accessor calls.
  const auto& circleData = m_cmd3dCircleData->get();

  if (circleData.m_size == 0)
  {
    return handleEmptyCircleData();
  }

  // The start pose is stored in PCS. For the common PCS case no transformation is
  // needed. For non-PCS incremental commands the offset must be added in the
  // target COS, so the start pose is transformed via bwd trafo (only when needed).
  ::motion::core::cmd::PositionT startPosInTargetCOS {m_startPos3D};
  if (!isPCS && hasIncrementalIpCoordinate(circleData))
  {
    jobRes = transformFromPCS(m_startPos3D, startPosInTargetCOS, targetCOS);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  jobRes = extractIntermediatePoint(startPosInTargetCOS, imdPointTargetCOS, checkImdPoint);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // Validate intermediate point parameters based on position capability
  jobRes = validateIntermediatePointParameters(checkImdPoint, posCap, imdPointTargetCOS);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // Fast path: for PCS the intermediate point is already in PCS -> just copy.
  if (isPCS)
  {
    m_imdPoint3D = imdPointTargetCOS;
    return JobResult::STS_OK;
  }

  // Non-PCS (e.g. MCS, WCS, CCS): forward transformation into PCS.
  return transformToPCS(imdPointTargetCOS, m_imdPoint3D, targetCOS);
}

JobResult JobObjGeo3dCircularPos::calcLinesForSafeZones()
{
  if (!m_safeZoneLines)
  {
    // there is no safe zone check in this command -> no calculation of additional line
    return JobResult::STS_OK;
  }

  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if ( !m_isRealCircle ||  (m_radius < geo::STD_GEO_SAFE_ZONES_PREC))
  {
    // there is no circular part in this command
    return JobResult::STS_OK;

  }

  auto& lines = m_safeZoneLines->getRef().m_lines;
  if (lines.empty())
  {
    MOTION_CORE_TRACE_ERROR("Vector for safe zone lines is empty!");
  }
  else
  {
    // First element has to be deleted because it contains the straight line from start to end point!
    lines.erase(lines.begin());
  }

  // for further information on calculation of safe zone lines follow the link
  // <a href = "https://inside-docupedia.bosch.com/confluence/display/EDCA/Consideration+of+safe+zones">https://inside-docupedia.bosch.com/confluence/display/EDCA/Consideration+of+safe+zones"</a>


  double phi = 2 * acos(1 - geo::STD_GEO_SAFE_ZONES_PREC / m_radius);
  auto dCircWay = phi * m_radius;
  auto steps = static_cast<std::uint32_t> (ceil(m_pathLength / dCircWay));
  auto dWay = m_pathLength / steps;

  cmd::SafeZoneLineT addLine {};
  getGeoPosStart(addLine.m_start.m_pose.m_pos);

  std::uint32_t cnt = 0;
  while (cnt < steps)
  {
    cnt++;
    getGeoPos(cnt * dWay, addLine.m_end.m_pose.m_pos);

    // add additional safe zone line to output
    lines.push_back(addLine);

    addLine.m_start = addLine.m_end;
  }

  return JobResult::STS_OK;
}


// ***********************************************************************
//   Helper methods
// ***********************************************************************

JobResult JobObjGeo3dCircularPos::validateIntermediatePointParameters(const std::uint8_t checkImdPoint[3], cmd::PosCap posCap, cmd::PositionT& imdPointTargetCOS)
{
  struct AxisInfo
  {
    std::uint8_t index;
    const char* name;
  };

  std::vector<AxisInfo> requiredAxes;

  switch (posCap)
  {
    case cmd::PosCap::POS_3D:
      requiredAxes = {{0, "IP_X"}, {1, "IP_Y"}, {2, "IP_Z"}};
      break;
    case cmd::PosCap::POS_XY:
      requiredAxes = {{0, "IP_X"}, {1, "IP_Y"}};
      imdPointTargetCOS.z() = 0.0;
      break;
    case cmd::PosCap::POS_ZX:
      requiredAxes = {{0, "IP_X"}, {2, "IP_Z"}};
      imdPointTargetCOS.y() = 0.0;
      break;
    case cmd::PosCap::POS_YZ:
      requiredAxes = {{1, "IP_Y"}, {2, "IP_Z"}};
      imdPointTargetCOS.x() = 0.0;
      break;
    default:
      MOTION_CORE_TRACE_WARNING("Unsupported Position Capability for commanding the intermediate point of a 3D circle: PosCap = %u", static_cast<std::uint32_t>(posCap));
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                              "Unsupported position capability for the circle intermediate point: posCap = %u (only POS_3D, POS_XY, POS_ZX and POS_YZ are supported).",
                              static_cast<std::uint32_t>(posCap));
      m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_NOK;
  }

  std::string missingParams;
  std::string duplicateParams;

  for (const auto& axis : requiredAxes)
  {
    if (checkImdPoint[axis.index] == 0)
    {
      if (!missingParams.empty()) missingParams += ",";
      missingParams += " ";
      missingParams += axis.name;
    }
    else if (checkImdPoint[axis.index] >= 2)
    {
      if (!duplicateParams.empty()) duplicateParams += ",";
      duplicateParams += " ";
      duplicateParams += axis.name;
    }
  }

  if (!missingParams.empty())
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, 
                            m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "Circle parameter(s) not written:%s", missingParams.c_str());
    return JobResult::ERR_DATA_NEVER_WRITTEN;
  }

  if (!duplicateParams.empty())
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, 
                            m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "Circle parameter(s) written multiple times:%s", duplicateParams.c_str());
    return JobResult::ERR_DATA_DOUBLE_WRITE;
  }

  return JobResult::STS_OK;
}

void JobObjGeo3dCircularPos::calcCircleCenterPoint(Eigen::Vector3d startPoint, Eigen::Vector3d imdPoint, Eigen::Vector3d endPoint)
{
  // solving the linear system a*m=b: a:matrix, b:vector, m:center point
  double a11 = (-2.0 * startPoint.x()) + (2.0 * imdPoint.x());
  double a12 = (-2.0 * startPoint.y()) + (2.0 * imdPoint.y());
  double a21 = (-2.0 * startPoint.x()) + (2.0 * endPoint.x());
  double a22 = (-2.0 * startPoint.y()) + (2.0 * endPoint.y());
  double b1 = -(startPoint.x() * startPoint.x()) - (startPoint.y() * startPoint.y()) + (imdPoint.x() * imdPoint.x()) + (imdPoint.y() * imdPoint.y());
  double b2 = -(startPoint.x() * startPoint.x()) - (startPoint.y() * startPoint.y()) + (endPoint.x() * endPoint.x()) + (endPoint.y() * endPoint.y());

  double my = ((-a11 * b2) + (a21 * b1)) / ((-a22 * a11) + (a12 * a21));
  double mx = ((-a22 * b1) + (a12 * b2)) / ((-a22 * a11) + (a12 * a21));

  m_centerPoint2D.x() = mx;
  m_centerPoint2D.y() = my;
  m_centerPoint2D.z() = m_zValue2D;
}

JobResult JobObjGeo3dCircularPos::handlePointsOnStraightLine(const char* dominantAxis)
{
  if (!m_flagInitDone)
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_POINTS_ON_STRAIGHT_LINE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "Start, intermediate and end point are on a straight line (detected via %s axis): start = (%g, %g, %g), intermediate = (%g, %g, %g), end = (%g, %g, %g).",
                            dominantAxis,
                            m_startPos3D.x(), m_startPos3D.y(), m_startPos3D.z(),
                            m_imdPoint3D.x(), m_imdPoint3D.y(), m_imdPoint3D.z(),
                            m_endPos3D.x(), m_endPos3D.y(), m_endPos3D.z());
    m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    return JobResult::ERR_NOK;
  }

  m_isRealCircle = false;
  m_pathLength = 0.0;
  m_flagPosMove = false;
  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::checkPointsForCircIpo(Eigen::Vector3d startPoint, Eigen::Vector3d imdPoint, Eigen::Vector3d endPoint)
{
  // check, if two points are the same
  if (geo::comparePositionTEqual(m_startPos3D, m_imdPoint3D, geo::STD_GEO_EPS) ||
      geo::comparePositionTEqual(m_startPos3D, m_endPos3D, geo::STD_GEO_EPS) ||
      geo::comparePositionTEqual(m_imdPoint3D, m_endPos3D, geo::STD_GEO_EPS))
  {
    if (!m_flagInitDone)
    {
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                              "At least two of the commanded circle points are equal: start = (%g, %g, %g), intermediate = (%g, %g, %g), end = (%g, %g, %g).",
                              m_startPos3D.x(), m_startPos3D.y(), m_startPos3D.z(),
                              m_imdPoint3D.x(), m_imdPoint3D.y(), m_imdPoint3D.z(),
                              m_endPos3D.x(), m_endPos3D.y(), m_endPos3D.z());
      m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_NOK;
    }
    else
    {
      m_isRealCircle = false;
      m_pathLength = 0.0;
      m_flagPosMove = false;
      return JobResult::STS_OK;
    }
  }

  // check, if the given points are on a straight line
  if (fabs(startPoint.x() - endPoint.x()) > geo::STD_GEO_EPS)
  {
    double lambda = (imdPoint.x() - startPoint.x()) / (startPoint.x() - endPoint.x());
    double imdY = startPoint.y() + (lambda * (startPoint.y() - endPoint.y()));
    double imdZ = startPoint.z() + (lambda * (startPoint.z() - endPoint.z()));
    if ((fabs(imdPoint.y() - imdY) < geo::STD_GEO_EPS) && (fabs(imdPoint.z() - imdZ) < geo::STD_GEO_EPS))
    {
      return handlePointsOnStraightLine("X");
    }
  }
  if (fabs(startPoint.y() - endPoint.y()) > geo::STD_GEO_EPS)
  {
    double lambda = (imdPoint.y() - startPoint.y()) / (startPoint.y() - endPoint.y());
    double imdX = startPoint.x() + (lambda * (startPoint.x() - endPoint.x()));
    double imdZ = startPoint.z() + (lambda * (startPoint.z() - endPoint.z()));
    if ((fabs(imdPoint.x() - imdX) < geo::STD_GEO_EPS) && (fabs(imdPoint.z() - imdZ) < geo::STD_GEO_EPS))
    {
      return handlePointsOnStraightLine("Y");
    }
  }
  if (fabs(startPoint.z() - endPoint.z()) > geo::STD_GEO_EPS)
  {
    double lambda = (imdPoint.z() - startPoint.z()) / (startPoint.z() - endPoint.z());
    double imdX = startPoint.x() + (lambda * (startPoint.x() - endPoint.x()));
    double imdY = startPoint.y() + (lambda * (startPoint.y() - endPoint.y()));
    if ((fabs(imdPoint.x() - imdX) < geo::STD_GEO_EPS) && (fabs(imdPoint.y() - imdY) < geo::STD_GEO_EPS))
    {
      return handlePointsOnStraightLine("Z");
    }
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeo3dCircularPos::calcGeoData()
{
  // check, if real circle
  if (!m_isRealCircle)
  {
    m_pathLength = 0.0;
    m_flagPosMove = false;
    return JobResult::STS_OK;
  }

  // check, if points are the same or on a straight line
  JobResult jobRes = checkPointsForCircIpo(m_startPos3D, m_imdPoint3D, m_endPos3D);
  if (jobRes == JobResult::ERR_NOK)
  {
    m_flagPosMove = false;
    return JobResult::ERR_NOK;
  }
  // check again, if real circle
  if (!m_isRealCircle)
  {
    m_pathLength = 0.0;
    m_flagPosMove = false;
    return JobResult::STS_OK;
  }

  // get the normal vectors from circle plane and PCS plane
  Eigen::Vector3d imdPointToStartPoint3D = m_startPos3D - m_imdPoint3D;
  Eigen::Vector3d imdPointToEndPoint3D = m_endPos3D - m_imdPoint3D;

  Eigen::Vector3d normCirc3D = imdPointToStartPoint3D.cross(imdPointToEndPoint3D);
  Eigen::Vector3d normPCS3D(0.0, 0.0, 1.0);

  normCirc3D.normalize();
  
  // get the rotation axis and the rotation angle for the coordinate transformation
  m_rotAxis3D = normCirc3D.cross(normPCS3D);

  double skalarNorm = normCirc3D.dot(normPCS3D);
  double angleCosRot = skalarNorm / (normPCS3D.norm() * normCirc3D.norm());
  double angleRot = acos(angleCosRot);
  m_rotAxis3D.normalize();

  // prepare Quaternions for transformation
  m_rotQ = Eigen::AngleAxis<double>(angleRot, m_rotAxis3D);
  m_rotQ.normalize();

  // transform start point, intermediate point and end point to circle plane
  Eigen::Vector3d startPos2D {};
  startPos2D = m_rotQ * m_startPos3D;
  Eigen::Vector3d imdPoint2D {};
  imdPoint2D = m_rotQ * m_imdPoint3D;
  Eigen::Vector3d endPos2D {};
  endPos2D = m_rotQ * m_endPos3D;

  if ((fabs(startPos2D.z() - imdPoint2D.z()) > geo::STD_GEO_EPS) || (fabs(endPos2D.z() - imdPoint2D.z()) > geo::STD_GEO_EPS))
  {
    m_flagPosMove = false;
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_GENERAL, DETAILED_DIAG_MATH_ERROR, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "The commanded circle points are not on a common plane: z-value in circle plane startPos2D = %g, imdPoint2D = %g, endPos2D = %g.",
                            startPos2D.z(), imdPoint2D.z(), endPos2D.z());
    m_diagnosis->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    MOTION_CORE_TRACE_ERROR("Error from calcGeoData(), errorCode: 0x%x, z-value in circle plane: startPos2D=%g, intermPos2D=%g, endPos2D=%g",
                            static_cast<std::uint32_t>(JobResult::ERR_MATH), startPos2D.z(), imdPoint2D.z(), endPos2D.z());
    return JobResult::ERR_MATH;
  }

  // z value is the same for all points on the circle plane
  m_zValue2D = startPos2D.z();

  // calculate center point and radius
  calcCircleCenterPoint(startPos2D, imdPoint2D, endPos2D);
  m_radius = sqrt(POW2(m_centerPoint2D.x() - startPos2D.x()) + POW2(m_centerPoint2D.y() - startPos2D.y()));

  m_centerPoint3D = m_rotQ.conjugate() * m_centerPoint2D;

  // calculate start angle, end angle and path length
  // translate the points, so that the center point is in the origin
  Eigen::Vector3d startPos2DOrigin = startPos2D - m_centerPoint2D;
  Eigen::Vector3d endPos2DOrigin = endPos2D - m_centerPoint2D;
  // calculate angles using atan2 (-Pi...Pi)
  m_startAngle = std::atan2(startPos2DOrigin.y(), startPos2DOrigin.x());
  m_endAngle = std::atan2(endPos2DOrigin.y(), endPos2DOrigin.x());

  if (!m_flagInitDone)
  {
    //calculate the angle of the intermediate point
    Eigen::Vector3d imdPoint2DOrigin = imdPoint2D - m_centerPoint2D;
    double imdAngle = std::atan2(imdPoint2DOrigin.y(), imdPoint2DOrigin.x());

    // determine rotation direction
    if (((imdAngle < m_endAngle) && (imdAngle < m_startAngle) && (m_endAngle > m_startAngle)) ||
        ((imdAngle > m_endAngle) && (imdAngle < m_startAngle) && (m_endAngle < m_startAngle)) ||
        ((imdAngle > m_endAngle) && (imdAngle > m_startAngle) && (m_endAngle > m_startAngle)))
    {
      m_rotDir = cmd::RotationDirection::CW;
    }
    else
    {
      m_rotDir = cmd::RotationDirection::CCW;
    }
    m_flagInitDone = true;
  }

  // calculate path length
  if ((m_rotDir == cmd::RotationDirection::CW) && (m_startAngle <= m_endAngle))
  {
    m_startAngle += 2 * math::PI;
  }
  if ((m_rotDir == cmd::RotationDirection::CCW) && (m_endAngle <= m_startAngle))
  {
    m_endAngle += 2 * math::PI;
  }
  m_pathLength = m_radius * fabs(m_endAngle - m_startAngle);

  // determine if there is some position movement
  m_flagPosMove = m_pathLength >= geo::STD_GEO_EPS_WAY;

  return JobResult::STS_OK;
}


JobResult JobObjGeo3dCircularPos::checkValidGeoData()
{
  JobResult jobRes {JobResult::STS_OK};

  if (m_dirtyFlag)
  {
    jobRes = calcGeoData();
    if (jobStatusSucceeded(jobRes))
    {
      m_dirtyFlag = false;
    }
  }

  return jobRes;
}

void JobObjGeo3dCircularPos::interpolate3D(double pathLength, cmd::PositionT& pointTargetPCS)
{
  // check, if real circle
  if (!m_isRealCircle)
  {
    pointTargetPCS = m_startPos3D;
    return;
  }

  // calculate the angle of the ipo path
  double angleIpo = pathLength / m_radius;

  double angleTarget = 0.0;

  if (m_rotDir == cmd::RotationDirection::CW)
  {
    angleTarget = m_startAngle - angleIpo;
  }
  if (m_rotDir == cmd::RotationDirection::CCW)
  {
    angleTarget = m_startAngle + angleIpo;
  }

  // calculate target position in circle plane
  Eigen::Vector3d pointTarget2D {};
  pointTarget2D.x() = m_centerPoint2D.x() + (m_radius * cos(angleTarget));
  pointTarget2D.y() = m_centerPoint2D.y() + (m_radius * sin(angleTarget));
  pointTarget2D.z() = m_centerPoint2D.z();

  pointTargetPCS = m_rotQ.conjugate() * pointTarget2D;

  return;
}

JobResult JobObjGeo3dCircularPos::getGeoDeriv(double pathLength, cmd::PositionT& deriv, math::DerivOrder derivOrder)
{
  JobResult jobRes = checkValidGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (!m_isRealCircle)
  {
    deriv = {0.0, 0.0, 0.0};
  }
  else
  {
    cmd::PositionT pointTarget2D {0.0, 0.0, 0.0};
    double innerDeriv {};
    double angleTarget {};
    double angleIpo = pathLength / m_radius;

    if (m_rotDir == cmd::RotationDirection::CW)
    {
      angleTarget = m_startAngle - angleIpo;
      innerDeriv = -1 / m_radius;
    }
    if (m_rotDir == cmd::RotationDirection::CCW)
    {
      angleTarget = m_startAngle + angleIpo;
      innerDeriv = 1 / m_radius;
    }

    // the derivation calculations are reparameterized directly
    switch (derivOrder)
    {
      case math::DerivOrder::DER_1:
        pointTarget2D.x() = m_radius * innerDeriv * -sin(angleTarget);
        pointTarget2D.y() = m_radius * innerDeriv* cos(angleTarget);
        break;
      case math::DerivOrder::DER_2:
        pointTarget2D.x() = m_radius * POW2(innerDeriv) * -cos(angleTarget);
        pointTarget2D.y() = m_radius * POW2(innerDeriv) * -sin(angleTarget);
        break;
      case math::DerivOrder::DER_3:
        pointTarget2D.x() = m_radius * POW3(innerDeriv) * sin(angleTarget);
        pointTarget2D.y() = m_radius * POW3(innerDeriv) * -cos(angleTarget);
        break;
      default:
        break;
    }

    pointTarget2D.z() = 0.0;

    // transform back to PCS
    deriv = m_rotQ.conjugate() * pointTarget2D;
  }

  return JobResult::STS_OK;
}
