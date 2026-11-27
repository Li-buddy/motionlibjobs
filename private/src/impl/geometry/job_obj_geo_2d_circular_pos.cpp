
/// @file
///
/// This file is part of the motion library and implements the job object
/// for 2d circular position geometry with additional linear z coordinate (helical movement).
///
/// https://inside-docupedia.bosch.com/confluence/display/EDCA/Circle+definition+and+calculation
/// 
/// SPDX-FileCopyrightText: Copyright (C) 2023 Bosch Rexroth AG
/// 
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_geo_2d_circular_pos.h"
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
#include "motion/jobs/interface/i_active_plane.h"
#include "motion/jobs/interface/kin_basic_helper.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/core/extension/i_obj.h"
#include "motion/common/dia.h"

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

motion::core::IAmCreatable* JobObjGeo2dCircularPos::createNew() const
{
  return new JobObjGeo2dCircularPos();
}


motion::core::IAmCreatable::IDType JobObjGeo2dCircularPos::getID() const
{
  return "motion::core::job::JobObjGeo2dCircularPos";
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjGeo2dCircularPos::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult result = JobResult::STS_OK;

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this]() { return self->initHelicalData(); }, "JobObjGeo2dCircularPos::initHelicalData()", SectionNameList::g_checkGeo.getID());
      jobList->addJob([self = this]() { return self->calcLinesForSafeZones(); }, "JobObjGeo2dCircularPos::calcLinesForSafeZones()", SectionNameList::g_safeZoneMod.getID());
      break;

    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjGeo2dCircularPos::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  results.push_back(IActivePlanePtr::registerRead(handler, &job::SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo2dCircularPos::initHelicalData", m_actPlane));
  results.push_back(cmd::CmdCircleDataJD::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo2dCircularPos::initHelicalData", m_cmdCircleData));
  results.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo2dCircularPos::initHelicalData", m_cmd));
  results.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo2dCircularPos::initHelicalData", m_iObjPtr));
  GroupParGeometry* groupParGeometry {};
  results.push_back(GroupParGeometry::registerReadMutable(handler, &SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeo2dCircularPos::registerInputs()", groupParGeometry));

  results.push_back(SafeZoneLines::registerReadMutable(handler, &SectionNameList::g_safeZoneMod, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjGeo2dCircularPos::calcLinesForSaveZones()", m_safeZoneLines));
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

  groupParGeometry->getRef() = m_groupGeometry;

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  std::vector<JobResult> results;
  results.push_back(IGeoPosPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjGeo3dCircularPos::registerOutputs()", &m_iGeoPosPtr));

  JobResult res = checkResultsVector(results);
  if (jobStatusFailed(res))
  {
    return res;
  }

  return JobResult::STS_OK;
}


std::string JobObjGeo2dCircularPos::getJobString() const
{
  std::string res("geo2dCircularPos(");

  cmd::PositionT position;
  bool valueSet = false;
  getGeoPosEnd(position);
  cmd::PosCap cap = getPosCapInfo();
  
  if (posCapHasCoord(cap, cmd::POS_CAP_X))
  {
    res += std::format("{}={:g}", meaningToString(cmd::Meaning::X), position.x());
    valueSet = true;
  }
  if (posCapHasCoord(cap, cmd::POS_CAP_Y))
  {
    if (valueSet) { res += ","; }
    res += std::format("{}={:g}", meaningToString(cmd::Meaning::Y), position.y());
    valueSet = true;
  }
  if (posCapHasCoord(cap, cmd::POS_CAP_Z))
  {
    if (valueSet) { res += ","; }
    res += std::format("{}={:g}", meaningToString(cmd::Meaning::Z), position.z());
  }

  return res + ")";
}


// ***********************************************************************
//   Implementation of IGeoPos interface
// ***********************************************************************

JobResult JobObjGeo2dCircularPos::setGeoPosStart(const cmd::PositionT& newPos)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_startPosPlane = m_actPlane->get()->getPlaneCoordFromPos3(newPos);
  return JobResult::STS_OK;
}


JobResult JobObjGeo2dCircularPos::setGeoPosEnd(const cmd::PositionT& newPos)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_endPosPlane = m_actPlane->get()->getPlaneCoordFromPos3(newPos);
  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::setGeoPosIntermediate(const cmd::PositionT& /*newPos*/)
{
  return JobResult::ERR_FKT_NOT_SUPPORTED;
}

JobResult JobObjGeo2dCircularPos::setCenterPoint(const::motion::core::cmd::PositionT& newCenterPoint)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_centerPointPlane = m_actPlane->get()->getPlaneCoordFromPos3(newCenterPoint);
  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::setRadius(const double& newRadius)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_radius = newRadius;

  return JobResult::STS_OK;
}

void JobObjGeo2dCircularPos::deleteFullCircle( )
{
  m_fullCircle = false;
}

JobResult JobObjGeo2dCircularPos::setRotationDirection(const motion::core::cmd::RotationDirection& rotationDirection)
{
  m_consistencyCounter++;
  m_dirtyFlag = true;
  m_rotDir = rotationDirection;
  m_circleType = CircleType::CENTER_POINT; // Inserted circle: the circle type must not be UNDEFINED to calculate the circle parameters inside calcGeoData

  return JobResult::STS_OK;
}

void JobObjGeo2dCircularPos::setPosCapInfo(const ::motion::core::cmd::PosCap posCap)
{
  m_posCap = posCap;
}

void JobObjGeo2dCircularPos::setDirty()
{
  m_dirtyFlag = true;
}


JobResult JobObjGeo2dCircularPos::getGeoPos(double pathWay, cmd::PositionT& pos, PathReference ref)
{
  checkValidGeoData();
  
  if (!m_flagPosMove)
  {
    // no position movement at current command
    m_actPlane->get()->setPosFromPlaneCoord3(m_startPosPlane, pos);
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    pathWay = m_pathLength - pathWay;
  }

  interpolateHelicalPos(pathWay, pos);

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getGeoPosStart(cmd::PositionT& pos) const
{
  m_actPlane->get()->setPosFromPlaneCoord3(m_startPosPlane, pos);
  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getGeoPosEnd(cmd::PositionT& pos) const
{
  m_actPlane->get()->setPosFromPlaneCoord3(m_endPosPlane, pos);
  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getGeoPosDeriv(double pathWay, cmd::PositionT& deriv, motion::core::math::DerivOrder order, PathReference ref)
{
  checkValidGeoData();
  
  if (!m_flagPosMove)
  {
    // no position movement at current command
    if (order == math::DerivOrder::DER_0)
    {
      m_actPlane->get()->setPosFromPlaneCoord3(m_startPosPlane, deriv);
    }
    else
    {
      deriv = cmd::PositionT {0, 0, 0};
    }
    return JobResult::STS_OK;
  }

  if (ref == PathReference::PATH_END)
  {
    pathWay = m_pathLength - pathWay;
  }

  JobResult jobRes {JobResult::STS_OK};
  switch (order)
  {
    case motion::core::math::DerivOrder::DER_0:
    {
      jobRes = getGeoPos(pathWay, deriv, PathReference::PATH_START);
      break;
    }
    case motion::core::math::DerivOrder::DER_1:
    case motion::core::math::DerivOrder::DER_2:
    case motion::core::math::DerivOrder::DER_3:
    {
      getGeoDeriv(pathWay, deriv, order);
      break;
    }
    default:
    {
      deriv.fill(0.0);
    }
  }
  return jobRes;
}


JobResult JobObjGeo2dCircularPos::getGeoParamMax(double& pathWayPos)
{
  checkValidGeoData();
  
  pathWayPos = m_pathLength;

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getGeoPosPathLength(double& wayPosMax)
{
  checkValidGeoData();

  wayPosMax = m_pathLength;

  return JobResult::STS_OK;
}

GeoPosPathType JobObjGeo2dCircularPos::getGeoPosPathType() const
{
  return m_geoPosPathType;
}

::motion::core::cmd::PosCap JobObjGeo2dCircularPos::getPosCapInfo() const
{
  return m_posCap;
}

JobResult JobObjGeo2dCircularPos::getCenterPoint(::motion::core::cmd::PositionT& centerPoint) const
{
  m_actPlane->get()->setPosFromPlaneCoord3(m_centerPointPlane, centerPoint);
  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getRadius(double& radius) const
{
  radius = m_radius;
  return JobResult::STS_OK;
}

bool JobObjGeo2dCircularPos::isFullCircle( ) const
{
  return m_fullCircle;
}

JobResult JobObjGeo2dCircularPos::getStartAngle(double& startAngle)
{
  checkValidGeoData();
  
  startAngle = m_startAngle;

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getEndAngle(double& endAngle)
{
  checkValidGeoData();
  
  endAngle = m_endAngle;

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getRotationAxis(Eigen::Vector3d& rotAxis)
{
  checkValidGeoData();
  
  rotAxis = m_rotAxis;

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::getRotationDir(motion::core::cmd::RotationDirection& rotDir)
{
  checkValidGeoData();
  
  rotDir = m_rotDir;

  return JobResult::STS_OK;
}


std::uint32_t JobObjGeo2dCircularPos::getConsistencyCounter() const
{
  return m_consistencyCounter;
}


JobResult JobObjGeo2dCircularPos::getFlagPosMove(bool& flagPosMove)
{
  checkValidGeoData();
  
  flagPosMove = m_flagPosMove;

  return JobResult::STS_OK;
}

// *************************************************************************
// Job methods
// *************************************************************************

JobResult JobObjGeo2dCircularPos::initHelicalData()
{
  m_circleType = CircleType::UNDEF;
  m_rev = 0.0;
  m_diagnosis = m_iObjPtr->get()->getDiagnosis();
  
  // check for available plane
  m_planeCrdIdx = m_actPlane->get()->getPlaneCoordIdx();
  if (m_planeCrdIdx[2] == UNSET_IDX)
  {
    m_helical = false;
  }
  if ((m_planeCrdIdx[0] == UNSET_IDX) || (m_planeCrdIdx[1] == UNSET_IDX))
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_NO_ACTIVE_PLANE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "No valid active plane for the circular movement: plane coordinate indices are (%u, %u), both have to be set (unset index = %u).",
                            static_cast<unsigned>(m_planeCrdIdx[0]), static_cast<unsigned>(m_planeCrdIdx[1]), static_cast<unsigned>(UNSET_IDX));
    return JobResult::ERR_FKT_NOT_SUPPORTED;
  }


  // get the rotation direction
  m_rotDir = motion::core::cmd::RotationDirection::UNDEF;
  switch (m_cmd->get()->toIKinCmd()->getCmdType())
  {
    case cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW:
      m_rotDir = cmd::RotationDirection::CW;
      break;
    case cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW:
      m_rotDir = cmd::RotationDirection::CCW;
      break;
    default:
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_WRONG_KIN_CMD, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                              "Unsupported kinematic command type %d for a 2D circular movement (expected KIN_CMD_CIR_2D_CW or KIN_CMD_CIR_2D_CCW).",
                              static_cast<int>(m_cmd->get()->toIKinCmd()->getCmdType()));
      return JobResult::ERR_FKT_NOT_SUPPORTED;
      break;
  }

  // check contradictory parameters
  JobResult jobRes = checkInvalidCircleParameters();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // check consistance of parameters when any circle data was commanded
  bool centerPointCorrectionNeeded {false};
  if (m_cmdCircleData->get().m_size)
  {
    jobRes = checkCircleData(centerPointCorrectionNeeded);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  // adjustance of center point
  if (centerPointCorrectionNeeded)
  {
    jobRes = modifyCenterPoint();
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  jobRes = completeCircleData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::calcLinesForSafeZones()
{
  if (m_dirtyFlag)
  {
    calcGeoData();
  }

  if ((m_cirPart == 0.0) || !m_safeZoneLines || (m_radius < geo::STD_GEO_SAFE_ZONES_PREC))
  {
    // there is no circular part in this command
    // OR there is no safe zone check in this command -> no calculation of additional line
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
  auto steps = static_cast<std::uint32_t> (ceil(m_pathCir / dCircWay));
  auto dWay = m_pathLength / steps;
 
  cmd::SafeZoneLineT addLine{};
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

JobResult JobObjGeo2dCircularPos::checkInvalidCircleParameters()
{
  m_progCP[0] = false;
  m_progCP[1] = false;
  m_progCP[2] = false;
  
  if (m_cmdCircleData->get().m_size)
  {
    cmd::PositionT startPosPCS;
    m_actPlane->get()->setPosFromPlaneCoord3(m_startPosPlane, startPosPCS);
    cmd::PositionT centerPointPCS = startPosPCS;
    for (std::uint16_t cnt = 0; cnt < m_cmdCircleData->get().m_size; cnt++)
    {
      switch (m_cmdCircleData->get().m_data[cnt].m_extCircleMeaning.m_meaning)
      {
        case cmd::CircleMeaning::RADIUS:
          if (m_circleType != CircleType::UNDEF)
          {
            m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Inconsistent meaning: %s", circleMeaningToString(cmd::CircleMeaning::RADIUS));
            return JobResult::ERR_NOK;
          }
          m_circleType = CircleType::RADIUS;
          m_radius = m_cmdCircleData->get().m_data[cnt].m_value;
          break;
        case cmd::CircleMeaning::CP_X:
          if (m_progCP[0] || (m_circleType == CircleType::RADIUS))
          {
            m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Inconsistent meaning: %s", circleMeaningToString(cmd::CircleMeaning::CP_X));
            return JobResult::ERR_NOK;
          }
          m_circleType = CircleType::CENTER_POINT;
          m_progCP[0] = true;
          (m_cmdCircleData->get().m_data[cnt].m_extCircleMeaning.m_attribute == cmd::AddAttributes::ABS_VALUE) ?
            centerPointPCS.x() = m_cmdCircleData->get().m_data[cnt].m_value : centerPointPCS.x() = startPosPCS.x() + m_cmdCircleData->get().m_data[cnt].m_value;
          break;
        case cmd::CircleMeaning::CP_Y:
          if (m_progCP[1] || (m_circleType == CircleType::RADIUS))
          {
            m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Inconsistent meaning: %s", circleMeaningToString(cmd::CircleMeaning::CP_Y));
            return JobResult::ERR_NOK;
          }
          m_circleType = CircleType::CENTER_POINT;
          m_progCP[1] = true;
          (m_cmdCircleData->get().m_data[cnt].m_extCircleMeaning.m_attribute == cmd::AddAttributes::ABS_VALUE) ?
            centerPointPCS.y() = m_cmdCircleData->get().m_data[cnt].m_value : centerPointPCS.y() = startPosPCS.y() + m_cmdCircleData->get().m_data[cnt].m_value;
          break;
        case cmd::CircleMeaning::CP_Z:
          if (m_progCP[2] || (m_circleType == CircleType::RADIUS))
          {
            m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Inconsistent meaning: %s", circleMeaningToString(cmd::CircleMeaning::CP_Z));
            return JobResult::ERR_NOK;
          }
          m_circleType = CircleType::CENTER_POINT;
          m_progCP[2] = true;
          (m_cmdCircleData->get().m_data[cnt].m_extCircleMeaning.m_attribute == cmd::AddAttributes::ABS_VALUE) ?
            centerPointPCS.z() = m_cmdCircleData->get().m_data[cnt].m_value : centerPointPCS.z() = startPosPCS.z() + m_cmdCircleData->get().m_data[cnt].m_value;
          break;
        case cmd::CircleMeaning::REV:
        {
          if (m_rev != 0.0)
          {
            m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Inconsistent meaning: %s", circleMeaningToString(cmd::CircleMeaning::REV));
            return JobResult::ERR_NOK;
          }
          m_rev = round(m_cmdCircleData->get().m_data[cnt].m_value);
          if ((fabs(m_cmdCircleData->get().m_data[cnt].m_value - m_rev) > math::DBL_EQL_EPS) || m_rev < 0.0)
          {
            // diagnosis invalid revolution value
            m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_REVOLUTIONS, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                                    "Invalid number of revolutions commanded: %g (must be a non negative integer value).",
                                    m_cmdCircleData->get().m_data[cnt].m_value);
            return JobResult::ERR_INVALID_PARAMETER;
          }
          break;
        }
        default:
          m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                                  "Unsupported circle parameter at index %u: circleMeaning == %s, value = %g (only RADIUS, CP_X, CP_Y, CP_Z and REV are supported).",
                                  static_cast<unsigned>(cnt), circleMeaningToString(m_cmdCircleData->get().m_data[cnt].m_extCircleMeaning.m_meaning), m_cmdCircleData->get().m_data[cnt].m_value);
          return JobResult::ERR_INVALID_PARAMETER;
      }
    }
    // check for invalid center point parameter programmed
    std::uint8_t normCrdIdx = m_actPlane->get()->getPlaneCoordIdx(cmd::ActivePlaneCoordIdx::PERPENDICULAR_COORD);
    if ((normCrdIdx != UNSET_IDX) && m_progCP[normCrdIdx])
    {
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                              "Center point coordinate commanded perpendicular to the active plane: coordinate index %u is not part of the active plane (%u, %u).",
                              static_cast<unsigned>(normCrdIdx), static_cast<unsigned>(m_planeCrdIdx[0]), static_cast<unsigned>(m_planeCrdIdx[1]));
      return JobResult::ERR_INVALID_PARAMETER;
    }

    // calculate plane dependend data:
    // m_startPosPlane and m_endPosPlane were set by JobObjectGeoBase
    m_centerPointPlane = m_actPlane->get()->getPlaneCoordFromPos3(centerPointPCS);
  }
  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::checkCircleData(bool& correctCP)
{
  correctCP = false;
  if (m_circleType == CircleType::RADIUS)
  {
    return checkRadius();
  }
  if (m_circleType == CircleType::CENTER_POINT)
  {
    return checkCenterPoint(correctCP);
  }

  // circle data was commanded, but neither a radius nor a center point is part of it (e.g. only REV)
  m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                          "Missing circle parameters: neither a radius (%s) nor a center point (two of %s/%s/%s) was commanded.",
                          circleMeaningToString(cmd::CircleMeaning::RADIUS), circleMeaningToString(cmd::CircleMeaning::CP_X), circleMeaningToString(cmd::CircleMeaning::CP_Y), circleMeaningToString(cmd::CircleMeaning::CP_Z));
  return JobResult::ERR_NOK;
}

JobResult JobObjGeo2dCircularPos::checkRadius()
{
  cmd::Position2DT startPos = m_startPosPlane.head(2);
  cmd::Position2DT endPos = m_endPosPlane.head(2);
  cmd::Position2DT diffVec = endPos - startPos;
  double dist = diffVec.norm();
  if (dist <= math::DBL_EQL_EPS)
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_RADIUS_NOT_ALLOWED, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "Radius programming is not allowed for a full circle: start and end position are equal (start = (%g, %g), end = (%g, %g), distance = %g <= eps = %g). Command the center point instead.",
                            startPos.x(), startPos.y(), endPos.x(), endPos.y(), dist, math::DBL_EQL_EPS);
    return JobResult::ERR_INVALID_PARAMETER;
  }
  if (dist - ALLOWED_CIRCLE_GAP > 2 * fabs(m_radius))
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_RADIUS, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "Commanded radius is too small: radius = %g, but the distance between start and end position is %g, which requires at least %g.",
                            m_radius, dist, 0.5 * (dist - ALLOWED_CIRCLE_GAP));
    return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::checkCenterPoint(bool& correctCP)
{
  correctCP = false;
  cmd::Position2DT radiusVectorStart = m_startPosPlane.head(2) - m_centerPointPlane.head(2);
  double radiusStart = radiusVectorStart.norm();
  cmd::Position2DT radiusVectorEnd   = m_endPosPlane.head(2) - m_centerPointPlane.head(2);
  double radiusEnd = radiusVectorEnd.norm();
  double radiusDiff = fabs(radiusEnd - radiusStart);
  if (radiusDiff > MAX_RADIUS_DEVIATION)
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_CENTER_POINT, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "Inconsistent center point: radius at start position = %g, radius at end position = %g, deviation = %g exceeds the allowed deviation of %g (center point = (%g, %g)).",
                            radiusStart, radiusEnd, radiusDiff, MAX_RADIUS_DEVIATION, m_centerPointPlane.x(), m_centerPointPlane.y());
    return JobResult::ERR_INVALID_PARAMETER;
  }
  if (radiusDiff > ALLOWED_CIRCLE_GAP)
  {
    // center point has to be modified
    correctCP = true;
  }
  
  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::modifyCenterPoint()
{
  // center point correction: https://inside-docupedia.bosch.com/confluence/display/EDCA/Circle+definition+and+calculation
  cmd::Position2DT secantVector = 0.5 * (m_endPosPlane.head(2) - m_startPosPlane.head(2));
  cmd::Position2DT normalVector {};
  if (m_rotDir == cmd::RotationDirection::CW)
  {
    normalVector.x() = secantVector.y();
    normalVector.y() = -secantVector.x();
  }
  else
  {
    normalVector.x() = -secantVector.y();
    normalVector.y() = secantVector.x();
  }
  normalVector.normalize();
  cmd::Position2DT cpVector = m_centerPointPlane.head(2) - m_startPosPlane.head(2) - secantVector;
  double cpVectorNorm = cpVector.norm();
  double cosAlpha = cpVector.dot(normalVector) / secantVector.norm();

  // calculate the new adapted center point
  cmd::Position2DT newCenterPoint = m_startPosPlane.head(2) + secantVector + cpVectorNorm * cosAlpha * normalVector;

  // check the distance to the original center point
  cmd::Position2DT shift = newCenterPoint - m_centerPointPlane.head(2);
  auto dist = shift.norm();
  if (dist > 2 * MAX_RADIUS_DEVIATION)
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_CENTER_POINT, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "invalid value: %f", dist);
    return JobResult::ERR_INVALID_PARAMETER;
  }

  m_centerPointPlane.head(2) = newCenterPoint;

  return JobResult::STS_OK;
}

JobResult JobObjGeo2dCircularPos::completeCircleData()
{
  // determine the rotation axis
  m_rotAxis.setOnes();
  auto firstCrdIdx = m_actPlane->get()->getPlaneCoordIdx(cmd::ActivePlaneCoordIdx::PRIMARY_COORD);
  m_rotAxis[firstCrdIdx] = 0.0;
  auto secondCrdIdx = m_actPlane->get()->getPlaneCoordIdx(cmd::ActivePlaneCoordIdx::SECONDARY_COORD);
  m_rotAxis[secondCrdIdx] = 0.0;

  // in case of center point programming calculate the radius
  if (m_circleType == CircleType::CENTER_POINT)
  {
    cmd::Position2DT radiusVector = m_centerPointPlane.head(2) - m_startPosPlane.head(2);
    m_radius = radiusVector.norm();

    // check for full circle
    auto diff = m_endPosPlane.head(2) - m_startPosPlane.head(2);
    if (diff.norm() < math::DBL_EQL_EPS)
    {
      m_fullCircle = true;
    }

    return JobResult::STS_OK;
  }

  // in case of radius programming calculate the corresponding center point;
  if (m_circleType == CircleType::RADIUS)
  {
    calculateCircleCenterPoint();
    return JobResult::STS_OK;
  }

  // unknown circle type, e.g. missing circle Parameters
  if (m_circleType == CircleType::UNDEF)
  {
    cmd::Position2DT diffVec = m_endPosPlane.head(2) - m_startPosPlane.head(2);
    double dist = diffVec.norm();
    if (dist >= math::DBL_EQL_EPS)
    {
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "missing circle parameters");
      return JobResult::ERR_INVALID_PARAMETER;
    }
  }

  return JobResult::STS_OK;
}

void JobObjGeo2dCircularPos::calculateCircleCenterPoint()
{
  bool longArc {false};

  // check for >180 degrees
  if (m_radius < 0.0)
  {
    longArc = true;
    m_radius *= -1.0;
  }

  // 1. check for invalid radius
  // m_radius < minRadius - 0.5 * MAX_RADIUS_DEVIATION (allready checked in checkRadius
 
  cmd::Position2DT secantVector = 0.5 * (m_endPosPlane.head(2) - m_startPosPlane.head(2));
  double minRadius = secantVector.norm();

  // 2. check for half circle
  if (m_radius < minRadius + 0.5 * MAX_RADIUS_DEVIATION)
  {
    m_centerPointPlane.head(2) = m_startPosPlane.head(2) + secantVector;
    return;
  }

  // 3. general solution
  // circle with given radius: https://inside-docupedia.bosch.com/confluence/display/EDCA/Circle+definition+and+calculation
  
  // calculate the distance from the secant line

  double distFromSecant = sqrt( m_radius * m_radius - minRadius * minRadius);

  
  // get vector perpendicular to secant
  cmd::Position2DT secantNormal {};
  secantNormal.x() = -secantVector.y();
  secantNormal.y() = secantVector.x();
  secantNormal.normalize();

  // the center point may be left or right from the secant line depending on longArc and rotation direction
  if (((m_rotDir == cmd::RotationDirection::CW) && longArc) ||
      ((m_rotDir == cmd::RotationDirection::CCW) && !longArc))
  {
    m_centerPointPlane.head(2) = m_startPosPlane.head(2) + secantVector + distFromSecant * secantNormal;
  }
  else
  {
    m_centerPointPlane.head(2) = m_startPosPlane.head(2) + secantVector - distFromSecant * secantNormal;
  }
}

void JobObjGeo2dCircularPos::checkValidGeoData()
{
  if (m_dirtyFlag)
  {
    calcGeoData();
    m_dirtyFlag = false;
  }
}

void JobObjGeo2dCircularPos::calcGeoData()
{
  // calculate startAngle, endAngle and pathLength
  cmd::Position2DT startVector = m_startPosPlane.head(2) - m_centerPointPlane.head(2);
  cmd::Position2DT endVector = m_endPosPlane.head(2) - m_centerPointPlane.head(2);
  m_startAngle = atan2(startVector.y(), startVector.x());
  m_endAngle = atan2(endVector.y(), endVector.x());

  if (m_circleType != CircleType::UNDEF)
  {
    if (m_rev == 0.0)
    {
      if ((fabs(m_startAngle - m_endAngle) > math::DBL_EQL_EPS) || m_fullCircle)
      {
        if ((m_rotDir == cmd::RotationDirection::CCW) && (m_endAngle <= m_startAngle))
        {
          m_endAngle += 2 * math::PI;
        }
        if ((m_rotDir == cmd::RotationDirection::CW) && (m_startAngle <= m_endAngle))
        {
          m_startAngle += 2 * math::PI;
        }
      }
    }
    else
    {
      // handle commanded revolutions
      if (m_rotDir == cmd::RotationDirection::CCW)
      {
        if (m_endAngle < m_startAngle)
        {
          m_endAngle += 2 * math::PI;
        }
        m_endAngle += 2 * m_rev * math::PI;
      }
      if (m_rotDir == cmd::RotationDirection::CW)
      {
        if (m_startAngle < m_endAngle)
        {
          m_startAngle += 2 * math::PI;
        }
        m_startAngle += 2 * m_rev * math::PI;
      }
    }
  }
  m_pathCir = m_radius * fabs(m_endAngle - m_startAngle);
  m_helical ? m_pathLin = m_endPosPlane.z() - m_startPosPlane.z() : m_pathLin = 0.0;
  m_pathLength = sqrt(m_pathCir * m_pathCir + m_pathLin * m_pathLin);

  m_cirPart = 0.0;
  m_linPart = 0.0;
  if (m_pathLength > ipo::STD_IPO_EPS_WAY)
  {
    m_cirPart = m_pathCir / m_pathLength;
    m_linPart = m_pathLin / m_pathLength;
  }

  // determine if there is some position movement
  m_flagPosMove = m_pathLength >= geo::STD_GEO_EPS_WAY;
}


void JobObjGeo2dCircularPos::interpolateHelicalPos(double pathWay, cmd::PositionT &posPCS)
{
  auto posPlane = m_startPosPlane;

  // calculate the circle part
  if (m_cirPart)
  {
    double cirPar = m_cirPart * pathWay;
    double angleIpo = cirPar / m_radius;
    double angleAbs {};
    if (m_rotDir == cmd::RotationDirection::CW)
    {
      angleAbs = m_startAngle - angleIpo;
    }
    if (m_rotDir == cmd::RotationDirection::CCW)
    {
      angleAbs = m_startAngle + angleIpo;
    }
    posPlane.x() = m_centerPointPlane.x() + (m_radius * cos(angleAbs));
    posPlane.y() = m_centerPointPlane.y() + (m_radius * sin(angleAbs));
  }

  //calculate the linear part
  if (m_linPart)
  {
    posPlane.z() = m_startPosPlane.z() + m_linPart * pathWay;
  }

  // convert from plane to PCS
  m_actPlane->get()->setPosFromPlaneCoord3(posPlane, posPCS);
}

void JobObjGeo2dCircularPos::getGeoDeriv(double pathWay, cmd::PositionT& deriv, motion::core::math::DerivOrder derivOrder)
{
  checkValidGeoData();

  cmd::PositionT derivPlane {0, 0, 0};
  double innerDeriv {};
  double angleAbs {};

  // in case of m_radius == 0.0 -> m_circPart == 0.0!
  // => derivPlane = {0, 0, m_linPart}
  if (m_cirPart)
  {
    double cirPar = m_cirPart * pathWay;
    double angleIpo = cirPar / m_radius;
    
    if (m_rotDir == cmd::RotationDirection::CW)
    {
      angleAbs = m_startAngle - angleIpo;
      innerDeriv = -m_cirPart / m_radius;
    }
    if (m_rotDir == cmd::RotationDirection::CCW)
    {
      angleAbs = m_startAngle + angleIpo;
      innerDeriv = m_cirPart / m_radius;
    }
  }

  switch (derivOrder)
  {
    case math::DerivOrder::DER_1:
      // calculate the circle part
      if (m_cirPart)
      {
        derivPlane.x() = m_radius * innerDeriv * -sin(angleAbs);
        derivPlane.y() = m_radius * innerDeriv * cos(angleAbs);
      }
  
      // calculate the linear part
      derivPlane.z() = m_linPart;
      break;
  
    case math::DerivOrder::DER_2:
      // calculate the circle part
      if (m_cirPart)
      {
        derivPlane.x() = m_radius * POW2(innerDeriv) * -cos(angleAbs);
        derivPlane.y() = m_radius * POW2(innerDeriv) * -sin(angleAbs);
      }
  
      // linear part is always 0!
      break;

    case math::DerivOrder::DER_3:
      // calculate the circle part
      if (m_cirPart)
      {
        derivPlane.x() = m_radius * POW3(innerDeriv) * sin(angleAbs);
        derivPlane.y() = m_radius * POW3(innerDeriv) * -cos(angleAbs);
      }

      // linear part is always 0!
      break;
    default:
      break;
  }

  // convert from plane to PCS
  m_actPlane->get()->setPosFromPlaneCoord3(derivPlane, deriv);
}

