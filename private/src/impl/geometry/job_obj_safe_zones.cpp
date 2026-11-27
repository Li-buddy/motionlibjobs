// ---------------------------------------------------------------------------
//
//! @file       job_obj_safe_zones.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the job object for
//! safe zones check.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <algorithm>
#include <cmath>
#include "motion/base/interface/unit_helper.h"
#include "motion/common/interface/i_dia.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_data.h"

#include "job_obj_safe_zones.h"

#include "motion/common/debug_trace.h"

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

JobResult JobObjSafeZones::setJobData(const motion::core::IContainer *optValues)
{
  auto param = motion::core::cmd::OptSafeZones::safeCast(optValues);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // get a copy of the job object data from container
  m_safeZones = param->get();
  m_safeZonesJobData.set(m_safeZones);


  // find basic work area (when there is one)
  auto checkFct = [] (const cmd::OptionSingleSafeZoneT& cmp) { return cmp.m_type == cmd::OptionSafeZoneType::BASIC_WORK_AREA; };
  // basic work area must be either MCS or WCS
  m_basicWorkAreaCOS = cmd::CoordSys::WCS;
  auto it = std::find_if(m_safeZones.m_safeZonesMCS.begin(), m_safeZones.m_safeZonesMCS.end(), checkFct);
  if (it != m_safeZones.m_safeZonesMCS.end())
  {
    m_basicWorkArea = &(*it);
    m_basicWorkAreaCOS = cmd::CoordSys::MCS;
  }
  else
  {
    it = std::find_if(m_safeZones.m_safeZonesWCS.begin(), m_safeZones.m_safeZonesWCS.end(), checkFct);
    m_basicWorkArea = (it != m_safeZones.m_safeZonesWCS.end()) ? &(*it) : nullptr;
  }

  if (m_basicWorkArea)
  {
    convertToAABox(m_basicWorkAreaBBox, *m_basicWorkArea);
  }

  return JobResult::STS_OK;
}

const motion::core::IContainer* JobObjSafeZones::getJobData() const
{
  return &m_safeZonesJobData;
}

JobResult JobObjSafeZones::checkLinePCS(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd, std::uint32_t& detailCode, std::string& safeZoneName, safe_zones::Uncovered& uncovered)
{
  m_detailCode = 0;
  m_safeZoneName = "";
  m_uncovered = {0, 0};
  m_precision = ipo::STD_IPO_IN_POS;    // do this check with a much higher precision, because we are interested in the real border of the safe zones

  cmd::KinPose poseStart {lineStart};
  cmd::KinPose poseEnd {lineEnd};
  std::vector<cmd::SafeZoneLineT> lines {{{poseStart}, {poseEnd}}};
  JobResult res;
  JobResult resPCS;
  JobResult resWCS;
  JobResult resMCS;
  JobResult resACS;
  if (jobStatusFailed(resPCS = res = checkSafeZones(lines, m_safeZones.m_safeZonesPCS, cmd::CoordSys::PCS, false)) ||
      jobStatusFailed(resWCS = res = checkSafeZones(lines, m_safeZones.m_safeZonesWCS, cmd::CoordSys::WCS, false)) ||
      jobStatusFailed(resMCS = res = checkSafeZones(lines, m_safeZones.m_safeZonesMCS, cmd::CoordSys::MCS, false)) ||
      jobStatusFailed(resACS = res = checkSafeZones(lines, m_safeZones.m_safeZonesACS, cmd::CoordSys::ACS, false)))
  {
    return res;   // return the first error, that occurred
  }
  detailCode = m_detailCode;
  safeZoneName = m_safeZoneName;
  uncovered = m_uncovered;
  return (resPCS == JobResult::STS_CHECK_FAILED) || (resWCS == JobResult::STS_CHECK_FAILED) || (resMCS == JobResult::STS_CHECK_FAILED) || (resACS == JobResult::STS_CHECK_FAILED) ? JobResult::STS_CHECK_FAILED : JobResult::STS_OK;
}

JobResult JobObjSafeZones::initPathLinesJob()
{
  // create an initial safe zone check for the line from the command start position (in PCS) to the command end position (in PCS)
  auto geo = m_geoIF->get();
  cmd::KinPose startPose;
  cmd::KinPose endPose;
  geo->getGeoKinPoseStart(startPose);
  geo->getGeoKinPoseEnd(endPose);
  if (geo->getKinPoseInfo().m_COS == cmd::CoordSys::ACS)
  {
    // interpolation coordinate system is ACS --> we have to transform the start and end position to PCS
    JobResult res;
    if (jobStatusFailed(res = transformPosFwd(startPose)) ||
        jobStatusFailed(res = transformPosFwd(endPose)))
    {
      return res;
    }
  }
  m_safeZoneLines.getRef().m_lines.push_back({startPose, endPose});

  return JobResult::STS_OK;
}

JobResult JobObjSafeZones::doSafeZoneCheckJob()
{
  m_precision = STD_EPS;    // do this check with the dafault precision

  if (m_safeZoneData)
  {
    m_safeZoneData->clearLastSafeZoneViolationName();
  }


  // initially, the lines are given in PCS
  const auto& lines = m_safeZoneLines.get().m_lines;

  // special logic: when there is only a single line and it's length is start and end point is equal, then we always return okay
  if (lines.size() == 1)
  {
    const auto& start = lines[0].m_start.m_axes;
    const auto& end = lines[0].m_end.m_axes;
    bool equal = true;
    for (std::size_t i = 0; (i < MAX_AXES_PER_KIN) && equal; ++i)
    {
      equal = fabs(start[i] - end[i]) < STD_EPS;
    }
    for (std::size_t i = 0; (i < MAX_POS_CRDS) && equal; ++i)
    {
      equal = fabs(lines[0].m_start.m_pose.m_pos[i] - lines[0].m_end.m_pose.m_pos[i]) < STD_EPS;
    }
    if (equal)
    {
      return JobResult::STS_OK;
    }
  }

  JobResult res;
  if (jobStatusFailed(res = checkSafeZones(lines, m_safeZones.m_safeZonesPCS, cmd::CoordSys::PCS)) ||
      jobStatusFailed(res = checkSafeZones(lines, m_safeZones.m_safeZonesWCS, cmd::CoordSys::WCS)) ||
      jobStatusFailed(res = checkSafeZones(lines, m_safeZones.m_safeZonesMCS, cmd::CoordSys::MCS)) ||
      jobStatusFailed(res = checkSafeZones(lines, m_safeZones.m_safeZonesACS, cmd::CoordSys::ACS)))
  {
    return res;
  }
  return JobResult::STS_OK;
}

JobResult JobObjSafeZones::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->initPathLinesJob(); }, "JobObjSafeZones::initPathLinesJob()", SectionNameList::g_safeZoneInit.getID() );
    jobList->addJob([self = this]() { return self->doSafeZoneCheckJob(); }, "JobObjSafeZones::doSafeZoneCheckJob()", SectionNameList::g_safeZoneCheck.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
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

JobResult JobObjSafeZones::registerOutputs( IJobDataHandler *handler )
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  m_safeZonePtr.set(this);

  std::vector<JobResult> result;
  result.push_back(ISafeZonesPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjSafeZones::registerOutputs()", &m_safeZonePtr));
  result.push_back(SafeZoneLines::registerPublishMutable(handler, &SectionNameList::g_safeZoneInit, "JobObjSafeZones::initPathLinesJob()", m_safeZoneLines));
  result.push_back(IgnoreBasicWorkAreaInCheck::registerPublishMutable(handler, &SectionNameList::g_cmdData, "JobObjSafeZones::registerOutputs()", m_ignoreBasicWorkAreaInCheck));
  m_ignoreBasicWorkAreaInCheck.set(false); // default is to check the basic work area
  return checkResultsVector(result);
}

JobResult JobObjSafeZones::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  const ICmdPtr* iCmd {};
  const IObjPtr* iObj {};
  std::vector<JobResult> result;
  result.push_back(ICmdPtr::readWhenAvailable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, iCmd));
  result.push_back(IObjPtr::readWhenAvailable(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, iObj));
  result.push_back(IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjSafeZones::initPathLinesJob()", m_geoIF));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_safeZoneCheck, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjSafeZones::doSafeZoneCheckJob()", m_kinAxsCfg));
  auto res = checkResultsVector(result);
  if (jobStatusFailed(res))
  {
    return res;
  }

  m_cmd = iCmd->get()->toIKinCmd();
  m_dia = iObj->get()->getDiagnosis();
  m_kinUnits = iObj->get()->toIObjKin()->getKinCfg()->getKinUnitCfg();
  m_safeZoneData = &iObj->get()->toIObjKin()->getData()->getKinSafeAreaData();

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjSafeZones::createNew() const
{
  return new JobObjSafeZones();
}

motion::core::IAmCreatable::IDType JobObjSafeZones::getID() const
{
  return "motion::core::job::JobObjSafeZones";
}

void JobObjSafeZones::getSafeZoneNames(std::string& names, const std::vector<cmd::OptionSingleSafeZoneT>& cmdData)
{
  for (const auto& entry : cmdData)
  {
    if (!names.empty())
    {
      names += ",";
    }
    names += entry.m_name;
  }
}

std::string JobObjSafeZones::getJobString( ) const
{
  std::string names;
  getSafeZoneNames(names, m_safeZones.m_safeZonesPCS);
  getSafeZoneNames(names, m_safeZones.m_safeZonesWCS);
  getSafeZoneNames(names, m_safeZones.m_safeZonesMCS);
  getSafeZoneNames(names, m_safeZones.m_safeZonesACS);

  return std::string( "safeZones(" ) + names + ")";
}

JobResult JobObjSafeZones::checkSafeZones(const std::vector<cmd::SafeZoneLineT>& linesPCS, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones, cmd::CoordSys cos, bool doDiag)
{
  if (safeZones.empty() || linesPCS.empty())
  {
    // nothing to check here
    return JobResult::STS_OK;
  }

  // work on a copy (because the lines may be transformed into an other coordinate system)
  auto pathLines = linesPCS;
  if (cos != cmd::CoordSys::PCS)
  {
    // we have to transform the lines from PCS into to coordinate system of the zones
    auto res = transformLines(pathLines, cos);
    if (jobStatusFailed(res))
    {
      return res;
    }
  }

  // convert all lines to the format the math lib requires
  std::vector<safe_zones::Line> lines;
  convertAllLines(lines, pathLines, cos == cmd::CoordSys::ACS);

  return checkSafeZones(lines, safeZones, cos == cmd::CoordSys::ACS, doDiag);
}

JobResult JobObjSafeZones::checkSafeZones(const std::vector<safe_zones::Line>& lines, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones, bool isACS, bool doDiag)
{
  std::vector<safe_zones::AABox> inclWorkAreas;
  const cmd::OptionSingleSafeZoneT* firstIncWorkArea {};

  for (const auto& zone : safeZones)
  {
    JobResult res = JobResult::STS_OK;
    switch (zone.m_type)
    {
      case cmd::OptionSafeZoneType::SAFE_ZONE:
        res = checkSafeZone(lines, zone, doDiag);
        break;
      case cmd::OptionSafeZoneType::WORK_AREA_EXCL:
        res = checkExclWorkArea(lines, zone, doDiag, false);
        break;
      case cmd::OptionSafeZoneType::BASIC_WORK_AREA:
        if (!m_ignoreBasicWorkAreaInCheck.get())
        {
          res = checkExclWorkArea(lines, zone, doDiag, true);
        }
        break;
      case cmd::OptionSafeZoneType::WORK_AREA_INCL:
      {
        // collect all inclusive working areas here
        safe_zones::AABox box;
        convertToAABox(box, zone);
        inclWorkAreas.push_back(box);
        if (!firstIncWorkArea)
        {
          firstIncWorkArea = &zone;
        }
        break;
      }
      default:
        m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, DETAILED_DIAG_SAFEZONE_INVALID_ZONE_TYPE, m_cmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Safe zone: %s, configured type: %u", zone.m_name.c_str(), static_cast<std::uint32_t>(zone.m_type));
        res = JobResult::ERR_INVALID_PARAMETER;
    }
    if (res != JobResult::STS_OK)
    {
      return res;
    }
  }

  return checkInclWorkAreas(lines, inclWorkAreas, isACS, doDiag, firstIncWorkArea);
}

JobResult JobObjSafeZones::checkInclWorkAreas(const std::vector<safe_zones::Line>& lines, const std::vector<safe_zones::AABox>& inclWorkAreas, bool isACS, bool doDiag, const cmd::OptionSingleSafeZoneT* first)
{
  if (inclWorkAreas.empty())
  {
    return JobResult::STS_OK;
  }

  for (const auto& line : lines)
  {
    std::vector<safe_zones::Uncovered> uncovered {{0.0, 1.0}};
    if (!safe_zones::IntersectionAABox::checkInclusiveWorkAreas(inclWorkAreas, line, uncovered, m_precision))
    {
      // problem found!
      const auto& uncov = uncovered.front();
      m_uncovered = uncov;
      m_detailCode = DETAILED_DIAG_SAFEZONE_UNCOVERED_BY_INCL_WORKAREA;
      if (!doDiag)
      {
        return JobResult::STS_CHECK_FAILED;
      }

      const double startPosSI[DIAG_POS_SIZE] {
        (line.m_end[0] - line.m_start[0])* uncov.m_min + line.m_start[0],
        (line.m_end[1] - line.m_start[1])* uncov.m_min + line.m_start[1],
        (line.m_end[2] - line.m_start[2])* uncov.m_min + line.m_start[2],
      };
      const double endPosSI[DIAG_POS_SIZE] {
        (line.m_end[0] - line.m_start[0]) * uncov.m_max + line.m_start[0],
        (line.m_end[1] - line.m_start[1]) * uncov.m_max + line.m_start[1],
        (line.m_end[2] - line.m_start[2]) * uncov.m_max + line.m_start[2],
      };

      double startPosScaled[DIAG_POS_SIZE];
      const char* startUnits[DIAG_POS_SIZE];
      getScaledPosWithUnits(startPosSI, startPosScaled, startUnits, isACS);
      double endPosScaled[DIAG_POS_SIZE];
      const char* endUnits[DIAG_POS_SIZE];
      getScaledPosWithUnits(endPosSI, endPosScaled, endUnits, isACS);

      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, DETAILED_DIAG_SAFEZONE_UNCOVERED_BY_INCL_WORKAREA, m_cmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "uncovered path part (%f-%f): (%f%s;%f%s;%f%s) - (%f%s;%f%s;%f%s)", uncov.m_min, uncov.m_max,
                        startPosScaled[0], startUnits[0], startPosScaled[1], startUnits[1], startPosScaled[2], startUnits[2],
                        endPosScaled[0], endUnits[0], endPosScaled[1], endUnits[1], endPosScaled[2], endUnits[2]);
      if (m_safeZoneData)
      {
        m_safeZoneData->setLastSafeZoneViolationName(first ? first->m_name.c_str() : "Inclusive work areas");
      }
      return JobResult::ERR_NOK;
    }
  }
  return JobResult::STS_OK;
}

JobResult JobObjSafeZones::checkSafeZone(const std::vector<safe_zones::Line>& lines, const cmd::OptionSingleSafeZoneT& safeZone, bool doDiag)
{
  safe_zones::AABox box;
  convertToAABox(box, safeZone);

  for (const auto& line : lines)
  {
    if (!safe_zones::IntersectionAABox::checkSafeZone(box, line, m_precision))
    {
      // problem found!
      m_detailCode = DETAILED_DIAG_SAFEZONE_SAFE_ZONE_VIOLATED;
      m_safeZoneName = safeZone.m_name;
      if (!doDiag)
      {
        return JobResult::STS_CHECK_FAILED;
      }
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, DETAILED_DIAG_SAFEZONE_SAFE_ZONE_VIOLATED, m_cmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Safe zone: %s", safeZone.m_name.c_str());
      if (m_safeZoneData)
      {
        m_safeZoneData->setLastSafeZoneViolationName(safeZone.m_name.c_str());
      }

      return JobResult::ERR_NOK;
    }
  }
  return JobResult::STS_OK;
}

JobResult JobObjSafeZones::checkExclWorkArea(const std::vector<safe_zones::Line>& lines, const cmd::OptionSingleSafeZoneT& workAreaExcl, bool doDiag, bool isBasicWorkArea)
{
  safe_zones::AABox box;
  convertToAABox(box, workAreaExcl);

  for (const auto& line : lines)
  {
    if (!safe_zones::IntersectionAABox::checkExclusiveWorkArea(box, line, m_precision))
    {
      // problem found!
      m_detailCode = isBasicWorkArea ? DETAILED_DIAG_SAFEZONE_BASIC_WORKAREA_LEFT : DETAILED_DIAG_SAFEZONE_EXCL_WORKAREA_LEFT;
      m_safeZoneName = workAreaExcl.m_name;
      if (!doDiag)
      {
        return JobResult::STS_CHECK_FAILED;
      }

      const char* text = isBasicWorkArea ? "basic working area: %s" : "excl. working area: %s";
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, m_detailCode, m_cmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, text, workAreaExcl.m_name.c_str());

      if (m_safeZoneData)
      {
        m_safeZoneData->setLastSafeZoneViolationName(workAreaExcl.m_name.c_str());
      }
      return JobResult::ERR_NOK;
    }
  }
  return JobResult::STS_OK;
}

void JobObjSafeZones::convertToAABox(safe_zones::AABox& box, const cmd::OptionSingleSafeZoneT& safeZone)
{
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    box.m_minPos[i] = safeZone.m_box[i].m_min;
    box.m_maxPos[i] = safeZone.m_box[i].m_max;
    box.m_used[i] = safeZone.m_box[i].m_active;
  }
}

void JobObjSafeZones::convertSingleLine(safe_zones::Line& line, const cmd::SafeZoneLineT& pathLines, bool isACS)
{
  if (isACS)
  {
    memcpy(line.m_start, pathLines.m_start.m_axes, sizeof(double) * MAX_AXES_PER_KIN);
    memcpy(line.m_end, pathLines.m_end.m_axes, sizeof(double) * MAX_AXES_PER_KIN);
  }
  else
  {
    for (std::uint32_t i = 0; i < MAX_POS_CRDS; ++i)
    {
      line.m_start[i] = pathLines.m_start.m_pose.m_pos[i];
      line.m_end[i] = pathLines.m_end.m_pose.m_pos[i];
    }
    for (std::uint32_t i = MAX_POS_CRDS; i < MAX_AXES_PER_KIN; ++i)
    {
      line.m_start[i] = 0.0;
      line.m_end[i] = 0.0;
    }
  }
}

void JobObjSafeZones::convertAllLines(std::vector<safe_zones::Line>& lines, const std::vector<cmd::SafeZoneLineT>& pathLines, bool isACS)
{
  lines.resize(pathLines.size());
  auto src = pathLines.begin();
  for (auto& line : lines)
  {
    convertSingleLine(line, *src, isACS);
    ++src;
  }
}

JobResult JobObjSafeZones::transformLine(cmd::SafeZoneLineT& line, cmd::CoordSys cos)
{
  JobResult res;
  if (jobStatusFailed(res = transformPosBwd(line.m_start, cos)) ||
      jobStatusFailed(res = transformPosBwd(line.m_end, cos)))
  {
    return res;
  }
  return JobResult::STS_OK;
}


JobResult JobObjSafeZones::transformLines(std::vector<cmd::SafeZoneLineT>& lines, cmd::CoordSys cos)
{
  for (auto& line : lines)
  {
    JobResult res = transformLine(line, cos);
    if (jobStatusFailed(res))
    {
      return res;
    }
  }
  return JobResult::STS_OK;
}

JobResult JobObjSafeZones::transformPosBwd(cmd::KinPose& pos, cmd::CoordSys cos)
{
  cmd::KinPose tmp;
  auto res = m_cmd->runBwdTrafoJobList(pos, tmp, cmd::CoordSys::PCS, cos);
  if (jobStatusFailed(res))
  {
    if (res == JobResult::ERR_TRAFO_UNREACHABLE)
    {
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED, m_cmd->toICmd()->getFrame()->getSourceInfo(),__FILE__, __FUNCTION__, __LINE__);
      return res;
    }

    double posScaled[DIAG_POS_SIZE];
    const char* units[DIAG_POS_SIZE];
    getScaledPosWithUnits(pos.m_axes, posScaled, units, cos == cmd::CoordSys::ACS);
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, DETAILED_DIAG_SAFEZONE_TRANSFORM_FAILED, m_cmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "pos: (%f%s;%f%s;%f%s), target coordinate system: %s",
                      posScaled[0], units[0], posScaled[1], units[1], posScaled[2], units[2], cmd::coordSysToString(cos));
    return res;
  }
  pos = tmp;
  return JobResult::STS_OK;
}

JobResult JobObjSafeZones::transformPosFwd(cmd::KinPose& pos)
{
  cmd::KinPose tmp;
  auto res = m_cmd->runFwdTrafoJobList(pos, tmp, cmd::CoordSys::ACS, cmd::CoordSys::PCS);
  if (jobStatusFailed(res))
  {
    if (res == JobResult::ERR_TRAFO_UNREACHABLE)
    {
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED, m_cmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
      return res;
    }

    double posScaled[DIAG_POS_SIZE];
    const char* units[DIAG_POS_SIZE];
    getScaledPosWithUnits(pos.m_axes, posScaled, units, true);
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_SAFEZONE, DETAILED_DIAG_SAFEZONE_TRANSFORM_FAILED, m_cmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "pos: (%f%s;%f%s;%f%s), target coordinate system: PCS",
                      posScaled[0], units[0], posScaled[1], units[1], posScaled[2], units[2]);
    return res;
  }
  pos = tmp;
  return JobResult::STS_OK;
}

void JobObjSafeZones::getScaledPosWithUnits(const double* posSI, double* posScaled, const char** units, bool isACS)
{
  for (std::uint32_t i = 0; i < DIAG_POS_SIZE; ++i)
  {
    auto unit = m_kinUnits->getPosUnit(i);   // unit of the kinematics
    UnitObjType objType = UnitObjType::LINEAR;
    if (isACS)
    {
      // for ACS positions, we try to use the unit of the axis
      if (m_kinAxsCfg->get().m_axsCfg[i])
      {
        unit = m_kinAxsCfg->get().m_axsCfg[i]->getUnitCfg()->getUnit(UnitValueType::POSITION);
        objType = UnitObjType::ANY;   // may be rotational axis too
      }
    }

    units[i] = UnitHelper::unitToString(unit);
    if (!units[i] || !UnitHelper::convertFromSI(objType, UnitValueType::POSITION, posSI[i], unit, posScaled[i]))
    {
      // use a simple copy on error (misconfiguration in kinCfg)
      posScaled[i] = posSI[i];
      units[i] = "";
    }
  }
}

JobResult JobObjSafeZones::checkLinePCSWithSafeZones(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                                     std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>>& remain)
{
  m_precision = ipo::STD_IPO_IN_POS;    // do this check with a much higher precision, because we are interested in the real border of the safe zones

  JobResult res;
  JobResult resPCS;
  JobResult resWCS;
  JobResult resMCS;
  std::vector<std::pair<double, double>> remainParts;
  remainParts.push_back({0.0, 1.0});  // initially, the whole line is outside of the safe zones
  if (jobStatusFailed(resPCS = res = checkSafeZone(lineStart, lineEnd, m_safeZones.m_safeZonesPCS, cmd::CoordSys::PCS, remainParts)) ||
      jobStatusFailed(resWCS = res = checkSafeZone(lineStart, lineEnd, m_safeZones.m_safeZonesWCS, cmd::CoordSys::WCS, remainParts)) ||
      jobStatusFailed(resMCS = res = checkSafeZone(lineStart, lineEnd, m_safeZones.m_safeZonesMCS, cmd::CoordSys::MCS, remainParts)))
  {
    return res;   // return the first error, that occurred
  }

  // now get line parts of the line based on the remaining parts
  std::vector<safe_zones::Line> lineParts;
  getLinePartsBasedOnRemaining(lineStart, lineEnd, remainParts, lineParts);

  // and convert the line parts to PositionT finally
  remain.clear();
  remain.reserve(lineParts.size());
  for (const auto& part : lineParts)
  {
    motion::core::cmd::PositionT start;
    motion::core::cmd::PositionT end;
    start[0] = part.m_start[0];
    start[1] = part.m_start[1];
    start[2] = part.m_start[2];
    end[0] = part.m_end[0];
    end[1] = part.m_end[1];
    end[2] = part.m_end[2];
    remain.emplace_back(start, end);
  }

  return (resPCS == JobResult::STS_CHECK_FAILED) || (resWCS == JobResult::STS_CHECK_FAILED) || (resMCS == JobResult::STS_CHECK_FAILED) ? JobResult::STS_CHECK_FAILED : JobResult::STS_OK;
}

JobResult JobObjSafeZones::checkSafeZone(const motion::core::cmd::PositionT& lineStartPCS, const motion::core::cmd::PositionT& lineEndPCS, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones,
                                         cmd::CoordSys cos, std::vector<std::pair<double, double>>& remain)
{
  if (safeZones.empty())
  {
    // nothing to check here
    return JobResult::STS_OK;
  }

  // transform the line start and end position into the coordinate system of the safe zones
  motion::core::cmd::PositionT lineStart;
  motion::core::cmd::PositionT lineEnd;
  auto res = lineToTargetCOS(lineStartPCS, lineEndPCS, cos, lineStart, lineEnd);
  if (jobStatusFailed(res))
  {
    return res;   // return the first error, that occurred
  }

  // now get line parts of the line based on the remaining parts
  std::vector<safe_zones::Line> lineParts;
  getLinePartsBasedOnRemaining(lineStart, lineEnd, remain, lineParts);

  // now check for all safe zones
  res = checkLinePartsAgainstSafeZones(lineParts, safeZones) ? JobResult::STS_CHECK_FAILED : JobResult::STS_OK;

  // now convert the line parts back to remain values (to be used in the next COS)
  linePartsToRemain(lineParts, lineStart, lineEnd, remain);

  return res;
}

JobResult JobObjSafeZones::lineToTargetCOS(const motion::core::cmd::PositionT& lineStartPCS, const motion::core::cmd::PositionT& lineEndPCS, cmd::CoordSys cos,
                          motion::core::cmd::PositionT& lineStart, motion::core::cmd::PositionT& lineEnd)
{
  if (cos == cmd::CoordSys::PCS)
  {
    lineStart = lineStartPCS;
    lineEnd = lineEndPCS;
    return job::JobResult::STS_OK; // nothing to do here
  }

  cmd::KinPose startPose {lineStartPCS};
  cmd::KinPose endPose {lineEndPCS};
  JobResult res;
  if (jobStatusFailed(res = transformPosBwd(startPose, cos)) ||
      jobStatusFailed(res = transformPosBwd(endPose, cos)))
  {
    return res;
  }
  lineStart = startPose.m_pose.m_pos;
  lineEnd = endPose.m_pose.m_pos;
  return job::JobResult::STS_OK;
}

void JobObjSafeZones::getLinePartsBasedOnRemaining(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                                   const std::vector<std::pair<double, double>>& remain, std::vector<safe_zones::Line>& lineParts)
{
  auto lineDirection = lineEnd - lineStart;
  for (const auto& part : remain)
  {
    auto partStart = lineStart + lineDirection * part.first;
    auto partEnd = lineStart + lineDirection * part.second;
    safe_zones::Line line;
    line.m_start[0] = partStart[0];
    line.m_start[1] = partStart[1];
    line.m_start[2] = partStart[2];
    line.m_end[0] = partEnd[0];
    line.m_end[1] = partEnd[1];
    line.m_end[2] = partEnd[2];

    lineParts.push_back(line);
  }
}

bool JobObjSafeZones::checkLinePartsAgainstSafeZones(std::vector<safe_zones::Line>& lineParts, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones)
{
  bool foundViolation = false;
  for (const auto& safeZone : safeZones)
  {
    safe_zones::AABox box;
    convertToAABox(box, safeZone);

    std::vector<safe_zones::Line> linePartsResult;
    for (const auto& line : lineParts)
    {
      std::vector<safe_zones::Line> outsideParts;
      if (!safe_zones::IntersectionAABox::checkSafeZone2(box, line, outsideParts))
      {
        // problem found!
        foundViolation = true;
      }
      linePartsResult.insert(linePartsResult.end(), outsideParts.begin(), outsideParts.end());
    }
    lineParts = linePartsResult;  // replace the line parts with the new ones
  }
  return foundViolation;
}

std::size_t JobObjSafeZones::getLargestDifIdx(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd)
{
  auto lineDirection = lineEnd - lineStart;
  if (fabs(lineDirection[0]) > fabs(lineDirection[1]) && fabs(lineDirection[0]) > fabs(lineDirection[2]))
  {
    return 0; // x is the largest difference
  }

  return (fabs(lineDirection[1]) > fabs(lineDirection[2])) ? 1 : 2; // y is the largest difference or z is the largest difference
}

void JobObjSafeZones::linePartsToRemain(const std::vector<safe_zones::Line>& lineParts, const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                        std::vector<std::pair<double, double>>& remain)
{
  remain.clear();
  std::size_t largestDifIdx = getLargestDifIdx(lineStart, lineEnd);
  for (const auto& linePart : lineParts)
  {
    // calculate the start and end position of the line part
    double startPos = linePart.m_start[largestDifIdx];
    double endPos = linePart.m_end[largestDifIdx];
    if (fabs(startPos - endPos) < ipo::STD_IPO_EPS)
    {
      // this is a point, not a line part
      continue;
    }
    // calculate the relative position of the start and end position
    double relStart = (startPos - lineStart[largestDifIdx]) / (lineEnd[largestDifIdx] - lineStart[largestDifIdx]);
    double relEnd = (endPos - lineStart[largestDifIdx]) / (lineEnd[largestDifIdx] - lineStart[largestDifIdx]);
    remain.push_back({relStart, relEnd});
  }
}


BasicWorkAreaCheck JobObjSafeZones::checkMoveForBasicWorkArea(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd)
{
  if (!m_basicWorkArea)
  {
    // there is no basic work area checked --> exist with OK
    return BasicWorkAreaCheck::OK_COMPLETELY_INSIDE;
  }

  // work on a copy (because the lines may be transformed into an other coordinate system)
  cmd::SafeZoneLineT line {{lineStart}, {lineEnd}};
  // we have to transform the lines from PCS into to coordinate system of the basic work area
  auto res = transformLine(line, m_basicWorkAreaCOS);
  if (jobStatusFailed(res))
  {
    return BasicWorkAreaCheck::ERR_ERROR;
  }

  safe_zones::Line workLine;
  convertSingleLine(workLine, line, false);

  double covFractMin;
  double covFractMax;

  auto checkRes = safe_zones::IntersectionAABox::checkLineAndBox(m_basicWorkAreaBBox, workLine, covFractMin, covFractMax, ipo::STD_IPO_IN_POS, false);

  switch (checkRes)
  {
    case safe_zones::IntersectionCheckResult::FULL_COVERAGE:
      return BasicWorkAreaCheck::OK_COMPLETELY_INSIDE;

    case safe_zones::IntersectionCheckResult::NO_COVERAGE_MOVE_TO_BOX: [[fallthrough]];
    case safe_zones::IntersectionCheckResult::PARTLY_COVERAGE_END:
      return BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO;

    default:
      return BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY;
  }
}

std::string JobObjSafeZones::getBasicWorkAreaName() const
{
  return m_basicWorkArea ? m_basicWorkArea->m_name : "";
}
