// ---------------------------------------------------------------------------
//
/// @file       job_obj_kin_jog.cpp
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2020
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements the job object for
/// kinematics' jog movement.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>
#include <format>
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/extension/i_axs_cfg.h"
#include "motion/core/extension/i_obj_unit_cfg.h"
#include "motion/jobs/interface/i_job_section_mgr.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_safe_zones.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/math/common/normalizeVector.h"
#include "motion/base/interface/unit_helper.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/base/defines/constants.h"
#include "motion/kinematics/interface/euler_angle.h"
#include "motion/kinematics/interface/axis_angle.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/kinematics/defines/eigen3_sdk_basic.h"
#include "motion/math/common/math_basic.h"

#include "job_obj_kin_jog.h"

#include "motion/common/debug_trace.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/common/interface/kin_cfg_flat_items.h"
#include "motion/jobs/interface/kin_basic_helper.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;
using namespace motion::core::orientation;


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


JobResult JobObjKinJog::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->calculateJogTargetPos(); }, "JobObjKinJog::calculateJogTargetPos()", SectionNameList::g_modifyEndPos.getID( ) );
    if (!m_jogACS)
    {
      jobList->addJob([self = this] () { return self->handleSingularity(); }, "JobObjKinJog::handleSingularity()", SectionNameList::g_singularityModify.getID());
    }
    break;
      case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    jobList->addJob([self = this]() { return self->checkInterpolationDone(); }, "JobObjKinJog::checkInterpolationDone()", SectionNameList::g_execGeometry.getID());
    break;

  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
  case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    result = JobResult::ERR_JOBLIST_IS_EMPTY;
    break;

  default:
    result = JobResult::ERR_JOB_NOT_FOUND;
    break;
  }

  return result;
}

JobResult JobObjKinJog::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;

  // for preparation
  result.push_back(IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinJog::calculateJogTargetPos()", m_iObjPtr));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_calcTargetPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::calculateJogTargetPos()", m_kinAxsCfg));
  result.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_calcTargetPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::calculateJogTargetPos()", m_cmd));
  result.push_back(cmd::kin::KinCmdJogData::registerRead(handler, &SectionNameList::g_calcTargetPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::calculateJogTargetPos()", m_cmdData));
  result.push_back(IGeometryReadWritePtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinJog::calculateJogTargetPos()", m_iGeoIf));
  result.push_back(KinematicsPos::registerRead(handler, &SectionNameList::g_geometryOutput, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::calculateJogTargetPos()", m_geoIpoPos));
  result.push_back(ObjKinCfg::readWhenAvailable(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, m_kinCfg));
  result.push_back(cmd::CmdKinPosition::registerReadMutable(handler, &SectionNameList::g_posPCSReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::handleSingularity()", m_cmdEndPosACS));
  if ((m_cmdData != nullptr) && (m_cmdData->get().m_cmdCOS == cmd::kin::CmdTargetCOS::ACS))
  {
    m_jogACS = true;
  }
  else
  {
    result.push_back(FirstKinSingularity::registerReadMutable(handler, &SectionNameList::g_singularityModify, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::handleSingularity()", m_firstKinSingularity));
  }
  result.push_back(InterpolatedLength::registerRead(handler, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinJog::checkInterpolationDone()", m_ipoLengthExec));

  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    return *badRes;
  }

  // optional job data (when not available, m_safeZonesIF is nullptr)
  (void)ISafeZonesPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinJog::calculateJogTargetPos()", m_safeZonesIF);
  (void)IgnoreBasicWorkAreaInCheck::registerReadMutable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinJog::calculateJogTargetPos()", m_ignoreBasicWorkArea);
  (void)IgnoreBasicWorkAreaInExecCheck::registerReadMutable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinJog::calculateJogTargetPos()", m_ignoreBasicWorkAreaExec);

  return JobResult::STS_OK;
}

std::string JobObjKinJog::getJobString() const
{
  // get calculated target position
  cmd::KinPose targetPose;
  m_iGeoIf->get()->getGeoKinPoseEnd(targetPose);

  std::string res("kinJog(");

  // position coordinates
  for (size_t i = 0; i < MAX_POS_CRDS; i++)
  {
    if (i > 0) { res += ","; }
    res += std::format("{:g}", targetPose.m_pose.m_pos[i]);
  }
  // orientation coordinates
  Orientation endOrientation;
  endOrientation.initFromQuaternion(targetPose.m_pose.m_ori);
  EulerAngles RPYAngles = EulerAngles::fromOrientation(EulerConvention::XYZ_extrinsic, endOrientation);
  res += std::format(",{:g},{:g},{:g}", RPYAngles.getR1(), RPYAngles.getR2(), RPYAngles.getR3());

  // additional axis
  for (size_t i = ADD_CRDS_OFFSET; i < MAX_AXES_PER_KIN; i++)
  {
    res += "," + std::format("{:g}", targetPose.m_axes[i]);
  }
  return res + ")";
}

motion::core::IAmCreatable * JobObjKinJog::createNew() const
{
  return new JobObjKinJog();
}

motion::core::IAmCreatable::IDType JobObjKinJog::getID() const
{
  return "motion::core::job::JobObjKinJog";
}

JobResult JobObjKinJog::calculateJogTargetPos( )
{
  if (!m_iGeoIf)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // init some relevant job data
  setRelevantPoseInfo();
  setRadiusFactor();

  // 1. get direction out of command data and normalize it
  JobResult res = getDirAndNormings();
  if (jobStatusFailed(res))
  {
    return res;
  }

  // 2. get the initial increment out of the command data
  double initialIncrement {};
  res = getInitialIncrement(initialIncrement);
  if (jobStatusFailed(res))
  {
    return res;
  }

  // 3. calculate initial target pose
  cmd::KinPose startPose {};
  m_iGeoIf->get()->getGeoKinPoseStart(startPose);
  cmd::KinPose targetPoseInitial {};
  setTargetPose(&startPose, targetPoseInitial, initialIncrement);

  bool isAxisJog = m_jogACS;
  KinJogLimitHelper kinJogLimitHelper(isAxisJog, m_iterPos, m_iterAxes, m_iterOri, initialIncrement, m_factorOriPartOfJogDir,
                                      m_rotToLinFactor, m_oriPartInDir, m_normedDir, m_iGeoIf->get(), m_cmd->get()->toIKinCmd(), m_iObjPtr->get(),
                                      m_safeZonesIF ? m_safeZonesIF->get() : nullptr, m_kinAxsCfg);

  auto dia = m_iObjPtr->get()->getDiagnosis();
  // 4. find the valid target position (iteration)
  // ignore the basic work area in the checks, because it is handled separately
  if (m_ignoreBasicWorkArea)
  {
    m_ignoreBasicWorkArea->set(true);
  }
  if (m_ignoreBasicWorkAreaExec)
  {
    m_ignoreBasicWorkAreaExec->set(true);
  }
  RootCause rootCause {}; // this variable keeps track of the stop condition and is used later to create a proper diagnosis
  cmd::KinPose targetPose {};
  auto jobStatus = kinJogLimitHelper.findValidTargetPose(startPose, targetPose, isAxisJog, rootCause);
  if (jobStatusFailed(jobStatus))
  {
    // error occured in trafo
    const auto& variant = std::get<RootCauseTrafoError>(rootCause);
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_JOG, DETAILED_DIAG_JOG_TRAFO_ERROR, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                    "Error in %s trafo, Error: %s, Position: %s",variant.m_isFwdTrafo ? "forward" : "backward", jobStatusToString(variant.m_trafoError),
                    KinBasicHelper::getKinPoseFullString(variant.m_pose, *m_iObjPtr->get()->toIObjKin(), m_kinAxsCfg->get()).c_str());
    return JobResult::ERR_NOK;
  }

  if (jobStatus == JobResult::STS_CHECK_FAILED)
  {
    // there is a stop condition --> transform root cause to diagnosis (m_detailDiagCode and m_messageText)
    rootCausetoDiag(rootCause);

    // can we move at all? (if not, create a warning)
    if (motion::core::geo::cmpKinPoseEql(targetPose, startPose))
    {
      // no motion possible -> create warning and don't interpolate
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_CMDKIN_JOG_WARN, m_detailDiagCode, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, m_messageText.c_str());
      dia->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
      m_iGeoIf->get()->setGeoKinPoseEnd(targetPose);
      return JobResult::STS_OK;
    }

    // else save the root cause to create a message when the interpolation is finished
    m_createRootCauseMessage = true;
  }

  // when we don't start in the basic work area, then we can switch the check on again
  if (m_safeZonesIF && (m_safeZonesIF->get()->checkMoveForBasicWorkArea(startPose.m_pose.m_pos, targetPose.m_pose.m_pos) == BasicWorkAreaCheck::OK_COMPLETELY_INSIDE))
  {
    if (m_ignoreBasicWorkArea)
    {
      m_ignoreBasicWorkArea->set(false);
    }
    if (m_ignoreBasicWorkAreaExec)
    {
      m_ignoreBasicWorkAreaExec->set(false);
    }
  }

  // 5. write calculated target position
  m_iGeoIf->get()->setGeoKinPoseEnd(targetPose);

  return JobResult::STS_OK;
}

void JobObjKinJog::setTargetPose(const cmd::KinPose* startPose, cmd::KinPose& targetPose, const double length)
{
  targetPose = *startPose;

  // position coordinates
  for (std::uint8_t i : m_iterPos)
  {
    targetPose.m_pose.m_pos[i] = startPose->m_pose.m_pos[i] + m_normedDir[i] * length;
  }

  // additional axis
  for (std::uint8_t i : m_iterAxes)
  {
    if (m_kinAxsCfg->get().m_axsCfg[i]->getAxisType() == motion::core::cfg::AxsType::ROTATIONAL)
    {
      targetPose.m_axes[i] = startPose->m_axes[i] + m_normedDir[i] * length/m_rotToLinFactor;
    }
    else
    {
      targetPose.m_axes[i] = startPose->m_axes[i] + m_normedDir[i] * length;
    }
  }

  // orientation
  if (m_iterOri.size() > 0 && m_oriPartInDir)
  {
    // it is:
    // the ori part in dir describes the rotatinal axis (see rot axis of axis angle)
    // the increment converted to degree describes the angle (see angle of axis angle)

    // get axis angle representation of commanded data
    AxisAngle axisAngleJog {};
    double angleJog = length * m_factorOriPartOfJogDir / m_rotToLinFactor;
    axisAngleJog.initFromScalars(m_normedDir[ORI_CRDS_OFFSET], m_normedDir[ORI_CRDS_OFFSET+1], m_normedDir[ORI_CRDS_OFFSET+2], angleJog);

    // convert it to quaternion
    Orientation rotation = axisAngleJog.toOrientation();
    cmd::OrientationT rotQuaternion = rotation.getQuaternion();
    // Apply rotation as fixed rotation; multiplication from the left
    targetPose.m_pose.m_ori = rotQuaternion * startPose->m_pose.m_ori;
  }
}

JobResult JobObjKinJog::getInitialIncrement( double &increment )
{
  const double MAX_PROBE_LENGTH = 100.0;  // stop probing after 100m
  increment = MAX_PROBE_LENGTH;
  if (m_cmd->get()->toIKinCmd()->getCmdType() == cmd::kin::KinCmdType::KIN_CMD_JOG_REL)
  {
    increment = m_cmdData->get().m_increment;
    if (increment < ipo::STD_IPO_EPS)
    {
      auto dia = m_iObjPtr->get()->getDiagnosis();
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_JOG, DETAILED_DIAG_JOG_INCREMENT_ZERO, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_NOK;
    }
    if (increment > MAX_PROBE_LENGTH)   // allow increments only up to 100m
    {
      auto dia = m_iObjPtr->get()->getDiagnosis();
      double maxJogLength {MAX_PROBE_LENGTH};
      const char* abbr {""};
      (void)UnitHelper::convertFromSI(UnitValueType::POSITION, m_iObjPtr->get()->toIObjKin()->getKinCfg()->getUnitCfg()->getCfg(), abbr, maxJogLength, increment);
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_JOG, DETAILED_DIAG_JOG_INCREMENT_TOO_LARGE, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                      "limit: %g %s, commanded: %g %s", maxJogLength, abbr, increment, abbr);
      return JobResult::ERR_NOK;
    }
  }

  // check of distance for orientation coordinates: maxOriDist = 180 Grad
  if (!m_iterOri.empty())
  {
    if (m_oriPartInDir)
    {
      const double maxOriDist = m_rotToLinFactor * math::SEMICIRCLE_DEG / m_factorOriPartOfJogDir;
      increment = std::min(increment, maxOriDist);
    }
  }

  // check of distance for additional rotational axes: maxRotAxsDist = 1800 Grad
  if (!m_iterAxes.empty())
  {
    bool haveRotAxes = false;
    for (std::uint8_t i : m_iterAxes)
    {
      if ((m_kinAxsCfg->get().m_axsCfg[i]->getAxisType() == motion::core::cfg::AxsType::ROTATIONAL) &&
          (fabs(m_normedDir[i]) > ipo::STD_IPO_EPS))
      {
        haveRotAxes = true;
        break;
      }
    }

    if (haveRotAxes)
    {
      const double maxRotAxsDist = m_rotToLinFactor * 10.0 * math::SEMICIRCLE_DEG; // 1800 degree == 5 full turns
      increment = std::min(increment, maxRotAxsDist);
    }
  }

  return JobResult::STS_OK;
}

void JobObjKinJog::setRelevantPoseInfo()
{
  if (m_jogACS)
  {
    m_iterPos.clear();
    m_iterOri.clear();
    m_iterAxes.clear();
    cmd::KinPoseInfo kinPoseInfo = m_iGeoIf->get()->getKinPoseInfo();
    for (std::uint8_t i = 0; i < MAX_AXES_PER_KIN; i++)
    {
      if (geo::isKinAxis(kinPoseInfo.m_axisInfo[i]))
      {
        m_iterAxes.push_back(i);
      }
    }
  }
  else
  {
    // position coordinates
    m_iterPos.clear();
    cmd::PosCap posCap = m_iGeoIf->get()->getKinPoseInfo().m_posCap;
    for (std::uint8_t i = POS_CRDS_OFFSET; i < MAX_POS_CRDS; i++)
    {
      if (cmd::posCapHasCoord(posCap, (1 << i)))
      {
        m_iterPos.push_back(i);
      }
    }

    // additional axis
    m_iterAxes.clear();
    cmd::KinPoseInfo kinPoseInfo = m_iGeoIf->get()->getKinPoseInfo();
    for (std::uint8_t i = ADD_CRDS_OFFSET; i < MAX_AXES_PER_KIN; i++)
    {
      if (geo::isAddAxis(kinPoseInfo.m_axisInfo[i]))
      {
        m_iterAxes.push_back(i);
      }
    }

    // orientation
    m_iterOri.clear();
    cmd::OriCap oriCap = m_iGeoIf->get()->getKinPoseInfo().m_oriCap;
    if (oriCap != cmd::OriCap::NO_ORI)
    {
      for (std::uint8_t i = 0; i < MAX_ORI_CRDS; i++)
      {
        if (geo::checkOriCap(oriCap, i))
        {
          m_iterOri.push_back(i);
        }
      }
    }
  }
}

void JobObjKinJog::setRadiusFactor()
{
  m_rotToLinFactor = m_iObjPtr->get()->toIObjKin()->getKinCfg()->getRot2LinConversionFactor();
}

JobResult JobObjKinJog::getDirAndNormings()
{
  JobResult res {JobResult::STS_OK};
  double dirCmd[MAX_AXES_PER_KIN] {};
  std::memcpy(dirCmd, m_cmdData->get().m_cmdDir.m_axes, sizeof(dirCmd));
  if (m_cmdData->get().m_cmdCOS == cmd::kin::CmdTargetCOS::TCS)
  {
    // transform direction vector parts pos and ori from TCS to current base cos (PCS or MCS)
    cmd::KinPose startPose {};
    m_iGeoIf->get()->getGeoKinPoseStart(startPose);

    Eigen::Vector3d posVec {dirCmd[0], dirCmd[1], dirCmd[2]};
    posVec = startPose.m_pose.m_ori * posVec;
    dirCmd[0] = posVec[0];
    dirCmd[1] = posVec[1];
    dirCmd[2] = posVec[2];

    Eigen::Vector3d dirOri {dirCmd[ORI_CRDS_OFFSET], dirCmd[ORI_CRDS_OFFSET + 1], dirCmd[ORI_CRDS_OFFSET + 2]};
    dirOri = startPose.m_pose.m_ori * dirOri;
    dirCmd[ORI_CRDS_OFFSET+0] = dirOri[0];
    dirCmd[ORI_CRDS_OFFSET+1] = dirOri[1];
    dirCmd[ORI_CRDS_OFFSET+2] = dirOri[2];
  }

  // check if a direction vector was commanded
  double locDir[MAX_AXES_PER_KIN] {};
  if (!NormalizeVector::normalizeVector(dirCmd, locDir, MAX_AXES_PER_KIN, geo::STD_GEO_EPS))
  {
    auto dia = m_iObjPtr->get()->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_JOG, DETAILED_DIAG_JOG_DIRECTION_ZERO, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
    return JobResult::ERR_NOK;
  }

  // get dir data of cmd and norm it to a unit vector
  auto kinPoseInfo = m_iGeoIf->get()->getKinPoseInfo();


  if (m_jogACS)
  {
    // filter cmdDir.m_axes just for existing axes
    for (std::uint32_t idx = 0; idx < MAX_AXES_PER_KIN; idx++)
    {
      locDir[idx] = ((kinPoseInfo.m_axisInfo[idx] == cmd::AxisInfo::LIN_AXIS) || (kinPoseInfo.m_axisInfo[idx] == cmd::AxisInfo::ROT_AXIS)) ? dirCmd[idx] : 0.0;
    }

    if (!NormalizeVector::normalizeVector(locDir, m_normedDir, MAX_AXES_PER_KIN, geo::STD_GEO_EPS))
    {
      auto dia = m_iObjPtr->get()->getDiagnosis();
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_JOG, DETAILED_DIAG_JOG_DIRECTION_INVALID, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_NOK;
    }
    m_oriPartInDir = false;

    return res;
  }

  // filter cmdDir.m_axes just for existing coordinates
  for (std::uint32_t idx = 0; idx < MAX_POS_CRDS; idx++)
  {
    cmd::posCapHasCoord(kinPoseInfo.m_posCap, (1 << idx)) ? locDir[idx] = dirCmd[idx] : locDir[idx] = 0.0;
  }
  {
    ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1D_X) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_2D) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_3D)) ?
      locDir[ORI_CRDS_OFFSET] = dirCmd[ORI_CRDS_OFFSET] : locDir[ORI_CRDS_OFFSET] = 0.0;
    ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1D_Y) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_2D) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_3D)) ?
      locDir[ORI_CRDS_OFFSET + 1] = dirCmd[ORI_CRDS_OFFSET + 1] : locDir[ORI_CRDS_OFFSET + 1] = 0.0;
    ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1D_Z) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_2D) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_3D)) ?
      locDir[ORI_CRDS_OFFSET + 2] = dirCmd[ORI_CRDS_OFFSET + 2] : locDir[ORI_CRDS_OFFSET + 2] = 0.0;
  }
  for (std::uint32_t idx = ADD_CRDS_OFFSET; idx < MAX_AXES_PER_KIN; idx++)
  {
    ((kinPoseInfo.m_axisInfo[idx] == cmd::AxisInfo::LIN_AXIS) || (kinPoseInfo.m_axisInfo[idx] == cmd::AxisInfo::ROT_AXIS)) ? locDir[idx] = dirCmd[idx] : locDir[idx] = 0.0;
  }

  if (!NormalizeVector::normalizeVector(locDir, m_normedDir, MAX_AXES_PER_KIN, geo::STD_GEO_EPS))
  {
    auto dia = m_iObjPtr->get()->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_JOG, DETAILED_DIAG_JOG_DIRECTION_INVALID, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
    return JobResult::ERR_NOK;
  }

  // determine part of ori share the total direction
  double normDirCmd = math::MathBasic::vectorAbs(locDir, MAX_AXES_PER_KIN);
  double dirOri[MAX_ORI_CRDS] {locDir[ORI_CRDS_OFFSET], locDir[ORI_CRDS_OFFSET + 1], locDir[ORI_CRDS_OFFSET + 2]};
  double normOri = math::MathBasic::vectorAbs(dirOri, MAX_ORI_CRDS);
  m_factorOriPartOfJogDir = normOri / normDirCmd;
  // set info about ori part in dir
  m_oriPartInDir = normOri > geo::STD_GEO_EPS;

  return res;
}

JobResult JobObjKinJog::handleSingularity()
{
  // check for a valid singularity
  if (m_firstKinSingularity != nullptr && m_firstKinSingularity->get().m_valid)
  {
    auto& singularity = m_firstKinSingularity->getRef();
    const auto singularityEps = m_kinCfg->get()->getFlatItems()->getItem<double>(cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS);

    MOTION_CORE_TRACE_MESSAGE("Found singularity at ipo %g (+/- %g) eps %g", singularity.m_ipoLength, singularity.m_ipoPrecision, singularityEps);

    // Checks if the singularity position is in the future (> singularity eps away).
    // When this is the case, the automatic handling of the singularity is delayed by
    // first invalidating it and then reducing the jog path ending to the location of
    // the singularity (-singularity eps).
    // Otherwise, if the singularity is at the current pos (<= singularity eps away),
    // the singularity will be handled normally. This could then cause an error if
    // it is not handlable.
    if (singularity.m_ipoLength - singularity.m_ipoPrecision > singularityEps + geo::STD_GEO_EPS_WAY)
    {
      // disables singularity handling
      singularity.m_doHandle = false;

      // reduce path to start of singularity
      if (m_iGeoIf != nullptr)
      {
        cmd::KinPose targetPose;
        m_iGeoIf->get()->getGeoKinPoseFromIpoParam(singularity.m_ipoLength - singularityEps, targetPose);
        m_iGeoIf->get()->setGeoKinPoseEnd(targetPose);

        // calculate new acs position
        const auto kinCmd = m_cmd->get()->toIKinCmd();
        kinCmd->runBwdTrafoJobList(targetPose, m_cmdEndPosACS->getRef(), cmd::CoordSys::PCS, cmd::CoordSys::ACS);

        MOTION_CORE_TRACE_MESSAGE("Updated jog position end to [%g, %g, %g] m", targetPose.m_pose.m_pos.x(), targetPose.m_pose.m_pos.y(), targetPose.m_pose.m_pos.z());
      }
    }
  }

  return JobResult::STS_OK;
}

void motion::core::job::JobObjKinJog::rootCausetoDiag(RootCause rootCause)
{
  if (std::holds_alternative<RootCauseAxsLimit>(rootCause))
  {
    const auto& variant = std::get<RootCauseAxsLimit>(rootCause);
    const char* abbr {""};
    double limitValue = variant.m_limitValue;
    UnitHelper::convertFromSI(UnitValueType::POSITION, m_iObjPtr->get()->toIObjKin()->getKinCfg()->getUnitCfg()->getCfg(), abbr, limitValue);
    m_messageText = std::format("Axis: {}, {} Limit: {} {}", variant.m_axisIndex, variant.m_isMinLimit ? "min" : "max", limitValue, abbr);
    m_detailDiagCode = DETAILED_DIAG_JOG_AXS_LIMITS;
  }

  if (std::holds_alternative<RootCauseSafeZone>(rootCause))
  {
    const auto& variant = std::get<RootCauseSafeZone>(rootCause);
    std::uint32_t detailCodeJog;
    switch (variant.m_detailCode)
    {
      case DETAILED_DIAG_SAFEZONE_UNCOVERED_BY_INCL_WORKAREA:
        detailCodeJog = DETAILED_DIAG_JOG_UNCOVERED_BY_INCL_WORKAREA;
        break;
      case DETAILED_DIAG_SAFEZONE_BASIC_WORKAREA_LEFT:
        detailCodeJog = DETAILED_DIAG_JOG_BASIC_WORKAREA_LEFT;
        break;
      case DETAILED_DIAG_SAFEZONE_EXCL_WORKAREA_LEFT:
        detailCodeJog = DETAILED_DIAG_JOG_EXCL_WORKAREA_LEFT;
        break;
      default:
        detailCodeJog = DETAILED_DIAG_JOG_SAFE_ZONE_VIOLATED;
        break;
    }
    m_messageText = std::format("SafeZone/WorkArea: {}, PCS Position: {}", variant.m_safeZoneName.c_str(), KinBasicHelper::getKinPoseFullString(variant.m_posPCS, *m_iObjPtr->get()->toIObjKin(), m_kinAxsCfg->get()));
    m_detailDiagCode = detailCodeJog;
  }

  if (std::holds_alternative<RootCauseTrafoNotReachable>(rootCause))
  {
    const auto& variant = std::get<RootCauseTrafoNotReachable>(rootCause);
    m_messageText = std::format("PCS Position: {}", KinBasicHelper::getKinPoseFullString(variant.m_posPCS, *m_iObjPtr->get()->toIObjKin(), m_kinAxsCfg->get()));
    m_detailDiagCode = DETAILED_DIAG_JOG_TRAFO_NOT_REACHABLE;
  }

  if (std::holds_alternative<RootCauseGenericError>(rootCause))
  {
    const auto& variant = std::get<RootCauseGenericError>(rootCause);
    std::uint32_t detailCodeJog;
    switch (variant.m_detailCode)
    {
      case DETAILED_DIAG_MATH_ERROR:
        detailCodeJog = DETAILED_DIAG_JOG_MATH_ERROR;
        break;
      default:
        detailCodeJog = DETAILED_DIAG_JOG_GENERIC_ERROR;
        break;
    }
    m_messageText = std::format("{} , PCS Position: {}", variant.m_text.c_str(), KinBasicHelper::getKinPoseFullString(variant.m_posPCS, *m_iObjPtr->get()->toIObjKin(), m_kinAxsCfg->get()));
    m_detailDiagCode = detailCodeJog;
  }
}

JobResult motion::core::job::JobObjKinJog::checkInterpolationDone()
{
  JobResult res = m_iGeoIf->get()->getGeoIpoLength(m_targetIpoLength);
  if (jobStatusFailed(res))
  {
    return res;
  }

  if ((m_ipoLengthExec->get() >= m_targetIpoLength - geo::STD_GEO_MIN_CMD_IPO_WAY) && m_createRootCauseMessage)
  {
    // interpolation done and stop condition occured -> create a message
    auto dia = m_iObjPtr->get()->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_CMDKIN_JOG_MESSAGE, m_detailDiagCode, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, m_messageText.c_str());
    dia->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    m_createRootCauseMessage = false;
  }

  return JobResult::STS_OK;
}
