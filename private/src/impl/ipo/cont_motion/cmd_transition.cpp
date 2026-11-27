// ---------------------------------------------------------------------------
//
/// @file       cmd_transition.cpp
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2021
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements the part of the job object for
/// continuous motion over multiple commands, that determines to command transition limits.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/common/debug_trace.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/common/interface/axs_cfg_flat_items.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "job_obj_cont_motion.h"
#include "cmd_transition.h"
#include "common/geo_joblist_helper.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

constexpr double POS_D1_EQL_EPS {1E-4}; // 0.1mm per 1m pathLength difference (Determined empirically, can be adjusted without hesitation in case of problems.)
constexpr double ORI_D1_EQL_EPS {1E-1}; // 0.1° per 1m pathlength difference (Determined empirically, can be adjusted without hesitation in case of problems.)
constexpr double ADD_D1_EQL_EPS {1E-1}; // 0.1m/0.1° per 1m pathlength difference (Determined empirically, can be adjusted without hesitation in case of problems.)

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobResult CmdTransition::addJobsToPrepare(IJobList* jobList)
{
  return jobList->addJob([self = this]() { return self->cmdTransitionJob(); }, "CmdTransition::cmdTransitionJob()", SectionNameList::g_initCmdTransitionLim.getID());
}

JobResult CmdTransition::registerOutputs(IJobDataHandler* handler)
{
  return CmdTransitionLimit::registerPublishMutable(handler, &SectionNameList::g_initCmdTransitionLim, "CmdTransition::cmdTransitionJob()", m_cmdTransLim);
}

JobResult CmdTransition::registerInputs(IJobDataHandler* handler)
{
  std::vector<JobResult> result;
  result.push_back(IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "CmdTransition::cmdTransitionJob()", m_iGeoPtr));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_commonPrepDataReady, SectionMatchMode::MATCH_SECTION_BEFORE, "CmdTransition::cmdTransitionJob()", m_kinAxsCfg));
  result.push_back(SuppressRawIpoAxisPartJD::registerRead(handler, &SectionNameList::g_initCmdTransitionLim, SectionMatchMode::MATCH_SECTION_BEFORE, "CmdTransition::cmdTransitionJob()", m_suppressRawIpo));
  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    return *badRes;
  }

  // optional data --> ignore the result
  (void)StopAtCmdEnd::registerRead(handler, &SectionNameList::g_initCmdTransitionLim, SectionMatchMode::MATCH_SECTION_BEFORE, "CmdTransition::cmdTransitionJob()", m_stopAtCmdEnd);
  

  JobResult jobRes;
  IObj* obj;
  if (!PrepareZones::getInput<IObjPtr, IObj*>(handler, &SectionNameList::g_objData, jobRes, obj) ||
      !PrepareZones::getInput<ICmdPtr, cmd::ICmd*>(handler, &SectionNameList::g_cmdData, jobRes, m_myCmd))
  {
    return jobRes;
  }

  m_lookAhead = obj->getLookAhead();
  m_cycleTime = obj->getCycleTime();
  m_diagnosis = obj->getDiagnosis();
  return JobResult::STS_OK;
}

void CmdTransition::setCmdStartTransitionVel(double vel)
{
  m_cmdTransLim.getRef().m_velLimitStart = vel;
}

JobResult CmdTransition::cmdTransitionJob()
{
  if (!m_lookAhead ||
      (m_stopAtCmdEnd && m_stopAtCmdEnd->get()))
  {
    // there seems to be no look ahead here; this is okay, because this may be a command, that does not contains the ipo IVAJ
    // or we have a JobObject, that tells us to stop at the end of the command
    return JobResult::STS_OK;
  }
  // reinit, because the look ahead is located in the motion object and may be used by other commands
  m_lookAhead->init(m_myCmd);

  // Search for the next command that really moves. Suspended commands and commands with zero way do not
  // interrupt the continuous motion and are therefore skipped (any number of them). Commands without
  // movement always start at standstill and therefore end the look ahead.
  cmd::ICmd* actCmd = m_myCmd;              // start point of the look ahead; moved forward with every skipped command
  cmd::ICmd* nextCmd {m_myCmd};             // the next command that really moves
  bool foundNextCmd {false};                // true, when nextCmd is found
  IJobDataHandler* nextJdh {};              // JobDataHandler of nextCmd
  const IGeometryReadPtr* iNextPathGeo {};  // geometry (read only) interface of nextCmd
  job::IJobObject* jobObject {};            // JobObjContMotion of nextCmd (required to write the command start transition)

  while (!foundNextCmd)
  {
    auto lhRes = m_lookAhead->requireAndGetNextData(nextJdh, actCmd);
    if (jobStatusIsReturnAfterSucessfulLookAhead(lhRes))
    {
      // we require more look ahead
      return lhRes;
    }
    if (jobStatusIsLookAheadFailed(lhRes))
    {
      // the own command is the last command in buffer OR there is a command with an active wait --> stop at the command end
      return setStopAtCmdEnd();
    }
    if (jobStatusFailed(lhRes))
    {
      // some other error code
      MOTION_CORE_TRACE_ERROR("Error %x from LookAhead", static_cast<std::uint32_t>(lhRes));
      return lhRes;
    }

    // Get the next command and check, if it is a kinematic command.
    // Note: getNewestCmd() is exactly the command that owns nextJdh and is always one command behind actCmd,
    //       so it is at the same time the start point for a possible further look ahead step.
    nextCmd = m_lookAhead->getNewestCmd();
    if (!nextCmd)
    {
      // this should never happen: after STS_OK the look ahead always provides the prepared command
      MOTION_CORE_TRACE_ERROR("LookAhead returned STS_OK, but no command is available");
      return setStopAtCmdEnd();
    }
    actCmd = nextCmd; // move the start point for the next look ahead step forward
    cmd::kin::IKinCmd* nextKinCmd = nextCmd->toIKinCmd();
    if (!nextKinCmd)
    {
      // not a kinematic command --> we cannot look any further ahead
      return setStopAtCmdEnd();
    }
    if (!nextKinCmd->getCmdFlag(cmd::kin::CmdFlag::MOVEMENT_CMD))
    {
      // the next command is no movement command --> it always starts at standstill, so we are not allowed
      // to look further ahead
      return setStopAtCmdEnd();
    }
    if (nextKinCmd->getCmdFlag(cmd::kin::CmdFlag::SUSPENDED) || nextKinCmd->getCmdFlag(cmd::kin::CmdFlag::ZERO_WAY))
    {
      // the next command is suspended or has zero way --> it does not interrupt the continuous motion,
      // so look further ahead (actCmd is already moved forward)
      continue;
    }

    // get the geometry of the next command and its instance of this job object (required to write the command start transition)
    (void)IGeometryReadPtr::readWhenAvailable(nextJdh, &SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, iNextPathGeo);
    jobObject = actCmd->getJobObject(JOB_OBJ_CONT_MOTION_ID);
    if (!jobObject || !iNextPathGeo || !iNextPathGeo->get())
    {
      // the next command has no instance of this job object or no geometry --> no continuous motion possible
      return setStopAtCmdEnd();
    }

    // we found the next moving command with a valid job object --> leave the loop and determine the transition limit
    foundNextCmd = true;
  }

  job::JobResult jobRes = m_iGeoPtr->get()->getGeoIpoLength(m_way);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // get the total way of the next command from its geometry interface
  double secondCmdIpoLength {};
  jobRes = iNextPathGeo->get()->getGeoIpoLength(secondCmdIpoLength);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  const cmd::kin::IKinCmd* myKinCmd = m_myCmd->toIKinCmd();
  if (myKinCmd && myKinCmd->getCmdFlag(cmd::kin::CmdFlag::ZERO_WAY))
  {
    // special logic to handle commands, that become to "no way" --> copy the startTransitionVelocity of the following
    // command (= endTransitionVelocity of previous cmd) to our own transition velocities
    const CmdTransitionLimit* nextTransVel {};
    (void)CmdTransitionLimit::readWhenAvailable(nextJdh, &SectionNameList::g_prepDynLimits, job::SectionMatchMode::MATCH_SECTION_BEFORE, nextTransVel);
    m_cmdTransLim.getRef().m_velLimitStart = nextTransVel ? nextTransVel->get().m_velLimitStart : 0.0;
    m_cmdTransLim.getRef().m_velLimitEnd = m_cmdTransLim.get().m_velLimitStart;
    return JobResult::STS_OK;
  }

  double cmdTransitionVel {};
  JobResult res {};
  if (!(m_suppressRawIpo && m_suppressRawIpo->get()))
  {
    res = determineTransitionVel(nextCmd, secondCmdIpoLength, cmdTransitionVel);
  }
  else
  {
    // special case when rawIpo supressed (No dynamics are derived from the limits of the axes, do the same here)
    res = determineTransitionVelWOAxis(nextCmd, iNextPathGeo, secondCmdIpoLength, cmdTransitionVel);
  }
  if (res == JobResult::STS_OK)
  {
    // write the transition velocity as end velocity limit into the own command (m_cmdTransLim is published as JobData)...
    m_cmdTransLim.getRef().m_velLimitEnd = cmdTransitionVel;
    // ...and as start velocity limits into the next command (jobObject points to the JobObjContMotion in the following command)
    auto nextCmdTransition = static_cast<IJobObjContMotion*>(jobObject);
    nextCmdTransition->setCmdStartTransitionVel(cmdTransitionVel);
    return JobResult::STS_OK;
  }

  MOTION_CORE_TRACE_ERROR("Error %x from determineTransitionVel", static_cast<std::uint32_t>(res));
  return res;
}

JobResult CmdTransition::calcAxesPos(double way, double totalWay, ::motion::core::cmd::kin::IKinCmd* cmd, ::motion::core::cmd::KinPose& kinPos, std::optional<motion::core::cmd::PoseT>& poseMCS)
{
  auto jobRes = GeoJobListHelper::callGeoJobList(way, totalWay, cmd, poseMCS);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  const KinematicsPos* readPos {};
  jobRes = KinematicsPos::readWhenAvailable(cmd->toICmd()->getJobDataHandler(), &SectionNameList::g_geometryOutput, SectionMatchMode::MATCH_SECTION_BEFORE, readPos);
  if (jobStatusFailed(jobRes) || !readPos)
  {
    MOTION_CORE_TRACE_ERROR("Can't read kinematics position at way %f; error 0x%x", way, jobRes);
    return jobRes;
  }

  kinPos = readPos->get();
  return JobResult::STS_OK;
}

JobResult CmdTransition::determineTransitionVel(cmd::ICmd* nextCmd, double nextWay, double& vel)
{
  if (m_way < ipo::STD_IPO_EPS_WAY || nextWay < ipo::STD_IPO_EPS_WAY)
  {
    // set transition velocity to zero at zero length command
    vel = 0.0;
    return JobResult::STS_OK;
  }

  // map geometry chain call to  lambda function for PathConstrains
  auto myGeoFct = [totalWay = m_way, cmd = m_myCmd->toIKinCmd()](double way, ::motion::core::cmd::KinPose& kinPos, std::optional<motion::core::cmd::PoseT>& poseMCS) { return CmdTransition::calcAxesPos(way, totalWay, cmd, kinPos, poseMCS); };
  auto nextGeoFct = [totalWay = nextWay, cmd = nextCmd->toIKinCmd()](double way, ::motion::core::cmd::KinPose& kinPos, std::optional<motion::core::cmd::PoseT>& poseMCS) { return CmdTransition::calcAxesPos(way, totalWay, cmd, kinPos, poseMCS); };

  // calculate axes derivatives at transition point of first command
  m_pathConstrains.init(myGeoFct, m_kinAxsCfg->get(), m_way, motion::core::MAIN_DIAG_MOTION_CORE_F2_CMDOPT_CONT_MOTION, m_diagnosis);
  AxsGeoData myAxsGeoData {};
  if (!m_pathConstrains.calcAllAxesPositionsAndDerivatives(m_way, myAxsGeoData))
  {
    MOTION_CORE_TRACE_ERROR("CmdTransition: No axes geometry data could be calculated for the first command at transition between %s / %s!", m_myCmd->getCmdName(), nextCmd->getCmdName());
    if (m_diagnosis->getMainDiagCode() != 0)
    {
      // rest of diagnosis have been set internally
      m_diagnosis->setCmdSourceInfo(m_myCmd->getFrame()->getSourceInfo());
    }
    else
    {
      // fallback in case of unexpected error without diagnosis
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_CONT_MOTION, DETAILED_DIAG_MATH_ERROR, m_myCmd->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "calcAllAxesPositionsAndDerivatives() returns error");
    }
    return JobResult::ERR_MATH;  // diagnosis is sent from the command, when the preparation JobList fails
  }
  
  // calculate axes derivatives at transition point of second command
  m_pathConstrains.init(nextGeoFct, m_kinAxsCfg->get(), nextWay, motion::core::MAIN_DIAG_MOTION_CORE_F2_CMDOPT_CONT_MOTION, m_diagnosis);
  AxsGeoData nextAxsGeoData {};
  if (!m_pathConstrains.calcAllAxesPositionsAndDerivatives(0.0, nextAxsGeoData))
  {
    MOTION_CORE_TRACE_ERROR("CmdTransition: No axes geometry data could be calculated for the second command at transition between %s / %s!", m_myCmd->getCmdName(), nextCmd->getCmdName());
    if (m_diagnosis->getMainDiagCode() != 0)
    {
      // rest of diagnosis have been set internally
      m_diagnosis->setCmdSourceInfo(nextCmd->getFrame()->getSourceInfo());
    }
    else
    {
      // fallback in case of unexpected error without diagnosis
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_CONT_MOTION, DETAILED_DIAG_MATH_ERROR, nextCmd->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "calcAllAxesPositionsAndDerivatives() returns error");
    }
    return JobResult::ERR_MATH;  // diagnosis is sent from the command, when the preparation JobList fails
  }

  // calculate maximum transition velocity axis per axis and choose worst case
  vel = ipo::STD_DEFAULT_UPPER_LIMIT;   // init with a large value --> will be used when there are no axes in the kinematics or the transition is c2-steady
  const auto& axsCfg = m_kinAxsCfg->get().m_axsCfg;
  for (size_t iAxs = 0; iAxs < ::motion::core::MAX_AXES_PER_KIN; ++iAxs)
  {
    if (axsCfg[iAxs]) // just check for configured axes
    {
      // Check for significant jump of first axis derivative
      // |A0' - A1'| * v / TCyl <= AccReserve*AccMax
      double accAxsReserve = axsCfg[iAxs]->getFlatItems()->getItem<double>(cfg::AxsCfgFlatItemsEnum::AXS_ACC_RESERVE);
      accAxsReserve *= std::min(axsCfg[iAxs]->getLimAcc(), axsCfg[iAxs]->getLimDec());
      double axsDiff = fabs(myAxsGeoData.m_data[iAxs].axisDer[0] - nextAxsGeoData.m_data[iAxs].axisDer[0]);
      if (axsDiff > math::DBL_EQL_EPS)
      {
        vel = std::min(vel, accAxsReserve * m_cycleTime / axsDiff);
      }

      // Check for significant jump of second axis derivative
      // |A0'' - A1''| * v^2 / TCyl <= JrkReserve*JrkMax
      double jrkAxsReserve = axsCfg[iAxs]->getFlatItems()->getItem<double>(cfg::AxsCfgFlatItemsEnum::AXS_JRK_RESERVE);
      double jrkLim = std::min(axsCfg[iAxs]->getLimJerkAcc(), axsCfg[iAxs]->getLimJerkDec());
      jrkAxsReserve *= jrkLim;
      if (jrkLim > 0.0) // just check if jerk limitation is enabled
      {
        axsDiff = fabs(myAxsGeoData.m_data[iAxs].axisDer[1] - nextAxsGeoData.m_data[iAxs].axisDer[1]);
        if (axsDiff > math::DBL_EQL_EPS)
        {
          vel = std::min(vel, std::sqrt(jrkAxsReserve * m_cycleTime / axsDiff));
        }
      }
    }
  }
  
  return JobResult::STS_OK;
}

JobResult CmdTransition::determineTransitionVelWOAxis(cmd::ICmd* cmdNxt, const IGeometryReadPtr* iGeoNxt, double nextWay, double& vel)
{
  if (m_way < ipo::STD_IPO_EPS_WAY || nextWay < ipo::STD_IPO_EPS_WAY)
  {
    // set transition velocity to zero at zero length command
    vel = 0.0;
    return JobResult::STS_OK;
  }

  // Read the first derivative of the kinematic pose at the end of the current command and the start of the next command.
  cmd::KinPose kinPoseD1Pre {}, kinPoseD1Post {};

  m_iGeoPtr->get()->getGeoDerivFromIpoParam(0.0, kinPoseD1Pre, math::DerivOrder::DER_1, PathReference::PATH_END);
  iGeoNxt->get()->getGeoDerivFromIpoParam(0.0, kinPoseD1Post, math::DerivOrder::DER_1, PathReference::PATH_START);

  // Just perform a rotation of the derivatives, not a translation, from PCS to MCS, so that we can compare the two derivatives if the PCS changes.
  core::cmd::KinPose kinPoseUnitOriInPCS {{{}, {1.0, 0.0, 0.0, 0.0}}}; // unit orientation
  core::cmd::KinPose kinPoseRotMCSToPCSCur {}, kinPoseRotMCSToPCSNxt {};

  JobResult res = m_myCmd->toIKinCmd()->runBwdTrafoJobListFullCap(kinPoseUnitOriInPCS, kinPoseRotMCSToPCSCur, motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys::MCS);
  if (motion::core::job::jobStatusFailed(res))
  {
    // This should never happen
    MOTION_CORE_TRACE_ERROR("Error %x in runBwdTrafoJobList of current command", static_cast<std::uint32_t>(res));
    return motion::core::job::JobResult::ERR_NOK;
  }
  res = cmdNxt->toIKinCmd()->runBwdTrafoJobListFullCap(kinPoseUnitOriInPCS, kinPoseRotMCSToPCSNxt, motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys::MCS);
  if (motion::core::job::jobStatusFailed(res))
  {
    // This should never happen
    MOTION_CORE_TRACE_ERROR("Error %x in runBwdTrafoJobList of next command", static_cast<std::uint32_t>(res));
    return motion::core::job::JobResult::ERR_NOK;
  }
  cmd::KinPose kinPoseD1PreMCS = kinPoseD1Pre;
  kinPoseD1PreMCS.m_pose.m_pos = kinPoseRotMCSToPCSCur.m_pose.m_ori * kinPoseD1Pre.m_pose.m_pos;
  kinPoseD1PreMCS.m_pose.m_ori = kinPoseRotMCSToPCSCur.m_pose.m_ori * kinPoseD1Pre.m_pose.m_ori;
  cmd::KinPose kinPoseD1PostMCS = kinPoseD1Post;
  kinPoseD1PostMCS.m_pose.m_pos = kinPoseRotMCSToPCSNxt.m_pose.m_ori * kinPoseD1Post.m_pose.m_pos;
  kinPoseD1PostMCS.m_pose.m_ori = kinPoseRotMCSToPCSNxt.m_pose.m_ori * kinPoseD1Post.m_pose.m_ori;

  // Compare the kinematic pose derivatives at the transition point. If they are (nearly) equal, we can just continue with maximum velocity, otherwise we have to brake to a standstill.
  if (geo::cmpKinPoseEql(kinPoseD1PreMCS, kinPoseD1PostMCS, POS_D1_EQL_EPS, ORI_D1_EQL_EPS, ADD_D1_EQL_EPS, true))
  {
    // The next command directs in the same direction as the current one. Move over it at maximum path velocity (this will be reduced at IVAJ).
    vel = ipo::STD_MAX_PATH_VELOCITY_VAL;
  }
  else
  {
    // There is a kink/corner in the contour. Brake to a standstill at this point, as we do not know what the axis position is at this point.
    vel = 0.0;
  }
  return JobResult::STS_OK;
}

JobResult CmdTransition::setStopAtCmdEnd()
{
  m_cmdTransLim.getRef().m_velLimitEnd = 0.0;
  return JobResult::STS_OK;
}
