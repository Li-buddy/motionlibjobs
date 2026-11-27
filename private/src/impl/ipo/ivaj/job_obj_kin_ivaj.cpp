// ---------------------------------------------------------------------------
//
//! @file       job_obj_kin_ivaj.cpp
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
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>
#include <format>
#include <cassert>

#include "job_obj_kin_ivaj.h"
#include "raw_ipo_ivaj_defs.h"
#include "common/geo_joblist_helper.h"

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/math/defines/ipo_statusdefs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/jobs/interface/i_look_ahead.h"
#include "motion/math/interface/i_ipo_ivaj.h"

#include "motion/common/debug_trace.h"

#include "motion/core/extension/i_obj_kin.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/core/extension/i_obj_data.h"
#include "motion/core/extension/i_cem_data.h"
#include "motion/core/extension/i_cem_state_machine.h"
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

JobObjKinIVAJ::~JobObjKinIVAJ() noexcept
{
  m_ipoIVAJ.reset();
}

JobResult JobObjKinIVAJ::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
  {
    JobResult res1 = jobList->addJob([self = this]() { return self->rawIpoJob(); }, "JobObjKinIVAJ::rawIpoJob()", SectionNameList::g_prepDynLimits.getID());
    JobResult res2 = jobList->addJob([self = this]() { return self->ivajPrepareJob(); }, "JobObjKinIVAJ::ivajPrepareJob()", SectionNameList::g_prepDynamics.getID());
    JobResult res3 = jobList->addJob([self = this]() { return self->ivajPhaseEndCondJob(); }, "JobObjKinIVAJ::ivajPhaseEndCondJob()", SectionNameList::g_prepAddDynamics.getID());
    return jobStatusFailed(res1) ? res1 : jobStatusFailed(res2) ? res2 : res3;
  }

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    return jobList->addJob([self = this]() { return self->ivajExecutionJob(); }, "JobObjKinIVAJ::ivajExecutionJob()", SectionNameList::g_execDynamics.getID());

  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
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

JobResult JobObjKinIVAJ::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IpoKinVel::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjKinIVAJ::ivajExecutionJob()", &m_ipoKinVel));
  result.push_back(IpoKinAcc::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjKinIVAJ::ivajExecutionJob()", &m_ipoKinAcc));
  result.push_back(IpoKinJrk::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjKinIVAJ::ivajExecutionJob()", &m_ipoKinJrk));
  result.push_back(InterpolatedLength::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjKinIVAJ::ivajExecutionJob()", &m_ipoLength));
  result.push_back(InterpolatedTime::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjKinIVAJ::ivajExecutionJob()", &m_ipoTime));
  result.push_back(IZoneMgr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjKinIVAJ::registerOutputs()", &m_iZoneMgr));
  result.push_back(IJobObjIpoKinPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "JobObjIpoKin::registerOutputs()", &m_ipoJobObject));
  result.push_back(DynamicLimitsAtVelMaxZoneJD::registerPublish(handler, &job::SectionNameList::g_prepDynLimits, "JobObjIpoKin::rawIpoJob()", &m_dynLimAtVelMaxZone));
  result.push_back(AdditionalLimits::registerPublish(handler, &job::SectionNameList::g_prepDynLimits, "JobObjIpoKin::rawIpoJob()", &m_addLimits));
  result.push_back(TotalTimeMinIpoMoveCmdJD::registerPublish(handler, &job::SectionNameList::g_prepDynamics, "JobObjKinIVAJ::ivajPrepareJob()", &m_dTMinIpoMoveCmd));
  result.push_back(SuppressRawIpoAxisPartJD::registerPublishMutable(handler, &SectionNameList::g_cmdData, "JobObjKinIVAJ::rawIpoJob()", m_suppressRawIpoACS));

  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    return *badRes;
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinIVAJ::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::rawIpoJob()", m_iPathGeoPtr));
  result.push_back(cmd::DynamicLimits::registerRead(handler, &SectionNameList::g_prepDynLimits, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKin::rawIpoJob()", m_cmdDynamicLimits));
  (void)cmd::DynamicLimitsFact::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::rawIpoJob()", m_cmdAxsDynFact);
  result.push_back(IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::ivajPrepareJob()", m_iobjPtr));
  result.push_back(ObjKinData::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::ivajExecutionJob()", m_kinData));
  result.push_back(ObjKinCfg::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::ivajExecutionJob()", m_kinCfg));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_modPrep, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKin::rawIpoJob()", m_kinAxsCfg));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_commonPrepDataReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKin::rawIpoJob()", m_kinAxsCfgLim));
  result.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::rawIpoJob()", m_cmdPtr));
  result.push_back(KinematicsPos::registerRead(handler, &SectionNameList::g_geometryOutput, SectionMatchMode::MATCH_SECTION_BEFORE, "PathLimitation::calculateLimits()", m_geoIpoPos));
  (void)RequestedPathVelStart::registerRead(handler, &SectionNameList::g_prepDynamics, SectionMatchMode::MATCH_SECTION_BEFORE, "PathLimitation::calculateLimits()", m_reqPathVelStart);
  (void)BlendingPreCmdJD::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinIVAJ::ivajExecutionJob()", m_isBlendingPreCmd);
  result.push_back(VelDriveSLSKinJD::registerRead(handler, &SectionNameList::g_prepDynamics, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKin::ivajPrepareJob()", m_velKinDriveSLSJD));
  result.push_back(KinFeedrateScalingFactorJD::registerRead(handler, &SectionNameList::g_prepDynLimits, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKin::rawIpoJob()", m_kinFeedrateScalingFactor));
  result.push_back(IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::rawIpoJob()", m_geoReadPtr));
  result.push_back(cmd::OptRadialAccLimitData::registerRead(handler, &SectionNameList::g_prepDynLimits, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKin::rawIpoJob()", m_accRadialLim));
  if (result.back() == JobResult::ERR_DATA_NEVER_WRITTEN)
  {
    result.pop_back();
  }
  const IJobObjFeedGroupPtr* feedGrpIF {};
  (void)IJobObjFeedGroupPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::rawIpoJob()", feedGrpIF);
  m_iFeedGroup = feedGrpIF ? feedGrpIF->get() : nullptr;

  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    return *badRes;
  }

  // all commands with a JobObjKinIVAJ are movement commands, so set this flag here
  m_cmdPtr->get()->toIKinCmd()->setCmdFlag(cmd::kin::CmdFlag::MOVEMENT_CMD, true);

  m_velOvr = &m_kinData->get()->getVelOverrideData();
  m_accOvr = &m_kinData->get()->getAccOverrideData();

  // The command transition limit is an optional data and could be set by a command option or not.
  if (jobStatusFailed(CmdTransitionLimit::registerRead(handler, &SectionNameList::g_prepDynLimits, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKin::rawIpoJob()", m_cmdTransLim)))
  {
    // The command transition limit was not set, make a full stop at the end of the command
    m_cmdTransLim = nullptr;
  }

  return JobResult::STS_OK;
}

std::string JobObjKinIVAJ::getJobString() const
{
  const auto& lim = m_cmdDynamicLimits->get();
  return std::format("ipoIVAJ(vel={:g},acc={:g},dec={:g},jrkAcc={:g},jrkDec={:g})", lim.m_vel, lim.m_acc, lim.m_dec, lim.m_jrkAcc, lim.m_jrkDec);
}

motion::core::IAmCreatable* JobObjKinIVAJ::createNew() const
{
  return new JobObjKinIVAJ();
}

motion::core::IAmCreatable::IDType JobObjKinIVAJ::getID() const
{
  return "motion::core::ipo::JobObjKinIVAJ";
}

motion::core::ipo::IIpo* JobObjKinIVAJ::getIpoCopy() const
{
  motion::core::ipo::IIpo* ipo = static_cast<motion::core::ipo::IIpo*>(m_ipoIVAJ->createNew());

  // set initial parameters
  const motion::core::cmd::DynamicLimitsT& param = m_dynLimMinOverAllZones;
  //use default value when no jerk is commanded.
  (fabs(param.m_jrkAcc) < motion::core::ipo::STD_JERK_EPS) ? ipo->setCmdMaxJerkAcc(motion::core::ipo::STD_MAX_JERK_VAL) : ipo->setCmdMaxJerkAcc(param.m_jrkAcc);
  (fabs(param.m_jrkDec) < motion::core::ipo::STD_JERK_EPS) ? ipo->setCmdMaxJerkDec(motion::core::ipo::STD_MAX_JERK_VAL) : ipo->setCmdMaxJerkDec(param.m_jrkDec);
  ipo->setCmdMaxAcceleration(param.m_acc);
  ipo->setCmdMaxDeceleration(param.m_dec);
  ipo->setCmdMaxVelocity(param.m_vel);
  ipo->setActCmdVelocity(param.m_vel);
  ipo->setEndVelocity(0.0);
  ipo->setStartVelocity(0.0);

  double ipoLength {};
  m_iPathGeoPtr->get()->getGeoIpoLength(ipoLength);
  ipo->setTargetIpoDistance(ipoLength);
  // when the next prepare is called, this ipo should calculate it's phases
  ipo->activateRecalculation();

  return ipo;
}

motion::core::ipo::IpoResult JobObjKinIVAJ::executeAbs(motion::core::ipo::IIpo* ipo, double timeAbs, double& pos, double& vel, double& acc, double& jrk)
{
  return ipo->toIVAJ()->executeAbs(timeAbs, pos, vel, acc, jrk);

}

JobResult JobObjKinIVAJ::prepareAbs(motion::core::ipo::IIpo* ipo)
{
  motion::core::ipo::IpoResult result = ipo->toIVAJ()->prepareAbs();
  return (ipoStatusFailed(result)) ? JobResult::ERR_MATH : JobResult::STS_OK;
}

JobResult JobObjKinIVAJ::rawIpoJob()
{
  // Note: This must be an separate job, because we have to create the zones for all commands, that might be required for the break ramp look ahead.

    // make the active ipo available in the job data handler
  m_ipoJobObject.set(this);

  job::JobResult jobRes = m_iPathGeoPtr->get()->getGeoIpoLength(m_cmdIpoLength);

  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }
  m_dynLimMinOverAllZones = m_cmdDynamicLimits->get();
  m_dynLimAtVelMaxZone.set(m_cmdDynamicLimits->get());

  // check for a very short way; in this case ignore all other stuff and don't create zones; the way is later simple set after one motion cycle
  cmd::kin::IKinCmd* kinCmd = m_cmdPtr->get()->toIKinCmd();
  if (kinCmd->getCmdFlag(cmd::kin::CmdFlag::SUSPENDED)  || kinCmd->getCmdFlag(cmd::kin::CmdFlag::ZERO_WAY))
  {
    m_noMotion = true;
    return JobResult::STS_OK;
  }

  // motion distance(ipoLength) is greater than minimum → mark as motion command (required for SingleBlock check)
  m_cmdPtr->get()->getFrame()->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::MOTION_CMD, true);


  GeoFunct calcAxesPos = [this](double way, ::motion::core::cmd::KinPose& kinPos, std::optional<motion::core::cmd::PoseT>& poseMCS) {return calcAxesPosForRawIpo(way, kinPos, poseMCS); };

  const cmd::DynamicLimitsT dynLimitsLoc = m_cmdDynamicLimits->get();

  m_cmdZoneLimit.m_velMax = dynLimitsLoc.m_vel;
  m_cmdZoneLimit.m_accMax = dynLimitsLoc.m_acc;
  m_cmdZoneLimit.m_decMax = dynLimitsLoc.m_dec;
  //use default value when no jerk is commanded.
  m_cmdZoneLimit.m_jrkAccMax = (fabs(dynLimitsLoc.m_jrkAcc) < motion::core::ipo::STD_JERK_EPS) ? motion::core::ipo::STD_MAX_JERK_VAL : dynLimitsLoc.m_jrkAcc;
  m_cmdZoneLimit.m_jrkDecMax = (fabs(dynLimitsLoc.m_jrkDec) < motion::core::ipo::STD_JERK_EPS) ? motion::core::ipo::STD_MAX_JERK_VAL : dynLimitsLoc.m_jrkDec;

  // check if we have a feedrate scaling factor from e.g. 2D CutComp and apply it to the dynamic limits. It should be available and initialized with 1.0 at all kin move cmds.
  if (m_kinFeedrateScalingFactor && (m_kinFeedrateScalingFactor->get() > math::DBL_EQL_EPS))
  {
    m_cmdZoneLimit.m_velMax *= m_kinFeedrateScalingFactor->get();
  }

  // check if we need to increase dynamics because of extended FeedGroup
  if (m_iFeedGroup && m_iFeedGroup->getFlagExtendedFG())
  {
    double factor = m_iFeedGroup->getFactorExtendedFG();
    if (factor > math::DBL_EQL_EPS)
    {
      m_cmdZoneLimit.m_velMax /= factor;
      m_cmdZoneLimit.m_accMax /= factor;
      m_cmdZoneLimit.m_decMax /= factor;
      m_cmdZoneLimit.m_jrkAccMax /= factor;
      m_cmdZoneLimit.m_jrkDecMax /= factor;
    }
    else
    {
      m_cmdZoneLimit.m_velMax = ipo::STD_MAX_PATH_VELOCITY_VAL;
      m_cmdZoneLimit.m_accMax = ipo::STD_MAX_PATH_ACCELERATION_VAL;
      m_cmdZoneLimit.m_decMax = ipo::STD_MAX_PATH_ACCELERATION_VAL;
      m_cmdZoneLimit.m_jrkAccMax = ipo::STD_MAX_JERK_VAL;
      m_cmdZoneLimit.m_jrkDecMax = ipo::STD_MAX_JERK_VAL;
    }
  }


  // check the dynamic limits for an orientation part
  // See https://inside-docupedia.bosch.com/confluence/display/EDCA/2.+Dynamic+Limits+for+Orientation for details.

  bool flagOriMove {};
  m_iPathGeoPtr->get()->getFlagOriMove(flagOriMove);
  if (flagOriMove)
  {
    // we have an orientation movement at the current command
    double rotToLinFactor = m_iobjPtr->get()->toIObjKin()->getKinCfg()->getRot2LinConversionFactor();
    double oriVelMax = m_iobjPtr->get()->toIObjKin()->getKinCfg()->getOriLimVel();
    double wayOriMax {};
    m_iPathGeoPtr->get()->getGeoOriPathLength(wayOriMax);
    double velMax = oriVelMax * rotToLinFactor / (wayOriMax / m_cmdIpoLength);
    //use the calculated maximum velocity limit when it's lower than the commanded dynamics velocity limit
    if (m_cmdZoneLimit.m_velMax > velMax)
    {
      m_cmdZoneLimit.m_velMax = velMax;
    }
  }

  double pathStartVel {};
  if (m_cmdTransLim)
  {
    pathStartVel = m_cmdTransLim->get().m_velLimitStart;
  }
  if (m_reqPathVelStart)
  {
    pathStartVel = m_reqPathVelStart->get();
  }

  motion::core::ipo::Zone zone;
  zone.m_cmdLimits = m_cmdZoneLimit;
  zone.m_effectiveLimits = ::motion::core::ipo::ZoneEffLimits(m_cmdZoneLimit, 0.0, m_cmdIpoLength);
  m_zoneMgr.init(m_cmdPtr->get()->getFrame(),zone);

  const double accRadialLim = m_accRadialLim ? m_accRadialLim->get() : 0.0;
  // the radial acceleration limit is only effective with a geometry read interface (see PathConstrains::getVelMaxFromAccRadial())
  const bool accRadialActive = (accRadialLim >= ipo::STD_IPO_EPS_ACC) && m_geoReadPtr;

  if (!m_suppressRawIpoACS.get() || accRadialActive) // skip this part when we not want to split the cmd into multiple zones.
  {
    auto dia = m_iobjPtr->get()->getDiagnosis();

    m_rawIpo.init(&m_zoneMgr, calcAxesPos, m_kinAxsCfg->get(), m_kinAxsCfgLim->get(), m_cmdAxsDynFact ? &m_cmdAxsDynFact->get() : nullptr, m_cmdZoneLimit,
                  accRadialLim, m_suppressRawIpoACS.get(), m_cmdIpoLength,
                  m_iobjPtr->get()->getCycleTime(), dia, pathStartVel, (m_cmdTransLim) ? m_cmdTransLim->get().m_velLimitEnd : 0.0,
                  &m_kinCfg->get()->getKVPairMap(), m_geoReadPtr ? m_geoReadPtr->get() : nullptr);

    auto cmdFrame = m_cmdPtr ? m_cmdPtr->get()->getFrame() : nullptr;
    MOTION_CORE_TRACE_MESSAGE("Cmd %" PRIu64 ": RawIpoIVAJ start; IpoLength %0.6g m; pathStartVel %0.3e m/s", cmdFrame ? cmdFrame->getId() : 0, m_cmdIpoLength, pathStartVel);
    if (!m_rawIpo.createZones())
    {
      if (dia->getMainDiagCode() != 0)
      {
        // rest of diagnosis have been set internally
        dia->setCmdSourceInfo(cmdFrame->getSourceInfo());
      }
      else
      {
        // fallback in case of unexpected error without diagnosis
        dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_RAW_IPO, DETAILED_DIAG_RAW_IPO_CREATE_ZONES_ERR, cmdFrame->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "createZones() returns error");
      }
      return JobResult::ERR_NOK;  // diagnosis is sent from the command, when the preparation JobList fails
    }
  }
  else
  {
    // Set the add limits from the effective limits, which are normally set from KinAxsCfg. Because, we have no relation between the axis and the kin.
    ipo::Zone* zonePtr = m_zoneMgr.getFirstZoneOfCmd();
    zonePtr->m_effectiveLimits.m_addLimits.m_decMaxAxsCfg = zonePtr->m_effectiveLimits.m_decMax;
    zonePtr->m_effectiveLimits.m_addLimits.m_decMaxAxsLim = zonePtr->m_effectiveLimits.m_decMax;
    zonePtr->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsCfg = zonePtr->m_effectiveLimits.m_jrkDecMax;
    zonePtr->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsLim = zonePtr->m_effectiveLimits.m_jrkDecMax;
    zonePtr->m_phaseEndCond.m_addData.m_cmdTransitionVelMax = (m_cmdTransLim) ? m_cmdTransLim->get().m_velLimitEnd : 0.0;

  }


  // Determined dynamic path limits of first zone for register output.
  getMinDynLimitsOverAllZones(m_dynLimMinOverAllZones);
  getDynLimitsAtVelMaxZone(m_dynLimAtVelMaxZone.getRef());

  // Determined additional path limits for dec and jerkDec of first zone for register output.
  m_addLimits.getRef().m_decMaxAxsCfg = m_zoneMgr.getFirstZoneOfCmd()->m_effectiveLimits.m_addLimits.m_decMaxAxsCfg;
  m_addLimits.getRef().m_decMaxAxsLim = m_zoneMgr.getFirstZoneOfCmd()->m_effectiveLimits.m_addLimits.m_decMaxAxsLim;
  m_addLimits.getRef().m_jrkDecMaxAxsCfg = m_zoneMgr.getFirstZoneOfCmd()->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsCfg;
  m_addLimits.getRef().m_jrkDecMaxAxsLim = m_zoneMgr.getFirstZoneOfCmd()->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsLim;

  return JobResult::STS_OK;
}

void JobObjKinIVAJ::getMinDynLimitsOverAllZones(motion::core::cmd::DynamicLimitsT& res)
{
  res.m_vel    = ipo::STD_MAX_PATH_VELOCITY_VAL;
  res.m_acc    = ipo::STD_MAX_PATH_ACCELERATION_VAL;
  res.m_dec    = ipo::STD_MAX_PATH_ACCELERATION_VAL;
  res.m_jrkAcc = ipo::STD_MAX_JERK_VAL;
  res.m_jrkDec = ipo::STD_MAX_JERK_VAL;

  const ipo::Zone* const lastZone = m_zoneMgr.getLastZoneOfCmd();
  for (const ipo::Zone* zone = m_zoneMgr.getFirstZoneOfCmd(); zone != nullptr; zone = (zone == lastZone) ? nullptr : m_zoneMgr.getNextZone(zone))
  {
    res.m_vel    = std::min(res.m_vel,    zone->m_effectiveLimits.m_velMax);
    res.m_acc    = std::min(res.m_acc,    zone->m_effectiveLimits.m_accMax);
    res.m_dec    = std::min(res.m_dec,    zone->m_effectiveLimits.m_decMax);
    res.m_jrkAcc = std::min(res.m_jrkAcc, zone->m_effectiveLimits.m_jrkAccMax);
    res.m_jrkDec = std::min(res.m_jrkDec, zone->m_effectiveLimits.m_jrkDecMax);
  }
}

void JobObjKinIVAJ::getDynLimitsAtVelMaxZone(motion::core::cmd::DynamicLimitsT& res)
{
  res.m_vel = 0.0;

  const ipo::Zone* const lastZone = m_zoneMgr.getLastZoneOfCmd();
  bool hasZone = false;
  for (const ipo::Zone* zone = m_zoneMgr.getFirstZoneOfCmd(); zone != nullptr; zone = (zone == lastZone) ? nullptr : m_zoneMgr.getNextZone(zone))
  {
    hasZone = true;
    if (zone->m_effectiveLimits.m_velMax > res.m_vel)
    {
      res.m_vel = zone->m_effectiveLimits.m_velMax;
      res.m_acc = zone->m_effectiveLimits.m_accMax;
      res.m_dec = zone->m_effectiveLimits.m_decMax;
      res.m_jrkAcc = zone->m_effectiveLimits.m_jrkAccMax;
      res.m_jrkDec = zone->m_effectiveLimits.m_jrkDecMax;
    }
  }

  if (!hasZone)
  {
    // fallback with the commanded limits, so that we get meaningful values even if no zone exists
    res.m_vel = m_cmdZoneLimit.m_velMax;
    res.m_acc = m_cmdZoneLimit.m_accMax;
    res.m_dec = m_cmdZoneLimit.m_decMax;
    res.m_jrkAcc = m_cmdZoneLimit.m_jrkAccMax;
    res.m_jrkDec = m_cmdZoneLimit.m_jrkDecMax;
  }
}

void JobObjKinIVAJ::initVajForSingleBlock(double remainingWay)
{
  m_ipoVAJSingleStep->setCmdMaxVelocity(m_dynLimMinOverAllZones.m_vel);
  m_ipoVAJSingleStep->setActCmdVelocity(m_dynLimMinOverAllZones.m_vel);
  m_ipoVAJSingleStep->setCmdMaxAcceleration(m_dynLimMinOverAllZones.m_acc);
  m_vajBaseMaxAcc = m_dynLimMinOverAllZones.m_acc;  // store unscaled ceiling for runtime override-scaling
  m_ipoVAJSingleStep->setCmdMaxDeceleration(m_dynLimMinOverAllZones.m_dec);
  m_ipoVAJSingleStep->setCmdMaxJerkAcc(m_dynLimMinOverAllZones.m_jrkAcc);
  m_ipoVAJSingleStep->setCmdMaxJerkDec(m_dynLimMinOverAllZones.m_jrkDec);
  m_ipoVAJSingleStep->setStartVelocity(0.0);
  m_ipoVAJSingleStep->setStartAcceleration(0.0);
  m_ipoVAJSingleStep->setEndVelocity(0.0);
  m_ipoVAJSingleStep->setEndAcceleration(0.0);
  m_ipoVAJSingleStep->setTargetIpoDistance(remainingWay);
}

JobResult JobObjKinIVAJ::ivajPrepareJob()
{
  // don't do anything here, if we have no motion at all
  if (m_noMotion)
  {
    return JobResult::STS_OK;
  }

  // Note: Here we have to ensure, that enough commands are prepared to the right level, that be can do a look ahead.

  m_ipoIVAJ->toIVAJ()->setZoneManager(&m_zoneMgr);

  auto prevZone = m_zoneMgr.getPrevZone(m_zoneMgr.getFirstZoneOfCmd());
  m_ipoIVAJ->setStartVelocity(prevZone ? prevZone->m_phaseEndCond.m_addData.m_cmdTransitionVelMax : 0.0);
  m_ipoIVAJ->setEndVelocity(m_zoneMgr.getLastZoneOfCmd()->m_phaseEndCond.m_addData.m_cmdTransitionVelMax);

  const ::motion::core::cmd::DynamicLimitsT dynLimitsLoc = m_cmdDynamicLimits->get();
  m_ipoIVAJ->setActCmdVelocity(dynLimitsLoc.m_vel);   // preparation with 100% override
  m_ipoIVAJ->setCmdMaxVelocity(dynLimitsLoc.m_vel);   // preparation with 100% override
  m_ipoIVAJ->setCmdMaxAcceleration(dynLimitsLoc.m_acc);
  m_ipoIVAJ->setCmdMaxDeceleration(dynLimitsLoc.m_dec);
  //use default value when no jerk is commanded.
  (fabs(dynLimitsLoc.m_jrkAcc) < motion::core::ipo::STD_JERK_EPS) ? m_ipoIVAJ->setCmdMaxJerkAcc(motion::core::ipo::STD_MAX_JERK_VAL) : m_ipoIVAJ->setCmdMaxJerkAcc(dynLimitsLoc.m_jrkAcc);
  (fabs(dynLimitsLoc.m_jrkDec) < motion::core::ipo::STD_JERK_EPS) ? m_ipoIVAJ->setCmdMaxJerkDec(motion::core::ipo::STD_MAX_JERK_VAL) : m_ipoIVAJ->setCmdMaxJerkDec(dynLimitsLoc.m_jrkDec);

  m_ipoIVAJ->setTargetIpoDistance(m_cmdIpoLength);

  m_ipoTime.set(0.0);
  auto ipoRes = m_ipoIVAJ->prepare();
  if (ipo::ipoStatusFailed(ipoRes))
  {
    m_iobjPtr->get()->getDiagnosis()->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ, DETAILED_DIAG_IPO_PREPARATION_ERR, m_cmdPtr->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "prepare() returns with result: %d", ipoRes);
    return job::JobResult::ERR_NOK;
  }
  m_dTMinIpoMoveCmd.set(m_ipoIVAJ->toIVAJ()->getTotalTimeMin());
  return JobResult::STS_OK;
}

JobResult JobObjKinIVAJ::ivajPhaseEndCondJob()
{
  // don't do anything here, if we have no motion at all
  if (m_noMotion)
  {
    return JobResult::STS_OK;
  }
  // first trigger a lookAhead to be sure that all data (limit trajectory) is present
  job::ILookAhead* lookAhead = m_iobjPtr->get()->getLookAhead();
  // re init, because the look ahead is located in the motion object and may be used by other commands
  if (lookAhead)
  {
    lookAhead->init(m_cmdPtr->get());

    // require the next command
    std::vector<IJobDataHandler*> jdhNext;
    jdhNext.reserve(LOOK_AHEAD_NUM);
    auto res = lookAhead->requireAndGetData(jdhNext, LOOK_AHEAD_NUM);
    if (!jobStatusIsLookAheadFailed(res) && (job::JobResult::STS_OK != res))
    {
      // we did not get the next command AND
      // the own command is not the last command in buffer AND
      // we there is no WAIT_PREPARE command
      if (jobStatusIsReturnAfterSucessfulLookAhead(res))
      {
        // we require more look ahead
        return res;
      }

      // some other error code
      MOTION_CORE_TRACE_ERROR("Error 0x%x from LookAhead", static_cast<std::uint32_t>(res));
      return res;
    }
  }

  m_ipoIVAJ->toIVAJ()->setZoneManager(&m_zoneMgr);

  auto ipoRes = m_ipoIVAJ->toIVAJ()->calcPhaseEndCond();
  if (ipo::ipoStatusFailed(ipoRes))
  {
    m_iobjPtr->get()->getDiagnosis()->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ, DETAILED_DIAG_IPO_PREPARATION_ERR, m_cmdPtr->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "calcPhaseEndCond() returns with result: %d", ipoRes);
    return job::JobResult::ERR_NOK;
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinIVAJ::ivajExecutionJob()
{
  if (m_noMotion) [[unlikely]]
  {
    return ivajExecutionJobNoMotion();
  }

  const motion::core::data::CEMState currentCemState = m_iobjPtr->get()->getObjData().getCEMData().getStateMachine().getState();
  const bool currentIsSingle = (currentCemState == motion::core::data::CEMState::CEM_SINGLE || currentCemState == motion::core::data::CEMState::CEM_AUTOMATIC_PRESELECTED);

  JobResult cemRes = handleCemStateChange(currentCemState, currentIsSingle);
  if (jobStatusFailed(cemRes)) [[unlikely]]
  {
    return cemRes;
  }

  JobResult ipoRes;
  if (currentIsSingle) [[unlikely]]
  {
    ipoRes = vajExecutionJobSingleStep();
  }
  else
  {
    ipoRes = ivajExecutionJobAutomatic();
  }
  if (jobStatusFailed(ipoRes)) [[unlikely]]
  {
    return ipoRes;
  }

  // Always write additional IPO data.
  const double currentTime = m_ipoTime.getRef();
  motion::core::data::IpoKinAdditionalDataT additionalData {};
  additionalData.m_distFromStart = m_ipoLength.getRef();
  additionalData.m_distToTarget  = std::max(0.0, m_cmdIpoLength - additionalData.m_distFromStart);
  additionalData.m_timeFromStart = currentTime;
  // ToDo: totalTime is not yet calculated from IVAJ => m_timeToTarget = 0.0
  additionalData.m_timeToTarget  = std::max(0.0, m_ipoIVAJ->getTotalTime() - currentTime);
  m_kinData->get()->setIpoAdditionalData(additionalData);

  return ipoRes;
}

JobResult JobObjKinIVAJ::handleCemStateChange(motion::core::data::CEMState currentCemState, bool currentIsSingle)
{
  // Fast-lane: staying in Automatic mode
  if (!currentIsSingle && m_cemState == currentCemState) [[likely]]
  {
    return JobResult::STS_OK;
  }

  // Initialize the tracked CEM state on the first execution cycle
  if (!m_cemStateInitialized)
  {
    m_cemState = currentCemState;
    m_cemStateInitialized = true;
    if (currentIsSingle)
    {
      // Command started in SingleStep mode — initialize VAJ now (lazy: only done when actually needed).
      initVajForSingleBlock(m_cmdIpoLength);
      auto vajPrepRes = m_ipoVAJSingleStep->prepare();
      if (ipo::ipoStatusFailed(vajPrepRes))
      {
        m_iobjPtr->get()->getDiagnosis()->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ, DETAILED_DIAG_IPO_PREPARATION_ERR,
          m_cmdPtr->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
          "VAJ prepare() for SingleBlock (cmd start in SingleStep) returns with result: %d", vajPrepRes);
        return job::JobResult::ERR_NOK;
      }
      // mark that base time/length must be stored on first call.
      m_vajBaseSet = false;
    }
  }

  if (m_cemState != currentCemState)
  {
    const bool previousWasSingle = (m_cemState == motion::core::data::CEMState::CEM_SINGLE || m_cemState == motion::core::data::CEMState::CEM_AUTOMATIC_PRESELECTED);
    if (!previousWasSingle && currentIsSingle)
    {
      // --- Changed from Automatic to SingleStep ---
      // Re-initialize VAJ with the remaining way.
      double remainingWay = std::max(0.0, m_cmdIpoLength - m_ipoLength.getRef());
      initVajForSingleBlock(remainingWay);
      auto vajPrepRes = m_ipoVAJSingleStep->prepare();
      if (ipo::ipoStatusFailed(vajPrepRes))
      {
        m_iobjPtr->get()->getDiagnosis()->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ, DETAILED_DIAG_IPO_PREPARATION_ERR,
          m_cmdPtr->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
          "VAJ prepare() for SingleBlock returns with result: %d", vajPrepRes);
        return job::JobResult::ERR_NOK;
      }
      // Mark that base time/length must be stored on the first vajExecutionJobSingleStep() call.
      m_vajBaseSet = false;

      auto cmdFrame = m_cmdPtr ? m_cmdPtr->get()->getFrame() : nullptr;
      MOTION_CORE_TRACE_MESSAGE("Cmd %" PRIu64 ": CEM changed Automatic->SingleStep at REST; remainingWay=%0.6g m. VAJ re-initialized.",
        cmdFrame ? cmdFrame->getId() : 0, remainingWay);
    }
    else if (previousWasSingle && !currentIsSingle)
    {
      // --- Changed from SingleStep to Automatic ---
      // Switch is only allowed at rest -> ipovel~0. However ipovel still can be in order of 1e-8
      // That is why using the live values here avoids a tiny velocity/acceleration discontinuity at the switch point.
      m_ipoIVAJ->toIVAJ()->setStartData(m_ipoLength.getRef(), m_ipoKinVel.getRef(), m_ipoKinAcc.getRef());
      auto cmdFrame = m_cmdPtr ? m_cmdPtr->get()->getFrame() : nullptr;
      MOTION_CORE_TRACE_MESSAGE("Cmd %" PRIu64 ": CEM changed SingleStep->Automatic. Resuming IVAJ from way=%0.6g m, vel=%0.6g m/s, acc=%0.6g m/s².", cmdFrame ? cmdFrame->getId() : 0, m_ipoLength.getRef(), m_ipoKinVel.getRef(), m_ipoKinAcc.getRef());
    }
    m_cemState = currentCemState;
  }

  return JobResult::STS_OK;
}

JobResult JobObjKinIVAJ::ivajExecutionJobAutomatic()
{
  m_ipoIVAJ->setActCmdVelocity(getActCommandVelocity());
  m_ipoIVAJ->setCmdMaxAcceleration(m_cmdDynamicLimits->get().m_acc * m_accOvr->getActiveOverrideValue());

  if (m_firstExecutionCall)
  {
    // initialize the ipo IVAJ with the current data of the kinematics
    const auto& ipoData = m_kinData->get()->getIpoData();
    double velStart = ipoData.m_vel;
    double accStart = ipoData.m_acc;

    if (!m_cmdTransLim || (fabs(m_cmdTransLim->get().m_velLimitStart) < ipo::STD_STAND_STILL_VEL))
    {
      // start from standstill when no continuous motion or transition velocity is zero
      velStart = m_reqPathVelStart ? std::max(0.0,m_reqPathVelStart->get()) : 0.0; // avoiding negative vel potentially comming from non buffered logic
      accStart = 0.0;
      if (m_reqPathVelStart)
      {
        MOTION_CORE_TRACE_MESSAGE("used vel to init ivaj velStart = %.13e ; determined vel from non buffered logic m_reqPathVelStart = %.13e", velStart, m_reqPathVelStart->get());
      }
    }
    m_ipoIVAJ->toIVAJ()->setStartData(0.0, velStart, accStart);
    m_firstExecutionCall = false;
  }

  double remainingCycleTime = m_iobjPtr->get()->getRemainingCycleTime();
  m_ipoTime.getRef() += remainingCycleTime;
  auto ipoRes = m_ipoIVAJ->toIVAJ()->executeIncr(remainingCycleTime, m_ipoLength.getRef(), m_ipoKinVel.getRef(), m_ipoKinAcc.getRef(), m_ipoKinJrk.getRef(), m_kinData->get()->getIVAJBrakeLimit(ipo::IVAJBrakeLimitSelector::COUNT));
  if (ipo::ipoStatusFailed(ipoRes))
  {
    m_iobjPtr->get()->getDiagnosis()->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ, DETAILED_DIAG_IPO_EXECUTION_ERR, m_cmdPtr->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "executeIncr() returns with result: %d", ipoRes );
    return job::JobResult::ERR_NOK;
  }
  m_iobjPtr->get()->setRemainingCycleTime(remainingCycleTime);

  return (ipoRes == ipo::IpoResult::STS_DONE) ? JobResult::STS_CMD_FINISHED : JobResult::STS_OK;
}

JobResult JobObjKinIVAJ::vajExecutionJobSingleStep()
{
  m_firstExecutionCall = false;  // prevent re-init of IVAJ if mode switches back to Automatic

  // Store the base time and path position on the first call of each single-step segment.
  if (!m_vajBaseSet)
  {
    m_vajBaseTime   = m_ipoTime.get();
    m_vajBaseLength = m_ipoLength.get();
    m_vajPrvCmdVel  = -1.0;  // force replan on first cycle (sentinel, mirrors calculateLength() m_prvCmdVel)
    m_vajPrvCmdAcc  = -1.0;  // force replan on first cycle (sentinel, mirrors calculateLength() m_prvCmdAcc)
    m_vajBaseSet    = true;
  }

  // Compute the override-scaled command velocity and acceleration (same as before).
  const double actCmdVel = getVelOverrideFactor() * m_ipoVAJSingleStep->getCmdMaxVelocity();

  const double actCmdAcc = m_accOvr->getActiveOverrideValue() * m_vajBaseMaxAcc;

  // --- Online replan on velocity or acceleration change (mirrors JobObjIpoKin::calculateLength()) ---
  // Whenever actCmdVel or actCmdAcc changes vs. the previous cycle we:
  //   1. Hot-start the VAJ from the current live kinematic state (vel, acc).
  //   2. Set the remaining distance as the new target.
  //   3. Call activateRecalculation() + m_ipoVAJSingleStep->prepare() to recompute the profile.
  //   4. Reset the time base so execute() starts from t=0 of the new profile.
  // This makes the VAJ behave like the IVAJ's executeIncr(): both vel and acc overrides
  // are applied online every cycle that either limit changes.
  if (fabs(actCmdVel - m_vajPrvCmdVel) > ipo::STD_IPO_EPS || fabs(actCmdAcc - m_vajPrvCmdAcc) > ipo::STD_IPO_EPS)
  {
    const double remainingWay = m_cmdIpoLength - m_ipoLength.getRef();
    if (remainingWay > ipo::STD_IPO_EPS)
    {
      m_ipoVAJSingleStep->setActCmdVelocity(actCmdVel);
      m_ipoVAJSingleStep->setCmdMaxAcceleration(actCmdAcc);
      m_ipoVAJSingleStep->setStartVelocity(m_ipoKinVel.getRef());     // hot-start from live output
      m_ipoVAJSingleStep->setStartAcceleration(m_ipoKinAcc.getRef()); // hot-start from live output
      m_ipoVAJSingleStep->setTargetIpoDistance(remainingWay);
      m_ipoVAJSingleStep->activateRecalculation();
      auto vajPrepRes = m_ipoVAJSingleStep->prepare();
      if (!ipo::ipoStatusFailed(vajPrepRes))
      {
        // Commit the new base; execute() will be evaluated from t=0 of the new profile.
        m_vajBaseLength = m_ipoLength.get();
        m_vajBaseTime   = m_ipoTime.get();
      }
      // If prepare() fails we continue with the existing profile; velocity will converge
      // naturally as the trajectory unfolds.
    }
    m_vajPrvCmdVel = actCmdVel;
    m_vajPrvCmdAcc = actCmdAcc;
  }

  double remainingCycleTime = m_iobjPtr->get()->getRemainingCycleTime();
  m_ipoTime.getRef()        += remainingCycleTime;
  double vajPos {}, vajVel {}, vajAcc {}, vajJrk {};
  auto ipoRes = m_ipoVAJSingleStep->execute(m_ipoTime.getRef() - m_vajBaseTime, &vajPos, &vajVel, &vajAcc, &vajJrk);
  if (ipo::ipoStatusFailed(ipoRes))
  {
    m_iobjPtr->get()->getDiagnosis()->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ, DETAILED_DIAG_IPO_EXECUTION_ERR, m_cmdPtr->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "VAJ execute() (SingleBlock) returns with result: %d", ipoRes);
    return job::JobResult::ERR_NOK;
  }

  // VAJ position is relative to baseLength of the most recent replan segment.
  m_ipoLength.set(m_vajBaseLength + vajPos);
  m_ipoKinVel.set(vajVel);
  m_ipoKinAcc.set(vajAcc);
  m_ipoKinJrk.set(vajJrk);
  m_iobjPtr->get()->setRemainingCycleTime(remainingCycleTime);

  const bool ipoFinished = (m_ipoLength.getRef() >= m_cmdIpoLength - motion::core::math::DBL_EQL_EPS);
  if (ipoFinished)
  {
    // Hard-clamp kinematics to standstill once the VAJ profile is done, mirroring
    m_ipoLength.set(m_cmdIpoLength);
    m_ipoKinVel.set(0.0);
    m_ipoKinAcc.set(0.0);
    m_ipoKinJrk.set(0.0);
    return JobResult::STS_CMD_FINISHED;
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinIVAJ::ivajExecutionJobNoMotion()
{
  m_ipoLength.set(m_cmdIpoLength);
  m_ipoKinVel.set(0.0);
  m_ipoKinAcc.set(0.0);
  m_ipoKinJrk.set(0.0);
  double remainingCycleTime = m_iobjPtr->get()->getRemainingCycleTime();
  m_iobjPtr->get()->setRemainingCycleTime(0.0);
  m_ipoTime.set(remainingCycleTime);

  motion::core::data::IpoKinAdditionalDataT additionalData {m_cmdIpoLength, 0.0, remainingCycleTime, 0.0};
  m_kinData->get()->setIpoAdditionalData(additionalData);

  return JobResult::STS_CMD_FINISHED;
}

JobResult JobObjKinIVAJ::calcAxesPosForRawIpo(double way, ::motion::core::cmd::KinPose& kinPos, std::optional<motion::core::cmd::PoseT>& poseMCS)
{
  double ipoLength {};
  job::JobResult jobRes = m_iPathGeoPtr->get()->getGeoIpoLength(ipoLength);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  jobRes = GeoJobListHelper::callGeoJobList(way, ipoLength, m_cmdPtr->get()->toIKinCmd(), poseMCS);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  kinPos = m_geoIpoPos->get();
  return JobResult::STS_OK;
}

double JobObjKinIVAJ::getVelOverrideFactor() const
{
  // A recursively called pre corner command (blending) must not be stopped by the belt sync start condition of the post corner command.
  const bool isRecursivePreCmd = m_isBlendingPreCmd && m_isBlendingPreCmd->get() && m_cmdPtr->get()->isRecursiveCall();
  if (isRecursivePreCmd)
  {
    return m_velOvr->getActiveOverrideValueExcludingStopCondition(motion::core::data::KinVelStopCondition::BELT_SYNC_WAIT_FOR_START);
  }
  return m_velOvr->getActiveOverrideValue();
}

double JobObjKinIVAJ::getActCommandVelocity()
{
  // Calculate the actual command velocity
  double velFactor = getVelOverrideFactor();
  double velActCmd = velFactor * m_cmdDynamicLimits->get().m_vel;

  // Consider drive SLS mode and limit path velocity if necessary.
  DriveSafetyOperationMode safeOpMode {m_kinData->get()->getDriveSLSOperationMode()};
  if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED)
  {
    velActCmd = std::min(velActCmd, m_velKinDriveSLSJD->get());
  }
  else if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_HOLD)
  {
    velActCmd = 0.0;
  }

  return velActCmd;
}
