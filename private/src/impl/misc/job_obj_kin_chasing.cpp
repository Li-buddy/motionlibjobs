/// @file
///
/// @brief This file is part of the motion library and implement the chasing ipo logic for the job object for the kinematics non buffered commands.
/// 
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/SIGaYw">https://inside-docupedia.bosch.com/confluence/x/SIGaYw</a>
///
/// SPDX-FileCopyrightText: Copyright (c) 2021-2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <cmath>
#include <algorithm>
#include <cstring>

#include "job_obj_kin_chasing.h"
#include "ipo/ipo_kin_async.h"
#include "ipo/ipo_kin_async_safe_area.h"

#include "motion/math/common/position.h"
#include "motion/math/common/collision_avoidance.h"

#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/ext_dep_mgr.h"

#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"

#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_axs_cfg.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/internal/i_obj_master.h"
#include "motion/core/internal/i_object_manager.h"

#include "motion/common/debug_trace.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/base/utility/dynamic_limits_helper.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::ipo;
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

JobResult JobObjKinChasing::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->initKinAxsDataJob(); }, "JobObjKinChasing::initKinAxsDataJob()", SectionNameList::g_initPrep.getID());
    jobList->addJob([self = this]() { return self->calcAdditionalSafeZoneLinesJob(); }, "JobObjKinChasing::calcAdditionalSafeZoneLinesJob()", SectionNameList::g_safeZoneMod.getID());
    break;

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    jobList->addJob([self = this]() { return self->getKinAxesStateJob(); }, "JobObjKinChasing::getKinAxesStateJob()", SectionNameList::g_preExec.getID() );
    jobList->addJob([self = this]() { return self->calculateChasingStateJob(); }, "JobObjKinChasing::calculateChasingStateJob()", SectionNameList::g_execPostProcess.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    result = JobResult::ERR_JOBLIST_IS_EMPTY;
    break;

  default:
    result = JobResult::ERR_JOB_NOT_FOUND;
    break;
  }

  return result;
}

JobResult JobObjKinChasing::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;

  // written in execution jobs
  result.push_back(IpoKinPos::registerPublish(handler, &SectionNameList::g_execPostProcess, "JobObjKinChasing::calculateChasingStateJob()", &m_outIpoPos));

  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : JobResult::STS_OK;
}

JobResult JobObjKinChasing::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  const IObjPtr* iObjPtr {};
  const ICmdPtr* iCmd {};
  const ObjKinData* iKinDataJD {};

  result.push_back(IpoKinPos::registerRead(handler, &SectionNameList::g_execPostProcess, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjBlending::execBlendingJob() second", m_ipoPos));
  result.push_back(cmd::CmdKinPosition::registerRead(handler, &SectionNameList::g_posACSReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinChasing::calcAdditionalSafeZoneLinesJob()", m_cmdEndPosACS));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_getAbsEndPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinChasing::setCmdEndPosACS()", m_kinAxsCfg));
  result.push_back(IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinChasing::prepareJob()", iObjPtr));
  result.push_back(ObjKinData::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinChasing::executionJob()", iKinDataJD));
  result.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinChasing::executionJob()", iCmd));
  // ignore the result, because this JobData is optional (only available, when the safe zone check is active)
  (void)SafeZoneLines::registerReadMutable(handler, &SectionNameList::g_safeZoneMod, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinChasing::calcAdditionalSafeZoneLinesJob()", m_safeZoneLines);


  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    return *badRes;
  }

  m_iObj = iObjPtr->get();
  m_iCmd = iCmd->get();
  m_iKinData = iKinDataJD->get();
  m_velOvr = &m_iKinData->getVelOverrideData();
  m_accOvr = &m_iKinData->getAccOverrideData();
  m_cycleTime = m_iObj->getCycleTime();
  return JobResult::STS_OK;
}

bool motion::core::ipo::JobObjKinChasing::allSyncd() const
{
  return m_allFinished;
}

JobResult JobObjKinChasing::initKinAxsDataJob()
{
  auto master = m_iObj->getMaster();
  auto objMgr = motion::jobs::ExtDepMgr::getInstance()->getObjectManager();
  for (std::uint32_t idx = 0; idx < MAX_AXES_PER_KIN; ++idx)
  {
    if (master->isSlaveAssigned(idx))
    {
      const char* slaveName = master->getSlaveName(idx);
      IObj* axsObj = objMgr->findObject(slaveName, ObjectType::AXIS);
      if (!axsObj)
      {
        MOTION_CORE_TRACE_ERROR("Did not find the axis %s.", slaveName);
        return JobResult::ERR_NOK;
      }
      if (axsObj->toIObjAxs()->getAxsCfg()->getAxisModulo())
      {
        // todo: create a diagnosis error here, modulo axes are not allowed (right now)
        MOTION_CORE_TRACE_ERROR("modulo axes are not allowed (right now). problem with axis %s", slaveName);
        return JobResult::ERR_NOK;
      }

      SingleAxis newIpo;
      newIpo.m_ipo.reset(static_cast<IChasingIpo*>(getIpo(IpoTypeID::IPO_TYPE_ID_CHASING)));
      newIpo.m_data = axsObj->toIObjAxs()->getData();
      newIpo.m_idx = idx;
      m_allIpo.push_back(std::move(newIpo));

      // store DriveSLS data 
      m_velAxsDriveSLS[idx] = axsObj->toIObjAxs()->getAxsCfg()->getLimVelForDriveSLS();
      m_flagDriveSLS[idx] = axsObj->toIObjAxs()->getAxsCfg()->getEnabledForAdaptToDriveSLS();
    }
    else
    {
      // no axis at this index -> set SLS to inactive
      m_velAxsDriveSLS[idx] = 0.0;
      m_flagDriveSLS[idx] = false;
    }
  }

  return JobResult::STS_OK;
}

JobResult JobObjKinChasing::getKinAxesStateJob()
{
  if (m_init)
  {
    return JobResult::STS_OK;
  }

  const auto& axsCfg = m_kinAxsCfg->get().m_axsCfg;
  for (auto& axs : m_allIpo)
  {
    const auto& ipoData = axs.m_data->getIpoData();
    axs.m_lastPos = ipoData.m_pos;
    axs.m_lastVel = ipoData.m_vel;
    axs.m_lastAcc = ipoData.m_acc;

    const auto& limits = axsCfg[axs.m_idx]->getLim();
    axs.m_velMax = std::min(limits.m_velNeg, limits.m_velPos);
    axs.m_accMax = limits.m_acc;
    axs.m_ipo->init(m_cycleTime, ipoData.m_pos, ipoData.m_vel, ipoData.m_acc);
    axs.m_ipo->setCmdMaxVelocity(axs.m_velMax);

    double velAxsIpoEff = getVelAxsIpoEff(axs.m_velMax * m_velOvr->getActiveOverrideValue(), m_velAxsDriveSLS[axs.m_idx], m_flagDriveSLS[axs.m_idx]);
    axs.m_ipo->setActCmdVelocity(velAxsIpoEff);
   
    double jrkAccMax = limits.m_jerkAcc;
    double jrkDecMax = limits.m_jerkDec;
    double decMax = limits.m_dec;

    motion::core::DynamicLimitsHelper::getMeaningfulLimits(jrkAccMax, jrkDecMax, axs.m_accMax, decMax, axs.m_velMax, m_cycleTime);
   
    axs.m_ipo->setCmdMaxAcceleration(axs.m_accMax * m_accOvr->getActiveOverrideValue());
    axs.m_ipo->setCmdMaxDeceleration(decMax);
    axs.m_ipo->setCmdMaxJerkAcc(jrkAccMax);
    axs.m_ipo->setCmdMaxJerkDec(jrkDecMax);
  }
  m_init = true;

  return JobResult::STS_OK;
}

JobResult JobObjKinChasing::calculateChasingStateJob()
{
  m_outIpoPos.set(m_ipoPos->get());
  if (m_allFinished)
  {
    return JobResult::STS_OK;
  }

  m_allFinished = true;
  auto& axsPos = m_outIpoPos.getRef().m_axes;
  for (auto& axs : m_allIpo)
  {
    double newPos = axsPos[axs.m_idx];
    double newVel = (newPos - axs.m_lastPos) / m_cycleTime;
    double newAcc = (m_timeStamp == 0.0) ? 0.0 : (newVel - axs.m_lastVel) / m_cycleTime;
    double newJrk = (m_timeStamp == 0.0) ? 0.0 : (newAcc - axs.m_lastAcc) / m_cycleTime;
    axs.m_lastPos = newPos;
    axs.m_lastVel = newVel;
    axs.m_lastAcc = newAcc;

    axs.m_ipo->setMasterValues(newPos, newVel, newAcc, newJrk);

    double velAxsIpoEff = getVelAxsIpoEff(axs.m_velMax * m_velOvr->getActiveOverrideValue(), m_velAxsDriveSLS[axs.m_idx], m_flagDriveSLS[axs.m_idx]);
    axs.m_ipo->setActCmdVelocity(velAxsIpoEff);

    axs.m_ipo->setCmdMaxAcceleration(axs.m_accMax * m_accOvr->getActiveOverrideValue());

    double dummy;
    auto res = axs.m_ipo->execute(m_timeStamp, &axsPos[axs.m_idx], &dummy, &dummy, &dummy);
    if (ipoStatusFailed(res))
    {
      MOTION_CORE_TRACE_ERROR("chasing interpolator failed with result 0x0%x", static_cast<std::uint32_t>(res));
      return JobResult::ERR_NOK;
    }
    if (res != IpoResult::STS_DONE)
    {
      m_allFinished = false;
    }
  }
  m_timeStamp += m_cycleTime;

  // prevent a command DONE until the chasing ipo finished
  return m_allFinished ? JobResult::STS_OK : JobResult::STS_DONT_SWITCH_DONT_FINISH;
}

JobResult JobObjKinChasing::calcAdditionalSafeZoneLinesJob()
{
  if (!m_safeZoneLines)
  {
    return JobResult::STS_OK;
  }
  // get the start position in PCS
  cmd::KinPose startPos;
  memcpy(startPos.m_axes, m_iObj->toIObjKin()->getData()->getIpoPos(), sizeof(double) * MAX_AXES_PER_KIN);
  cmd::KinPose startPosPCS;
  auto res = m_iCmd->toIKinCmd()->runFwdTrafoJobList(startPos, startPosPCS);
  if (job::jobStatusFailed(res))
  {
    auto dia = m_iObj->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                    (res == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_iCmd->getFrame()->getSourceInfo(),
                    __FILE__, __FUNCTION__, __LINE__);
    return res;
  }

  // get the braking position with a few percent overhead and transform into PCS
  cmd::KinPose brakePos = startPos;
  getBrakePos(brakePos, 1.3);     // use the brake distance + 30%
  cmd::KinPose brakePosPCS;
  res = m_iCmd->toIKinCmd()->runFwdTrafoJobList(brakePos, brakePosPCS);
  if (job::jobStatusFailed(res))
  {
    auto dia = m_iObj->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                    (res == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_iCmd->getFrame()->getSourceInfo(),
                    __FILE__, __FUNCTION__, __LINE__);
    return res;
  }

  // get the absolute end position and transform into PCS
  cmd::KinPose endPosPCS;
  res = m_iCmd->toIKinCmd()->runFwdTrafoJobList(m_cmdEndPosACS->get(), endPosPCS);
  if (job::jobStatusFailed(res))
  {
    auto dia = m_iObj->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                    (res == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_iCmd->getFrame()->getSourceInfo(),
                    __FILE__, __FUNCTION__, __LINE__);
    return res;
  }

  auto& lines = m_safeZoneLines->getRef().m_lines;
  // now add a line to the safe zone check from current ipo pos to brakePos
  lines.push_back({startPosPCS, brakePosPCS});
  // and a line from brakePos to the target position
  lines.push_back({brakePosPCS, endPosPCS});


  // use the async ipo to calculate intermediate points for safe area monitoring
  ipo::IpoKinAsync ipoAsync;
  if (ipo::ipoStatusFailed(ipoAsync.init(brakePos.m_axes, m_cmdEndPosACS->get().m_axes, m_kinAxsCfg->get().m_axsCfg, {1, 1, 1, 1, 1}, m_iObj->getDiagnosis(), m_iObj->getCycleTime())))
  {
    // diagnosis details are filled inside ipoAsync.init()
    return JobResult::ERR_MATH;
  }

  res = IpoKinAsyncSafeArea::calcAdditionalSafeZoneLines(m_iCmd->toIKinCmd(), brakePosPCS, endPosPCS, ipoAsync, lines, m_iObj->getDiagnosis());
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Can't calculate additional safe area monitoring lines");
    return res;
  }

  return JobResult::STS_OK;
}

void JobObjKinChasing::getBrakePos(cmd::KinPose& brakePos, double distFactor)
{
  const auto& axsCfg = m_kinAxsCfg->get().m_axsCfg;
  for (auto& axs : m_allIpo)
  {
    const auto& ipoData = axs.m_data->getIpoData();
    const auto& limits = axsCfg[axs.m_idx]->getLim();
    double dist = CollisionAvoidance::getBrakingDistance(ipoData.m_vel, ipoData.m_acc, limits.m_dec, limits.m_jerkDec);
    brakePos.m_axes[axs.m_idx] += dist * distFactor;
  }
}

double JobObjKinChasing::getVelAxsIpoEff(double velActCmd, double velAxsDriveSLS, bool flagAxsDriveSLS) const
{

  double velAxsIpoEff {velActCmd};

  if (flagAxsDriveSLS)
  {
    DriveSafetyOperationMode safeOpMode {m_iKinData->getDriveSLSOperationMode()};
    if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED)
    {
      velAxsIpoEff = std::min(velActCmd, velAxsDriveSLS);
    }
    else if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_HOLD)
    {
      velAxsIpoEff = 0.0;
    }
  }

  return velAxsIpoEff;
}
