/// @file
///
/// @brief This file is part of the motion library and implements a job object for
/// the axis torque interpolator (torque operation mode is required) when torque cmd is active
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_ipo_axs_trq.h"
#include <cmath>
#include <algorithm> // std::max, std::min
#include <format>

//#include "motion/base/modulo/modulo.h"

#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_job_datahandler.h"

#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_axs_cmd.h"
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/interface/i_cmd_frame.h"

#include "motion/core/extension/i_axs_data.h"
#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_axs_cfg.h"

#include "motion/math/interface/i_ipo.h"
#include "motion/base/interface/unit_helper.h"

#include "motion/common/interface/i_dia.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::ipo;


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

JobObjIpoAxsTrq::~JobObjIpoAxsTrq()
{
  m_ipo.reset();
}

motion::core::job::JobResult JobObjIpoAxsTrq::addJobsToJoblist(motion::core::job::IJobList* jobList, motion::core::job::JobListTypes jobListType)
{
  if (!jobList)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    return jobList->addJob([self = this]() { return self->preexecute(); }, "JobObjIpoAxsTrq::preexecute()", job::SectionNameList::g_preExec.getID() );

  case job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    return jobList->addJob([self = this]() { return self->execute(); }, "JobObjIpoAxsTrq::execute()", job::SectionNameList::g_execDynamics.getID() );

  case job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    return job::JobResult::ERR_JOBLIST_IS_EMPTY;

  default:
    return job::JobResult::ERR_JOB_NOT_FOUND;
  }
}

motion::core::job::JobResult JobObjIpoAxsTrq::registerOutputs(motion::core::job::IJobDataHandler *handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  std::vector<job::JobResult> result;

  // register all outputs
  result.push_back(IpoAxsTrq::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsTrq::execute()", &m_ipoAxsTrq));
  result.push_back(TorqueVelLimit::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsTrq::execute()", &m_torqueVelLimit));
  result.push_back(InterpolatedTime::registerPublish( handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsTrq::execute()", &m_ipoTime ));

  // when one register failed, just return the result; else return okay
  auto badRes = std::find_if(result.begin(), result.end(), [](job::JobResult res) { return job::jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : job::JobResult::STS_OK;
}

motion::core::job::JobResult JobObjIpoAxsTrq::registerInputs(motion::core::job::IJobDataHandler *handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  std::vector<job::JobResult> result;

  // register all inputs
  const ObjAxsData* iAxsData {};
  const ObjAxsCfg* iAxsCfg {};
  const IObjPtr* iObjPtr {};
  const ICmdPtr* iCmdPtr {};
  result.push_back(TargetIpoTorque::registerRead(handler, &job::SectionNameList::g_execDynamics, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoAxsTrq::prepare()", m_targetIpoTorque));
  result.push_back(TorqueRampLimit::registerRead(handler, &job::SectionNameList::g_execDynamics, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoAxsTrq::prepare()", m_torqueRampLimit));
  result.push_back(cmd::DynamicLimits::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsTrq::prepare()", m_cmdDynamicLimits));
  result.push_back(ICmdPtr::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsTrq::prepare()", iCmdPtr));
  result.push_back(ObjAxsData::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsTrq::registerInputs()", iAxsData));
  result.push_back(ObjAxsCfg::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsTrq::registerInputs()", iAxsCfg));
  result.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsTrq::prepare()", iObjPtr));

  m_axsData = iAxsData ? iAxsData->get() : nullptr;
  m_velOvr = m_axsData ? &m_axsData->getVelOverrideData() : nullptr;
  m_axsCfg = iAxsCfg ? iAxsCfg->get() : nullptr;
  m_objPtr = iObjPtr ? iObjPtr->get() : nullptr;
  m_cmd = iCmdPtr ? iCmdPtr->get() : nullptr;

  // when one register failed, just return the result; else return okay
  auto badRes = std::find_if(result.begin(), result.end(), [](job::JobResult res) { return job::jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : job::JobResult::STS_OK;
}

motion::core::IAmCreatable *JobObjIpoAxsTrq::createNew() const
{
  return new JobObjIpoAxsTrq();
}

motion::core::IAmCreatable::IDType JobObjIpoAxsTrq::getID() const
{
  return "motion::core::ipo::JobObjIpoAxsTrq";
}


double JobObjIpoAxsTrq::getActCommandTorque()
{
  // no override or dynamic limit for torque implemented
  return m_deltaCmdTrq;
}


double JobObjIpoAxsTrq::getMaxVelocity()
{
  // Calculate the actual command velocity
  double velFactor = m_velOvr->getActiveOverrideValue();
  double velMaxCmd = velFactor * m_cmdDynamicLimits->get().m_vel;

  // Consider safe mode of axis and use safe limited velocity in this case
  DriveSafetyOperationMode safeOpMode {m_axsData->getDriveSLSOperationMode()};

  if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED)
  {
    velMaxCmd = std::min(velMaxCmd, m_axsCfg->getLimVelForDriveSLS());
  }
  else if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_HOLD)
  {
    velMaxCmd = 0.0;
  }

  return velMaxCmd;
}


motion::core::job::JobResult JobObjIpoAxsTrq::preexecute()
{
  // mark as motion command (torque axis commands always generate motion - required for SingleBlock check)
  if (auto* frame = m_cmd->getFrame(); frame != nullptr)
  {
    frame->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::MOTION_CMD, true);
  }
  auto result = motion::core::job::JobResult::STS_OK;
  copyDataToIpo();
  if (m_torqueRampActive)
  {
    result=  recalculate();
  }
  return result;
}

motion::core::job::JobResult JobObjIpoAxsTrq::execute()
{
  m_torqueVelLimit.set(getMaxVelocity());

  // Torque reached, ipo finished
  if (!m_torqueRampActive)
  {
    return job::JobResult::STS_OK;
  }

  // increment step time
  m_currentTime += m_objPtr->getRemainingCycleTime();
  m_ipoTime.set( m_currentTime );

  double axsTrqRamp{};
  double axsTrqRampD1 {};
  double axsTrqRampD2 {};

  // call ipo math class to calculate interpolated values
  IpoResult result = m_ipo->execute(m_currentTime, &m_currentTrq, &axsTrqRamp, &axsTrqRampD1, &axsTrqRampD2);
  if (ipoStatusFailed(result))
  {
    return job::JobResult::ERR_NOK;
  }
    
  // calculate actual ipo torque with torque ramp
  m_ipoAxsTrq.set(m_startTrq + m_currentTrq * m_currentTargetTrqSign);

  if (!m_cmd->isRecursiveCall())
  {
    // additional ipo data supports ipo time only
    motion::core::data::IpoAxsAdditionalDataT additionalData;
    additionalData.m_timeFromStart = m_currentTime;
    additionalData.m_timeToTarget  = std::max(0.0, m_ipo->getTotalTime() - m_currentTime);
    m_axsData->setIpoAdditionalData(additionalData);

    if ((m_currentTime >= m_totalTime) &&
        (fabs(m_absDeltaTrq - m_currentTrq) < ipo::STD_IPO_IN_POS))
    {
      m_torqueRampActive = false;
      return job::JobResult::STS_OK;
    }
  }

  m_objPtr->setRemainingCycleTime(0.0);   // whole cycle time is used up (because the command never ends)
  return job::JobResult::STS_OK;
}

void JobObjIpoAxsTrq::copyDataToIpo()
{
  // make the new values "active"
  m_startTrq = m_axsData->getIpoTrq();
  m_deltaCmdTrq = m_targetIpoTorque->get() - m_startTrq;
  m_currentTargetTrq = m_deltaCmdTrq;
  m_currentTargetTrqSign = m_currentTargetTrq < 0.0 ? -1.0 : 1.0;
  m_absDeltaTrq = fabs(m_deltaCmdTrq - m_currentTrq);

  m_torqueRampActive = (m_torqueRampLimit->get() > STD_IPO_EPS);

  if (!m_cmd->isRecursiveCall())
  {
    // init additional ipo data
    motion::core::data::IpoAxsAdditionalDataT additionalData;
    m_axsData->setIpoAdditionalData(additionalData);
    m_axsData->setIpoDistToTarget(0.0);
  }

  if (m_torqueRampActive)
  {
    //ramp change allowed immediately in one cycle
    auto torqueRampDynamic = m_torqueRampLimit->get() / m_objPtr->getCycleTime();
    // write dynamic limits from command to ipo
    m_ipo->setCmdMaxVelocity(m_torqueRampLimit->get());
    m_ipo->setCmdMaxAcceleration(torqueRampDynamic);
    m_ipo->setCmdMaxDeceleration(torqueRampDynamic);
    m_ipo->setCmdMaxJerkAcc(0.0);
    m_ipo->setCmdMaxJerkDec(0.0);

    m_ipo->setActCmdVelocity(m_torqueRampLimit->get());
    m_ipo->setEndVelocity(0.0);
    m_ipo->setEndAcceleration(0.0);
    // get start values from the axis data
    m_ipoAxsTrq.set(m_axsData->getIpoTrq());
  }
  else
  { // torque is immediately active
    m_ipoAxsTrq.set(m_startTrq + m_currentTargetTrq);
  }

  // reset internal variables
  m_currentTime = 0.0;
  m_currentTrq = 0.0;
}

motion::core::job::JobResult JobObjIpoAxsTrq::recalculate()
{
  double newTargetIpoDistance = fabs(m_deltaCmdTrq);

  m_ipo->setTargetIpoDistance(newTargetIpoDistance);

  m_ipo->setStartVelocity(0.0);
  m_ipo->setStartAcceleration(0.0);
  m_ipo->activateRecalculation();
  IpoResult result = m_ipo->prepare();
  m_totalTime = m_ipo->getTotalTime();

  return (ipoStatusFailed(result)) ? job::JobResult::ERR_NOK : job::JobResult::STS_OK;
}

std::string JobObjIpoAxsTrq::getJobString() const
{
  const auto& lim = m_cmdDynamicLimits->get();
  return std::format("ipoTorque(velLim={:g},accLim={:g},decLim={:g},jrkAccLim={:g},jrkDecLim={:g})", lim.m_vel, lim.m_acc, lim.m_dec, lim.m_jrkAcc, lim.m_jrkDec);
}
