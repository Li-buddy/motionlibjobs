/// @file
///
/// This file is part of the motion library and implements a job object for
/// the axis interpolator when moving in velocity command (could be velocity mode
/// or position mode in drive).
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_ipo_axs_vel.h"
#include <cmath>
#include <algorithm> // std::max, std::min
#include <format>

#include "motion/base/modulo/modulo.h"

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

JobObjIpoAxsVel::~JobObjIpoAxsVel()
{
  m_ipo.reset();
}

motion::core::job::JobResult JobObjIpoAxsVel::addJobsToJoblist(motion::core::job::IJobList* jobList, motion::core::job::JobListTypes jobListType)
{
  if (!jobList)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    return jobList->addJob([self = this]() { return self->preexecute(); }, "JobObjIpoAxsVel::preexecute()", job::SectionNameList::g_preExec.getID() );

  case job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    return jobList->addJob([self = this]() { return self->execute(); }, "JobObjIpoAxsVel::execute()", job::SectionNameList::g_execDynamics.getID() );

  case job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    return job::JobResult::ERR_JOBLIST_IS_EMPTY;

  default:
    return job::JobResult::ERR_JOB_NOT_FOUND;
  }
}

motion::core::job::JobResult JobObjIpoAxsVel::registerOutputs(motion::core::job::IJobDataHandler *handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  std::vector<job::JobResult> result;

  // register all outputs
  result.push_back(IpoAxsPos::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsVel::execute()", &m_ipoAxsPos));
  result.push_back(IpoAxsVel::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsVel::execute()", &m_ipoAxsVel));
  result.push_back(IpoAxsAcc::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsVel::execute()", &m_ipoAxsAcc));
  result.push_back(IpoAxsJrk::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsVel::execute()", &m_ipoAxsJrk));
  result.push_back(InterpolatedTime::registerPublish( handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxsVel::execute()", &m_ipoTime ));

  // when one register failed, just return the result; else return okay
  auto badRes = std::find_if(result.begin(), result.end(), [](job::JobResult res) { return job::jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : job::JobResult::STS_OK;
}

motion::core::job::JobResult JobObjIpoAxsVel::registerInputs(motion::core::job::IJobDataHandler *handler)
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
  result.push_back(TargetIpoVelocity::registerRead(handler, &job::SectionNameList::g_execDynamics, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoAxsVel::prepare()", m_targetIpoVelocity));
  result.push_back(cmd::DynamicLimits::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsVel::prepare()", m_cmdDynamicLimits));
  result.push_back(ICmdPtr::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsVel::prepare()", iCmdPtr));
  result.push_back(ObjAxsData::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsVel::registerInputs()", iAxsData));
  result.push_back(ObjAxsCfg::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsVel::registerInputs()", iAxsCfg));
  result.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxsVel::prepare()", iObjPtr));

  m_axsData = iAxsData ? iAxsData->get() : nullptr;
  m_velOvr = m_axsData ? &m_axsData->getVelOverrideData() : nullptr;
  m_accOvr = m_axsData ? &m_axsData->getAccOverrideData() : nullptr;
  m_axsCfg = iAxsCfg ? iAxsCfg->get() : nullptr;
  m_objPtr = iObjPtr ? iObjPtr->get() : nullptr;
  m_cmd = iCmdPtr ? iCmdPtr->get() : nullptr;

  // when one register failed, just return the result; else return okay
  auto badRes = std::find_if(result.begin(), result.end(), [](job::JobResult res) { return job::jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : job::JobResult::STS_OK;
}

motion::core::IAmCreatable *JobObjIpoAxsVel::createNew() const
{
  return new JobObjIpoAxsVel();
}

motion::core::IAmCreatable::IDType JobObjIpoAxsVel::getID() const
{
  return "motion::core::ipo::JobObjIpoAxsVel";
}

double JobObjIpoAxsVel::getActCommandVelocity()
{
  // Calculate the actual command velocity
  double velFactor = m_velOvr->getActiveOverrideValue();
  double velActCmd = velFactor * m_currentTargetVel; 

  // Consider safe mode of axis and use safe limited velocity in this case
  DriveSafetyOperationMode safeOpMode {m_axsData->getDriveSLSOperationMode()};

  if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED)
  {
    velActCmd = std::min(velActCmd, m_axsCfg->getLimVelForDriveSLS());
  }
  else if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_HOLD)
  {
    velActCmd = 0.0;
  }

  return velActCmd;
}

double JobObjIpoAxsVel::getActCommandAcceleration()
{
  // Calculate the actual command acceleration
  double accFactor = m_accOvr->getActiveOverrideValue();
  return accFactor * m_dynLim.m_acc;
}

motion::core::job::JobResult JobObjIpoAxsVel::preexecute()
{
  // mark as motion command (velocity axis commands always generate motion - required for SingleBlock check)
  if (auto* frame = m_cmd->getFrame(); frame != nullptr)
  {
    frame->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::MOTION_CMD, true);
  }
  copyDataToIpo();
  return recalculate();
}

motion::core::job::JobResult JobObjIpoAxsVel::execute()
{
  // Calculate the actual command velocity
  double actCmdVel = getActCommandVelocity();
  // Calculate the actual command acceleration
  double actCmdAcc = getActCommandAcceleration();

  // A recalculation is necessary if any interpolation boundary condition has changed
  if ((fabs(m_prvCmdVel - actCmdVel) > STD_IPO_EPS) || (fabs(m_prvCmdAcc - actCmdAcc) > STD_IPO_EPS) || checkForRecalculateBecauseOfModulo())
  {
    m_ipo->setActCmdVelocity(actCmdVel);
    m_ipo->setCmdMaxAcceleration(actCmdAcc);
    m_ipo->setEndVelocity(actCmdVel);
    job::JobResult jobResult = recalculate();
    if (job::jobStatusFailed(jobResult))
    {
      return jobResult;
    }
    m_prvCmdVel = actCmdVel;
    m_prvCmdAcc = actCmdAcc;
  }

  // increment step time
  m_currentTime += m_objPtr->getRemainingCycleTime();
  m_ipoTime.set( m_currentTime );

  double axsVel{};
  double axsAcc{};
  double axsJrk{};

  // call ipo math class to calculate interpolated values
  IpoResult result = m_ipo->execute(m_currentTime, &m_currentPos, &axsVel, &axsAcc, &axsJrk);
  if (ipoStatusFailed(result))
  {
    return job::JobResult::ERR_NOK;
  }

  double newIpoPos = m_thisRunStartPos + m_currentPos;
  if (m_isModulo)
  {
    double newIpoPosModulo = motion::core::modulo::Modulo::calcModulo(newIpoPos, m_moduloRange);
    m_leftModuloRange = fabs(newIpoPosModulo - newIpoPos) > STD_EPS;
  }

  // calculate actual ipo position, velocity, acceleration and jerk
  m_ipoAxsPos.set(newIpoPos);
  m_ipoAxsVel.set(axsVel);
  m_ipoAxsAcc.set(axsAcc);
  m_ipoAxsJrk.set(axsJrk);

  // write additional data in case of a non recursive call
  if (!m_cmd->isRecursiveCall())
  {
    motion::core::data::IpoAxsAdditionalDataT additionalData;
    additionalData.m_timeFromStart = m_coveredTime + m_currentTime;
    additionalData.m_timeToTarget = std::max(0.0, m_ipo->getTotalTime() - m_currentTime);
    additionalData.m_distFromStart = m_coveredDistance + m_currentPos * m_currentTargetVelSign;
    additionalData.m_distToTarget = additionalData.m_timeToTarget > 0.0 ? fabs(m_ipo->getTotalWaySigned() - m_currentPos) : 0.0;
    m_axsData->setIpoAdditionalData(additionalData);
    m_axsData->setIpoDistToTarget(additionalData.m_distToTarget);
  }

  ++m_cyclesAfterTheLastRecalculate;
  m_objPtr->setRemainingCycleTime(0.0);   // whole cycle time is used up (because the command never ends)
  return job::JobResult::STS_OK;
}

void JobObjIpoAxsVel::copyDataToIpo()
{
  // make the new values "active"
  m_currentTargetVel = m_targetIpoVelocity->get();
  m_currentTargetVelSign = m_currentTargetVel < 0.0 ? -1.0 : 1.0;
  m_dynLim = m_cmdDynamicLimits->get();

  // Calculate the actual command velocity
  m_prvCmdVel = getActCommandVelocity();
  // Calculate the actual command acceleration
  m_prvCmdAcc = getActCommandAcceleration();

  // write dynamic limits from command to ipo
  m_ipo->setCmdMaxVelocity(m_dynLim.m_vel);
  m_ipo->setCmdMaxAcceleration(m_prvCmdAcc);
  m_ipo->setCmdMaxDeceleration(m_dynLim.m_dec);
  m_ipo->setCmdMaxJerkAcc(m_dynLim.m_jrkAcc);
  m_ipo->setCmdMaxJerkDec(m_dynLim.m_jrkDec);

  m_ipo->setActCmdVelocity(m_prvCmdVel);
  m_ipo->setEndVelocity(m_prvCmdVel);
  m_ipo->setEndAcceleration(0.0);

  // get start values from the axis data
  m_ipoAxsPos.set(m_axsData->getIpoPos());
  m_ipoAxsVel.set(m_axsData->getIpoVel());
  m_ipoAxsAcc.set(m_axsData->getIpoAcc());

  // get modulo data from the motion object
  m_isModulo = m_objPtr->toIObjAxs()->getAxsCfg()->getAxisModulo();
  m_moduloRange = m_objPtr->toIObjAxs()->getAxsCfg()->getAxisModuloValue();

  // reset internal variables
  m_coveredTime = 0.0;
  m_currentTime = 0.0;
  m_coveredDistance = 0.0;
}

motion::core::job::JobResult JobObjIpoAxsVel::recalculate()
{
  m_coveredTime += m_currentTime;
  m_currentTime = 0.0;
  m_coveredDistance += m_currentPos * m_currentTargetVelSign;
  m_cyclesAfterTheLastRecalculate = 0;
  m_leftModuloRange = false;

  // set start values for interpolator directly from last cycle
  m_ipo->setStartVelocity(m_ipoAxsVel.get());
  m_ipo->setStartAcceleration(m_ipoAxsAcc.get());

  m_thisRunStartPos = m_ipoAxsPos.get();
  if (m_isModulo)
  {
    m_thisRunStartPos = motion::core::modulo::Modulo::calcModulo(m_thisRunStartPos, m_moduloRange);
  }

  return (ipoStatusFailed(m_ipo->prepare())) ? job::JobResult::ERR_NOK : job::JobResult::STS_OK;
}

bool JobObjIpoAxsVel::checkForRecalculateBecauseOfModulo()
{
  return m_leftModuloRange && (m_cyclesAfterTheLastRecalculate >= MIN_CYCLES_TO_RECALCULATE_BECAUSE_MODULO);
}

std::string JobObjIpoAxsVel::getJobString() const
{
  const auto& lim = m_cmdDynamicLimits->get();
  return std::format("ipoVelocity(velLim={:g},accLim={:g},decLim={:g},jrkAccLim={:g},jrkDecLim={:g})", lim.m_vel, lim.m_acc, lim.m_dec, lim.m_jrkAcc, lim.m_jrkDec);
}
