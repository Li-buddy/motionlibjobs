// ---------------------------------------------------------------------------
//
//! @file       job_obj_ipo_axs.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2018
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements a job object for
//! the axis interpolator.
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_ipo_axs.h"
#include <cmath>
#include <algorithm> // std::max, std::min
#include <format>

#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_job_datahandler.h"

#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_axs_cmd.h"
#include "motion/jobs/defines/cmd_defs.h"

#include "motion/core/extension/i_axs_data.h"
#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_axs_cfg.h"
#include "motion/jobs/interface/i_cmd_frame.h"

#include "motion/math/interface/i_ipo.h"
#include "motion/base/interface/unit_helper.h"

#include "motion/common/interface/i_dia.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/base/utility/dynamic_limits_helper.h"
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

JobObjIpoAxs::JobObjIpoAxs()
  : m_ipoVA(motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VA)),
    m_ipoVAJ(motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VAJ)), m_cmdDynamicLimits(nullptr)
{

}

JobObjIpoAxs::~JobObjIpoAxs()
{
  if ( m_ipoVA )
  {
    delete m_ipoVA;
  }

  if ( m_ipoVAJ )
  {
    delete m_ipoVAJ;

  }
  m_ipoVA = nullptr;
  m_ipoVAJ = nullptr;
}

motion::core::job::JobResult JobObjIpoAxs::addJobsToJoblist(motion::core::job::IJobList* jobList, motion::core::job::JobListTypes jobListType)
{
  job::JobResult result = job::JobResult::STS_OK;

  if (!jobList)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    result = job::JobResult::ERR_JOBLIST_IS_EMPTY;
    break;

  case job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    jobList->addJob([self = this]() { return self->execute(); }, "JobObjIpoAxs::execute()", job::SectionNameList::g_execDynamics.getID() );
    break;

  case job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->prepare(); }, "JobObjIpoAxs::prepare()", job::SectionNameList::g_prepDynamics.getID() );
    break;

  default:
    result = job::JobResult::ERR_JOB_NOT_FOUND;
    break;
  }

  return result;
}

motion::core::job::JobResult JobObjIpoAxs::registerOutputs(motion::core::job::IJobDataHandler *handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  job::JobResult result = IpoAxsPos::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxs::execute()", &m_ipoAxsPos);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = IpoAxsVel::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxs::execute()", &m_ipoAxsVel);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = IpoAxsAcc::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxs::execute()", &m_ipoAxsAcc);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = IpoAxsJrk::registerPublish(handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxs::execute()", &m_ipoAxsJrk);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = InterpolatedTime::registerPublish( handler, &job::SectionNameList::g_execDynamics, "JobObjIpoAxs::execute()", &m_ipoTime );
  if ( job::jobStatusFailed( result ) )
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

motion::core::job::JobResult JobObjIpoAxs::registerInputs(motion::core::job::IJobDataHandler *handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  job::JobResult result = TargetIpoDistance::registerRead(handler, &job::SectionNameList::g_execDynamics, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoAxs::copyDataToIpo()", m_targetIpoDistance);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = cmd::CmdAxisPosition::registerRead(handler, &job::SectionNameList::g_targetPosReady, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxs::copyDataToIpo()", m_cmdPos);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = cmd::DynamicLimits::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxs::copyDataToIpo()", m_cmdDynamicLimits);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = ICmdPtr::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoAxs::init()", m_cmd);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = ObjAxsData::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "AxsCmd::registerObjInterfaces", m_iAxsData);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  m_velOvr = m_iAxsData->get() ? &m_iAxsData->get()->getVelOverrideData() : nullptr;
  m_accOvr = m_iAxsData->get() ? &m_iAxsData->get()->getAccOverrideData() : nullptr;
  result = ObjAxsCfg::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "AxsCmd::registerObjInterfaces", m_iAxsCfg);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "AxsCmd::setActiveIpo()", m_iObjPtr);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  return result;
}

motion::core::IAmCreatable *JobObjIpoAxs::createNew() const
{
  return new JobObjIpoAxs();
}

motion::core::IAmCreatable::IDType JobObjIpoAxs::getID() const
{
  return "motion::core::ipo::JobObjIpoAxs";
}

void JobObjIpoAxs::checkAndSetVelLimDiag(double &maxCmdVel, const char* diagTxt)
{
  if ( maxCmdVel > m_currentVelLimit + ipo::STD_STAND_STILL_VEL )
  {
    auto dia = m_iObjPtr->get()->getDiagnosis();
    double velLimit {m_currentVelLimit};
    double cmdVelLimit {maxCmdVel};
    const char* abbr {""};
    (void)UnitHelper::convertFromSI(UnitValueType::VELOCITY, m_iObjPtr->get()->toIObjAxs()->getAxsCfg()->getUnitCfg()->getCfg(), abbr, velLimit, cmdVelLimit);
    dia->setNewDiag( MAIN_DIAG_MOTION_CORE_CMDAXS_LIMITS_WARN, DETAILED_DIAG_VEL_LIMIT_EXCEEDED, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                    "%s limit: %0.3f %s, commanded: %0.3f %s", diagTxt, velLimit, abbr, maxCmdVel, abbr);
    dia->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
  }
}

double JobObjIpoAxs::getActCommandVelocity()
{
  // Calculate the actual command velocity
  double maxCmdVel = m_activeIpo->getCmdMaxVelocity();
  double velFactor = m_velOvr->getActiveOverrideValue();
  const double remainDistance = m_targetIpoDistance->get() - m_coveredDistance - m_currentDistance;

  if ( !m_currentVelLimitValid )
  {
    const cfg::AxsLimT &limits =  m_iAxsCfg->get()->getLim();

    if ( std::signbit( remainDistance ) )
    {
      m_currentVelLimit = limits.m_velNeg;
      checkAndSetVelLimDiag( maxCmdVel, "negative" );
    }
    else
    {
      m_currentVelLimit = limits.m_velPos;
      checkAndSetVelLimDiag( maxCmdVel, "positive" );
    }
    m_currentVelLimitValid = true;

  }
  double actCmdVel = std::min( ( velFactor * maxCmdVel ), m_currentVelLimit );

  // Consider safe mode of axis and use safe limited velocity in this case
  DriveSafetyOperationMode safeOpMode {m_iAxsData->get()->getDriveSLSOperationMode()};
  if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED)
  {
    actCmdVel = std::min(actCmdVel, m_iAxsCfg->get()->getLimVelForDriveSLS());
  }
  else if (safeOpMode == DriveSafetyOperationMode::SOM_SAFE_HOLD)
  {
    actCmdVel = 0.0;
  }

  return actCmdVel;
}

double JobObjIpoAxs::getActCommandAcceleration()
{
  // Calculate the actual command acceleration
  double accFactor = m_accOvr->getActiveOverrideValue();
  double actCmdAcc = accFactor * m_cmdDynamicLimits->get().m_acc;

  return actCmdAcc;

}

motion::core::job::JobResult JobObjIpoAxs::prepare()
{
  // choose ipo depending on dynamic limits and copy data to ipo object
  chooseActiveIpoObject( );
  motion::core::job::JobResult jobResult = copyDataToIpo();
  if ( job::jobStatusFailed(jobResult) )
  {
    return jobResult;
  }

  // set/clear MOTION_CMD flag depending on whether motion distance is significant (required for SingleBlock check)
  if (auto* frame = m_cmd->get()->getFrame(); frame != nullptr)
  {
    frame->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::MOTION_CMD, m_absDistance > STD_IPO_EPS);
  }

  // Calculate the actual command velocity ...
  m_currentVelLimitValid = false;
  double actCmdVel = getActCommandVelocity();
  m_activeIpo->setActCmdVelocity(actCmdVel);
  double actCmdAcc = getActCommandAcceleration();
  m_activeIpo->setCmdMaxAcceleration(actCmdAcc);

  return recalculate( true );
}

motion::core::job::JobResult JobObjIpoAxs::execute()
{
  // Calculate the actual command velocity
  double actCmdVel = getActCommandVelocity();
  // Calculate the actual command acceleration
  double actCmdAcc = getActCommandAcceleration();

  // A recalculation is necessary if any interpolation boundary condition has changed
  if ((fabs(m_prvCmdVel - actCmdVel) > STD_IPO_EPS) || (fabs(m_prvCmdAcc - actCmdAcc) > STD_IPO_EPS))
  {
    // check that there's a relevant remaining distance for a recalculation
    double wayRemain = m_targetIpoDistance->get() - m_coveredDistance - m_currentDistance;
    if (fabs(wayRemain) > STD_IPO_EPS)
    {
      m_activeIpo->setActCmdVelocity(actCmdVel);
      m_activeIpo->setCmdMaxAcceleration(actCmdAcc);
      job::JobResult jobResult = recalculate(false);
      if (job::jobStatusFailed(jobResult))
      {
        return jobResult;
      }
    }
  }

  // increment step time
  m_currentTime += m_iObjPtr->get()->getRemainingCycleTime();
  m_ipoTime.set( m_currentTime );

  double axsVel = 0.0;
  double axsAcc = 0.0;
  double axsJrk = 0.0;

  // call ipo math class to calculate actual ipo distance (0..D)
  IpoResult result = m_activeIpo->execute(m_currentTime, &m_currentDistance, &axsVel, &axsAcc, &axsJrk);
  if (ipoStatusFailed(result))
  {
    return job::JobResult::ERR_NOK;
  }

  // calculate actual ipo position, velocity, acceleration and jerk
  m_ipoAxsPos.set( m_fixStartPos + m_currentDistance * m_moveDirection );
  m_ipoAxsVel.set( axsVel * m_moveDirection );
  m_ipoAxsAcc.set( axsAcc * m_moveDirection );
  m_ipoAxsJrk.set( axsJrk * m_moveDirection );

  // check if interpolation is finished
  if ( ipoFinished( m_cmd->get()->isRecursiveCall( ) ) )
  {
    double cycleTimeLeft = (m_currentTime - m_totalTime < m_iObjPtr->get()->getRemainingCycleTime()) ? m_currentTime - m_totalTime : 0.0;
    m_iObjPtr->get()->setRemainingCycleTime(cycleTimeLeft);   // only use a part of the cycle time or the whole cycle time
    return job::JobResult::STS_CMD_FINISHED;
  }

  m_iObjPtr->get()->setRemainingCycleTime(0.0);   // whole cycle time is used up
  return job::JobResult::STS_OK;
}

motion::core::job::JobResult JobObjIpoAxs::copyDataToIpo()
{
  // set start position, initialize maximum velocity
  cmd::DynamicLimitsT limits = m_cmdDynamicLimits->get();
  double velMax = limits.m_vel;

  bool isBufferCmd =  m_cmd->get()->isBuffered();
  if ( isBufferCmd )
  {
    m_fixStartPos = m_cmdPos->get().m_pos - m_targetIpoDistance->get();
  }
  else
  {
    m_fixStartPos = m_iAxsData->get()->getIpoPos();
    double actVel = fabs(m_iAxsData->get()->getIpoVel());
    velMax = std::max(velMax, actVel);
  }

  // write dynamic limits from command to ipo
  m_activeIpo->setCmdMaxVelocity(limits.m_vel);
  m_activeIpo->setActCmdVelocity(limits.m_vel);
  double cmdJrkAcc = limits.m_jrkAcc;
  double cmdJrkDec = limits.m_jrkDec;

  motion::core::DynamicLimitsHelper::getMeaningfulLimits(limits.m_jrkAcc, limits.m_jrkDec, limits.m_acc, limits.m_dec, velMax, m_iObjPtr->get()->getCycleTime());
  m_activeIpo->setCmdMaxAcceleration(limits.m_acc);
  m_activeIpo->setCmdMaxDeceleration(limits.m_dec);

  // only set jerk values for VAJ ipo to avoid fpu error by copying very small jerk values
  if ( ( fabs(cmdJrkAcc) > STD_JERK_EPS ) &&
       ( fabs(cmdJrkDec) > STD_JERK_EPS ) )
  {
    m_activeIpo->setCmdMaxJerkAcc( limits.m_jrkAcc );
    m_activeIpo->setCmdMaxJerkDec( limits.m_jrkDec );
  }

  // set move direction and absolute distance
  m_absDistance = fabs(m_targetIpoDistance->get());
  m_moveDirection = (std::signbit(m_targetIpoDistance->get())) ? -1.0 : 1.0;
 
  // reset internal variables
  m_coveredDistance = 0.0;
  m_currentDistance = 0.0;
  m_coveredTime = 0.0;
  m_currentTime = 0.0;

  // TODO: if velocity command is implemented, use the endVel of the command.
  //       Override Vmax, Vend have to consider in the IPO implementations !!!
  m_activeIpo->setEndVelocity(0.0);

  return job::JobResult::STS_OK;
}

motion::core::job::JobResult JobObjIpoAxs::chooseActiveIpoObject()
{
  // switch ipo type here depending on motion values (e.g. jerk = 0)
  const cmd::DynamicLimitsT &limits = m_cmdDynamicLimits->get();

  if ( ( fabs( limits.m_jrkAcc ) < STD_JERK_EPS ) &&
       ( fabs( limits.m_jrkDec ) < STD_JERK_EPS ) )
  {
    // jerk = 0.0 -> use VA ipo
    m_activeIpo = m_ipoVA;
  }
  else
  {
    m_activeIpo = m_ipoVAJ;
  }

  // make the active ipo available in the job data handler
  //m_ipo.set( m_activeIpo );
  return job::JobResult::STS_OK;
}

motion::core::job::JobResult JobObjIpoAxs::activateRecalculation( bool useCurrentStartPos )
{
  m_activeIpo->activateRecalculation();
  m_currentTime = 0.0;
  // set start position
  if ( useCurrentStartPos )
  {
    m_fixStartPos = m_iAxsData->get( )->getIpoPos( );
  }
  else
  {
    m_fixStartPos = m_cmdPos->get( ).m_pos - m_targetIpoDistance->get( );
  }
  return job::JobResult::STS_OK;
}

IpoState JobObjIpoAxs::getState( ) const
{
  IpoState state = IpoState::IPO_STANDSTILL;

  if ( ( fabs(m_ipoAxsVel.get() ) > STD_IPO_EPS ) ||
       ( fabs(m_ipoAxsAcc.get() ) > STD_IPO_EPS ) )
  {
    state = IpoState::IPO_IN_MOTION;
  }

  if ( ( ( fabs( m_cmdPos->get().m_pos - m_ipoAxsPos.get() ) ) < ipo::STD_IPO_IN_POS ) &&
       ( state == IpoState::IPO_STANDSTILL ) )
  {
    state = IpoState::IPO_DONE;
  }

  return state;
}

bool JobObjIpoAxs::ipoFinished( bool recursiveCall )
{
  bool finished = false;

  // check elapsed time of the partial interpolation
  // and the covered distance of the whole interpolation
  if ( ( m_currentTime >= m_totalTime ) &&
       ( fabs( m_absDistance - m_coveredDistance - m_currentDistance ) < ipo::STD_IPO_IN_POS ) )
  {
    finished = true;
  }

  // write additional data in case of a non recursive call
  if (!recursiveCall)
  {
    motion::core::data::IpoAxsAdditionalDataT additionalData{};
    double actDistance = m_coveredDistance + m_currentDistance;
    double wholeDist = fabs(m_targetIpoDistance->get());
    additionalData.m_distFromStart = std::min(actDistance, wholeDist);
    additionalData.m_distToTarget = std::max(0.0, wholeDist - actDistance);
    additionalData.m_timeFromStart = m_coveredTime + std::min(m_currentTime, m_totalTime);
    additionalData.m_timeToTarget = std::max(0.0, m_totalTime - m_currentTime);
    m_iObjPtr->get()->toIObjAxs()->getData()->setIpoAdditionalData( additionalData );

    double signedDistToTarget = std::signbit(m_targetIpoDistance->get()) ? std::min(0.0, m_targetIpoDistance->get() + actDistance) : std::max(0.0, m_targetIpoDistance->get() - actDistance);
    m_iObjPtr->get()->toIObjAxs()->getData()->setIpoDistToTarget(signedDistToTarget);
  }

  return finished;
}

motion::core::job::JobResult JobObjIpoAxs::recalculate( bool fromPreparation )
{
  m_prvCmdVel = m_activeIpo->getActCmdVelocity();
  m_prvCmdAcc = m_activeIpo->getCmdMaxAcceleration();
  m_coveredDistance += m_currentDistance;
  m_coveredTime += m_currentTime;

  double newTargetIpoDistance = fabs(m_targetIpoDistance->get()) - m_coveredDistance;

  m_activeIpo->setTargetIpoDistance(newTargetIpoDistance);

  bool isBufferCmd =  m_cmd->get( )->isBuffered( );
  this->activateRecalculation( !fromPreparation || !isBufferCmd );
  if ( isBufferCmd )
  {
    m_activeIpo->setStartVelocity( m_moveDirection * m_ipoAxsVel.get( ) );
    m_activeIpo->setStartAcceleration( m_moveDirection * m_ipoAxsAcc.get( ) );
  }
  else
  {
    m_activeIpo->setStartVelocity( m_moveDirection * m_iAxsData->get( )->getIpoVel( ) );
    m_activeIpo->setStartAcceleration( m_moveDirection * m_iAxsData->get( )->getIpoAcc( ) );
  }

  IpoResult result = m_activeIpo->prepare();
  m_totalTime = m_activeIpo->getTotalTime();
  
  m_currentTime = 0.0;

  return ( ipoStatusFailed(result) ) ? job::JobResult::ERR_NOK : job::JobResult::STS_OK;
}

std::string JobObjIpoAxs::getJobString( ) const
{
  const auto& lim = m_cmdDynamicLimits->get( );
  if ( m_activeIpo == m_ipoVA )
  {
    return std::format("ipoVA(vel={:g},acc={:g},dec={:g})", lim.m_vel, lim.m_acc, lim.m_dec);
  }

  return std::format("ipoVAJ(vel={:g},acc={:g},dec={:g},jrkAcc={:g},jrkDec={:g})", lim.m_vel, lim.m_acc, lim.m_dec, lim.m_jrkAcc, lim.m_jrkDec);
}
