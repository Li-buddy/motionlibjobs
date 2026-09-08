// ---------------------------------------------------------------------------
//
//! @file       job_obj_ipo_kin_async.cpp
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
//! This file is part of the motion library and implements a job object for
//! the very special interpolator for the KinMoveDirectAsync.
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>

#include "job_obj_ipo_kin_async.h"
#include "ipo_kin_async_safe_area.h"
#include <cmath>
#include <algorithm>

#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/ext_dep_mgr.h"


#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/ipo_kin_async_helper.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/internal/i_obj_master.h"
#include "motion/core/internal/i_object_manager.h"
#include "motion/core/extension/i_obj_axs.h"

#include "motion/base/defines/ipo_defs.h"
#include "motion/math/defines/ipo_statusdefs.h"
#include "motion/math/interface/i_ipo.h"

#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_data.h"

#include "motion/common/debug_trace.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::ipo;
using namespace motion::core::job;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

const double TIME_DIFF_IGNORE = 0.01;    ///< ignore all intermediate points for the additional safe zone check, that are 10ms after the start of the motion or 10ms before its end

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobResult JobObjIpoKinAsync::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->prepareJob(); }, "JobObjIpoKinAsync::prepareJob()", SectionNameList::g_prepGeometry.getID() );
    jobList->addJob([self = this]() { return self->setPathStartVelJob(); }, "JobObjIpoKinAsync::setPathStartVelJob()", SectionNameList::g_prepDynamics.getID() );
    jobList->addJob([self = this]() { return self->calcAdditionalSafeZoneLinesJob(); }, "JobObjIpoKinAsync::calcAdditionalSafeZoneLinesJob()", SectionNameList::g_safeZoneMod.getID());
    break;

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    jobList->addJob([self = this]() { return self->executionJob(); }, "JobObjIpoKinAsync::executionJob()", SectionNameList::g_execDynamics.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    jobList->addJob([self = this]() { return self->calculateIPOPoint(); }, "JobObjIpoKinAsync::calculateIPOPoint()", SectionNameList::g_geometryPathACS.getID());
    break;

  case job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    jobList->addJob([self = this](const JobListContext& context) { return self->calculateIPOPoint(context); }, "JobObjIpoKinAsync::calculateIPOPoint(context)", SectionNameList::g_geometryPathACS.getID());
    break;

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

JobResult JobObjIpoKinAsync::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  m_ipoJobObject.set(this);

  std::vector<JobResult> result;

  // written in preparation jobs
 
  result.push_back(TargetIpoDistance::registerPublish(handler, &SectionNameList::g_prepGeometry, "JobObjIpoKinAsync::prepareJob()", &m_pathLength));

  // written in execution jobs
  result.push_back(InterpolatedLength::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjIpoKinAsync::executionJob()", &m_ipoLength));
  result.push_back(IpoKinVel::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjIpoKinAsync::executionJob()", &m_ipoKinVel));
  result.push_back(IpoKinAcc::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjIpoKinAsync::executionJob()", &m_ipoKinAcc));
  result.push_back(IpoKinJrk::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjIpoKinAsync::executionJob()", &m_ipoKinJrk));
  result.push_back(InterpolatedTime::registerPublish(handler, &SectionNameList::g_execDynamics, "JobObjIpoKinAsync::executionJob()", &m_ipoTime));
  result.push_back(IJobObjIpoKinPtr::registerPublish( handler, &SectionNameList::g_cmdData, "JobObjIpoKinAsync::registerOutputs()", &m_ipoJobObject));

  // for geometry JobList
  result.push_back(KinematicsPos::registerPublish(handler, &SectionNameList::g_geometryPathACS, "JobObjIpoKinAsync::calculateIPOPoint()", &m_ipoPos));

  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : JobResult::STS_OK;
}

JobResult JobObjIpoKinAsync::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;

  result.push_back(cmd::CmdKinPosition::registerRead(handler, &SectionNameList::g_setCmdEndPosACS, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKinAsync::prepareJob()", m_cmdEndPosACS));
  result.push_back(KinStartPos::registerRead(handler, &SectionNameList::g_startposReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKinAsync::prepareJob()", m_cmdStartPosACS));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_getAbsEndPos, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKinAsync::prepareJob()", m_kinAxsCfg));
  result.push_back(cmd::DynamicLimitsFact::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKinAsync::prepareJob()", m_cmdDynamicLimits));
  result.push_back(IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKinAsync::prepareJob()", m_iObjPtr));
  result.push_back(ObjKinData::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKinAsync::executionJob()", m_kinData));
  result.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKinAsync::executionJob()", m_iCmd));
  (void)RequestedPathVelStart::registerRead(handler, &SectionNameList::g_prepDynamics, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKinAsync::prepareJob()", m_pathStartVel);
  (void)SafeZoneLines::registerReadMutable(handler, &SectionNameList::g_safeZoneMod, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjIpoKinAsync::calcAdditionalSafeZoneLinesJob()", m_safeZoneLines);

  // for geometry JobList
  result.push_back(GeometryInputLength::registerRead(handler, &SectionNameList::g_geometryInput, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKinAsync::calculateIPOPoint()", m_wayGeometry));

  m_velOvr = m_kinData ? &m_kinData->get()->getVelOverrideData() : nullptr;
  m_accOvr = m_kinData ? &m_kinData->get()->getAccOverrideData() : nullptr;

  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : JobResult::STS_OK;
}

motion::core::IAmCreatable *JobObjIpoKinAsync::createNew() const
{
  return new JobObjIpoKinAsync();
}

motion::core::IAmCreatable::IDType JobObjIpoKinAsync::getID() const
{
  return "motion::core::ipo::JobObjIpoKinAsync";
}


JobResult JobObjIpoKinAsync::replan(const double* startPos, double velFactor, double accFactor, DriveSafetyOperationMode safeOpMode)
{

  if (ipoStatusFailed(m_ipo->replan(startPos, velFactor, accFactor, m_velAxsDriveSLS, m_flagDriveSLS, safeOpMode)))
  {
    auto diag = m_iObjPtr->get()->getDiagnosis();
    diag->setCmdSourceInfo(m_iCmd->get()->getFrame()->getSourceInfo());
    return JobResult::ERR_MATH;
  }
  m_coveredTime += m_currentTime;
  m_currentTime = 0.0;
  m_prvVelFactor = velFactor;
  m_prvAccFactor = accFactor;
  m_prvSafeOpMode = safeOpMode;

  return JobResult::STS_OK;
}

JobResult JobObjIpoKinAsync::prepareJob()
{
  auto dynFact = m_cmdDynamicLimits->get();
  ipo::IpoKinAsyncHelper::prepareDynamicFactors(dynFact);

  if (ipoStatusFailed(m_ipo->init(m_cmdStartPosACS->get().m_axes, m_cmdEndPosACS->get().m_axes, m_kinAxsCfg->get().m_axsCfg, dynFact, m_iObjPtr->get()->getDiagnosis(), m_iObjPtr->get()->getCycleTime())))
  {
    auto diag = m_iObjPtr->get()->getDiagnosis();
    diag->setCmdSourceInfo(m_iCmd->get()->getFrame()->getSourceInfo());
    return JobResult::ERR_MATH;
  }

  // read configured driveSLS data
  JobResult res = prepareDriveSLSData();
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Can't read axis object to get driveSLS data");
    return res;
  }

  // provide the total way (assuming a linear interpolation between start and end point) for other jobs
  m_pathLength.set(m_ipo->getTotalWay());

  // reset internal variables
  m_coveredTime = 0.0;
  m_ipo->updatePos(m_internalIpoPos);

  return JobResult::STS_OK;
}

JobResult JobObjIpoKinAsync::setPathStartVelJob()
{
  IpoResult res;
  if (!m_pathStartVel || (fabs(m_pathStartVel->get()) < STD_STAND_STILL_VEL) || ipoStatusSucceeded(res = m_ipo->setPathStartVel(m_pathStartVel->get())))
  {
    return JobResult::STS_OK;
  }
  MOTION_CORE_TRACE_ERROR("Got error while setting path start to %f; error 0x%x", m_pathStartVel->get(), res);
  return JobResult::ERR_NOK;
}



bool JobObjIpoKinAsync::ipoFinished( bool recursiveCall )
{
  double wayDone = m_ipoLength.get();
  m_ipoLength.set(wayDone);

  // write additional data in case of a non recursive call
  if (!recursiveCall)
  {
    motion::core::data::IpoKinAdditionalDataT additionalData {};
    additionalData.m_distFromStart = wayDone;
    additionalData.m_distToTarget = m_ipo->getTotalWaySigned() - additionalData.m_distFromStart;
    additionalData.m_timeFromStart = m_coveredTime + std::min(m_currentTime, m_ipo->getTotalTime());
    additionalData.m_timeToTarget = std::max(0.0, m_ipo->getTotalTime() - m_currentTime);
    m_iObjPtr->get()->toIObjKin()->getData()->setIpoAdditionalData(additionalData);
  }

  // check, if we reached the end of the interpolation
  return (m_currentTime >= m_ipo->getTotalTime()) && (fabs(wayDone - m_ipo->getTotalWaySigned()) < ipo::STD_IPO_IN_POS);
}

JobResult JobObjIpoKinAsync::executionJob()
{
  // A recalculation is necessary if any interpolation boundary condition has changed

  DriveSafetyOperationMode safeOpModeCurrent {m_kinData->get()->getDriveSLSOperationMode()};

  if ((fabs(m_prvVelFactor - m_velOvr->getActiveOverrideValue()) > STD_IPO_EPS) ||
      (fabs(m_prvAccFactor - m_accOvr->getActiveOverrideValue()) > STD_IPO_EPS) ||
      (m_prvSafeOpMode != safeOpModeCurrent))
  {
    JobResult jobResult = replan(m_internalIpoPos, m_velOvr->getActiveOverrideValue(), m_accOvr->getActiveOverrideValue(), safeOpModeCurrent);
    if (jobStatusFailed(jobResult))
    {
      return jobResult;
    }
  }

  // increment step time
  m_currentTime += m_iObjPtr->get()->getRemainingCycleTime();
  m_ipoTime.set( m_currentTime );

  // call ipo math class to calculate actual ipo distances for the axes
  IpoResult result = m_ipo->execute(m_currentTime, &m_ipoLength.getRef(), &m_ipoKinVel.getRef(), &m_ipoKinAcc.getRef(), &m_ipoKinJrk.getRef());
  if (ipoStatusFailed(result))
  {
    auto diag = m_iObjPtr->get()->getDiagnosis();
    diag->setCmdSourceInfo(m_iCmd->get()->getFrame()->getSourceInfo());
    return JobResult::ERR_MATH;
  }
  m_ipo->updatePos(m_internalIpoPos);

  // check if interpolation is finished
  if ( ipoFinished(m_iCmd->get()->isRecursiveCall( ) ) )
  {
    double cycleTimeLeft = (m_currentTime - m_ipo->getTotalTime() < m_iObjPtr->get()->getRemainingCycleTime()) ? m_currentTime - m_ipo->getTotalTime() : 0.0;
    m_iObjPtr->get()->setRemainingCycleTime(cycleTimeLeft);   // only use a part of the cycle time or the whole cycle time
    return JobResult::STS_CMD_FINISHED;
  }

  m_iObjPtr->get()->setRemainingCycleTime(0.0);   // whole cycle time is used up
  return JobResult::STS_OK;
}

JobResult JobObjIpoKinAsync::calculateIPOPoint()
{
  double* ipoPos = m_ipoPos.getRef().m_axes;
  if (fabs(m_wayGeometry->get() - m_ipoLength.get()) < ipo::STD_IPO_IN_POS)
  {
    // its the same value as calculated in the execution of the interpolation --> use the ipo pos, that was calculated there
    memcpy(ipoPos, m_internalIpoPos, sizeof(double) * MAX_AXES_PER_KIN);
    return JobResult::STS_OK;
  }

  return calculateIPOPoint(m_wayGeometry->get(), m_ipoPos.getRef());
}

JobResult JobObjIpoKinAsync::calculateIPOPoint(const JobListContext& context)
{
  auto length = GeometryInputLength::safeCast(context.m_input);
  auto dest = KinematicsPos::safeCast(context.m_work);
  if (!length || !dest)
  {
    MOTION_CORE_TRACE_ERROR("Invalid data types (length=%p, dest=%p)", length, dest);
    return JobResult::ERR_INVALID_POINTER;
  }

  return calculateIPOPoint(length->get(), dest->getRef());
}

JobResult JobObjIpoKinAsync::calculateIPOPoint(double way, cmd::KinPose& dest) const
{
  // we have been called with a different length in the geometry JobList.
  // this means, we cannot use the ipo pos, that has been calculated.
  // therefore, we assume here a simple line between start and end point
  const auto& endPos = m_cmdEndPosACS->get().m_axes;
  if (m_ipo->getTotalWay() < ipo::STD_IPO_EPS)
  {
    // avoid div by zero and return the target position
    memcpy(dest.m_axes, endPos, sizeof(double) * MAX_AXES_PER_KIN);
    return JobResult::STS_OK;
  }
  double pathPart = std::max(std::min(way / m_ipo->getTotalWaySigned(), 1.0), 0.0);
  const auto& startPos = m_cmdStartPosACS->get().m_axes;
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    dest.m_axes[i] = pathPart * (endPos[i] - startPos[i]) + startPos[i];
  }

  return JobResult::STS_OK;
}

JobResult JobObjIpoKinAsync::calcAdditionalSafeZoneLinesJob()
{
  if (!m_safeZoneLines)
  {
    return JobResult::STS_OK;
  }

  // get start and end position in PCS (because the safe zone check expects PCS positions)
  cmd::KinPose startPCS;
  auto res = m_iCmd->get()->toIKinCmd()->runFwdTrafoJobList(m_cmdStartPosACS->get(), startPCS);
  if (job::jobStatusFailed(res))
  {
    auto dia = m_iObjPtr->get()->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                    (res == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_iCmd->get()->getFrame()->getSourceInfo(),
                    __FILE__, __FUNCTION__, __LINE__);
    return res;
  }
  cmd::KinPose endPCS;
  res = m_iCmd->get()->toIKinCmd()->runFwdTrafoJobList(m_cmdEndPosACS->get(), endPCS);
  if (job::jobStatusFailed(res))
  {
    auto dia = m_iObjPtr->get()->getDiagnosis();
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                    (res == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_iCmd->get()->getFrame()->getSourceInfo(),
                    __FILE__, __FUNCTION__, __LINE__);
    return res;
  }

  auto& lines = m_safeZoneLines->getRef().m_lines;
  res = IpoKinAsyncSafeArea::calcAdditionalSafeZoneLines(m_iCmd->get()->toIKinCmd(), startPCS, endPCS, *m_ipo.get(), lines, m_iObjPtr->get()->getDiagnosis());
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Can't calculate additional safe area monitoring lines");
    return res;
  }

  return JobResult::STS_OK;
}

std::string JobObjIpoKinAsync::getJobString( ) const
{
  const double* target = m_cmdEndPosACS->get().m_axes;
  std::string res("moveDirectAsync(");
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (i > 0)
    {
      res += ",";
    }
    res += std::to_string(target[i]);
  }
  res += std::string(",velFact=") + std::to_string(m_cmdDynamicLimits->get().m_vel);
  res += std::string(",accFact=") + std::to_string(m_cmdDynamicLimits->get().m_acc);
  res += std::string(",decFact=") + std::to_string(m_cmdDynamicLimits->get().m_dec);
  res += std::string(",jrkAccFact=") + std::to_string(m_cmdDynamicLimits->get().m_jrkAcc);
  res += std::string(",jrkDecFact=") + std::to_string(m_cmdDynamicLimits->get().m_jrkDec);
  return res + ")";
}

IIpo *JobObjIpoKinAsync::getIpoCopy() const
{
  auto *ipo = new IpoKinAsync();
  auto dynFact = m_cmdDynamicLimits->get();
  ipo::IpoKinAsyncHelper::prepareDynamicFactors(dynFact);

  // set initial parameters
  if (ipoStatusFailed(ipo->init(m_cmdStartPosACS->get().m_axes, m_cmdEndPosACS->get().m_axes, m_kinAxsCfg->get().m_axsCfg, dynFact, m_iObjPtr->get()->getDiagnosis(), m_iObjPtr->get()->getCycleTime())))
  {
    delete ipo;
    return nullptr;
  }

  return ipo;
}

IpoResult JobObjIpoKinAsync::executeAbs(IIpo* ipo, double timeAbs, double& pos, double& vel, double& acc, double& jrk)
{
  return ipo->execute(timeAbs, &pos, &vel, &acc, &jrk);
}

JobResult JobObjIpoKinAsync::prepareAbs(IIpo* ipo)
{
  IpoResult result = ipo->prepare();
  return (ipoStatusFailed(result)) ? JobResult::ERR_MATH : JobResult::STS_OK;
}

JobResult JobObjIpoKinAsync::prepareDriveSLSData()
{

  // get axis SLS from config
  auto master = m_iObjPtr->get()->getMaster();
  auto objMgr = motion::jobs::ExtDepMgr::getInstance()->getObjectManager();
  for (auto idx = 0u; idx < MAX_AXES_PER_KIN; idx++)
  {
    // check for existing slave 
    if (master->isSlaveAssigned(idx))
    {
      const char* slaveName = master->getSlaveName(idx);
      IObj* axsObj = objMgr->findObject(slaveName, ObjectType::AXIS);
      if (!axsObj)
      {
        return JobResult::ERR_NOK;
      }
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
