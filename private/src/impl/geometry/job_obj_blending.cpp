// ---------------------------------------------------------------------------
//
//! @file       job_obj_blending.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the job object for
//! linear paths.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <format>
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_job_section_mgr.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/base/types/i_container.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/math/interface/i_ipo.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/base/interface/unit_helper.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "job_obj_blending.h"
#include "motion/common/debug_trace.h"
#include "motion/jobs/interface/i_look_ahead.h"

#include "motion/jobs/interface/i_job_obj_ipo_kin.h"   // required to get the active ipo with all parameters
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/jobs/interface/i_geometry_read_write.h"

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

// the job object ID of Blending
constexpr const char* BLENDING_JOB_NAME = "motion::core::job::JobObjBlending";

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobResult JobObjBlending::checkParameter( const motion::core::IContainer* optValues, motion::core::dia::IDia *diagnosis ) const
{
  auto param = motion::core::cmd::OptBlending::safeCast( optValues );
  if ( !param )
  {
    diagnosis->clear( );
    diagnosis->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_BLENDING, DETAILED_DIAG_CMD_OPT_INVALID_PARAM, __FILE__, __FUNCTION__, __LINE__ );
    diagnosis->setDescription( "CmdOpt: Blending" );
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // check if parameters are valid
  if ( ( param->get( ).m_d1 < 0.0 ) || ( param->get( ).m_d2 < 0.0 ) )
  {
    diagnosis->clear( );
    diagnosis->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_BLENDING, DETAILED_DIAG_BLEND_NEG_PARAMETER, __FILE__, __FUNCTION__, __LINE__ );
    double d1 {param->get().m_d1};
    double d2 {param->get().m_d2};
    const char* abbr {""};
    (void)UnitHelper::convertFromSI(UnitValueType::POSITION, m_iObj->toIObjKin()->getKinCfg()->getUnitCfg()->getCfg(), abbr, d1, d2);
    diagnosis->setDescriptionFmt( "D1=%0.3f %s, D2=%0.3f %s", d1, abbr, d2, abbr);
    return JobResult::ERR_NOK;
  }

  return JobResult::STS_OK;
}

JobResult JobObjBlending::setJobData(const motion::core::IContainer *optValues)
{
  auto param = motion::core::cmd::OptBlending::safeCast( optValues );
  if ( !param )
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  m_blendingData = *param;
  return JobResult::STS_OK;
}
const motion::core::IContainer* JobObjBlending::getJobData() const
{
  return &m_blendingData;
}

JobResult JobObjBlending::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->calcAdditionalSafeZoneLineJob(); }, "JobObjBlending::calcAdditionalSafeZoneLineJob()", SectionNameList::g_safeZoneMod.getID());
    jobList->addJob([self = this]() { return self->enforceFullStopJob(); }, "JobObjBlending::enforceFullStopJob()", SectionNameList::g_dynamicsPreparationInit.getID());
    jobList->addJob([self = this]() { return self->calcSwitchTimeJob(); }, "JobObjBlending::calcSwitchTimeJob()", SectionNameList::g_prepBlending.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    jobList->addJob([self = this]() { return self->execBlendingJob(); }, "JobObjBlending::execBlendingJob()", SectionNameList::g_execBlending.getID() );
    break;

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

JobResult JobObjBlending::registerOutputs( IJobDataHandler *handler )
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IpoKinPos::registerPublish( handler, &SectionNameList::g_execBlending, "JobObjBlending::execBlendingJob()", &m_blendKinPos ));
  result.push_back(IpoKinVel::registerPublish( handler, &SectionNameList::g_execBlending, "JobObjBlending::execBlendingJob()", &m_blendKinVel ));
  // might be written by an other JobObject already --> ignore the result
  (void)StopAtCmdEnd::registerPublish(handler, &SectionNameList::g_dynamicsPreparationInit, "JobObjBlending::enforceFullStopJob()", &m_stopAtCmdEnd);
  result.push_back(NoBlendingToPrevCmd::registerPublishMutable(handler, &SectionNameList::g_cmdData, "JobObjBlending::execBlendingJob()", m_noBlendToPrevCmd));
  result.push_back(BlendingPostCmdJD::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjBlending::setSwitchLength()", &m_isBlendingPostCmd));
  result.push_back(BlendingPreCmdJD::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjBlending::setSwitchLength()", &m_isBlendingPreCmd));

  return checkResultsVector(result);
}

JobResult JobObjBlending::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IJobObjIpoKinPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjBlending::calcBlendTimes()", m_currentIpoJobObject));
  if (JobResult::ERR_DATA_NEVER_WRITTEN == result.back())
  {
    // JobResult::ERR_DATA_NEVER_WRITTEN means, that there is no ipo in this command -> we do no blending, but also no error
    return JobResult::STS_OK;
  }
  result.push_back(SafeZoneLines::registerReadMutable(handler, &SectionNameList::g_safeZoneMod, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjBlending::calcAdditionalSafeZoneLineJob()", m_safeZoneLines));
  if ((JobResult::ERR_DATA_READ_TOO_EARLY == result.back()) || (JobResult::ERR_DATA_NEVER_WRITTEN == result.back()))
  {
    // JobResult::ERR_DATA_READ_TOO_EARLY or JobResult::ERR_DATA_NEVER_WRITTEN means, that there is no safe zone check in this command -> no calculation of additional line, but also no error
    // ERR_DATA_READ_TOO_EARLY: SafeZoneLines not published before section g_safeZoneMod but already published in g_safeZoneMod
    // therefore, we remove this error code
    result.pop_back();
  }

  // required interfaces
  const ICmdPtr* iCmd {};
  result.push_back(ICmdPtr::registerRead( handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjBlending::calcSwitchTimeJob()", iCmd ));
  const IObjPtr* iObj {};
  result.push_back(IObjPtr::registerRead( handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjBlending::determineStartPos()", iObj ));
  result.push_back(IpoKinPos::registerRead(handler, &SectionNameList::g_execBlending, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjBlending::execBlendingJob() second", m_ipoKinPos));
  result.push_back(IpoKinVel::registerRead(handler, &SectionNameList::g_execBlending, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjBlending::execBlendingJob() second", m_ipoKinVel));
  result.push_back(InterpolatedLength::registerRead(handler, &SectionNameList::g_execBlending, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjBlending::execBlendingJob()", m_ipoLength));
  result.push_back(CmdTransitionLimit::registerRead(handler, &SectionNameList::g_prepCmdTransition,SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjBlending::execBlendingJob()", m_cmdTransLim));
  if (motion::core::job::JobResult::ERR_DATA_NEVER_WRITTEN == result.back())
  {   // ERR_DATA_NEVER_WRITTEN means that no cont motion is active (no transition velocity).That is ok.Remove the ERR_DATA_NEVER_WRITTEN from the result vector.
      result.pop_back();
  }
  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    return *badRes;
  }

  m_iCmd = iCmd->get();
  m_iObj = iObj->get();

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjBlending::createNew() const
{
  return new JobObjBlending();
}

motion::core::IAmCreatable::IDType JobObjBlending::getID() const
{
  return BLENDING_JOB_NAME;
}

bool JobObjBlending::getOlderBlending( )
{
  // if this job object is the first one in a sequence, then do not call a possible job object in the previous command, since we do not want to blend between them
  // motion decision 62: https://inside-docupedia.bosch.com/confluence/x/ERuSdw
  if ((job::OptMetaInfo::OPT_ONCE_FIRST == m_optMetaInfo) || (job::OptMetaInfo::OPT_PERM_FIRST == m_optMetaInfo) || (job::OptMetaInfo::OPT_ONCE_AND_PERM_FIRST == m_optMetaInfo))
  {
    return false;
  }

  const cmd::ICmdFrame *myFrame = m_iCmd->getFrame( );
  if ( !myFrame )
  {
    return false;
  }

  cmd::ICmdFrame *olderFrame = myFrame->getOlder( );
  if ( !olderFrame )
  {
    MOTION_CORE_TRACE_MESSAGE("cmdID %" PRIu64 ": No older frame found", m_iCmd->getFrame()->getId());
    return false;
  }

  // olderFrame points to the previous command
  m_oldCmd = olderFrame->getCommand( );

  // try to get a pointer to the blending job object
  m_oldBlend = static_cast<JobObjBlending *>( m_oldCmd->getJobObject( getID( ) ) );
  if (!m_oldBlend)
  {
    MOTION_CORE_TRACE_MESSAGE("cmdID %" PRIu64 ": no blending in older command (with ID %" PRIu64 ")", m_iCmd->getFrame()->getId(), olderFrame->getId());
  }
  else
  {
    MOTION_CORE_TRACE_MESSAGE("cmdID %" PRIu64 ": blending in older command (with ID %" PRIu64 ") found with D1=%0.4f; D2=%0.4f",
                              m_iCmd->getFrame()->getId(), olderFrame->getId(), m_oldBlend->getParam().get().m_d1, m_oldBlend->getParam().get().m_d2);
  }

  const IGeometryReadPtr* iPathGeoPtr {};
  JobResult result = IGeometryReadPtr::readWhenAvailable(m_oldCmd->getJobDataHandler(), &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, iPathGeoPtr);
  if (jobStatusFailed(result) || !iPathGeoPtr)
  {
    MOTION_CORE_TRACE_MESSAGE("cmdID %" PRIu64 ": no Geometry interface in older command (with ID %" PRIu64 "), Res=0x%x", m_iCmd->getFrame()->getId(), olderFrame->getId(), result);
  }
  else
  {
    m_oldGeometryRead = iPathGeoPtr->get();
  }
  
  return (m_oldBlend && m_oldGeometryRead);
}

JobResult JobObjBlending::calcAdditionalSafeZoneLineJob()
{
  const IGeometryReadPtr* iPathGeoPtr {};
  if (!m_currentIpoJobObject || m_noBlendToPrevCmd.get() || !getOlderBlending() || !m_oldBlend || !m_oldCmd || (m_oldCmd->getState() == cmd::CmdState::CMD_STATE_DONE) ||
      jobStatusFailed(IGeometryReadPtr::readWhenAvailable(m_iCmd->getJobDataHandler(), &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, iPathGeoPtr)))
  {
    // there is no ipo in this command -> no blending
    // OR blending was just switched on in this command -> nothing to do
    m_doBlendingToPrevCmd = false;   // this member will be used in later jobs
    return JobResult::STS_OK;
  }

  m_doBlendingToPrevCmd = true;   // this member will be used in later jobs
  m_myGeometryRead = iPathGeoPtr->get();

  // get blending parameters of old command
  double d1Old = m_oldBlend->getParam().get().m_d1;
  double d2Old = m_oldBlend->getParam().get().m_d2;

  // determine interpolation lengths, that are based on D1/D2
  auto res = KinBlendP2PHelper::calculateInterpolationLength(*m_oldGeometryRead, *m_oldCmd->toIKinCmd(), d1Old, false, m_ipoLengthOldCmd);
  if (jobStatusFailed(res))
  {
    // NOT_REACHABLE cannot happen here, because we either calculate in ACS and do a FwdTrafo or we already calculate in PCS and don't do a trafo at all
    MOTION_CORE_TRACE_ERROR("Calculation of interpolation length for old command failed with error 0x0%x", res);
    return res;
  }
  res = KinBlendP2PHelper::calculateInterpolationLength(*m_myGeometryRead, *m_iCmd->toIKinCmd(), d2Old, true, m_ipoLengthMyCmd);
  if (jobStatusFailed(res))
  {
    // NOT_REACHABLE cannot happen here, because we either calculate in ACS and do a FwdTrafo or we already calculate in PCS and don't do a trafo at all
    MOTION_CORE_TRACE_ERROR("Calculation of interpolation length for my command failed with error 0x0%x", res);
    return res;
  }

  if (!m_safeZoneLines || (d1Old < ipo::STD_IPO_IN_POS) || (d2Old < ipo::STD_IPO_IN_POS))
  {
    // there is no safe zone check in this command -> no calculation of additional line   OR
    // calculation of additional safe zone line makes no sense -> nothing to do
    return JobResult::STS_OK;
  }

  cmd::KinPose addLineStart;
  cmd::KinPose addLineEnd;
  if (getBlendSwitchPoint(m_oldCmd->toIKinCmd(), m_ipoLengthOldCmd, addLineStart) &&
      getBlendSwitchPoint(m_iCmd->toIKinCmd(), m_ipoLengthMyCmd, addLineEnd))
  {
    // the line start and end is in ACS, but we require it in PCS --> call fwd trafo
    cmd::SafeZoneLineT addLine;
    JobResult resOldCmd {};
    if (jobStatusFailed(resOldCmd = m_oldCmd->toIKinCmd()->runFwdTrafoJobList(addLineStart, addLine.m_start, cmd::CoordSys::ACS, cmd::CoordSys::PCS)) ||
        jobStatusFailed(res = m_iCmd->toIKinCmd()->runFwdTrafoJobList(addLineEnd, addLine.m_end, cmd::CoordSys::ACS, cmd::CoordSys::PCS)))
    {
      auto soureInfo = jobStatusFailed(resOldCmd) ? m_oldCmd->getFrame()->getSourceInfo() : m_iCmd->getFrame()->getSourceInfo(); //get the source info from the command which has an error
      res = jobStatusFailed(resOldCmd) ? resOldCmd : res; //set the result which has an error to variable res
      auto dia = m_iObj->getDiagnosis();
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST, (res == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR,
                      soureInfo, __FILE__, __FUNCTION__, __LINE__);
      MOTION_CORE_TRACE_ERROR("Forward transformation failed with error 0x0%x", static_cast<std::uint32_t>(res));
      return res;
    }
    // add additional safe zone line to output
    m_safeZoneLines->getRef().m_lines.push_back(addLine);
  }

  return JobResult::STS_OK;
}

bool JobObjBlending::getBlendSwitchPoint(cmd::kin::IKinCmd* cmd, double way, cmd::KinPose& dest)
{
  auto result = cmd->runGeometryJobListReentrant(way, dest, cmd::CoordSys::ACS);
  if (jobStatusFailed(result))
  {
    MOTION_CORE_TRACE_ERROR("Geometry JobList call failed with error 0x0%x", static_cast<std::uint32_t>(result));
    return false;
  }
  return true;
}


JobResult JobObjBlending::getBlendTime(double ipoLength, double maxIpoLength, double highTime, bool isOld, motion::core::ipo::IIpo *ipo, const motion::core::IJobObjIpoKinPtr* ipoJO, double &dTime ) const
{
  double totalTime = highTime;
  double cycleQuarter = m_iObj->getCycleTime( ) * 0.25;
  double lowTime = 0.0;
  double lowWay = 0.0;
  double highWay = maxIpoLength;
  while ( highTime - lowTime > cycleQuarter)
  {
    double testTime1 = ( highTime - lowTime ) / ( highWay - lowWay ) * ( ipoLength - lowWay ) + lowTime;
    double testTime2 = ( highTime + lowTime ) * 0.5;
    const double weight = 0.75;
    double testTime = testTime1 * weight + testTime2 * ( 1.0 - weight );
    double testWay;
    double vel;
    double acc;
    double jrk;
    ipo::IpoResult res = ipoJO->get()->executeAbs(ipo, testTime, testWay, vel, acc, jrk );
    if ( ipo::ipoStatusFailed( res ) )
    {
      return JobResult::ERR_MATH;
    }

    if ( testWay < ipoLength)
    {
      lowTime = testTime;
      lowWay = testWay;
    }
    else
    {
      highTime = testTime;
      highWay = testWay;
    }
  }
  dTime = isOld ? lowTime + m_iObj->getCycleTime() * 0.5 : lowTime - m_iObj->getCycleTime() * 0.5;
  dTime = std::clamp(dTime, 0.0, totalTime);
  return JobResult::STS_OK;
}

JobResult JobObjBlending::getBlendTime( double ipoLength, double maxIpoLength, bool isOld, motion::core::ipo::IIpo *ipo, const motion::core::IJobObjIpoKinPtr* ipoJO, double &dTime ) const
{
  if ( fabs(ipoLength) < ipo::STD_IPO_IN_POS )
  {
    dTime = 0.0;
    return JobResult::STS_OK;
  }

  double totalTime = ipo->getTotalTime( );

  if ( ipoLength + ipo::STD_IPO_IN_POS > maxIpoLength )
  {
    dTime = totalTime;
    return JobResult::STS_OK;
  }

  // we have to iterate
  return getBlendTime( ipoLength, maxIpoLength, totalTime, isOld, ipo, ipoJO, dTime );
}

JobResult JobObjBlending::calcBlendTime( motion::core::cmd::ICmd *oldCmd, JobObjBlending *oldBlend )
{
  const IJobObjIpoKinPtr *lastIpoJO;
  JobResult result = IJobObjIpoKinPtr::readWhenAvailable( oldCmd->getJobDataHandler( ), &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, lastIpoJO );
  if ( jobStatusFailed( result ) )
  {
    // there is no ipo in the old command --> no blending available
    return JobResult::STS_OK;
  }

  // get local copies of both ipo objects and initialize data
  motion::core::ipo::IIpo *lastIpo = lastIpoJO->get()->getIpoCopy();
  motion::core::ipo::IIpo *thisIpo = m_currentIpoJobObject->get()->getIpoCopy();

  lastIpoJO->get()->prepareAbs(lastIpo);
  m_currentIpoJobObject->get()->prepareAbs(thisIpo);

  double maxIpoLengthOld;
  m_oldGeometryRead->getGeoIpoLength(maxIpoLengthOld);
  double maxIpoLengthMy;
  m_myGeometryRead->getGeoIpoLength(maxIpoLengthMy);

  double d1Time;
  double d2Time;
  JobResult res1 = getBlendTime( m_ipoLengthOldCmd, maxIpoLengthOld, true, lastIpo, lastIpoJO, d1Time );
  JobResult res2 = getBlendTime( m_ipoLengthMyCmd, maxIpoLengthMy, false, thisIpo, m_currentIpoJobObject, d2Time );
  delete thisIpo;
  thisIpo = nullptr;

  if ( jobStatusFailed( res1 ) || jobStatusFailed( res2 ) )
  {
    delete lastIpo;
    return jobStatusFailed( res1 ) ? res1 : res2;
  }

  d1Time = lastIpo->getTotalTime( ) - d1Time;
  double switchTime = std::min( d1Time, d2Time );
  // calculate the interpolated length on the first command for the switchTime
  double switchLength;
  double dummy;
  lastIpoJO->get()->executeAbs(lastIpo, lastIpo->getTotalTime() - switchTime, switchLength, dummy, dummy, dummy);
  delete lastIpo;
  lastIpo = nullptr;

  // write the switch time into the old blending job object
  oldBlend->setSwitchLength(switchLength);
  MOTION_CORE_TRACE_MESSAGE("cmdID %" PRIu64 ": setting switch length of older command (with ID %" PRIu64 ") to %0.4f",
                            m_iCmd->getFrame()->getId(), m_oldCmd->getFrame()->getId(), switchLength);
  // and enable, that this command will do some blending
  m_active = true;
  m_isBlendingPostCmd.getRef() = true;

  const motion::core::cmd::CmdKinPosition *oldTargetPos;
  result = motion::core::cmd::CmdKinPosition::readWhenAvailable( oldCmd->getJobDataHandler( ), &SectionNameList::g_prepBlending, SectionMatchMode::MATCH_SECTION_BEFORE, oldTargetPos );
  if ( jobStatusFailed( result ) )
  {
    return result;
  }
  m_oldTargetPos = oldTargetPos->get( );
  MOTION_CORE_TRACE_MESSAGE("cmdID %" PRIu64 ": got target position of older command (with ID %" PRIu64 ") as %0.4f; %0.4f; %0.4f",
                            m_iCmd->getFrame()->getId(), m_oldCmd->getFrame()->getId(), m_oldTargetPos.m_axes[0], m_oldTargetPos.m_axes[1], m_oldTargetPos.m_axes[2]);

  return JobResult::STS_OK;
}

JobResult JobObjBlending::calcSwitchTimeJob( )
{
  if (!m_doBlendingToPrevCmd)
  {
    // there is no blending in this command
    return JobResult::STS_OK;
  }

  JobResult result = calcBlendTime( m_oldCmd, m_oldBlend );
  if ( jobStatusFailed( result ) )
  {
    auto dia = m_iObj->getDiagnosis( );
    double d1 {m_blendingData.get().m_d1};
    double d2 {m_blendingData.get().m_d2};
    const char* abbr {""};
    (void)UnitHelper::convertFromSI(UnitValueType::POSITION, m_iObj->toIObjKin()->getKinCfg()->getUnitCfg()->getCfg(), abbr, d1, d2);
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_BLENDING, DETAILED_DIAG_BLEND_MATH_ERROR, m_iCmd->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                    "D1=%0.3f %s, D2=%0.3f %s", d1, abbr, d2, abbr);
    return result;
  }

  return JobResult::STS_OK;
}


JobResult JobObjBlending::enforceFullStopJob()
{
  m_stopAtCmdEnd.set(false);

  // determine, if we do a blending to the next command (in this case, we have to enforce a full stop at the end of this command)
  // Algorithm:
  //   do look ahead for one command
  //   (this will prepare the next command on the same section as this job --> so the information, if a blending should be done is determined and put into m_doBlendingToPrevCmd)
  //   read the follwing command
  //     get the JobObject blending from the following command
  //     read m_doBlendingToPrevCmd from this job object (of the following command)


  // get look ahead helper
  auto lookAhead = m_iObj->getLookAhead();

  if (!m_currentIpoJobObject || !lookAhead)
  {
    // there is no ipo in this command -> no blending
    return JobResult::STS_OK;
  }

  IJobDataHandler* jdh;
  lookAhead->init(m_iCmd);
  auto res = lookAhead->requireAndGetNextData(jdh);
  if (jobStatusIsReturnAfterAnyLookAhead(res))
  {
    // there is no following command -> we are done (because there can't be a command transition)
    return jobStatusIsReturnAfterSucessfulLookAhead(res) ? res : JobResult::STS_OK;
  }
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Lookahead of blending failed with result 0x0%x", static_cast<std::uint32_t>(res));
    return res;
  }
  auto followingCmd = lookAhead->getNewestCmd();
  if (followingCmd)
  {
    const JobObjBlending* followingBlending = static_cast<const JobObjBlending*>(followingCmd->getJobObject(getID()));
    if (followingBlending && followingBlending->m_doBlendingToPrevCmd)
    {
      // there is a blending in the following command -> we have to enforce a full stop at the command transition
      m_stopAtCmdEnd.set(true);
    }
  }

  return JobResult::STS_OK;
}

bool JobObjBlending::isSingleBlockActive() const
{
  // In CEM single block mode (CEM_SINGLE or CEM_AUTOMATIC_PRESELECTED), blending must not happen:
  // the command must always reach its "edge" (end of path) instead of switching early.
  const auto cemState = m_iObj->getObjData().getCEMData().getStateMachine().getState();
  return (cemState == motion::core::data::CEMState::CEM_SINGLE) ||
         (cemState == motion::core::data::CEMState::CEM_AUTOMATIC_PRESELECTED);
}

JobResult JobObjBlending::execBlendingJob( )
{
  if (!m_blendingFirstTimeShown)
  {
    MOTION_CORE_TRACE_MESSAGE("Tick %" PRIu64 ", cmdID %" PRIu64 ": Blending was called first time, switchLength=%0.4f",
                              m_iObj->getExecTick(), m_iCmd->getFrame()->getId(), m_switchLength.value_or(1E10));
    m_blendingFirstTimeShown = true;
  }

  // assume no blending, so copy the ipo pos
  m_blendKinPos.set( m_ipoKinPos->get( ) );
  m_blendKinVel.set( m_ipoKinVel->get( ) );

  if (!m_currentIpoJobObject || !m_currentIpoJobObject->get( ) )
  {
    // there is no ipo in this command -> no blending
    return JobResult::STS_OK;
  }

  if (isSingleBlockActive())
  {
    if (!m_singleBlockSuppressionShown)
    {
      MOTION_CORE_TRACE_MESSAGE("Tick %" PRIu64 ", cmdID %" PRIu64 ": Blending suppressed (CEM SingleBlock active)",
                                m_iObj->getExecTick(), m_iCmd->getFrame()->getId());
      m_singleBlockSuppressionShown = true;
    }
    return JobResult::STS_OK;
  }

  // part 1: check, if we should switch the commands
  // Do a switch only, if the switchlength have ever been set (by the following command).
  JobResult result = JobResult::STS_OK;
  if (m_switchLength && (m_ipoLength->get() >= m_switchLength.value()))
  {
    if (!m_switchTraceShown)
    {
      MOTION_CORE_TRACE_MESSAGE("Tick %" PRIu64 ", cmdID %" PRIu64 ": Blending switch, ipoLength=%0.4f, switchLength=%0.4f",
                                m_iObj->getExecTick(), m_iCmd->getFrame()->getId(), m_ipoLength->get(), m_switchLength.value());
      m_switchTraceShown = true;
    }
    // should switch the command
    result = JobResult::STS_SWITCH_CMD;
  }

  // part 2: do the blending (from the second command)

  if ( m_active )
  {
    if (!m_recursiveCallShown)
    {
      MOTION_CORE_TRACE_MESSAGE("Tick %" PRIu64 ", cmdID %" PRIu64 ": Blending calls recursive command with ID=%" PRIu64,
                                m_iObj->getExecTick(), m_iCmd->getFrame()->getId(), m_oldCmd->getFrame()->getId());
      m_recursiveCallShown = true;
    }

    // when in Blending, we always have the full cycle time for the older command
    m_iObj->setRemainingCycleTime(m_iObj->getCycleTime());
    cmd::CmdResult cmdRes = m_oldCmd->executeRecursive( );

    if (cmd::cmdStatusFailed(cmdRes))
    {
      // diagnosis data should be filled in the old command
      return JobResult::ERR_NOK;
    }

    // check if the previous command is still blending.
    if (cmdRes == cmd::CmdResult::STS_SWITCH_CMD)
    { //previous command is still blending

      //check if the current command is ready to switch to the next command for blending.
      if (result == JobResult::STS_SWITCH_CMD)
      { //We can switch to the next command for blending. But we can't set the current command to done, because
        //the previous command is still blending.
        result = JobResult::STS_DO_SWITCH_DONT_FINISH;
      }
      else
      { //We can't switch to the next command and we can't set the current command to done, because
        //the previous command is still blending.
        result = JobResult::STS_DONT_SWITCH_DONT_FINISH;
        //Switch to next command is not possible -> check if this command has completed its entire way and has a end velocity > 0.0.
        if (!isSuppressSwitchCmdOk())
        {
          return JobResult::ERR_NOK;
        }

      }
    }

    const JobObjBlending* blendObjTmp = m_oldBlend;
    std::uint32_t cntActiveBlendings = 1; //This command is in a active blending.

    //check the active blendings. But do not check more than allowed.
    while((blendObjTmp->m_active) && (cntActiveBlendings < BLENDINGS_MAX))
    {
      ++cntActiveBlendings;
      blendObjTmp = blendObjTmp->m_oldBlend;
    }

    if (cntActiveBlendings >= BLENDINGS_MAX)
    { //The maximum of allowed active blendings is reached.
      //Do not switch to the next command and do not finish this command.
      result = JobResult::STS_DONT_SWITCH_DONT_FINISH;
    }

    cmd::KinPose &blended = m_blendKinPos.getRef( );          // destination for blended position
    const cmd::KinPose &newIpoPos = m_ipoKinPos->get( );      // interpolated position of my command (without blending yet)
    const cmd::KinPose &oldIpoPos = m_oldBlend->getBlendedPos();   // calculated position of the old command
    if ( cmd::CmdState::CMD_STATE_DONE == m_oldCmd->getState( ) )
    {
      MOTION_CORE_TRACE_MESSAGE("Tick %" PRIu64 ", cmdID %" PRIu64 ": Recursive blending call of command with ID=%" PRIu64 " finished with DONE",
                                m_iObj->getExecTick(), m_iCmd->getFrame()->getId(), m_oldCmd->getFrame()->getId());
      MOTION_CORE_TRACE_MESSAGE("own pos %0.4f, %0.4f, %0.4f; oldBlendedPos %0.4f, %0.4f, %0.4f",
                                newIpoPos.m_axes[0], newIpoPos.m_axes[1], newIpoPos.m_axes[2], oldIpoPos.m_axes[0], oldIpoPos.m_axes[1], oldIpoPos.m_axes[2]);
      m_active = false;
      m_isBlendingPostCmd.getRef() = false;
      blended = newIpoPos;
    }
    else
    {
      for ( std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i )
      {
        blended.m_axes[i] = newIpoPos.m_axes[i] + oldIpoPos.m_axes[i] - m_oldTargetPos.m_axes[i];
      }

      if (!m_blendingActiveShown)
      {
        MOTION_CORE_TRACE_MESSAGE("Blending is active; own pos %0.4f, %0.4f, %0.4f; oldBlendedPos %0.4f, %0.4f, %0.4f; oldTargetPos %0.4f, %0.4f, %0.4f; finalBlendedPos %0.4f, %0.4f, %0.4f",
                                  newIpoPos.m_axes[0], newIpoPos.m_axes[1], newIpoPos.m_axes[2], oldIpoPos.m_axes[0], oldIpoPos.m_axes[1], oldIpoPos.m_axes[2],
                                  m_oldTargetPos.m_axes[0], m_oldTargetPos.m_axes[1], m_oldTargetPos.m_axes[2], blended.m_axes[0], blended.m_axes[1], blended.m_axes[2]);
        m_blendingActiveShown = true;
      }
    }

    m_blendKinVel.set( std::max( m_oldBlend->getBlendedVel( ), m_ipoKinVel->get( ) ) );
  }

  return result;
}

const motion::core::cmd::OptBlending &JobObjBlending::getParam( ) const
{
  return m_blendingData;
}

const motion::core::cmd::KinPose &JobObjBlending::getBlendedPos( ) const
{
  return m_blendKinPos.get( );
}

const double &JobObjBlending::getBlendedVel( ) const
{
  return m_blendKinVel.get( );
}

void JobObjBlending::setSwitchLength( double newLength )
{
  m_switchLength = newLength;
  m_isBlendingPreCmd.getRef() = true; 
}

std::string JobObjBlending::getJobString( ) const
{
  return std::format("blending(D1={:g},D2={:g})", m_blendingData.get().m_d1, m_blendingData.get().m_d2);
}

JobResult JobObjBlending::setCmdOptMetaInfo(const OptMetaInfo optMetaInfo)
{
  m_optMetaInfo = optMetaInfo;
  return JobResult::STS_OK;
}

OptMetaInfo JobObjBlending::getCmdOptMetaInfo() const
{
  return m_optMetaInfo;
}


bool JobObjBlending::isSuppressSwitchCmdOk()
{
  //check if this command has completed its entire way and has a end velocity > 0.0. In this case an error must be generated.
  double wayIpoMax;
  m_myGeometryRead->getGeoIpoLength(wayIpoMax);
  if (std::fabs(wayIpoMax - m_ipoLength->get()) < core::geo::STD_GEO_MIN_CMD_IPO_WAY) // check if the command has completed its entire way  
  { //complete way is done -> check if a transition end velocity > 0.0 exist. 
    auto transVel = (m_cmdTransLim) ? m_cmdTransLim->get() : cmd::CmdTransitionLimitT {0.0, 0.0};
    if (transVel.m_velLimitEnd > ipo::STD_STAND_STILL_VEL)
    { 
      auto dia = m_iObj->getDiagnosis();
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_BLENDING, DETAILED_DIAG_BLEND_SWITCH_CMD_BLOCKED_END_VEL_EXIST, m_iCmd->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
      MOTION_CORE_TRACE_ERROR("Blending failed: Post corner command has completed its entire way with transition end velocity > 0 and can not switch to following command because its still blending with the pre corner command. cmdID: %" PRIu64", cmdSubID: %" PRIu64", transEndVel=%g",
                              m_iCmd->getFrame()->getId(), m_iCmd->getFrame()->getSubId(), transVel.m_velLimitEnd);
      return false;
    }
  }
  return true;
}
