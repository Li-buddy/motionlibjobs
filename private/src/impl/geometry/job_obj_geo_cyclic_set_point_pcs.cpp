/// @file
///
/// This file is part of the motion library and defines the JobObject for the command KinCyclicSetPointPCS
///
/// SPDX-FileCopyrightText: Copyright (C) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 
//

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_geo_cyclic_set_point_pcs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"

#include "motion/jobs/ext_dep_mgr.h"
#include "motion/base/interface/i_obj_factory.h"

#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/kinematics/defines/kin_basic_types_sdk_basic.h"
#include "../src/motion/common/diagnosis/motion_core_main_diag.h"
#include "../src/motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/common/debug_trace.h"
#include "motion/jobs/interface/i_job_feedgroup.h"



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

JobResult JobObjGeoCyclicSetPointPCS::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if ( !jobList )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

     // job registration for tool offset
  switch ( jobListType )
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] (){ return self->prepCyclicSetPoint(); }, "JobObjGeoCyclicSetPointPCS::prepCyclicSetPoint()", SectionNameList::g_prepGeometry.getID());
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
       jobList->addJob([self = this] (){return self->geoCyclicSetPoint();}, "JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()", SectionNameList::g_geometryPathPCS.getID());
      break;

    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
       jobList->addJob([self = this] () { return self->setCmdEndPosACS(); }, "JobObjGeoCyclicSetPointPCS::setCmdEndPosACS()", SectionNameList::g_execPostProcess.getID());
       break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }
  return result;
}

JobResult JobObjGeoCyclicSetPointPCS::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }
  // outputs of execution joblist
  std::vector<JobResult> results;
  results.push_back(IpoKinPos::registerPublish(handler, &SectionNameList::g_geometryPathPCS, "JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()", &m_ipoKinPos));
  results.push_back(IpoKinVel::registerPublish(handler, &SectionNameList::g_geometryPathPCS, "JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()", &m_ipoKinVel));
  results.push_back(IpoKinAcc::registerPublish(handler, &SectionNameList::g_geometryPathPCS, "JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()", &m_ipoKinAcc));
  results.push_back(IpoKinJrk::registerPublish(handler, &SectionNameList::g_geometryPathPCS, "JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()", &m_ipoKinJrk));
  results.push_back(KinematicsPos::registerPublish(handler, &SectionNameList::g_geometryPathPCS, "JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()", &m_extKinPos));
  results.push_back(cmd::CmdKinPosition::registerPublish(handler, &SectionNameList::g_setCmdEndPosACS, "JobObjGeoCyclicSetPointPCS::setCmdEndPosACS()", &m_cmdEndPosACS));
  auto badRes = std::find_if(results.begin(), results.end(), [] (JobResult res){return jobStatusFailed(res);});
  if (badRes != results.end())
  {
    return *badRes;
  }
  return JobResult::STS_OK;
}

JobResult JobObjGeoCyclicSetPointPCS::registerInputs(IJobDataHandler *handler)
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  
  //// inputs of execution joblist
  results.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoCyclicSetPointPCS::prepCyclicSetPoint()", m_iObjPtr));
  results.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoCyclicSetPointPCS::prepCyclicSetPoint()", m_cmd));
  results.push_back(motion::core::cmd::kin::KinCmdCyclicSetPointPCSData::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoCyclicSetPointPCS::prepCyclicSetPoint()", m_cmdData));
  results.push_back(motion::core::KinStartPos::registerRead(handler, &SectionNameList::g_calcPosACS, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjGeoCyclicSetPointPCS::prepCyclicSetPoint()", m_cmdStartPosACS));
  results.push_back(KinematicsPos::registerRead(handler, &SectionNameList::g_geometryPathACS, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjGeoCyclicSetPointPCS::setCmdEndPosACS", m_currentPosACS));
  results.push_back(motion::core::KinPoseInfoJD::registerRead(handler, &SectionNameList::g_initPrep, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()", m_cmdKinPoseInfo));

  const IJobObjFeedGroupPtr* feedGrpIF {};
  static_cast<void>(IJobObjFeedGroupPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoBase::registerInputs()", feedGrpIF));
  m_iFeedGroup = feedGrpIF ? feedGrpIF->get() : nullptr;

  auto error = std::find_if(results.begin(), results.end(), [] (JobResult res) { return jobStatusFailed(res); });
  if (error != results.end())
  {
    return *error;
  }

  return JobResult::STS_OK;
}

JobResult JobObjGeoCyclicSetPointPCS::prepCyclicSetPoint()
{
  m_kinData = m_iObjPtr->get()->toIObjKin()->getData();
  m_kinCfg = m_iObjPtr->get()->toIObjKin()->getKinCfg();

  m_diagnosis = m_iObjPtr->get()->getDiagnosis();

  //change the startPosition from ACS to PCS
  JobResult jobRes = m_cmd->get()->toIKinCmd()->runFwdTrafoJobList(m_cmdStartPosACS->get(), m_extKinPosPrev, cmd::CoordSys::ACS, cmd::CoordSys::PCS);
  if (job::jobStatusFailed(jobRes))
  {
    m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CYCLIC_SET_POINT_PCS,
                            (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_cmd->get()->getFrame()->getSourceInfo(),
                            __FILE__, __FUNCTION__, __LINE__);
    return jobRes;
  }
  m_cycTime = m_iObjPtr->get()->getCycleTime();

  //create objects for break ramp
  auto objFactory = jobs::ExtDepMgr::getInstance()->getObjFactory();
  IAmCreatable* obj;
  auto factoryRes = objFactory->createObj(ipo::BRAKE_RAMP_SVAJ_ID, ObjFactoryType::HELPER, obj);
  if (objFactoryResultStatusFailed(factoryRes))
  {
    MOTION_CORE_TRACE_ERROR("ObjFactory.createObj(ipo::BRAKE_RAMP_SVAJ_ID) failed: %d", factoryRes);
    return JobResult::ERR_DATA_NOT_EXIST;
  }
  m_breakRamp1DTrajectory.reset(static_cast<ipo::IBrakeRampSVAJ*>(obj));

  factoryRes = objFactory->createObj(spline::POLY_D5_ID, ObjFactoryType::HELPER, obj);
  if (objFactoryResultStatusFailed(factoryRes))
  {
    MOTION_CORE_TRACE_ERROR("ObjFactory.createObj(spline::POLY_D5_ID) failed: %d", factoryRes);
    return JobResult::ERR_DATA_NOT_EXIST;
  }
  m_breakRampPolyFactor.reset(static_cast<spline::IPolynomialD5*>(obj));
  auto* frame = m_cmd->get()->getFrame();
  if (frame)
  {
    frame->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::MOTION_CMD, true);
    frame->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::POST_WAIT_ACTIVE, true);
  }

  return jobRes;
}

JobResult JobObjGeoCyclicSetPointPCS::geoCyclicSetPoint()
{
  JobResult resJob {JobResult::STS_OK};
  cmd::KinPose kinPoseIpo {};

  if (!m_flagActiveBR) [[likely]]
  {
    //read external kinData for cyclicSePointPCS
    kinPoseIpo = geo::kinPoseFromVector(m_kinData->getCyclicSetPointPCS());
  }
  else 
  {
    // ignore the current position and orientation values, because the brake ramp is active
    m_curTimeBR += m_cycTime; // current time for brake ramp; brake ramp starts with time=0
    double factor = (m_curTimeBR < m_dTimeBR) ? m_breakRampPolyFactor->getPointAtCurvePar(m_curTimeBR) : 0.0; // smooth factor transition from 1.0 to 0.0

    kinPoseIpo.m_pose.m_pos = m_extKinPosPrev.m_pose.m_pos + factor * m_posDirBR;

    kinPoseIpo.m_pose.m_ori = m_extKinPosPrev.m_pose.m_ori * Eigen::AngleAxisd(m_oriDirBR.angle() * factor, m_oriDirBR.axis());

    for (size_t idx = 0u; idx < MAX_ADD_CRDS; ++idx)
    {
      kinPoseIpo.m_axes[MAX_POSE_CRDS + idx] = m_extKinPosPrev.m_axes[MAX_POSE_CRDS + idx] + factor * m_axsDirBR[idx];
    }
  }

  // determine ipo dynamics with feedGroup consideration
  cmd::KinPose kinPoseLastFG = m_extKinPosPrev;
  cmd::KinPose kinPoseCurFG = kinPoseIpo;
  if (m_iFeedGroup) [[likely]]
  {
    m_iFeedGroup->stripKinPose(kinPoseLastFG);
    m_iFeedGroup->stripKinPose(kinPoseCurFG);
  }
  double distance = motion::core::geo::kinPoseDistance(kinPoseLastFG, kinPoseCurFG, m_cmdKinPoseInfo->get(), m_kinCfg->getRot2LinConversionFactor());
  double velIpo = distance / m_cycTime;
  double accIpo = (velIpo - m_kinData->getIpoVel()) / m_cycTime;
  double jrkIpo = (accIpo - m_kinData->getIpoAcc()) / m_cycTime;

  //check the stop conditions for the command 
  if (!m_flagActiveBR && ((m_kinData->getVelOverrideData().getActiveOverrideValue() <= motion::core::ipo::STD_IPO_EPS_VEL) || m_kinData->getAbortActive())) [[unlikely]]
  {
    // initialize the brake ramp
    m_curTimeBR = 0.0;
    m_dTimeBR = m_cmdData->get().m_dTimeSyncOut;
    if (m_dTimeBR <= 0.0)
    {
      ipo::IpoResult resIpo = m_breakRamp1DTrajectory->determinePhases(velIpo, accIpo, m_kinCfg->getPathLimDec(), m_kinCfg->getPathLimJerkDec());
      if (ipo::ipoStatusFailed(resIpo))
      {
        MOTION_CORE_TRACE_ERROR("Error at IBrakeRampSVAJ.determinePhases(%E, %E, %E, %E) with ipo res %x", velIpo, accIpo, m_kinCfg->getPathLimDec(), m_kinCfg->getPathLimJerkDec(), resIpo);
      }
      m_dTimeBR = m_breakRamp1DTrajectory->getDTimeTotal();
    }
    // determine factor for brake ramp
    m_breakRampPolyFactor->init(m_dTimeBR, {1.0, 0.0, 0.0, 0.0, 0.0, 0.0});

    m_posDirBR = kinPoseIpo.m_pose.m_pos - m_extKinPosPrev.m_pose.m_pos;
    m_oriDirBR = m_extKinPosPrev.m_pose.m_ori.conjugate() * kinPoseIpo.m_pose.m_ori;
    for (size_t idx = 0u; idx < MAX_ADD_CRDS; ++idx)
    {
      m_axsDirBR[idx] = kinPoseIpo.m_axes[MAX_POSE_CRDS + idx] - m_extKinPosPrev.m_axes[MAX_POSE_CRDS + idx];
    }

    m_flagActiveBR = true;
  }

  // check cmd finished
  if (m_flagActiveBR && geo::cmpKinPoseEql(kinPoseIpo, m_extKinPosPrev)) [[unlikely]]
  {
    m_cmd->get()->getFrame()->setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::POST_WAIT_ACTIVE, false);
    auto prepTrigger = motion::jobs::ExtDepMgr::getInstance()->getPreparationTrigger();
    if (prepTrigger)
    {
      //Trigger preparation. After a postWait it could be possible that the preparation do not wakeup.
      MOTION_CORE_TRACE_MESSAGE("Command SetCyclicSetPoint trigger the preparation");
      prepTrigger();
    }

    // if the current kinPose is equal to the previous kinPose, then stop the brake ramp
    resJob = JobResult::STS_CMD_FINISHED;
  }

  // set local data to jobData
  m_ipoKinPos.set(kinPoseIpo);
  m_extKinPos.set(kinPoseIpo);
  m_ipoKinVel.set(velIpo);
  m_ipoKinAcc.set(accIpo);
  m_ipoKinJrk.set(jrkIpo);
  m_extKinPosPrev = kinPoseIpo;
  return resJob;
}

JobResult JobObjGeoCyclicSetPointPCS::setCmdEndPosACS()
{
  m_cmdEndPosACS.getRef() = m_currentPosACS->get();
  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjGeoCyclicSetPointPCS::createNew() const
{
  return new JobObjGeoCyclicSetPointPCS();
}

motion::core::IAmCreatable::IDType JobObjGeoCyclicSetPointPCS::getID() const
{
  return "motion::core::job::JobObjGeoCyclicSetPointPCS";
}

std::string JobObjGeoCyclicSetPointPCS::getJobString( ) const
{
  return std::string("cyclicSetPointPCS");
}
