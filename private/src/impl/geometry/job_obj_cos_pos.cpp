// ---------------------------------------------------------------------------
//
//! @file       job_cos_pos.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2020
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the job object for
//! kinematics coordinate system update.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <array>

#include "job_obj_cos_pos.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/base/defines/math_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/base/modulo/modulo.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_obj.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/jobs/interface/kin_basic_helper.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/jobs/interface/i_geometry_read.h"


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

JobResult JobObjCosPos::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if ( !jobList )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // job registration for tool offset
  switch ( jobListType )
  {
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
      if (m_IpoKinPosGeometry && m_IpoKinPosFinal)
      {
        jobList->addJob([self = this] () { return self->updateIpoKinData(); }, "JobObjCosPos::updateIpoKinData()", SectionNameList::g_execFinal.getID()); //update cos data at the execution end
      }
      break;

    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
      if (m_IpoKinPosGeometry && m_IpoKinPosFinal)
      {
        jobList->addJob([self = this] () { return self->buildUpdateFuncVector(); }, "JobObjCosPos::updateIpoKinData()", SectionNameList::g_checkGeo.getID()); //generate update function vector
      }
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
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

JobResult JobObjCosPos::registerInputs(IJobDataHandler *handler)
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // inputs of execution joblist
  JobResult result = ObjKinData::registerRead (handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjCosPos::updateIpoKinData()", m_kinData);
  if ( jobStatusFailed (result) )
  {
    return result;
  }

  // inputs of execution joblist
  result = motion::core::ICmdPtr::registerRead (handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjCosPos::updateIpoKinData()", m_cmd);
  if ( jobStatusFailed (result) )
  {
    return result;
  }

  result = IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjBlending::determineStartPos()", m_iObjPtr);
  if (jobStatusFailed(result))
  {
    return result;
  }

  // geometry read interface
  result = IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoBase::registerOutputs()", m_iGeoReadItfPtr);
  if (jobStatusFailed(result) && (result != motion::core::job::JobResult::ERR_DATA_NEVER_WRITTEN))
  {
    return result;
  }
  
  // IpoKinPos input at the end of the exec geometry section 
  result = IpoKinPos::registerRead(handler, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjCosPos::updateIpoKinData()", m_IpoKinPosGeometry);
  if (jobStatusFailed(result))
  {
    return JobResult::STS_OK;
  }

  // IpoKinPos input at the end of the exec section 
  result = IpoKinPos::registerRead(handler, &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjCosPos::updateIpoKinData()", m_IpoKinPosFinal);
  if (jobStatusFailed(result))
  {
    return JobResult::STS_OK;
  }
  
  // inputs of execution joblist
  (void) KinematicsPos::registerRead (handler, &SectionNameList::g_geometryMCSReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjCosPos::updateIpoKinData()", m_mcsIpoPos);
  
  // inputs of execution joblist
  (void) KinematicsPos::registerRead (handler, &SectionNameList::g_geometryWCSReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjCosPos::updateIpoKinData()", m_wcsIpoPos);
  

  // inputs of execution joblist
  (void) KinematicsPos::registerRead (handler, &SectionNameList::g_geometryPCSReady, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjCosPos::updateIpoKinData()", m_pcsIpoPos);
  

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjCosPos::createNew() const
{
  return new JobObjCosPos();
}

motion::core::IAmCreatable::IDType JobObjCosPos::getID() const 
{
  return "motion::core::job::JobObjCosPos";
}

std::string JobObjCosPos::getJobString( ) const
{
  return std::string( "updateIpoKinData()");
}

JobResult JobObjCosPos::updateIpoKinData ()
{
  for ( auto updateFunc : m_cosUpdateFunc )
  {
    JobResult result = updateFunc();
    if (jobStatusFailed(result))
    {
      return result;
    }
  }
  return JobResult::STS_OK;
}


JobResult JobObjCosPos::buildUpdateFuncVector()
{
  cmd::kin::CmdTargetCOS basisCOS {cmd::kin::CmdTargetCOS::ACS}; //!< interpolation coordinate system ACS or PCS
  m_oriCap = cmd::OriCap::NO_ORI;
  if (m_iGeoReadItfPtr)
  {
    auto kinCapInfo = m_iGeoReadItfPtr->get()->getKinCapInfo();
    m_oriCap = kinCapInfo.m_oriCap;
    if (kinCapInfo.m_COS == cmd::CoordSys::PCS)
    {
      basisCOS = cmd::kin::CmdTargetCOS::PCS;
    }
  }

  // if m_IpoKinPosGeometry != m_IpoKinPosFinal => IpoKinPos have changed after the geometry section and we have to run runFwdTrafoJobList
  // Therefore enforce, that all coordinates (MCS,WCS,PCS) are recalculated on base of the changes ACS
  if (m_IpoKinPosFinal != m_IpoKinPosGeometry)
  {
    basisCOS = cmd::kin::CmdTargetCOS::ACS;
  }

  buildUpCalculationStepMCS(basisCOS);
  buildUpCalculationStepWCS(basisCOS);
  buildUpCalculationStepPCS(basisCOS);
  
  return JobResult::STS_OK;
}

void JobObjCosPos::buildUpCalculationStepMCS(cmd::kin::CmdTargetCOS basisCOS)
{
  if (!m_mcsIpoPos)
  {
    m_cosUpdateFunc.push_back([self = this] ()
                              {
                                self->m_kinData->get()->setIpoMcsPos(self->m_IpoKinPosFinal->get().m_axes); return JobResult::STS_OK;
                              }); //no axis trafo activ: copy ACS
  }
  else
  {
    if (basisCOS > cmd::kin::CmdTargetCOS::MCS) //p2p
    {
      m_cosUpdateFunc.push_back([self = this] ()
                                {
                                  auto jobRes = self->m_cmd->get()->toIKinCmd()->runFwdTrafoJobList(self->m_IpoKinPosFinal->get(), self->m_targetPos.getRef(),
                                                                                                    cmd::CoordSys::ACS, cmd::CoordSys::MCS);
                                  if (job::jobStatusFailed(jobRes))
                                  {
                                    auto dia = self->m_iObjPtr->get()->getDiagnosis();
                                    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                                                    (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, self->m_cmd->get()->getFrame()->getSourceInfo(),
                                                    __FILE__, __FUNCTION__, __LINE__);
                                    return jobRes;
                                  }
                                  double mcsCoords[MAX_AXES_PER_KIN];
                                  auto kinPose = self->m_targetPos.getRef();
                                  KinBasicHelper::patchPose2(mcsCoords, kinPose, cmd::PosCap::POS_3D, self->m_oriCap);
                                  self->m_kinData->get()->setIpoMcsPos(mcsCoords);
                                  return JobResult::STS_OK;
                                });
    }
    else
    {
      m_cosUpdateFunc.push_back([self = this] ()
                                {
                                  double mcsCoords[MAX_AXES_PER_KIN];
                                  auto kinPose = self->m_mcsIpoPos->get();
                                  KinBasicHelper::patchPose2(mcsCoords, kinPose, cmd::PosCap::POS_3D, self->m_oriCap);
                                  self->m_kinData->get()->setIpoMcsPos(mcsCoords);
                                  return JobResult::STS_OK;
                                });
    }
  }
}

void JobObjCosPos::buildUpCalculationStepWCS(cmd::kin::CmdTargetCOS basisCOS)
{
  if (!m_wcsIpoPos)
  {
    m_cosUpdateFunc.push_back([self = this] ()
                              {
                                self->m_kinData->get()->setIpoWcsPos(self->m_kinData->get()->getIpoMcsPos()); return JobResult::STS_OK;
                              }); //no WCS trafo activ: copy MCS
  }
  else
  {
    if (basisCOS > cmd::kin::CmdTargetCOS::WCS) //p2p
    {
      m_cosUpdateFunc.push_back([self = this] ()
                                {
                                  auto jobRes = self->m_cmd->get()->toIKinCmd()->runFwdTrafoJobList(self->m_targetPos.getRef(), self->m_targetPos.getRef(),
                                                                                                    cmd::CoordSys::MCS, cmd::CoordSys::WCS);
                                  if (job::jobStatusFailed(jobRes))
                                  {
                                    auto dia = self->m_iObjPtr->get()->getDiagnosis();
                                    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                                                    (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, self->m_cmd->get()->getFrame()->getSourceInfo(),
                                                    __FILE__, __FUNCTION__, __LINE__);
                                    return jobRes;
                                  }
                                  double wcsCoords[MAX_AXES_PER_KIN];
                                  auto kinPose = self->m_targetPos.getRef();
                                  KinBasicHelper::patchPose2(wcsCoords, kinPose, cmd::PosCap::POS_3D, self->m_oriCap);
                                  self->m_kinData->get()->setIpoWcsPos(wcsCoords);
                                  return JobResult::STS_OK;
                                });
    }
    else
    {
      m_cosUpdateFunc.push_back([self = this] ()
                                {
                                  auto jobRes = self->m_cmd->get()->toIKinCmd()->runFwdTrafoJobList(self->m_mcsIpoPos->get(), self->m_targetPos.getRef(),
                                                                                                    cmd::CoordSys::MCS, cmd::CoordSys::WCS);
                                  if (job::jobStatusFailed(jobRes))
                                  {
                                    auto dia = self->m_iObjPtr->get()->getDiagnosis();
                                    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                                                    (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, self->m_cmd->get()->getFrame()->getSourceInfo(),
                                                    __FILE__, __FUNCTION__, __LINE__);
                                    return jobRes;
                                  }
                                  double wcsCoords[MAX_AXES_PER_KIN];
                                  auto kinPose = self->m_targetPos.getRef();
                                  KinBasicHelper::patchPose2(wcsCoords, kinPose, cmd::PosCap::POS_3D, self->m_oriCap);
                                  self->m_kinData->get()->setIpoWcsPos(wcsCoords);
                                  return JobResult::STS_OK;
                                });
    }
  }
}

void JobObjCosPos::buildUpCalculationStepPCS(cmd::kin::CmdTargetCOS basisCOS)
{
  if (!m_pcsIpoPos)
  {
    m_cosUpdateFunc.push_back([self = this] ()
                              {
                                self->m_kinData->get()->setIpoPcsPos(self->m_kinData->get()->getIpoWcsPos()); return JobResult::STS_OK;
                              }); //no PCS trafo activ: copy WCS
  }
  else
  {
    if (basisCOS > cmd::kin::CmdTargetCOS::PCS) //p2p
    {
      m_cosUpdateFunc.push_back([self = this] ()
                                {
                                  auto jobRes = self->m_cmd->get()->toIKinCmd()->runFwdTrafoJobList(self->m_targetPos.getRef(), self->m_targetPos.getRef(),
                                                                                                    cmd::CoordSys::WCS, cmd::CoordSys::PCS);
                                  if (job::jobStatusFailed(jobRes))
                                  {
                                    auto dia = self->m_iObjPtr->get()->getDiagnosis();
                                    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                                                    (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, self->m_cmd->get()->getFrame()->getSourceInfo(),
                                                    __FILE__, __FUNCTION__, __LINE__);
                                    return jobRes;
                                  }
                                  double pcsCoords[MAX_AXES_PER_KIN];
                                  auto kinPose = self->m_targetPos.getRef();
                                  KinBasicHelper::patchPose2(pcsCoords, kinPose, cmd::PosCap::POS_3D, self->m_oriCap);
                                  self->m_kinData->get()->setIpoPcsPos(pcsCoords);
                                  return JobResult::STS_OK;
                                });
    }
    else
    {
      m_cosUpdateFunc.push_back([self = this] ()
                                {
                                  double pcsCoords[MAX_AXES_PER_KIN];
                                  auto kinPose = self->m_pcsIpoPos->get();
                                  KinBasicHelper::patchPose2(pcsCoords, kinPose, cmd::PosCap::POS_3D, self->m_oriCap);
                                  self->m_kinData->get()->setIpoPcsPos(pcsCoords);
                                  return JobResult::STS_OK;
                                });
    }
  }
}
