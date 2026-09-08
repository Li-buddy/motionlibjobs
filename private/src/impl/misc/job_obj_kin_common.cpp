// ---------------------------------------------------------------------------
//
//! @file       job_obj_kin_common.cpp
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
//! This file is part of the motion library and implements the job object for
//! common jobs of kinematics'.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/extension/i_kin_unit_cfg.h"
#include "motion/core/internal/i_obj_master.h"
#include "motion/core/internal/i_object_manager.h"

#include "motion/jobs/ext_dep_mgr.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/base/modulo/modulo.h"
#include "motion/base/interface/unit_helper.h"

#include <cmath>

#include "job_obj_kin_common.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"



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


JobResult JobObjKinCommon::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    jobList->addJob([self = this]() { return self->callGeometryJobList(); }, "JobObjKinCommon::callGeometryJobList()", SectionNameList::g_execGeometry.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
  case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
  case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
  case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    result = JobResult::ERR_JOBLIST_IS_EMPTY;
    break;

  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->initKinAxsCfg(); }, "JobObjKinCommon::initKinAxsCfg()", SectionNameList::g_initPrep.getID() );
    jobList->addJob([self = this]() { return self->setCmdEndPosACS(); }, "JobObjKinCommon::setCmdEndPosACS()", SectionNameList::g_setCmdEndPosACS.getID());
    jobList->addJob([self = this]() { return self->calcPosACS(); }, "JobObjKinCommon::calcPosACS()", SectionNameList::g_calcPosACS.getID() );
    jobList->addJob([self = this]() { return self->checkPosACS(); }, "JobObjKinCommon::checkPosACS()", SectionNameList::g_checkPosACS.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    jobList->addJob([self = this](const JobListContext &context) { return self->moduloCalculation(context); }, "JobObjKinCommon::bwdModuloCalculation()", BwdTrafoSectionNameList::g_moduloACS.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    jobList->addJob([self = this](const JobListContext &context) { return self->moduloCalculation(context); }, "JobObjKinCommon::fwdModuloCalculation()", FwdTrafoSectionNameList::g_moduloPCS.getID() );
    break;

  default:
    result = JobResult::ERR_JOB_NOT_FOUND;
    break;
  }

  return result;
}

JobResult JobObjKinCommon::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  // for preparation joblist
  results.push_back(KinAxsCfg::registerPublish(handler, &SectionNameList::g_initPrep, "JobObjKinCommon::initKinAxsCfg()", &m_kinAxsCfg));
  results.push_back(VelDriveSLSKinJD::registerPublish(handler, &SectionNameList::g_initPrep, "JobObjKinCommon::initKinAxsCfg()", &m_velDriveSLS));
  results.push_back(KinPoseCapACSJD::registerPublish(handler, &SectionNameList::g_initPrep, "JobObjKinCommon::initKinAxsCfg()", &m_kinPoseCapACS));
  results.push_back(KinFeedrateScalingFactorJD::registerPublishMutable(handler, &SectionNameList::g_cmdData, "JobObjKinCommon::publish", m_kinFeedrateScalingFactor));
  // for execution joblist
  results.push_back(IpoKinPos::registerPublish(handler, &SectionNameList::g_execGeometry, "JobObjKinCommon::callGeometryJobList()", &m_ipoKinPos));
  // change to registerPublishMutable, because for beltSync the desynchronizing relative moveCmd overwrite the cmdEndPosAcs 
  results.push_back(cmd::CmdKinPosition::registerPublishMutable(handler, &SectionNameList::g_setCmdEndPosACS, "JobObjGeoBase::setCmdEndPosACS()", m_cmdEndPosACS));
  results.push_back(SuppressCheckAxisPosLimitsInPrepJD::registerPublishMutable(handler, &SectionNameList::g_cmdData, "JobObjKinCommon::checkPosACS()", m_suppressCheckAxisPosLimits));

  JobResult res = checkResultsVector(results);
  if (jobStatusFailed(res))
  {
    return res;
  }
  
  return JobResult::STS_OK;
}

JobResult JobObjKinCommon::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  const ObjKinCfg* iKinCfg {};

  // for execution joblist
  result.push_back(motion::core::ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinCommon::callGeometryJobList()", m_cmd));
  result.push_back(motion::core::InterpolatedLength::registerRead( handler, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinCommon::callGeometryJobList()", m_ipoLength ));
  // for geometry joblist
  result.push_back(motion::core::IObjPtr::registerRead( handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinCommon::initKinAxsCfg()", m_iObjPtr));
  result.push_back(KinematicsPos::registerRead( handler, &SectionNameList::g_geometryOutput, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinCommon::callGeometryJobList()", m_geoIpoPos ));
  // for preparation joblist
  result.push_back(IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjActivePlane::registerInputs()", m_iGeoIf));
  result.push_back(ObjKinCfg::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinCommon::registerInputs()", iKinCfg));
  m_kinCfg = iKinCfg ? iKinCfg->get() : nullptr;
  
  auto res = checkResultsVector(result);
  if (jobStatusFailed(res))
  {
    return res;
  }

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjKinCommon::createNew() const
{
  return new JobObjKinCommon();
}

motion::core::IAmCreatable::IDType JobObjKinCommon::getID() const
{
  return "motion::core::job::JobObjKinCommon";
}

JobResult motion::core::job::JobObjKinCommon::setCmdEndPosACS()
{

  cmd::KinPose endPose;
  m_iGeoIf->get()->getGeoKinPoseEnd(endPose);
  if (m_iGeoIf->get()->getKinPoseInfo().m_COS == cmd::CoordSys::ACS)
  {
    m_cmdEndPosACS.getRef() = endPose;
    return JobResult::STS_OK;
  }
  else
  {
    auto jobRes = m_cmd->get()->toIKinCmd()->runBwdTrafoJobList(endPose, m_cmdEndPosACS.getRef(), cmd::CoordSys::PCS, cmd::CoordSys::ACS);
    if (job::jobStatusFailed(jobRes))
    {
      auto dia = m_iObjPtr->get()->getDiagnosis();
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_BWD_TRAFO_JOBLIST,
                      (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_cmd->get()->getFrame()->getSourceInfo(),
                      __FILE__, __FUNCTION__, __LINE__);
    }
    return jobRes;
  }
}

JobResult motion::core::job::JobObjKinCommon::copyOutputs(IJobObject* destJO) const
{
  JobObjKinCommon *destKinCommonJO;
  destKinCommonJO = static_cast<JobObjKinCommon*>(destJO);

  destKinCommonJO->m_kinAxsCfg = m_kinAxsCfg;
  destKinCommonJO->m_cmdEndPosACS = m_cmdEndPosACS;

  return JobResult::STS_OK;
}

JobResult JobObjKinCommon::initKinAxsCfg()
{
  if ( !m_iObjPtr )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  auto master = m_iObjPtr->get()->getMaster( );
  auto objMgr = motion::jobs::ExtDepMgr::getInstance( )->getObjectManager( );
  cmd::KinPoseCapabilitiesT kinPoseCapACS;
  for  (auto idx = 0u; idx < MAX_AXES_PER_KIN; idx++ )
  {
    // check for existing slave 
    if ( master->isSlaveAssigned( idx ) )
    {
      const char* slaveName = master->getSlaveName( idx );
      IObj *axsObj = objMgr->findObject( slaveName, ObjectType::AXIS );
      if (!axsObj )
      {
        return JobResult::ERR_NOK;
      }
      m_kinAxsCfg.getRef().m_axsCfg[idx] = axsObj->toIObjAxs()->getAxsCfg();
      kinPoseCapACS.m_axsCap[idx] = toAxisInfo(m_kinAxsCfg.get().m_axsCfg[idx]->getAxisType());
    }
    else
    {
      m_kinAxsCfg.getRef().m_axsCfg[idx] = nullptr;
    }
  }

  kinPoseCapACS.m_posCap = cmd::PosCap::NO_POS;
  kinPoseCapACS.m_oriCap = cmd::OriCap::NO_ORI;
  m_kinPoseCapACS.set(kinPoseCapACS);
  // read save limited kinematic velocity
  m_velDriveSLS.set(m_kinCfg->getPathLimVelForDriveSLS());

  return JobResult::STS_OK;
}

JobResult JobObjKinCommon::calcPosACS()
{
  cmd::KinPose pose;
  m_iGeoIf->get()->getGeoKinPoseEnd(pose);
  if (m_iGeoIf->get()->getKinPoseInfo().m_COS == cmd::CoordSys::ACS)
  {
    m_endPosACS = pose;
  }
  else
  {
   auto jobRes = m_cmd->get()->toIKinCmd()->runBwdTrafoJobList(pose, m_endPosACS, cmd::CoordSys::PCS, cmd::CoordSys::ACS);
    if (job::jobStatusFailed(jobRes))
    {
      auto dia = m_iObjPtr->get()->getDiagnosis();
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_BWD_TRAFO_JOBLIST,
                      (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_cmd->get()->getFrame()->getSourceInfo(),
                      __FILE__, __FUNCTION__, __LINE__);
      return jobRes;
    }
  }

  m_iGeoIf->get()->getGeoKinPoseStart(pose);
  if (m_iGeoIf->get()->getKinPoseInfo().m_COS == cmd::CoordSys::ACS)
  {
    m_startPosACS = pose;
  }
  else
  {
    auto jobRes = m_cmd->get()->toIKinCmd()->runBwdTrafoJobList(pose, m_startPosACS, cmd::CoordSys::PCS, cmd::CoordSys::ACS);
    if (job::jobStatusFailed(jobRes))
    {
      auto dia = m_iObjPtr->get()->getDiagnosis();
      dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_BWD_TRAFO_JOBLIST,
                      (jobRes == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_cmd->get()->getFrame()->getSourceInfo(),
                      __FILE__, __FUNCTION__, __LINE__);
      return jobRes;
    }
  }

  return JobResult::STS_OK;
}

JobResult JobObjKinCommon::checkPosACS()
{
  if (m_suppressCheckAxisPosLimits.get())
  {
    return JobResult::STS_OK;
  }
  if ((!m_iObjPtr) || (!m_cmd))
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  for (auto idx = 0u; idx < MAX_AXES_PER_KIN; idx++)
  {
    if (m_kinAxsCfg.getRef().m_axsCfg[idx] != nullptr)
    {
      double limPosMin = m_kinAxsCfg.getRef().m_axsCfg[idx]->getLimPosMin();
      double limPosMax = m_kinAxsCfg.getRef().m_axsCfg[idx]->getLimPosMax();
      //ToDo: special logic for limited modulo axis
      if (!m_kinAxsCfg.getRef().m_axsCfg[idx]->getAxisModulo())
      {
        // check only, if the postion has changed
        if (fabs(m_endPosACS.m_axes[idx] - m_startPosACS.m_axes[idx]) > ipo::STD_IPO_EPS)
        {
          // failed, if the position < minimum limit and the axis moves away from the limit
          if ((m_endPosACS.m_axes[idx] < (limPosMin - ipo::STD_POS_LIM_EPS)) && (m_endPosACS.m_axes[idx] < m_startPosACS.m_axes[idx]))
          {
            auto dia = m_iObjPtr->get()->getDiagnosis();
            double limPosMinUnit {limPosMin};
            double acsPosUnit {m_endPosACS.m_axes[idx]};
            const char* abbr {""};
            (void)UnitHelper::convertFromSI(UnitValueType::POSITION, m_kinAxsCfg.getRef().m_axsCfg[idx]->getUnitCfg()->getCfg(), abbr, limPosMinUnit, acsPosUnit);
            dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_LIMITS, DETAILED_DIAG_MIN_POS_LIMIT_EXCEEDED, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "axis number: %d, limMin: %0.3f %s, posACS: %0.3f %s", idx, limPosMinUnit, abbr, acsPosUnit, abbr);
            return JobResult::ERR_NOK;
          }

          // failed, if the position > maximum limit and the axis moves away from the limit
          if ((m_endPosACS.m_axes[idx] > (limPosMax + ipo::STD_POS_LIM_EPS)) && (m_endPosACS.m_axes[idx] > m_startPosACS.m_axes[idx]))
          {
            auto dia = m_iObjPtr->get()->getDiagnosis();
            double limPosMaxUnit {limPosMax};
            double acsPosUnit {m_endPosACS.m_axes[idx]};
            const char* abbr {""};
            (void)UnitHelper::convertFromSI(UnitValueType::POSITION, m_kinAxsCfg.getRef().m_axsCfg[idx]->getUnitCfg()->getCfg(), abbr, limPosMaxUnit, acsPosUnit);
            dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_LIMITS, DETAILED_DIAG_MAX_POS_LIMIT_EXCEEDED, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "axis number: %d, limMax: %0.3f %s, posACS: %0.3f %s", idx, limPosMaxUnit, abbr, acsPosUnit, abbr);
            return JobResult::ERR_NOK;
          }
        }
      }
    }
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinCommon::callGeometryJobList()
{
  cmd::kin::IKinCmd *kinCmd = m_cmd->get()->toIKinCmd();
  JobResult res = kinCmd->runGeometryJobList( m_ipoLength->get( ) );
  if ( job::jobStatusFailed( res ) )
  {
    return res;
  }
  m_ipoKinPos.set( m_geoIpoPos->get( ) );
  return JobResult::STS_OK;
}

motion::core::job::JobResult motion::core::job::JobObjKinCommon::moduloCalculation(const JobListContext &context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  auto &axes = work->getRef().m_axes;

  // copy main axis position
  for ( auto cnt = POS_CRDS_OFFSET; cnt < ORI_CRDS_OFFSET; cnt++ )
  {
    moduloCoordinate( cnt, axes[ cnt ] );
  }

  for ( auto cnt = ORI_CRDS_OFFSET; cnt < ADD_CRDS_OFFSET; cnt++ )
  {
    double orgVal = axes[cnt];
    if ( !moduloCoordinate( cnt, axes[ cnt ] ) )
    {
      // temporary modulo calculation for orientation coordinates
      axes[ cnt ] = modulo::Modulo::calcModuloEps(orgVal, math::SEMICIRCLE_DEG, ipo::STD_IPO_IN_POS );
    }
  }

  // copy additional axis position
  for ( auto cnt = ADD_CRDS_OFFSET; cnt < MAX_AXES_PER_KIN; cnt++ )
  {
    moduloCoordinate( cnt, axes[ cnt ] );
  }

  return JobResult::STS_OK;
}

bool motion::core::job::JobObjKinCommon::moduloCoordinate( std::uint32_t crdIdx, double &pos )
{
  if ( m_kinAxsCfg.getRef( ).m_axsCfg[ crdIdx ] )
  {
    double origPos = pos;
    bool isModulo = m_kinAxsCfg.getRef( ).m_axsCfg[ crdIdx ]->getAxisModulo( );
    double modValue = m_kinAxsCfg.getRef( ).m_axsCfg[ crdIdx ]->getAxisModuloValue( );
    pos = isModulo ? modulo::Modulo::calcModulo( origPos, modValue ) : origPos;
    
    return true;
  }
  return false;
}

motion::core::cmd::AxisInfo JobObjKinCommon::toAxisInfo(const cfg::AxsType& axsType)
{
  switch (axsType)
  {
    case cfg::AxsType::LINEAR:
      return cmd::AxisInfo::LIN_AXIS;
    case cfg::AxsType::ROTATIONAL:
      return cmd::AxisInfo::ROT_AXIS;
    default:
      return cmd::AxisInfo::NOT_ASSIGNED;
  }
}
