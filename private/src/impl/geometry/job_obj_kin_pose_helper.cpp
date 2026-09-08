
/// @file
///
/// @brief This file is part of the motion library and implements the job object
/// to provide additional information (e.g. kinPoseInfo, kinAxsCfgData, ...) for the JobObjCyclicSetPointPcs
/// The jobObject is only used in the command KinCmdCyclicSetPointPCS.
/// 
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cassert>

#include "job_obj_kin_pose_helper.h"

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/kin_basic_helper.h"
#include "motion/kinematics/defines/joint_trafo_defs_sdk_basic.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/core/extension/i_obj.h"

#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/extension/i_axs_cfg.h"

#include "motion/core/internal/i_object_manager.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "motion/base/modulo/modulo.h"

#include "motion/common/dia.h"
#include "../src/motion/common/diagnosis/motion_core_main_diag.h"
#include "../src/motion/common/diagnosis/motion_core_detailed_diag.h"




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

JobObjKinPoseHelper::JobObjKinPoseHelper()
{
  m_iGeoItfPtr.set(dynamic_cast<IGeometryReadWrite*>(&m_geometryHandler));
  m_iGeoReadItfPtr.set(dynamic_cast<IGeometryRead*>(&m_geometryHandler));
}


// ***********************************************************************
//   Implementation of IJobObject interface
// ***********************************************************************

JobResult JobObjKinPoseHelper::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  JobResult result = JobResult::STS_OK;

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] () { auto res = self->initKinAxsCfg();
                                         if (job::jobStatusFailed(res)) { return res;}
                                         return self->initKinPoseInfo(); }, "JobObjKinPoseHelper::initKinPoseInfo(),initKinAxsCfg()", SectionNameList::g_getAbsEndPos.getID());
      break;

    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
      jobList->addJob([self = this]() { return self->callGeometryJobList(); }, "JobObjKinPoseHelper::callGeometryJobList()", SectionNameList::g_execGeometry.getID() );
      break;

    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
      jobList->addJob([self = this](const JobListContext &context) { return self->moduloCalculation(context); }, "JobObjKinPoseHelper::bwdModuloCalculation()", BwdTrafoSectionNameList::g_moduloACS.getID() );
      break;

    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
      jobList->addJob([self = this](const JobListContext &context) { return self->moduloCalculation(context); }, "JobObjKinPoseHelper::fwdModuloCalculation()", FwdTrafoSectionNameList::g_moduloPCS.getID() );
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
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


JobResult JobObjKinPoseHelper::registerOutputs( IJobDataHandler *handler )
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;

  // for preparation
  results.push_back(JointTrafoCapabilities::registerPublishMutable(handler, &SectionNameList::g_cmdData, "JobObjKinPoseHelper::generateKinPoseInfo()", m_capabilities));

  results.push_back(IGeometryReadWritePtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjKinPoseHelper::registerOutputs()", &m_iGeoItfPtr));
  results.push_back(IGeometryReadPtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjKinPoseHelper::registerOutputs()", &m_iGeoReadItfPtr));
  results.push_back(KinPoseInfoJD::registerPublish(handler, &SectionNameList::g_initPrep, "JobObjKinPoseHelper::generateKinPoseInfo()", &m_kinPoseInfo));
  results.push_back(KinAxsCfg::registerPublish(handler, &SectionNameList::g_initPrep, "JobObjKinPoseHelper::initKinAxsCfg()", &m_kinAxsCfg));
  results.push_back(KinPoseCapACSJD::registerPublish(handler, &SectionNameList::g_initPrep, "JobObjKinPoseHelper::initKinAxsCfg()", &m_kinPoseCapACS));
  results.push_back(KinCapabilities::registerPublish(handler, &SectionNameList::g_getAbsEndPos, "JobObjKinPoseHelper::generateKinPoseInfo()", &m_kinCapabilities));

  // for execution joblist
  results.push_back(IpoKinPos::registerPublish(handler, &SectionNameList::g_execGeometry, "JobObjKinPoseHelper::callGeometryJobList()", &m_ipoKinPos));

  for (std::uint32_t idx=0; idx < MAX_AXES_PER_KIN; idx++)
  {
    m_capabilities.getRef().m_jointTrafoAxes[idx] = joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED;
  }

  return checkResultsVector(results);
}


JobResult JobObjKinPoseHelper::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> results;
  results.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinPoseHelper::callGeometryJobList()", m_cmd));
  results.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinPoseHelper::initBaseData()", m_iObjPtr));
  results.push_back(KinematicsPos::registerRead(handler, &SectionNameList::g_geometryOutput, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinCommon::callGeometryJobList()", m_geoIpoPos));

  results.push_back(CmdMainDiagnosis::registerRead(handler, &SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoBase::initBaseData()", m_cmdMainDiag));

  return checkResultsVector(results);
}

std::string JobObjKinPoseHelper::getJobString() const
{
  return "kinPoseHelper()";
}

motion::core::IAmCreatable* JobObjKinPoseHelper::createNew() const
{
  return new JobObjKinPoseHelper();
}


motion::core::IAmCreatable::IDType JobObjKinPoseHelper::getID() const
{
  return "motion::core::job::JobObjKinPoseHelper";
}

JobResult JobObjKinPoseHelper::generateKinPoseInfo()
{
  motion::core::cmd::KinPoseInfo& kinPoseInfo = m_kinPoseInfo.getRef();

  // set interpolation coordinate system PCS
  kinPoseInfo.m_COS = cmd::CoordSys::PCS;

  // capability information and trafo members will be get from the 3 different MCS transformations:
  kinPoseInfo.m_posCap = cmd::PosCap::NO_POS;
  kinPoseInfo.m_oriCap = cmd::OriCap::NO_ORI;

  for (std::uint8_t pow = 0; pow < cmd::NMB_OF_POWS; pow++)
  {
    if (m_capabilities.get().m_capAll[pow].m_posCapIn != cmd::PosCap::NO_POS)
    {
      if (kinPoseInfo.m_posCap != cmd::PosCap::NO_POS)
      { /* Error: posCap could only be set by one joint trafo instance */
      }
      kinPoseInfo.m_posCap = m_capabilities.get().m_capAll[pow].m_posCapIn;
    }
    if (m_capabilities.get().m_capAll[pow].m_oriCapIn != cmd::OriCap::NO_ORI)
    {
      if (kinPoseInfo.m_oriCap != cmd::OriCap::NO_ORI)
      { /* Error: oriCap could only be set by one joint trafo instance */
      }
      kinPoseInfo.m_oriCap = m_capabilities.get().m_capAll[pow].m_oriCapIn;
    }
  }

  // check invalid combinations of ori and base trafo
  if ((kinPoseInfo.m_posCap != cmd::PosCap::POS_3D) && (kinPoseInfo.m_oriCap != cmd::OriCap::NO_ORI))
  {
    if ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_3D) ||
        (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_2D) ||
        ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1D_X) && (kinPoseInfo.m_posCap != cmd::PosCap::POS_YZ)) ||
        ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1D_Y) && (kinPoseInfo.m_posCap != cmd::PosCap::POS_ZX)) ||
        ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1D_Z) && (kinPoseInfo.m_posCap != cmd::PosCap::POS_XY)) ||
         (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_2A) ||
        ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1A_X) && (kinPoseInfo.m_posCap != cmd::PosCap::POS_YZ)) ||
        ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1A_Y) && (kinPoseInfo.m_posCap != cmd::PosCap::POS_ZX)) ||
        ((kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1A_Z) && (kinPoseInfo.m_posCap != cmd::PosCap::POS_XY)))
    {
      m_diagnosis->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_MCS_ORI_TRAFO_INVALID, m_cmd->get()->getFrame()->getSourceInfo(),
                              __FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_FKT_NOT_SUPPORTED;
    }
  }

  // check for a orientation joint trafo with axis orientation 
  bool axisOri = (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1A_X) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1A_Y) || (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_1A_Z) ||
                 (kinPoseInfo.m_oriCap == cmd::OriCap::ORI_2A);

  // determine axisInfo
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    // check for assigned axes
    if (m_objMaster->isSlaveAssigned(i))
    {
      // check for trafo members
      if (m_capabilities.get().m_jointTrafoAxes[i] != motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED)
      {
        // axes that are assigned to an orientation trafo with axis orientation are not handled as trafo members!
        if (!axisOri || (m_capabilities.get().m_jointTrafoAxes[i] != motion::core::joint_trafo::AxisJntTrafoAssign::ORIENTATION))
        {
          kinPoseInfo.m_axisInfo[i] = cmd::AxisInfo::TRAFO_MEMBER;
        }
      }
      else
      {
        // check axis type
        kinPoseInfo.m_axisInfo[i] = cmd::AxisInfo::LIN_AXIS;
        if (m_objMaster->getSlaveAxsType(i) == cfg::AxsType::ROTATIONAL)
        {
          kinPoseInfo.m_axisInfo[i] = cmd::AxisInfo::ROT_AXIS;
        }
      }
    }
    else
    {
     kinPoseInfo.m_axisInfo[i] = cmd::AxisInfo::NOT_ASSIGNED;
    }
  }

  // copy kinPoseInfo to geometry handler
  m_geometryHandler.setKinPoseInfo(kinPoseInfo);

  // publish KinCapability to jdh
  m_kinCapabilities.getRef().m_posCap = kinPoseInfo.m_posCap;
  m_kinCapabilities.getRef().m_oriCap = kinPoseInfo.m_oriCap;

  return JobResult::STS_OK;
}

JobResult JobObjKinPoseHelper::initBaseData()
{

  // get the master object of the kinematics
  assert(m_iObjPtr);
  assert(m_iObjPtr->get());
  m_objMaster = m_iObjPtr->get()->getMaster();
  assert(m_objMaster);

  m_diagnosis = m_iObjPtr->get()->getDiagnosis();
  if (m_cmdMainDiag)
  {
    m_mainDiagCode = m_cmdMainDiag->get();
  }

  return JobResult::STS_OK;
}

// *************************************************************************
// Job methods
// *************************************************************************

JobResult JobObjKinPoseHelper::initKinPoseInfo()
{
  // initialize some base data: isRel, ipoCOS
  auto jobRes = initBaseData();
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // KinCapabilities are also published inside (needed for the following start point calculation) 
  jobRes = generateKinPoseInfo();
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinPoseHelper::initKinAxsCfg()
{
  if (!m_iObjPtr)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  auto master = m_iObjPtr->get()->getMaster();
  auto objMgr = motion::jobs::ExtDepMgr::getInstance()->getObjectManager();
  cmd::KinPoseCapabilitiesT kinPoseCapACS;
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
  // m_velDriveSLS.set(m_kinCfg->getPathLimVelForDriveSLS());

  return JobResult::STS_OK;
}

JobResult JobObjKinPoseHelper::callGeometryJobList()
{
  cmd::kin::IKinCmd* kinCmd = m_cmd->get()->toIKinCmd();
  JobResult res = kinCmd->runGeometryJobList(/*m_ipoLength->get()*/0.0);
  if (job::jobStatusFailed(res))
  {
    return res;
  }
  m_ipoKinPos.set(m_geoIpoPos->get());
  return res;
}

motion::core::job::JobResult JobObjKinPoseHelper::moduloCalculation(const JobListContext& context)
{
  auto work = motion::core::KinematicsPos::safeCast(context.m_work);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  auto& axes = work->getRef().m_axes;

  // copy main axis position
  for (auto cnt = POS_CRDS_OFFSET; cnt < ORI_CRDS_OFFSET; cnt++)
  {
    moduloACS(cnt, axes[cnt]);
  }

  for (auto cnt = ORI_CRDS_OFFSET; cnt < ADD_CRDS_OFFSET; cnt++)
  {
    double orgVal = axes[cnt];
    if (!moduloACS(cnt, axes[cnt]))
    {
      // temporary modulo calculation for orientation coordinates
      axes[cnt] = modulo::Modulo::calcModuloEps(orgVal, math::SEMICIRCLE_DEG, ipo::STD_IPO_IN_POS);
    }
  }

  // copy additional axis position
  for (auto cnt = ADD_CRDS_OFFSET; cnt < MAX_AXES_PER_KIN; cnt++)
  {
    moduloACS(cnt, axes[cnt]);
  }

  return JobResult::STS_OK;
}

bool JobObjKinPoseHelper::moduloACS(std::uint32_t crdIdx, double& pos)
{
  if (m_kinAxsCfg.getRef().m_axsCfg[crdIdx])
  {
    double origPos = pos;
    bool isModulo = m_kinAxsCfg.getRef().m_axsCfg[crdIdx]->getAxisModulo();
    double modValue = m_kinAxsCfg.getRef().m_axsCfg[crdIdx]->getAxisModuloValue();
    pos = isModulo ? modulo::Modulo::calcModulo(origPos, modValue) : origPos;

    return true;
  }
  return false;
}

motion::core::cmd::AxisInfo JobObjKinPoseHelper::toAxisInfo(const cfg::AxsType& axsType)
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
