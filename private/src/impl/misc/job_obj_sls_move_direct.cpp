/// @file
///
/// @brief This file is part of the motion library and implements the job object for save limited speed for movedirectn handling.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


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
#include "motion/kinematics/common/kin_basic_types_helper.h"

#include <cmath>

#include "job_obj_sls_move_direct.h"

#include "motion/common/debug_trace.h"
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


JobResult JobObjSLSMoveDirect::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      result = jobList->addJob([self = this] () { return self->calcSLSMoveDirect(); }, "JobObjSLSMoveDirect::calcSLSMoveDirect()", SectionNameList::g_dynamicsPreparationInit.getID()); // todo: clarify section
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjSLSMoveDirect::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // for preparation joblist
  JobResult result = VelDriveSLSKinJD::registerPublish(handler, &SectionNameList::g_dynamicsPreparationInit, "JobObjSLSMoveDirect::calcSLSMoveDirect()", &m_velKinSLS);
  if (jobStatusFailed(result))
  {
    return result;
  }
  return JobResult::STS_OK;
}

JobResult JobObjSLSMoveDirect::registerInputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjIpoKin::rawIpoJob()", m_iPathGeoPtr));

  // for axis config
  result.push_back(motion::core::IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinCommon::initKinAxsCfg()", m_iObjPtr));

  auto res = checkResultsVector(result);
  if (jobStatusFailed(res))
  {
    return res;
  }

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjSLSMoveDirect::createNew() const
{
  return new JobObjSLSMoveDirect();
}

motion::core::IAmCreatable::IDType JobObjSLSMoveDirect::getID() const
{
  return "motion::core::job::JobObjSLSMoveDirect";
}

JobResult motion::core::job::JobObjSLSMoveDirect::copyOutputs(IJobObject* destJO) const
{
  JobObjSLSMoveDirect *destKinCommonJO;
  destKinCommonJO = static_cast<JobObjSLSMoveDirect*>(destJO);

  destKinCommonJO->m_velKinSLS = m_velKinSLS;

  return JobResult::STS_OK;
}

JobResult JobObjSLSMoveDirect::calcSLSMoveDirect()
{
  if (!m_iObjPtr)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::array <bool, MAX_AXES_PER_KIN> axisSLSFlagEnable {};
  std::array <double, MAX_AXES_PER_KIN> velAxisSLS {};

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
        MOTION_CORE_TRACE_ERROR("No valid axis object but axis is existing slave with idx=%d of master", idx);
        return JobResult::ERR_NOK;
      }
      axisSLSFlagEnable[idx] = axsObj->toIObjAxs()->getAxsCfg()->getEnabledForAdaptToDriveSLS();
      velAxisSLS[idx] = axsObj->toIObjAxs()->getAxsCfg()->getLimVelForDriveSLS();
    }
    else
    {
      // no axis at this index -> set SLS to inactive
      axisSLSFlagEnable[idx] = false;
      velAxisSLS[idx] = 0.0;
    }
  }

  // determine kin SLS
  cmd::KinPose kinPoseDeriv1 {};
  cmd::KinPoseInfo kinPoseInfo = m_iPathGeoPtr->get()->getKinPoseInfo();

  auto res = m_iPathGeoPtr->get()->getGeoDerivFromIpoParam(0.0, kinPoseDeriv1);
  if (job::jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Can't calculate the derivation from the ipo parameter. Error code: 0x%x", static_cast<std::uint32_t>(res));
    return res;
  }

  double velKinSLS = ipo::STD_MAX_PATH_VELOCITY_VAL;
  bool flagSLSset = false;

  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (axisSLSFlagEnable[i] && geo::isAddAxis(kinPoseInfo.m_axisInfo[i]))
    {
      if (math::cmp(kinPoseDeriv1.m_axes[i], 0.0, math::CmpType::LOW_EQL, geo::STD_GEO_EPS))
      {
        continue; // the axis has no movement part at the current command, skip this axis
      }

      flagSLSset = true;
      velKinSLS = std::min(velKinSLS, velAxisSLS[i] / kinPoseDeriv1.m_axes[i]);
    }
  }

  if (!flagSLSset)
  {
    // no active axis or no SLS set active
    m_velKinSLS.set(0.0);
    return JobResult::STS_OK;
  }
  m_velKinSLS.set(velKinSLS);

  return JobResult::STS_OK;
}

