/// @file
///
/// This file is part of motion core and implements the Cartesian fallback for joint transformation.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cassert>

#include "motion/common/debug_trace.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/core/internal/i_obj_master.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "job_obj_mcs_fallback_cartesian.h"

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


JobResult JobObjMCSFallbackCartesian::addJobsToJoblist(IJobList& jobList, JobListTypes jobListType)
{
  // job registration for MCS transformation for eternal command option
  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      return jobList.addJob([self = this] (){ return self->initCartesianSimpleTrafo(); }, "JobObjMCSFallbackCartesian::initCartesianSimpleTrafo()", SectionNameList::g_initJointTrafo.getID());

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
      return jobList.addJob( [self = this]() { assert(self->m_mcsPosExec); return self->m_mcsPosExec ? self->cartesianBwdSimpleTrafo( self->m_mcsPosExec->get(), self->m_acsPosExec.getRef() ) : JobResult::ERR_INVALID_POINTER; }, "JobObjMCSFallbackCartesian::cartesianBwdSimpleTrafo()", SectionNameList::g_geometryACSTrafo.getID() );

    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
      return jobList.addJob( [self = this](const JobListContext &context) { return self->cartesianBwdSimpleTrafo(context); }, "JobObjMCSFallbackCartesian::cartesianBwdSimpleTrafo()", BwdTrafoSectionNameList::g_MCStoACS.getID() );

    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
      return jobList.addJob( [self = this](const JobListContext &context) { return self->cartesianFwdSimpleTrafo(context); }, "JobObjMCSFallbackCartesian::cartesianFwdSimpleTrafo()", FwdTrafoSectionNameList::g_ACStoMCS.getID() );

    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
      return jobList.addJob([self = this] (){ return self->initCartesianSimpleTrafo(); }, "JobObjMCSFallbackCartesian::initCartesianSimpleTrafo()", SectionNameList::g_initJointTrafo.getID());

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      return JobResult::ERR_JOBLIST_IS_EMPTY;

    default:
      return JobResult::ERR_JOB_NOT_FOUND;
  }
}

JobResult JobObjMCSFallbackCartesian::registerInputs(IJobDataHandler& handler)
{
  // inputs of geometry joblist
  std::vector<JobResult> result;

  auto res = JointTrafoCapabilities::registerReadMutable(&handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::initTrafo", m_capaJobData);
  if (res == JobResult::ERR_DATA_NEVER_WRITTEN)
  {
    // this seems to be a non-motion command - so no one publishes the joint trafo capabilities.
    // therefore, this job object publishes the joint trafo capabilities by himself
    m_capaJobData = &m_capaJobDataOwn;
  }
  else
  {
    result.push_back(res);    // could be an other error code
  }

  result.push_back(IObjPtr::registerRead(&handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCSFallbackCartesian::cartesianFwdSimpleTrafo", m_iObjPtr));
  if (m_iObjPtr && m_iObjPtr->get())
  {
    m_dia = m_iObjPtr->get()->getDiagnosis();
  }
  result.push_back(ObjKinData::registerRead(&handler, &SectionNameList::g_initJointTrafo, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCSFallbackCartesian::cartesianFwdSimpleTrafo()", m_kinData));

  auto badRes = std::find_if(result.begin(), result.end(), [] (JobResult res) { return jobStatusFailed(res); });
  return (badRes != result.end()) ? *badRes : JobResult::STS_OK;
}

JobResult JobObjMCSFallbackCartesian::initCartesianSimpleTrafo()
{
  m_powIdx = static_cast<int>(joint_trafo::JntTrafoType::BASE);
  auto& destStruct = m_capaJobData->getRef().m_capAll[m_powIdx];
  auto& destAxes = m_capaJobData->getRef().m_jointTrafoAxes;

  assert(m_iObjPtr);
  assert(m_iObjPtr->get());
  IObjMaster* objMaster = m_iObjPtr->get()->getMaster();
  assert(objMaster);
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)  { m_dirFactor[i] = (objMaster->getSlaveDir2(i) == KinAxsDir::NEGATIVE) ? -1 : +1; }

  std::uint8_t posCap {0};
  cmd::KinPoseCapabilitiesT kinPoseCapMCS = (m_kinPoseCapACS) ? m_kinPoseCapACS->get() : cmd::KinPoseCapabilitiesT();
  for (std::uint32_t i = 0; i < MAX_POS_CRDS; i++)
  {
    if ((objMaster->isSlaveAssigned(i) || objMaster->isFallbackSlaveAssigned(i)) && (objMaster->getSlaveAxsType(i) == cfg::AxsType::LINEAR))
    {
      posCap |= M_POS_FLAGS[i];
      destAxes[i] = joint_trafo::AxisJntTrafoAssign::BASE;
      kinPoseCapMCS.m_axsCap[i] = cmd::AxisInfo::TRAFO_MEMBER;
    }
  }

  destStruct.m_posCapIn = static_cast<cmd::PosCap>(posCap);
  destStruct.m_posCapOut = cmd::PosCap::NO_POS;
  destStruct.m_oriCapIn = cmd::OriCap::NO_ORI;
  destStruct.m_oriCapOut = cmd::OriCap::NO_ORI;

  kinPoseCapMCS.m_posCap = destStruct.m_posCapIn;
  kinPoseCapMCS.m_oriCap = destStruct.m_oriCapIn; // no orientation capability for simple cartesian trafo

  m_kinPoseCapMCS.set(kinPoseCapMCS);
  m_kinPoseCapWCS.set(kinPoseCapMCS); //no WCS transformation for simple cartesian trafo, so WCS capabilities are the same as MCS capabilities

  // always free the old joint trafo (because we use the Cartesian fallback here and no "real" MCS set is active)
  auto& trafoData = m_kinData->get()->getActiveJointTrafoData();
  trafoData.m_jointTrafo[m_powIdx].reset(); // this frees the old joint transformation object (when there is no other reference left)


  return JobResult::STS_OK;
}

JobResult JobObjMCSFallbackCartesian::cartesianBwdSimpleTrafo(const cmd::KinPose& mcsPos, cmd::KinPose& acsPos)
{
  // first copy all axes data from MCS to ACS and apply dirFactor to all Axes
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
     acsPos.m_axes[i] = m_dirFactor[i] * mcsPos.m_axes[i];
  }

  // second overwrite Cartesian axes and also apply dirFactor to these
  auto posCapa = m_capaJobData->getRef().m_capAll[m_powIdx].m_posCapIn;
  for (std::uint32_t i = 0; i < MAX_POS_CRDS; i++)
  {
    if (cmd::posCapHasCoord(posCapa, M_POS_FLAGS[i]))
    {
      acsPos.m_axes[i] = m_dirFactor[i] * mcsPos.m_pose.m_pos[i];
    }
  }
  return JobResult::STS_OK;
}

JobResult JobObjMCSFallbackCartesian::cartesianBwdSimpleTrafo(const JobListContext& context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  motion::core::cmd::KinPose acsPos;
  auto res = cartesianBwdSimpleTrafo(work->getRef(), acsPos);
  if (jobStatusFailed(res))
  {
    return res;
  }
  work->set(acsPos);
  return JobResult::STS_OK;
}

JobResult JobObjMCSFallbackCartesian::cartesianFwdSimpleTrafo(const JobListContext& context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  motion::core::cmd::KinPose mcsPos;
  auto res = calcCartFwdSimpleTrafo(work->get(), mcsPos);
  if (jobStatusFailed(res))
  {
    return res;
  }
  work->set(mcsPos);
  return JobResult::STS_OK;
}


JobResult JobObjMCSFallbackCartesian::calcCartFwdSimpleTrafo(const cmd::KinPose& acsPos, cmd::KinPose& mcsPos)
{
  // first copy all axes data from ACS to MCS and apply dirFactor to all Axes
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    mcsPos.m_axes[i] = m_dirFactor[i] * acsPos.m_axes[i];
  }

  // second write MCS position values by ACS axes and also apply dirFactor to these
  auto posCapa = m_capaJobData->getRef().m_capAll[m_powIdx].m_posCapIn;
  for (std::uint32_t i = 0; i < MAX_POS_CRDS; i++)
  {
    mcsPos.m_pose.m_pos[i] = (cmd::posCapHasCoord(posCapa, M_POS_FLAGS[i])) ? m_dirFactor[i] * acsPos.m_axes[i] : cmd::KINPOSE_VALUE_UNUSED;
  }
  return JobResult::STS_OK;
}
