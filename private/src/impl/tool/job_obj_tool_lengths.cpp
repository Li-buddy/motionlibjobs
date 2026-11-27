/// @file
///
/// This file is part of the motion library and implements the JobObject for the tool lengths correction (for kinematics command option).
///
/// @copyright (C) 2023 - 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_tool_lengths.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/base/defines/math_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_tool_select.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/kinematics/interface/euler_angle.h"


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

JobResult JobObjToolLengths::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if ( !jobList )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // job registration for tool offset
  switch ( jobListType )
  {
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
      jobList->addJob( [self = this]() { return self->bwdTrafo( &self->m_tcpPosExec->get(), self->m_flangePosExec.getRef(), self->m_capabilities->get()); }, "JobObjToolLengths::bwdTrafo()", SectionNameList::g_geometryToolOffset.getID() );
      break;

    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
      jobList->addJob( [self = this](const JobListContext &context) { return self->bwdTrafo(context); }, "JobObjToolLengths::bwdTrafo()", BwdTrafoSectionNameList::g_TCPtoMCS.getID() );
      break;

    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
      jobList->addJob( [self = this](const JobListContext &context) { return self->fwdTrafo(context); }, "JobObjToolLengths::fwdTrafo()", FwdTrafoSectionNameList::g_MCStoTCP.getID() );
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjToolLengths::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // outputs of geometry joblist
  JobResult result = KinematicsPos::registerPublish( handler, &SectionNameList::g_geometryToolOffset, "JobObjToolLengths::bwdTrafo()", &m_flangePosExec );
  if ( jobStatusFailed( result ) )
  {
    return result;
  }

  return JobResult::STS_OK;
}

JobResult JobObjToolLengths::registerInputs(IJobDataHandler *handler)
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  // inputs of geometry joblist
  result.push_back(KinematicsPos::registerRead( handler, &SectionNameList::g_geometryToolOffset, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjToolLengths::bwdTrafo()", m_tcpPosExec ));

  result.push_back(KinCapabilities::registerRead(handler, &SectionNameList::g_getAbsEndPos, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjToolLengths::bwdTrafo", m_capabilities));

  auto error = std::find_if(result.begin(), result.end(), [] (JobResult res) { return jobStatusFailed(res); });
  if (error != result.end())
  {
    return *error;
  }

  if (m_toolData.get().m_orgSetName.empty())
  {
    const motion::core::IToolSelectPtr* toolSelectPtr {};
    auto res = IToolSelectPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjToolLengths::registerInputs()", toolSelectPtr);
    if (jobStatusFailed(res))
    {
      return res;
    }
    getToolDataFromInterface(toolSelectPtr);
  }

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjToolLengths::createNew() const
{
  return new JobObjToolLengths();
}

motion::core::IAmCreatable::IDType JobObjToolLengths::getID() const
{
  return "motion::core::job::JobObjToolLengths";
}

std::string JobObjToolLengths::getJobString() const
{
  return std::string("setToolLengths(") + m_toolData.get().m_orgSetName + ")";
}

JobResult JobObjToolLengths::setJobData(const motion::core::IContainer* jobData)
{
  auto param = motion::core::cmd::OptTLD::safeCast(jobData);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // get job object data from container
  m_toolData = *param;

  return JobResult::STS_OK;
}

const motion::core::IContainer* JobObjToolLengths::getJobData() const
{
  return &m_toolData;
}

const motion::core::cmd::OptTLD &JobObjToolLengths::getParam() const
{
  return m_toolData;
}

JobResult JobObjToolLengths::bwdTrafo(const job::JobListContext &context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  auto additionalData = AddDataForTrafoJobListJD::safeCast(context.m_addData);
  if (!work || !additionalData)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  motion::core::cmd::KinPose flangePos;
  auto res = bwdTrafo(&work->getRef(), flangePos, determineCapForTrafo(additionalData->get().m_options, m_capabilities->get()));
  if (jobStatusFailed(res))
  {
    return res;
  }
  work->set(flangePos);
  return JobResult::STS_OK;
}

JobResult JobObjToolLengths::bwdTrafo( const motion::core::cmd::KinPose *tcpPos, motion::core::cmd::KinPose &flangePos, const motion::core::cmd::KinCapabilitiesT& kinPoseCap)
{
  flangePos.m_pose = tcpPos->m_pose;

  // 1. translate pos
   auto posCap = kinPoseCap.m_posCap;
   Eigen::Quaterniond offset {};
   offset.w() = 0.0;
   offset.vec() = m_toolData.get().m_offset;
   auto toolLengths = tcpPos->m_pose.m_ori * offset * tcpPos->m_pose.m_ori.conjugate();
   if (posCap == cmd::PosCap::POS_3D)
   {
     flangePos.m_pose.m_pos += toolLengths.vec();
   }
   else
   {
     // check for each posCoord that it exists
     for (std::uint8_t idx = 0; idx < MAX_POS_CRDS; idx++)
     {
       if (cmd::posCapHasCoord(posCap, (1 << idx)))
       {
         flangePos.m_pose.m_pos[idx] += toolLengths.vec()[idx];
       }
     }
   }

  // 2. rotate ori
  if (applyRotToOri(kinPoseCap))
  {
    flangePos.m_pose.m_ori = tcpPos->m_pose.m_ori * m_toolData.get().m_rotation;
  }

  // 3. handle additional axes
  for (std::uint16_t cnt = 0; cnt < MAX_AXES_PER_KIN; cnt++)
  {
    flangePos.m_axes[cnt] = tcpPos->m_axes[cnt];
  }

  return JobResult::STS_OK;
}

JobResult JobObjToolLengths::fwdTrafo(const job::JobListContext &context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  auto additionalData = AddDataForTrafoJobListJD::safeCast(context.m_addData);
  if (!work || !additionalData)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  cmd::KinCapabilitiesT cap = determineCapForTrafo(additionalData->get().m_options, m_capabilities->get());

  //   1. rotate ori from flange to TCP
  auto& ori = work->getRef().m_pose.m_ori;
  if (applyRotToOri(cap))
  {
    ori = ori * m_toolData.get().m_rotation.conjugate();
  }

  // 2. translate pos
  auto& pos = work->getRef().m_pose.m_pos;
  auto posCap = cap.m_posCap;
  Eigen::Quaterniond offset {};
  offset.w() = 0.0;
  offset.vec() = m_toolData.get().m_offset;
  auto toolLengths = ori * offset * ori.conjugate();
  if (posCap == cmd::PosCap::POS_3D)
  {
    pos -= toolLengths.vec();
  }
  else
  {
    // check for each posCoord that it exists
    for (std::uint8_t idx = 0; idx < MAX_POS_CRDS; idx++)
    {
      if (cmd::posCapHasCoord(posCap, (1<<idx)))
      {
        pos[idx] -= toolLengths.vec()[idx];
      }
    }
  }

  return JobResult::STS_OK;
}

bool JobObjToolLengths::applyRotToOri(const motion::core::cmd::KinCapabilitiesT& kinPoseCap) const
{
  bool apply = false;
  auto oriCap = kinPoseCap.m_oriCap;
  auto rotCap = m_toolData.get().m_rotationCap;
  if (((oriCap == cmd::OriCap::ORI_3D) && (rotCap != cmd::OriCap::NO_ORI)) ||
      (((oriCap == cmd::OriCap::ORI_2D) || (oriCap == cmd::OriCap::ORI_2A)) && (rotCap != cmd::OriCap::NO_ORI)) ||
      (((oriCap == cmd::OriCap::ORI_1D_Z) || (oriCap == cmd::OriCap::ORI_1A_Z)) && (rotCap == cmd::OriCap::ORI_1D_Z)) ||
      (((oriCap == cmd::OriCap::ORI_1D_Y) || (oriCap == cmd::OriCap::ORI_1A_Y)) && (rotCap == cmd::OriCap::ORI_1D_Y)) ||
      (((oriCap == cmd::OriCap::ORI_1D_X) || (oriCap == cmd::OriCap::ORI_1A_X)) && (rotCap == cmd::OriCap::ORI_1D_X)))
  {
    apply = true;
  }
  return apply;
}

void JobObjToolLengths::getToolDataFromInterface(const motion::core::IToolSelectPtr* toolSelectPtr)
{
  m_toolData.getRef().m_offset      = toolSelectPtr->get()->getLenghthsVector();
  m_toolData.getRef().m_rotation    = toolSelectPtr->get()->getRotation();
  m_toolData.getRef().m_rotationCap = toolSelectPtr->get()->getRotationCap();
}
