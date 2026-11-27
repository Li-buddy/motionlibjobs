// ---------------------------------------------------------------------------
//
//! @file       job_obj_pcs.cpp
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
//! PCS transformations.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_pcs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/base/defines/math_defs.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/base/modulo/modulo.h"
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

JobResult JobObjPCS::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if ( !jobList )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  if ( m_pcsData.get().m_isToolCorr )
  {
    // job registration for tool offset
    switch ( jobListType )
    {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
      jobList->addJob( [self = this]() { return self->bwdTrafo(*self->m_tcpPosExec, self->m_tool0PosExec); }, "JobObjPCS::bwdTrafo()", SectionNameList::g_geometryToolOffset.getID() );
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
      jobList->addJob( [self = this](const JobListContext &context) { return self->bwdTrafo(context); }, "JobObjPCS::bwdTrafo()", BwdTrafoSectionNameList::g_TCPtoMCS.getID() );
      break;

    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
      jobList->addJob( [self = this](const JobListContext &context) { return self->fwdTrafo(context); }, "JobObjPCS::fwdTrafo()", FwdTrafoSectionNameList::g_MCStoTCP.getID() );
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
    }
  }
  else
  {
    // job registration for PCS transformation
    switch (jobListType)
    {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
      jobList->addJob( [self = this]() { return self->bwdTrafo(*self->m_pcsPosExec, self->m_mcsPosExec); }, "JobObjPCS::bwdTrafo()", SectionNameList::g_geometryPCSTrafo.getID() );
      break;
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
      jobList->addJob( [self = this](const JobListContext &context) { return self->bwdTrafo(context); }, "JobObjPCS::bwdTrafo()", BwdTrafoSectionNameList::g_PCStoTCP.getID() );
      break;
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
      jobList->addJob( [self = this](const JobListContext &context) { return self->fwdTrafo(context); }, "JobObjPCS::fwdTrafo()", FwdTrafoSectionNameList::g_TCPtoPCS.getID() );
      break;
    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
    }
  }
  return result;
}

JobResult JobObjPCS::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  if ( m_pcsData.get().m_isToolCorr )
  {
    // output registration for tool offset

    // outputs of geometry joblist
    JobResult result = KinematicsPos::registerPublish( handler, &SectionNameList::g_geometryToolOffset, "JobObjPCS::bwdTrafo()", &m_tool0PosExec );
    if ( jobStatusFailed( result ) )
    {
      return result;
    }
  }
  else
  {
    // output registration for pcs transformation

    // outputs of geometry joblist
    JobResult result = KinematicsPos::registerPublish( handler, &SectionNameList::g_geometryPCSTrafo, "JobObjPCS::bwdTrafo()", &m_mcsPosExec );
    if ( jobStatusFailed( result ) )
    {
      return result;
    }
  }

  return JobResult::STS_OK;
}

JobResult JobObjPCS::registerInputs(IJobDataHandler *handler)
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  if ( m_pcsData.get().m_isToolCorr )
  {
    // input registration for tool offset

    // inputs of geometry joblist
    result.push_back(KinematicsPos::registerRead( handler, &SectionNameList::g_geometryToolOffset, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjPCS::bwdTrafo()", m_tcpPosExec ));
  }
  else
  {
    // input registration for pcs transformation

    // inputs of geometry joblist
    result.push_back(KinematicsPos::registerRead( handler, &SectionNameList::g_geometryPCSTrafo, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjPCS::bwdTrafo()", m_pcsPosExec ));
  }

  result.push_back(KinCapabilities::registerRead(handler, &SectionNameList::g_getAbsEndPos, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPCS::bwdTrafo", m_capabilities));
  auto error = std::find_if(result.begin(), result.end(), [] (JobResult res) { return jobStatusFailed(res); });
  if (error != result.end())
  {
    return *error;
  }

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjPCS::createNew() const
{
  return new JobObjPCS();
}

motion::core::IAmCreatable::IDType JobObjPCS::getID() const
{
  return "motion::core::job::JobObjPCS";
}

JobResult JobObjPCS::setJobData(const motion::core::IContainer* jobData)
{
  auto param = motion::core::cmd::OptPCS::safeCast(jobData);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // get job object data from container
  m_pcsData = *param;
  double ofsAddAxs[MAX_AXES_PER_KIN] {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::memcpy(&(ofsAddAxs[6]), m_pcsData.get().m_ofsAddAxes, MAX_ADD_CRDS * sizeof(ofsAddAxs[0]));
  m_coordTrafo->init(m_pcsData.get().m_translation, m_pcsData.get().m_rotation, ofsAddAxs, m_pcsData.get().m_rotationCap);

  return JobResult::STS_OK;
}

const motion::core::IContainer* JobObjPCS::getJobData() const
{
  return &m_pcsData;
}

const motion::core::cmd::OptPCS &JobObjPCS::getParam() const
{
  return m_pcsData;
}

JobResult JobObjPCS::bwdTrafo(const job::JobListContext &context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  auto additionalData = AddDataForTrafoJobListJD::safeCast(context.m_addData);
  if (!work || !additionalData)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  const cmd::KinPose& kinPosePCS = work->getRef();
  cmd::KinPose kinPoseMCS {};

  // check if the active or full capabilities should be used for transformation
  cmd::KinCapabilitiesT cap = determineCapForTrafo(additionalData->get().m_options, m_capabilities->get());

  geo::GeoResult res = m_coordTrafo->bwdTrafoCapability(kinPosePCS, kinPoseMCS, cap);
  if (geo::geoStatusFailed(res))
  {
    return JobResult::ERR_NOK;
  }
  work->set(kinPoseMCS);
  return JobResult::STS_OK;
}

JobResult JobObjPCS::fwdTrafo(const job::JobListContext &context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  auto additionalData = AddDataForTrafoJobListJD::safeCast(context.m_addData);
  if (!work || !additionalData)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }
  const cmd::KinPose& kinPoseMCS = work->getRef();
  cmd::KinPose kinPosePCS {};

  // check if the active or full capabilities should be used for transformation
  cmd::KinCapabilitiesT cap = determineCapForTrafo(additionalData->get().m_options, m_capabilities->get());

  geo::GeoResult res = m_coordTrafo->fwdTrafoCapability(kinPoseMCS, kinPosePCS, cap);
  if (geo::geoStatusFailed(res))
  {
    return JobResult::ERR_NOK;
  }
  work->set(kinPosePCS);
  return JobResult::STS_OK;
}

JobResult JobObjPCS::bwdTrafo(const KinematicsPos& kinPosePCS, KinematicsPos& kinPoseMCS)
{
  auto res = m_coordTrafo->bwdTrafoCapability(kinPosePCS.get(), kinPoseMCS.getRef(), m_capabilities->get());
  if (geo::geoStatusFailed(res))
  {
    return JobResult::ERR_NOK;
  }
  return JobResult::STS_OK;
}

std::string JobObjPCS::getJobString( ) const
{
  return std::string( "setPCS(" ) + m_pcsData.get().m_orgSetName + ")";
}
