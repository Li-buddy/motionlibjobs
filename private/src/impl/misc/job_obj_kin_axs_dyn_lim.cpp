// ---------------------------------------------------------------------------
//
//! @file       job_obj_kin_axs_dyn_lim.cpp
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
//! This file is part of the motion library and implements the job object for
//! the additional limitation of the kinematics axis dynamics.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <algorithm>
#include <format>
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/common/interface/i_dia.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/internal/i_obj_master.h"

#include "job_obj_kin_axs_dyn_lim.h"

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

JobResult JobObjKinAxsDynLim::setJobData(const motion::core::IContainer *optValues)
{
  auto param = cmd::OptionKinAxsDynLim::safeCast(optValues);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // get a copy of the job object data from container
  m_jobContainer = *param;
  m_jobData = m_jobContainer.get();
  return JobResult::STS_OK;
}
const motion::core::IContainer* JobObjKinAxsDynLim::getJobData() const
{
  return &m_jobContainer;
}


void JobObjKinAxsDynLim::overwriteKinAxsCfg(cfg::IAxsCfg* dest, const cmd::DynamicLimitsT& src)
{
  if ((src.m_vel > STD_EPS) && (src.m_vel < dest->getLimVelPos()))
  {
    dest->setLimVelPos(src.m_vel);
  }
  if ((src.m_vel > STD_EPS) && (src.m_vel < dest->getLimVelNeg()))
  {
    dest->setLimVelNeg(src.m_vel);
  }
  if ((src.m_acc > STD_EPS) && (src.m_acc < dest->getLimAcc()))
  {
    dest->setLimAcc(src.m_acc);
  }
  if ((src.m_dec > STD_EPS) && (src.m_dec < dest->getLimDec()))
  {
    dest->setLimDec(src.m_dec);
  }
  if ((src.m_jrkAcc > STD_EPS) && ((dest->getLimJerkAcc() < STD_EPS) || (src.m_jrkAcc < dest->getLimJerkAcc())))
  {
    dest->setLimJerkAcc(src.m_jrkAcc);
  }
  if ((src.m_jrkDec > STD_EPS) && ((dest->getLimJerkDec() < STD_EPS) || (src.m_jrkDec < dest->getLimJerkDec())))
  {
    dest->setLimJerkDec(src.m_jrkDec);
  }
}

JobResult JobObjKinAxsDynLim::overwriteKinAxsCfgJob()
{
  auto master = m_iObj->get()->getMaster();

  auto orgCfg = m_inKinAxsCfg->get().m_axsCfg;
  auto& newCfg = m_outKinAxsCfg.getRef().m_axsCfg;
  for (std::uint32_t idx = 0; idx < MAX_AXES_PER_KIN; ++idx)
  {
    newCfg[idx] = orgCfg[idx];    // start with a copy of the pointer to the original axis configuration
    if (master->isSlaveAssigned(idx) && orgCfg[idx])
    {
      auto slaveName = master->getSlaveName(idx);
      auto ovrIt = m_jobData.m_reducedLimits.find(slaveName);
      if (ovrIt != m_jobData.m_reducedLimits.end())
      {
        // the limits of this axis should be overwritten
        // first: create a local copy
        m_cfgCopies[idx] = orgCfg[idx]->createDeepCopy();
        // second: overwrite the dynamic limits in the copy
        overwriteKinAxsCfg(m_cfgCopies[idx].get(), ovrIt->second);
        // third: put the pointer to the local copy into the published array of kinAxsCfg
        newCfg[idx] = m_cfgCopies[idx].get();
      }
    }
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinAxsDynLim::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
  case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
    jobList->addJob([self = this]() { return self->overwriteKinAxsCfgJob(); }, "JobObjKinAxsDynLim::overwriteKinAxsCfgJob()", SectionNameList::g_modPrep.getID() );
    break;

  case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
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

JobResult JobObjKinAxsDynLim::registerOutputs( IJobDataHandler *handler )
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  return KinAxsCfg::registerPublish(handler, &SectionNameList::g_modPrep, "JobObjKinAxsDynLim::overwriteKinAxsCfgJob()", &m_outKinAxsCfg);
}

JobResult JobObjKinAxsDynLim::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(IObjPtr::registerRead(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinAxsDynLim::overwriteKinAxsCfgJob()", m_iObj));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_modPrep, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinAxsDynLim::overwriteKinAxsCfgJob()", m_inKinAxsCfg));
  return checkResultsVector(result);
}

JobResult motion::core::job::JobObjKinAxsDynLim::copyOutputs(IJobObject* destJO) const
{
  JobObjKinAxsDynLim* destKinAxsDynLimJO;
  destKinAxsDynLimJO = static_cast<JobObjKinAxsDynLim*>(destJO);

  destKinAxsDynLimJO->m_outKinAxsCfg = m_outKinAxsCfg;

  return JobResult::STS_OK;
}

motion::core::IAmCreatable * JobObjKinAxsDynLim::createNew() const
{
  return new JobObjKinAxsDynLim();
}

motion::core::IAmCreatable::IDType JobObjKinAxsDynLim::getID() const
{
  return "motion::core::job::JobObjKinAxsDynLim";
}

std::string JobObjKinAxsDynLim::getJobString( ) const
{
  std::string allFct;
  for (const auto& entry : m_jobData.m_reducedLimits)
  {
    if (!allFct.empty())
    {
      allFct += ";";
    }
    allFct += std::format("kinAxsDynLim(\"{}\",{:g},{:g},{:g},{:g},{:g})", 
                          entry.first, 
                          entry.second.m_vel, 
                          entry.second.m_acc, 
                          entry.second.m_dec, 
                          entry.second.m_jrkAcc, 
                          entry.second.m_jrkDec);
  }

  return allFct;
}
