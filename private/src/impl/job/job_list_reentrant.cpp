// ---------------------------------------------------------------------------
//
//! @file       joblist_reentrant.cpp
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
//! This is the source file of the reentrant job list class.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>

#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "job_list_reentrant.h"
#include "job_section_mgr.h"
#include "motion/base/utility/fpu_helper.h"
#include "motion/common/debug_trace.h"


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

JobResult JobListReentrant::addJob( ReentrantJobMemberPtr job, const char *name, SectionID sectionID )
{
  SectionSeq sectionSeq;
  JobResult res = SectionManager::getMgr()->getSeqNr(sectionID, sectionSeq);
  if (jobStatusFailed(res))
  {
    return res;
  }

  auto it = std::find_if(m_jobList.begin(), m_jobList.end(), [sectionSeq] (const JobEntry& cmp) { return cmp.m_sectionSeq > sectionSeq; });
  if (it != m_jobList.end())
  {
    m_jobList.insert(it, {sectionSeq, name, job});
  }
  else
  {
    m_jobList.push_back({sectionSeq, name, job});
  }
  return JobResult::STS_OK;
}


JobResult JobListReentrant::runAllJobs(const JobListContext &context)
{
  if (m_jobList.empty()) [[unlikely]]
  {
    return JobResult::STS_OK;
  }
  return runJobsBySecSeq(context);
}


JobResult JobListReentrant::runJobsBySecSeq(const JobListContext &context, const SectionSeq startSectionSeq, const SectionSeq maxSectionSeq)
{
  auto sectionIt = m_jobList.begin();
  if (startSectionSeq != NO_SECTION_FINISHED)
  {
    sectionIt = std::find_if(m_jobList.begin(), m_jobList.end(), [startSectionSeq] (const JobEntry& cmp) { return cmp.m_sectionSeq >= startSectionSeq; });
  }

  std::uint32_t wholeResultFlags = static_cast<std::uint32_t>(JobResult::STS_OK);
  for (; sectionIt != m_jobList.end(); ++sectionIt) [[likely]]
  {
    if (sectionIt->m_sectionSeq > maxSectionSeq) [[unlikely]]
    {
      return jobStatusFinal(wholeResultFlags);
    }

    JobResult result = sectionIt->m_job(context);
    JobResult fpuCheck = fpu::checkForFPUError(JobResult::STS_OK, JobResult::ERR_FPU_DIV_BY_ZERO);
    if (jobStatusFailed(result) || jobStatusFailed(fpuCheck)) [[unlikely]]
    {
      m_lastErrJob = sectionIt->m_name;
      if (jobStatusFailed(fpuCheck))
      {
        MOTION_CORE_TRACE_ERROR("FPU-Exception in Job %s: %s (0x0%x)", sectionIt->m_name, getFPUErrorString(fpuCheck), fpuCheck);
        return fpuCheck;
      }
      MOTION_CORE_TRACE_ERROR("Job %s failed with result 0x0%x", sectionIt->m_name, result);
      return result;
    }

    if (jobStatusFlag(result, ABORT_JOBLIST)) [[unlikely]]
    {
      return result;
    }

    // merge the flags of all jobs (returned JobResult) into a single uint32
    wholeResultFlags |= static_cast<std::uint32_t>(result);
  }

  return jobStatusFinal(wholeResultFlags);
}

motion::core::IAmCreatable *JobListReentrant::createNew() const
{
  return new JobListReentrant();
}

motion::core::IAmCreatable::IDType JobListReentrant::getID() const
{
  return "motion::core::JobListReentrant";
}
