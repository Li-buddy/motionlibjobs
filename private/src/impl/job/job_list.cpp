// ---------------------------------------------------------------------------
//
//! @file       joblist.cpp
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
//! This is the source file of the job list class.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>

#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "job_list.h"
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

/// @brief Define to enable a trace message, whenever a job is started or ended
/// 
/// Should be enabled only for tests, because this floods the diagnosis log and slow down the whole motion.
//#define CREATE_JOB_TRACES

// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------
JobList::JobList(): m_nextJobSectionSeq(m_jobList.begin()), m_startJobSectionSeq(m_jobList.begin()), m_startSectionID {SectionNameList::g_objData.getID()}
{
}




JobResult JobList::addJob( JobMemberPtr job, const char *name, SectionID sectionID )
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
  m_nextJobSectionSeq = m_jobList.begin();
  m_startJobSectionSeq = m_jobList.begin();
  return JobResult::STS_OK;
}


JobResult JobList::runAllJobs()
{
  if (m_jobList.empty()) [[unlikely]]
  {
    m_lastFinishedSectionSeq = LAST_SECTION_FINISHED;
    return JobResult::STS_OK;
  }
  return runJobsBySecSeq(LAST_SECTION_FINISHED);
}


JobResult JobList::runJobsBySecSeq(const SectionSeq maxSectionSeq)
{
  std::uint32_t wholeResultFlags = static_cast<std::uint32_t>(JobResult::STS_OK);
  for (; m_nextJobSectionSeq != m_jobList.end(); ++m_nextJobSectionSeq) [[likely]]
  {
    m_lastFinishedSectionSeq = m_nextJobSectionSeq->m_sectionSeq - 1;    // we indicate, that all sections before the currently executed one, are finished

    if (m_nextJobSectionSeq->m_sectionSeq > maxSectionSeq) [[unlikely]]
    {
      return jobStatusFinal(wholeResultFlags);
    }

#ifdef CREATE_JOB_TRACES
    if (!m_tracesCreated)
    {
      MOTION_CORE_TRACE_MESSAGE("Start job %s of section sequence number %u.", jobEntry.m_name, m_nextJobSectionSeq->first);
    }
#endif
    JobResult result = m_nextJobSectionSeq->m_job();
    JobResult fpuCheck = fpu::checkForFPUError( JobResult::STS_OK, JobResult::ERR_FPU_DIV_BY_ZERO );
#ifdef CREATE_JOB_TRACES
    if (!m_tracesCreated)
    {
      MOTION_CORE_TRACE_MESSAGE("Finished job %s of section sequence number %u. Result=0x%x; FPUResult=0x%x", jobEntry.m_name, m_nextJobSectionSeq->first, result, fpuCheck);
    }
#endif
    if (jobStatusFailed(result) || jobStatusFailed(fpuCheck)) [[unlikely]]
    {
      m_lastErrJob = m_nextJobSectionSeq->m_name;
      if (jobStatusFailed(fpuCheck))
      {
        MOTION_CORE_TRACE_ERROR("FPU-Exception in Job %s: %s (0x0%x)", m_nextJobSectionSeq->m_name, getFPUErrorString(fpuCheck), fpuCheck);
        return fpuCheck;
      }
      MOTION_CORE_TRACE_ERROR("Job %s failed with result 0x0%x", m_nextJobSectionSeq->m_name, result);
      return result;
    }

    if (jobStatusFlag(result, ABORT_JOBLIST)) [[unlikely]]
    {
      if (JobResult::STS_INSERT_CMD == result) [[unlikely]]
      {
        // the job is completed after the insert command and must not be processed again.
        ++m_nextJobSectionSeq;
        m_lastFinishedSectionSeq = (m_nextJobSectionSeq == m_jobList.end()) ? LAST_SECTION_FINISHED : m_nextJobSectionSeq->m_sectionSeq -1;
      }
      return result;
    }

    // merge the flags of all jobs (returned JobResult) into a single uint32
    wholeResultFlags |= static_cast<std::uint32_t>(result);
  }

  // we finished all jobs is this JobList
  m_lastFinishedSectionSeq = LAST_SECTION_FINISHED;

#ifdef CREATE_JOB_TRACES
  m_tracesCreated = true;
#endif

  return jobStatusFinal(wholeResultFlags);
}

bool JobList::finishedAllJobs() const
{
  return m_nextJobSectionSeq == m_jobList.end();
}


void JobList::resetJobListExecution()
{
  m_nextJobSectionSeq = m_startJobSectionSeq;
  m_lastFinishedSectionSeq = NO_SECTION_FINISHED;
}

motion::core::IAmCreatable *JobList::createNew() const
{
  return new JobList();
}

motion::core::IAmCreatable::IDType JobList::getID() const
{
  return "motion::core::JobList";
}

JobResult JobList::setStartSection(SectionID sectionID)
{
  SectionSeq sectionSeq;
  JobResult res = SectionManager::getMgr()->getSeqNr(sectionID, sectionSeq);
  if (jobStatusFailed(res))
  {
    return res;
  }

  auto it = std::find_if(m_jobList.begin(), m_jobList.end(), [sectionSeq] (const JobEntry& cmp) { return cmp.m_sectionSeq >= sectionSeq; });
  if (it == m_jobList.end())
  {
    return JobResult::ERR_SECTION_NOT_FOUND;
  }

  m_startJobSectionSeq = it;
  m_nextJobSectionSeq = it;
  m_startSectionID = sectionID;

  return JobResult::STS_OK;
}

SectionID JobList::getStartSection() const
{
  return m_startSectionID;
}
