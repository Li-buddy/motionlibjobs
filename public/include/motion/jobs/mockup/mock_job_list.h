#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_job_list.h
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
//! This file is part of the motion library and implements the mockup of a job lists.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_list.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace test
{
  // ---------------------------------------------------------------------------
  // Declaration of symbolic constants
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Declaration of macros
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Declaration of data types
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Forward references
  // ---------------------------------------------------------------------------


  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------
  //! @class MockJobList
  //! This is the mockup for a job lists.
  class MockJobList : public motion::core::job::IJobList
  {
  public: // methods

    virtual ~MockJobList() noexcept = default;
    motion::core::job::JobResult addJob(JobMemberPtr /*job*/, const char* /*name*/, motion::core::job::SectionID /*sectionID*/) override { return m_returnValue; }
    motion::core::job::JobResult runAllJobs() override { return m_returnValue; }
    motion::core::job::JobResult runJobsBySecSeq(const motion::core::job::SectionSeq /*maxSectionSeq*/) override { return m_returnValue; }
    motion::core::job::SectionSeq getLastFinishedSectionSeq() const override { return 1000; }
    bool finishedAllJobs() const override { return true; }
    void resetJobListExecution() override {}
    const std::string &getErrJobName() const override { return m_errName; }
    motion::core::IAmCreatable* createNew() const override { return new MockJobList(); }
    motion::core::IAmCreatable::IDType getID() const override { return "MockJobList"; }
    motion::core::job::JobResult setStartSection(motion::core::job::SectionID /*sectionID*/) override { return m_returnValue; }
    motion::core::job::SectionID getStartSection() const override { return motion::core::job::SectionID(); }
    motion::core::job::JobResult addJob(ReentrantJobMemberPtr /*job*/, const char* /*name*/, motion::core::job::SectionID /*sectionID*/) override { return m_returnValue; }
    motion::core::job::JobResult runAllJobs(const motion::core::job::JobListContext &/*context*/) override { return m_returnValue; }
    motion::core::job::JobResult runJobsBySecSeq(const motion::core::job::JobListContext &/*context*/, const motion::core::job::SectionSeq /*startSectionSeq*/, const motion::core::job::SectionSeq /*maxSectionSeq*/) override { return motion::core::job::JobResult::ERR_INVALID_JOBLIST; }

    // ----------------------------- Test methods ---------------------------------

    //! @brief This method can be used by tests to change the behavior of the member functions
    //!        by changing the returned value.
    //!
    //! @param[in]    result   New return code
    void setReturnValue(motion::core::job::JobResult result) { m_returnValue = result; }

  protected: // data

    motion::core::job::JobResult m_returnValue = motion::core::job::JobResult::STS_OK;   //!< Result of member functions

  private:
    const std::string m_errName{"MockupJob"};   //!< last error job
  };


  /// @brief JobList mockup that calls the registered Jobs of the job object
  /// Runs all added jobs in the sequence, as they were added (section is ignored).
  class MockJobListRun : public test::MockJobList
  {
  public:
    //! @brief destructor
    virtual ~MockJobListRun() noexcept = default;

    motion::core::job::JobResult addJob(JobMemberPtr job, const char* /*name*/, motion::core::job::SectionID /*sectionID*/) final
    {
      m_jobs.push_back(job);
      return motion::core::job::JobResult::STS_OK;
    }
    motion::core::job::JobResult runAllJobs() override
    {
      for (const auto& job : m_jobs)
      {
        auto res = job();
        if (motion::core::job::jobStatusFailed(res))
        {
          return res;
        }
      }
      return motion::core::job::JobResult::STS_OK;
    }

  protected:
    std::vector<JobMemberPtr> m_jobs;   //!< the job of the JobObject
  };

  /// @brief mockup for reentrant JobList that calls the registered Jobs of the job object
  /// Runs all added jobs in the sequence, as they were added (section is ignored).
  class MockJobListReentrantRun : public test::MockJobList
  {
  public:
    //! @brief destructor
    virtual ~MockJobListReentrantRun() noexcept = default;

    motion::core::job::JobResult addJob(ReentrantJobMemberPtr job, const char* /*name*/, motion::core::job::SectionID /*sectionID*/) final
    {
      m_jobs.push_back(job);
      return motion::core::job::JobResult::STS_OK;
    }
    motion::core::job::JobResult runAllJobs(const motion::core::job::JobListContext &context) final
    {
      for (const auto& job : m_jobs)
      {
        auto res = job(context);
        if (motion::core::job::jobStatusFailed(res))
        {
          return res;
        }
      }
      return motion::core::job::JobResult::STS_OK;
    }

  private:
    std::vector<ReentrantJobMemberPtr> m_jobs;   //!< the job of the JobObject
  };
}
