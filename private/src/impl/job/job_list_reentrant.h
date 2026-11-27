#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_list_reentrant.h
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
//! This is the header file of the joblist base class.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <vector>
#include <map>
#include "motion/jobs/interface/i_job_list.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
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
      //! @class JobListReentrant
      //! This is the base class of all reentrant job lists.
      class JobListReentrant : public IJobList
      {

      public: // methods

        //! C'tor.
        JobListReentrant() = default;

        //! D'tor.
        virtual ~JobListReentrant() noexcept = default;

        JobResult addJob(JobMemberPtr /*job*/, const char* /*name*/, SectionID /*sectionID*/) final { return JobResult::ERR_INVALID_JOBLIST; }
        JobResult runAllJobs() final { return JobResult::ERR_INVALID_JOBLIST; }
        bool finishedAllJobs() const final { return true; }
        void resetJobListExecution() final { }
        motion::core::IAmCreatable *createNew() const final;
        motion::core::IAmCreatable::IDType getID() const final;
        const std::string &getErrJobName( ) const final { return m_lastErrJob; }
        JobResult runJobsBySecSeq( const SectionSeq /*maxSectionSeq*/ ) final { return JobResult::ERR_INVALID_JOBLIST; }
        SectionSeq getLastFinishedSectionSeq( ) const final { return LAST_SECTION_FINISHED; }
        JobResult setStartSection(SectionID /*sectionID*/) final { return JobResult::ERR_INVALID_JOBLIST; }
        SectionID getStartSection() const final { return 0; }
        JobResult addJob(ReentrantJobMemberPtr job, const char *name, SectionID sectionID) final;
        JobResult runAllJobs(const JobListContext &context) final;
        JobResult runJobsBySecSeq(const JobListContext& context, const SectionSeq startSectionSeq = NO_SECTION_FINISHED, const SectionSeq maxSectionSeq = LAST_SECTION_FINISHED) final;

      private: // methods

        //! Return the resulting JobStatus, depending on the set flags
        //! @param[in]  status     Status code (as flags)
        //! @return the resulting JobStatus, depending on the set flags
        inline JobResult jobStatusFinal(std::uint32_t flags)
        {
          if (flags & PREVENT_SWITCH_CMD)
          {
            flags &= ~SWITCH_CMD;
          }

          if (flags & PREVENT_FINISH_CMD)
          {
            flags &= ~FINISH_CMD;
          }

          if (flags & SWITCH_CMD)
          {
            return (flags & FINISH_CMD) ? JobResult::STS_CMD_FINISHED : JobResult::STS_SWITCH_CMD;
          }

          return JobResult::STS_OK;
        }


      private: // data

        //! @brief single entry for a job
        struct JobEntry
        {
          SectionSeq m_sectionSeq {}; //!< sequence number of the section in which the job is executed
          const char *m_name {};      //!< name of the job (for better debugging)
          ReentrantJobMemberPtr m_job;   //!< the job itself
        };

        std::vector<JobEntry> m_jobList;                        //!< Holds the jobs
        std::string m_lastErrJob {"                                                                              "};//!< name of the last job, that failed (initialize with some spaces, to reserve the memory of the string to avoid memory allocation in real-time)

      };
    }
  }
}
