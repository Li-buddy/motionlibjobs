#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_list.h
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
      //! @class JobList
      //! This is the base class of all job lists.
      class JobList : public IJobList
      {

      public: // methods

        //! C'tor.
        JobList();

        //! D'tor.
        virtual ~JobList() noexcept = default;

        JobResult addJob(JobMemberPtr job, const char *name, SectionID sectionID) final;
        JobResult runAllJobs() final;
        bool finishedAllJobs() const final;
        void resetJobListExecution() final;
        motion::core::IAmCreatable *createNew() const final;
        motion::core::IAmCreatable::IDType getID() const final;
        const std::string &getErrJobName( ) const final { return m_lastErrJob; }
        JobResult runJobsBySecSeq( const SectionSeq maxSectionSeq ) final;
        SectionSeq getLastFinishedSectionSeq( ) const final { return m_lastFinishedSectionSeq; }
        JobResult setStartSection(SectionID sectionID) final;
        SectionID getStartSection() const final;
        JobResult addJob(ReentrantJobMemberPtr /*job*/, const char* /*name*/, SectionID /*sectionID*/) final { return JobResult::ERR_INVALID_JOBLIST; }
        JobResult runAllJobs(const JobListContext& /*context*/) final { return JobResult::ERR_INVALID_JOBLIST; }
        JobResult runJobsBySecSeq(const JobListContext& /*context*/, const SectionSeq /*startSectionSeq*/ = NO_SECTION_FINISHED, const SectionSeq /*maxSectionSeq*/ = LAST_SECTION_FINISHED) final { return JobResult::ERR_INVALID_JOBLIST; }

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
          const char* m_name {};      //!< name of the job (for better debugging)
          JobMemberPtr m_job {};      //!< the job itself
        };

        std::vector<JobEntry> m_jobList;                        //!< Holds the jobs
        std::vector<JobEntry>::iterator m_nextJobSectionSeq;    //!< Index of the next job to be run
        std::vector<JobEntry>::iterator m_startJobSectionSeq;   //!< Index of the start job to be run
        SectionID m_startSectionID {};                                                    //!< section ID of the start section
        std::string m_lastErrJob {"                                                                              "};//!< name of the last job, that failed (initialize with some spaces, to reserve the memory of the string to avoid memory allocation in real-time)
        SectionSeq m_lastFinishedSectionSeq{ NO_SECTION_FINISHED };                       //!< sequence number of the last finished section

        bool m_tracesCreated {false};                                                     //!< the trace outputs have been created for this JobList
      };
    }
  }
}
