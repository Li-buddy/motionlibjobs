#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_list.h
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
//! This file is part of the motion library and implements the interface of all job lists.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <functional>
#include <string>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"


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
      //! @class IJobList
      //! This is the interface for all job lists.
      //! The job list is a sorted vector (sorted by priority) of function pointers, that may be called.
      class IJobList : public motion::core::IAmCreatable
      {
      public: // typedefs

        //! @brief defines the type of the job members, that are put into the job list
        typedef std::function<JobResult()> JobMemberPtr;

        //! @brief defines the type of the reentrant job members, that are put into the job list
        typedef std::function<JobResult(const JobListContext &context)> ReentrantJobMemberPtr;

      public: // methods

        virtual ~IJobList() noexcept = default;

        //! @brief Add a job to the job list
        //! 
        //! @param[in]     job                  Function pointer to the job member to be run.
        //! @param[in]     name                 Name of the job (for better debugging)
        //! @param[in]     sectionID            ID of the section in priority-list.
        //! @return                             Returns results of the jobs.
        virtual JobResult addJob(JobMemberPtr job, const char *name, SectionID sectionID) = 0;

        //! @brief Add a reentrant job to the job list
        //! 
        //! @param[in]     job                  Function pointer to the job member to be run.
        //! @param[in]     name                 Name of the job (for better debugging)
        //! @param[in]     sectionID            ID of the section in priority-list.
        //! @return                             Returns results of the jobs.
        virtual JobResult addJob(ReentrantJobMemberPtr job, const char *name, SectionID sectionID) = 0;

        //! @brief Calls all jobs in the job list from the start
        //!
        //! @return                     Returns results of the jobs.
        virtual JobResult runAllJobs() = 0;

        //! @brief Calls all reentrant jobs in the job list from the start
        //!
        //! @param[in]     context      context of the job execution
        //! @return                     Returns results of the jobs.
        virtual JobResult runAllJobs(const JobListContext &context) = 0;

        //! @brief run all jobs until a given section sequence number
        //! @param[in]   maxSectionSeq   maximum section sequence number (jobs with this number will be run last)
        //! @return      result of the jobs
        virtual JobResult runJobsBySecSeq(const SectionSeq maxSectionSeq) = 0;

        //! @brief run all jobs until a given section sequence number
        //! @param[in]   context            context of the job execution
        //! @param[in]   startSectionSeq    (optional) start section sequence number (set to NO_SECTION_FINISHED to start with the first section)
        //! @param[in]   maxSectionSeq      (optional) maximum section sequence number (jobs with this number will be run last, set to LAST_SECTION_FINISHED run until the last section)
        //! @return      result of the jobs
        virtual JobResult runJobsBySecSeq(const JobListContext &context, const SectionSeq startSectionSeq = NO_SECTION_FINISHED, const SectionSeq maxSectionSeq = LAST_SECTION_FINISHED) = 0;

        //! @brief Get the section sequence number of the last finished section (or NO_SECTION_FINISHED, when no sections are done)
        //! @return the section sequence number of the last finished section (or NO_SECTION_FINISHED, when no sections are done)
        virtual SectionSeq getLastFinishedSectionSeq( ) const = 0;

        //! @brief Returns, if all jobs were run already
        //!
        //! @return                     true, when all job were run already
        virtual bool finishedAllJobs() const = 0;

        //! @brief Resets the job list execution state.
        virtual void resetJobListExecution() = 0;

        //! @brief Get the name of the last job, that returned an error
        //! @return the name of the last job, that returned an error
        virtual const std::string &getErrJobName( ) const = 0;


        //! @brief Set the startsection for this joblist (resetJobListExecution() will set the start to this section again)
        //!        ATTENTION: Only use setStartSection() when the joblist ist complete.
        //!                   Adding Jobs after this Function call can leads to a wrong job sequence.
        //! @param[in]     sectionID            ID of the section in priority-list.
        //! @return        OK start section is set. 
        virtual JobResult setStartSection(SectionID sectionID) = 0;

        //! @brief Get the startsection for this joblist (that was set in setStartSection())
        //! @return        ID of the start section in priority-list. 
        virtual SectionID getStartSection() const = 0;

      };
    }
  }
}
