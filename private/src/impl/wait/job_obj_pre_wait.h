#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_obj_pre_wait.h
//!
//! @author     DC-AE/ENG6
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines the pre-wait object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
class TestJobObjPreWait;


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
      //! This macro prints the given parameter as string.
      #define _CLASS_NAME_(x)   (           # x )
      //! This macro maps the given parameter to a macro that prints it as string.
      #define CLASS_NAME(x)     (_CLASS_NAME_(x))


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      //! @class JobObjPreWait
      //! This is the job object class for the Wait.
      class JobObjPreWait : public JobObjectBase
      {
      public: // methods

        //! @brief Constructor.
        explicit JobObjPreWait() = default;
        //! @brief Destructor.
        virtual ~JobObjPreWait() noexcept = default;

        //! delete unwanted Copy Constructor.
        JobObjPreWait(const JobObjPreWait&) = delete;
        //! delete unwanted assignment Constructor.
        JobObjPreWait& operator=(JobObjPreWait const&) = delete;

        //! @brief This method returns the class name.
        //!
        //! @return                      Return class name.
        static const char* getClassName(void) { return (CLASS_NAME(JobObjPreWait)); }

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        virtual JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable* createNew() const final;
        IDType getID() const final;
        bool copyToInsertCmd() const final { return false;}

      private: // methods

        /// @brief This method check previous command state
        /// If the previous command has not done, return STS_PRE_WAIT_ACTIVE
        /// If the previous command has done, return STS_OK
        /// 
        /// @return STS_PRE_WAIT_ACTIVE if previous command has not done
        JobResult clearAndCheckWaitActive();

      private: // data
        const IObjPtr* m_iObjPtr {};         //!< (INPUT) Interface of the motion object
        const ICmdPtr* m_cmd {};             //!< (INPUT) cmd in which this job runs.
      };
    }
  }
}
