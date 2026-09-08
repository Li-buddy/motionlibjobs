#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_data_id_mgr.h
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
//! This file is part of the motion library and defines the job data id manager.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_data_id_mgr.h"

#ifdef __linux__
  #define MOTION_LIB_JOBS_API
#else
  #ifdef motion_lib_jobs_EXPORTS
    #define MOTION_LIB_JOBS_API __declspec(dllexport)
  #else
    #define MOTION_LIB_JOBS_API __declspec(dllimport)
  #endif
#endif

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

class TestJobSectionMgr;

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
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      //! @class JobDataIDMgr
      //! This is the interface of the job data id manager.
      class JobDataIDMgr : public IJobDataIDMgr
      {
        friend class ::TestJobSectionMgr;   //!< requires access for unit tests

      public:
        // @brief Destructor
        virtual ~JobDataIDMgr() noexcept = default;

        //! @brief get an instance of the JobDataIDMgr
        //!
        //! This is part of the singleton pattern. When no instance exists, one is created.
        //! @return    an instance of the JobDataIDMgr
        static JobDataIDMgr *getInstance();

      protected:
        //! @brief get JobDataIDMgr singleton reference (only for test)
        //! @return JobDataIDMgr singleton reference
        MOTION_LIB_JOBS_API static JobDataIDMgr **getInstancePointer() { return &s_manager; };

      private:
        //! @brief constructor
        //!
        //! This is part of the singleton pattern. Get an instance with getInstance().
        JobDataIDMgr() = default;

      private:
        static JobDataIDMgr *s_manager;   //!< This is part of the singleton pattern.Holds the single instance.

      };
    }
  }
}

#undef MOTION_LIB_JOBS_API
