#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_data_id_mgr.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines the interface for the
//! job data id manager.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/types/i_container.h"
#include "motion/jobs/id_manager.h"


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

      //! @class IJobDataIDMgr
      //! This is the interface of the job data id manager.
      class IJobDataIDMgr : public IDManager< DataID >
      {
      public:
        //! @brief Destructor
        virtual ~IJobDataIDMgr() noexcept = default;
      };

      extern "C" IJobDataIDMgr *getJobDataIdMgr();
    }
  }
}
