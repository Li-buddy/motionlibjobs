#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_obj_cont_motion.h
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
//! This file is part of the motion library and defines some specific interface for the job object for
//! continuous motion over multiple commands.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"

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

      /// @brief JobObject ID for this job object
      constexpr motion::core::IAmCreatable::IDType JOB_OBJ_CONT_MOTION_ID = "motion::core::ipo::JobObjContMotion";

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
      //! @class IJobObjContMotion
      //! This is the interface for continuous motion over multiple commands.
      class IJobObjContMotion : public JobObjectBase
      {
      public: // methods

        //! @brief Destructor
        virtual ~IJobObjContMotion() noexcept = default;

        /// @brief set the command start transition velocity from a other command
        /// @param[in]   vel   the new command start transition velocity
        virtual void setCmdStartTransitionVel(double vel) = 0;

      };
    }
  }
}
