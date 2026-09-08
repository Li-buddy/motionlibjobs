#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_obj_cont_motion.h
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
//! This file is part of the motion library and implements the job object for
//! continuous motion over multiple commands.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/ofANXg">https://inside-docupedia.bosch.com/confluence/x/ofANXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_obj_cont_motion.h"
#include "cmd_transition.h"
#include "prepare_zones.h"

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
      //! @class JobObjContMotion
      //! This is the interface for continuous motion over multiple commands.
      class JobObjContMotion : public IJobObjContMotion
      {
      public: // methods

        //! @brief Constructor
        JobObjContMotion() = default;
        //! @brief Destructor
        virtual ~JobObjContMotion() noexcept override = default;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        std::string getJobString() const final;

        IAmCreatable* createNew() const final;
        IDType getID() const final;

        void setCmdStartTransitionVel(double vel) final;

      private: // data

        CmdTransition m_cmdTransition;    //!< determine command transition limits
        PrepareZones m_prepZones;         //!< prepare zones sub function

      };
    }
  }
}
