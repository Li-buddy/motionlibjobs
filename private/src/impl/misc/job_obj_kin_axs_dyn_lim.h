#pragma once

// ---------------------------------------------------------------------------
//
/// @file       job_obj_kin_axs_dyn_lim.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2021
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements the job object for
/// additional limitation of the kinematics axis dynamics.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/6B9gYg">https://inside-docupedia.bosch.com/confluence/x/6B9gYg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/common/interface/i_dia.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/interface/i_kin_cmd.h"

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
      /// @class JobObjKinAxsDynLim
      /// This is the interface for the job object of additional limitation of the kinematics axis dynamics.
      class JobObjKinAxsDynLim : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjKinAxsDynLim() = default;
        /// @brief Destructor
        virtual ~JobObjKinAxsDynLim() noexcept = default;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs( IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        std::string getJobString( ) const final;


        JobResult setJobData(const IContainer* optValues) final;
        const IContainer* getJobData() const final;
        JobResult copyOutputs(IJobObject* destObj) const final;

      private: // methods

        /// @brief This method overwrites the axis configuration of all kinematics axes, of which the dynamics should be reduced
        /// @return  Return value indicating success or error.
        JobResult overwriteKinAxsCfgJob();


        /// @brief overwrite the dynamic limits of the kinematics axis with the given source parameters
        /// @param[in]  dest    overwrite the values in this configuration object
        /// @param[in]  src     get the values from here
        void overwriteKinAxsCfg(cfg::IAxsCfg* dest, const cmd::DynamicLimitsT& src);

      private: // data

        const IObjPtr* m_iObj {};                              ///< (INPUT) Pointer to the kinematics
        const KinAxsCfg* m_inKinAxsCfg {};                     ///< (INPUT) Array for kinematics axes configuration access
        KinAxsCfg m_outKinAxsCfg {};                           ///< (OUTPUT) overwritten array for kinematics axes configuration access

        motion::core::cmd::OptionKinAxsDynLim m_jobContainer;  ///< container with job parameters
        motion::core::cmd::OptionKinAxsDynLimT m_jobData;      ///< job parameters

        std::unique_ptr<cfg::IAxsCfg> m_cfgCopies[MAX_AXES_PER_KIN] {};   //!< hold the overwritten copies here
      };
    }
  }
}
