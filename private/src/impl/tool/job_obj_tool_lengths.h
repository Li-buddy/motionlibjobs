#pragma once

/// @file
///
/// This file is part of the motion library and defines the JobObject for the tool lengths correction (for kinematics command option).
///
/// @copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/common/interface/i_dia.h"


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
namespace motion
{
  namespace core
  { 
    class IContainer;
  }
}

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
      /// @brief Job object for tool lengths correction.
      class JobObjToolLengths : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjToolLengths() = default;
        /// @brief Destructor
        virtual ~JobObjToolLengths() noexcept = default;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        JobResult setJobData(const IContainer* jobData) final;
        const IContainer* getJobData() const final;
        std::string getJobString( ) const final;

      private: // methods
        /// @brief get the tool length parameters
        /// @return     the tool length parameters
        const cmd::OptTLD& getParam() const;

        /// @brief Job for backward transformation
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult bwdTrafo(const JobListContext &context);

        /// @brief Job for backward transformation
        /// @param[in]  pcsPos     PCS Position
        /// @param[out] mcsPos     calculated MCS position
        /// @param[in]  kinPoseCap  capabilities of the kinematics
        /// @return     STATUS_OK, when okay.
        JobResult bwdTrafo(const cmd::KinPose* tcpPos, cmd::KinPose& flangePos, const motion::core::cmd::KinCapabilitiesT& kinPoseCap);

        /// @brief Job for forward transformation
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult fwdTrafo(const JobListContext &context);

        /// @brief  Checks against the capabilities whether the rotation has to be applied on orientation
        /// @param[in]  kinPoseCap  capabilities of the kinematics
        /// @return        true: apply
        bool applyRotToOri(const motion::core::cmd::KinCapabilitiesT& kinPoseCap) const;

        /// @brief read the selected tool data from the registered tool data interface
        /// @param[in]  toolSelectPtr  pointer to the tool data interface
        void getToolDataFromInterface(const motion::core::IToolSelectPtr* toolSelectPtr);

      private: // data
        cmd::OptTLD m_toolData;                     ///< parameter of the cmd option.

        const KinematicsPos* m_tcpPosExec{};                    ///< (INPUT)  position refering to PCS (backward transformation in execution joblist)
        KinematicsPos m_flangePosExec;                          ///< (OUTPUT) position refering to MCS (backward transformation in execution joblist)

        const KinCapabilities* m_capabilities {};         ///< (INPUT) capabilities of the kinematics
      };
    }
  }
}
