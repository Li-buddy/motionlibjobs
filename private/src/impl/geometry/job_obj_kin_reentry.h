#pragma once

/// @file
///
/// @brief This header file is part of the motion library and declarates the ReEntry job object interface
/// to provide the ReEntry aproach point (start, break, end)
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <atomic>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_geo_pos.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion::core::data
{
  class IKinReEntryData;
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
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------
      /// This macro prints the given parameter as string.


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      /// @brief This is the job object class for the kinematics ReEntry functionality.
      class JobObjKinReEntry : public JobObjectBase
      {

      public: // methods

        /// @brief Constructor
        explicit JobObjKinReEntry() = default;
        /// @brief Destructor
        virtual ~JobObjKinReEntry() noexcept = default;


        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable* createNew() const final;
        IDType getID() const final;
        std::string getJobString() const final;
        bool copyToInsertCmd() const final
        {
          return false;
        }
      private: // methods
        /// @brief retrieve the target position from the re-entry data and write it to the geometry interface
        /// param[in] reEntryData    reference to the re-entry data interface
        /// param[in] approachPoint  selection of the approach point (start, break, end)
        /// @return true if the target position was successfully determined and written to the geometry interface, false otherwise
        JobResult determineTargetPos(motion::core::data::IKinReEntryData &reEntryData, motion::core::cmd::ReEntryApproach approachPoint);

        /// @brief prepare the target position by checking if the re-entry data is valid and retrieve the approach point from the re-entry data and write it to the geometry interface
        /// @return true if the re-entry job was successfully prepared, false otherwise
        JobResult prepareTargetPos();

        /// @brief Take over the dynamic limits of the restart command.
        ///
        /// The ReEntry command has no programmable dynamic limits. As long as the restart command is unknown, the
        /// configured path limits of the kinematics are used (see init()). As soon as the background thread has re-created
        /// the restart command, its dynamic limits are used instead.
        ///
        /// @param[in]  reEntryData    re-entry data of the kinematics
        JobResult takeOverDynamicLimits(const motion::core::data::IKinReEntryData& reEntryData);
      private: // data

        // **************** Preparation data **************************
        const ObjKinData* m_kinData {};                    ///< (INPUT) kinematics data for updating interpolated coordinate system positions
        const ObjKinCfg* m_kinCfg {};                      ///< (INPUT) kinematics configuration for default values
        const IObjPtr* m_iObjPtr {};                       ///< (INPUT) Interface of the motion object
        const ICmdPtr* m_cmd {};                           ///< (INPUT) cmd in which this job runs.

        const motion::core::cmd::kin::KinCmdReentryData* m_cmdData {};  ///< (INPUT) approach point selection
        const IGeometryReadWritePtr* m_iGeoIf {};          ///< (INPUT) this is the geometry interface for start and end position
        motion::core::cmd::DynamicLimits *m_cmdDynamicLimits {};///< (MUTABLE INPUT) dynamic limits of the command from restart cmd
        bool  m_reEntryRequested {};                       ///< Flag to indicate if a re-entry was requested (true) or not (false)
      };
    }
  }
}
