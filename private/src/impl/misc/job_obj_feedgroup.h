#pragma once

/// @file
///
/// This file is part of the motion library and implements the job object to
/// modify the resulting path parameter based on a given feedGroup.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <optional>
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_job_feedgroup.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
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
    namespace dia
    {
      class IDia;
    }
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

      /// @brief This is the job object class for the feedGroup functionality.
      class JobObjFeedGroup : public JobObjectBase, public IJobObjFeedGroup
      {
      public: // methods

        /// @brief Constructor.
        explicit JobObjFeedGroup() = default;
        /// @brief Destructor.
        virtual ~JobObjFeedGroup() noexcept = default;
        
        /// delete unwanted Copy Constructor.
        JobObjFeedGroup(const JobObjFeedGroup&) = delete;
        /// delete unwanted assignment Constructor.
        JobObjFeedGroup& operator=(JobObjFeedGroup const&) = delete;
        
        /// @brief This method returns the class name.
        ///
        /// @return   Return class name.
        static const char* getClassName(void) { return (CLASS_NAME(JobObjFeedGroup)); }

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler *handler) final;
        JobResult registerInputs(IJobDataHandler *handler) final;
        JobResult setJobData(const IContainer* jobData) final;
        const IContainer* getJobData() const final;
        JobResult checkParameter(const IContainer* optValues, dia::IDia* diagnosis) const final;
        JobResult stripKinPose(::motion::core::cmd::KinPose& kinPose) final;
        JobResult checkPartOfFeedGroup(bool &isPart, KinPoseSubset const subset) const final;
        JobResult overwriteFeedGroup(::motion::core::cfg::FeedGroup feedGroup) final;
        JobResult addToFeedGroup(KinPoseSubset addSubset) final;
        std::string getJobString() const final;
        JobResult mergeFeedGroupToKinPoseInfo(::motion::core::cmd::KinPoseInfo& kinPoseInfo) const final;
        void setFlagExtendedFG(bool flag) final;
        bool getFlagExtendedFG() const final;
        void setFactorExtendedFG(double factor) final;
        double getFactorExtendedFG() const final;

        IAmCreatable *createNew() const final;
        IDType getID() const final;

      private: // data

        // output
        IJobObjFeedGroupPtr m_iJOFeedGroupPtr;              ///< (OUTPUT) provided feed group interface

        cmd::OptFeedGroup m_jobContainer;                   ///< container with job parameters
        std::optional<cfg::FeedGroup> m_ovrFeedGroup {};    ///< overwritten feedgroup
        bool m_flagExtendedFG {false};                      ///< flag if the FeedGroup was extended because of no movement at orig FG
        double m_factorExtendedFG {1.0};                    ///< factor between orig and extended FG resulting ipoWays (is used to increase dynamics)
      };
    }
  }
}
