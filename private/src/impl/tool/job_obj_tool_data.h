#pragma once

/// @file
///
/// This file is part of the motion library and defines the JobObject for the tool selection (for kinematics command option).
///
/// @copyright (C) 2026 Bosch Rexroth AG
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
#include "motion/jobs/interface/i_tool_select.h"
#include "motion/kinematics/defines/kin_basic_types.h"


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
      class JobObjToolData : public JobObjectBase, public IToolSelect
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjToolData() = default;
        /// @brief Destructor
        virtual ~JobObjToolData() noexcept = default;

        // Implementation of IAmCreatable interface
        // *****************************************

        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;

        // Implementation of IJobObject interface
        // *****************************************
        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult setJobData(const IContainer* jobData) final;
        const IContainer* getJobData() const final;
        std::string getJobString( ) const final;

        // Implementation of IToolSelect interface
        // *****************************************

        Eigen::Vector3d getLenghthsVector() const final;
        motion::core::cmd::OrientationT getRotation() const final;
        motion::core::cmd::OriCap getRotationCap() const final;

        double getRadius() const final;
        motion::core::cfg::ToolDataEdgeOri getEdgeOri() const final;
        Eigen::Vector2d getEdgeDir() const final;
        const std::string& getName() final;

      private: // methods

        /// @brief determines the orientation direction vector dependend on the given edge orientation sector
        /// @param[in] edgeOri   the edge orientation sector
        /// @return    the edge orientation direction vector
        Eigen::Vector2d determineEdgeDir(motion::core::cfg::ToolDataEdgeOri edgeOri) const;

      private: // data
        motion::core::IToolSelectPtr m_iToolSelectPtr{this};  ///< (OUTPUT) interface to the selected tool data
        cmd::OptTLD m_toolData;                               ///< selected tool data of the cmd option.
      };
    }
  }
}
