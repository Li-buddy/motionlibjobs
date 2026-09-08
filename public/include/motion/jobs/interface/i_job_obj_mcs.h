#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the job object mcs.
/// 
/// SPDX-FileCopyrightText: Copyright  (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/kinematics/defines/joint_trafo_defs_sdk_basic.h"
#include "job_object_base.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace joint_trafo
    {
      enum class JntTrafoResult : std::uint32_t;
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
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      /// @brief This is the interface for the job object of mcs.
      class IJobObjMCS  
      {
      public: // methods

        /// @brief get IJobObjMCS from IJobOBject. This function can only be used if this class belongs to a JobObjMCS!
        /// @param[in]  jobObj  pointer to the IJobObj object
        /// @return  pointer from IJobObjMCS
        static IJobObjMCS* from(IJobObject* jobObj) noexcept;
              
        /// @brief Destructor
        virtual ~IJobObjMCS() noexcept = default;

        /// @brief get the point of work index of the job object
        /// @return point of work index
        virtual std::int32_t getPointOfWorkIndex() const = 0;

        /// @brief get the joint poses from the active joint transformation
        /// @param[in]      kinPoseIn                 Input ACS position for the joint transformation
        /// @param[out]     jointsPoses               Flattened 2D array to which the relative joint poses are returned.
        /// @return result of the request
        virtual motion::core::joint_trafo::JntTrafoResult getAdditionalJointPoses(const ::motion::core::cmd::KinPose& kinPoseIn, std::unique_ptr<::motion::core::cmd::PoseT[]> &jointsPoses) = 0;

        /// @brief get all capabilities from the transformation
        /// @param[out] allCapa                       All capabilities
        /// @return result of the request (ERR_DATA_NOT_EXIST if no transformation is available)
        virtual JobResult getAllJointTrafoCapabilities(::motion::core::joint_trafo::AllCapabilities& allCapa) const = 0;

        /// @brief re-initialize the joint transformation for an unbuffered command (e.g. DummyCmd, KinAbort, ...)
        virtual void reinitTrafoForUnbufferedCmd() = 0;
      };
    }
  }
}
