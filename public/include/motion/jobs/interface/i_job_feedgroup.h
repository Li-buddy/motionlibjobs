#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface of the feedGroup job object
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
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/kin_basic_defs.h"
#include "motion/kinematics/defines/kin_basic_types.h"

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

      /// @brief The enum class specifies on which subset of the kinPos something should be applied.
      enum class KinPoseSubset
      {
        POSITION,        ///< just the position values are part of the subset
        ORIENTATION,     ///< just the orientation values are part of the subset
        ADD_AXES         ///< just the additional/auxiliary axes values are part of the subset
      };

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This is the interface of the feedGroup JobObject.
      class IJobObjFeedGroup
      {
      public: // methods

        /// @brief Destructor
        virtual ~IJobObjFeedGroup() noexcept = default;

        /// @brief set all values in kinPose to zero or identity orientation which not belong to the feedGroup.
        /// @param[in,out]  kinPose   Position values to check. Unused values are set 0. Unused Orientation is set to {1,0,0,0}
        /// @return success or error
        virtual JobResult stripKinPose(::motion::core::cmd::KinPose& kinPose) = 0;

        /// @brief Checks if the value in parameter subset is part of the feedGroup  
        /// @param[out]  isPart    true -> the value in parameter subset is part of the feedGroup 
        /// @param[in]   subset    Specifies the subset of the kinPos
        /// @return success or error
        virtual JobResult checkPartOfFeedGroup(bool &isPart, KinPoseSubset const subset) const = 0;

        /// @brief Overwrite the programmed feedgroup with the given one.
        ///
        /// Following calls of stripKinPose() and checkPartOfFeedGroup() will use the new feedgroup.
        /// The JobString will be shown as "feedGroup(orgFG[newFG])".
        /// The overwritten value is not automatically copied to inserted commands!
        /// 
        /// @param[in]  feedGroup     new feedgroup to be used from now on
        /// @return success or error
        virtual JobResult overwriteFeedGroup(::motion::core::cfg::FeedGroup feedGroup) = 0;

        /// @brief Overwrite the programmed feedgroup with the sum of the existing (maybe already overwritten) feedgroup and the given subset
        ///
        /// Following calls of stripKinPose() and checkPartOfFeedGroup() will use the new feedgroup.
        /// The JobString will be shown as "feedGroup(orgFG[newFG])".
        /// The overwritten value is not automatically copied to inserted commands!
        /// 
        /// @param[in]  addSubset     additional feedgroup part to be added to the currently used one
        /// @return success or error
        virtual JobResult addToFeedGroup(KinPoseSubset addSubset) = 0;

        /// @brief Merge the feedGroup to the given kinPoseInfo. Note that this only reduces the kinPoseInfo, which means a capability becomes less than more.
        /// @param[in,out]  kinPoseInfo   Capabilities of a kinPose at which the feedGroup was merged. Referring coordinate system was not changed
        /// @return success or error
        virtual JobResult mergeFeedGroupToKinPoseInfo(::motion::core::cmd::KinPoseInfo& kinPoseInfo) const = 0;

        /// @brief set flag to signal that the FeedGroup has been extended
        /// @param[in] flag   true if FeedGroup has been extended
        virtual void setFlagExtendedFG(bool flag) = 0;

        /// @brief get flag to signal if the FeedGroup has been extended
        /// @return flag,  true if FeedGroup has been extended
        virtual bool getFlagExtendedFG() const = 0;

        /// @brief set factor between orig and extended FG resulting ipoWays
        /// @param[in] factor   quotient of orig and extended FG ipoWays
        virtual void setFactorExtendedFG(double factor) = 0;

        /// @brief get factor between orig and extended FG resulting ipoWays
        /// @return factor, quotient of orig and extended FG ipoWays
        virtual double getFactorExtendedFG() const = 0;
      };
    }
  }
}
