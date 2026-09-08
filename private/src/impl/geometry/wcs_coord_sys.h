#pragma once

/// @file
///
/// This file is part of the jobs library and defines the world coordinate system transformations
///
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/job_data_defs.h"

#include "motion/kinematics/interface/i_affine_coord_trafo.h"
#include "motion/common/interface/i_dia.h"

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
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------


       /// @brief This is the implementation of the wcs coordinate system transformations.
      class WcsCoordSys
      {
      public: // methods
        /// @brief Constructor.
        WcsCoordSys() = default;

        /// @brief Destructor
        virtual ~WcsCoordSys() noexcept = default;

        /// @brief initialize the relation between the kinematics' MCS and WCS
        /// @param[in] translation       cartesian position in three dimensions
        /// @param[in] rotation          orientation (quaternion based)
        virtual void initWCS(const motion::core::cmd::PositionT& translation, const motion::core::cmd::OrientationT& rotation);

        /// @brief Determine the capabilities of the WCS out of the MCS capabilities and the MCS to WCS transformation.
        /// @param[in]  capabilitiesMCS     input capabilities of a kinPose in {MCS}
        /// @param[out] capabilitiesWCS     calculated capabilities of a kinPose in {WCS}
        virtual void determineWCSCapability(const motion::core::cmd::KinPoseCapabilitiesT& capabilitiesMCS, motion::core::cmd::KinPoseCapabilitiesT& capabilitiesWCS) const;

        /// @brief Check the capabilities of the WCS regarding the MCS capabilities.
        /// @param[in]  capabilitiesMCS     capabilities of a kinPose in {MCS}
        /// @param[in]  capabilitiesWCS     capabilities of a kinPose in {WCS}
        /// @return true when the check was successful, else false.
        virtual bool checkWCSCapability(const motion::core::cmd::KinPoseCapabilitiesT& capabilitiesMCS, const motion::core::cmd::KinPoseCapabilitiesT& capabilitiesWCS) const;

        /// @brief Job for WCS backward transformation
        /// @param[in]  kinPoseWCS     kinPose in {WCS} as input
        /// @param[out] kinPoseMCS     calculated kinPose in {MCS} as output
        /// @param[in]  capabilities   capabilities of a kinPose in {MCS}
        /// @return     STATUS_OK, when okay.
        virtual motion::core::job::JobResult bwdTrafoWCS(const motion::core::cmd::KinPose& kinPoseWCS, motion::core::cmd::KinPose& kinPoseMCS, const motion::core::cmd::KinCapabilitiesT& capabilities) const;

        /// @brief Job for WCS forward transformation
        /// @param[in]  kinPoseMCS     kinPose in {MCS} as input
        /// @param[out] kinPoseWCS     calculated kinPose in {WCS} as output
        /// @param[in]  capabilities   capabilities of a kinPose in {MCS}
        /// @return     STATUS_OK, when okay.
        virtual motion::core::job::JobResult fwdTrafoWCS(const motion::core::cmd::KinPose& kinPoseMCS, motion::core::cmd::KinPose& kinPoseWCS, const motion::core::cmd::KinCapabilitiesT& capabilities) const;

      private: // methods

        /// @brief Check the pos capabilities of the WCS regarding the MCS capabilities.
        /// @param[in] posCapMCS pos capabilities of a kinPose in {MCS}
        /// @param[in] posCapWCS pos capabilities of a kinPose in {WCS}
        /// @return true when the check was successful, else false.
        bool checkPosCapability(const motion::core::cmd::PosCap& posCapMCS, const motion::core::cmd::PosCap& posCapWCS) const;

        /// @brief Check the ori capabilities of the WCS regarding the MCS capabilities.
        /// @param[in] oriCapMCS ori capabilities of a kinPose in {MCS}
        /// @param[in] oriCapWCS ori capabilities of a kinPose in {WCS}
        /// @return true when the check was successful, else false.
        bool checkOriCapability(const motion::core::cmd::OriCap& oriCapMCS, const motion::core::cmd::OriCap& oriCapWCS) const;

      private: // data

        std::unique_ptr<motion::core::geo::IAffineCoordTrafo> m_coordTrafoWcs {motion::core::geo::getAffineCoordTrafoObject()};   ///< interface to affine coord trafo for wcs
        motion::core::cmd::KinCapabilitiesT m_capMCS2WCS {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI};   ///< capabilities of the MCS to WCS transformation
      };
    }
  }
}  // namespace motion::core:job
