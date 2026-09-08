#pragma once

/// @file
///
/// This file is part of the robotics library and defines the interface to transform kinematic poses
/// and their derivatives between two coordinate systems (COS A and COS B).
///
/// SPDX-FileCopyrightText: Copyright (C) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"

#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/kinematics/defines/kin_basic_types.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

namespace motion { namespace core { namespace cmd { class ICmd; } } }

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
      constexpr IAmCreatable::IDType KIN_POSE_COS_TRAFO_ID = "motion::core::job::KinPoseCosTrafo";   ///< IDType of the KinPoseCosTrafo interface
      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This is the interface to a helper class to transform kinematic poses and their derivatives between two coordinate systems A and B.
      ///
      /// The class holds the frame of COS A expressed in COS B (and its inverse) and provides transformations in both
      /// directions for a kinPose, a kinPose derivative and for a kinPose together with its derivatives.
      /// As long as the class is not initialized, all transformations return their input unchanged (identity behavior).
      class IKinPoseCosTrafo : public ::motion::core::IAmCreatable
      {
      private: // types


      public: // methods
        /// @brief Destructor
        virtual ~IKinPoseCosTrafo() noexcept = default;

        /// @brief Initializes the transformation directly by the frame of COS A expressed in COS B.
        /// @param[in]  aInB   frame of COS A expressed in COS B
        virtual void initFromTrafo(const cmd::KinPose& aInB) = 0;

        /// @brief Initializes the transformation by two commands, COS A and COS B are the PCS of the given commands.
        ///
        /// The origin of the PCS of cmdA is determined by a backward transformation into the MCS and is expressed
        /// in the PCS of cmdB by a forward transformation.
        /// @param[in]  cmdA   command that defines COS A (its PCS)
        /// @param[in]  cmdB   command that defines COS B (its PCS)
        /// @return STS_OK   frame could be determined
        ///         ERR_*    one of the required transformations failed
        virtual JobResult initFromCmds(cmd::ICmd* cmdA, cmd::ICmd* cmdB) = 0;

        /// @brief Initializes the transformation by the frame of COS B expressed in a constant base COS and a command for COS A.
        ///
        /// The given frame is only transformed by a forward transformation of cmdA from the base COS into the PCS of cmdA.
        /// @param[in]  bInBase     frame of COS B expressed in the base COS (base COS is constant for A and B)
        /// @param[in]  baseCos     coordinate system in which bInBase is expressed
        /// @param[in]  cmdA        command that defines COS A (its PCS)
        /// @return STS_OK   frame could be determined
        ///         ERR_*    the required transformation failed
        virtual JobResult initFromBaseTrafoAndCmd(const cmd::KinPose& bInBase, cmd::CoordSys baseCos, cmd::ICmd* cmdA) = 0;

        /// @brief Resets the transformation to the uninitialized state (all transformations act as identity).
        virtual void reset() = 0;

        /// @brief Is a transformation available?
        /// @return true, if the class was initialized successfully
        virtual bool isValid() const = 0;

        /// @brief Returns the frame of COS A expressed in COS B
        virtual const cmd::KinPose& getTrafoAInB() const = 0;

        /// @brief Returns the frame of COS B expressed in COS A
        virtual const cmd::KinPose& getTrafoBInA() const = 0;

        /// @brief Transforms a kinematic pose from COS A into COS B.
        /// @param[in]  kinPoseInA   kinematic pose expressed in COS A
        /// @return the kinematic pose expressed in COS B
        virtual cmd::KinPose transformKinPoseAToB(const cmd::KinPose& kinPoseInA) const = 0;

        /// @brief Transforms a kinematic pose from COS B into COS A.
        /// @param[in]  kinPoseInB   kinematic pose expressed in COS B
        /// @return the kinematic pose expressed in COS A
        virtual cmd::KinPose transformKinPoseBToA(const cmd::KinPose& kinPoseInB) const = 0;

        /// @brief Transforms a kinematic pose derivative from COS A into COS B.
        ///
        /// A derivative is a direction, so only the rotational part of the frame is applied and the additional axes stay unchanged.
        /// @param[in]  kinPoseDerivInA   kinematic pose derivative expressed in COS A
        /// @return the kinematic pose derivative expressed in COS B
        virtual cmd::KinPose transformKinPoseDerivAToB(const cmd::KinPose& kinPoseDerivInA) const = 0;

        /// @brief Transforms a kinematic pose derivative from COS B into COS A.
        ///
        /// A derivative is a direction, so only the rotational part of the frame is applied and the additional axes stay unchanged.
        /// @param[in]  kinPoseDerivInB   kinematic pose derivative expressed in COS B
        /// @return the kinematic pose derivative expressed in COS A
        virtual cmd::KinPose transformKinPoseDerivBToA(const cmd::KinPose& kinPoseDerivInB) const = 0;

        /// @brief Transforms a kinematic pose together with its available derivatives from COS A into COS B.
        /// @param[in]  kinPoseAndDerivsInA   kinematic pose and derivatives expressed in COS A
        /// @return the kinematic pose and derivatives expressed in COS B
        virtual cmd::KinPoseAndDerivs transformKinPoseAndDerivsAToB(const cmd::KinPoseAndDerivs& kinPoseAndDerivsInA) const = 0;

        /// @brief Transforms a kinematic pose together with its available derivatives from COS B into COS A.
        /// @param[in]  kinPoseAndDerivsInB   kinematic pose and derivatives expressed in COS B
        /// @return the kinematic pose and derivatives expressed in COS A
        virtual cmd::KinPoseAndDerivs transformKinPoseAndDerivsBToA(const cmd::KinPoseAndDerivs& kinPoseAndDerivsInB) const = 0;
      };
    }
  }
}
