#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the interface for the reparametrization between two parametrizations par1 and par2.
///
///
/// SPDX-FileCopyrightText: Copyright (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <optional>
#include <functional>
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/base/defines/math_defs.h"
#include "motion/kinematics/defines/kin_basic_types.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace geo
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

      /// @brief function for calling a getter for a kinPose or derivative by parameter par
      using GeoKinPoseDerivFunc = std::function<void(double par, ::motion::core::math::DerivOrder order, cmd::KinPose& kinPose)>;

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      /// @brief This is the interface for the reparametrization between two parametrizations par1 and par2
      class IReparametrization
      {
      public: // methods

        /// @brief Destructor
        virtual ~IReparametrization() noexcept = default;

        /// @brief initialize the reparametrization
        /// @param[in]  kinPoseFct   function to get a kinPose or derivative by parameter par1
        /// @return success or error

        /// @brief initialize the reparametrization
        /// @param[in] par1Max        maximum value of parameter par1
        /// @param[in] kinPoseInfo    capabilities of considered kinPose
        /// @param[in] rotToLinConv   conversion factor to bring rotation to same dimension as translation
        /// @param[in] kinPoseFunc    function to get a kinPose or derivative by parameter par1
        /// @return 
        virtual job::JobResult init(const double par1Max, const cmd::KinPoseInfo& kinPoseInfo, const double rotToLinConv, const GeoKinPoseDerivFunc& kinPoseFunc) = 0;

        /// @brief returns the maximum parameter par1 of the generated table.
        /// @return maximum value of par1
        virtual double getPar1Max() const = 0;

        /// @brief returns the maximum parameter par2 of the generated table.
        /// @return maximum value of par2
        virtual double getPar2Max() const = 0;

        /// @brief get the parameter par2 by given parameter par1
        /// @param[in]  par1   parameter par1
        /// @return     parameter par2
        virtual double getPar2ByPar1(double par1) const = 0;

        /// @brief get the parameter par1 by given parameter par2
        /// @param[in]  par2   parameter par2
        /// @return     parameter par1
        virtual double getPar1ByPar2(double par2) const = 0;


        /// @brief Converts the given kinPose and its derivatives according to par1 at given parameter par1 to derivatives according to the other parametrization of par2.
        /// @param[in]  kinPoseDerivsWay1  up to three derivatives at par1.
        /// @param[out] kinPoseDerivsWay2  up to three derivatives at par2. Will have the same dimension of derivatives as kinPoseDerivsWay1.
        /// @return     success or error
        virtual job::JobResult convDerivsPar1ToDerivsPar2(const ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar1, ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar2) const = 0;

        /// @brief Get the flag if we have a linear reparametrization object.
        /// @return true if we have a linear reparametrization, else false.
        virtual bool getFlagIsLinearReparametrization() const = 0;

      };
    }
  }
}
