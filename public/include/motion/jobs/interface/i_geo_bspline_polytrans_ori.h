#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the geometry BSpline polytrans orientation.
/// 
/// @copyright  (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_geo_ori.h"
#include "motion/base/defines/math_defs.h"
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

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      /// @brief This is the interface for the geometry BSpline orientation of a polytrans motion command
      class IGeoBSplinePolytransOri : public IGeoOri
      {
      public: // methods

        /// @brief Destructor
        virtual ~IGeoBSplinePolytransOri() noexcept = default;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Reader functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------
        /// @brief get orientation and first three orientation derivatives according curve parameter, for a given curve parameter
        /// (either from the start or the end of the path)
        /// @param[in]  curveParam    orientation curve parameter at which the orientation is requested (param can be less than 0.0 or
        ///                           greater than max parameter to get extrapolated orientation)
        /// @param[out] oriDerivs     structure with orientation and optional first three derivatives
        /// @param[in]  ref           reference of the orientation path way (either from the start or the end of the path)
        /// @return success or error
        virtual JobResult getGeoOriDerivAll(double curveParam, motion::core::cmd::OriAndOriDerivs& oriDerivs, PathReference ref = PathReference::PATH_START) = 0;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Writer functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief set a new derivative for polynoms's start condition
        /// @param[in]  derivOrder      order of derivative
        /// @param[in]  startDeriv      start derivative values
        /// @return success or error
        virtual JobResult setGeoStartDeriv(const motion::core::math::DerivOrder derivOrder, const ::motion::core::cmd::OrientationT& startDeriv) = 0;

        /// @brief set a new derivative for polynoms's end condition
        /// @param[in]  derivOrder    order of derivative
        /// @param[in]  endDeriv      end derivative values
        /// @return success or error
        virtual JobResult setGeoEndDeriv(const motion::core::math::DerivOrder derivOrder, const ::motion::core::cmd::OrientationT& endDeriv) = 0;

        /// @brief set the maximum parameter of the geometry
        /// @param[in]  paramMax    maximum parameter
        /// @return  success or error
        virtual JobResult setGeoParamMax(const double paramMax) = 0;

      };
    }
  }
}
