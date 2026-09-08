#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the geometry spline position (X, Y, Z).
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_geo_pos.h"
#include "motion/base/defines/math_defs.h"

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
      /// @brief This is the interface for the geometry five degree polynomial position part of a single motion command
      class IGeoPoly5Pos : public IGeoPos
      {
      public: // methods

        /// @brief Destructor
        virtual ~IGeoPoly5Pos() noexcept = default;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Writer functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief set a new derivative for polynoms's start condition
        /// @param[in]  order           order of derivative
        /// @param[in]  startDeriv      start derivative values
        /// @return success or error
        virtual JobResult setGeoStartDeriv(const motion::core::math::DerivOrder order, const ::motion::core::cmd::PositionT& startDeriv) = 0;

        /// @brief set a new derivative for polynoms's end condition
        /// @param[in]  order         order of derivative
        /// @param[in]  endDeriv      end derivative values
        /// @return success or error
        virtual JobResult setGeoEndDeriv(const motion::core::math::DerivOrder order, const ::motion::core::cmd::PositionT& endDeriv) = 0;

        /// @brief set the maximum parameter of the geometry
        /// @param[in]  paramMax    maximum parameter
        /// @return  success or error
        virtual JobResult setGeoParamMax(const double paramMax) = 0;

        /// @brief set the position of the original corner
        /// @param[in]  newPos    position of the corner
        /// @return  success or error
        virtual JobResult setGeoCornerPos(const ::motion::core::cmd::PositionT& newPos) = 0;


        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Reader functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief get the position of the original corner
        /// @param[out]  pos    position of the corner
        /// @return  success or error
        virtual JobResult getGeoCornerPos(::motion::core::cmd::PositionT& pos) const = 0;
      };
    }
  }
}
