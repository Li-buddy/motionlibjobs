#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the geometry part orientation.
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/geo_defs.h"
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
      /// @brief This is the interface for the geometry part orientation of a single motion command
      class IGeoOri
      {
      public: // methods

        /// @brief Destructor
        virtual ~IGeoOri() noexcept = default;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Reader functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief get the path orientation for a given orientation parameter (either from the start or the end of the path)
        /// @param[in]  param      orientation parameter at which the orientation is requested (way can be less than 0.0 or greater than path length to get extrapolated orientation)
        /// @param[out] ori        orientation is returned here
        /// @param[in]  ref        reference of the orientation path way (either from the start or the end of the path)
        /// @return success or error
        virtual JobResult getGeoOri(double param, ::motion::core::cmd::OrientationT& ori, PathReference ref = PathReference::PATH_START) = 0;

        /// @brief get the path start orientation (equal to getGeoOri(0.0, ori, PathReference::PATH_START))
        /// @param[out] ori        orientation is returned here
        /// @return success or error
        virtual JobResult getGeoOriStart(::motion::core::cmd::OrientationT& ori) const = 0;

        /// @brief get the path end orientation (equal to getGeoOri(0.0, ori, PathReference::PATH_END))
        /// @param[out] ori        orientation is returned here
        /// @return success or error
        virtual JobResult getGeoOriEnd(::motion::core::cmd::OrientationT& ori) const = 0;

        /// @brief get the path derivative vector for the orientation, for a given orientation parameter (either from the start or the end of the path)
        /// @param[in]  param      orientation parameter at which the orientation derivative vector is requested (way can be less than 0.0 or greater than path length to get extrapolated orientation)
        /// @param[out] deriv      the path derivative vector for the orientation
        /// @param[in]  order      nth order derivative (DER_1->direction, DER_2->curvature)
        /// @param[in]  ref        reference of the orientation path way (either from the start or the end of the path)
        /// @return success or error
        virtual JobResult getGeoOriDeriv(double param, ::motion::core::cmd::OrientationT& deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) = 0;

        /// @brief get the geometry orientation path type (e.g. LINEAR)
        /// @return the geometry orientation path type
        virtual GeoOriPathType getGeoOriPathType() const = 0;

        /// @brief get the orientation capability information (e.g. ORI_2D)
        /// @return orientation capability information
        virtual ::motion::core::cmd::OriCap getOriCapInfo() const = 0;

        /// @brief get the consistency counter.
        ///        With this counter it can be checked, if a recalculation is necessary.
        /// @return consistency counter
        virtual std::uint32_t getConsistencyCounter() const = 0;

        /// @brief get the maximum parameter of the geometry (could be 0.0)
        /// @param[out]  paramMax    maximum parameter
        /// @return  success or error
        virtual JobResult getGeoParamMax(double& paramMax) = 0;

        /// @brief get the maximum way of orientation change. WayOri is an angular change between start and end orientation.
        /// The angular change is converted to path length via rotToLinFactor.
        /// @param[out]  wayOriMax    Angular change converted to path length in [m] by rotToLinFactor.
        /// @return  success or error
        virtual JobResult getGeoOriPathLength(double& wayOriMax) = 0;

        /// @brief get flag if movement at current command has some orientation part
        /// @param[out] flagOriMove      true if orientation is moving else false
        /// @return success or error  
        virtual JobResult getFlagOriMove(bool& flagOriMove) = 0;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Writer functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief set a new start orientation for the geometry (internal values are invalidated/updated)
        /// @param[in]  newOri     new start orientation
        /// @return success or error
        virtual JobResult setGeoOriStart(const ::motion::core::cmd::OrientationT& newOri) = 0;

        /// @brief set a new end orientation for the geometry (internal values are invalidated/updated)
        /// @param[in]  newOri     new end orientation
        /// @return success or error
        virtual JobResult setGeoOriEnd(const ::motion::core::cmd::OrientationT& newOri) = 0;

        /// @brief set the orientation capability information (e.g. ORI_2D)
        /// @param[in]  oriCap     orientation capability information
        virtual void setOriCapInfo(const ::motion::core::cmd::OriCap oriCap) = 0;

        /// @brief set the internal dirty flag, that causes recalculation of internal data
        ///
        /// This must be called, whenever a global setting of the dynamics calculation (e.g. FeedGroup) is changed.
        virtual void setDirty() = 0;

      };
    }
  }
}
