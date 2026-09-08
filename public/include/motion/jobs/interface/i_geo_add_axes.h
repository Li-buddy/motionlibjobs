#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the geometry part additional axes.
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
      /// @brief This is the interface for the geometry part additional axes of a single motion command
      class IGeoAddAxes
      {
      public: // methods

        /// @brief Destructor
        virtual ~IGeoAddAxes() noexcept = default;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Reader functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief get the additional axes positions for a given additional axes parameter (either from the start or the end of the path)
        /// @param[in]  param       additional axes parameter at which the additional axes positions are requested (way can be less than 0.0 or greater than path length to get extrapolated additional axes positions)
        /// @param[out] addAxesPos  additional axes positions are returned here [MAX_AXES_PER_KIN = 16]
        /// @param[in]  ref         reference of the additional axes path way (either from the start or the end of the path)
        /// @return success or error
        virtual JobResult getGeoAddAxes(double param, double* addAxesPos, PathReference ref = PathReference::PATH_START) = 0;

        /// @brief get the path start additional axes positions (equal to getGeoAddAxes(0.0, addAxesPos, PathReference::PATH_START))
        /// @param[out] addAxesPos  additional axes positions are returned here [MAX_AXES_PER_KIN=16]
        /// @return success or error
        virtual JobResult getGeoAddAxesStart(double* addAxesPos) const = 0;

        /// @brief get the path end additional axes positions (equal to getGeoAddAxes(0.0, addAxesPos, PathReference::PATH_END))
        /// @param[out] addAxesPos  additional axes positions are returned here [MAX_AXES_PER_KIN=16]
        /// @return success or error
        virtual JobResult getGeoAddAxesEnd(double* addAxesPos) const = 0;

        /// @brief get the path derivative vector for additional axes, for a given additional axes parameter (either from the start or the end of the path)
        /// @param[in]  param      additional axes parameter at which the additional axes derivative vector is requested (way can be less than 0.0 or greater than path length to get extrapolated additional axes positions)
        /// @param[out] deriv      the path derivative vector for additional axes [MAX_AXES_PER_KIN=16]
        /// @param[in]  order      nth order derivative (DER_1->direction, DER_2->curvature)
        /// @param[in]  ref        reference of the additional axes path way (either from the start or the end of the path)
        /// @return success or error
        virtual JobResult getGeoAddAxesDeriv(double param, double* deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) = 0;

        /// @brief get the geometry additional axes path type (e.g. LINEAR)
        /// @return the geometry additional axes path type
        virtual GeoAddAxesPathType getGeoAddAxesPathType() const = 0;

        /// @brief get the additional axes type information (e.g. LIN_AXIS)
        /// @return additional axes type information
        virtual const ::motion::core::cmd::AxisInfo* getAddAxesTypeInfo() const = 0;

        /// @brief get the consistency counter.
        ///        With this counter it can be checked, if a recalculation is necessary.
        /// @return consistency counter
        virtual std::uint32_t getConsistencyCounter() const = 0;

        /// @brief get the maximum parameter of the geometry
        /// @param[out]  paramMax    maximum parameter
        /// @return  success or error
        virtual JobResult getGeoParamMax(double& paramMax) = 0;

        /// @brief get the maximum way of additional axes change. WayAdd is the Euclidean distance of additional axes with type rotational and linear. 
        /// The angular change of rotational axes is converted to path length via rotToLinFactor.
        /// @param[out]  wayAddMax    path length in [m]
        /// @return  success or error
        virtual JobResult getGeoAddAxesPathLength(double& wayAddMax) = 0;

        /// @brief get flag if movement at current command has some additional axes part
        /// @param[out] flagAddAxesMove      true if additional axes is moving else false
        /// @return success or error  
        virtual JobResult getFlagAddAxesMove(bool& flagAddAxesMove) = 0;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Writer functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief set new start additional axes positions for the geometry (internal values are invalidated/updated)
        /// @param[in]  newAddAxesPos     new start additional axes positions [MAX_AXES_PER_KIN=16]
        /// @return success or error
        virtual JobResult setGeoAddAxesStart(const double* newAddAxesPos) = 0;

        /// @brief set new end additional axes positions for the geometry (internal values are invalidated/updated)
        /// @param[in]  newAddAxesPos     new end additional axes positions [MAX_AXES_PER_KIN=16]
        /// @return success or error
        virtual JobResult setGeoAddAxesEnd(const double* newAddAxesPos) = 0;

        /// @brief set the additional axes type information (e.g. LIN_AXIS)
        /// @param[in]  addAxesType       additional axes type information
        virtual void setAddAxesTypeInfo(const ::motion::core::cmd::AxisInfo* addAxesType) = 0;

        /// @brief set the internal dirty flag, that causes recalculation of internal data
        ///
        /// This must be called, whenever a global setting of the dynamics calculation (e.g. FeedGroup) is changed.
        virtual void setDirty() = 0;

      };
    }
  }
}
