#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the geometry part position (e.g. X, Y, Z).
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
      /// @brief This is the interface for the geometry part position of a single motion command
      class IGeoPos
      {
      public: // methods

        /// @brief Destructor
        virtual ~IGeoPos() noexcept = default;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Reader functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief get the path position for a given position parameter (either from the start or the end of the path)
        /// @param[in]  param      position parameter at which the position is requested (way can be less than 0.0 or greater than path length to get extrapolated positions)
        /// @param[out] pos        position is returned here
        /// @param[in]  ref        reference of the position path way (either from the start or the end of the path)
        /// @return success or error
        virtual JobResult getGeoPos(double param, ::motion::core::cmd::PositionT& pos, PathReference ref = PathReference::PATH_START) = 0;

        /// @brief get the path start position (equal to getGeoPos(0.0, pos, PathReference::PATH_START))
        /// @param[out] pos        position is returned here
        /// @return success or error
        virtual JobResult getGeoPosStart(::motion::core::cmd::PositionT& pos) const = 0;

        /// @brief get the path end position (equal to getGeoPos(0.0, pos, PathReference::PATH_END))
        /// @param[out] pos        position is returned here
        /// @return success or error
        virtual JobResult getGeoPosEnd(::motion::core::cmd::PositionT& pos) const = 0;

        /// @brief get the path derivative vector for the position, for a given position parameter (either from the start or the end of the path)
        /// @param[in]  param      position parameter at which the position derivative vector is requested (way can be less than 0.0 or greater than path length to get extrapolated positions)
        /// @param[out] deriv      the path derivative vector for the position
        /// @param[in]  order      nth order derivative (DER_1->direction, DER_2->curvature)
        /// @param[in]  ref        reference of the position path way (either from the start or the end of the path)
        /// @return success or error
        virtual JobResult getGeoPosDeriv(double param, ::motion::core::cmd::PositionT& deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) = 0;

        /// @brief get the geometry position path type (e.g. LINEAR)
        /// @return the geometry position path type
        virtual GeoPosPathType getGeoPosPathType() const = 0;

        /// @brief get the position capability information (e.g. POS_XY)
        /// @return position capability information
        virtual ::motion::core::cmd::PosCap getPosCapInfo() const = 0;

        /// @brief get the consistency counter.
        ///        With this counter it can be checked, if a recalculation is necessary.
        /// @return consistency counter
        virtual std::uint32_t getConsistencyCounter() const = 0;

        /// @brief get the maximum parameter of the geometry (could be 0.0)
        /// @param[out]  paramMax    maximum parameter
        /// @return  success or error
        virtual JobResult getGeoParamMax(double& paramMax) = 0;

        /// @brief get the maximum way of position change. WayPos is the effective path length resulting from the Euclidean distance. 
        /// @param[out]  wayPosMax    effective path length in [m]
        /// @return  success or error
        virtual JobResult getGeoPosPathLength(double& wayPosMax) = 0;

        /// @brief get flag if movement at current command has some position part
        /// @param[out] flagPosMove      true if position is moving else false
        /// @return success or error  
        virtual JobResult getFlagPosMove(bool& flagPosMove) = 0;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Writer functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief set a new start position for the geometry (internal values are invalidated/updated)
        /// @param[in]  newPos      new start position
        /// @return success or error
        virtual JobResult setGeoPosStart(const ::motion::core::cmd::PositionT& newPos) = 0;

        /// @brief set a new end position for the geometry (internal values are invalidated/updated)
        /// @param[in]  newPos      new end position
        /// @return success or error
        virtual JobResult setGeoPosEnd(const ::motion::core::cmd::PositionT& newPos) = 0;

        /// @brief set the position capability information (e.g. POS_XY)
        /// @param[in]  posCap     position capability information
        virtual void setPosCapInfo(const ::motion::core::cmd::PosCap posCap) = 0;
        
        /// @brief set the internal dirty flag, that causes recalculation of internal data
        ///
        /// This must be called, whenever a global setting of the dynamics calculation (e.g. FeedGroup) is changed.
        virtual void setDirty() = 0;

      };
    }
  }
}
