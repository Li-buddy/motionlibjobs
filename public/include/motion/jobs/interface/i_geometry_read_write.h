#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the geometry.
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/geo_defs.h"
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/jobs/interface/i_geo_pos.h"
#include "motion/jobs/interface/i_geo_ori.h"
#include "motion/jobs/interface/i_geo_add_axes.h"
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
      /// @brief This is the interface for the geometry of a single motion command
      class IGeometryReadWrite : public IGeometryRead
      {
      public: // methods

        /// @brief Destructor
        virtual ~IGeometryReadWrite() noexcept = default;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Writer functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief set a new start KinPose for the geometry (internal values are invalidated/updated)
        /// @param[in]  newKinPose     new start KinPose
        /// @return success or error
        virtual JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& newKinPose) = 0;

        /// @brief set a new end KinPose for the geometry (internal values are invalidated/updated)
        /// @param[in]  newKinPose     new end KinPose
        /// @return success or error
        virtual JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& newKinPose) = 0;

        // -------------------------------------------------------------------------------------------------------------------
        // ---- Functions for handling the interfaces for position, orientation, additional axes parts of the geometry -------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief get the interface with only the position part of the geometry
        /// @return     position interface
        virtual IGeoPos* getGeoPosItf() const = 0;

        /// @brief get the interface with only the orientation part of the geometry
        /// @return     orientation interface
        virtual IGeoOri* getGeoOriItf() const = 0;

        /// @brief get the interface with only the additional axes part of the geometry
        /// @return     additional axes interface
        virtual IGeoAddAxes* getGeoAddAxesItf() const = 0;
      };
    }
  }
}
