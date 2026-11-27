#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the interface for the geometry 3d circle position.
/// 
/// SPDX-FileCopyrightText: Copyright (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <string>

#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_geo_pos.h"
#include "motion/kinematics/defines/cmd_kin_basic_types.h"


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
      /// @brief This is the interface for circlular position geometry
      class IGeoPosCircular : public IGeoPos
      {
      public: // methods

        /// @brief Destructor
        virtual ~IGeoPosCircular() noexcept = default;

        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Reader functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief gets the direction of the rotation
        /// @param[out] rotDir        direction of the rotation
        /// @return success or error
        virtual JobResult getRotationDir(motion::core::cmd::RotationDirection& rotDir) = 0;

        /// @brief gets the position of the circle center point
        /// @param[out] centerPoint   circle center point
        /// @return success or error
        virtual JobResult getCenterPoint(::motion::core::cmd::PositionT& centerPoint) const = 0;

        /// @brief gets the radius of the circle
        /// @param[out] radius        radius of the circle
        /// @return success or error
        virtual JobResult getRadius(double& radius) const = 0;

        /// @brief gets the starting angle of the circle path (in relation to the main coordinate)
        /// @param[out] startAngle    starting angle of the circle path
        /// @return success or error
        virtual JobResult getStartAngle(double& startAngle) = 0;

        /// @brief gets the ending angle of the circle path (in relation to the main coordinate)
        /// @param[out] endAngle      ending angle of the circle path
        /// @return success or error
        virtual JobResult getEndAngle(double& endAngle) = 0;

        /// @brief gets the rotation axis for the coordinate transformation
        /// @param[out] rotAxis       rotation axis for the coordinate transformation
        /// @return success or error
        virtual JobResult getRotationAxis(Eigen::Vector3d& rotAxis) = 0;

        /// @brief is it a full circle?
        /// @return  true = it's a full circle
        virtual bool isFullCircle( ) const = 0;

        
        // -------------------------------------------------------------------------------------------------------------------
        // -------------------------------------------- Writer functions -----------------------------------------------------
        // -------------------------------------------------------------------------------------------------------------------

        /// @brief sets the circle center
        ///        only relevant for 2D circles
        /// @param[in]  newCenterPoint  new center point
        /// @return success or error
        virtual JobResult setCenterPoint(const ::motion::core::cmd::PositionT& newCenterPoint) = 0;

        /// @brief sets the radius of the circle
        ///        only relevant for 2D circles   
        /// @param[in]  newRadius       new radius
        /// @return success or error
        virtual JobResult setRadius(const double& newRadius) = 0;

        /// @brief delete full circle flag
        virtual void deleteFullCircle() = 0;

        /// @brief sets the rotation of the circle
        ///        As the rotation is set, the circle type is also set from UNDEFINED to CENTER_POINT
        ///        (in fact the circle type does not matter for an inserted circle, but it must not be UNDEFINED to calculate the circle parameters)
        /// @param[in]  rotationDirection circle rotation CW (clockwise) or CCW (counter clockwise)
        /// @return success or error
        virtual JobResult setRotationDirection(const motion::core::cmd::RotationDirection& rotationDirection) = 0;

        /// @brief sets the circle intermediate point of a 3D circle
        ///        (the circle runs from the start point via this point to the end point)
        ///        The commanded circle data of the command are not evaluated anymore.
        /// @return success ot error (ERR_FKT_NOT_SUPPORTED in case of a 2D circle)
        virtual JobResult setGeoPosIntermediate(const ::motion::core::cmd::PositionT& newIntermediatePoint) = 0;

      };
    }
  }
}
