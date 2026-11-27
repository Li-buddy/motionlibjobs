#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for the active plane.
/// 
/// SPDX-FileCopyrightText: Copyright  (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <array>
#include <utility>
	

#include "motion/kinematics/defines/cmd_kin_basic_types.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/base/defines/motionsystem_defs.h"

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

      /// @brief Value, that indicates, that some index is not available.
      constexpr std::uint8_t UNSET_IDX = 255;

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

      /// @brief This is the interface for the active plane
      class IActivePlane
      {
      public: // methods

        /// @brief Destructor
        virtual ~IActivePlane() noexcept = default;


        // ---------------------------------- Reader functions for PCS positions -----------------------------------

        /// @brief Get the primary, secondary and perpendicular coordinate value for the active plane out of a PositionT structure
        ///
        /// When one of the coordinates is not available, its value is set to 0. You should check this, before using the values.
        /// You get in the result in x the primary coordinate value of the active plane, in y the secondary coordinate value and in
        /// z the perpendicular coordinate value. You can use this vector, to do calculations in 3D space (based on the active
        /// plane).
        /// 
        /// @param[in]  pos      given PCS position
        /// @return the primary, secondary and perpendicular coordinate value for the active plane
        virtual cmd::PositionT getPlaneCoordFromPos3(const cmd::PositionT& posPCS) const = 0;

        /// @brief Get the primary and secondary coordinate value for the active plane out of a PositionT structure
        ///
        /// When one of the coordinates is not available, its value is set to 0. You should check this, before using the values.
        /// You can use this method, when you are only interested in the values that are part of the active plane. You get in the
        /// result in x the primary coordinate value of the active plane and in y the secondary coordinate value (based on the active
        /// plane). The perpendicular coordinate value is not returned here. You can use this vector, to do calculations in 2D space
        /// (based on the active plane).
        /// 
        /// @param[in]  pos     given PCS position
        /// @return the primary and secondary coordinate value for the active plane
        virtual cmd::Position2DT getPlaneCoordFromPos2(const cmd::PositionT& posPCS) const = 0;

        /// @brief Get the primary, secondary or perpendicular coordinate value for the active plane out of a PositionT structure
        /// 
        /// When the requested coordinate is not available, the value 0 is returned. You should check this, before using the values.
        /// You can use this method, when you want to read just a single coordinate value.
        /// 
        /// @param[in]  pos       given PCS position
        /// @param[in]  idx       index of the requested value
        /// @return the primary, secondary or perpendicular coordinate value for the active plane (depending on the given index)
        virtual double getPlaneCoordFromPos(const cmd::PositionT& pos, cmd::ActivePlaneCoordIdx idx) const = 0;


        // ------------------------------------- Reader functions for index of the active plane coordinates -----------------------------

        /// @brief Get the primary, secondary and perpendicular coordinate index (0 to 2) for the active plane
        /// 
        /// When one of the coordinates is not available, its value is set to UNSET_IDX.
        /// This method is useful, when you require the indexes of the active plane (e.g. when you require assignment to auxilary parameters).
        ///
        /// Use case "Interpolation parameters of active plane in G-Code":
        ///    * you get parameters I, J, K with values for primary, secondary and perpendicular coordinate
        ///    * when G19 (ZX plane) is active, then you primary coordinate is Z and the secondary is X
        ///    * when a MoveCircular is commanded (with center point programming), you require K and I as offsets
        ///
        /// Code example for the use case:
        ///    const std::array<Meaning, MAX_POS_CRDS> expectedMeanings{ MeaningI, MeaningJ, MeaningK };
        ///    auto allCoordIdx = getCoordIdx();
        ///    cmd::PositionT commandedPosInActivePlaneSpace{};
        ///    std::uint32_t cnt = 0;
        ///    for (const auto& coordIdx : allCoordIdx)
        ///    {
        ///       if ((UNSET_IDX != coordIdx) && isMeaningCommanded(expectedMeanings[coordIdx]))
        ///       {
        ///          commandedPosInActivePlaneSpace[cnt] = getCommandedValue(expectedMeanings[coordIdx]);
        ///       }
        ///       ++cnt;
        ///    }
        /// 
        /// @return the primary, secondary and perpendicular coordinate index (0 to 2) for the active plane in an array
        virtual std::array<std::uint8_t, MAX_POS_CRDS> getPlaneCoordIdx() const = 0;

        /// @brief Get the primary, secondary or perpendicular coordinate index (0 to 2) for the active plane
        /// 
        /// When the requested coordinate is not available, the value UNSET_IDX is returned.
        /// see getCoordIdx() for usage/use case.
        /// 
        /// @param[in]  idx       index of the requested value
        /// @return the primary, secondary or perpendicular coordinate index (0 to 2) for the active plane, or UNSET_IDX if coordinate not exists
        virtual std::uint8_t getPlaneCoordIdx(cmd::ActivePlaneCoordIdx idx) const = 0;


        // ------------------------------------- Reader functions capability -----------------------------------------------

        /// @brief Return, if the requested coordinate is available and the index is valid (depends on the PosCapability of the command)
        /// @param[in]  idx       requested index
        /// @return true, if the requested coordinate is available and the index is valid
        virtual bool isPlaneCoordAvailable(cmd::ActivePlaneCoordIdx idx) const = 0;


        // ------------------------------------- Writer functions for PCS positions -----------------------------

        /// @brief Set the primary, secondary and perpendicular coordinate value in the given PCS position
        /// Reverse method of getPlaneCoordFromPose3().
        /// @param[in]  newCoords     new coodinates to be put into the given PCS position
        /// @param[out] destPosPCS    PCS position, in which the coordinates should be written
        virtual void setPosFromPlaneCoord3(const cmd::PositionT& newCoords, cmd::PositionT& destPosPCS) const = 0;

        /// @brief Set the primary and secondary coordinate value in the given PCS position
        /// Reverse method of getPlaneCoordFromPose2().
        /// @param[in]  newCoords     new coodinates to be put into the given PCS position
        /// @param[out] destPosPCS    PCS position, in which the coordinates should be written
        virtual void setPosFromPlaneCoord2(const cmd::Position2DT& newCoords, cmd::PositionT& destPosPCS) const = 0;

      };
    }
  }
}
