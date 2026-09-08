#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for active plane.
///
/// SPDX-FileCopyrightText: Copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_active_plane.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace test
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
  /// @brief This is the mockup for job active plane
  class MockActivePlane: public motion::core::job::IActivePlane
  {
  public: // methods
    /// @brief Destructor
    virtual ~MockActivePlane() noexcept = default;

    // ---------------------------------- Reader functions for PCS positions -----------------------------------
    motion::core::cmd::PositionT getPlaneCoordFromPos3(const motion::core::cmd::PositionT& posPCS) const override { return posPCS; }
    motion::core::cmd::Position2DT getPlaneCoordFromPos2(const motion::core::cmd::PositionT& posPCS) const override
    {
      motion::core::cmd::Position2DT posPlane {posPCS.x(), posPCS.y()};
      return posPlane;
    } 
    double getPlaneCoordFromPos(const motion::core::cmd::PositionT& pos, motion::core::cmd::ActivePlaneCoordIdx idx) const override { return pos[static_cast<std::uint8_t>(idx)]; }
    // ------------------------------------- Reader functions for index of the active plane coordinates -----------------------------
    std::array<std::uint8_t, motion::core::MAX_POS_CRDS> getPlaneCoordIdx() const override { return m_axis; }
    std::uint8_t getPlaneCoordIdx(motion::core::cmd::ActivePlaneCoordIdx idx) const override { return m_axis[static_cast<std::uint8_t>(idx)]; }
    // ------------------------------------- Reader functions capability -----------------------------------------------
    bool isPlaneCoordAvailable(motion::core::cmd::ActivePlaneCoordIdx idx) const override
    {
      if (m_axis[static_cast<std::uint8_t>(idx)] == motion::core::job::UNSET_IDX)
      {
        return false;
      }
      else
      {
        return true;
      }
    }
    // ------------------------------------- Writer functions for PCS positions -----------------------------
    void setPosFromPlaneCoord3(const motion::core::cmd::PositionT& newCoords, motion::core::cmd::PositionT& destPosPCS) const override { destPosPCS = newCoords; }
    void setPosFromPlaneCoord2(const motion::core::cmd::Position2DT& newCoords, motion::core::cmd::PositionT& destPosPCS) const override
    {
      destPosPCS.x() = newCoords.x();
      destPosPCS.y() = newCoords.y();
    }

    void setPlaneConfig(std::array < std::uint8_t, motion::core::MAX_POS_CRDS> config) {m_axis = config; }
    void resetPlaneConfig() { m_axis = {0, 1, 2}; }

  private: // data
    std::array<std::uint8_t, motion::core::MAX_POS_CRDS> m_axis {0, 1, 2};
  };
}
