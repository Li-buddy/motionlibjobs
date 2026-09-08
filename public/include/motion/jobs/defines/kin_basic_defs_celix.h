#pragma once
/// @file
///
/// @brief Declaration of kinematics basic definitions for celix interface
///
/// SPDX-FileCopyrightText: Copyright (c) 2024..2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
namespace core
{
namespace cfg
{

/// @brief defines the tool orientation sector/quadrant in working plane.
enum class ToolDataEdgeOri : std::uint32_t
{
  NO_ORI = 0,    ///< no tool orientation
  ORI1,          ///< tool edge orientation 1: +/+ direction in working plane
  ORI2,          ///< tool edge orientation 2: -/+ direction in working plane
  ORI3,          ///< tool edge orientation 3: -/- direction in working plane
  ORI4,          ///< tool edge orientation 4: +/- direction in working plane
  ORI5,          ///< tool edge orientation 5: +/0 direction in working plane
  ORI6,          ///< tool edge orientation 6: 0/+ direction in working plane
  ORI7,          ///< tool edge orientation 7: -/0 direction in working plane
  ORI8           ///< tool edge orientation 8: 0/- direction in working plane
};

/// @brief feedGroup types
enum class FeedGroup
{
  FG_XYZ = 0,    ///< feedGroup x,y,z coordinate without orientation and without auxiliary axes
  FG_XYZ_O,      ///< feedGroup x,y,z coordinate with orientation and without auxiliary axes
  FG_XYZ_A,      ///< feedGroup x,y,z coordinate without orientation and with auxiliary axes
  FG_XYZ_O_A,    ///< feedGroup x,y,z coordinate with orientation and with auxiliary axes
  COUNT          ///< undefined feedGroup with the Number of elements, must be the last entry
};
}  // namespace cfg
}  // namespace core
}  // namespace motion
