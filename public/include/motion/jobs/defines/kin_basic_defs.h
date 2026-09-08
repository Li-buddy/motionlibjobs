#pragma once

/// @file
///
/// This file is part of the motion library and defines the data types
/// for the feedGroup configuration of the kinematics .
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "kin_basic_defs_celix.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
namespace core
{
namespace cfg
{

/// @brief get a string from the feedGroup type
/// @param[in]  feedGroup  feedGroup type to be stringified
/// @return feedGroup type as string
inline const char* feedGroupToString(FeedGroup feedGroup)
{
  switch (feedGroup)
  {
    case FeedGroup::FG_XYZ:       return "FeedGroup XYZ";
    case FeedGroup::FG_XYZ_O_A:   return "FeedGroup XYZ_O_A";
    case FeedGroup::FG_XYZ_O:     return "FeedGroup XYZ_O";
    case FeedGroup::FG_XYZ_A:     return "FeedGroup XYZ_A";
    default:                      return "FeedGroup undef";
  }
}

/// @brief get a string from the feedGroup type
/// @param[in]  feedGroup  feedGroup type to be stringified
/// @return feedGroup type as string
inline const char* feedGroupToStringShort(FeedGroup feedGroup)
{
  switch (feedGroup)
  {
    case FeedGroup::FG_XYZ:       return "XYZ";
    case FeedGroup::FG_XYZ_O_A:   return "XYZ_O_A";
    case FeedGroup::FG_XYZ_O:     return "XYZ_O";
    case FeedGroup::FG_XYZ_A:     return "XYZ_A";
    default:                      return "undef";
  }
}

constexpr double MIN_FEEDGROUP_WAY_FACTOR = 0.01;  ///< feedGroup way should be greater than
                                                   ///< 1% of the complete way of movement.
}
}
}

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------

