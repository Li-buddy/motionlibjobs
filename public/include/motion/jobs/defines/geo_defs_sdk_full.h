#pragma once
/// @file
///
/// @brief Definitions relevant to geometry data, that are part of the MExA full SDK.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include "motion/jobs/defines/geo_defs_sdk_basic.h"

namespace motion
{
namespace core
{
namespace job
{

/// @brief geometry position path type
enum class GeoPosPathType
{
  NO_POS,       ///< no position
  LINEAR,       ///< line
  CIRCULAR,     ///< circle
  SPLINE,       ///< spline
};

/// @brief geometry orientation path type
enum class GeoOriPathType
{
  NO_ORI,       ///< no orientation
  SLERP,        ///< slerp
  LINEAR,       ///< linear
  SPLINE,       ///< spline
};

/// @brief geometry additional axes path type
enum class GeoAddAxesPathType
{
  NO_ADD_AXES,  ///< no additional axes
  LINEAR,       ///< linear
  SPLINE,       ///< spline
  ASYNC,        ///< asynchronous
};

}  // namespace job
}  // namespace core
}  // namespace motion
