#pragma once
/// @file
///
/// @brief Defines relevant for command option duration.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include "motion/jobs/defines/cmd_defs_sdk_basic.h"

namespace motion
{
namespace core
{
namespace cmd
{
/// @brief Duration of the command option
enum class CmdOptDuration
{
  NO_CMD = 0,       ///< option switched off
  NEXT_CMD,         ///< option valid only for next command
  NEXT_TWO_CMD,     ///< option effects the next two commands
  PERM_CMD,         ///< option valid as long as not deactivated
  ENDLESS_CMD       ///< option is endless valid (unremoveable!)
};
/// @brief Class Enum that defines the exit strategy when the command option is switched off
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/mUNVNg">https://inside-docupedia.bosch.com/confluence/x/mUNVNg</a>
enum class CmdOptExitStrategy
{
  DEFAULT,        ///< no special strategy
  ONE_FINAL_CMD,  ///< do one more final command
};

/// @brief Reference whose version counter is increased when a geometry related command option is switched.
///
/// @note The numeric values are part of the SDK contract and must never change.
///       New entries are appended with the next free value; consumers must ignore unknown values.
enum class GeoVersionScope : std::uint32_t
{
  NONE = 0U,        ///< no version increase required
  ALL = 1U,         ///< every versioned reference is affected
  PCS = 2U,         ///< product coordinate system changed
  MCS = 3U,         ///< machine coordinate system changed
  PLANE = 4U,       ///< active working plane changed
  TOOL_LENGTH = 5U, ///< tool length changed
  // append new entries here, never renumber
};

/// @brief Class Enum that defines when the COS version is increased while a command option is switched off
/// Note: BEFORE_EXIT is only evaluated for permanent command options, since ONCE command options do not have an exit strategy.
enum class COSVersionIncreaseTiming
{
  AFTER_EXIT = 0,   ///< default: increase when the command option is finally removed (after the exit strategy has been processed)
  BEFORE_EXIT,      ///< increase before the exit strategy is processed, so that a final command already sees the change
};

/// @brief Description of the coordinate system version increase while a command option is switched off
struct COSVersionIncreaseOnExit
{
  GeoVersionScope           m_cos {GeoVersionScope::NONE};                     ///< reference whose version counter is increased when the command option is switched
  COSVersionIncreaseTiming  m_timing {COSVersionIncreaseTiming::AFTER_EXIT};   ///< point in time at which the version is increased
};

}  // namespace cmd
}  // namespace core
}  // namespace motion
