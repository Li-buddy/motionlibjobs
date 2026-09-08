#pragma once
/// @file
///
/// @brief Declaration of command option data definitions for celix interface
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

namespace motion
{
namespace core
{
namespace cmd
{
/// @brief polynomial transition mode
enum class PolyTransMode
{
  MODE_L1L2,         ///< polynomial transition mode L1L2
  MODE_EPS,          ///< polynomial transition mode EPS
};
}  // namespace cmd
}  // namespace core
}  // namespace motion
