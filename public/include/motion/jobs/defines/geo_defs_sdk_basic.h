#pragma once
/// @file
///
/// @brief Definitions relevant to geometry data, that are part of the MExA basic SDK.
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
namespace job
{
/// @brief defines the constant reference for the path modification function
enum class PathReference
{
  PATH_START,       ///< keep the path start constant
  PATH_END          ///< keep the path end constant
};
}  // namespace job
}  // namespace core
}  // namespace motion
