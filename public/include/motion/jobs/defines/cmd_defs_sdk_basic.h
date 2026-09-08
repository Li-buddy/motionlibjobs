#pragma once
/// @file
///
/// @brief Defines relevant for command types.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include <string>
#include "motion/common/defines/obj_type_celix.h"

namespace motion
{
namespace core
{
namespace cmd
{
/// @brief  A generic command type ID, used to define command types and command option types.
struct CmdTypeID
{
  /// @brief Construct a CmdTypeID explicitly given a motion object type and a command name.
  /// @param[in] objType  A ObjectType value. Should be either AXIS or KINEMATIC.
  /// @param[in] name     The name of the command or command option
  explicit CmdTypeID(ObjectType objType = ObjectType::UNDEFINED,
                     const ::std::string& name = ::std::string()): m_objType(objType), m_name(name)
  {
  }

  ObjectType m_objType;       ///< motion object type for the command
  std::string m_name;       ///< name of the command

  /// @brief Compare operator, which enables ordering CmdTypeID objects.
  ///
  /// Enables this class to be used as a key value in associative STL containers (like set and map).
  /// @param[in] other  The other CmdTypeID object to compare with.
  /// @retval true      This object is ordered before other.
  /// @retval false     This object is NOT ordered before other.
  bool operator<(const CmdTypeID& other) const
  {
    if (m_objType != other.m_objType)
    {
      return m_objType < other.m_objType;
    }
    return m_name < other.m_name;
  }

  /// @brief Compare operator, which enables comparing CmdTypeID objects.
  ///
  /// @param[in] other  The other CmdTypeID object to compare with.
  /// @retval true      This object is the same as the other.
  /// @retval false     This object is NOT the same as the other.
  bool operator==(const CmdTypeID& other) const
  {
    if (m_objType == other.m_objType)
    {
      return m_name == other.m_name;
    }
    return false;
  }
};
}  // namespace cmd
}  // namespace core
}  // namespace motion
