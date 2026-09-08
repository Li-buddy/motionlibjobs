#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the ASUB-specific command buffer interface.
/// 
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include <cstdint>
#include "motion/jobs/defines/cmd_statusdefs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion::core::cmd
{ 
  class ICmd;
  class ICmdFrame;
}

namespace motion::core::cmd
{
  // ---------------------------------------------------------------------------
  // Declaration of data types
  // ---------------------------------------------------------------------------

  /// @brief Enumeration to select a command buffer instance (used for ASUB logic)
  enum class CmdBufferInstance
  {
    STANDARD = 0,            ///< this refers to the standard buffer
    STORAGE,                 ///< this refers to a buffer, that stores commands temporary
    WORK,                    ///< this refers to a buffer, that is used to process the commands in the buffer
  };

  /// @brief Enumeration to select a special mode to add a buffered command to the command buffer
  enum class CmdBufferMode
  {
    STANDARD = 0,            ///< Standard mode without anything special
    ASUB,                    ///< ASUB mode, that adds a special flag to the command ID
  };

  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief This is the dedicated interface for ASUB-specific command buffer operations.
  class IAsubCmdBuffer
  {
    public:
    virtual ~IAsubCmdBuffer() noexcept = default;

    /// @brief Get the oldest command in the given command buffer instance
    /// @param[in] instance        selected instance to get the command frame (with the command) from
    /// @return pointer to the oldest command frame in the specified instance (or nullptr, when the command buffer instance is empty)
    virtual ICmdFrame* getOldestCmd(CmdBufferInstance instance) const = 0;

    /// @brief Get the newest command in the given command buffer instance
    /// @param[in] instance        selected instance to get the command frame (with the command) from
    /// @return pointer to the newest command frame in the specified instance (or nullptr, when the command buffer instance is empty)
    virtual ICmdFrame* getNewestCmd(CmdBufferInstance instance) const = 0;

    /// @brief Move all commands from the standard command buffer to the storage command buffer
    virtual void moveFromStandardToStorage() = 0;

    /// @brief This method adds a command at the end (newest) of the buffer (for the preparation) into the work command buffer.
    /// @param[in]     cmdFrame         the command frame (with already set ID, source, ...) the points to the command
    virtual void addCommandToPreparationInWorkBuffer(ICmdFrame& cmdFrame) = 0;

    /// @brief Push a number of commands from the work command buffer to the garbage list.
    /// @param[in]     firstCmdToBeRemoved          The newest command, that should be removed.
    virtual void pushFromWorkToGarbage(ICmdFrame& firstCmdToBeRemoved) = 0;

    /// @brief Move all commands from the work command buffer to the standard command buffer and add them as newer commands.
    virtual void moveFromWorkToFrontOfStandard() = 0;

    /// @brief Move the contents of the work and storage command buffers to the garbage list and clear the work and storage command buffers.
    virtual void clearWorkAndStorageToGarbage() = 0;

    /// @brief This method adds a command at the end of the buffer (for the preparation) - but can select a special mode.
    /// @param[in]     command         the command, that should be added to the preparation.
    /// @param[in]     mode            special mode
    /// @return                        if the addition of the command was successful.
    virtual CmdResult addCommandToPreparation(ICmd* command, CmdBufferMode mode) = 0;
  };

} // namespace motion::core::cmd
