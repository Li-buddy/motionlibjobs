#pragma once

/// @file
///
/// @brief This header file is part of the motion library and defines the interface
///        to access and manage pre-corner of a kinematics command.
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <limits>
#include "motion/jobs/defines/cmd_statusdefs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion { namespace core { namespace cmd { class ICmdFrame; } } }

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace cmd
    {
      namespace kin
      {
        // ---------------------------------------------------------------------------
        // Declaration of symbolic constants
        // ---------------------------------------------------------------------------


        // ---------------------------------------------------------------------------
        // Declaration of macros
        // ---------------------------------------------------------------------------

        // ---------------------------------------------------------------------------
        // Declaration of classes and structures
        // ---------------------------------------------------------------------------

        /// @brief Structure holding the pre-corner data of a command
        struct PreCornerData
        {
          ICmdFrame* m_preCornerCmdFrame {nullptr};   ///< command frame the pre-corner belongs to
          std::uint32_t m_preCornerPrio {std::numeric_limits<std::uint32_t>::max()}; ///< priority of the pre-corner. A lower value means higher priority
        };

        /// @class IPreCorner
        /// This is the interface to access and manage pre-corner of a kinematics command.
        class IPreCorner
        {
        public: // methods
          virtual ~IPreCorner() noexcept = default;

          /// @brief Set the pre-corner data to all newer commands up to the given command (including)
          ///        Note: The frame pointers are compared to find the last command, not the CmdIDs.  
          /// @param[in]  finalCmd      command frame up to which the data should be set
          /// @return success or error status code
          virtual CmdResult markPreCornerTo(ICmdFrame* finalCmd) = 0;

          /// @brief Set the pre-corner data
          /// @param[in]  data    the pre-corner data to set
          virtual void setData(const PreCornerData& data) = 0;

          /// @brief Get the pre-corner data
          /// @return the pre-corner data
          virtual const PreCornerData& getData() const = 0;

          /// @brief Mark, if this command is a possible restart command
          /// @param[in]  isPossible    true, this command is a possible restart command, else false
          virtual void markAsPossibleRestartCmd(bool isPossible) = 0;

          /// @brief Check, if this command is a possible restart command
          /// @return true, this command is a possible restart command, else false
          virtual bool isPossibleRestartCmd() const = 0;

          /// @brief Copies the pre-corner data from the following (newer) command into the pre-corner data of the own command.
          /// @return success or error status code
          virtual CmdResult updatePreCorner() = 0;
        };
      }
    }
  }
}
