#pragma once

/// @file
///
/// @brief This file is part of the motion library and implements a mockup for the pre-corner interface.
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_pre_corner.h"
#include "motion/jobs/interface/i_kin_cmd.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion { namespace core { namespace cmd { class ICmdFrame; } } }

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace test {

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
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief This class implements a mockup for the pre-corner interface
  class MockPreCorner : public motion::core::cmd::kin::IPreCorner
  {
  public:
    /// @brief Constructor
    /// @param[in]   ownCmd    pointer to the kinematics command this pre-corner interface belongs to
    explicit MockPreCorner(motion::core::cmd::kin::IKinCmd* ownCmd = nullptr) : m_ownCmd(ownCmd) {}

    motion::core::cmd::CmdResult markPreCornerTo(motion::core::cmd::ICmdFrame* finalCmd) override {m_finalCmd = finalCmd; return m_retVal; }
    void setData(const motion::core::cmd::kin::PreCornerData& data) override { m_data = data; }
    const motion::core::cmd::kin::PreCornerData& getData() const override { return m_data; }
    void markAsPossibleRestartCmd(bool isPossible) override { m_isPossibleRestartCmd = isPossible; }
    bool isPossibleRestartCmd() const override { return m_isPossibleRestartCmd; }
    motion::core::cmd::CmdResult updatePreCorner() override { return m_retVal; }

    /// @brief Setter to set the return value for some methods of this mockup
    /// @param retVal   value to set
    void setReturnValue(motion::core::cmd::CmdResult retVal) { m_retVal = retVal;}

    /// @brief Returns the final command that was given to the markPreCornerTo() function during its last call  
    motion::core::cmd::ICmdFrame* getFinalCmd() {return m_finalCmd; }
    
  protected: // data
    motion::core::cmd::kin::IKinCmd* m_ownCmd{nullptr};                           ///< pointer to the own command
    bool m_isPossibleRestartCmd = false;                                          ///< true, if this command is a possible restart command, else false
    motion::core::cmd::kin::PreCornerData m_data {};                              ///< pre-corner data of the command
    motion::core::cmd::CmdResult m_retVal = motion::core::cmd::CmdResult::STS_OK; ///< return value for some methods of this mockup
    motion::core::cmd::ICmdFrame* m_finalCmd {nullptr};
  };
}
