#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for a command frame.
/// 
/// SPDX-FileCopyrightText: Copyright  (c) 2019-2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <bitset>
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/common/defines/dia_defs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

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

  /// @brief This class implements a mockup for a command frame.
  class MockCmdFrame : public motion::core::cmd::ICmdFrame
  {
  public: // methods
    /// @brief constructor
    /// @param[in]  cmd    pointer to the command of this frame
    /// @param[in]  newer  pointer to next newer frame
    /// @param[in]  older  pointer to next older frame
    explicit MockCmdFrame( motion::core::cmd::ICmd *cmd = nullptr, motion::core::cmd::ICmdFrame *older = nullptr, motion::core::cmd::ICmdFrame *newer = nullptr)
      : m_cmd( cmd ), m_older(older), m_newer(newer)
    {
      if (cmd)
      {
        cmd->setFrame(this);
      }
    }
    /// @brief destructor
    virtual ~MockCmdFrame() noexcept = default;

    motion::core::cmd::ICmd* getCommand() const final { return m_cmd; }
    virtual std::uint64_t getId() const override { return m_myId; }
    motion::core::cmd::ICmdFrame *getOlder() const final { return m_older; }
    motion::core::cmd::ICmdFrame *getNewer() const final { return m_newer; }
    void setSourceInfo(motion::core::dia::CmdSourceType /*sourceCmd*/, const char* /*sourceName*/ = nullptr, std::uint32_t /*sourceLine*/ = 0) final {}
    const motion::core::dia::CmdSourceInfoInternal &getSourceInfo( ) const final { return m_sourceInfo; }
    motion::core::cmd::CmdState getCmdState() const override { return m_state; }
    void setCmdState(motion::core::cmd::CmdState newState) override { m_state = newState; }
    bool getCmdFrameFlag(motion::core::cmd::CmdFrameFlags selector) const override
    {
      const auto idx = static_cast<std::size_t>(selector);
      if (idx < m_flags.size()) { return m_flags.test(idx); }
      return false;
    }
    void setCmdFrameFlag(motion::core::cmd::CmdFrameFlags selector, bool newValue) override
    {
      const auto idx = static_cast<std::size_t>(selector);
      if (idx < m_flags.size()) { m_flags.set(idx, newValue); }
    };
    std::uint64_t getSubId() const override { return m_subId; }
    void setSubId(std::uint64_t subId) override { m_subId = subId; }

    std::uint64_t getOtherParentCmdId() const override { return m_otherCmdId; }
    void setOtherParentCmdId(std::uint64_t otherCmdId) override { m_otherCmdId = otherCmdId; }

    /// @brief set the command (and the command to this frame)
    /// @param[in]  cmd  pointer to the command
    void setCmd(motion::core::cmd::ICmd *cmd) { m_cmd = cmd; if (cmd) { cmd->setFrame(this); } }

    /// @brief set the next older frame pointer (that is returned with getOlder())
    /// @param[in]  older  next older frame pointer
    void setOlder(motion::core::cmd::ICmdFrame *older) { m_older = older; }

    /// @brief set the next newer frame pointer (that is returned with getNewer())
    /// @param[in]  newer  next newer frame pointer
    void setNewer(motion::core::cmd::ICmdFrame* newer) { m_newer = newer; }

    /// @brief connect two command frames
    /// @param[in]  newerCmdFrame      frame pointer of the newer command
    /// @param[in]  olderCmdFrame      frame pointer of the older command
    static void connect(MockCmdFrame* newerCmdFrame, MockCmdFrame* olderCmdFrame) {
      //  --------------------             --------------------
      // |    olderCmdFrame   |           |    newerCmdFrame   |
      // | olderPtr  newerPtr |  <----->  | olderPtr  newerPtr |
      //  --------------------             --------------------
      olderCmdFrame->m_newer = newerCmdFrame;
      newerCmdFrame->m_older = olderCmdFrame;
    }

    /// @brief set the command ID
    /// @param[in]  cmdID  command ID to be set
    void setCmdID(std::uint64_t cmdID) { m_myId = cmdID; }

  protected:
    motion::core::cmd::ICmd *m_cmd;                                     ///< command in this frame
    motion::core::cmd::ICmdFrame *m_older;                              ///< older frame
    motion::core::cmd::ICmdFrame *m_newer;                              ///< newer frame
    motion::core::dia::CmdSourceInfoInternal m_sourceInfo;              ///< command source
    motion::core::cmd::CmdState m_state{motion::core::cmd::CmdState::CMD_STATE_CREATED};            ///< command state
    std::bitset<static_cast<std::size_t>(motion::core::cmd::CmdFrameFlags::COUNT)> m_flags {}; ///< all CmdFrameFlags stored as a bitset
    std::uint64_t                    m_myId {0};                             ///< ID of command
    std::uint64_t                    m_subId {};                             ///< subID of command
    std::uint64_t                    m_otherCmdId {};                        ///< command ID of the other parent command

  private: // methods


  };
}
