#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_cmd_axs.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements a mockup for a command.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_axs_cmd.h"
#include "mock_cmd.h"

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

  //! @brief This class implements a mockup for a motion axis command.
  class MockCmdAxs : public motion::core::cmd::axs::IAxsCmd, public MockCmd
  {
  public:
    //! @brief constructor
    //! @param[in] type      Type of axis command.
    //! @param[in] buffered  Whether or not this command is buffered.
    explicit MockCmdAxs(motion::core::cmd::axs::AxsCmdType type, bool buffered = false ) : m_cmdType(type) {m_isBuffered = buffered; };
    //! @brief destructor
    virtual ~MockCmdAxs() noexcept = default;

    motion::core::cmd::CmdResult resetCmdState() override { m_state = motion::core::cmd::CmdState::CMD_STATE_CREATED; m_preExecutionDone = false; return motion::core::cmd::CmdResult::STS_OK; };
    motion::core::cmd::axs::AxsCmdType getCmdType() const override { return m_cmdType; }
    bool deviceHasToFollow() const override { return true; };

    // Following functions are overridden from ICmd interface
    motion::core::cmd::CmdResult registerObjInterfaces() final { return motion::core::cmd::CmdResult::STS_OK; }
    bool isResetCmd( ) const override { return ::motion::core::cmd::axs::AxsCmdType::AXS_CMD_RESET == m_cmdType; }
    motion::core::cmd::ICmd *toICmd() override { return static_cast<MockCmd*>(this); }
    const motion::core::cmd::ICmd *toICmd() const override { return static_cast<const MockCmd*>(this); }
    motion::core::cmd::axs::IAxsCmd *toIAxsCmd() override { return static_cast<MockCmdAxs*>(this); }
    const motion::core::cmd::axs::IAxsCmd *toIAxsCmd() const override { return static_cast<const MockCmdAxs*>(this); }
    const char *getCmdName() const override { return axsCmdTypeTostring(m_cmdType); }


    // ----------------------------- Test methods ---------------------------------

  protected: // data

    motion::core::cmd::axs::AxsCmdType m_cmdType = motion::core::cmd::axs::AxsCmdType::AXS_CMD_UNDEF; //!< command type
    bool m_preExecutionDone = false;                                                                  //!< true, if pre-execution is done
  };
}
