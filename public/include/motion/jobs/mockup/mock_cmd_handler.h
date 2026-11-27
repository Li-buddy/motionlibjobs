#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_cmd_handler.h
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
//! This file is part of the motion library and implements a mockup for the command handler.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_cmd_opt_handler.h"
#include "motion/jobs/defines/cmd_defs.h"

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

  //! @class MockCmdHandler
  //! @brief This class implements a mockup for the motion command handler.
  class MockCmdHandler : public motion::core::cmd::ICmdOptHandler
  {
  public:
    //! @brief Constructor
    MockCmdHandler( ) = default;
    //! @brief Destructor
    virtual ~MockCmdHandler() noexcept = default;

    motion::core::cmd::CmdResult insertOption(const std::string& /*optName*/, std::unique_ptr<motion::core::cmd::ICmdOption>& cmdOption) override
    {
      // if insertOption succeeds, cmdOption must be reset
      if (motion::core::cmd::cmdStatusSucceeded(m_returnValue))
      {
        cmdOption.reset();
      }
      return m_returnValue;
    }
    motion::core::cmd::CmdResult removeOption(const std::string& /*optName*/) override { return m_returnValue; }
    motion::core::cmd::CmdResult addToCommand( motion::core::cmd::ICmd* /*cmd*/) override { return m_returnValue; }
    motion::core::cmd::CmdResult resetAllCmdOptions() override { return m_returnValue; }
    motion::core::cmd::CmdResult getDataOfOption([[maybe_unused]] const std::string& optName,
                                                 [[maybe_unused]] const motion::core::IContainer*& optData) const override
    {
      return m_getDataReturnValue;
    }
    motion::core::cmd::CmdResult getDataOfOption([[maybe_unused]] const std::string& optName,
                                                 [[maybe_unused]] const motion::core::IContainer*& optData,
                                                 [[maybe_unused]] motion::core::cmd::CmdOptPermType permType) const override
    {
      return getDataOfOption(optName, optData);
    }
    const std::string& getCmdOptString() const override { return m_cmdOptString; }
    void increaseCOSVersion(const motion::core::cmd::GeoVersionScope& /*cos*/) override {}
    motion::core::cmd::CmdResult init(motion::core::cmd::IGenericCmdOptionFactory* /*cmdOptFactory*/, motion::core::IObj* /*objAddedTo*/) override {return m_returnValue;};
    motion::core::cmd::CmdResult gcTrigger() override { return m_returnValue; }
    motion::core::cmd::CmdResult prepareAllEternalCmdOptBeforeRunning() override { return m_returnValue; }
    motion::core::cmd::CmdResult removeOptionWithoutExit(const std::string& /*optName*/) override{ return m_returnValue; }
    [[nodiscard]] ActiveCmdOptStateHandle exportActiveCmdOptState() const override { return nullptr; }
    motion::core::cmd::CmdResult restoreActiveCmdOptState(ActiveCmdOptStateHandle /*state*/) override { return m_returnValue; }

    // ----------------------------- Test methods ---------------------------------

    //! @brief This method can be used by tests to change the behavior of the member functions
    //!        by changing the returned value.
    //!
    //! @param[in]    result   New return code
    void setReturnValue(motion::core::cmd::CmdResult result) { m_returnValue = result; }

    //! @brief This method can be used by tests to change the behavior of the member function getDataOfOption()
    //!        by changing the returned value.
    //!
    //! @param[in]    result   New return code
    void setGetDataReturnValue(motion::core::cmd::CmdResult result) { m_getDataReturnValue = result; }

  protected: // data

    motion::core::cmd::CmdResult m_returnValue = motion::core::cmd::CmdResult::STS_OK;  //!< Result of member functions
    motion::core::cmd::CmdResult m_getDataReturnValue = motion::core::cmd::CmdResult::ERR_OPTION_NOT_ACTIVE;  //!< Result of member function getDataOfOption()
    std::string m_cmdOptString {"not implemented!"};                                    //!< command option string
  };
}
