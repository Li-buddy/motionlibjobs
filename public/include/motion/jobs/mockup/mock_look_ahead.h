#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_look_ahead.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines the mockup for look ahead functions.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_look_ahead.h"
#include "mock_job_datahandler.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace test
{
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
  //! @class MockLookAhead
  //! This is the mockup for look ahead functions (that are implemented in Obj).
  class MockLookAhead : public ::motion::core::job::ILookAhead
  {
  public: // methods

    virtual ~MockLookAhead() noexcept = default;

    void init(::motion::core::cmd::ICmd* /*myCmd*/) override {}
    ::motion::core::job::JobResult requireCmds(std::size_t /*cnt = 1*/, ::motion::core::cmd::ICmd* /*startCmd = nullptr*/) override { return m_returnResult; }
    ::motion::core::job::JobResult getNextData(::motion::core::job::IJobDataHandler*& jdh, ::motion::core::cmd::ICmd* /*startCmd = nullptr*/) override { jdh = m_jdh; return m_returnResult; }
    ::motion::core::job::JobResult getData(std::vector<::motion::core::job::IJobDataHandler*>& jdh, std::size_t /*cnt*/, ::motion::core::cmd::ICmd* /*startCmd = nullptr*/) override { jdh = {m_jdh}; return m_returnResult; }
    ::motion::core::job::JobResult requireAndGetNextData(::motion::core::job::IJobDataHandler*& jdh, ::motion::core::cmd::ICmd* /*startCmd = nullptr*/) override { jdh = m_jdh; return m_returnResult; }
    ::motion::core::job::JobResult requireAndGetData(std::vector<::motion::core::job::IJobDataHandler*>& jdh, std::size_t /*cnt*/, ::motion::core::cmd::ICmd* /*startCmd = nullptr*/) override { jdh = {m_jdh}; return m_returnResult; }

    std::size_t getPrepCnt() const override { return 1; }
    ::motion::core::cmd::ICmd* getNewestCmd() const override { return nullptr; }

    void setStreaming(const bool* /*streaming*/) override {}

    //! @brief set a return value for the functions
    //! @param[in]  returnValue  the new return value
    virtual void setReturnValue(motion::core::job::JobResult returnValue)
    {
      m_returnResult = returnValue;
    }

    //! @brief set a JobDataHandler to return for the getData() and requireAndGetData() function
    //! @param[in]  jdh  the JobDataHandler to be returned
    virtual void setJDH(motion::core::job::IJobDataHandler* jdh)
    {
      m_jdh = jdh;
    }

  private: // data
    motion::core::job::JobResult m_returnResult {motion::core::job::JobResult::STS_OK};   //!< Return value for all methods
    MockJobDataHandler m_jobDataHandler;                                                  //!< a mockup for the JobDataHandler (as default)
    motion::core::job::IJobDataHandler* m_jdh {&m_jobDataHandler};                        //!< pointer to the mockup for the JobDataHandler (can be overwritten with setJDH())
  };
}
