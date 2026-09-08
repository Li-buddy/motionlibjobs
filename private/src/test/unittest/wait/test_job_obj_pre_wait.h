#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_job_obj_pre_wait.h
//!
//! @author     DC-AE/ENG6
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines test for the pre-wait
//! object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "wait/job_obj_pre_wait.h"

#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "job/job_datahandler.h"
#include "mockup_pool.h"

#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------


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
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of classes and structures
// ---------------------------------------------------------------------------

//! @class TestJobObjPreWait
//! This is the job object class for the Wait.
class TestJobObjPreWait : public xTST_Test2
{
public: // methods

  //! @brief Constructor.
  explicit TestJobObjPreWait() = default;
  //! @brief Destructor.
  virtual ~TestJobObjPreWait() noexcept = default;

  TEST_DECLARE_NAME("Job.Object.PreWait");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjPreWait");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_LPF);

  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest();


private: // data


private: // methods

  //! @brief Test some failing register calls.
  //! @return                 S_OK, when the test was successful.
  HRESULT testRegisterFails();

  //! @brief Test for simple things.
  //! @return  S_OK, when the test was successful
  HRESULT simpleTest();

  //! @brief Test for method clearAndCheckWaitActive
  //! @return  S_OK, when the test was successful
  HRESULT checkWaitActiveTest();

  /// @brief Test trigger preparation function increments m_prepTriggerCnt
  void testPrepTriggerFunc();

private: //data
  std::uint32_t m_prepTriggerCnt {};    ///< counter to count how often the prepTriggerFunc is called.

};
