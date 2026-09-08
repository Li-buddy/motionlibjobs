#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include <set>

#include "ipo/cont_motion/job_obj_cont_motion.h"
#include "mockup_pool.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! @class TestJobObjContMotion
//! Test class for the job object JobObjContMotion.
class TestJobObjContMotion : public xTST_Test2
{
public:
  //! @brief Constructor
  TestJobObjContMotion() = default;
  //! @brief Destructor
  virtual ~TestJobObjContMotion() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.ContinuousMotion.Base");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjContMotion.Base");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);


  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types


private: // methods

  //! @brief Test some failing calls.
  //! @return S_OK, when the test was successful.
  HRESULT testFails();

  //! @brief Test misc functions.
  //! @return S_OK, when the test was successful.
  HRESULT testMisc();


private: // data

};

