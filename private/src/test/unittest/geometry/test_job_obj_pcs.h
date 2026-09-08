#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "job/job_datahandler.h"
#include "mockup_pool.h"
#include "motion/base/defines/motionsystem_defs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      class JobObjPCS;
      class JobDataHandler;
      class JobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! @class TestJobObjPCS
//! Test class for the job object JobObjPCS.
class TestJobObjPCS : public xTST_Test2
{
public:
  //! @brief Constructor
  TestJobObjPCS() = default;
  //! @brief Destructor
  virtual ~TestJobObjPCS() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.PCS");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjPCS");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JUK);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_TS);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Test some failing register calls.
  /// @param[in]  isToolCorr  false: PCS trafo, true: tool offset 
  /// @return                 S_OK, when the test was successful.
  HRESULT testRegisterFails( bool isToolCorr );

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief do small test to check fwd and bwd trafo
  /// @return  S_OK, when test was successful.
  HRESULT doFwdBwdTrafoTest();
};
