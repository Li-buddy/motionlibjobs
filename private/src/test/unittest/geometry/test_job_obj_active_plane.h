#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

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

/// @brief Test class for the job object JobObjActivePlane.
class TestJobObjActivePlane : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjActivePlane() = default;
  /// @brief Destructor
  virtual ~TestJobObjActivePlane() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.ActivePlane");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjActivePlane");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types


private: // methods

  /// @brief Test some failing calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testFails();

  /// @brief Test some misc calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testMisc();

  /// @brief Test some interface calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testInterface();

private: // data

};

