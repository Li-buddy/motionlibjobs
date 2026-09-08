#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_job_obj_kin_axs_dyn_lim.h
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
//! This header file is part of the motion library and defines the tests for 
//! the job object for dynamic reduction of kinematics axes.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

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
//! @class TestJobObjKinAxsDynLim
//! Test class for the job object for dynamic reduction of kinematics axes.
class TestJobObjKinAxsDynLim : public xTST_Test2
{
public:
  //! @brief Constructor
  TestJobObjKinAxsDynLim() = default;
  //! @brief Destructor
  virtual ~TestJobObjKinAxsDynLim() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.KinAxsDynLim");
  TEST_DECLARE_DESCRIPTION("Test of the job object for dynamic reduction of kinematics axes");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);


  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest();


private: // data



private: // methods

  //! @brief do some test cases, that result in errors
  //! @return  S_OK, when the test was successful.
  HRESULT doErrorTests( );

  //! @brief do a test, that result works
  //! @return  S_OK, when the test was successful.
  HRESULT doGoodTest();

  //! @brief do misc tests
  //! @return  S_OK, when the test was successful.
  HRESULT doMiscTests( );

};

