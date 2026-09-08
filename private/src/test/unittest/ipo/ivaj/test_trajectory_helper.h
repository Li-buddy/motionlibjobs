#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_trajectory_helper.h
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
//! This header file is part of the motion library and defines the tests for 
//! the trajectory helper for the ipo IVAJ.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include <vector>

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
//! @class TestTrajectoryHelper
//! Test class for the trajectory helper for the ipo IVAJ.
class TestTrajectoryHelper : public xTST_Test2
{
public:
  //! Constructor
  TestTrajectoryHelper() = default;
  //! Destructor
  virtual ~TestTrajectoryHelper() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("IpoIVAJ.TrajectoryHelper");
  TEST_DECLARE_DESCRIPTION("Test of the trajectory helper for the ipo IVAJ");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  //! @brief   main test function for running all tests
  //! @return  S_OK, when tests were successful
  HRESULT doTest( );


private: // types

  //! @brief test case structure
  struct TestCases
  {
    const wchar_t* m_name {};    //!< Name of the test case
    double m_targDist {};        //!< INPUT:  target distance
    double m_velStart {};        //!< INPUT:  start velocity
    double m_velEnd {};          //!< INPUT:  end velocity
    double m_velMax {};          //!< INPUT:  maximum velocity
    double m_accMax {};          //!< INPUT:  maximum acceleration
    double m_decMax {};          //!< INPUT:  maximum deceleration
    double m_testWay {};         //!< way at which to do the test
    double m_expVel {};          //!< expected velocity at m_testWay
  };


private: // methods

  //! @brief   run a single test case
  //! @param[in]  test   test case data
  //! @return  S_OK, when test was successful
  HRESULT doSingleTest(const TestCases& test);


private: // variables

  static std::vector<TestCases> s_testCases;                //!< definition of all good test cases
};
