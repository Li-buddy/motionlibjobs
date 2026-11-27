#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_zone_cluster.h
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
//! the zone cluster helper for the ipo IVAJ.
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
//! @class TestZoneCluster
//! Test class for the zone cluster helper for the ipo IVAJ.
class TestZoneCluster : public xTST_Test2
{
public:
  //! Constructor
  TestZoneCluster() = default;
  //! Destructor
  virtual ~TestZoneCluster() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("IpoIVAJ.ZoneCluster");
  TEST_DECLARE_DESCRIPTION("Test of the zone cluster helper for the ipo IVAJ");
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
    const wchar_t* m_name {};         //!< Name of the test case
    double m_zoneWay {};               //!< the way of all zones in the single test case
    std::vector<double> m_zoneVel;    //!< INPUT:  zones with defined velocity
    std::vector<double> m_expZoneVel; //!< expected zones with new velocity
  };


private: // methods

  //! @brief   run a single test case
  //! @param[in]  test   test case data
  //! @return  S_OK, when test was successful
  HRESULT doSingleTest(const TestCases& test);


private: // variables

  static std::vector<TestCases> s_testCases;                //!< definition of all good test cases
  const double ZONES_WAY = 3.5;                             //!< the way of all zones in the single test cases
};
