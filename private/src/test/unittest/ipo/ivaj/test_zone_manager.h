#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_zone_manager.h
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
//! the zone manager.
//
// ---------------------------------------------------------------------------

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
//! @class TestZoneManager
//! Test class for the zone manager.
class TestZoneManager : public xTST_Test2
{
public:
  //! Constructor
  TestZoneManager() = default;
  //! Destructor
  virtual ~TestZoneManager() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("IpoIVAJ.ZoneManager");
  TEST_DECLARE_DESCRIPTION("Test of the zone manager");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  //! @brief   main test function for running all tests
  //! @return  S_OK, when tests were successful
  HRESULT doTest( );


private: // types


private: // variables

  const double CMD_TRANSITION_VEL = 47.11;    // some value for command transition velocity limit

private: // methods

  //! @brief   test of the zone manager with typical usage
  //! @return  S_OK, when tests were successful
  HRESULT usageTest();

  //! @brief   test of the look ahead of getNextZone() over the command borders
  //!          (evaluation of the command flags MOVEMENT, SUSPENDED and ZERO_WAY)
  //! @return  S_OK, when tests were successful
  HRESULT lookAheadTest();

  //! @brief   test of the look back of getPrevZone() over the command borders
  //!          (symmetric to getNextZone(): suspended and zero way commands are skipped)
  //! @return  S_OK, when tests were successful
  HRESULT lookBackTest();

  //! @brief   fail function tests
  //! @return  S_OK, when tests were successful
  HRESULT doFailTest();

  //! @brief   split a zone, check results and set some values in the new created zone
  //! @param[in]  zoneMgr         pointer to the zone manager (that is tested here)
  //! @param[in]  way             way at which to split the zone
  //! @param[in]  checkZoneMgr    the split zone is the first one of this zone manager
  //! @param[in]  nextVel         veloctity, that should be set in the second part of the split zone
  //! @return  S_OK, when tests were successful
  HRESULT splitTest(motion::core::ipo::IZoneManager* zoneMgr, double way, motion::core::ipo::IZoneManager* checkZoneMgr, double nextVel);

  //! @brief   iterate through all zones in both directions
  //! @param[in]  zoneMgr         pointer to the zone manager (that is tested here)
  //! @param[in]  zoneFirst       first zone
  //! @param[in]  zoneLast        last zone
  //! @return  S_OK, when tests were successful
  HRESULT iterateZones(motion::core::ipo::IZoneManager* zoneMgr, motion::core::ipo::Zone* zoneFirst, motion::core::ipo::Zone* zoneLast);

};
