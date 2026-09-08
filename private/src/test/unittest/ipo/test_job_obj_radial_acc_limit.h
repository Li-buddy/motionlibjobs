#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the unit test for a job object for
/// the radial acceleration limit for kinematics paths
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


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

/// @brief Test for JobObject for the radial acceleration limit for kinematics paths.
class TestJobObjRadialAccLimit : public xTST_Test2
{
public:
  /// Destructor
  virtual ~TestJobObjRadialAccLimit() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.RadialAccLimit");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjRadialAccLimit");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JD);

  /// @brief   main test function
  /// @return  S_OK, when the test was successful
  HRESULT doTest();


private: // methods

  /// @brief   simple test cases for the radial acceleration limit job object
  /// @return  S_OK, when the test was successful
  HRESULT testMisc();

  /// @brief   test JobObject parameter handling
  /// @return  S_OK, when the test was successful
  HRESULT testJobParameters();

  /// @brief   test cases of registerOutputs method
  /// @return  S_OK, when the test was successful
  HRESULT testRegisterOutputs();


};

