#pragma once

///
/// @brief Unit tests for the JobObject retrace generated
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "stdafx.h"
#include "xTST_Test.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Test Geometry Mockup
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------

/// @brief Unit test class for the JobObject retrace generated
class TestJobObjectRetraceGenerated : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjectRetraceGenerated() = default;
  /// @brief Destructor
  virtual ~TestJobObjectRetraceGenerated() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.RetraceGenerated");
  TEST_DECLARE_DESCRIPTION("Test of JobObject retrace generated");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_LM);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types


private: // methods

  /// @brief   Tests object basics and common error handling paths.
  /// @return  S_OK, when the test was successful.
  HRESULT testMiscAndErrorHandling();

  /// @brief   Tests setting/reading job data and addJobsToJoblist() behavior.
  /// @return  S_OK, when the test was successful.
  HRESULT testJobDataAndAddJobs();

  /// @brief   Tests registerOutputs() including published data validation.
  /// @return  S_OK, when the test was successful.
  HRESULT testRegisterOutputs();

  /// @brief   Tests registerInputs() with required/optional data and execution path.
  /// @return  S_OK, when the test was successful.
  HRESULT testRegisterInputsAndExecution();

  /// @brief   Tests interpolation check error handling when geometry access fails.
  /// @return  S_OK, when the test was successful.
  HRESULT testCheckInterpolationErrorPath();

  /// @brief   Tests diagnosis generation at retrace end and one-shot behavior.
  /// @return  S_OK, when the test was successful.
  HRESULT testDiagnosisGeneration();


private: // data

};
