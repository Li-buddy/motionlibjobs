#pragma once

///
/// @brief Unit tests for the retrace point manager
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

/// @brief Unit test class for the retrace point manager
class TestRetracePointMgr : public xTST_Test2
{
public:
  /// @brief Constructor
  TestRetracePointMgr() = default;
  /// @brief Destructor
  virtual ~TestRetracePointMgr() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("TestRetracePointMgr");
  TEST_DECLARE_DESCRIPTION("Test of retrace point manager");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_LM);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types


private: // methods

  /// @brief Verifies the default state of a newly created `RetracePointMgr`.
  /// @return `S_OK` when the checks were successful.
  HRESULT testInitialState();

  /// @brief Verifies point insertion, point retrieval and index navigation.
  /// @return `S_OK` when the checks were successful.
  HRESULT testAddReadAndIndices();

  /// @brief Verifies clearing behavior and the resulting empty state.
  /// @return `S_OK` when the checks were successful.
  HRESULT testClear();

  /// @brief Verifies wrap-around behavior and removal of overwritten oldest points.
  /// @return `S_OK` when the checks were successful.
  HRESULT testWrapAroundAndDeleteOldPoints();

  /// @brief Verifies explicit deletion of points at start.
  /// @return `S_OK` when the checks were successful.
  HRESULT testDeletePointsAtStart();

  /// @brief Verifies explicit deletion of points at end.
  /// @return `S_OK` when the checks were successful.
  HRESULT testDeletePointsAtEnd();

  /// @brief Verifies explicit deletion of points at start andend (clearing the list).
/// @return `S_OK` when the checks were successful.
  HRESULT testDeletePointsAtStartAndEnd();


private: // data

};
