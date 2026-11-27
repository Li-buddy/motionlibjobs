#pragma once

///
/// @brief Unit tests for the JobObject retrace 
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

#include "motion/jobs/mockup/mock_geometry_read.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Test Geometry Mockup
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------

/// @brief Unit test class for the JobObject retrace
class TestJobObjectRetrace : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjectRetrace() = default;
  /// @brief Destructor
  virtual ~TestJobObjectRetrace() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.Retrace");
  TEST_DECLARE_DESCRIPTION("Test of JobObject retrace");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_LM);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  /// @brief Mockup class for the geometry interface used in the retrace job object.
  class GeometryMockup : public test::MockGeometryRead
  {
  public:
    virtual ~GeometryMockup() noexcept = default;
    ::motion::core::job::JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& kinPose) const override { kinPose = m_kinPoseStart; return m_jobResultStart; }
    ::motion::core::job::JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& kinPose) const override { kinPose = m_kinPoseEnd; return m_jobResultEnd; }

    ::motion::core::cmd::KinPose m_kinPoseStart {};
    ::motion::core::cmd::KinPose m_kinPoseEnd {};
    ::motion::core::job::JobResult m_jobResultStart {::motion::core::job::JobResult::STS_OK};
    ::motion::core::job::JobResult m_jobResultEnd {::motion::core::job::JobResult::STS_OK};
  };

private: // methods

  /// @brief   Tests createNew(), getID(), getJobString() and basic error handling.
  /// @return  S_OK, when the test was successful.
  HRESULT testMiscAndErrorHandling();

  /// @brief   Tests addJobsToJoblist() behavior for all relevant paths.
  /// @return  S_OK, when the test was successful.
  HRESULT testAddJobsToJoblist();

  /// @brief   Tests registerInputs() with missing and valid input data.
  /// @return  S_OK, when the test was successful.
  HRESULT testRegisterInputs();

  /// @brief   Tests execution of the registered preparation job with and without optional geometry input.
  /// @return  S_OK, when the test was successful.
  HRESULT testExecutionJob();


private: // data

};
