#pragma once

/// @file
///
/// This file is part of the motion library and defines the unit test for KinBlendP2PHelper
///
/// @copyright (C) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "geometry/kin_blend_p2p_helper.h"

#include "mockup_pool.h"
#include "motion/test/result_helper.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------

/// @brief Test class for KinBlendP2PHelper
class TestKinBlendP2PHelper final : public xTST_Test2
{
public:
  /// @brief Default constructor.
  TestKinBlendP2PHelper() = default;

  /// @brief Destructor.
  ~TestKinBlendP2PHelper() noexcept override = default;

  // Interface functions
  TEST_DECLARE_NAME("Job.Object.Blending.P2P_Helper");
  TEST_DECLARE_DESCRIPTION("Test of KinBlendP2PHelper class");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JK);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_KF);

  /// @brief Main test function.
  /// @return S_OK when successful.
  HRESULT doTest() override;

private: // types

  /// @brief Mock geometry class for testing
  class TestMockGeometry : public test::MockGeometryRead
  {
  public:
    /// @brief Default constructor.
    TestMockGeometry() = default;

    /// @brief Destructor.
    ~TestMockGeometry() noexcept override = default;

    motion::core::job::JobResult getGeoIpoLength(double& ipoLength) override
    {
      ipoLength = m_ipoLength;
      return m_result;
    }

    /// @brief Set the interpolation length for testing.
    /// @param[in] length Interpolation length to set.
    void setIpoLength(double length)
    {
      m_ipoLength = length;
    }

    /// @brief Set the result for getGeoIpoLength.
    /// @param[in] result Job result to set.
    void setResult(motion::core::job::JobResult result)
    {
      m_result = result;
    }

  private:
    /// @brief Interpolation length used for testing.
    double m_ipoLength {10.0};
    /// @brief Result value to be returned by getGeoIpoLength.
    motion::core::job::JobResult m_result {motion::core::job::JobResult::STS_OK};
  };

  /// @brief Mock kinematics command for testing
  class TestMockKinCmd : public test::MockCmdKin
  {
  public:
    /// @brief Default constructor.
    TestMockKinCmd() = default;

    /// @brief Destructor.
    ~TestMockKinCmd() noexcept override = default;

    motion::core::job::JobResult runGeometryJobListReentrant(double ipoLength,
                                                             motion::core::cmd::KinPose& outputPos,
                                                             motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override
    {
      // Simulate linear motion for testing: pos = ipoLength * factor
      outputPos.m_pose.m_pos[0] = 1.0 + ipoLength * m_positionFactor;
      outputPos.m_pose.m_pos[1] = ipoLength * m_positionFactor * 2.0;
      outputPos.m_pose.m_pos[2] = ipoLength * m_positionFactor * 3.0;

      if (m_kinCmdFailCnt > 0)
      {
        --m_kinCmdFailCnt;
      }

      return m_kinCmdFailCnt == 0 ? m_result : motion::core::job::JobResult::STS_OK;
    }

    /// @brief Set the result for runGeometryJobListReentrant.
    /// @param[in] result Job result to set.
    void setResult(motion::core::job::JobResult result)
    {
      m_result = result;
    }

    /// @brief Set position factor for simulation.
    /// @param[in] factor Position factor to set.
    void setPositionFactor(double factor)
    {
      m_positionFactor = factor;
    }

    /// @brief Set counter, when the runGeometryJobListReentrant method should fail
    /// @param[in] cnt    new counter
    void setFailCounter(std::size_t cnt)
    {
      m_kinCmdFailCnt = cnt;
    }

  private:
    /// @brief Result value to be returned by runGeometryJobListReentrant.
    motion::core::job::JobResult m_result {motion::core::job::JobResult::STS_OK};
    /// @brief Factor used to scale the simulated position output.
    double m_positionFactor {1.0};
    /// @brief Counter, when the runGeometryJobListReentrant method should fail
    std::size_t m_kinCmdFailCnt {100000};
  };

  /// @brief Test case data structure
  struct TestCase
  {
    const wchar_t* m_name {};                                   ///< name of the test case
    double m_geoIpoLength {10.0};                               ///< geometry interpolation length
    motion::core::job::JobResult m_geoResult {motion::core::job::JobResult::STS_OK}; ///< geometry result
    motion::core::job::JobResult m_kinCmdResult {motion::core::job::JobResult::STS_OK}; ///< kinCmd result
    std::size_t m_kinCmdFailCnt {};                             ///< counter, when the call to the kinCmd geometry JobList should fail, but not at the first call
    double m_targetDistance {5.0};                              ///< target distance for calculation
    bool m_useStartPos {true};                                  ///< use start position flag
    motion::core::job::JobResult m_expectedResult {motion::core::job::JobResult::STS_OK}; ///< expected result
    double m_expectedIpoLength {0.0};                           ///< exact expected interpolation length
    bool m_checkExactValue {true};                              ///< whether to check for exact value or just success
  };

  /// @brief Test environment structure
  struct Testenv
  {
    TestMockGeometry m_geometry;         ///< mock geometry interface
    TestMockKinCmd m_kinCmd;             ///< mock kinematics command

    /// @brief Constructor to initialize test environment.
    /// @param[in] test      Pointer to the test.
    /// @param[in] testCase  The data of the test case.
    explicit Testenv(TestKinBlendP2PHelper* test, const TestCase& testCase);
  };

private: // methods

  /// @brief Test basic functionality.
  /// @return S_OK when successful.
  HRESULT testBasic();

  /// @brief Run a single test case.
  /// @param[in] testCase   Data of the test case.
  /// @return S_OK when successful.
  HRESULT runSingleTestCase(const TestCase& testCase);

private: // data

  /// @brief Test cases for KinBlendP2PHelper
  static const std::vector<TestCase> s_testCases;
};

