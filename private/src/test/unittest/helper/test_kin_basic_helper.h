#pragma once

#include "xTST_Test.h"

#include <vector>
#include "motion/jobs/mockup/mock_cmd_kin.h"


/// @brief Test class for the KinBasicHelper.
class TestKinBasicHelper : public xTST_Test2
{
public: // methods

  /// C'tor.
  TestKinBasicHelper() = default;

  /// D'tor.
  virtual ~TestKinBasicHelper() noexcept = default;

  /// Name of test.
  TEST_DECLARE_NAME("Cmd.KinBasicHelper");

  /// Description of test.
  TEST_DECLARE_DESCRIPTION("Test of KinBasicHelper.");

  /// Timeout of test.
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  /// Responsible developer.
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);

  /// Substitute developer.
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JF);


  /// Entry method for test.
  ///
  /// @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();


private: // types

  /// @brief Structure of a single pose test case
  struct TestCasePose
  {
    const wchar_t* m_name {};                     ///< name of the test case
    ::motion::core::cmd::KinPose m_kinPose {};    ///< kinPose for test case
    bool m_isACS {};                              ///< isACS parameter for test case
    ::motion::core::cmd::PosCap m_posCap {};      ///< Pos capability parameter for test case
    ::motion::core::cmd::OriCap m_oriCap {};      ///< Ori capability parameter for test case
    ::motion::core::orientation::EulerConvention m_eulerConv {};  ///< Euler convention parameter for test case
    std::vector<double> expected;                 ///< expected result
  };

  /// @brief Structure of a single COS test case
  struct TestCaseCOS
  {
    const wchar_t* m_name {};                         ///< name of the test case
    motion::core::cmd::kin::CmdTargetCOS m_extCOS {}; ///< external coordinate system (= targetCOS)
    motion::core::cmd::CoordSys m_intCOS {};          ///< internal coordinate system
  };

  // Create a mock kinematics command
  class MockKinCmd : public test::MockCmdKin
  {
  public:
    // Implement only the methods we need for the test
    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& input,
                                                    motion::core::cmd::KinPose& output,
                                                    motion::core::cmd::CoordSys inputCoordSys = motion::core::cmd::CoordSys::UNDEF,
                                                    motion::core::cmd::CoordSys outputCoordSys = motion::core::cmd::CoordSys::UNDEF) override
    {
      // Mock implementation for forward transformation ACS -> PCS
      // Simple transformation that creates curvature (non-linear transformation)
      if (inputCoordSys == motion::core::cmd::CoordSys::ACS &&
          outputCoordSys == motion::core::cmd::CoordSys::PCS)
      {
        --m_trafoFailCnt;
        if (m_trafoFailCnt == 0)
        {
          // Simulate a failure in the transformation
          return motion::core::job::JobResult::ERR_TRAFO_UNREACHABLE;
        }

        if (m_straigthLineWithEdge)
        {
          // Straight line with edge: just copy the position
          output.m_pose.m_pos.x() = input.m_axes[0];
          output.m_pose.m_pos.y() = input.m_axes[1] < 5.0 ? input.m_axes[1] : 10.0 - input.m_axes[1];
          output.m_pose.m_pos.z() = input.m_axes[2];
        }
        else
        {
          // Transform position with non-linear mapping to create curvature
          output.m_pose.m_pos.x() = input.m_axes[0];
          double normalizedX = input.m_axes[0] / 10.0;  // Normalize for curve effect
          output.m_pose.m_pos.y() = m_straigthLine ? input.m_axes[1] : input.m_axes[1] + 2.0 * normalizedX * normalizedX;
          output.m_pose.m_pos.z() = input.m_axes[2];
        }

        return motion::core::job::JobResult::STS_OK;
      }

      // For backward transformation PCS -> ACS (or other transformations) just copy
      output = input;
      return motion::core::job::JobResult::STS_OK;
    }

    bool m_straigthLine {true}; ///< flag to indicate if the line is straight (for testing purposes)
    bool m_straigthLineWithEdge {true}; ///< flag to indicate if the line is straight with edge (for testing purposes)
    int m_trafoFailCnt {-1};    ///< counter, when the transformation should fail (negative means never fail)
  };


private: // methods

  /// @brief Run a single test case for pose conversion
  /// @param[in] testCase      data of the test case
  /// @return success or error
  HRESULT runTestCasePose(const TestCasePose& testCasePose);

  /// @brief Run a single test case for external to internal COS conversion
  /// @param[in] testCase      data of the test case
  /// @return success or error
  HRESULT runTestCaseExtToIntCOS(const TestCaseCOS& testCaseCOS);

  /// @brief Run a single test case for internal to external COS conversion
  /// @param[in] testCase      data of the test case
  /// @return success or error
  HRESULT runTestCaseIntToExtCOS(const TestCaseCOS& testCaseCOS);

  /// @brief Run the test for safe zone lines for ACS motion
  /// @return success or error
  HRESULT runTestForSafeZoneLinesForACSMotion();

  /// @brief Run the test for position and orientation strings
  /// @return success or error
  HRESULT runTestPosAndOriStrings();

private: // members

  static const std::vector<TestCasePose> s_testCasesPose; ///< test cases for pose conversion
  static const std::vector<TestCaseCOS> s_testCasesCOS;   ///< test cases for COS conversion

};
