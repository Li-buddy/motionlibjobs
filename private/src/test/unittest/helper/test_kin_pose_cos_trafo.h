#pragma once


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include <vector>

#include "motion/jobs/interface/i_kin_pose_cos_trafo.h"
#include "motion/jobs/mockup/mock_cmd_kin.h"


/// @brief Test class for the KinPoseCosTrafo helper class.
class TestKinPoseCosTrafo : public xTST_Test2
{
public: // methods

  /// C'tor.
  TestKinPoseCosTrafo() = default;

  /// D'tor.
  virtual ~TestKinPoseCosTrafo() noexcept = default;

  /// Name of test.
  TEST_DECLARE_NAME("Cmd.KinPoseCosTrafo");

  /// Description of test.
  TEST_DECLARE_DESCRIPTION("Test of KinPoseCosTrafo.");

  /// Timeout of test.
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  /// Responsible developer.
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);

  /// Entry method for test.
  ///
  /// @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();

private: // types

  /// @brief initialization variant used by a test case
  enum class InitMode
  {
    FROM_TRAFO,         ///< initialization by a directly given frame of COS A in COS B
    FROM_CMDS,          ///< initialization by two commands
    FROM_BASE_AND_CMD,  ///< initialization by a frame in a constant base COS and one command
  };

  /// @brief Structure of a single initialization test case
  struct TestCaseInit
  {
    const wchar_t* m_name {};                                     ///< name of the test case
    InitMode m_initMode {};                                       ///< initialization variant to use
    ::motion::core::cmd::KinPose m_aInB {};                       ///< frame of COS A in COS B (only used for InitMode::FROM_TRAFO)
    ::motion::core::cmd::KinPose m_frameAInMcs {};                ///< frame of the PCS of command A expressed in the MCS
    ::motion::core::cmd::KinPose m_frameBInMcs {};                ///< frame of the PCS of command B expressed in the MCS (also used as frame in the base COS)
    bool m_cmdAAvailable {true};                                  ///< is command A available?
    bool m_cmdBAvailable {true};                                  ///< is command B available?
    ::motion::core::job::JobResult m_bwdResultA {};               ///< result of the backward transformation of command A
    ::motion::core::job::JobResult m_fwdResultA {};               ///< result of the forward transformation of command A
    ::motion::core::job::JobResult m_fwdResultB {};               ///< result of the forward transformation of command B
    ::motion::core::job::JobResult m_expectedResult {};           ///< expected result of the initialization
    bool m_expectedValid {};                                      ///< expected state of the transformation after the initialization
    ::motion::core::cmd::KinPose m_expectedAInB {};               ///< expected frame of COS A in COS B (only checked if m_expectedValid is true)
    ::motion::core::cmd::KinPose m_expectedBInA {};               ///< expected frame of COS B in COS A (only checked if m_expectedValid is true)
  };

  /// @brief Structure of a single transformation test case
  ///
  /// All transformation test cases are executed with a transformation initialized by the frame of COS A in COS B.
  struct TestCaseTransform
  {
    const wchar_t* m_name {};                                     ///< name of the test case
    ::motion::core::cmd::KinPose m_kinPoseInA {};                 ///< kinPose expressed in COS A
    ::motion::core::cmd::KinPose m_kinPoseInB {};                 ///< the same kinPose expressed in COS B
    ::motion::core::cmd::KinPose m_kinPoseDerivInA {};            ///< kinPose derivative expressed in COS A
    ::motion::core::cmd::KinPose m_kinPoseDerivInB {};            ///< the same kinPose derivative expressed in COS B
  };

  /// @brief Mockup of a kinematic command with a configurable frame of its PCS expressed in the MCS.
  ///
  /// The backward transformation (PCS -> MCS) applies the frame, the forward transformation (MCS -> PCS) applies its inverse.
  class MockTrafoCmd : public test::MockCmdKin
  {
  public:

    motion::core::job::JobResult runBwdTrafoJobList(const motion::core::cmd::KinPose& inputPos,
                                                    motion::core::cmd::KinPose& outputPos,
                                                    motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS,
                                                    motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override
    {
      if (motion::core::job::jobStatusFailed(m_bwdResult))
      {
        return m_bwdResult;
      }
      outputPos.m_pose.m_pos = m_frameInMcs.m_pose.m_ori * inputPos.m_pose.m_pos + m_frameInMcs.m_pose.m_pos;
      outputPos.m_pose.m_ori = m_frameInMcs.m_pose.m_ori * inputPos.m_pose.m_ori;
      for (std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; ++i)
      {
        outputPos.m_axes[i] = inputPos.m_axes[i] + m_frameInMcs.m_axes[i];
      }
      return motion::core::job::JobResult::STS_OK;
    }

    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos,
                                                    motion::core::cmd::KinPose& outputPos,
                                                    motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS,
                                                    motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override
    {
      if (motion::core::job::jobStatusFailed(m_fwdResult))
      {
        return m_fwdResult;
      }
      const Eigen::Quaterniond oriInv = m_frameInMcs.m_pose.m_ori.conjugate();
      outputPos.m_pose.m_pos = oriInv * (inputPos.m_pose.m_pos - m_frameInMcs.m_pose.m_pos);
      outputPos.m_pose.m_ori = oriInv * inputPos.m_pose.m_ori;
      for (std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; ++i)
      {
        outputPos.m_axes[i] = inputPos.m_axes[i] - m_frameInMcs.m_axes[i];
      }
      return motion::core::job::JobResult::STS_OK;
    }

    motion::core::cmd::KinPose m_frameInMcs {};                                        ///< frame of the PCS of this command expressed in the MCS
    motion::core::job::JobResult m_bwdResult {motion::core::job::JobResult::STS_OK};   ///< result of the backward transformation
    motion::core::job::JobResult m_fwdResult {motion::core::job::JobResult::STS_OK};   ///< result of the forward transformation
  };

private: // methods

  /// @brief Run a single initialization test case
  /// @param[in] trafo      interface of the class under test
  /// @param[in] testCase   data of the test case
  /// @return success or error
  HRESULT runTestCaseInit(motion::core::job::IKinPoseCosTrafo& trafo, const TestCaseInit& testCase);

  /// @brief Run a single transformation test case
  /// @param[in] trafo             interface of the class under test
  /// @param[in] testCase          data of the test case
  /// @param[in] expectIdentity    is the transformation expected to return its input unchanged (uninitialized class)?
  /// @return success or error
  HRESULT runTestCaseTransform(motion::core::job::IKinPoseCosTrafo& trafo, const TestCaseTransform& testCase, bool expectIdentity);

  /// @brief Run the test for the IAmCreatable part of the interface
  /// @param[in] trafo   interface of the class under test
  /// @return success or error
  HRESULT runTestCreatable(motion::core::job::IKinPoseCosTrafo& trafo);

private: // members

  static const std::vector<TestCaseInit> s_testCasesInit;            ///< test cases for the initialization
  static const std::vector<TestCaseTransform> s_testCasesTransform;  ///< test cases for the transformations
};
