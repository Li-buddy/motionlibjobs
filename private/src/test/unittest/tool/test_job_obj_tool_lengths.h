#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "job/job_datahandler.h"
#include "mockup_pool.h"
#include "motion/base/defines/motionsystem_defs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      class JobObjToolLengths;
      class JobDataHandler;
      class JobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! Test class for the job object JobObjToolLengths.
class TestJobObjToolLengths : public xTST_Test2
{
public:
  //! @brief Constructor
  TestJobObjToolLengths() = default;
  //! @brief Destructor
  virtual ~TestJobObjToolLengths() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.Tool.Lengths");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjToolLengths");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JD);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_)

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Test the register calls.
  /// @return     S_OK, when the test was successful.
  HRESULT testRegister( );

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

private: // data

  /// @brief Structure with test data
  struct TestData
  {
    const wchar_t* m_name {};                                                 ///< name of the test case
    motion::core::cmd::OriCap m_rotCap {motion::core::cmd::OriCap::NO_ORI};   ///< provides general information about the the rotation
    Eigen::Quaterniond m_rotation {1, 0, 0, 0};                               ///< rotation representes by quarternion
    Eigen::Vector3d m_offset {0, 0, 0};                                       ///< tool offset between TCP and tool holder
    motion::core::cmd::PosCap m_posCap {motion::core::cmd::PosCap::POS_3D};   ///< position capability
    motion::core::cmd::OriCap m_oriCap {motion::core::cmd::OriCap::ORI_3D};   ///< orientation capability
    motion::core::cmd::KinPose m_inpPose {};                                  ///< input pose
    motion::core::cmd::KinPose m_expOutPose {};                               ///< expected output pose
  };

  static const std::vector<TestData> s_bwdTrafoTestData;  ///< test data for backward transformation
  static const std::vector<TestData> s_fwdTrafoTestData;  ///< test data for forward transformation

private: // methods
  /// @brief do one single test case to check bwdTrafo
  /// param[in]  test  set containing test data
  /// @return  S_OK, when test was successful.
  HRESULT doSingleBwdTrafoTest(const TestData& test);

  /// @brief do some test cases, to check bwdTrafo
  /// @return  S_OK, when test was successful.
  HRESULT doBwdTrafoTests();

  /// @brief do one single test case to check fwdTrafo
  /// param[in] test   set containing test data
  /// @return  S_OK, when test was successful.
  HRESULT doSingleFwdTrafoTest(const TestData &test);

  /// @brief do some test cases, to check fwdTrafo
  /// @return  S_OK, when test was successful.
  HRESULT doFwdTrafoTests();

  /// @brief compares given KinPoses
  /// param[in]  kinPose1  first KinPose
  /// param[in]  kinPose2  second KinPose
  /// param[in]  eps       epsilon for check
  /// @return  S_OK, when test was successfull.
  HRESULT compareKinPoses(const motion::core::cmd::KinPose& pose1, const motion::core::cmd::KinPose& pose2, double eps);
};

