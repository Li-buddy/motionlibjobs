#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include <memory>
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_job_feedgroup.h"
#include "mockup_pool.h"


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
      class JobDataHandler;
      class JobList;
      class JobObjFeedGroup;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object feedGroup
class TestJobObjFeedGroup : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjFeedGroup() = default;
  /// @brief Destructor
  virtual ~TestJobObjFeedGroup() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.FeedGroup");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjFeedGroup");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JK);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JK);

  /// @brief Init necessary motion system objects on test call.
  /// @return S_OK, when initialization successful. 
  HRESULT doInit();

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Free memory of allocated objects in doInit() test function.
  /// @return S_OK, when deletion successful.
  HRESULT doEnd();

  /// @brief Test error handling from job object
  /// @return S_OK, when the test was successful.
  HRESULT testErrorHandling();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for stripKinPose() method
  /// @return  S_OK, when the test was successful
  HRESULT stripKinPoseTest();

  /// @brief Test for overwrite of feedgroup
  /// @return  S_OK, when the test was successful
  HRESULT feedGroupOverwriteTest();

  /// @brief Test for add of feedgroup
  /// @return  S_OK, when the test was successful
  HRESULT feedGroupAddTest();

  /// @brief set the parameter kinPose to default test values 
  /// @param [out] kinPose   pose with default test values 
  void setKinPoseWithDefaultValues(motion::core::cmd::KinPose& kinPose);

  /// @brief run a valid test case for stripKinPose() method and checks the results 
  /// @param [in] kinPose      kinPose for the test
  /// @param [in] expKinPose   reference kinPose with the expected values.  
  void TestAndCheckStripKinPose(const motion::core::cmd::KinPose& kinPose, const motion::core::cmd::KinPose& expKinPose);

  /// @brief Test for checkPartOfFeedGroup() method
  /// @return  S_OK, when the test was successful
  HRESULT checkPartOfFeedGroupTest();

  /// @brief run a valid test case for checkPartOfFeedGroup() method and checks the results 
  /// @param [in] subset    KinPoseSubset for the specific test case
  /// @param [in] expIsPart expected value for the parameter isPart
  void TestAndCheckCheckPartOfFeedGroup(motion::core::job::KinPoseSubset subset, bool expIsPart);

  /// @brief Test for mergeFeedGroupToKinPoseInfo() method
  /// @return  S_OK, when the test was successful
  HRESULT mergeFeedGroupToKinPoseInfoTest();

  /// @brief run a valid test case for mergeFeedGroupToKinPoseInfo method and checks the results 
  /// @param [in] kinPoseInfo      kinPoseInfo for the test
  /// @param [in] expKinPoseInfo   reference kinPosInfo with the expected values.  
  void TestAndCheckMergeFeedGroupToKinPoseInfo(const motion::core::cmd::KinPoseInfo& kinPoseInfo, const motion::core::cmd::KinPoseInfo& expKinPoseInfo);

  /// @brief Test for setter and getter of flag and factor at extend FeedGroup case
  /// @return S_OK, when the test was successful
  HRESULT extendFeedGroupTest();

private: // data

  std::unique_ptr<motion::core::job::JobObjFeedGroup> m_jobFeedGroup {};  ///< JobObject to be tested
  std::unique_ptr<motion::core::job::JobDataHandler> m_handler {};        ///< data handler
  std::unique_ptr<motion::core::job::JobList> m_listPrepare {};           ///< job list prepare

  motion::core::IObjPtr m_iObjPtr;                  ///< OUTPUT: motion object
  
};

