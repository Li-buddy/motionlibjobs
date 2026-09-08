#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "stdafx.h"
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/base/interface/i_obj_factory.h"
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
      class JobObjGeoCyclicSetPointPCS;
      class IJobDataHandler;
      class IJobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjGeoCyclicSetPointPCS.
class TestJobObjGeoCyclicSetPointPCS : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeoCyclicSetPointPCS() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeoCyclicSetPointPCS() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjGeoCyclicSetPointPCS");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeoCyclicSetPointPCS");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_KF);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_UJ);

  /// @brief Init necessary motion system objects on test call.
  /// @return S_OK, when initialization successful.
  HRESULT doInit();

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Free memory of allocated objects in doInit() test function.
  /// @return S_OK, when deletion successful.
  HRESULT doEnd();

private: // types

private: // methods

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test the jobs of JobObjGeoCyclicSetPointPCS.
  /// @return  S_OK, when the test was successful
  HRESULT runJobsTest();

  /// @brief Test the break ramp of JobObjGeoCyclicSetPointPCS.
  /// @param syncOutTime   time for break ramp. If syncOutTime is 0.0 then a time will be determine internally.
  /// @return S_OK, when the test was successful
  HRESULT breakRampTest(double syncOutTime);

private: //classes

  /// @brief special mockup for kin cmd to set a specific return value in runFwdTrafoJobList()  
  class MockCmdKinExt : public test::MockCmdKin
  {
  public:
    MockCmdKinExt() = default; //default KinCmdType=KIN_CMD_MOVE_ABS
    virtual ~MockCmdKinExt() = default;

    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override
    {
      outputPos = inputPos;
      return  m_jobResult;
    }

    /// @brief set the job result which the functions in the mockup should return
    /// @param result   job result to set
    void setJobResult(motion::core::job::JobResult result) { m_jobResult = result; }

  private: //data
    motion::core::job::JobResult m_jobResult = motion::core::job::JobResult::STS_OK; ///< result of the mockup functions

  };


private: // data

  motion::core::job::IJobDataHandler* m_handler {};                   ///< data handler
  motion::core::job::IJobList* m_list {};                             ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;            ///< object factory for job list and job data handler
  MockCmdKinExt m_cmd;                                                ///< some dummy command
  test::MockKinObject m_kinObj;                                       ///< kinematics object
  test::MockCmdFrame m_frame {&m_cmd};                                ///< command frame
  test::MockJOFeedGroup m_mockJOFeedGroup;                            ///< test subject JobObjFeedGroup

  motion::core::IObjPtr m_objPtr {&m_kinObj};                         ///< (OUTPUT) JobData for the object
  motion::core::ICmdPtr m_cmdPtr {&m_cmd};                            ///< (OUTPUT) JobData for the command
  motion::core::cmd::kin::KinCmdCyclicSetPointPCSData m_cmdData;      ///< (OUTPUT) JobData of the cyclic set point PCS command
  motion::core::KinStartPos m_cmdStartPosACS;                         ///< (OUTPUT) start postion in ACS
  motion::core::KinPoseInfoJD m_cmdKinPoseInfo {};                    ///< (OUTPUT) kinPoseInfo current command
  motion::core::IJobObjFeedGroupPtr m_iJOFeedGroupPtr;                ///< (OUTPUT) provided feed group interface
};

