#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_defs.h"
#include "motion/base/interface/i_obj_factory.h"
#include "geometry/job_obj_kin_pose_helper.h"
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
      class IJobDataHandler;
      class IJobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjKinPoseHelper.
class TestJobObjKinPoseHelper : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjKinPoseHelper() = default;
  /// @brief Destructor
  virtual ~TestJobObjKinPoseHelper() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.KinPoseHelper");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjKinPoseHelper");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_ME);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);

  /// @brief Init necessary motion system objects on test call.
  /// @return S_OK, when initialization successful.
  HRESULT doInit();

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Free memory of allocated objects in doInit() test function.
  /// @return S_OK, when deletion successful.
  HRESULT doEnd();

private: // methods

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for error things.
 /// @return  S_OK, when the test was successful
  HRESULT errorTest();

  /// @brief Test jobs from jobObject
  /// @return  S_OK, when the test was successful
  HRESULT runJobTest();

private: // var
  test::MockObjManager m_mockObjMgr;                      ///< object manager for axes and kinematics
  test::MockCmdKin m_cmd{motion::core::cmd::kin::KinCmdType::KIN_CMD_CYCLIC_SET_POINT_PCS};   ///< some dummy command
  test::MockKinObject m_kinObj;                           ///< kinematics object
  test::MockAxsObject m_axsObj1;                          ///< kinematics axis
  test::MockAxsObject m_axsObj2;                          ///< kinematics axis
  test::MockAxsObject m_axsObj3;                          ///< kinematics axis
  test::MockCmdFrame m_frame {&m_cmd};                    ///< command frame
  motion::core::IObjPtr m_objPtr {&m_kinObj};             ///< JobData for the object
  motion::core::ICmdPtr m_cmdPtr {&m_cmd};                ///< JobData for the command
  ::motion::core::JointTrafoCapabilities* m_capabilities {};        ///< MUTABLE OUTPUT:Pointer to const JointTrafoCapabilities
  motion::core::KinCmdTargetCOS m_cmdTargetCOS {motion::core::cmd::kin::CmdTargetCOS::PCS};  ///< target coordinate system
  motion::core::KinematicsPos m_currentPosACS {};         ///< (INPUT) pointer to the current postion
  motion::core::KinematicsPos m_geoIpoPos {};             ///< (INPUT) the interpolated kinematics position
  motion::core::CmdMainDiagnosis m_cmdMainDiag {};        ///< (INPUT) pointer to main diagnosis of calling command
  motion::core::job::IJobDataHandler* m_handler {};          ///< data handler
  motion::core::job::IJobList *m_list{};                     ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;   ///< object factory for job list and job data handler
};

