#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "job/job_datahandler.h"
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
      class JobObjMCS;
      class JobDataHandler;
      class JobList;
      class IJobObjMCS;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjMCS
/// Test class for the job object JobObjMCS.
class TestJobObjMCS : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjMCS() = default;
  /// @brief Destructor
  virtual ~TestJobObjMCS() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.MCS");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjMCS");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Test some failing register calls.
  /// @param[in]  isEternal   false: MCS trafo, true: eternal command option 
  /// @return                 S_OK, when the test was successful.
  HRESULT testRegisterFails( bool isEternal );

  /// @brief Test some failing calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testFails();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Simple test for trafos.
  /// @return  S_OK, when the test was successful
  HRESULT trafoTest();

  /// @brief Simple test for orientation trafo based on axis values.
  /// @return  S_OK, when the test was successful
  HRESULT axisOriTrafoTest();

  /// @brief Simple test for simple orientation trafo
  /// @return  S_OK, when the test was successful
  HRESULT dummyOriTrafoTest();

  /// @brief Simple test for MCS fallback trafo.
  /// @return  S_OK, when the test was successful
  HRESULT fallbackTrafoTest();

  /// @brief Simple test for cartesian simple trafos
  /// @return  S_OK, when the test was successful
  HRESULT cartesianSimpleTrafoTest();

  /// @brief Test for axis check
  /// @return  S_OK, when the test was successful
  HRESULT axisCheckTest();

  /// @brief Check the position data for cartesion simple trafo
  /// @param[in]  checkData      data to be checked
  /// @param[in]  expectedData   expected data 
  /// @return  true if the data matches
  bool checkPosResultsSimpleTrafo(const motion::core::cmd::KinPose* checkData, const motion::core::cmd::KinPose* expectedData);

  /// @brief activates the first three axis (set axisInfo=linAxis) and return the expected posType
  /// @param[in]     xyz            axis to activate (bit0=axisX, bit1=axisY, bit2=axisZ)
  /// @param[in,out] kinPosData     position values of all axes and pose of a kinematics
  /// @param[in,out] kinPos         registered output of the kinPos
  /// @param[out]    posTypeResult  position type of the activated axis (for test check functions)
  void activateXYZAxs(int xyz, motion::core::cmd::KinPose* kinPosData, motion::core::KinematicsPos* kinPos, motion::core::cmd::PosCap& posTypeResult);

private: // types
  /// @brief Extends MockJointTrafo to simulate an orientation joint trafo
  /// The mathematical calculation doesn't matter here, it's just necesarry to call the internal axis hint calculattion for 1D orientation
  class MockJointTrafoExt : public test::MockJointTrafo
  {
  public:
    virtual ~MockJointTrafoExt() noexcept = default;
    motion::core::joint_trafo::JntTrafoType getJointTrafoType() const override
    {
      return motion::core::joint_trafo::JntTrafoType::ORIENTATION;
    }
  };

  // some test environment (including initialization in the constructor)
  struct TestEnv
  {
    test::MockJointTrafo m_jntTrafo;
    motion::core::joint_trafo::ParamValues m_param {};
    test::MockKinObject m_kinObj;
    motion::core::IObjPtr m_iObj {&m_kinObj};
    motion::core::job::JobObjMCS m_jointTrafoJobObj;
    motion::core::KinStartPos m_startPosContainer {};
    motion::core::cmd::CmdTargetKinPose m_targetPoseContainer {};
    motion::core::ObjKinData m_kinDataContainer;
    motion::core::ObjKinCfg m_kinCfgContainer;
    motion::core::cmd::OptMCS  m_mcsContainer;
    motion::core::job::JobDataHandler m_handler;
    motion::core::job::JobList m_prepareJobList;
    motion::core::cmd::KinPose m_basePos;
    motion::core::KinematicsPos m_input;
    motion::core::KinematicsPos m_work;
    motion::core::JointTrafoCapabilities m_jtCapa;
    test::MockCmdKin m_cmd;
    test::MockCmdFrame m_frame;
    motion::core::ICmdPtr m_cmdPtr;
    test::MockGeometryRead m_mockGeoRead;
    motion::core::IGeometryReadPtr m_geoIF;
    motion::core::OriDir1D m_oriDir1D {};
    const motion::core::KinPoseCapMCSJD* m_capabilitiesMCS {};
    const motion::core::KinPoseCapWCSJD* m_capabilitiesWCS {};
    motion::core::KinPoseCapACSJD m_kinPoseCapACS {};
    // set this just if BASE POW is not called
    bool m_simulateBaseInits {false};
    motion::core::KinPoseCapMCSJD m_kinPoseCapMCS {};
    motion::core::KinPoseCapWCSJD m_kinPoseCapWCS {};
    motion::core::ForbidWCSCommandingJD m_forbidWCSCmd {};

    /// @brief Constructor
    TestEnv();

    /// @brief Initialize all containers and the JobObject
    /// @param[in]  test            Pointer to the test
    /// @return S_OK or error
    HRESULT init(xTST_Test* test);

    /// @brief Reset MCS containers and internal data of the JobObject
    /// @param[in]  test            Pointer to the test
    /// @return S_OK or error
    HRESULT resetMCS(xTST_Test* test);
  };

private: // methods

  /// @brief Get access to the test joint trafo mockup in the ObjectFactory (which will be used for later calls)
  /// @return access to the test joint trafo mockup in the ObjectFactory (which will be used for later calls)
  test::MockJointTrafo* getTestTrafoPtr() const;

};

