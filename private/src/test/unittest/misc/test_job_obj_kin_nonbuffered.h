#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "motion/jobs/defines/job_data_defs.h"
#include "misc/job_obj_kin_nonbuffered.h"
#include "motion/math/mockup/mock_zone_manager.h"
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
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjKinNonbuffered
/// Test class for the job object setting a start postion for non buffered kinematics commands.
class TestJobObjKinNonbuffered : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjKinNonbuffered() = default;
  /// @brief Destructor
  virtual ~TestJobObjKinNonbuffered() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.KinNonbuffered");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjKinNonbuffered");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_ME);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_TS);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  class TestCmd : public test::MockCmdKin
  {
  public:
    /// @brief Constructor
    TestCmd() = default;
    /// @brief Destructor
    virtual ~TestCmd() noexcept = default;

    motion::core::job::JobResult runGeometryJobList(double /*length*/) final { return m_geoFailing ? motion::core::job::JobResult::ERR_FPU_DIV_BY_ZERO : motion::core::job::JobResult::STS_OK; }

    /// @brief set the geometry job list to fail
    void setGeoFailing() { m_geoFailing = true; }

  private:
    bool m_geoFailing {false};                          ///< should a call to the geometry job list fail?
  };

  /// @brief a structure to create a valid test environment
  struct TestEnv
  {
    motion::core::job::JobObjKinNonbufferedBasic m_nonbuff;  ///< to be tested
    test::MockObjManager m_mockObjMgr;                  ///< object manager
    test::MockKinObject m_kinObj;                       ///< the kinematics object
    test::MockAxsObject m_axsObj1;                      ///< some axis
    test::MockAxsObject m_axsObj2;                      ///< some axis
    test::MockAxsObject m_axsObj3;                      ///< some axis
    motion::core::job::JobList m_prepJobList;           ///< preparation job list
    motion::core::job::JobDataHandler m_handler;        ///< job data handler
    motion::core::ObjKinData m_kinData;                 ///< data of the kinematics
    motion::core::IObjPtr m_objPtr;                     ///< job data for the kinematics object
    TestCmd m_kinCmd;                                   ///< the kinematics command (required to call the geometry job list)
    motion::core::ICmdPtr m_cmdPtr;                     ///< job data for the kinematics command
    motion::core::KinematicsPos m_kinGeoPos;            ///< result of the geometry job list

    /// @brief Constructor
    /// @param[in]  validSlaves    initialize the slave configuration with a valid setting?
    explicit TestEnv(bool validSlaves=true);

    /// @brief Destructor
    virtual ~TestEnv();
  };

private: // method

  /// @brief Test of different error cases.
  /// @return S_OK, when the test was successful.
  HRESULT testErrorHandling();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  //! @brief do a test, that result works
  //! @return  S_OK, when the test was successful.
  HRESULT doGoodTest();

  /// @brief do a test, that result works and start velocity is reduced
  /// @return  S_OK, when the test was successful.
  HRESULT reduceStartVelTest();

  /// @brief do a test, that returns an error when register inputs
  /// @return  S_OK, when the test was successful.
  HRESULT errorStartVelTest();
};
