#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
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
      class JobObjGeoSlerpOri;
      class IJobDataHandler;
      class IJobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjGeoSlerpOri
/// Test class for the job object JobObjGeoSlerpOri.
class TestJobObjGeoSlerpOri : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeoSlerpOri() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeoSlerpOri() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjGeoSlerpOri");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeoSlerpOri. Math is checked in motion.lib.kinematics");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_ME);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JD);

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

  struct TestCases
  {
    const wchar_t* m_name;                           ///< Name of the test case
    double m_startOri[motion::core::MAX_ORI_CRDS];   ///< INPUT:  start orientation (Euler angles ZYZ intrinsic)
    double m_targetOri[motion::core::MAX_ORI_CRDS];  ///< INPUT:  target orientation (Euler angles ZYZ intrinsic)
    motion::core::cmd::AddAttributes m_rotDir {};    ///< INPUT:  rotation direction for axis orientation
    motion::core::cmd::OriCap m_oriCap {};           ///< INPUT:  ori capapility of kinematics
    double m_ipoLength;                              ///< INPUT:  path length to interpolate
    double m_pathLenght;                             ///< (geometry interface OUTPUT): total path length
    double m_ipoPos[motion::core::MAX_ORI_CRDS];     ///< OUTPUT: interpolated orientation on path
    motion::core::job::JobResult m_result;           ///< expected result after running the jobs
  };

private: // data

  motion::core::job::IJobDataHandler* m_handler {};       ///< data handler
  motion::core::job::IJobList* m_list {};                 ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;///< object factory for job list and job data handler
  motion::core::IGeometryReadWritePtr m_iGeoItfPtr;       ///< INPUT: get access to GeometryHandler via this interface
  double m_pathWayOri{};                                  ///< (geometry interface OUTPUT): the length of the path
  test::MockKinObject m_mockObj;                          ///< mock of kinematics object
  motion::core::IObjPtr m_objPtr {&m_mockObj};            ///< OUTPUT: dummy object
  test::MockCmdKin m_kinCmd;                              ///< mock of kin command
  motion::core::ICmdPtr m_cmdPtr {&m_kinCmd};             ///< OUTPUT: dummy command
  motion::core::OriDir1D m_oriDir {};                     ///< OUTPUT: direction for orientation

  static std::vector<TestCases> s_testCases;              ///< definition of all good test cases

private: // methods

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Second test.
  /// @return S_OK, when the test was successful.
  HRESULT runAllTestCases();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for the geometry part position interface.
  /// @return  S_OK, when the test was successful
  HRESULT geoOriInterfaceTest();

};

