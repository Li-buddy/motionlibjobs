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
      class JobObjGeoLinearPos;
      class IJobDataHandler;
      class IJobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjGeoLinearPos
/// Test class for the job object JobObjGeoLinearPos.
class TestJobObjGeoLinearPos : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeoLinearPos() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeoLinearPos() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjGeoLinearPos");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeoLinearPos");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_ME);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JF);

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
    const wchar_t* m_name {};                        ///< Name of the test case
    double m_startPos[motion::core::MAX_POS_CRDS] {}; ///< INPUT:  via Itf start position of the command
    double m_targetPos[motion::core::MAX_POS_CRDS] {}; ///< INPUT:  via Itf target position of the command
    double m_pathWay {};                              ///< INPUT:  path way to interpolate
    double m_pathLenght {};                           ///< (geometry interface OUTPUT): total path length
    double m_ipoPos[motion::core::MAX_POS_CRDS] {};   ///< OUTPUT: interpolated position on path
    motion::core::job::JobResult m_result {};         ///< expected result after running the jobs
  };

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
  HRESULT geoPosInterfaceTest();

  /// @brief Test for the position capability.
  /// @return  S_OK, when the test was successful
  HRESULT checkPosCap();

  /// @brief prepares the test data
  void prepareTestData();

  /// @brief calculates the length of a path
  /// @param[in]    sp    start point of the path (array of size MAX_POS_CRDS)
  /// @param[in]    ep    end point of the path (array of size MAX_POS_CRDS)
  /// @return   length of the path
  double getGeoPathLength(const double *sp, const double *ep);

  /// @brief calculates the interpolated position of a path
  /// @param[out]   ip    interpolated position of a path (array of size MAX_POS_CRDS)
  /// @param[in]    sp    start point of the path (array of size MAX_POS_CRDS)
  /// @param[in]    ep    end point of the path (array of size MAX_POS_CRDS)
  /// @param[in]    len   length on the path
  void getIpoPos(double* ip, const double *sp, const double *ep, double len);


private: // data

  motion::core::job::IJobDataHandler* m_handler {};       ///< data handler
  motion::core::job::IJobList* m_list {};                 ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;///< object factory for job list and job data handler
  motion::core::IGeometryReadWritePtr m_iGeoItfPtr;       ///< INPUT: get access to GeometryHandler via this interface

  static std::vector<TestCases> s_testCases;              ///< definition of all good test cases
};

