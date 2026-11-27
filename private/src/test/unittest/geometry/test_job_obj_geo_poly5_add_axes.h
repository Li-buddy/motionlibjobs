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
      class JobObjP2P;
      class IJobDataHandler;
      class IJobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjGeoPoly5AddAxes.
class TestJobObjGeoPoly5AddAxes : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeoPoly5AddAxes() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeoPoly5AddAxes() noexcept;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.GeoPoly5AddAxes");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeoPoly5AddAxes");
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

  struct TestCases
  {
    const wchar_t* m_name {};                        ///< Name of the test case
    motion::core::cmd::KinPose m_startPos {};         ///< INPUT: start position of insert command
    motion::core::cmd::KinPose m_endPos {};           ///< INPUT: end position of insert command
    motion::core::cmd::KinPose m_startDeriv1 {};      ///< INPUT: 1. order deriv at start position
    motion::core::cmd::KinPose m_startDeriv2 {};      ///< INPUT: 2. order deriv at start position
    motion::core::cmd::KinPose m_endDeriv1 {};        ///< INPUT: 1. order deriv at end position
    motion::core::cmd::KinPose m_endDeriv2 {};        ///< INPUT: 2. order deriv at end position
    double m_curveLength {};                          ///< INPUT: maximum curve length
    std::vector<double> m_ipoPos;                    ///< OUTPUT: interpolated position on path
    motion::core::job::JobResult m_result {};         ///< expected result after running the jobs
    std::uint32_t m_nofSamples {1};                       ///< number of samples for position log
    bool m_isAddAxesMoveExp {true};                      ///< expected a position move or not
  };

private: // data

  motion::core::job::IJobDataHandler* m_handler{};         ///< data handler
  motion::core::job::IJobList *m_list{};                   ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory; ///< object factory for job list and job data handler

  motion::core::cmd::CmdKinPosition m_cmdKinPosition;      ///< INPUT: target position
  const motion::core::IGeometryReadWritePtr *m_geometryPtr{};   ///< OUTPUT: geometry interface
  const motion::core::KinematicsPos *m_ipoPos{};           ///< OUTPUT: interpolated position

  static std::vector<TestCases> s_testCases;               ///< definition of all good test cases
  std::array<std::vector<double>, motion::core::MAX_AXES_PER_KIN> m_posVector {{}};          ///< plot data (axis positions)


  const std::array <motion::core::cmd::AxisInfo, motion::core::MAX_AXES_PER_KIN> m_addAxesType = {{ motion::core::cmd::AxisInfo::LIN_AXIS,
                                                                motion::core::cmd::AxisInfo::NOT_ASSIGNED, motion::core::cmd::AxisInfo::NOT_ASSIGNED,
                                                                motion::core::cmd::AxisInfo::NOT_ASSIGNED, motion::core::cmd::AxisInfo::NOT_ASSIGNED,
                                                                motion::core::cmd::AxisInfo::NOT_ASSIGNED, motion::core::cmd::AxisInfo::NOT_ASSIGNED,
                                                                motion::core::cmd::AxisInfo::NOT_ASSIGNED, motion::core::cmd::AxisInfo::NOT_ASSIGNED,
                                                                motion::core::cmd::AxisInfo::LIN_AXIS, motion::core::cmd::AxisInfo::NOT_ASSIGNED,
                                                                motion::core::cmd::AxisInfo::NOT_ASSIGNED, motion::core::cmd::AxisInfo::NOT_ASSIGNED,
                                                                motion::core::cmd::AxisInfo::NOT_ASSIGNED, motion::core::cmd::AxisInfo::NOT_ASSIGNED,
                                                                motion::core::cmd::AxisInfo::NOT_ASSIGNED}};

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

  /// @brief Test for the geometry interface.
  /// @return  S_OK, when the test was successful
  HRESULT geoInterfaceTest();
};

