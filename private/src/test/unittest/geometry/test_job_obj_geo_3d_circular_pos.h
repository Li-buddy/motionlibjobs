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
      class JobObjGeo3dCircularPos;
      class IJobDataHandler;
      class IJobList;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjGeo3dCircularPos.
class TestJobObjGeo3dCircularPos : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeo3dCircularPos() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeo3dCircularPos() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjGeo3dCircularPos");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeo3dCircularPos");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_LK);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JK);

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

  /// @brief structure for general test cases of 3D circle
  struct TestCases
  {
    const wchar_t* m_name {};                             ///< Name of the test case
    double m_startPos[motion::core::MAX_POS_CRDS] {};      ///< INPUT:  via Itf start position of the command
    motion::core::cmd::CmdCircleData m_cmd3dCircleData {};  ///< INPUT:  via Itf circle data of the command
    double m_targetPos[motion::core::MAX_POS_CRDS] {};     ///< INPUT:  via Itf target position of the command
    double m_pathWay {};                                   ///< INPUT:  path way to interpolate
    double m_pathLenght {};                                ///< (geometry interface OUTPUT): total path length
    double m_ipoPos[motion::core::MAX_POS_CRDS] {};        ///< OUTPUT: interpolated position on path
    motion::core::job::JobResult m_result;                ///< expected result after running the jobs
    double m_deriv1[motion::core::MAX_POS_CRDS] {};       ///< expected intermediate deriv
    double m_deriv2[motion::core::MAX_POS_CRDS] {};       ///< expected intermediate deriv2
    double m_deriv3[motion::core::MAX_POS_CRDS] {};       ///< expected intermediate deriv3
    bool m_expFlagPosMove {true};                         ///< expected flag if position is moving 
  };

  /// @brief structure for test cases with circles to plot
  struct TestCasesPlotCircle
  {
    const wchar_t* m_name {};                             ///< Name of the test case
    double m_startPos[motion::core::MAX_POS_CRDS] {};      ///< INPUT:  via Itf start position of the command
    double m_cmd3dCircleData[motion::core::MAX_POS_CRDS] {}; ///< INPUT:  via Itf circle data of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};        ///< INPUT:  via Itf target position of the command
    motion::core::job::JobResult m_expResult {};           ///< expected result
    bool m_doPlot {false};                                ///< plot the circle or not
  };

  /// @brief structure for test cases to check invalid data
  struct TestCasesInvalidData
  {
    const wchar_t* m_name {};                              ///< Name of the test case
    double m_startPos[motion::core::MAX_POS_CRDS] {};       ///< INPUT: via Itf start position of the command
    motion::core::cmd::CmdCircleData m_cmd3dCircleData {};  ///< INPUT:  via Itf circle data of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};         ///< INPUT: via Itf end position of the command
    motion::core::job::JobResult m_expRes {};               ///< expected result of the check
    std::uint32_t m_expMainDiag {};                              ///< expected main diagnosis
    std::uint32_t m_expDetailDiag {};                            ///< expected detailed diagnosis
  };

  /// @brief structure for test cases to check generated safe zone lines
  struct TestCasesSafeZoneLines
  {
    const wchar_t* m_name {};                                ///< Name of the test case
    double m_startPos[motion::core::MAX_POS_CRDS] {};        ///< Input: via Itf start position of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};          ///< Input: via Itf end position of the command
    motion::core::cmd::CmdCircleData m_circleData {};        ///< Input: commanded circle data
    motion::core::job::JobResult m_expRes {};                ///< expected result of the check
    double m_expPathLength {};                               ///< expected path length
    std::uint32_t m_expLines {};                                  ///< expected safe zone lines
  };

  /// @brief structure for position capability test cases
  struct TestCasesPositionCapability
  {
    const wchar_t* m_name {};                                ///< Name of the test case
    motion::core::cmd::PosCap m_posCap {};                   ///< Input: position capability to test
    double m_startPos[motion::core::MAX_POS_CRDS] {};        ///< Input: start position
    double m_endPos[motion::core::MAX_POS_CRDS] {};          ///< Input: end position
    double m_circleData[motion::core::MAX_POS_CRDS] {};      ///< Input: circle intermediate point data
    motion::core::job::JobResult m_expRes;                   ///< expected result
    double m_expPathLength {};                               ///< expected path length (0.0 = don't check)
  };

  /// @brief structure for target coordinate system test cases (incremental/absolute intermediate point)
  struct TestCasesTargetCos
  {
    const wchar_t* m_name {};                                ///< Name of the test case
    motion::core::cmd::kin::CmdTargetCOS m_targetCos {};     ///< Input: commanded target coordinate system
    double m_startPos[motion::core::MAX_POS_CRDS] {};        ///< Input: start position (in PCS)
    motion::core::cmd::CmdCircleData m_cmd3dCircleData {};   ///< Input: circle data (intermediate point) of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};          ///< Input: end position
    motion::core::job::JobResult m_expRes {};                ///< expected result
    double m_expPathLength {};                               ///< expected path length (0.0 = don't check)
    std::uint32_t m_expMainDiag {};                          ///< expected main diagnosis (only checked for error test cases)
    std::uint32_t m_expDetailDiag {};                        ///< expected detailed diagnosis (only checked for error test cases)
  };

  struct TestCasesGeoInterface
  {
    const wchar_t* m_name {};                                ///< Name of the test case
    motion::core::cmd::PositionT m_startPos {};              ///< Start position
    motion::core::cmd::PositionT m_imdPos {};                ///< Intermediate position
    motion::core::cmd::PositionT m_endPos {};                ///< End position
    double         m_expPathLength {};                       ///< Expected path length
  };

private: // methods

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Normal test cases.
  /// @return S_OK, when the test was successful.
  HRESULT runTestCases();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for test plots.
  /// @return  S_OK, when the test was successful
  HRESULT plotCircle();

  /// @brief Test for the geometry part position interface.
  /// @return  S_OK, when the test was successful
  HRESULT geoPosInterfaceTest();

  /// @brief Test 3d circle with invalid data given.
  /// @return S_OK, when the test was successful.
  HRESULT runInvalidDataTestCases();

  /// @brief Test for check of the calculated lines for safe zone check.
  /// @return S_OK, when the test was successful.
  HRESULT checkSafeZoneLines();

  /// @brief Test edge cases for circular interpolation (boundary values, full circles, etc.).
  /// @return S_OK, when the test was successful.
  HRESULT testEdgeCases();

  /// @brief Test cases for setting circle data via geometry interface
  /// @return S_OK, when the test was successful.
  HRESULT testSetCircleDataByGeoInterface();

  /// @brief Validates that the calculated radius is consistent across interpolation points.
  /// Fails the test explicitly if radius deviation exceeds tolerance.
  /// @param[in]    ipoPos        current interpolated position
  /// @param[in]    centerPoint   center point of the circle
  /// @param[in]    radius        expected radius of the circle
  void checkRadius(motion::core::cmd::PositionT ipoPos, motion::core::cmd::PositionT centerPoint, double radius);

  /// @brief Test different position capabilities (POS_XY, POS_ZX, POS_YZ, POS_3D).
  /// @return S_OK, when the test was successful.
  HRESULT testPositionCapabilities();

  /// @brief Test intermediate point handling for different target coordinate systems
  ///        (PCS/MCS/WCS/CCS) including incremental commands and unsupported COS.
  /// @return S_OK, when the test was successful.
  HRESULT testTargetCosIntermediatePoint();

  /// @brief Helper method to set up common test environment (reduces code duplication).
  /// @param[in,out] geo3dCircularPos   The geometry object to set up
  /// @return S_OK, when setup was successful.
  HRESULT setupCommonTestEnvironment(motion::core::job::JobObjGeo3dCircularPos& geo3dCircularPos);

  /// @brief Helper method to initialize circle data meanings and attributes (reduces code duplication).
  void setupCircleDataMeanings();


private: // data

  motion::core::job::IJobDataHandler* m_handler {};               ///< data handler
  motion::core::job::IJobList* m_list {};                         ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;        ///< object factory for job list and job data handler
  motion::core::IGeometryReadWritePtr m_iGeoItfPtr;               ///< INPUT: get access to GeometryHandler via this interface
  motion::core::cmd::CmdCircleDataJD m_cmdCircleDataJD {};        ///< INPUT: circle data of the cmd
  motion::core::KinCmdTargetCOS m_cmdTargetCOS;                   ///< INPUT: target coordinate system of the cmd
  motion::core::KinPoseCapMCSJD m_kinPoseCapMCS {};               ///< INPUT: capabilities of the kinematics pose in MCS
  motion::core::KinPoseCapWCSJD m_kinPoseCapWCS {};               ///< INPUT: capabilities of the kinematics pose in WCS

  test::MockCmdKin m_cmd;                                         ///< some dummy command
  test::MockCmdFrame m_frame {&m_cmd};                            ///< command frame
  motion::core::ICmdPtr m_cmdPtr {&m_cmd};                        ///< JobData for the command
  test::MockKinObject m_kinObj;                                   ///< kinematics object
  motion::core::IObjPtr m_objPtr {&m_kinObj};                     ///< JobData for the object

  static std::vector<TestCases> s_testCases;                            ///< definition of all good test cases
  static std::vector<TestCasesPlotCircle> s_testCasesPlotCircle;        ///< definition of all plot circle test cases
  static std::vector<TestCasesInvalidData> s_testCasesInvalidData;      ///< definition of all test cases with invalid data
  static std::vector<TestCasesSafeZoneLines> s_testCasesSafeZoneLines;  ///< definition of all test cases for safe zone lines
  static std::vector<TestCasesPositionCapability> s_testCasesPositionCapability;  ///< definition of all position capability test cases
  static std::vector<TestCasesTargetCos> s_testCasesTargetCos;                    ///< definition of all target coordinate system test cases
  static std::vector<TestCasesGeoInterface> s_testCasesGeoInterface;              ///< definition of defining circle via geometry interface test cases
};

