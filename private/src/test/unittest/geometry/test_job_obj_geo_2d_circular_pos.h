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
      class JobObjGeo2dCircularPos;
      class IJobDataHandler;
      class IJobList;
      class IActivePlane;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjGeoLinearPos.
class TestJobObjGeo2dCircularPos : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeo2dCircularPos() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeo2dCircularPos() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjGeo2dCircularPos");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeo2dCircularPos");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JD);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JUK);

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

  /// @brief structure for test cases with given radius
  struct TestCasesRadius
  {
    const wchar_t* m_name {};                                ///< Name of the test case
    motion::core::cmd::kin::KinCmdType m_cmdType {};         ///< Input: type of the cmd (CW or CCW)
    double m_startPos[motion::core::MAX_POS_CRDS] {};        ///< Input: via Itf start position of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};          ///< Input: via Itf end position of the command
    motion::core::cmd::CmdCircleData m_circleData {};        ///< Input: commanded circle data
    motion::core::job::JobResult m_expRes {};                ///< expected result of the check
    double m_expPathLength {};                               ///< expected path length
    double m_expCenterPoint[motion::core::MAX_POS_CRDS] {};  ///< ecpected center point
    double m_expInterPos[motion::core::MAX_POS_CRDS] {};     ///< expected intermediate position at half length
    double m_expInterDeriv[motion::core::MAX_POS_CRDS] {};   ///< expected intermediate deriv
    double m_expInterDeriv2[motion::core::MAX_POS_CRDS] {};  ///< expected intermediate deriv2
    double m_expInterDeriv3[motion::core::MAX_POS_CRDS] {};  ///< expected intermediate deriv3
  };

  /// @brief structure for test cases with given center point
  struct TestCasesCenterPoint
  {
    const wchar_t* m_name {};                                ///< Name of the test case
    motion::core::cmd::kin::KinCmdType m_cmdType {};         ///< Input: type of the cmd (CW or CCW)
    double m_startPos[motion::core::MAX_POS_CRDS] {};        ///< Input: via Itf start position of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};          ///< Input: via Itf end position of the command
    motion::core::cmd::CmdCircleData m_circleData {};        ///< Input: commanded circle data
    motion::core::job::JobResult m_expRes {};                ///< expected result of the check
    double m_expPathLength {};                               ///< expected path length
    double m_expRadius {};                                   ///< ecpected radius
    double m_expInterPos[motion::core::MAX_POS_CRDS] {};     ///< expected intermediate position at half length
    double m_expInterDeriv[motion::core::MAX_POS_CRDS] {};   ///< expected intermediate deriv
    double m_expInterDeriv2[motion::core::MAX_POS_CRDS] {};  ///< expected intermediate deriv2
    double m_expInterDeriv3[motion::core::MAX_POS_CRDS] {};  ///< expected intermediate deriv3
    bool m_expFlagPosMove {true};                            ///< expected flag if position is moving 
  };

  /// @brief structure for test cases to check invalid parameters
  struct TestCasesInvalidData
  {
    const wchar_t* m_name {};                                                     ///< Name of the test case
    motion::core::cmd::kin::KinCmdType m_cmdType {};                            ///< Input: type of the cmd (CW or CCW)
    double m_startPos[motion::core::MAX_POS_CRDS] {};                           ///< Input: via Itf start position of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};                             ///< Input: via Itf end position of the command
    motion::core::cmd::CmdCircleData m_circleData {};                           ///< Input: commanded circle data
    motion::core::job::JobResult m_expRes {};                                   ///< expected result of the check
    std::uint32_t m_expMainDiag {};                                                  ///< expected main diagnosis
    std::uint32_t m_expDetailDiag {};                                                ///< expected detailed diagnosis
    std::array < std::uint8_t, motion::core::MAX_POS_CRDS> m_planeConfig {{0, 1, 2}};  ///< config of active plane
  };

  /// @brief structure for test cases to check generated safe zone lines
  struct TestCasesSafeZoneLines
  {
    const wchar_t* m_name {};                                ///< Name of the test case
    motion::core::cmd::kin::KinCmdType m_cmdType {};         ///< Input: type of the cmd (CW or CCW)
    double m_startPos[motion::core::MAX_POS_CRDS] {};        ///< Input: via Itf start position of the command
    double m_endPos[motion::core::MAX_POS_CRDS] {};          ///< Input: via Itf end position of the command
    motion::core::cmd::CmdCircleData m_circleData {};        ///< Input: commanded circle data
    motion::core::job::JobResult m_expRes {};                ///< expected result of the check
    double m_expPathLength {};                               ///< expected path length
  };

private: // methods

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for the geometry part position interface.
  /// @return  S_OK, when the test was successful
  HRESULT geoPosInterfaceTest();

  /// @brief Test circle with given radius.
  /// @return S_OK, when the test was successful.
  HRESULT runRadiusTestCases();

  /// @brief Test circle with given center point.
  /// @return S_OK, when the test was successful.
  HRESULT runCenterPointTestCases();

  /// @brief Test circle with invalid data given.
  /// @return S_OK, when the test was successful.
  HRESULT runInvalidDataTestCases();

  /// @brief Test circle with 2D kinematics.
  /// @return S_OK, when the test was successful.
  HRESULT run2DTestCases();

  /// @brief Test insert circle.
  /// @return S_OK, when the test was successful.
  HRESULT runInsertCircleTestCases();

  /// @brief Test for check of the calculated lines for safe zone check.
  /// @return S_OK, when the test was successful.
  HRESULT checkSafeZoneLines();

private: //classes
  class MockCmdKinExt : public test::MockCmdKin
  {
  public:
    MockCmdKinExt() = default; //default KinCmdType=KIN_CMD_MOVE_ABS
    virtual ~MockCmdKinExt() = default;

    void setCmdType(motion::core::cmd::kin::KinCmdType type)
    {
      m_cmdType = type;
    }
  };


private: // data

  motion::core::job::IJobDataHandler* m_handler {};       ///< data handler
  motion::core::job::IJobList* m_list {};                 ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;///< object factory for job list and job data handler
  motion::core::IGeometryReadWritePtr m_iGeoItfPtr;       ///< INPUT: get access to GeometryHandler via this interface
  test::MockActivePlane m_mockActivePlane;                ///< mock object for active plane
  motion::core::IActivePlanePtr m_actPlane {};            ///< OUTPUT: provides access to active plane for job object

  MockCmdKinExt m_cmd;                                    ///< some dummy command
  test::MockKinObject m_kinObj;                           ///< kinematics object
  test::MockCmdFrame m_frame {&m_cmd};                    ///< command frame
  motion::core::IObjPtr m_objPtr {&m_kinObj};             ///< JobData for the object
  motion::core::ICmdPtr m_cmdPtr {&m_cmd};                ///< JobData for the command
  motion::core::cmd::CmdCircleDataJD m_cmdCircleData;     ///< JobData of the target position of the command
  motion::core::GroupParGeometry m_groupParGeometry;      ///< type of reparametrization


  static std::vector<TestCasesRadius> s_testCasesRadius;                ///< definition of all test cases with given radius
  static std::vector<TestCasesCenterPoint> s_testCasesCenterPoint;      ///< definition of all test cases with given center point
  static std::vector<TestCasesInvalidData> s_testCasesInvalidData;      ///< definition of all test cases with invalid data
  static std::vector<TestCasesSafeZoneLines> s_testCasesSafeZoneLines;  ///< definition of all test cases for check of save zone lines

};

