#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "geometry/job_obj_safe_zones.h"
#include "motion/jobs/interface/i_safe_zones.h"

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


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjSafeZones
/// Test class for the job object JobObjSafeZones.
class TestJobObjSafeZones : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjSafeZones() = default;
  /// @brief Destructor
  virtual ~TestJobObjSafeZones() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.SafeZones");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjSafeZones");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  /// @brief structure for a single safe zone (2D)
  struct TestZone
  {
    double m_min[2];                                      ///< lower limit of the safe zone
    double m_max[2];                                      ///< upper limit of the safe zone
    motion::core::cmd::OptionSafeZoneType m_type {};      ///< type of the safe zone
    motion::core::cmd::kin::CmdTargetCOS m_cos {};        ///< coordinate system of the zone
    std::string m_name;                                   ///< name of the safe zone
  };

  /// @brief structure for a single test case
  struct TestCase
  {
    const wchar_t* m_name {};                   ///< name of the test case
    double m_lineStart[2];                      ///< start position of the line to be checked
    double m_lineEnd[2];                        ///< end position of the line to be checked
    std::vector<TestZone> m_safeZones;          ///< safe zones for the test case
    motion::core::job::JobResult m_expRes {};   ///< expected result of the check
    std::uint32_t m_expDetailDiag {};                ///< expected detail diagnosis (only if error)
    std::string m_expSafeZoneName {};           ///< expected safe zone name (only if error)
    bool m_ignoreBasicWorkAreaInCheck {false};  ///< ignore the basic work area in the check?
  };

  /// @brief structure for a test case for checkLinePCSWithSafeZones
  struct TestCaseWithSZ
  {
    const wchar_t* m_name {};                   ///< name of the test case
    double m_lineStart[3];                      ///< start position of the line to be checked (PCS)
    double m_lineEnd[3];                        ///< end position of the line to be checked (PCS)
    std::vector<TestZone> m_safeZones;          ///< safe zones for the test case
    motion::core::job::JobResult m_expRes {};   ///< expected result of the check
    bool m_bwdFail {};                          ///< should backward transformation fail?
    std::size_t m_expRemainSize {};             ///< expected number of remaining segments
    bool m_checkRemainParts {};                 ///< whether to check the remain parts
    std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>> m_expRemainParts; ///< expected remain parts
  };

  /// @brief structure for a test case for checkMoveForBasicWorkArea
  struct TestCaseCheckMoveForBasicWorkArea
  {
    const wchar_t* m_name {};                   ///< name of the test case
    double m_lineStart[3];                      ///< start position of the line to be checked (PCS)
    double m_lineEnd[3];                        ///< end position of the line to be checked (PCS)
    std::vector<TestZone> m_safeZones;          ///< safe zones for the test case (either BasicWorkArea or none)
    motion::core::job::BasicWorkAreaCheck m_expRes {};   ///< expected result of the check
    bool m_bwdFail {};                          ///< should backward transformation fail?
  };

  class TestCmd : public test::MockCmdKin
  {
  public:
    /// @brief constructor
    explicit TestCmd() = default;
    /// @brief destructor
    virtual ~TestCmd() noexcept = default;

    motion::core::job::JobResult runBwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys inCOS = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys outCOS = motion::core::cmd::CoordSys::ACS) final
    {
      outputPos = inputPos;
      if (inCOS != outCOS)
      {
        if ((inCOS != motion::core::cmd::CoordSys::ACS) && (outCOS == motion::core::cmd::CoordSys::ACS))
        {
          outputPos.m_axes[10] = inputPos.m_pose.m_pos[0] * 10.0;
          outputPos.m_axes[11] = inputPos.m_pose.m_pos[1] * 10.0;
          outputPos.m_axes[12] = inputPos.m_pose.m_pos[2] * 10.0;
        }
        if ((inCOS == motion::core::cmd::CoordSys::ACS) && (outCOS != motion::core::cmd::CoordSys::ACS))
        {
          outputPos.m_pose.m_pos[0] = inputPos.m_axes[10] / 10.0;
          outputPos.m_pose.m_pos[1] = inputPos.m_axes[11] / 10.0;
          outputPos.m_pose.m_pos[2] = inputPos.m_axes[12] / 10.0;
        }
      }
      return m_bwdFail ? motion::core::job::JobResult::ERR_MATH : motion::core::job::JobResult::STS_OK;
    }

    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose &inputPos, motion::core::cmd::KinPose &outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) final
    {
      outputPos.m_pose.m_pos[0] = inputPos.m_axes[10] / 10.0;
      outputPos.m_pose.m_pos[1] = inputPos.m_axes[11] / 10.0;
      outputPos.m_pose.m_pos[2] = inputPos.m_axes[12] / 10.0;
      return m_fwdFail ? motion::core::job::JobResult::ERR_MATH : motion::core::job::JobResult::STS_OK;
    }

    /// @brief set if the backward trafo call should fail
    /// @param[in]  doFail   new value
    void setBwdFail(bool doFail) { m_bwdFail = doFail; }

    /// @brief set if the forward trafo call should fail
    /// @param[in]  doFail   new value
    void setFwdFail(bool doFail) { m_fwdFail = doFail; }

  private:
    bool m_bwdFail {};      ///< should the backward trafo fail?
    bool m_fwdFail {};      ///< should the forward trafo fail?
  };

  /// @brief Mockup for the geometry interface
  class TestGeoIF : public test::MockGeometryRead
  {
  public:
    /// @brief Destructor
    virtual ~TestGeoIF() noexcept = default;

    ::motion::core::job::JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& kinPose) const final { kinPose = m_startPose; return m_jobResult; }
    ::motion::core::job::JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& kinPose) const final { kinPose = m_endPose; return m_jobResult; }
    const ::motion::core::cmd::KinPoseInfo getKinPoseInfo() const override
    {
      ::motion::core::cmd::KinPoseInfo res;
      res.m_COS = motion::core::cmd::CoordSys::ACS;
      return res;
    }

    ::motion::core::cmd::KinPose m_startPose;     ///< returned start pose
    ::motion::core::cmd::KinPose m_endPose;       ///< returned end pose
  };

  /// @brief structure for the test enviroment
  struct Testenv
  {
    TestCmd m_cmd;                                                    ///< some dummy command
    test::MockCmdFrame m_frame;                                       ///< some dummy command frame
    motion::core::ICmdPtr m_cmdPtr {&m_cmd};                          ///< JobData for the command
    test::MockKinObject m_obj;                                        ///< some dummy kinematics object
    motion::core::IObjPtr m_objPtr {&m_obj};                          ///< JobData for the kinematics object
    TestGeoIF m_geoIf;                                                ///< simulating geometry interface
    motion::core::IGeometryReadPtr m_geoRead {&m_geoIf};              ///< JobData for the geometry interface
    test::MockAxsCfg m_axsCfg1;                                       ///< some dummy axis configuration
    test::MockAxsCfg m_axsCfg2;                                       ///< some dummy axis configuration
    motion::core::KinAxsCfg m_kinAxsCfg {{&m_axsCfg1, &m_axsCfg2}};   ///< JobData of the kinematics axes
    test::MockJobListRun m_jobList;                                   ///< some dummy JobList
    test::MockJobDataHandler m_jdh;                                   ///< some dummy JobDataHandler
    motion::core::job::JobObjSafeZones m_safeZones;                   ///< the test subject

    /// @brief Constructor to init all the test environment
    /// @param[in]  test        pointer to the test
    /// @param[in]  testCase    the data of the test case
    explicit Testenv(TestJobObjSafeZones* test, const TestCase& testCase);
  };

private: // methods

  /// @brief Test some failing register calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testFails();

  /// @brief Test some misc calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testMisc();

  /// @brief Run a single test case
  /// @param[in] testCase   data of the test case
  /// @return                 S_OK, when the test was successful.
  HRESULT runSingleTestCase(const TestCase& testCase);

  /// @brief Run a single test case using the safe zone interface
  /// @param[in] testCase   data of the test case
  /// @return                 S_OK, when the test was successful.
  HRESULT runSingleTestCaseIF(const TestCase& testCase);

  /// @brief Test the checkLinePCSWithSafeZones method
  /// @return S_OK, when the test was successful.
  HRESULT testCheckLinePCSWithSafeZones();

  /// @brief Test the checkMoveForBasicWorkArea method
  /// @return S_OK, when the test was successful.
  HRESULT testCheckMoveForBasicWorkArea();

private: // data

  static const std::vector<TestCase> s_testCases;     ///< all test cases
  static const TestZone s_safeZone1;                  ///< a test safe zone
  static const TestZone s_safeZone2;                  ///< a test safe zone
  static const TestZone s_safeZone3;                  ///< a test safe zone
  static const TestZone s_exclWorkArea;               ///< a test exclusive work area
  static const TestZone s_inclWorkArea1;              ///< a test inclusive work area
  static const TestZone s_inclWorkArea2;              ///< a test inclusive work area
  static const TestZone s_inclWorkArea3;              ///< a test inclusive work area
  static const TestZone s_errorZone;                  ///< a test zone with invalid zone type
  static const TestZone s_basicWorkArea;              ///< a test basic work area

  static const TestZone s_safeZoneJnt;                ///< a test safe zone, which requires an active joint transformation
  static const TestZone s_exclWorkAreaJnt;            ///< a test exclusive work area, which requires an active joint transformation
  static const TestZone s_inclWorkAreaJnt;            ///< a test inclusive work area, which requires an active joint transformation

  static const std::vector<TestCaseWithSZ> s_testCasesWithSZ; ///< test cases for checkLinePCSWithSafeZones

  static const std::vector<TestCaseCheckMoveForBasicWorkArea> s_testCasesCheckMoveForBasicWorkArea; ///< test cases for checkMoveForBasicWorkArea

};

