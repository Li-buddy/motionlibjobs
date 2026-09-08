#pragma once

// ---------------------------------------------------------------------------
//
/// @file       test_job_obj_kin_jog.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2019
//
// ---------------------------------------------------------------------------
//
/// This header file is part of the motion library and defines the tests for
/// the jog kinematics job object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "geometry/job_obj_kin_jog.h"
#include "motion/jobs/interface/i_safe_zones.h"
#include "motion/math/common/normalizeVector.h"
#include "motion/kinematics/interface/euler_angle.h"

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

/// @brief Test class for the jog kinematics job object.
class TestJobObjKinJog : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjKinJog() = default;
  /// @brief Destructor
  virtual ~TestJobObjKinJog() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.KinJog");
  TEST_DECLARE_DESCRIPTION("Test of jogging kinematics job object");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JD);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_KF);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  /// @brief Mockup for jog command
  class TestCmd : public test::MockCmdKin
  {
  public:
    /// @brief constructor
    explicit TestCmd(motion::core::cmd::kin::KinCmdType type = motion::core::cmd::kin::KinCmdType::KIN_CMD_JOG_ABS) : test::MockCmdKin(type) {}
    /// @brief destructor
    virtual ~TestCmd( ) noexcept = default;

    motion::core::job::JobResult runGeometryJobList( double length ) override {
      for (std::size_t i = 0; i < motion::core::MAX_AXES_PER_KIN; ++i)
      {
        m_geoPos.getRef().m_axes[i] = 0.0;
      }
      for (std::size_t i = 0; i < motion::core::MAX_POS_CRDS; ++i)
      {
        m_geoPos.getRef().m_axes[i + 6] = m_startPos.m_pose.m_pos[i] + length * m_dirNormed.m_axes[i];
      }
      return m_result;
    }

    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override
    {
      outputPos = inputPos;
      outputPos.m_pose.m_pos[0] = outputPos.m_axes[0];
      outputPos.m_pose.m_pos[1] = outputPos.m_axes[1];
      outputPos.m_pose.m_pos[2] = outputPos.m_axes[2];
      return motion::core::job::JobResult::STS_OK;
    }
    motion::core::job::JobResult runBwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override
    {
      outputPos = inputPos;
      outputPos.m_axes[0] = outputPos.m_pose.m_pos[0];
      outputPos.m_axes[1] = outputPos.m_pose.m_pos[1];
      outputPos.m_axes[2] = outputPos.m_pose.m_pos[2];
      motion::core::orientation::Orientation ori;
      ori.initFromQuaternion(inputPos.m_pose.m_ori);
      motion::core::orientation::EulerAngles euler;
      euler.fromOrientation(motion::core::orientation::EulerConvention::XYZ_extrinsic, ori);
      outputPos.m_axes[3] = euler.getR1();
      outputPos.m_axes[4] = euler.getR2();
      outputPos.m_axes[5] = euler.getR3();
      return m_result;
    }


    /// @brief set result of runGeometryJobList()
    /// @param[in] res the result, that should be returned
    void setResult(motion::core::job::JobResult res) { m_result = res; }

    /// @brief set startPos for geometry job list
    /// @param[in] startPos   startPos for geometry job list
    void setStart( const motion::core::cmd::KinPose& startPos ) { m_startPos = startPos; }

    /// @brief set dir for geometry job list
    /// @param[in] dir   direction for geometry job list
    void setDir( const motion::core::cmd::KinPose& dir) { m_dir = dir; motion::core::NormalizeVector::normalizeVector(dir.m_axes, m_dirNormed.m_axes, motion::core::MAX_AXES_PER_KIN, motion::core::STD_EPS); }

    motion::core::KinematicsPos m_geoPos{};                   ///< position output of the geometry job list (for test)

  private:
    motion::core::job::JobResult m_result{ motion::core::job::JobResult::STS_OK};   ///< result that should be returned by runGeometryJobList()
    motion::core::cmd::KinPose m_startPos;                           ///< startPos for geometry job list
    motion::core::cmd::KinPose m_dir;                                ///< dir for geometry job list
    motion::core::cmd::KinPose m_dirNormed;                          ///< normed dir for geometry job list
  };

  class SafeZone : public test::MockISafeZones
  {
  public:
    /// @brief Constructor
    SafeZone() = default;
    /// @brief Destructor
    virtual ~SafeZone() noexcept = default;

    motion::core::job::JobResult checkLinePCS(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd, std::uint32_t& detailCode, std::string& safeZoneName, motion::core::safe_zones::Uncovered& uncovered) final;
    motion::core::job::JobResult checkLinePCSWithSafeZones(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                                           std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>>& remain) final;
    motion::core::job::BasicWorkAreaCheck checkMoveForBasicWorkArea(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd) final;

    /// @brief set some return values
    /// @param[in] xLim           limit for X (when line end X is greater that xLim, it will generate an STS_CHECK_FAILED)
    /// @param[in] detailCode     the detail error code
    /// @param[in] safeZoneName   the safe zone name
    /// @param[in] uncovered      the uncovered part
    void setResults(double xLim, std::uint32_t detailCode, const std::string& safeZoneName, const motion::core::safe_zones::Uncovered& uncovered)
    {
      m_xLim = xLim;
      m_detailCode = detailCode;
      m_safeZoneName = safeZoneName;
      m_uncovered = uncovered;
    }

  private:
    double m_xLim {};                                     ///< limit for X (when line end X is greater that xLim, it will generate an STS_CHECK_FAILED)
    std::uint32_t m_detailCode {};                        ///< the detail error code
    std::string m_safeZoneName {};                        ///< the safe zone name
    motion::core::safe_zones::Uncovered m_uncovered {};   ///< the uncovered part
  };

  /// @brief Mockup for geometry interface read & write
  class MockGeoRW : public test::MockGeometryReadWrite
  {
  public:
    /// @brief Constructor
    MockGeoRW() = default;
    /// @brief Destructor
    virtual ~MockGeoRW() noexcept = default;

    ::motion::core::job::JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& startPos) override
    {
      m_startPos = startPos;
      return m_jobResult;
    }
    ::motion::core::job::JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& endPos) override
    {
      m_endPos = endPos;
      return m_jobResult;
    }

    ::motion::core::job::JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& startPos) const override
    {
      startPos = m_startPos;
      return m_jobResult;
    }
    ::motion::core::job::JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& endPos) const override
    {
      endPos = m_endPos;
      return m_jobResult;
    }

    ::motion::core::job::JobResult getGeoKinPoseFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& kinPose, ::motion::core::job::PathReference) override
    {
      // simple linear interpolation
      auto newPos = m_endPos.m_pose.m_pos * ipoParam + m_startPos.m_pose.m_pos * (1 - ipoParam);
      auto newOri = m_startPos.m_pose.m_ori.slerp(ipoParam, m_endPos.m_pose.m_ori);
      kinPose.m_pose.m_pos = newPos;
      kinPose.m_pose.m_ori = newOri;

      return m_jobResult;
    }


  private: // data
    ::motion::core::cmd::KinPose m_startPos {};
    ::motion::core::cmd::KinPose m_endPos {};
  };


  /// @brief Structure with test data
  struct TestData
  {
    const wchar_t *m_name{};                                                ///< name of the test case
    motion::core::cmd::kin::KinCmdType m_cmdType{};                         ///< command type (continuous or incremental)
    motion::core::cmd::KinPose m_startPose{};                               ///< start pos for test
    std::vector<double> m_jogDir {};                                        ///< jog direction vector
    double m_increment {};                                                  ///< Increment for jogging
    double m_maxIterationLength {};                                         ///< maximum length to iterate
    motion::core::cmd::DynamicLimitsT m_cmdDynamicLimits {};                ///< Commanded dynamic limits
    motion::core::job::JobResult m_geoJobResult{};                          ///< result of any call of the geometry job list
    std::uint32_t m_safeZoneDetail {0};                                     ///< have an active safe zone? (0->no; other->detail error code returned in case of a violation)
    std::string m_safeZoneName {};                                          ///< name of the safe zone (only valid if m_safeZoneDetail != 0)
    motion::core::job::JobResult m_expReturn{};                             ///< expected return code of the preparation call
    std::uint32_t m_expDetailCode{};                                        ///< expected detail error code in case of an error
    motion::core::cmd::KinPose m_expEndPose {};                             ///< calculated end pose
    bool m_valid_singularity = false;                                       ///< validity of the singularity
    double m_singularity_ipo = 0.0;                                         ///< ipo value at which the singularity is
    motion::core::cmd::kin::CmdTargetCOS m_cmdCOS {motion::core::cmd::kin::CmdTargetCOS::PCS};   ///< command target coordinate system
  };

  struct TestDataKinPoseInfo: public TestData
  {
    motion::core::cmd::PosCap m_kinPosInfo {motion::core::cmd::PosCap::POS_3D};    ///< kinematic position info
    motion::core::cmd::OriCap m_kinOriInfo {motion::core::cmd::OriCap::ORI_3D};    ///< kinematic orientation info
  };

  /// @brief Test environment
  struct TestEnv
  {
    motion::core::job::JobObjKinJog m_jobObjKinJog {};      ///< test subject
    test::MockObjManager m_mockObjMgr;                      ///< object manager for axes and kinematics
    test::MockKinObject m_kinObj;                           ///< kinematics object (in which the job commands runs)
    test::MockAxsObject m_axsObj1;                          ///< kinematics axis
    test::MockAxsObject m_axsObj2;                          ///< kinematics axis
    test::MockAxsObject m_axsObj3;                          ///< kinematics axis
    test::MockAxsObject m_axsObjRot;                        ///< kinematics axis

    motion::core::job::JobList m_prepJobList;               ///< preparation job list
    motion::core::job::JobList m_execJobList;               ///< execution job list
    motion::core::job::JobList m_fwdTrafoJobList;           ///< forward trafo job list
    motion::core::job::JobList m_bwdTrafoJobList;           ///< backward trafo job list

    motion::core::job::JobDataHandler m_handler;            ///< job data handler (of the command)
    TestCmd m_cmd;                                          ///< dummy command
    test::MockCmdFrame m_frame {&m_cmd};                    ///< dummy command frame
    MockGeoRW m_geoRW;
    motion::core::IObjPtr m_iObjPtr {&m_kinObj};            ///< JobData: motion object
    motion::core::IGeometryReadWritePtr m_iGeoIfPtr {&m_geoRW};     ///< JobData: geometry interface for start and end position
    motion::core::KinAxsCfg m_axsCfg {{m_axsObj1.getAxsCfg(), m_axsObj2.getAxsCfg(), m_axsObj3.getAxsCfg(), nullptr, nullptr, nullptr, m_axsObj1.getAxsCfg(), m_axsObj2.getAxsCfg(), m_axsObj3.getAxsCfg()}};             ///< JobData: axis configurations
    motion::core::ICmdPtr m_iCmd {&m_cmd};                  ///< JobData: pointer to the command
    motion::core::cmd::kin::KinCmdJogData m_cmdJogData;     ///< JobData: parameters of the Jog command
    motion::core::FirstKinSingularity m_firstKinSingularity {}; ///< JobData: test singularity
    motion::core::ObjKinCfg m_kinCfg {m_kinObj.getKinCfg()};///< JobData: kinematic configuration
    motion::core::cmd::CmdKinPosition m_cmdEndPosACS;       ///< JobData: ACS target position of the cmd
    motion::core::InterpolatedLength m_ipoLengthExec;      ///< JobData: interpolated length from the ipo

    SafeZone m_safeZone;                                    ///< safe zone mockup
    motion::core::ISafeZonesPtr m_safeZonePtr {&m_safeZone};///< JobData: safe zone interface
    motion::core::IgnoreBasicWorkAreaInCheck m_ignoreBasicWorkArea {};          ///< JobData: switch to disable the basic work area check in JobObject SafeZone
    motion::core::IgnoreBasicWorkAreaInExecCheck m_ignoreBasicWorkAreaExec {};  ///< JobData: switch to disable the basic work area check in JobObject SafeZoneExec

    /// @brief Constructor to initialize all data
    TestEnv(TestJobObjKinJog* test, const TestData& testData);
    /// @brief Destructor to cleanup
    virtual ~TestEnv();
  };

private: // data

  static const std::vector<TestData> s_testData;              ///< test data
  static const std::vector<TestDataKinPoseInfo> s_testDataKinPoseInfo;              ///< test data for changing kin pose infos

private: // methods

  /// @brief do some test cases, that result in errors
  /// @return  S_OK, when the test was successful.
  HRESULT doErrorTests( );

  /// @brief do a test, that result works
  /// @param[in]  test   data of the test case
  /// @return  S_OK, when the test was successful.
  HRESULT doGoodTest(const TestData &test);

  /// @brief do a test, that result works, could change kinPoseInfo
  /// @param[in]  test   data of the test case
  /// @return  S_OK, when the test was successful.
  HRESULT doGoodTestKinPoseInfo(const TestDataKinPoseInfo& test);

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief more complex test cases.
  /// @return  S_OK, when the test was successful
  HRESULT complexTests();

  /// @brief Test with an additional, rotational axis
  /// @return S_OK, when the test was successful
  HRESULT additionalRotAxisTest();

};

