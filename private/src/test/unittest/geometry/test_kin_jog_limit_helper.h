#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "geometry/kin_jog_limit_helper.h"
#include "motion/base/defines/motionsystem_defs_celix.h"
#include "mockup_pool.h"

// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------

/// @brief Test class for KinJogLimitHelper.
class TestKinJogLimitHelper : public xTST_Test2
{
public:
  /// @brief Destructor
  virtual ~TestKinJogLimitHelper() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.KinJog.LimitHelper");
  TEST_DECLARE_DESCRIPTION("Test of KinJogLimitHelper");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_LK);

  /// @brief main test, calls sub-test functions.
  /// @return S_OK, when the test was successful.
  HRESULT doTest() override;

private: // types

  class TestKinCmd : public test::MockCmdKin
  {
  public:
    virtual ~TestKinCmd() noexcept = default;
    motion::core::job::JobResult runBwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override
    {
      outputPos = inputPos;
      outputPos.m_axes[0] = inputPos.m_pose.m_pos.x();
      outputPos.m_axes[1] = inputPos.m_pose.m_pos.y();
      outputPos.m_axes[2] = inputPos.m_pose.m_pos.z();
      return m_bwdFail ? motion::core::job::JobResult::ERR_MATH : inputPos.m_pose.m_pos.x() >= m_xLimit ? motion::core::job::JobResult::ERR_TRAFO_UNREACHABLE : motion::core::job::JobResult::STS_OK;
    }
    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override
    {
      outputPos = inputPos;
      outputPos.m_pose.m_pos[0] = inputPos.m_axes[0];
      outputPos.m_pose.m_pos[1] = inputPos.m_axes[1];
      outputPos.m_pose.m_pos[2] = inputPos.m_axes[2];
      return m_fwdFail ? motion::core::job::JobResult::ERR_MATH : inputPos.m_axes[0] >= m_xLimit ? motion::core::job::JobResult::ERR_TRAFO_UNREACHABLE : motion::core::job::JobResult::STS_OK;
    }

    /// @brief set if the backward trafo call should fail
    /// @param[in]  doFail   new value
    void setBwdFail(bool doFail)
    {
      m_bwdFail = doFail;
    }

    /// @brief set if the forward trafo call should fail
    /// @param[in]  doFail   new value
    void setFwdFail(bool doFail)
    {
      m_fwdFail = doFail;
    }

  private:
    bool m_bwdFail {};      ///< should the backward trafo fail?
    bool m_fwdFail {};      ///< should the forward trafo fail?

    double m_xLimit {1};    ///< limit of X coordinate == 1m
  };

  /// @brief structure for input data of the KinJogLimitHelper
  struct TestInput
  {
    motion::core::cmd::KinPose m_startPose {};          ///< start position
    bool m_isAxisJog {};                                ///< is it axis jog
    std::vector<std::uint8_t> m_iterPos;                ///< indexes of relevant positions axes
    std::vector<std::uint8_t> m_iterAxes;               ///< indexes of relevant additional axes
    std::vector<std::uint8_t> m_iterOri;                ///< indexes of relevant orientation axes
    double m_initialIncrement {};                       ///< initial increment of the command data
    double m_factorOriPartOfJogDir {};                  ///< factor of ori part regarding to the cmdDir
    double m_rotToLinFactor {};                         ///< factor to convert a rotational way into a translatorical way
    bool m_oriPartInDir {};                             ///< true, if dir contains an ori part
    double m_normedDir[motion::core::MAX_AXES_PER_KIN] {}; ///< normed direction vector
  };

  /// @brief structure for a single test case
  struct TestCase
  {
    const wchar_t* m_name {};                          ///< name of the test case
    TestInput m_input {};                              ///< input data for the KinJogLimitHelper
    std::vector<test::TestZone> m_safeZones;           ///< safe zones for the test case
    double m_axsCfg[2] {};                             ///< axes configuration
    bool m_forceTrafoError {};                         ///< should the test force a transformation error?
    std::uint32_t m_expRootCause {};                   ///< expected root cause index
    motion::core::job::JobResult m_expResult {};       ///< expected result
    double m_endPos[2] {};                             ///< expected end position (only for successful cases)
  };

  class MySafeZones : public test::MockISafeZones
  {
  public:
    virtual ~MySafeZones() noexcept = default;

    motion::core::job::BasicWorkAreaCheck checkMoveForBasicWorkArea(const motion::core::cmd::PositionT& lineStart,
                                                                    const motion::core::cmd::PositionT& lineEnd) override
    {
      auto it = std::find_if(m_safeZones.begin(), m_safeZones.end(), [] (const test::TestZone& zone) { return zone.m_type == motion::core::cmd::OptionSafeZoneType::BASIC_WORK_AREA; });
      if (it == m_safeZones.end())
      {
        return motion::core::job::BasicWorkAreaCheck::OK_COMPLETELY_INSIDE;
      }

      // only check for X coordinate
      if (lineStart[0] >= it->m_min[0] && lineStart[0] <= it->m_max[0] &&
          lineEnd[0] >= it->m_min[0] && lineEnd[0] <= it->m_max[0])
      {
        return motion::core::job::BasicWorkAreaCheck::OK_COMPLETELY_INSIDE;
      }

      if (lineStart[0] < it->m_min[0] && lineEnd[0] < it->m_min[0])
      {
        // line start and end are smaller than basic work area
        return lineStart[0] <= lineEnd[0] ? motion::core::job::BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO : motion::core::job::BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY;
      }

      if (lineStart[0] > it->m_max[0] && lineEnd[0] > it->m_max[0])
      {
        // line start and end are greater than basic work area
        return lineStart[0] >= lineEnd[0] ? motion::core::job::BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO : motion::core::job::BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY;
      }

      // one is inside and the other outside
      return lineEnd[0] >= it->m_min[0] && lineEnd[0] <= it->m_max[0] ? motion::core::job::BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO : motion::core::job::BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY;
    }
  };

  /// @brief structure for the test environment
  struct Testenv
  {
    test::MockJobDataHandler m_jdh;                             ///< some dummy JobDataHandler
    TestKinCmd m_cmd;                                           ///< some dummy command
    test::MockKinObject m_obj;                                  ///< some dummy kinematics object
    test::MockGeometryRead m_geoIf;                             ///< geometry interface for jog path
    MySafeZones m_safeZones;                                    ///< safe zones interface
    test::MockAxsCfg m_axsCfg[motion::core::MAX_AXES_PER_KIN];  ///< axes configuration

    test::MockCmdFrame m_frame;                                 ///< some dummy command frame
    motion::core::KinAxsCfg m_kinAxsCfg;                        ///< JobData of the kinematics axes
    
    motion::core::job::KinJogLimitHelper m_limitHelper;         ///< the test subject

    /// @brief Constructor to init all the test environment
    /// @param[in]  test        pointer to the test
    /// @param[in]  testCase    the data of the test case
    explicit Testenv(TestKinJogLimitHelper* test, const TestCase& testCase);
  };

private: // methods
  /// @brief Test basic functionality of the KinJogLimitHelper
  /// @return S_OK, when the test was successful.
  HRESULT testBasic();

  /// @brief Test error cases
  /// @return S_OK, when the test was successful.
  HRESULT testErrors();

  /// @brief Run a single test case
  /// @param[in] testCase   data of the test case
  /// @return S_OK, when the test was successful.
  HRESULT runSingleTestCase(const TestCase& testCase);

private: // data
  static const test::TestZone s_basicWorkAreaGoodStayInside;    ///< Test basic work area (start position is inside the basic work area and motion stays inside)
  static const test::TestZone s_basicWorkAreaGoodGoOutside;     ///< Test basic work area (start position is inside the basic work area and motion goes outside)
  static const test::TestZone s_basicWorkAreaBadGoInside;       ///< Test basic work area (start position is outside the basic work area and motion goes inside)
  static const test::TestZone s_basicWorkAreaBadGoOutside;      ///< Test basic work area (start position is outside the basic work area and motion goes outside)
  static const test::TestZone s_safeZone;         ///< Test safe zone
  static const TestInput s_axisJogInput;          ///< Standard input for axis jogging
  static const TestInput s_axisJogInput2;         ///< Standard input for axis jogging set 2
  static const TestInput s_pcsJogInput;           ///< Standard input for PCS jogging
  static const TestInput s_pcsJogInput4;          ///< Standard input for PCS jogging set4
  static const std::vector<TestCase> s_testCases; ///< all test cases
};
