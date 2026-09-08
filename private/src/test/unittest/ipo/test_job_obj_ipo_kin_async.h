#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include <vector>

#include "motion/jobs/defines/job_data_defs.h"
#include "ipo/job_obj_ipo_kin_async.h"
#include "job/job_list_reentrant.h"
#include "mockup_pool.h"
#include "motion/test/dynamics_helper.h"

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
    }
    namespace ipo
    {
    class JobObjIpoKin;
    }
  }
}

namespace test
{
  class MockKinObject;
  class MockCmdKin;
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjIpoKinAsync
/// Test class for the job object interpolator KinAsync.
class TestJobObjIpoKinAsync : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjIpoKinAsync() = default;
  /// @brief Destructor
  virtual ~TestJobObjIpoKinAsync() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.IpoKinAsync");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjIpoKinAsync");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RL);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types
  static const std::size_t AXS_CNT = 2;                     ///< number of axes
  const std::array<const char*, AXS_CNT> AXS_NAMES {"X", "Y"};      ///< axis names

  /// @brief state type for check of sign toggle
  enum class PosNegToggle
  {
    INIT = 0,   ///< init state
    POS_VALUE,  ///< positive value detected
    NEG_VALUE   ///< toggle to negative value detected
  };

  /// @brief hold the data of a single change of the override
  struct OvrChange
  {
    std::size_t m_cycle {};                                   ///< cycle, when to change the override
    double m_ovrVal {1.0};                                    ///< new override value
  };

  /// @brief sls data
  struct DriveSLSData
  {
    ::motion::core::DriveSafetyOperationMode m_driveSLSOpMode {::motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE};  ///< driveSLSOpMode
    size_t m_setAtTick[2] {};                           ///< set [0] and reset [1] the driveSLSOpMode at this execution ticks
    std::array<bool, AXS_CNT> m_flagAxDriveSLS {};      ///< enable flag for velocity of axis for drive-SLS
    std::array<double, AXS_CNT> m_velAxDriveSLS {};     ///< velocity of axis for drive-SLS
  };

  /// @brief hold the data of a single test case
  struct TestCases
  {
    const wchar_t *m_name;                                    ///< Name of the test case
    double m_startPos[3];                                     ///< start position of the command
    double m_targPos[3];                                      ///< target position of the command
    motion::core::cmd::kin::CmdTargetCOS m_cmdTargetCOS {};   ///< commanded target coordinate system
    bool m_relative {false};                                  ///< is relative target position
    double m_startVel {};                                     ///< path start velocity (-1 means "don't set any")
    std::vector<OvrChange> m_ovrChange;                       ///< override changes
    DriveSLSData m_driveSLSData;                              ///< special data for drive SLS functionality
    motion::core::job::JobResult m_prepRes;                   ///< result of prepare()
    motion::core::job::JobResult m_execRes;                   ///< result of execute()
    bool m_doPlot;                                            ///< plot data
  };

  /// @brief mockup for the command
  class TestCmd : public test::MockCmdKin
  {
  public:
    /// @brief constructor
    TestCmd() = default;
    /// @brief destructor
    virtual ~TestCmd() noexcept = default;

    /// @brief change the command type
    /// @param[in]  cmdType   new command type
    void setCmdType(motion::core::cmd::kin::KinCmdType cmdType) { m_cmdType = cmdType; }

    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos,
                                                    motion::core::cmd::KinPose& outputPos,
                                                    motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS,
                                                    motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override
    {
      outputPos = inputPos;
      if (!m_cnt)
      {
        return m_jobResult;
      }
      else
      {
        m_cnt--;
        return motion::core::job::JobResult::STS_OK;
      }
    }
    //! @brief set result of runBwdTrafoJobList()
    void setResult(motion::core::job::JobResult res, std::uint32_t cnt)
    {
      m_jobResult = res;
      m_cnt = cnt;
    }
  private:
    motion::core::job::JobResult m_jobResult = motion::core::job::JobResult::STS_OK;  ///< result of the mockup methods
    std::uint32_t m_cnt {};                     ///< Counter to control when the m_jobResult should gets active, needed for multible call of runFwdTrafoJobList

  };

  /// @brief hold the test environment
  struct TestEnv
  {
    test::MockObjManager m_objMgr {};                             ///< mock object manager
    test::MockKinObject m_obj {};                                 ///< mock kinematic motion object
    test::MockAxsObject m_axsObj[AXS_CNT] {};                     ///< mock axis object
    TestCmd m_cmd {};                                             ///< mock kinematic command
    test::MockCmdFrame m_frame {};                                ///< mock for the command frame
    motion::core::job::JobList m_prepare {};                      ///< job list prepare
    motion::core::job::JobList m_execute {};                      ///< job list execute
    motion::core::job::JobList m_geometry {};                     ///< job list geometry
    motion::core::job::JobListReentrant m_geometryEx {};          ///< job list geometry for external threads
    test::MockAxsCfg m_axs1;                                      ///< some dummy axis configuration
    test::MockAxsCfg m_axs2;                                      ///< some dummy axis configuration

    motion::core::ipo::JobObjIpoKinAsync m_ipo {};                ///< test class

    motion::core::cmd::CmdKinPosition m_cmdEndPosACS {};          ///< (OUTPUT) absolute ACS target position of the cmd (preparation)
    motion::core::IObjPtr m_iObjPtr {};                           ///< (OUTPUT) Interface of the motion object
    motion::core::ObjKinData m_iKinData{};                        ///< (OUTPUT) job input - kinematics data
    motion::core::ICmdPtr m_iCmd {};                              ///< (OUTPUT) cmd in which this job object runs.
    motion::core::cmd::DynamicLimitsFact m_cmdDynamicLimits {};   ///< (OUTPUT) commanded motion limits as factors
    motion::core::KinStartPos m_cmdStartPosACS {};                ///< (OUTPUT) start position of the command (copied from the previous command) in ACS
    motion::core::cmd::CmdKinPosition m_cmdKinPosition {};        ///< (OUTPUT) commanded target position of the command (in some coordinate system)
    motion::core::KinCmdTargetCOS m_cmdTargetCOS {};              ///< (OUTPUT) commanded target coordinate system
    motion::core::KinAxsCfg m_kinAxsCfg {};                       ///< (OUTPUT) pointers to the axis configurations
    motion::core::GeometryInputLength m_wayLength {};             ///< (OUTPUT) interpolated length as input parameter of the geometry JobList
    motion::core::RequestedPathVelStart m_pathStartVel {};        ///< (OUTPUT) requested path start velocity

    const motion::core::KinematicsPos* m_ipoPos {};               ///< (INPUT) the interpolated kinematics position in ACS (execution)
    const motion::core::InterpolatedLength* m_ipoLength {};       ///< (INPUT) the interpolated length (execution)
    const motion::core::InterpolatedTime* m_ipoTime {};           ///< (INPUT) the interpolated time (execution)
    const motion::core::IpoKinVel* m_ipoKinVel {};                ///< (INPUT) interpolated velocity (execution)
    const motion::core::IpoKinAcc* m_ipoKinAcc {};                ///< (INPUT) interpolated acceleration (execution)
    const motion::core::IpoKinJrk* m_ipoKinJrk {};                ///< (INPUT) interpolated jerk (execution)
    motion::core::SafeZoneLines m_safeZoneLines {};               ///< (INPUT/OUTPUT) safe zone lines (new lines will be added)

    motion::core::job::JobListContext m_context;                  ///< context of the reentrant geometry JobList
    motion::core::KinematicsPos m_ctxOut;                         ///< output part of the context of the reentrant geometry JobList

    std::vector<double> m_pos[3];                                 ///< result of the execution: position values
    std::vector<double> m_way;                                    ///< result of the execution: interpolated length
    std::vector<double> m_time;                                   ///< result of the execution: interpolated time
    std::vector<double> m_vel;                                    ///< result of the execution: velocity
    std::vector<double> m_acc;                                    ///< result of the execution: acceleration
    std::vector<double> m_jrk;                                    ///< result of the execution: jerk
    std::vector<double> m_distFromStart;                          ///< result of the execution: distance from start
    std::vector<double> m_distToTarget;                           ///< result of the execution: distance to target
    std::vector<double> m_timeFromStart;                          ///< result of the execution: time from start
    std::vector<double> m_timeToTarget;                           ///< result of the execution: time to target

    /// @brief Constructor
    /// @param[in] base   pointer to the test
    /// @param[in] test   data of the test case
    TestEnv(TestJobObjIpoKinAsync* base, const TestCases& test);

    /// @brief Destructor.
    virtual ~TestEnv();

    /// @brief read the cyclic data of the JobObject into internal vectors
    void readTestData();
  };

  /// @brief Test interpolator, that returns an error
  class TestIpo : public motion::core::ipo::IIpoKinAsync
  {
  public:
    //! @brief Constructor.
    TestIpo() = default;
    //! @brief Destructor.
    virtual ~TestIpo() noexcept = default;

    std::vector<double> getAxsFinishTimes() const final { return {1, 2}; }
    motion::core::ipo::IpoResult execute(const double /*currentTime*/, double* /*position*/, double* /*velocity*/, double* /*acceleration*/, double* /*jerk*/) final { return motion::core::ipo::IpoResult::ERR_EXCEEDED_VEL_LIMIT; }


    IIpo* createNew() const final { return nullptr; }
    motion::core::ipo::IpoResult prepare() final { return motion::core::ipo::IpoResult::STS_OK; }
    double getTotalTime() const final { return 2.0; }
    double getTotalWay() const final { return 2.0; }
    motion::core::ipo::IpoResult init(const double* /*startPos*/, const double* /*targPos*/, motion::core::cfg::IAxsCfg* const* /*axsCfg*/, const motion::core::cmd::DynamicLimitsT& /*dynFact*/, motion::core::dia::IDia* /*diag*/, double /*cycleTime*/) final { return motion::core::ipo::IpoResult::STS_OK; }
    motion::core::ipo::IpoResult replan(const double* /*ipoPos*/, double /*velFactor*/, double /*accFactor*/, const std::array<double, motion::core::MAX_AXES_PER_KIN>& velAxDriveSLS, const std::array<bool, motion::core::MAX_AXES_PER_KIN>& flagAxDriveSLS, motion::core::DriveSafetyOperationMode safeOpMode) final
    {
      m_velAxDriveSLS = velAxDriveSLS;
      m_flagAxDriveSLS = flagAxDriveSLS;
      m_safeOpMode = safeOpMode;
      return motion::core::ipo::IpoResult::STS_OK;
    }
    void updatePos(double* /*ipoPos*/) final {}
    std::vector<motion::core::cmd::KinPose> getAxsFinishPositionsConstVel() const final { return {}; }
    motion::core::ipo::IpoResult setPathStartVel(double /*pathStartVel*/) final { return motion::core::ipo::IpoResult::STS_OK; }
    void getDriveSLSData(std::array<double, motion::core::MAX_AXES_PER_KIN>& velAxDriveSLS, std::array<bool, motion::core::MAX_AXES_PER_KIN>& flagAxDriveSLS, motion::core::DriveSafetyOperationMode& safeOpMode)
    {
      velAxDriveSLS = m_velAxDriveSLS;
      flagAxDriveSLS = m_flagAxDriveSLS;
      safeOpMode = m_safeOpMode;
    }

    void setActCmdVelocity(double vel) final { m_velCmdAct = vel; };
    double getActCmdVelocity() const final { return m_velCmdAct; };
    void setCmdMaxVelocity(double vel) final { m_velCmdMax = vel; };
    double getCmdMaxVelocity() const final {return m_velCmdMax;};
  private:
    std::array<double, motion::core::MAX_AXES_PER_KIN> m_velAxDriveSLS {};
    std::array<bool, motion::core::MAX_AXES_PER_KIN> m_flagAxDriveSLS {};
    motion::core::DriveSafetyOperationMode m_safeOpMode {};
    double m_velCmdAct {}; ///< command actual velocity
    double m_velCmdMax {}; ///< command max velocity
  };

private: // method

  /// @brief Test of different error cases.
  /// @return S_OK, when the test was successful.
  HRESULT testErrorHandling();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for simple things in the ipoAsync.
  /// @return  S_OK, when the test was successful
  HRESULT ipoAsyncTest();

  /// @brief Run a test for dynamic limit helper.
  /// @param[in]  test   data of the test case
  /// @return  S_OK, when the test was successful
  HRESULT testDynamicLimitHelper(const TestCases& test);

  /// @brief calculate the ipo VAJ total time without dynamic limit helper 
  /// @param[in]  targetPos       target position
  /// @param[in]  dynLim          dynamic limits
  /// @param[out] time            total time of ipo VAJ
  /// @return S_OK, when the test was successful.
  HRESULT calculateRefTime(double targetPos, const motion::core::cmd::DynamicLimitsT& dynLim, double& time);

  /// @brief Run a single test case.
  /// @param[in]  test   data of the test case
  /// @return  S_OK, when the test was successful
  HRESULT testSingle(const TestCases& test);

  /// @brief Check the motion of a test case, that moves only coordinates without assigned axes
  /// @param[in]  test   data of the test case
  /// @param[in]  env    the test environment
  /// @return  S_OK, when the test was successful
  HRESULT checkNonRealAxesMotion(const TestCases& test, const TestEnv& env);

  /// @brief Check the motion of a test case, that moves all kind of axes
  /// @param[in]  test   data of the test case
  /// @param[in]  env    the test environment
  /// @return  S_OK, when the test was successful
  HRESULT checkRealAxesMotion(const TestCases& test, const TestEnv& env, test::DynamicsHelper& hlp);

  /// @brief Test for usage of the geometry JobList (non-synchronous calls with different way)
  /// @return  S_OK, when the test was successful
  HRESULT geometryJobListTest();

  //! @brief Test for Fwd trafo diagnosis
  //! @return S_OK, when successful.
  HRESULT testFwdTrafoDiagnosis();

  /// @brief Test reaction of sls velocity and mode
  /// @return S_OK, when the test was successful.
  HRESULT testSLS();

private: // data

  static const std::vector<TestCases> s_testCases;          ///< test cases
  static const TestCases s_testCaseNoMotion;                ///< special test case with startPos==endPos
  static const std::vector<TestCases> s_dynLimTestCases;    ///< test cases for dynamic limit helper
};
