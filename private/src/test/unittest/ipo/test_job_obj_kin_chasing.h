#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include <vector>

#include "motion/jobs/defines/job_data_defs.h"
#include "misc/job_obj_kin_chasing.h"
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
      class JobList;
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
/// @class TestJobObjKinChasing
/// Test class for the job object chasing interpolator for kinematics.
class TestJobObjKinChasing : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjKinChasing() = default;
  /// @brief Destructor
  virtual ~TestJobObjKinChasing() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.KinChasing");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjKinChasing");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RL);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  static const std::size_t AXS_CNT = 2;                     ///< number of axes
  const std::array<const char*, AXS_CNT> AXS_NAMES {"X", "Y"};      ///< axis names

  /// @brief hold the data of a single change of the override
  struct OvrChange
  {
    std::size_t m_cycle {};                                   ///< cycle, when to change the override
    double m_ovrVal {1.0};                                    ///< new override value
  };

  /// @brief hold the data of a single test case
  struct TestCases
  {
    const wchar_t *m_name {};                                 ///< Name of the test case
    double m_startPos[AXS_CNT] {};                            ///< start position of the master
    double m_targPos[AXS_CNT] {};                             ///< target position of the master
    motion::core::cmd::DynamicLimitsT m_masterLim {};          ///< dynamic limits of the master
    std::array<motion::core::cfg::AxsLimT, AXS_CNT> m_axsLim {}; ///< axis limits
    motion::core::ipo::TrajectoryParam m_slaveStart[AXS_CNT] {}; ///< slave start state (pos, vel, acc, jrk)
    std::vector<OvrChange> m_ovrChange;                       ///< override changes
    bool m_doPlot {};                                         ///< plot data

    /// @brief get the way of the master
    /// @return the way of the master
    double getTotalWayMaster() const;
  };

  /// @brief test case structure for tests with drive-sls
  struct TestCasesDriveSLS
  {
    const wchar_t* m_name {};                   ///< Name of the test case
    std::vector<double> m_velDriveSLS {};       ///< given driveSLS velocity
    std::vector<bool> m_flagVelDriveSLS {};     ///< given enable flag for driveSLS velocity
    motion::core::DriveSafetyOperationMode m_opModeDriveSLS {}; ///< drive safety operation mode
    double m_velCmdMax {};        ///< given velocity limit for cmd
    std::vector<double> velActCmdExp {};       ///< expected act cmd velocity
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
    test::MockAxsCfg m_axs[AXS_CNT];                              ///< some dummy axis configuration

    std::unique_ptr<motion::core::ipo::IIpo> m_ipoMaster {};      ///< master interpolator
    motion::core::ipo::JobObjKinChasing m_ipo {};                 ///< test class

    motion::core::IpoKinPos m_masterPos {};                       ///< (OUTPUT) the master position
    motion::core::IObjPtr m_iObjPtr {};                           ///< (OUTPUT) Interface of the motion object
    motion::core::ObjKinData m_iKinData{};                        ///< (OUTPUT) job input - kinematics data
    motion::core::ICmdPtr m_iCmd {};                              ///< (OUTPUT) cmd in which this job object runs.
    motion::core::KinAxsCfg m_kinAxsCfg {};                       ///< (OUTPUT) pointers to the axis configurations
    motion::core::cmd::CmdKinPosition m_cmdEndPosACS {};          ///< (OUTPUT) absolute ACS target position of the cmd

    const motion::core::IpoKinPos* m_slavePos {};                 ///< (INPUT) result of the calculation (slave position)
    motion::core::SafeZoneLines m_safeZoneLines {};               ///< (INPUT/OUTPUT) safe zone lines (new lines will be added)

    std::vector<double> m_mPos[AXS_CNT];                          ///< result of the execution: master position values
    std::vector<double> m_pos[AXS_CNT];                           ///< result of the execution: position values
    motion::core::ipo::TrajectoryParam m_masterCur {};            ///< the currently calculated data of the master
    double m_masterWayDone {};                                    ///< way the master has done before replanning because of override change
    double m_masterTimeDone {};                                   ///< time the master has done before replanning because of override change

    /// @brief Constructor
    /// @param[in] base   pointer to the test
    /// @param[in] test   data of the test case
    TestEnv(TestJobObjKinChasing* base, const TestCases& test);

    virtual ~TestEnv();

    /// @brief read the cyclic data of the JobObject into internal vectors
    void readTestData();
  };

  /// @brief Mockup for IIpo to set the IChasingIpo
  class TestIIpo : public test::MockIChasingIpo 
  {
  public:
    ~TestIIpo() noexcept = default;
    void setActCmdVelocity(double vel) final
    {
      m_velCmdAct = vel;
    };
    double getActCmdVelocity() const final
    {
      return m_velCmdAct;
    };
    void setCmdMaxVelocity(double vel) final
    {
      m_velCmdMax = vel;
    };
    double getCmdMaxVelocity() const final
    {
      return m_velCmdMax;
    };
  private:
    double m_velCmdAct {}; ///< command actual velocity
    double m_velCmdMax {}; ///< command max velocity
  };

private: // method

  /// @brief Test of different error cases.
  /// @return S_OK, when the test was successful.
  HRESULT testErrorHandling();

  //! @brief Test for Fwd trafo diagnosis
  //! @return S_OK, when successful.
  HRESULT testFwdTrafoDiagnosis();

  /// @brief Run a single test case.
  /// @param[in]  test   data of the test case
  /// @return  S_OK, when the test was successful
  HRESULT testSingle(const TestCases& test);

  /// @brief interpolate a single step of the master
  /// @param[in]      test          data of the test case
  /// @param[in]      env           the test environment
  /// @param[in]      hlp           the dynamics helper
  /// @return  S_OK, when successful
  HRESULT checkAxesMotion(const TestCases& test, TestEnv& env, test::DynamicsHelper& hlp);

  /// @brief interpolate a single step of the master
  /// @param[in]      test          data of the test case
  /// @param[in]      env           the test environment
  /// @param[in,out]  timeStamp     the current time stamp, that is increased in the method
  /// @param[out]     newPos        the new master position
  /// @return  S_OK, when successful
  HRESULT interpolateMaster(const TestCases& test, TestEnv& env, double& timeStamp, double newPos[]);

  /// @brief set a new override value for the master
  /// @param[in]      test          data of the test case
  /// @param[in]      env           the test environment
  /// @param[in]      timeStamp     the current time stamp
  /// @param[in]      newPos        the new override value
  /// @return  S_OK, when successful
  HRESULT setMasterOverride(const TestCases& test, TestEnv& env, double timeStamp, double newOvr);

  /// @brief Test reaction of sls velocity and mode
  /// @return S_OK, when the test was successful.
  HRESULT testSLS();

private: // data

  static const std::vector<TestCases> s_testCases;          ///< test cases
  static const std::vector<TestCasesDriveSLS> s_testCasesDriveSLS;   ///< test cases for tests with drive SLS
};
