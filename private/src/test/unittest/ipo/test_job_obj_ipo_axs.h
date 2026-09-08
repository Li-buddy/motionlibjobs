#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <vector>
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "mockup_pool.h"
//#include "cmd/cmd.h"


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
      class JobObjIpoAxs;
    }
  }
}
namespace test
{
  class MockAxsObject;
}



// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! @class TestJobObjIpoAxs
//! Test for interpolator axis adapter object.
class TestJobObjIpoAxs : public xTST_Test2
{
public:
  //! Destructor
  virtual ~TestJobObjIpoAxs() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.IpoAxs");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjIpoAxs");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_RL);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  //! @brief Init necessary motion system objects on test call.
  //! @return S_OK, when initialization successful. 
  HRESULT doInit();

  //! @brief   main test function
  //! @return  S_OK, when the test was successful
  HRESULT doTest();

  //! @brief Free memory of allocated objects in doInit() test function.
  //! @return S_OK, when deletion successful.
  HRESULT doEnd();

public: //types
  /// @brief test case structure for tests with drive-sls
  struct TestCasesDriveSLS
  {
    const wchar_t* m_name {};     ///< Name of the test case
    double m_velDriveSLS {};      ///< given driveSLS velocity
    motion::core::DriveSafetyOperationMode m_opModeDriveSLS {}; ///< drive safety operation mode
    double m_velCmdMax {};        ///< given velocity limit for cmd
    double velActCmdExp {};       ///< expected act cmd velocity
  };

private: //types
  /// @brief Mockup for IIpo to set the internal IIpoIVAJ
  class TestIIpo : public test::MockIIpo
  {
  public:
    TestIIpo() = default;
    ~TestIIpo() noexcept = default;
    void setActCmdVelocity(double vel) final { m_velCmdAct = vel; };
    double getActCmdVelocity() const final { return m_velCmdAct; };
    void setCmdMaxVelocity(double vel) final { m_velCmdMax = vel; };
    double getCmdMaxVelocity() const final { return m_velCmdMax; };
  private:
    double m_velCmdAct {}, m_velCmdMax {};
  };

private:

  //! @brief Test simple position command
  //! @param[in]   checkOverride   Flag to indicate if current test is with override
  //! @param[in]   negativePos     Flag to indicate if current test uses negative position
  //! @param[in]   useIpoVAJ       Flag to indicate if current test uses IpoVAJ
  //! @return S_OK, if command done and target position reached.
  HRESULT testMoveAxis(bool checkOverride, bool negativePos, bool useIpoVAJ);

  /// @brief Test to check if the dynamic limit helper works
  /// @param[in]  targetPos       target position
  /// @param[in]  dynLim          dynamic limits
  /// @return S_OK, when the test was successful.
  HRESULT testDynamicLimitHelper(double targetPos, motion::core::cmd::DynamicLimitsT dynLim);

  /// @brief calculate the ipo VAJ total time without dynamic limit helper 
  /// @param[in]  targetPos       target position
  /// @param[in]  dynLim          dynamic limits
  /// @param[out] time            total time of ipo VAJ
  /// @return S_OK, when the test was successful.
  HRESULT calculateRefTime(double targetPos, const motion::core::cmd::DynamicLimitsT& dynLim, double& time);


  //! @brief Test MOTION_CMD CmdFrameFlag is set when distance > 0 and NOT set when distance == 0.
  //! @return S_OK, when the test was successful.
  HRESULT testMotionCmdFlag();

  /// @brief Run a single MOTION_CMD flag test case: set up the job object with the given target
  ///        position, call prepare() and verify the flag matches the expectation.
  /// @param[in]  caseName      Human-readable label shown in the log.
  /// @param[in]  cmdPos        Target position written to the command (0 → no motion).
  /// @param[in]  expectedFlag  Expected value of the MOTION_CMD flag after prepare().
  /// @return S_OK when the flag matches \p expectedFlag, E_FAIL otherwise.
  HRESULT runMotionCmdFlagCase(const wchar_t* caseName, double cmdPos, bool expectedFlag);

  /// @brief Run a re-prepare MOTION_CMD flag test: call prepare() twice on the same frame and
  ///        verify that the flag after the second call matches \p expectedAfterSecond.
  ///        This guards against stale flag values when the same command is prepared more than once.
  /// @param[in]  firstPos             Target position for the first prepare() call.
  /// @param[in]  secondPos            Target position for the second prepare() call.
  /// @param[in]  expectedAfterSecond  Expected MOTION_CMD flag value after the second prepare().
  /// @return S_OK when the flag matches \p expectedAfterSecond, E_FAIL otherwise.
  HRESULT runMotionCmdFlagReprepare(double firstPos, double secondPos, bool expectedAfterSecond);

  //! @brief Test some failing register calls.
  //! @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  //! @brief Test for simple things.
  //! @return  S_OK, when the test was successful
  HRESULT simpleTest();

  //! @brief Test reaction of sls velocity and mode
  //! @return S_OK, when the test was successful.
  HRESULT testSLS();

  //! @brief Execute the command, increment the loop counter, record the position and check if target position reached
  //! @param[in]    maxCycles       Maximal cycles to reach the end position
  //! @param[in]    pos             Vector to record the position
  //! @param[in]    vel             Vector to record the velocity
  //! @param[in]    acc             Vector to record the acceleration
  //! @param[in]    targetPos       Target position of the interpolation
  void executeTest(std::uint32_t maxCycles, std::vector<double> &pos, std::vector<double> &vel, std::vector<double> &acc, double targetPos);

  //! @brief Execute the command, increment the loop counter, record the position and check if target position reached.
  //!        Set override to zero while moving, wait for standstill, set it back to 1.0 and continue movement.
  //! @param[in]    maxCycles       Maximal cycles to reach the end position
  //! @param[in]    pos             Vector to record the position
  //! @param[in]    vel             Vector to record the velocity
  //! @param[in]    acc             Vector to record the acceleration
  //! @param[in]    targetPos       Target position of the interpolation
  void executeTestOverride(std::uint32_t maxCycles, std::vector<double> &pos, std::vector<double> &vel, std::vector<double> &acc, double targetPos);

  test::MockAxsObject* m_axsObject = nullptr;                    //!< Pointer to axis object
  motion::core::ipo::JobObjIpoAxs* m_ipoJobObject = nullptr;     //!< Pointer to axis interpolator job object
  motion::core::job::JobList *m_list = nullptr;                  //!< Pointer to job list

  // NamedTypes for job data handler
  const motion::core::IpoAxsPos* m_ipoAxsPos = nullptr;  //!< (OUTPUT) interpolated position
  const motion::core::IpoAxsVel* m_ipoAxsVel = nullptr;  //!< (OUTPUT) interpolated velocity
  const motion::core::IpoAxsAcc* m_ipoAxsAcc = nullptr;  //!< (OUTPUT) interpolated acceleration
  motion::core::TargetIpoDistance m_targetIpoDistance;   //!< (INPUT)  target ipo distance. (D)

  std::vector<double> m_distFromStart;            //!< logging distance from start
  std::vector<double> m_distToTarget;             //!< logging distance to target
  std::vector<double> m_timeFromStart;            //!< logging time from start
  std::vector<double> m_timeToTarget;             //!< logging time to target

  static const std::vector<TestCasesDriveSLS> s_testCasesDriveSLS;    ///< test cases for tests with drive SLS
};

