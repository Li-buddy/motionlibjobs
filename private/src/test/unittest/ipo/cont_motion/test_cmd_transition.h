#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include <memory>
#include <set>
#include <vector>

#include "ipo/cont_motion/cmd_transition.h"
#include "motion/jobs/interface/i_job_obj_cont_motion.h"
#include "ipo/ivaj/raw_ipo_ivaj_defs.h"

#include "mockup_pool.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

const double START_VEL_INIT = 123.456;              ///< initial value of the start velocity of the second command

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------
typedef std::function<::motion::core::job::JobResult(double way, ::motion::core::cmd::KinPose& kinPos, ::motion::core::math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& poseMCS)> GeoFunctTest;

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestCmdTransition
/// Test class for the part of the job object JobObjContMotion, that determines the command transition limits.
class TestCmdTransition : public xTST_Test2
{
public:
  /// @brief Constructor
  TestCmdTransition() = default;
  /// @brief Destructor
  virtual ~TestCmdTransition() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.ContinuousMotion.CmdTransition");
  TEST_DECLARE_DESCRIPTION("Test of the part of job object JobObjContMotion, that determines the command transition limits.");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JUK);


  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  /// @brief description of a command, that the look ahead delivers before the real next moving command
  struct SkipCmdData
  {
    bool m_suspended {false};   ///< command is suspended
    bool m_zeroWay {false};     ///< command has zero way
    bool m_movement {true};     ///< command contains a movement
    bool m_isKinCmd {true};     ///< command is a kinematic command
  };

  /// @brief structure of test case data
  struct TestCase
  {
    const wchar_t* m_name {};                     ///< name of the test
    double m_myWay {0.0};                         ///< total way of the own command
    double m_nextWay {0.0};                       ///< total way of the next command
    bool m_haveLH {};                             ///< does the own command have a look ahead object?
    bool m_haveJobObj {};                         ///< does the next command have a job object JobObjContMotion?
    motion::core::job::JobResult m_lhRes {};      ///< result of the second look ahead call
    motion::core::job::JobResult m_expReturn {};  ///< expected return code (when not STS_LOOKAHEAD_REQUIRED is returned)
    GeoFunctTest m_myGeoFct {};                   ///< geometry function of the own command
    GeoFunctTest m_nextGeoFct {};                 ///< geometry function of the next command
    std::vector<double> m_accReserve {};          ///< axis acc reserve
    std::vector<double> m_jrkReserve {};          ///< axis jrk reserve 
    double m_expEndVel {0.0};                     ///< expected end transition velocity
    double m_expStartVel {0.0};                   ///< expected start transition velocity of the next command
    bool m_suppressRawIpo {false};                ///< suppress raw ipo flag 
    std::vector<SkipCmdData> m_skipCmds {};       ///< commands, that the look ahead delivers before the real next command
    bool m_newestCmdNull {false};                 ///< getNewestCmd() of the look ahead always returns nullptr
  };

  // forward declaration
  struct TestEnv;

  /// @brief LookAhead mockup that simulates some look ahead calls
  class TestJobObject : public motion::core::job::IJobObjContMotion
  {
  public:
    /// @brief Constructor
    /// @param[in]  velDest   put the start velocity here
    explicit TestJobObject(double& velDest) : m_velDest(velDest) {};

    /// @brief destructor
    virtual ~TestJobObject() noexcept = default;

    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler* /*handler*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler* /*handler*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult setJobData(const motion::core::IContainer* /*jobData*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult checkParameter(const motion::core::IContainer* /*optValues*/, motion::core::dia::IDia* /*diagnosis*/) const final { return motion::core::job::JobResult::STS_OK; }
    std::string getJobString() const final { return ""; }
    IAmCreatable* createNew() const final { return nullptr; }
    IDType getID() const final { return ""; }

    void setCmdStartTransitionVel(double vel) final { m_velDest = vel; }
    bool copyToInsertCmd() const final { return false;}

  private:
    double& m_velDest;    ///< destination for writing the start velocity
  };

  /// @brief LookAhead mockup that simulates some look ahead calls
  class TestLookAhead : public test::MockLookAhead
  {
  public:
    /// @brief constructor
    /// @param[in]  test       pointer to the test
    /// @param[in]  testEnv    data of the test enviroment
    /// @param[in]  testCase   data of the test case
    TestLookAhead(TestCmdTransition* test, TestEnv& testEnv, const TestCase& testCase): m_test(test), m_testEnv(testEnv), m_testCase(testCase) {}
    /// @brief destructor
    virtual ~TestLookAhead() noexcept = default;

    ::motion::core::job::JobResult requireAndGetNextData(::motion::core::job::IJobDataHandler*& jdh, ::motion::core::cmd::ICmd* /*startCmd = nullptr*/) final;
    ::motion::core::cmd::ICmd* getNewestCmd() const final;

  private:
    TestCmdTransition* m_test {};              ///< pointer to the test (for log output)
    TestEnv& m_testEnv;                        ///< the data of the test environment
    const TestCase& m_testCase;                ///< the data of the test case
    bool m_didLookAhead {false};               ///< we want to see one successful look ahead
    std::size_t m_cmdIdx {0};                  ///< index of the next command to deliver (first the skipped ones, then the next command)
    ::motion::core::cmd::ICmd* m_newestCmd {}; ///< the command, that was delivered with the last call of requireAndGetNextData()
  };

  /// @brief small class for objects
  class TestObj : public test::MockObject
  {
  public:
    /// @brief constructor
    /// @param[in]  test       pointer to the test
    /// @param[in]  testEnv    data of the test enviroment
    /// @param[in]  testCase   data of the test case
    TestObj(TestCmdTransition* test, TestEnv& testEnv, const TestCase& testCase): m_lh(test, testEnv, testCase), m_testCase(testCase) {}

    /// @brief Destructor
    virtual ~TestObj() noexcept = default;

    motion::core::job::ILookAhead* getLookAhead() final { return m_testCase.m_haveLH ? &m_lh : nullptr; }

  private:
    TestLookAhead m_lh;                       ///< to prepare list of the look ahead
    const TestCase& m_testCase;               ///< the data of the test case
  };

  /// @brief JobList mockup that calls the single Job of the job object
  class TestJobList : public test::MockJobList
  {
  public:
    /// @brief destructor
    virtual ~TestJobList() noexcept = default;

    motion::core::job::JobResult addJob(JobMemberPtr job, const char* /*name*/, motion::core::job::SectionID /*sectionID*/) final { m_job = job; return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult runAllJobs() override { return m_job(); }

  private:
    JobMemberPtr m_job;   ///< the job of the JobObject
  };

  /// @brief structure of common test data for a single "command"
  class TestCmd : public test::MockCmdKin
  {
  public:
    /// @brief constructor
    /// @param[in]  testEnv       data of the test enviroment
    /// @param[in]  testCase      data of the test case
    /// @param[in]  geoPosDest    destination of running the geometry job list
    /// @param[in]  geoFct     geometry function of the command
    TestCmd(TestEnv& testEnv, const TestCase& testCase, ::motion::core::cmd::KinPose& geoPosDest, motion::core::job::GeoFunct geoFct):
      test::MockCmdKin(), m_testEnv(testEnv), m_testCase(testCase), m_geoPosDest(geoPosDest), m_geoFct(geoFct) {}

    /// @brief destructor
    virtual ~TestCmd() noexcept = default;

    motion::core::job::IJobObject *getJobObject( motion::core::IAmCreatable::IDType /*jobObjectId*/) const override { return m_testCase.m_haveJobObj ? &m_testEnv.m_nextJobObj : nullptr; }
    motion::core::job::JobResult runGeometryJobList(double length) final;

    motion::core::cmd::kin::IKinCmd *toIKinCmd() override { return m_isKinCmd ? test::MockCmdKin::toIKinCmd() : nullptr; }
    const motion::core::cmd::kin::IKinCmd *toIKinCmd() const override { return m_isKinCmd ? test::MockCmdKin::toIKinCmd() : nullptr; }

    /// @brief  let the command look like a non kinematic command
    void setIsKinCmd(bool isKinCmd) { m_isKinCmd = isKinCmd; }

  private:
    TestEnv& m_testEnv;                         ///< the data of the test environment
    const TestCase& m_testCase;                 ///< the data of the test case
    ::motion::core::cmd::KinPose& m_geoPosDest; ///< destination of running the geometry job list
    motion::core::job::GeoFunct m_geoFct {};    ///< geometry function
    bool m_isKinCmd {true};                     ///< is this command a kinematic command?
  };

  /// @brief   class TestMockPathGeometry with overload method for setGeoPathLength and getGeoPathLength
  ///          read and write m_pathLength
  class TestMockGeometryRead : public test::MockGeometryRead
  {
  public:
    /// @brief constructor
    TestMockGeometryRead() = default;
    /// @brief destructor
    virtual ~TestMockGeometryRead() noexcept = default;

    virtual ::motion::core::job::JobResult getGeoIpoLength(double& pathLength) override { pathLength = m_pathLength; return motion::core::job::JobResult::STS_OK; }

    void setMockPathLength(double newLength) { m_pathLength = newLength; }

    virtual ::motion::core::job::JobResult getGeoDerivFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, ::motion::core::job::PathReference ref = ::motion::core::job::PathReference::PATH_START)
    {
      std::optional<::motion::core::cmd::PoseT> poseMCS;
      if (ref == ::motion::core::job::PathReference::PATH_END) {ipoParam = m_pathLength-ipoParam;}
      m_geoFct(ipoParam, deriv, order, poseMCS);
      return m_jobResult;
    }

    void setMockGeoFunc(GeoFunctTest geoFunc) { m_geoFct = geoFunc; }

  private:

    double m_pathLength {}; ///< total path length
    GeoFunctTest m_geoFct {}; ///< geometry function with first derivative information
  };

  /// @brief structure of common test data for a single "command"
  struct TestDataCmd
  {
    motion::core::KinematicsPos m_geoPos;   ///< output of the geometry job list of the command
    TestCmd m_cmd;                          ///< the command itself
    motion::core::ICmdPtr m_cmdPtr;         ///< JobData for the command
    test::MockJobDataHandler m_jdh;         ///< the JobDataHandler
    TestMockGeometryRead m_pathGeo;         ///< mockup for path geometry
    test::MockCmdFrame m_frame;             ///< mockup for command frame

    motion::core::IGeometryReadPtr m_iGeoReadPtr;  ///< pointer to interface of geometry reader

    /// @brief constructor
    /// @param[in]  testEnv    data of the test enviroment
    /// @param[in]  testCase   data of the test case
    /// @param[in]  totalWay   total way of the command
    /// @param[in]  geoFct     geometry function of the command
    explicit TestDataCmd(TestEnv& testEnv, const TestCase& testCase, double totalWay, GeoFunctTest geoFct);

    /// @brief set the command flags of the command (like the GeometryHandler does it in the real system)
    /// @param[in]  skipData   description of the command flags to set
    void setCmdFlags(const SkipCmdData& skipData);
  };

  /// @brief structure of the test envorinment
  struct TestEnv
  {
    TestDataCmd m_myCmd;                    ///< the own command
    TestDataCmd m_nextCmd;                  ///< the following command
    std::vector<std::unique_ptr<TestDataCmd>> m_skipCmds;  ///< commands between the own and the next command, that have to be skipped
    TestObj m_testObj;                      ///< the motion object mockup
    motion::core::IObjPtr m_objPtr;         ///< JobData for the motion object
    motion::core::job::CmdTransition m_cmdTrans;          ///< the tested class
    TestJobList m_jobList;                  ///< a dummy JobList
    test::MockAxsCfg m_axsCfg1 {};          ///< axes configuration 1
    test::MockAxsCfg m_axsCfg2 {};          ///< axes configuration 2
    motion::core::KinAxsCfg m_axsCfg {{&m_axsCfg1, &m_axsCfg2}};       ///< axis configuration
    double m_nextVelStart {START_VEL_INIT}; ///< start velocity of the next command
    TestJobObject m_nextJobObj;             ///< job object of the next command
    motion::core::SuppressRawIpoAxisPartJD m_suppressRawIpoJD;  ///< suppress raw ipo flag 

    /// @brief constructor
    /// @param[in]  test       pointer to the test
    /// @param[in]  data       data of the test case
    TestEnv(TestCmdTransition* test, const TestCase& data);
  };

private: // methods

  /// @brief   test some minor functions
  /// @return  S_OK, when the test was successful.
  HRESULT testMisc();

  /// @brief run a single test case
  /// @param[in]  testCase   data of the test case
  /// @return  S_OK, when the test was successful.
  HRESULT runSingleTestCase(const TestCase& testCase);


private: // data

  static const std::vector<TestCase> s_testCases;     ///< all test cases

};

