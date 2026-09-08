#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include <set>

#include "ipo/cont_motion/prepare_zones.h"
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
//! @class TestPrepZones
//! Test class for the job object JobObjContMotion.
class TestPrepZones : public xTST_Test2
{
public:
  //! @brief Constructor
  TestPrepZones() = default;
  //! @brief Destructor
  virtual ~TestPrepZones() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.ContinuousMotion.PrepZones");
  TEST_DECLARE_DESCRIPTION("Test of part of job object JobObjContMotion, that prepares the zones");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);


  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  //! @brief structure of test case data of a single zone
  struct TestCaseZone
  {
    double m_dWay {};                   //!< way of the zone
    double m_dec {};                    //!< deceleration limit of the zone
    double m_jrk {};                    //!< deceleration jerk limit of the zone
  };

  //! @brief structure of test case data of a single command
  struct TestCaseCmd
  {
    std::vector<TestCaseZone> m_zones;  //!< all zones of the command (when completly prepared); when empty, no ZoneMgr will be created for this command simulating a non-motion command
  };

  //! @brief structure of test case data
  struct TestCase
  {
    const wchar_t* m_name {};                     //!< name of the test
    double m_velStart {};                         //!< velocity limit of last zone of the current command
    double m_accStart {};                         //!< velocity limit of last zone of the current command
    std::vector<TestCaseCmd> m_cmds;              //!< all command of this test case
    std::size_t m_expCmdPrepared {};              //!< expected number of commands prepared
    motion::core::job::JobResult m_expReturn {};  //!< expected return code (when not STS_LOOKAHEAD_REQUIRED is returned)
  };

  // forward declaration
  struct TestEnv;

  //! @brief LookAhead mockup that simulates some look ahead calls
  class TestLookAhead : public test::MockLookAhead
  {
  public:
    //! @brief constructor
    //! @param[in]  test       pointer to the test
    //! @param[in]  testEnv    data of the test enviroment
    //! @param[in]  testCase   data of the test case
    TestLookAhead(TestPrepZones* test, TestEnv& testEnv, const TestCase& testCase) : m_test(test), m_testEnv(testEnv), m_testCase(testCase) {}
    //! @brief destructor
    virtual ~TestLookAhead() noexcept = default;

    ::motion::core::job::JobResult requireAndGetData(std::vector<::motion::core::job::IJobDataHandler*>& jdh, std::size_t cnt, ::motion::core::cmd::ICmd* startCmd = nullptr) final;
    ::motion::core::cmd::ICmd* getNewestCmd() const final { return m_newestCmd; }

  private:
    TestPrepZones* m_test {};              //!< pointer to the test (for log output)
    TestEnv& m_testEnv;                           //!< the data of the test environment
    const TestCase& m_testCase;                   //!< the data of the test case
    std::set<motion::core::cmd::ICmd*> m_seen;    //!< commands that have been seen once (to simulate the look ahead)
    motion::core::cmd::ICmd* m_newestCmd {};      //!< last prepared command
  };

  //! @brief small class for objects
  class TestObj : public test::MockKinObject
  {
  public:
    //! @brief constructor
    //! @param[in]  test       pointer to the test
    //! @param[in]  testEnv    data of the test enviroment
    //! @param[in]  testCase   data of the test case
    TestObj(TestPrepZones* test, TestEnv& testEnv, const TestCase& testCase) : m_lh(test, testEnv, testCase) {}

    //! @brief Destructor
    virtual ~TestObj() noexcept = default;

    motion::core::job::ILookAhead* getLookAhead() final { return &m_lh; }

  private:
    TestLookAhead m_lh;    //!< to prepare list of the look ahead
  };

  //! @brief JobList mockup that calls the single Job of the job object
  class TestJobList : public test::MockJobList
  {
  public:
    //! @brief destructor
    virtual ~TestJobList() noexcept = default;

    motion::core::job::JobResult addJob(JobMemberPtr job, const char* /*name*/, motion::core::job::SectionID /*sectionID*/) final { m_job = job; return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult runAllJobs() override { return m_job(); }

  private:
    JobMemberPtr m_job;   //!< the job of the JobObject
  };

  //! @brief ZoneManager mockup that can do a single look ahead call, when this first command is myCmd of the test
  class TestZoneMgr : public test::MockZoneManager
  {
  public:
    //! @brief constructor
    TestZoneMgr() = default;
    //! @brief destructor
    virtual ~TestZoneMgr() noexcept = default;

    motion::core::ipo::Zone* getNextZone(const motion::core::ipo::Zone* actZone) final;

    //! @brief set the zones for a single step look ahead
    //! @param[in]  zmgr    the zone manager of the second command
    void setSingleLHZones(motion::core::ipo::IZoneManager* zmgr)
    {
      m_zmgr = zmgr;
    }

  private:
    motion::core::ipo::IZoneManager* m_zmgr {};  //!< zone manager of the second command
  };

  //! @brief structure of common test data for a single "command"
  struct TestDataCmd
  {
    test::MockCmd m_cmd;                    //!< the command itself
    test::MockCmdFrame m_frame;             //!< command frame mockup
    motion::core::ICmdPtr m_cmdPtr;         //!< JobData for the command
    test::MockJobDataHandler m_jdh;         //!< the JobDataHandler
    TestZoneMgr m_zoneMgr;                  //!< the zone manager
    motion::core::IZoneMgr m_zmgr;          //!< JobData for the zone manager
    const TestCaseCmd& m_testData;          //!< data from the test case
    bool m_prepared {false};                //!< is this command prepared?

    //! @brief constructor
    //! @param[in]  data       data of the test case
    explicit TestDataCmd(const TestCaseCmd& data);

    //! @brief simulate a prepation of this command; creating zones like defined in the test case
    //! @param[in]  vel       velocity of the zones
    //! @param[in]  acc       acceleration of the zones
    void prepare(double vel, double acc);
  };

  //! @brief structure of the test environment
  struct TestEnv
  {
    TestDataCmd m_myCmd;                    //!< the own command (required for init values of the break ramp)
    std::vector<TestDataCmd> m_cmds;        //!< the structs of some commands
    TestObj m_testObj;                      //!< the motion object mockup
    motion::core::IObjPtr m_objPtr;         //!< JobData for the motion object
    motion::core::job::PrepareZones m_contMotion;          //!< the tested class
    TestJobList m_jobList;                  //!< a dummy JobList
    motion::core::cmd::DynamicLimits m_limData;   //!< job data of the dynamic limits of myCmd

    //! @brief constructor
    //! @param[in]  test       pointer to the test
    //! @param[in]  data       data of the test case
    TestEnv(TestPrepZones* test, const TestCase& data);
  };

private: // methods

  //! @brief Test some failing calls.
  //! @return S_OK, when the test was successful.
  HRESULT testFails();

  //! @brief Test main functionality with several test cases.
  //! @return S_OK, when the test was successful.
  HRESULT testFunction();

  //! @brief Test with many commands to check diagnosis when buffer reaches 80%.
  //! @return S_OK, when the test was successful.
  HRESULT testManyCmds();

  //! @brief Run a single test case in the test of the main functionality.
  //! @return S_OK, when the test was successful.
  HRESULT runSingleTestCase(const TestCase& testCase);

private: // data

  static const TestCaseCmd s_myCmdData;               //!< dummy for myCmd
  static const std::vector<TestCase> s_testCases;     //!< all test cases

  std::uint32_t m_lastMainDiag {0};            //!< last main diagnosis (outcome of a test case)
  std::uint32_t m_lastDetailDiag {0};          //!< last detail diagnosis (outcome of a test case)
  std::string m_lastDiagMsg;                   //!< last diagnosis message

};

