#pragma once

// ---------------------------------------------------------------------------
//
/// @file       test_job_obj_kin_ivaj.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2021
//
// ---------------------------------------------------------------------------
//
/// This header file is part of the motion library and defines the tests for 
/// the job object for the ipo IVAJ.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/math/interface/i_ipo.h"
#include "motion/math/interface/i_ipo_ivaj.h"

#include "motion/test/dynamics_helper.h"
#include "mockup_pool.h"
#include "motion/jobs/mockup/mock_geometry_read_write.h"
#include "motion/math/mockup/mock_i_ipo.h"
#include "motion/math/mockup/mock_i_ipo_ivaj.h"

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
/// @class TestJobObjKinIVAJ
/// Test class for the job object for the ipo IVAJ.
class TestJobObjKinIVAJ : public xTST_Test2
{
public:
  /// Constructor
  TestJobObjKinIVAJ() = default;
  /// Destructor
  virtual ~TestJobObjKinIVAJ() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("IpoIVAJ.JobObj");
  TEST_DECLARE_DESCRIPTION("Test of the job object for the ipo IVAJ");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  /// @brief   main test function for running all tests
  /// @return  S_OK, when tests were successful
  HRESULT doTest( );


private: // types

  /// @brief shortcut for the geometry function for the test
  typedef std::function<bool(double way, double& posX, double& posY)> TestGeoFunc;

  //! @brief enum mode for reduced axes config
  enum class AxsCfgModeEnum
  {
    NO_RED_CONF = 0,        //!< no reduced axes config
    CONF_RED_EQUAL,         //!< axes config = reduced axes config    
    RED_AXS_EQUAL,         //!< reduced axes config equal for 2 axis
    RED_AXS_NO_EQUAL       //!< reduced axes config not equal for 2 axis
  };

  /// @brief data container for dynamic limits
  struct DynamicLimitsTest
  {
    double m_vel = 0.0;         ///< velocity limit
    double m_acc = 0.0;         ///< acceleration limit
    double m_dec = 0.0;         ///< deceleration limit
    double m_jrkAcc = 0.0;      ///< jerk limit while accelerating
    double m_jrkDec = 0.0;      ///< jerk limit while decelerating
  };

  /// @brief test case structure
  struct TestCases
  {
    const wchar_t* m_name {};     ///< Name of the test case
    double m_targDist {};         ///< INPUT:  target distance
    double m_velStart {};         ///< INPUT:  start velocity
    double m_accStart {};         ///< INPUT:  start acceleration
    double m_override {};         ///< INPUT:  override
    double m_cmdTransLimit {-1.0};///< INPUT:  command transition limit
    double m_reqVelStart {-1.0};  ///< INPUT:  requested start velocity
    motion::core::cmd::DynamicLimitsT m_pathLimits;   ///< INPUT:  path limits
    motion::core::cmd::DynamicLimitsT m_expPathLimits;   ///< path limits expected
    TestGeoFunc m_path {};        ///< INPUT:  path calculation function
    AxsCfgModeEnum m_axsCfgMode{}; ///< mode for reduced axes config
    bool m_doPlot {false};        ///< draw some diagrams?
  };

  /// @brief test case structure for tests with orientation
  struct TestCasesLimWithOri
  {
    TestCases testCase {};                ///< data for the test
    double oriLengthFactor {};            ///< orientation length factor 
    double rot2LinConversionFactor {};    ///< rotation to liner conversion factor
    double maxOriVel {};                  ///< max orientation velocity
    double expMaxVel {};                  ///< expected maximum velocity
  };

  /// @brief test case structure for tests with drive-sls
  struct TestCasesDriveSLS
  {
    const wchar_t* m_name {};     ///< Name of the test case
    double m_velDriveSLS {};      ///< given driveSLS velocity
    motion::core::DriveSafetyOperationMode m_opModeDriveSLS {}; ///< drive safety operation mode
    double m_velCmdMax {};        ///< given velocity limit for cmd
    double velActCmdExp {};       ///< expected act cmd velocity
  };

  /// @brief Test case structure for suppressRawIpo tests
  struct TestCaseSuppressRawIpo
  {
    const wchar_t* m_name {};                 ///< Name of the test case
    bool m_setSuppressFlag {false};           ///< Whether to set the suppress flag
    bool m_suppressFlagValue {false};         ///< Value of the suppress flag (if set)
    double m_targDist {0.8};                  ///< Target distance
    motion::core::cmd::DynamicLimitsT m_pathLimits {0.6, 1.2, 1.5, 3.5, 4.0};       ///< Commanded path limits
    motion::core::cmd::DynamicLimitsT m_expPathLimits {0.6, 1.2, 1.5, 3.5, 4.0};    ///< Expected path limits
    size_t m_expZoneCount {1};                ///< Expected number of zones
    bool m_checkZoneSpan {true};              ///< Whether to check that single zone spans entire distance
    bool m_checkAxisLimitsIgnored {true};     ///< Whether to verify axis limits are ignored
    AxsCfgModeEnum m_axsCfgMode {AxsCfgModeEnum::CONF_RED_EQUAL}; ///< Axis config mode
    double m_accRadialLim {0.0};              ///< radial acceleration limit (only published when > 0.0)
  };

  /// @brief mockup for the kinematics command to provide a call to the geometry job list
  class TestCmd : public test::MockCmdKin
  {
  public:
    /// @brief constructor
    TestCmd() = default;
    /// @brief destructor
    virtual ~TestCmd() noexcept = default;

    motion::core::job::JobResult runGeometryJobList(double length) final
    {
      *m_geoDest = ::motion::core::cmd::KinPose();
      return m_geoFunc(length, m_geoDest->m_axes[0], m_geoDest->m_axes[1]) ? motion::core::job::JobResult::STS_OK : motion::core::job::JobResult::ERR_MATH;
    }

    /// @brief initialize the test mockup
    /// @param[in] geoFunc   geometry function for the test case
    /// @param[in] geoDest   destination where to put the result of the geometry function
    // Bring the base class init method into the derived class's scope
    using test::MockCmd::init;
    void init(const TestGeoFunc& geoFunc, motion::core::cmd::KinPose& geoDest)
    {
      m_geoFunc = geoFunc;
      m_geoDest = &geoDest;
    }

  private:
    TestGeoFunc m_geoFunc {};                        ///< geometry function for the test
    motion::core::cmd::KinPose* m_geoDest {};        ///< destination where to put the result of the geometry function
  };

  /// @brief   class TestMockPathGeometry with overload method for setGeoPathLength, getGeoPathLength and getOriLengthFactor.
  ///          read and write m_pathLength
  class TestMockPathGeometry : public test::MockGeometryReadWrite
  {
  public:
    /// @brief constructor
    TestMockPathGeometry() = default;
    /// @brief destructor
    virtual ~TestMockPathGeometry() noexcept = default;

    ::motion::core::job::JobResult getGeoPathLength(double& pathLength) final { pathLength = m_pathLength; return motion::core::job::JobResult::STS_OK; }
    ::motion::core::job::JobResult getGeoIpoLength(double& pathLength) final{ pathLength = m_ipoLength; return motion::core::job::JobResult::STS_OK; }
    ::motion::core::job::JobResult getGeoOriPathLength(double& wayOriMax) final { wayOriMax = m_oriLengthFactor * m_ipoLength; return m_jobResult; }
    ::motion::core::job::JobResult getFlagOriMove(bool& flagOriMove) final {flagOriMove = (m_oriLengthFactor > 0.0) ? m_flagOriMove : false; return m_jobResult; }

    /// @brief setter function to set the path length
    /// @param[in] newLength   path length to set
    void setMockPathLength(double newLength, ::motion::core::job::PathReference /*ref*/)  { m_pathLength = newLength; }

    /// @brief setter function to set the ipo length
    /// @param[in] newLength   ipo length to set
    void setMockIpoLength(double newLength, ::motion::core::job::PathReference /*ref*/)  { m_ipoLength = newLength; }
   
    /// @brief setter function to set the orientation length factor
    /// @param[in] factor   orientation length factor
    void setOriLengthFactor(double factor){ m_oriLengthFactor = factor; }

  private:
    double m_pathLength {};      ///< total path length
    double m_ipoLength {};       ///< ipo path length
    double m_oriLengthFactor {}; ///< length factor of orientation
  };

  /// @brief Mockup for the lookahead
  class TestLookAhead : public test::MockLookAhead
  {
  public:
    TestLookAhead() = default;
    ~TestLookAhead() noexcept = default;
    ::motion::core::cmd::ICmd* getNewestCmd() const final
    {
      return m_cmd;
    }

    /// @brief set a command to be returned on the getNewestCmd() call
    /// @param[in]  cmd    the command to be returned on the getNewestCmd() call
    void setNewestCmd(motion::core::cmd::ICmd* cmd)
    {
      m_cmd = cmd;
    }

  private:
    motion::core::cmd::ICmd* m_cmd {};   ///< next command
  };

  /// @brief Mockup for the motion object with look ahead
  class TestObj : public test::MockObject
  {
  public:
    TestObj() = default;
    ~TestObj() noexcept = default;
    motion::core::job::ILookAhead* getLookAhead() final
    {
      return &m_lookAhead;
    }

  private:
    TestLookAhead m_lookAhead;   ///< Mockup for the look ahead
  };

  /// @brief Mockup for IIpoIVAJ to manipulate the result
  class TestIpoIVAJ : public test::MockIpoIVAJ
  {
  public:
    TestIpoIVAJ() = default;
    ~TestIpoIVAJ() noexcept = default;
    motion::core::ipo::IpoResult calcPhaseEndCond() override {return m_ipoRes;};
    motion::core::ipo::IpoResult executeIncr(double& /*dTime*/, double& /*pos*/, double& /*vel*/, double& /*acc*/, double& /*jrk*/, const motion::core::ipo::IVAJBrakeLimit /*brakeLim*/) override { return m_ipoRes;};
    /// @brief set ipo result
    /// @param[in]  ipoRes   return value 
    void setReturn(motion::core::ipo::IpoResult ipoRes) {m_ipoRes = ipoRes;}

  private:
    motion::core::ipo::IpoResult m_ipoRes {motion::core::ipo::IpoResult::STS_OK}; ///< ipo result
  };

  /// @brief Mockup for IIpo to set the internal IIpoIVAJ
  class TestIIpo : public test::MockIIpo
  {
  public:
    TestIIpo() = default;
    ~TestIIpo() noexcept = default;
    motion::core::ipo::IIpoIVAJ* toIVAJ() override { return m_ipoIVAJ.get(); }
    motion::core::ipo::IpoResult prepare() override { return m_ipoRes; }

    /// @brief set IIpoIVAJ
    /// @param[in]  ipo   IIpoIVAJ
    void setIpoIVAJ(std::unique_ptr<TestIpoIVAJ> &ipo) {m_ipoIVAJ = std::move(ipo);}

    /// @brief set ipo result
    /// @param[in]  ipoRes   return value 
    void setReturn(motion::core::ipo::IpoResult ipoRes)
    {
      m_ipoRes = ipoRes;
    };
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
    double m_velCmdAct {}, m_velCmdMax {};
    std::unique_ptr<TestIpoIVAJ> m_ipoIVAJ {}; ///< ipo ivaj
    motion::core::ipo::IpoResult m_ipoRes {motion::core::ipo::IpoResult::STS_OK}; ///< ipo result
  };

  /// @brief test environment
  struct TestEnv
  {
    test::MockJobDataHandler m_jdh;                     ///< job data handler
    test::MockKinObject m_kinObj;                       ///< kinematics object
    test::MockAxsCfg m_axs1Cfg;                         ///< first axis config
    test::MockAxsCfg m_axs2Cfg;                         ///< second axis config
    test::MockAxsCfg m_axs3Cfg;                         ///< reduced axis config
    test::MockAxsCfg m_axs4Cfg;                         ///< reduced axis config
    TestCmd m_cmd;                                      ///< some command
    test::MockCmdFrame m_frame;                         ///< some command
    TestMockPathGeometry m_pathGeo;                     ///< mockup for path geometry
    motion::core::IGeometryReadPtr m_iPathGeoPtr;       ///< pointer to interface of path geometry
    motion::core::cmd::DynamicLimits m_dynLim;          ///< job input: command dynamic limits
    motion::core::IObjPtr m_objPtr;                     ///< job input: object pointer
    motion::core::ObjKinData m_kinData;                 ///< job input: kinematics data
    motion::core::ObjKinCfg m_kinCfg ;                  ///< job input: kinematics cfg
    motion::core::CmdTransitionLimit m_cmdTransLim;     ///< job input: transition limits of the command
    motion::core::KinAxsCfg m_kinAxsCfg;                ///< job input: axes config
    motion::core::KinAxsCfg m_kinAxsRedCfg;             ///< job input: reduced axes config 
    motion::core::ICmdPtr m_cmdPtr;                     ///< job input: own command
    motion::core::KinematicsPos m_geoPos;               ///< job input: output of the geometry job list
    motion::core::RequestedPathVelStart m_reqStartVel;  ///< job input: requested start velocity
    motion::core::VelDriveSLSKinJD m_velDriveSLS;            ///< job input: drive-sls velocity for kinematics
    const motion::core::InterpolatedLength* m_way {};   ///< job output: the interpolated length
    const motion::core::InterpolatedTime* m_time {};    ///< job output: the interpolated time
    const motion::core::IpoKinVel* m_vel {};            ///< job output: interpolated velocity
    const motion::core::IpoKinAcc* m_acc {};            ///< job output: interpolated acceleration
    const motion::core::IpoKinJrk* m_jrk {};            ///< job output: interpolated jerk
    test::MockJOFeedGroup m_mockJOFeedGroup;                    ///< test subject JobObjFeedGroup
    ::motion::core::IJobObjFeedGroupPtr m_iJOFeedGroupPtr{&m_mockJOFeedGroup};      ///< job input: provided feed group interface
    motion::core::cmd::OptRadialAccLimitData m_accRadialLim {0.0};                  ///< job input: radial acceleration limit (only published when > 0.0)
    motion::core::KinFeedrateScalingFactorJD m_kinFeedrateScalingFactor {0.0};      ///< job input: feedrate scaling factor (only published when > 0.0)

    /// @brief   init all stuff
    /// @param[in]  test   test case data
    /// @param[in]  base   test itself
    /// @return  S_OK, when tests were successful
    HRESULT init(const TestCases& test, xTST_Test *base);
  };

private: // methods

  /// @brief   run a single test case
  /// @param[in]  test   test case data
  /// @return  S_OK, when test was successful
  HRESULT doSingleTest(const TestCases& test);

  /// @brief   run a single test case with orientation limits
  /// @param[in]  testData   test case data
  /// @return  S_OK, when test was successful
  HRESULT doSingleDynLimTestWithOri(const TestCasesLimWithOri& testData);

  /// @brief   analyze the results of a single test case
  /// @param[in]  test      test case data
  /// @param[in]  pos       vector with position data
  /// @param[in]  vel       vector with velocity data
  /// @param[in]  acc       vector with acceleration data
  /// @param[in]  jrk       vector with jerk data
  /// @param[in]  testEnv   test environment
  /// @return  S_OK, when test was successful
  HRESULT analyzeResults(const TestCases& test, const std::vector<double>& pos, const std::vector<double>& vel, const std::vector<double>& acc, const std::vector<double>& jrk, TestEnv& testEnv);

  /// @brief   analyze the axis dynamics of a single test case
  /// @param[in]  test      test case data
  /// @param[in]  pos       vector with path position data
  /// @param[in]  helper    helper for calculations
  /// @param[in]  testEnv   test environment
  HRESULT checkAxisDynamics(const TestCases& test, const std::vector<double>& pos, test::DynamicsHelper& helper, const TestEnv& testEnv);

  /// @brief   create a real job list
  /// @return  the created job list (must be deleted)
  motion::core::job::IJobList* createJobList();

  /// @brief   test failing functions
  /// @return  S_OK, when tests were successful
  HRESULT testFails();

  /// @brief   test misc functions
  /// @return  S_OK, when tests were successful
  HRESULT testMisc();

  /// @brief   test prepareAbs() and executeAbs() functions
  /// @return  S_OK, when tests were successful
  HRESULT testPrepareAbsAndExecuteAbs();

  /// @brief   test some simple lookAhead cases during preparation
  /// @return  S_OK, when tests were successful
  HRESULT testPrepareLookAhead();

  /// @brief test if the dynamics are increased in case of extended FeedGroup (FG is extended
  /// e.g. by geometry handler if original FG participants have no movement at this command)
  /// @return S_OK, when tests were successful
  HRESULT testExtendedFeedGroup();

  /// @brief Test reaction of sls velocity and mode
  /// @return S_OK, when the test was successful.
  HRESULT testSLS();

  /// @brief   test reduceDynLimFromBeltSync() function
  /// @return  S_OK, when tests were successful
  HRESULT testReduceDynLimFromBeltSync();

  /// @brief Test for suppressRawIpo functionality
  /// @return  S_OK, when the test was successful
  HRESULT testSuppressRawIpo();

  /// @brief Test for SingleBlock (CEM_SINGLE) mode execution
  /// @return  S_OK, when the test was successful
  HRESULT testSingleBlock();

  /// @brief Test the scaling of the commanded path velocity by the feedrate scaling factor (2D CutComp)
  /// @return  S_OK, when the test was successful
  HRESULT testFeedrateScalingFactor();

  /// @brief Test the no motion handling for suspended and zero way commands
  /// @return  S_OK, when the test was successful
  HRESULT testNoMotion();

  /// @brief Test that a recursively called pre corner blending command ignores the stop condition BELT_SYNC_WAIT_FOR_START
  /// @return  S_OK, when the test was successful
  HRESULT testBeltSyncWaitForStartBlending();

  /// @brief Helper function to run a single suppressRawIpo test case
  /// @param[in] testCase  Test case data
  /// @return  S_OK, when the test was successful
  HRESULT runSuppressRawIpoTestCase(const TestCaseSuppressRawIpo& testCase);

  /// @brief Helper function to verify zone count and properties
  /// @param[in] testCase  Test case data
  /// @param[in] zoneMgr   Zone manager to verify
  /// @return  S_OK, when verification was successful
  HRESULT verifySuppressRawIpoZones(const TestCaseSuppressRawIpo& testCase, const motion::core::IZoneMgr* zoneMgr);

  /// @brief Helper function to verify dynamic limits
  /// @param[in] testCase  Test case data
  /// @param[in] zoneMgr   Zone manager holding the resulting zones with their effective limits
  /// @return  S_OK, when verification was successful
  HRESULT verifySuppressRawIpoDynLimits(const TestCaseSuppressRawIpo& testCase, const motion::core::IZoneMgr* zoneMgr);


private: // variables

  static std::vector<TestCases> s_testCases;                 ///< definition of all good test cases
  static std::vector<TestCasesLimWithOri> s_testCasesOriLim; ///< test cases for tests with orientation
  static const std::vector<TestCasesDriveSLS> s_testCasesDriveSLS; ///< test cases for tests with drive SLS
  static const std::vector<TestCaseSuppressRawIpo> s_testCasesSuppressRawIpo; ///< test cases for suppressRawIpo

};
