#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_job_obj_blending.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and defines the tests for 
//! the blending job object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "job/job_list.h"
#include "job/job_datahandler.h"
#include "geometry/job_obj_blending.h"
#include "motion/math/interface/i_ipo.h"
#include "motion/jobs/interface/i_job_obj_ipo_kin.h"
#include "mockup_pool.h"
#include "motion/common/interface/i_dia.h"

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
//! @class TestJobObjBlending
//! Test class for the blending job object.
class TestJobObjBlending : public xTST_Test2
{
public:
  //! @brief Constructor
  TestJobObjBlending() = default;
  //! @brief Destructor
  virtual ~TestJobObjBlending() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.Blending");
  TEST_DECLARE_DESCRIPTION("Test of blending job object");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);

  //! @brief Init necessary motion system objects on test call.
  //! @return S_OK, when initialization successful. 
  HRESULT doInit();

  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest();

  //! @brief Free memory of allocated objects in doInit() test function.
  //! @return S_OK, when deletion successful.
  HRESULT doEnd();

private: // types

  //! @brief Mockup for kinematics command required for testing the additional safe zone line
  class TestCmdKin : public test::MockCmdKin
  {
  public:
    //! @brief Constructor
    TestCmdKin() = default;
    //! @brief Destructor
    virtual ~TestCmdKin() noexcept = default;
    motion::core::job::JobResult runGeometryJobList(double /*length*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::SectionID getGeometryJobListStart() const final { return m_startSect; }
    motion::core::job::JobResult runGeometryJobListReentrant(double length, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) final {
      // Simulate linear motion for testing: pos = ipoLength * factor
      outputPos.m_pose.m_pos[0] = m_start[0] + m_dir[0] * length;
      outputPos.m_pose.m_pos[1] = m_start[1] + m_dir[1] * length;
      outputPos.m_pose.m_pos[2] = 0.5;
      outputPos.m_axes[0] = m_start[0] + m_dir[0] * length;
      outputPos.m_axes[1] = m_start[1] + m_dir[1] * length;
      outputPos.m_axes[2] = 0.5;
      return motion::core::job::JobResult::STS_OK;
    }
    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inputCOS*/, motion::core::cmd::CoordSys /*outputCOS*/) final { outputPos = inputPos; return m_jobResult; }
    //! @brief set the start section of the geometry JobList to a cooler value
    //! @param[in]  sect   new start section
    void setGeometryJobListStart(motion::core::job::SectionID sect) { m_startSect = sect; }

    /// @brief            Set the result for the mockup methods 
    /// @param result     result for the mockup methods
    void setResult(motion::core::job::JobResult result)
    {
      m_jobResult = result;
    }

    /// @brief Set start position and direction for calls of runGeometryJobListReentrant()
    /// @param[in] start    start position (2 double values)
    /// @param[in] dir      direction vector (2 double values)
    void setGeoData(const std::vector<double>& start, const std::vector<double>& dir)
    {
      m_start[0] = start[0];
      m_start[1] = start[1];
      m_dir[0] = dir[0];
      m_dir[1] = dir[1];
    }

  private:
    motion::core::job::SectionID m_startSect {0};     //!< start section of the geometry job list
    motion::core::job::JobResult m_jobResult= motion::core::job::JobResult::STS_OK;           ///< result of the runGeometryJobListEx method
    double m_dir[2] {1.0, 0.0};                       //!< direction (2D) for calculation of runGeometryJobListReentrant()
    double m_start[2] {0.1, 0.1};                     //!< start position (2D) for calculation of runGeometryJobListReentrant()
  };

  //! @brief Mockup for command required for testing
  class TestCmd : public test::MockCmd
  {
  public:
    //! @brief Constructor
    //! @param[in]  blend   own job object blending
    TestCmd( motion::core::job::JobObjBlending *blend, motion::core::job::JobDataHandler *handler, motion::core::job::JobList *execList )
      : m_blend( blend ), m_handler( handler ), m_execList( execList ) {}
    virtual ~TestCmd( ) noexcept = default;

    motion::core::job::IJobObject *getJobObject( motion::core::IAmCreatable::IDType jobObjectId ) const final
    {
      if ( m_blend && ( jobObjectId == m_blend->getID( ) ) )
      {
        return m_blend;
      }
      return nullptr;
    }
    motion::core::job::IJobDataHandler *getJobDataHandler( ) const final { return m_handler; };
    motion::core::cmd::CmdResult execute( ) final {
      if ( m_execList )
      {
        m_execList->resetJobListExecution( );
        m_execList->runAllJobs( );
      }
      return motion::core::cmd::CmdResult::STS_OK;
    }
    motion::core::cmd::CmdResult executeRecursive( ) final {
      if ( m_execList )
      {
        m_execList->resetJobListExecution( );
        m_execList->runAllJobs( );
      }
      return m_execRecCmdResult;
    }

    motion::core::cmd::kin::IKinCmd* toIKinCmd() final { return &m_mockCmdKin; } //! Mockup for kinematics command interface required for testing the additional safe zone line

    //! @brief There should be no blending in this command
    void clearBlend( ) { m_blend = nullptr; }

    void setExecRecCmdResult(motion::core::cmd::CmdResult res) { m_execRecCmdResult = res; }

  private:
    motion::core::job::JobObjBlending *m_blend{};   //!< own blending
    motion::core::job::JobDataHandler *m_handler{}; //!< own job data handler
    motion::core::job::JobList *m_execList{};       //!< pointer to the execution job list
    motion::core::cmd::CmdResult m_execRecCmdResult = motion::core::cmd::CmdResult::STS_OK; //!< command result for executeRecursive() 
    TestCmdKin m_mockCmdKin{};                      //! Mockup for kinematics command required for testing the additional safe zone line
  };

  //! @brief Mockup for job object of IpoKin
  class TestJobObjIpoKin : public motion::core::ipo::IJobObjIpoKin
  {
  public:
    TestJobObjIpoKin() = default;
    virtual ~TestJobObjIpoKin() noexcept = default;
    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler* /*handler*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler* /*handler*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult setJobData(const motion::core::IContainer* /*container*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult checkParameter(const motion::core::IContainer* /*optValues*/, motion::core::dia::IDia* /*diagnosis*/) const final { return motion::core::job::JobResult::STS_OK; }
    motion::core::IAmCreatable *createNew() const override { return nullptr; }
    motion::core::IAmCreatable::IDType getID() const override { return "test::TestJobObjIpoKin"; }

    std::string getJobString() const final { return ""; }

    motion::core::ipo::IIpo *getIpoCopy() const final
    {
      motion::core::ipo::IIpo *ipo = motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VA);

      // set initial parameters
      ipo->setCmdMaxAcceleration(m_limits.m_acc);
      ipo->setCmdMaxDeceleration(m_limits.m_dec);
      ipo->setCmdMaxVelocity(m_limits.m_vel);
      ipo->setActCmdVelocity(m_limits.m_vel);
      ipo->setEndVelocity(0.0);
      ipo->setStartVelocity(0.0);
      ipo->setTargetIpoDistance(m_dist);

      // when the next prepare is called, this ipo should calculate it's phases
      ipo->activateRecalculation();

      return ipo;
    }

    motion::core::ipo::IpoResult executeAbs(motion::core::ipo::IIpo* ipo, double timeAbs, double& pos, double& vel, double& acc, double& jrk) final
    {
      return ipo->execute(timeAbs, &pos, &vel, &acc, &jrk);
    }

    motion::core::job::JobResult prepareAbs(motion::core::ipo::IIpo* ipo)
    {
      motion::core::ipo::IpoResult result = ipo->prepare();
      return (ipoStatusFailed(result)) ? motion::core::job::JobResult::ERR_MATH : motion::core::job::JobResult::STS_OK;
    }

    //! @brief set the initial parameters of the returned ipo object from getIpoCopy()
    //! @param[in]  dist    ipo target distance
    //! @param[in]  lim     dynamic limits
    void setParam(double dist, const motion::core::cmd::DynamicLimitsT &lim)
    { m_dist = dist; m_limits = lim; }

  private:
    motion::core::cmd::DynamicLimitsT m_limits{}; //!< dynamic limits
    double m_dist{};                              //!< target ipo distance
  };

  /// @brief   class TestMockGeometryRead with overload method for setGeoPathLength and getGeoPathLength
  ///          read and write m_pathLength
  class TestMockGeometryRead : public test::MockGeometryRead
  {
  public:
    //! @brief constructor
    TestMockGeometryRead() = default;
    //! @brief destructor
    virtual ~TestMockGeometryRead() noexcept = default;

    /// @brief this function set the path length
    /// @param newLength    new path length
    /// @return STS_OK
    virtual ::motion::core::job::JobResult setIpoLength(double newLength)
    {
      m_pathLength = newLength; return motion::core::job::JobResult::STS_OK;
    }
    virtual ::motion::core::job::JobResult getGeoIpoLength(double& pathLength) override
    {
      pathLength = m_pathLength; return motion::core::job::JobResult::STS_OK;
    }

  private:
    double m_pathLength {};   ///< total path length
  };


  //! @brief structure, that contains all data for a test command
  struct CmdData
  {
    motion::core::job::JobObjBlending m_blending;         //!< test subject
    motion::core::job::JobDataHandler m_handler;          //!< data handler
    motion::core::job::JobList m_prepList;                //!< job list for preparation
    motion::core::job::JobList m_execList;                //!< job list for execution
    TestCmd m_cmd;                                        //!< mockup for a command
    TestJobObjIpoKin m_ipoJO;                             //!< ipo job object
    motion::core::ICmdPtr m_iCmdPtr;                      //!< job data for command
    motion::core::IObjPtr m_iObjPtr;                      //!< job data for object
    motion::core::IJobObjIpoKinPtr m_ipoJOPtr;            //!< job data for ipo
    motion::core::IpoKinPos m_ipoKinPos;                  //!< job data for kinPos
    motion::core::IpoKinVel m_ipoKinVel;                  //!< job data for kinVel
    motion::core::cmd::CmdKinPosition m_targetPos;        //!< job data for target pos
    motion::core::InterpolatedLength m_ipoLength;         //!< job data for ipoLength
    const motion::core::IpoKinPos *m_blendedPos{};        //!< job data for blended position
    motion::core::SafeZoneLines m_curSafeZoneLines{};     //!< job data for current safe zone lines
    const motion::core::SafeZoneLines *m_newSafeZoneLines{}; //!< job data for new safe zone lines
    TestMockGeometryRead m_pathGeo;                       //!< job data geometry interface
    motion::core::IGeometryReadPtr m_iGeoPtr {&m_pathGeo};//!< job data pointer to geometry interface
    motion::core::cmd::OptBlending m_param;               //!< parameter for test
    motion::core::NoBlendingToPrevCmd *m_noBlendingToPrevCmd {};        //!< suppress blending from previous command?
    motion::core::CmdTransitionLimit m_cmdTransLim {};    ///< command transition limits
    explicit CmdData( motion::core::IObj *obj );
  };

  //! @brief Mockup for the look ahead
  class TestLookAhead : public test::MockLookAhead
  {
  public:
    TestLookAhead() = default;
    ~TestLookAhead() noexcept = default;

    ::motion::core::cmd::ICmd* getNewestCmd() const final { return m_lhCmd; }

    //! @brief set the look ahead command
    //! @param[in]  lhCmd   the new look ahead command
    void setLHCmd(::motion::core::cmd::ICmd* lhCmd) { m_lhCmd = lhCmd; }

  private:
    ::motion::core::cmd::ICmd* m_lhCmd{};
  };

  //! @brief Mockup for the motion object
  class TestObj : public test::MockObject
  {
  public:
    TestObj() = default;
    ~TestObj() noexcept = default;
    motion::core::job::ILookAhead* getLookAhead() final { return &m_lookAhead; }

  private:
    TestLookAhead m_lookAhead;   //!< Mockup for the look ahead
  };

private: // data

  CmdData *m_work[4]{};         //!< test subject(s)
  TestObj m_obj;       //!< mockup for a kinematics
  


private: // methods

  //! @brief Test with a single blending 
  //! @return S_OK, when successful.
  HRESULT testSingleBlend( );

  //! @brief Test with two blending objects
  //! @return S_OK, when successful.
  HRESULT testDoubleBlend( );

  //! @brief Test for Fwd trafo diagnosis
  //! @return S_OK, when successful.
  HRESULT testFwdTrafoDiagnosis();

  //! @brief Test calculation of safe zone line with two blending objects
  //! @return S_OK, when successful.
  HRESULT testSafeZoneLineDoubleBlend();

  //! @brief Test enforcement of full stop at the end of the command
  //! @return S_OK, when successful.
  HRESULT testCmdTransitionBlend();

  //! @brief Test job results with multiple blending objects  
  //! @return S_OK, when successful.
  HRESULT testJobResultsWithMultipleBlending();

  //! @brief Test with a maximum of allowed blending objects
  //! @return S_OK, when successful.
  HRESULT testMaxBlend();

  //! @brief Test some error handling
  //! @return S_OK, when successful.
  HRESULT testErrorHandling( );

  //! @brief Test that blending (early cmd switch AND position blending) is suppressed when CEM is in single block mode (CEM_SINGLE or CEM_SINGLE_PRESELECTED)
  //! @return S_OK, when successful.
  HRESULT testSingleBlockSuppressesBlending();

  //! @brief Helper function to register all inputs for the job object
  //! @param[in]  data   where to work
  //! @return S_OK, when successful.
  HRESULT registerAllInputs( CmdData *data );

  //! @brief Helper function to check if the resulting position blendedPos correct
  //! @param[in]  expect        where to work
  //! @param[in]  blendedPos    position to check
  //! @param[in]  expectEqual   expect equal positions?
  //! @return S_OK, when successful.
  HRESULT checkPosition( const motion::core::cmd::KinPose &expect, const motion::core::IpoKinPos *blendedPos, bool expectEqual=true );

};

