#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>

#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "job/job_datahandler.h"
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
namespace motion
{
  namespace core
  {
    namespace job
    {
      class JobObjMCS;
      class JobDataHandler;
      class JobList;
      class IJobObjMCS;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjMCS
/// Test class for the job object JobObjMCS.
class TestJobObjMCS : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjMCS() = default;
  /// @brief Destructor
  virtual ~TestJobObjMCS() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.MCS");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjMCS");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Test some failing register calls.
  /// @param[in]  isEternal   false: MCS trafo, true: eternal command option
  /// @return                 S_OK, when the test was successful.
  HRESULT testRegisterFails( bool isEternal );

  /// @brief Test some failing calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testFails();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Simple test for trafos.
  /// @return  S_OK, when the test was successful
  HRESULT trafoTest();

  /// @brief Simple test for orientation trafo based on axis values.
  /// @return  S_OK, when the test was successful
  HRESULT axisOriTrafoTest();

  /// @brief Simple test for simple orientation trafo
  /// @return  S_OK, when the test was successful
  HRESULT dummyOriTrafoTest();

  /// @brief Simple test for MCS fallback trafo.
  /// @return  S_OK, when the test was successful
  HRESULT fallbackTrafoTest();

  /// @brief Simple test for cartesian simple trafos
  /// @return  S_OK, when the test was successful
  HRESULT cartesianSimpleTrafoTest();

  /// @brief Test for axis check
  /// @return  S_OK, when the test was successful
  HRESULT axisCheckTest();

  /// @brief Test that checks that hints passed via the context are passed to the trafo
  /// @return  S_OK, when the test was successful
  HRESULT hintsGetPassedToTrafoTest();

  /// @brief Tests that hints that lead to jumps are handled correctly
  /// @return  S_OK, when the test was successful
  HRESULT hintCalculationHandlesJumpsTest();

  /// @brief Tests that hints that are unnecessary are handled correctly
  /// @return  S_OK, when the test was successful
  HRESULT hintCalculationHandlesUnnecessaryHintsTest();

  /// @brief Tests that hints are calculated and passed to the trafo correctly
  /// @return  S_OK, when the test was successful
  HRESULT hintsGetCalculatedAndPassedTest();

  /// @brief Check the position data for cartesion simple trafo
  /// @param[in]  checkData      data to be checked
  /// @param[in]  expectedData   expected data
  /// @return  true if the data matches
  bool checkPosResultsSimpleTrafo(const motion::core::cmd::KinPose* checkData, const motion::core::cmd::KinPose* expectedData);

  /// @brief activates the first three axis (set axisInfo=linAxis) and return the expected posType
  /// @param[in]     xyz            axis to activate (bit0=axisX, bit1=axisY, bit2=axisZ)
  /// @param[in,out] kinPosData     position values of all axes and pose of a kinematics
  /// @param[in,out] kinPos         registered output of the kinPos
  /// @param[out]    posTypeResult  position type of the activated axis (for test check functions)
  static void activateXYZAxs(int xyz, motion::core::cmd::KinPose* kinPosData, motion::core::KinematicsPos* kinPos, motion::core::cmd::PosCap& posTypeResult);

private: // types
  class MockGeometryReadWithPoses : public test::MockGeometryRead
  {
  public:
    motion::core::job::JobResult getGeoKinPoseFromIpoParam(double /*ipoParam*/, motion::core::cmd::KinPose& kinPose, motion::core::job::PathReference /*ref*/ = motion::core::job::PathReference::PATH_START) override
    {
      kinPose = m_idmPose;
      return m_jobResult;
    }

    motion::core::job::JobResult getGeoKinPoseStart(motion::core::cmd::KinPose& kinPose) const override
    {
      kinPose = m_startPose;
      return m_jobResult;
    }

    motion::core::job::JobResult getGeoKinPoseEnd(motion::core::cmd::KinPose& kinPose) const override
    {
      kinPose = m_endPose;
      return m_jobResult;
    }

    motion::core::job::JobResult getGeoIpoLength(double& ipoLength) override
    {
      ipoLength = m_ipoLength;
      return m_jobResult;
    }

    motion::core::cmd::KinPose m_startPose {};
    motion::core::cmd::KinPose m_idmPose {};
    motion::core::cmd::KinPose m_endPose {};
    double m_ipoLength {1.0};
  };

  class MockCmdKinWithHintInfluence : public test::MockCmdKin
  {
  public:
    motion::core::job::JobResult runBwdTrafoJobListWithAddData(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, const motion::core::job::AdditionalDataForTrafoJobList& addData, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override
    {
      outputPos = inputPos;
      if (!addData.m_hints.has_value())
      {
        return motion::core::job::JobResult::ERR_NOK;
      }
      if (m_letHintsInfluenceEndPose && isEqualKinPose(m_endPose, inputPos) && !areEmptyHints(addData.m_hints.value()))
      {
        outputPos.m_axes[m_wiggleAxis] += 1.0;
      }
      if (m_letHintsCreateJumpOnStartPose && isEqualKinPose(m_startPose, inputPos) && !areEmptyHints(addData.m_hints.value()))
      {
        outputPos.m_axes[m_wiggleAxis] += 1.0;
      }
      return motion::core::job::JobResult::STS_OK;
    }

    bool m_letHintsInfluenceEndPose {false};
    bool m_letHintsCreateJumpOnStartPose {false};
    size_t m_wiggleAxis {0};
    motion::core::cmd::KinPose m_startPose {};
    motion::core::cmd::KinPose m_endPose {};
  private:
    bool isEqualKinPose(const motion::core::cmd::KinPose& pos1, const motion::core::cmd::KinPose& pos2) const
    {
      for (size_t i = 0; i < motion::core::MAX_AXES_PER_KIN; ++i)
      {
        if (pos1.m_axes[i] != pos2.m_axes[i])
        {
          return false;
        }
      }
      for (size_t i = 0; i < 3; ++i)
      {
        if (pos1.m_pose.m_pos[i] != pos2.m_pose.m_pos[i])
        {
          return false;
        }
      }
      if (pos1.m_pose.m_ori != pos2.m_pose.m_ori)
      {
        return false;
      }
      return true;
    }
    bool areEmptyHints(const motion::core::job::TrafoHints& hints) const
    {
      return std::none_of(std::begin(hints.m_hintValid), std::end(hints.m_hintValid), [] (bool valid){ return valid; });
    }
  };

  /// @brief Extends MockJointTrafo to simulate an orientation joint trafo
  /// The mathematical calculation doesn't matter here, it's just necesarry to call the internal axis hint calculattion for 1D orientation
  class MockJointTrafoExt : public test::MockJointTrafo
  {
  public:
    virtual ~MockJointTrafoExt() noexcept = default;
    motion::core::joint_trafo::JntTrafoType getJointTrafoType() const override
    {
      return motion::core::joint_trafo::JntTrafoType::ORIENTATION;
    }
  };

  /// @brief Extends MockJointTrafo to simulate a joint trafo with expected hints
  class MockJointTrafoWithHints : public test::MockJointTrafo
  {
  public:
    MockJointTrafoWithHints()
    {}

    motion::core::joint_trafo::JntTrafoResult bwdTrafo(const ::motion::core::cmd::KinPose& inPosition, ::motion::core::cmd::KinPose& /*outPosition*/, motion::core::joint_trafo::CmdLocalData& /*cmdLocalData*/, const ::motion::core::cmd::AxisInfo* axesInfo = nullptr) const override
    {
      // Check whether hints were expected but not given or vice versa
      if (axesInfo == nullptr)
      {
        auto areHintsExpected = std::find(std::begin(m_hints.m_hintValid), std::end(m_hints.m_hintValid), true) != std::end(m_hints.m_hintValid);
        return areHintsExpected ? motion::core::joint_trafo::JntTrafoResult::ERR_PARAMETER_INVALID_VALUE : motion::core::joint_trafo::JntTrafoResult::STS_OK;
      }

      for (size_t i = 0; i < motion::core::MAX_AXES_PER_KIN; ++i)
      {
        // Check if hints are given exactly for the axes for which we expect them
        if (m_hints.m_hintValid[i] != (axesInfo[i] == motion::core::cmd::AxisInfo::TRAFO_META_HINT))
        {
          return motion::core::joint_trafo::JntTrafoResult::ERR_NOK;
        }
        // Check if hints have expected values
        if (m_hints.m_hintValid[i])
        {
          if (inPosition.m_axes[i] != m_hints.m_values[i])
            return motion::core::joint_trafo::JntTrafoResult::ERR_NOK;
        }
      }
      return motion::core::joint_trafo::JntTrafoResult::STS_OK;
    }

    void setHints(motion::core::job::TrafoHints hints)
    {
      m_hints = hints;
    }

    motion::core::IAmCreatable* createNew() const override
    {
      auto* trafo = new MockJointTrafoWithHints();
      trafo->setHints(m_hints);
      return trafo;
    }

  private:
    motion::core::job::TrafoHints m_hints {};  // ground truth for expected hints in bwdTrafo
  };

  // some test environment (including initialization in the constructor)
  struct TestEnv
  {
    test::MockJointTrafo m_jntTrafo;
    motion::core::joint_trafo::ParamValues m_param {};
    test::MockKinObject m_kinObj;
    motion::core::IObjPtr m_iObj {&m_kinObj};
    motion::core::job::JobObjMCS m_jointTrafoJobObj;
    motion::core::KinStartPos m_startPosContainer {};
    motion::core::cmd::CmdTargetKinPose m_targetPoseContainer {};
    motion::core::ObjKinData m_kinDataContainer;
    motion::core::ObjKinCfg m_kinCfgContainer;
    motion::core::cmd::OptMCS  m_mcsContainer;
    motion::core::job::JobDataHandler m_handler;
    motion::core::job::JobList m_prepareJobList;
    motion::core::cmd::KinPose m_basePos;
    motion::core::KinematicsPos m_input;
    motion::core::KinematicsPos m_work;
    motion::core::JointTrafoCapabilities m_jtCapa;
    MockCmdKinWithHintInfluence m_cmd;
    test::MockCmdFrame m_frame;
    motion::core::ICmdPtr m_cmdPtr;
    MockGeometryReadWithPoses m_mockGeoRead;
    motion::core::IGeometryReadPtr m_geoIF;
    motion::core::OriMode1DJD m_oriMode1D {};
    const motion::core::KinPoseCapMCSJD* m_capabilitiesMCS {};
    const motion::core::KinPoseCapWCSJD* m_capabilitiesWCS {};
    motion::core::KinPoseCapACSJD m_kinPoseCapACS {};
    // set this just if BASE POW is not called
    bool m_simulateBaseInits {false};
    motion::core::KinPoseCapMCSJD m_kinPoseCapMCS {};
    motion::core::KinPoseCapWCSJD m_kinPoseCapWCS {};
    motion::core::ForbidWCSCommandingJD m_forbidWCSCmd {};

    /// @brief Constructor
    TestEnv();

    /// @brief Initialize all containers and the JobObject
    /// @param[in]  test            Pointer to the test
    /// @return S_OK or error
    HRESULT init(xTST_Test* test);

    /// @brief Reset MCS containers and internal data of the JobObject
    /// @param[in]  test            Pointer to the test
    /// @return S_OK or error
    HRESULT resetMCS(xTST_Test* test);
  };

private: // methods
  void setExpectedTrafoHints(motion::core::job::TrafoHints hints) const;
  void setExpectedActiveTrafoHints(TestEnv& env, motion::core::job::TrafoHints hints) const;

  /// @brief Get access to the test joint trafo mockup in the ObjectFactory (which will be used for later calls)
  /// @return access to the test joint trafo mockup in the ObjectFactory (which will be used for later calls)
  test::MockJointTrafo* getTestTrafoPtr() const;

};

