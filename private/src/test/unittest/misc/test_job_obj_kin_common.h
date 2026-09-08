#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_job_obj_kin_common.h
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
//! the common kinematics job object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "misc/job_obj_kin_common.h"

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
//! @class TestJobObjKinCommon
//! Test class for the common kinematics job object.
class TestJobObjKinCommon : public xTST_Test2
{
public:
  //! @brief Constructor
  TestJobObjKinCommon() = default;
  //! @brief Destructor
  virtual ~TestJobObjKinCommon() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.KinCommon");
  TEST_DECLARE_DESCRIPTION("Test of common kinematics job object");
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

  class TestCmd : public test::MockCmdKin
  {
  public:
    virtual ~TestCmd( ) noexcept = default;
    motion::core::job::JobResult runGeometryJobList( double /*length*/ ) override { return m_result; }
    motion::core::job::JobResult runBwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inputCOS*/, motion::core::cmd::CoordSys /*outputCOS*/) final {outputPos = inputPos; return m_jobResult;}

    //! @brief set result of runGeometryJobList()
    void setResult( motion::core::job::JobResult res ) { m_result = res; }

    //! @brief set result of runBwdTrafoJobList()
    void setBwdTrafoResult(motion::core::job::JobResult res)
    {
      m_jobResult = res;
    }
  private:
    motion::core::job::JobResult m_result{ motion::core::job::JobResult::ERR_NOK };
    motion::core::job::JobResult m_jobResult {motion::core::job::JobResult::STS_OK};
  };

  class TestGeoRW : public test::MockGeometryReadWrite
  {
  public:
    virtual ~TestGeoRW() noexcept = default;
    ::motion::core::job::JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& newKinPose) final
    {
      m_kinEndPose = newKinPose;
      return m_jobResult;
    }

    ::motion::core::job::JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& newKinPose) final
    {
      m_kinStartPose = newKinPose;
      return m_jobResult;
    }

    ::motion::core::job::JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& kinPose) const final
    {
      kinPose = m_kinEndPose;
      return m_jobResult;
    }

    ::motion::core::job::JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& kinPose) const final
    {
      kinPose = m_kinStartPose;
      return m_jobResult;
    }

  private:
    ::motion::core::cmd::KinPose m_kinEndPose {}; ///< kinematics end pose
    ::motion::core::cmd::KinPose m_kinStartPose {}; ///< kinematics start pose

  };

private: // data

  motion::core::job::JobObjKinCommon *m_jobObjKinCommon{ };   //!< test subject


private: // methods

  //! @brief do some test cases, that result in errors
  //! @return  S_OK, when the test was successful.
  HRESULT doErrorTests( );

  //! @brief do a test, that result works
  //! @return  S_OK, when the test was successful.
  HRESULT doGoodTest( );

  //! @brief Test for simple things.
  //! @return  S_OK, when the test was successful
  HRESULT simpleTest();

  //! @brief Test for diagnoses in Bwd trafo
  //! @return  S_OK, when the test was successful
  HRESULT doBwdTrafoDiaTest();

  /// @brief Test for suppressCheckAxisPosLimits functionality
  /// @return  S_OK, when the test was successful
  HRESULT testSuppressCheckAxisPosLimits();
};

