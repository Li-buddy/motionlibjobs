#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "misc/job_obj_sls_move_direct.h"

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


/// @brief Test class for the save limited speed job object.
class TestJobObjSLS : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjSLS() = default;
  /// @brief Destructor
  virtual ~TestJobObjSLS() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.SLS.MoveDirect");
  TEST_DECLARE_DESCRIPTION("Test for save limited speed for move direct");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_LK);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JUK);

  /// @brief Init necessary motion system objects on test call.
  /// @return S_OK, when initialization successful. 
  HRESULT doInit();

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Free memory of allocated objects in doInit() test function.
  /// @return S_OK, when deletion successful.
  HRESULT doEnd();

private: // types

  class TestGeoR : public test::MockGeometryRead
  {
  public:
    virtual ~TestGeoR() noexcept = default;
    ::motion::core::job::JobResult getGeoDerivFromIpoParam(double /*ipoParam*/, ::motion::core::cmd::KinPose& deriv, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) final
    {
      deriv = m_kinPoseDer1;
      return m_jobResult;
    }
    void setJobResult(::motion::core::job::JobResult res)
    {
      m_jobResult = res;
    }
    void setKinPoseDer1(const ::motion::core::cmd::KinPose &kinPoseDer1)
    {
      m_kinPoseDer1 = kinPoseDer1;
    }

  private:
    ::motion::core::cmd::KinPose m_kinPoseDer1 {}; ///< kinematics tangent
  };

private: // data

  motion::core::job::JobObjSLSMoveDirect* m_jobObjSLS {};   ///< test subject

private: // methods

  /// @brief do some test cases, that result in errors
  /// @return  S_OK, when the test was successful.
  HRESULT doErrorTests( );

  /// @brief do a test, that result works
  /// @return  S_OK, when the test was successful.
  HRESULT doGoodTest( );

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();
};

