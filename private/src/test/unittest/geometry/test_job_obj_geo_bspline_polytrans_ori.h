#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/base/interface/i_obj_factory.h"
#include "motion/kinematics/interface/i_orientation_curve.h"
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
      class JobObjGeoBSplinePolytransOri;
      class IJobDataHandler;
      class IJobList;
    }
    //namespace orientation
    //{
    //  class IOrientationCurve;
    //  enum class OrientationResult;
    //}
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjGeoSlerpOri.
class TestJobObjGeoBSplineOri : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeoBSplineOri() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeoBSplineOri() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjGeoBSplinePolytransOri");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeoBSplinePolytransOri. Math is checked in motion.lib.kinematics");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JK);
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

private: // mockup

  /// @brief Mockup for the orientation curve object
  class MockOrientationCurve : public motion::core::orientation::IOrientationCurve
  {
  public: //
    MockOrientationCurve() = default;
    virtual ~MockOrientationCurve() noexcept = default;
    motion::core::orientation::OrientationResult prepare(const std::vector<motion::core::orientation::OrientationCurveBoundCond>& /*condList*/, const double /*curveParMax*/) override { return motion::core::orientation::OrientationResult::ERR_NOK; };
    motion::core::orientation::OrientationResult getOri(const double /*way*/, motion::core::cmd::OrientationT& /*ori*/) const override {return motion::core::orientation::OrientationResult::ERR_NOK;};
    motion::core::orientation::OrientationResult getOriDeriv(const double /*way*/, motion::core::math::DerivOrder /*deriv*/, motion::core::cmd::OriAndOriDerivs& /*ori*/) const override { return motion::core::orientation::OrientationResult::ERR_NOK; };
    motion::core::orientation::OrientationResult getWayMax(double& /*wayMax*/) const override {return motion::core::orientation::OrientationResult::ERR_NOK;};
  };    

private: // data

  motion::core::job::IJobDataHandler* m_handler {};       ///< data handler
  motion::core::job::IJobList* m_list {};                 ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;///< object factory for job list and job data handler
  motion::core::IGeometryReadWritePtr m_iGeoItfPtr;       ///< INPUT: get access to GeometryHandler via this interface
  double m_pathLength{};                                  ///< (geometry interface OUTPUT): the length of the path
  test::MockKinObject m_mockObj;                          ///< mock of kinematics object;
  motion::core::IObjPtr m_objPtr {&m_mockObj};            ///< OUTPUT: dummy object

private: // methods

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for the geometry part position interface.
  /// @return  S_OK, when the test was successful
  HRESULT geoOriInterfaceTest();

};

