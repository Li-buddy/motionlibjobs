#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "xTST_Test.h"
#include "motion/jobs/geometry/i_reparametrization.h"

#include "motion/jobs/interface/i_geo_bspline_polytrans_ori.h"
#include "motion/kinematics/interface/i_orientation_curve.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

constexpr double NUM_WAY_EPS = 1E-4;
constexpr double NUM_DER1_EPS = 0.1;
constexpr double NUM_DER2_EPS = 0.1;
constexpr double NUM_DER3_EPS = 5.0;

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjGeoBase.
class TestReparametrization : public xTST_Test2
{
public:
  /// @brief Constructor
  TestReparametrization() = default;
  /// @brief Destructor
  virtual ~TestReparametrization() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Geometry.Reparametrization");
  TEST_DECLARE_DESCRIPTION("Test of reparametrization class");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JUK);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RM);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // classes

private: // types

  /// @brief type for expected par1 <-> par2 and derivPar1 <-> derivPar2 relations
  struct ParAndKinPoseDerivsPair
  {
    double m_par1 {};
    double m_par2 {};
    std::optional<::motion::core::cmd::KinPoseDerivs> m_kinPoseDerivsPar1 {};
    std::optional<::motion::core::cmd::KinPoseDerivs> m_kinPoseDerivsPar2 {};
  };

  /// @brief structure for a single test case
  struct TestCase
  {
    const wchar_t* m_name {};                                       ///< name of the test case
    double m_par1Max {};                                            ///< maximal par1
    ::motion::core::geo::GeoKinPoseDerivFunc m_kinPoseFunc {};      ///< kinPose and derivative function for the test case
    ::motion::core::cmd::KinPoseInfo m_kinPoseInfo {};              ///< set kinPoseInfo for kinPoseFunction
    double m_rotToLinConv {2.0};                                    ///< rot to lin conversion factor
    double m_par2MaxExp {};                                         ///< expected maximal par2
    std::vector<ParAndKinPoseDerivsPair> m_parAndDerivsPairListExp {};       ///< list of expected paraeter pairs par1 <-Repara-> par2 and list of expected kinPoseDerivs pairs kinPoseDerivsPar1 <-Repara-> kinPoseDerivsPar2
    bool m_expLinRepara {true};                                      ///< expect a linear reparametrization
    bool m_doCheckNumerically {true};                                ///< check parameter reparametrization and derivatives reparametrization by numerically calculations
    size_t m_nmbNumStps {100};                                       ///< number of equidistant test steps for numerically recalculation of reparametrization
    bool m_doPlot {false};                                           ///< plot results?
  };

private: // methods

  /// @brief init TestCases
  /// @return  S_OK, when the test was successful
  HRESULT initTestCases();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest(const TestCase& tC);

  /// @brief error test for code coverage
  /// @return  S_OK, when the test was successful
  HRESULT errorTest();

  /// @brief miscellaneous test for code coverage
  /// @return  S_OK, when the test was successful
  HRESULT miscTest();

  /// @brief function for additional checks by comparing with numerical calculated results
  /// @param reparaObject   reparametrization object to be check
  /// @param tC             test case data
  /// @return   S_OK, when the test was successful
  HRESULT checkNumericallyAndPlot(const ::motion::core::geo::IReparametrization& reparaObject, const TestCase& tC);

  /// @brief Calc numerical kinPose derivatives by backward difference between kPAD2 and kPAD1
  /// @param kPAD1      last kinPoseDerivs
  /// @param kPAD2      current kinPoseDerivs to be calculated
  /// @param stepSize   stepSize
  void kinPoseDerivNumerical(const ::motion::core::cmd::KinPoseAndDerivs& kPAD1, ::motion::core::cmd::KinPoseAndDerivs& kPAD2, const double stepSize);

private: // data

  std::unique_ptr<::motion::core::orientation::IOrientationCurve> m_splineIpoForTestCase {::motion::core::orientation::getCumulativeBSplineOrientationInterpolationObject()};   ///< helper object for nonlinear ori tests
  std::vector<TestCase> m_testCases;         ///< all pos test cases

};

