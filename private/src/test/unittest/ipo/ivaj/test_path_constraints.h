#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "motion/jobs/defines/job_data_defs.h"
#include "mockup_pool.h"

#include "ipo/ivaj/raw_ipo_ivaj_defs.h"
#include "ipo/ivaj/trajectory_helper.h"



// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------
typedef std::function<motion::core::job::JobResult(double way, ::motion::core::cmd::KinPose& kinPos, size_t der, bool pullOnBnd)> GeoFunctDer;

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! @class TestPathConstraints
//! Component test class for the calculation class of the path constraints for raw ipo
class TestPathConstraints : public xTST_Test2
{
public:
  //! @brief Constructor
  TestPathConstraints() = default;
  //! @brief Destructor
  virtual ~TestPathConstraints() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("IpoIVAJ.PathConstraints");
  TEST_DECLARE_DESCRIPTION("Test of the calculation class of the path constraints for raw ipo");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JUK);
  //TEST_DECLARE_SUBSTITUTE_EMAIL();

  //! @brief   main test function
  //! @return  S_OK, when the test was successful
  HRESULT doTest();

private:  // types

  //! @brief mockup for the geometry read interface, providing a configurable curvature for the second derivative
  class TestMockGeoRead : public test::MockGeometryRead
  {
  public:
    TestMockGeoRead() = default;
    virtual ~TestMockGeoRead() noexcept = default;

    ::motion::core::job::JobResult getGeoDerivFromIpoParam(double /*ipoParam*/, ::motion::core::cmd::KinPose& deriv,
                                                            motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1,
                                                            ::motion::core::job::PathReference /*ref*/ = ::motion::core::job::PathReference::PATH_START) override
    {
      deriv = ::motion::core::cmd::KinPose();
      if (order == motion::core::math::DerivOrder::DER_2)
      {
        // the norm of the second derivative corresponds to the curvature of the path (1 / radius)
        deriv.m_pose.m_pos[0] = m_curvature;
      }
      return ::motion::core::job::JobResult::STS_OK;
    }

    //! @brief setter function to set the curvature (norm of the second derivative) of the mocked path
    //! @param[in] curvature   curvature of the path (1 / radius); 0.0 means a straight line
    void setMockCurvature(double curvature) { m_curvature = curvature; }

  private:
    double m_curvature {};       //!< curvature of the path, used for the second derivative
  };

  //! @brief structure for data of a single test case of calculation
  struct TestData
  {
    const wchar_t* m_name{};                                  //!< name of the test case
    const double m_way {0.0};                                  //!< way at which everything is to be calculated
    ::motion::core::job::GeoFunct m_geoFunct{};               //!< function pointer to the geometry mockup job list
    GeoFunctDer m_geoFunctDer{};                              //!< lambda function to calculate the position derivatives for test
    const ::motion::core::cmd::KinAxsCfgT m_axisConfig{};     //!< axis configurations
    const ::motion::core::ipo::ZoneLimits m_pathLimitsCmd{};     //!< commanded path limits
    const ::motion::core::ipo::ZoneLimits m_pathLimitsExp{};     //!< commanded path limits
    const double m_targetIpoWay{};                            //!< target ipo way = length of the command
    const bool m_expRes{};                                    //!< expected return value
    const bool m_expResInit{true};                            //!< expected return value from init method
    const double m_accRadialLim{0.0};                         //!< radial acceleration limit (0.0 -> no limitation)
  };

private:  // methods
  //! @brief   run a single test case
  //! @param[in]  test      Data of the test case
  //! @return  S_OK, when the test was successful
  HRESULT runSingleTestCase(const TestData& test);

  //! @brief   prepare a single test case
  //! @param[in]  test      Data of the test case
  //! @return  S_OK, when the preparation of the test case was successful
  HRESULT prepareTestCase(const TestPathConstraints::TestData& test);

  //! @brief   check the results of a single test case
  //! @param[in]   pointData    Position and first three derivatives of all in geometry involved axes at "way" and calculated path constraints
  //! @param[in]  test          Data of the test case
  //! @return  S_OK, when the results were valid
  HRESULT checkResults(::motion::core::job::SinglePointData pointData, const TestPathConstraints::TestData& test);

  //! @brief   check the calculated Axes position and their derivatives
  //! @param[in]   pointData    Position and first three derivatives of all in geometry involved axes at "way" and calculated path constraints
  //! @param[in]   way          Path parameter at which the calculations was be made
  //! @param[in]   geoFunct     Geometry function with derivatives to calculate the expected testdata
  //! @return  S_OK, when the results were valid
  HRESULT checkAxesPositionAndDerivatives(::motion::core::job::SinglePointData pointData, double way, GeoFunctDer geoFunct);

  //! @brief   check the calculated path constraints
  //! @param[in]   pointData      Position and first three derivatives of all in geometry involved axes at "way" and calculated path constraints
  //! @param[in]   pathLimitsCmd  Programmed/Commanded maximum path constraints
  //! @param[in]   pathLimitsExp  Expected calculated maximum path constraints
  //! @return  S_OK, when the results were valid
  HRESULT checkPathConstraints(const ::motion::core::job::SinglePointData pointData, const ::motion::core::ipo::ZoneLimits pathLimitsCmd, const ::motion::core::ipo::ZoneLimits pathLimitsExp);

  //! @brief plot the path constrains for some geometric functions
  //! @return  S_OK, when successful
  HRESULT plotPathConstrains();

  //! @brief plot the path constrains for a given geometric function
  //! @param[in]  geoFunc    the geometry function to plot for
  //! @param[in]  totalWay   the total way of the path
  //! @param[in]  name       the name to of the plot
  //! @return  S_OK, when successful
  HRESULT plotPathConstrains(const motion::core::job::GeoFunct& geoFunc, double totalWay, const wchar_t* name);

  //! @brief factory for geometry function with derivatives (line)
  static GeoFunctDer lineDer(double xE, double yE, double zE = 0.0);

  //! @brief factory for geometry function without derivatives (line)
  static ::motion::core::job::GeoFunct line(double xE, double yE, double zE=0.0);

  //! @brief factory for geometry function with derivatives (circle around (0,0))
  static GeoFunctDer circleDer(double radius);

  //! @brief factory for geometry function without derivatives (circle around (0,0))
  static ::motion::core::job::GeoFunct circle(double radius);

  //! @brief Test the reduction of the path velocity by the radial acceleration limit
  //! @return  S_OK, when the test was successful
  HRESULT testAccRadialLimit();

  //! @brief Test the path constrains when the axis (ACS) part of the raw ipo is suppressed
  //! @return  S_OK, when the test was successful
  HRESULT testSuppressRawIpoACS();

private:  // data
  static const std::vector<TestData> s_testValues;        //!< test data
  ::motion::core::job::TrajectoryHelper m_trajHelper;     //!< trajectory helper to determine maximum path velocity based on a simple VA profile
  TestMockGeoRead m_geoRead;                              //!< mockup for the geometry read interface (curvature/2nd derivative)
  static test::MockAxsCfg m_axs1Cfg;      //!< test axis configuration 1
  static test::MockAxsCfg m_axs2Cfg;      //!< test axis configuration 2
  static test::MockAxsCfg m_axs3Cfg;      //!< test axis configuration 3
  static test::MockAxsCfg m_axs4Cfg;      //!< test axis configuration 4

  static ::motion::core::ipo::ZoneLimits m_pathLimits1; //!< test commanded path limits 1
  static ::motion::core::ipo::ZoneLimits m_pathLimits2; //!< test commanded path limits 2
  static ::motion::core::ipo::ZoneLimits m_pathLimits3; //!< test commanded path limits 3

  const double EPS_AXS_POS_DIFF = 1e-10;  //!< Maximum permissible deviation from calculated axis positions to expected ones.                   
  const double EPS_AXS_DER_DIFF[3] = { 1e-3, 1e-2, 1e-1 };  //!< Maximum permissible deviation from calculated axis derivatives (1., 2., 3.) to expected ones.
  const double EPS_REL_AXS_DER_DIFF[3] = { 1e-5, 1e-4, 1e-3 };  //!< Maximum permissible relative deviation from calculated axis derivatives (1., 2., 3.) to expected ones.
  const double EPS_REL_PATH_CONST[3] = { 1e-5, 1e-4, 1e-3 };    //!< Maximum permissible relative tolerance between calculated and expected path constraints (epsVel, epsAcc, epsJrk)  

};
