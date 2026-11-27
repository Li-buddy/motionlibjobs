#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_raw_ipo_ivaj.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and defines the tests for
//! the raw ipo for the ipo IVAJ.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "ipo/ivaj/i_path_constrains.h"
#include "ipo/ivaj/i_zone_refinement.h"
#include "ipo/ivaj/i_trajectory_helper.h"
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
//! @class TestRawIpoIVAJ
//! Test class for the raw ipo for the ipo IVAJ.
class TestRawIpoIVAJ : public xTST_Test2
{
public:
  //! Constructor
  TestRawIpoIVAJ() = default;
  //! Destructor
  virtual ~TestRawIpoIVAJ() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("IpoIVAJ.RawIpo");
  TEST_DECLARE_DESCRIPTION("Test of the raw ipo for the ipo IVAJ");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  //! @brief   main test function for running all tests
  //! @return  S_OK, when tests were successful
  HRESULT doTest( );


private: // types

  //! @brief Mockup for the PathConstrains sub class
  class TestPathConstrains : public ::motion::core::job::IPathConstrains
  {
  public:
    TestPathConstrains() = default;
    virtual ~TestPathConstrains() noexcept = default;
    bool init(const ::motion::core::job::GeoFunct& /*geoFunct*/, const ::motion::core::cmd::KinAxsCfgT& /*axisConfig*/, const motion::core::cmd::DynamicLimitsT* /*axisDynFact*/, ::motion::core::ipo::ZoneLimits& /*pathLimits*/,
              double /*accRadialLim*/, bool /*suppressRawIpoACS*/, ::motion::core::job::ITrajectoryHelper* /*trjHelper*/, ::motion::core::job::IGeometryRead* /*geoRead*/, std::uint32_t /*mainDiag*/, motion::core::dia::IDia* /*diagnosis*/) final {return true;}
    bool calculate(double way, ::motion::core::job::SinglePointData& data) final;
    void setAxisConfig(const ::motion::core::cmd::KinAxsCfgT& /*axisConfig*/) final {}

    //! @brief set a position at which an error should returned
    void setErrorPos(double way) { m_way = way; }
  private:
    double m_way {1000};
  };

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

  //! @brief Mockup for the ZoneRefinement sub class
  class TestZoneRefinement : public ::motion::core::job::IZoneRefinement
  {
  public:
    TestZoneRefinement() = default;
    virtual ~TestZoneRefinement() noexcept = default;
    void init(const::motion::core::cmd::KinAxsCfgT& /*axisConfig*/, bool /*suppressRawIpoACS*/) final {}
    ::motion::core::job::FindWaySplitResult findWaySplit(double wayStart, double wayEnd, const ::motion::core::job::ZoneData& zone, double& waySplit) final;

    //! @brief set a position at which an error should returned
    void setErrorPos(double way) { m_way = way; }
    //! @brief set a split size until which a split (in the middle) should returned
    void setSplitSize(double size) { m_size = size; }
  private:
    double m_way {1000};    //!< way at which generate an error
    double m_size {1};      //!< minimum split size
  };

  //! @brief test structure
  struct TestCaseStruct
  {
    const wchar_t* m_name {};       //!< name of the test case
    double m_pathLength {};         //!< path length of the test case
    motion::core::job::GeoFunct m_geoFunc {};   //!< geometry function for the test case
    std::size_t m_expZonesCnt {};   //!< number of expected zones
  };

  //! @brief plot test structure
  struct PlotTestCaseStruct
  {
    const wchar_t* m_name {};       //!< name of the test case
    double m_pathLength {};         //!< path length of the test case
    motion::core::job::GeoFunct m_geoFunc {};   //!< geometry function for the test case
    motion::core::cmd::DynamicLimitsT m_pathLimits;   //!< INPUT:  path limits
  };

  //! @brief limited axis config test structure
  struct LimitedTestCaseStruct
  {
    const wchar_t* m_name {};                         ///< name of the test case
    bool m_useLimAxsLimits{};                         ///< do a test with limited axis limits?
    double m_pathLength {};                           ///< path length of the test case
    motion::core::job::GeoFunct m_geoFunc {};         ///< geometry function for the test case
    motion::core::ipo::ZoneLimits m_zoneLimits;       ///< zone limits
    motion::core::cfg::AxsLimT m_axesCfg[2];          ///< axes limit configuration for 2 axis
    motion::core::cfg::AxsLimT m_axesCfgLim[2];       ///< limitedaxes limit configuration for 2 axis
    motion::core::ipo::ZoneLimits m_expEffZoneLimits; ///< expected limits for the zone
  };

  //! @brief plot data structure
  struct PlotDataStructSub
  {
    std::vector<double> m_vel;      //!< velocity
    std::vector<double> m_acc;      //!< acceleration
    std::vector<double> m_dec;      //!< deceleration
    std::vector<double> m_jrkAcc;   //!< acceleration jerk
    std::vector<double> m_jrkDec;   //!< deceleration jerk
  };

  //! @brief plot data structure
  struct PlotDataStruct
  {
    PlotDataStructSub m_pathConstrains;   //!< data of the path constrains
    PlotDataStructSub m_zoneConstrains;   //!< data of the created zones
    double m_stepSize{};                  //!< step size of interpolation (dWay)
  };

private: // variables

  static const std::vector<TestCaseStruct> s_testCases;             //!< test cases
  static const std::vector<PlotTestCaseStruct> s_plotTestCases;     //!< plot test cases
  static const std::vector<LimitedTestCaseStruct> s_AxsLimTestCases; ///< test cases with limited axes configuration limits
  const double m_cycleTimeDummy {0.002};                             ///< dummy cycle time

private: // methods

  /// @brief   test of the raw ipo IVAJ with limited axis limits
  /// @return  S_OK, when tests were successful
  HRESULT axsCfgLimTest();

  //! @brief   test of the raw ipo for the ipo IVAJ with typical usage
  //! @return  S_OK, when tests were successful
  HRESULT usageTest();

  //! @brief   test of the raw ipo with a suppressed axis (ACS) part (with and without radial acceleration limit)
  //! @return  S_OK, when tests were successful
  HRESULT suppressRawIpoACSTest();

  //! @brief   check the created zones
  //! @param[in]  test      the test data
  //! @param[in]  zoneMgr   the zone manager, that holds the zones
  //! @return  S_OK, when tests were successful
  HRESULT checkZones(const TestCaseStruct& test, motion::core::ipo::IZoneManager* zoneMgr);

  //! @brief   count the number of zones
  //! @param[in]  zoneMgr   the zone manager, that holds the zones
  //! @return  number of zones
  static std::size_t countZones(motion::core::ipo::IZoneManager* zoneMgr);

  /// @brief   set the data for the initial zone
  /// @param[in]  zoneMgr   the zone manager, that holds the zones
  /// @param[in]  pathLimits      command limits
  /// @param[in]  startWay        start way
  /// @param[in]  endWay          end way
  void setZoneInitial(test::MockZoneManager &zoneMgr, ::motion::core::ipo::ZoneLimits pathLimits, double startWay, double endWay);

  //! @brief   fail function tests
  //! @return  S_OK, when tests were successful
  HRESULT doFailTest();

  //! @brief   test without any axes
  //! @return  S_OK, when tests were successful
  HRESULT noAxesTest();

  //! @brief   plot and export the created zones
  //! @return  S_OK, when successful
  HRESULT plotAndExportZones();

  //! @brief   generate the plot data
  //! @param[in]  test    test case data
  //! @param[out] result  generated plot data
  //! @return  S_OK, when successful
  HRESULT getPlotData(const PlotTestCaseStruct& test, struct PlotDataStruct& result);

  //! @brief   get the limits of a zone (identified by its way)
  //! @param[in]  zoneMgr  zone manager, that holds all the zones
  //! @param[in]  way      absolute way to identify the requested zone
  //! @param[out] result   add limits of the zone here
  //! @return  S_OK, when successful
  static void getZoneData(motion::core::ipo::IZoneManager* zoneMgr, double way, PlotDataStructSub& result);

  //! @brief   log out all zones in the zone manager
  //! @param[in]  zoneMgr  zone manager, that holds all the zones
  void showZones(motion::core::ipo::IZoneManager* zoneMgr);

};
