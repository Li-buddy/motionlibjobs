#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "mockup_pool.h"

#include "ipo/ivaj/i_zone_refinement.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

const double PI = 3.141592653589793;

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! @class TestZoneRefinement
//! Component test class for the zone refinement for the raw ipo of the ipo IVAJ.
class TestZoneRefinement : public xTST_Test2
{
public:
  //! @brief Constructor
  TestZoneRefinement() = default;
  //! @brief Destructor
  virtual ~TestZoneRefinement() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("IpoIVAJ.ZoneRefinement");
  TEST_DECLARE_DESCRIPTION("Test the zone refinement for the raw ipo of the ipo IVAJ");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_UJ);
  //TEST_DECLARE_SUBSTITUTE_EMAIL();

  //! @brief   main test function
  //! @return  S_OK, when the test was successful
  HRESULT doTest();

private:  // types
  
  //! @brief structure for data of a single test case of calculation
  struct TestData
  {
    const wchar_t* m_name{};                                  //!< name of the test case
    const double m_wayStart {0.0};                            //!< way at the begin 
    const double m_wayEnd {0.0};                              //!< way at the end
    const ::motion::core::cmd::KinAxsCfgT m_axisConfig{};     //!< axis configurations
    ::motion::core::job::ZoneData m_zone{};             //!< zone data
    const ::motion::core::job::FindWaySplitResult m_expRes{}; //!< expected return value
    const double m_expWaySplit{};                             //!< expected way to split
    const bool m_suppressRawIpoACS{false};                    //!< true: the axis related (ACS) checks are suppressed
  };

private:  // methods
  //! @brief   run a single test case
  //! @param[in]  test      data of the test case
  //! @return  S_OK, when the test was successful
  HRESULT runSingleTestCase(const TestData& test);

  //! @brief   run a special test case
  //! @param[in]  test      data of the test case
  //! @return  S_OK, when the test was successful
  HRESULT runSpecialTestCasesForPathContrains(TestZoneRefinement::TestData& test);

  //! @brief   run the test cases for the zone split by the radial acceleration limit
  //! @return  S_OK, when the test was successful
  HRESULT runRadialAccTestCases();

private:  // data
  static const std::vector<TestData> s_testValues;        //!< test data
  static test::MockAxsCfg m_axs1Cfg;      //!< test axis configuration 1
  static test::MockAxsCfg m_axs2Cfg;      //!< test axis configuration 2
};
