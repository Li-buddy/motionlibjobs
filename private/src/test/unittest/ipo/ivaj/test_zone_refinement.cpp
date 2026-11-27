#include "stdafx.h"
#include "test_zone_refinement.h"
#include "ipo/ivaj/zone_refinement.h"

#include <cmath>
#include <cstring>

#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"


REGISTER_TEST(TestZoneRefinement);
REGISTER_TEST_TO_GROUP(TestZoneRefinement, IpoIVAJ);
REGISTER_TEST_TO_GROUP(TestZoneRefinement, AutoTest);

using namespace motion::core::job;

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test

const std::vector<TestZoneRefinement::TestData> TestZoneRefinement::s_testValues{
  //    m_name,                      m_wayStart,         m_wayEnd,          m_axisConfig
  {L"test case 1 - a straight y=x no split required",    0.0,         std::sqrt(200) ,  {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
  // m_zone 
   {1,{{0.0,0.0,0.0,0.0,0.0},{{{0.0,{0.70710678,0.0,0.0}},{0.0,{0.70710678,0.0,0.0}},}},2.0},
      {{0.0,0.0,0.0,0.0,0.0},{{{10.0,{0.70710678,0.0,0.0}},{10.0,{0.70710678,0.0,0.0}},}},2.0}},
  // m_expRes,                         m_expWaySplit
   FindWaySplitResult::NO_SPLIT_REQUIRED , 0.0 },

  {L"test case 2 - a circle r=10, Start = (5,7) checkZeroCrossing 1. derivate",  (2*PI*10)*0.4,   (2*PI*10)*0.6,   {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
  // m_zone 
   {1,{{0.0,0.0,0.0,0.0,0.0},{{{-13.0901699,{-0.58778525,0.0809017,0.0}},{1.12214748,{0.80901699,0.058777853,0.0}},}},2.0},
      {{0.0,0.0,0.0,0.0,0.0},{{{-13.0901699,{0.587786252, 0.080901699,0.0}},{12.87785252,{0.809016994,-0.058778525,0.0}},}},2.0}},
      // m_expRes,                         m_expWaySplit
       FindWaySplitResult::SPLIT_REQUIRED , ((2*PI*10)*(0.4+0.6))/2.0 },

  {L"test case 3 - a circle r=10, Start = (5,7) checkZeroCrossing 2. derivate",    (2*PI*10)*0.2,   (2*PI*10)*0.3 ,   {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
   // m_zone 
    {1,{{0.0,0.0,0.0,0.0,0.0},{{{-1.90983006,{-0.95105652,-0.0309017,0.0}},{-2.51056516,{-0.30901699,0.09510565,0.0}},}},2.0},
       {{0.0,0.0,0.0,0.0,0.0},{{{-8.09016994,{-0.95105652, 0.0309017,0.0}},{-2.51056516,{0.30901699,0.09510565,0.0}},}},2.0}},
       // m_expRes,                         m_expWaySplit
        FindWaySplitResult::SPLIT_REQUIRED , ((2*PI*10)*(0.2 + 0.3))/2.0 },

  {L"test case 4 - a circle r=10, Start = (5,7) checkByTaylorExpansion",  0.0 ,   (2*PI*10) ,   {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
   // m_zone 
    {1,{{0.0,0.0,0.0,0.0,0.0},{{{5.0,{0.0,-0.1,0.0}},{7.0,{-1.0,0.0,0.0}},}},2.0},
      {{0.0,0.0,0.0,0.0,0.0},{{{5.0,{0.0,-0.1,0.0}},{7.0,{-1.0,0.0,0.0}},}},2.0}},
   // m_expRes,                         m_expWaySplit
   FindWaySplitResult::SPLIT_REQUIRED , 62.83185307 / 2.0 },

  {L"test case 5 - suppressRawIpoACS: zero crossing of 1. derivate is ignored",  (2*PI*10)*0.4,   (2*PI*10)*0.6,   {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
  // m_zone 
   {1,{{0.0,0.0,0.0,0.0,0.0},{{{-13.0901699,{-0.58778525,0.0809017,0.0}},{1.12214748,{0.80901699,0.058777853,0.0}},}},2.0},
      {{0.0,0.0,0.0,0.0,0.0},{{{-13.0901699,{0.587786252, 0.080901699,0.0}},{12.87785252,{0.809016994,-0.058778525,0.0}},}},2.0}},
   // m_expRes,                          m_expWaySplit,  m_suppressRawIpoACS
    FindWaySplitResult::NO_SPLIT_REQUIRED , 0.0,          true },

  {L"test case 6 - suppressRawIpoACS: taylor expansion check is ignored",  0.0 ,   (2*PI*10) ,   {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
   // m_zone 
    {1,{{0.0,0.0,0.0,0.0,0.0},{{{5.0,{0.0,-0.1,0.0}},{7.0,{-1.0,0.0,0.0}},}},2.0},
      {{0.0,0.0,0.0,0.0,0.0},{{{5.0,{0.0,-0.1,0.0}},{7.0,{-1.0,0.0,0.0}},}},2.0}},
   // m_expRes,                          m_expWaySplit,  m_suppressRawIpoACS
    FindWaySplitResult::NO_SPLIT_REQUIRED , 0.0,          true },

  {L"test case 7 - suppressRawIpoACS: split by different velMax (e.g. from accRadial)",  0.0 ,   10.0 ,   {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
   // m_zone (only the path constrains differ; the axis data are not filled in this mode)
    {1,{{1.0,1.0,1.0,1.0,1.0},{{{0.0,{0.0,0.0,0.0}},{0.0,{0.0,0.0,0.0}},}},1.0},
      {{0.5,1.0,1.0,1.0,1.0},{{{0.0,{0.0,0.0,0.0}},{0.0,{0.0,0.0,0.0}},}},1.0}},
   // m_expRes,                       m_expWaySplit,  m_suppressRawIpoACS
    FindWaySplitResult::SPLIT_REQUIRED , 5.0,          true }
};
test::MockAxsCfg TestZoneRefinement::m_axs1Cfg;
test::MockAxsCfg TestZoneRefinement::m_axs2Cfg;

HRESULT TestZoneRefinement::doTest()
{
  m_axs1Cfg.setLim({ -1, 1, 1, 1, 2, 2, 3, 3 });
  m_axs2Cfg.setLim({ -1, 1, 0.5, 0.5, 1, 1, 1.5, 1.5 });
  log(L"\n------- Test zone refinement for raw ipo  -------\n");
  HRESULT res = S_OK;
  log(L"\n<b>Running single standard test cases ...</b>");

  for (const auto& test : s_testValues)
  {
    res |= runSingleTestCase(test);
  }

  TestZoneRefinement::TestData testPathConstrains = { L"special test case for path constrains : ",  0.0, 10.0 ,  {&TestZoneRefinement::m_axs1Cfg, &TestZoneRefinement::m_axs2Cfg},
    // m_zone 
     {0,{{1.0,1.0,1.0,1.0,1.0},{{{0.0,{0.0,0.0,0.0}},{0.0,{0.0,0.0,0.0}},}},0.0},
        {{0.0,0.0,0.0,0.0,0.0},{{{0.0,{0.0,0.0,0.0}},{0.0,{0.0,0.0,0.0}},}},0.0}},
    // m_expRes,                         m_expWaySplit
     FindWaySplitResult::SPLIT_REQUIRED , 5.0 };

  log(L"\n\n<b>Running special test cases for path contrains ...</b>");
  res |= runSpecialTestCasesForPathContrains(testPathConstrains);

  log(L"\n\n<b>Running test cases for radial acceleration ...</b>");
  res |= runRadialAccTestCases();

  log(L"\n------- End Test ---------\n");
  return res;
}

HRESULT TestZoneRefinement::runSingleTestCase(const TestZoneRefinement::TestData& test)
{
  log(L"\n<b>Running test case %ls ...</b>", test.m_name);

  double waySplit;
  ZoneRefinement zoneRefinement;
  zoneRefinement.init(test.m_axisConfig, test.m_suppressRawIpoACS);
  FindWaySplitResult splitResult = zoneRefinement.findWaySplit(test.m_wayStart, test.m_wayEnd, test.m_zone , waySplit);
  LOG_TEST_RESULT(splitResult, L"\nUnexpected result for return value!", test.m_expRes);
  if (test.m_expRes == FindWaySplitResult::SPLIT_REQUIRED)
  {
    LOG_TEST_RESULT(waySplit, L"\nUnexpected result for the waySplit", test.m_expWaySplit);
  }


  return S_OK;
}

HRESULT TestZoneRefinement::runRadialAccTestCases()
{
  using TangentT = decltype(PathGeoData {}.m_tangent);

  struct RadialAccTestData
  {
    const wchar_t* m_name {};       //!< name of the test case
    double m_accRadialLim {};       //!< radial acceleration limit (0.0: inactive)
    double m_pathVelMax {};         //!< commanded path velocity
    double m_velMax {};             //!< velMax at start and end of the zone (path constrains)
    bool m_valid {};                //!< validity of the path geometry data
    TangentT m_tangentStart {};     //!< tangent at the start of the zone
    TangentT m_tangentEnd {};       //!< tangent at the end of the zone
    double m_curvatureStart {};     //!< curvature at the start of the zone
    double m_curvatureEnd {};       //!< curvature at the end of the zone
    FindWaySplitResult m_expRes {}; //!< expected return value
  };

  // zone [0.0, 1.0] (arc length parametrization); split is always expected in the middle
  const double wayStart = 0.0;
  const double wayEnd = 1.0;
  const double expWaySplit = 0.5;

  const std::vector<RadialAccTestData> testValues {
    {L"radial acc - straight line: no split",
      1.0, 10.0, 10.0, true, TangentT(1.0, 0.0, 0.0), TangentT(1.0, 0.0, 0.0), 0.0, 0.0, FindWaySplitResult::NO_SPLIT_REQUIRED},
    {L"radial acc - circle r=1: boundaries cover the zone, no split",
      1.0, 10.0, 1.0, true, TangentT(1.0, 0.0, 0.0), TangentT(std::cos(1.0), std::sin(1.0), 0.0), 1.0, 1.0, FindWaySplitResult::NO_SPLIT_REQUIRED},
    {L"radial acc - blending (curvature 0 at both ends): split",
      1.0, 10.0, 10.0, true, TangentT(1.0, 0.0, 0.0), TangentT(0.0, 1.0, 0.0), 0.0, 0.0, FindWaySplitResult::SPLIT_REQUIRED},
    {L"radial acc - blending, but radial acc not limiting: no split",
      100.0, 1.0, 10.0, true, TangentT(1.0, 0.0, 0.0), TangentT(0.0, 1.0, 0.0), 0.0, 0.0, FindWaySplitResult::NO_SPLIT_REQUIRED},
    {L"radial acc - blending, radial acc inactive: no split",
      0.0, 10.0, 10.0, true, TangentT(1.0, 0.0, 0.0), TangentT(0.0, 1.0, 0.0), 0.0, 0.0, FindWaySplitResult::NO_SPLIT_REQUIRED},
    {L"radial acc - blending, path geometry data invalid: no split",
      1.0, 10.0, 10.0, false, TangentT(1.0, 0.0, 0.0), TangentT(0.0, 1.0, 0.0), 0.0, 0.0, FindWaySplitResult::NO_SPLIT_REQUIRED},
  };

  for (const auto& test : testValues)
  {
    log(L"\n<b>Running test case %ls ...</b>", test.m_name);

    ZoneData zone {};
    for (SinglePointData* point : {&zone.m_start, &zone.m_end})
    {
      point->m_pathConstrains = {test.m_velMax, 1.0, 1.0, 1.0, 1.0};
      point->m_pathGeoData.m_valid = test.m_valid;
    }
    zone.m_start.m_pathGeoData.m_tangent = test.m_tangentStart;
    zone.m_start.m_pathGeoData.m_curvature = test.m_curvatureStart;
    zone.m_end.m_pathGeoData.m_tangent = test.m_tangentEnd;
    zone.m_end.m_pathGeoData.m_curvature = test.m_curvatureEnd;

    double waySplit {};
    ZoneRefinement zoneRefinement;
    // suppress the axis related checks: only the radial acceleration check is tested here
    zoneRefinement.init({&m_axs1Cfg, &m_axs2Cfg}, true);
    zoneRefinement.initRadialAcc(test.m_accRadialLim, test.m_pathVelMax);
    FindWaySplitResult splitResult = zoneRefinement.findWaySplit(wayStart, wayEnd, zone, waySplit);
    LOG_TEST_RESULT(splitResult, L"\nUnexpected result for return value!", test.m_expRes);
    if (test.m_expRes == FindWaySplitResult::SPLIT_REQUIRED)
    {
      LOG_TEST_RESULT(waySplit, L"\nUnexpected result for the waySplit", expWaySplit);
    }
  }

  return S_OK;
}

HRESULT TestZoneRefinement::runSpecialTestCasesForPathContrains(TestZoneRefinement::TestData& test)
{
  double waySplit;
  ZoneRefinement zoneRefinement;
  zoneRefinement.init(test.m_axisConfig, test.m_suppressRawIpoACS);

  for (auto i = 0; i < 5; ++i)
  {
    switch (i)
    {
      case 0:
        log(L"\n<b>Running test case %ls velMaxStart = velMaxEnd...</b>", test.m_name);
        break;
      case 1:
        log(L"\n<b>Running test case %ls accMaxStart = accMaxEnd...</b>", test.m_name);
        test.m_zone.m_start.m_pathConstrains.m_velMax = 0.0;
        break;
      case 2:
        log(L"\n<b>Running test case %ls decMaxStart = decMaxEnd...</b>", test.m_name);
        test.m_zone.m_start.m_pathConstrains.m_accMax = 0.0;
        break;
      case 3:
        log(L"\n<b>Running test case %ls jrkAccMaxStart = jrkAccMaxEnd...</b>", test.m_name);
        test.m_zone.m_start.m_pathConstrains.m_decMax = 0.0;
        break;
      case 4:
        log(L"\n<b>Running test case %ls jrkDecMaxStart = accDecEnd...</b>", test.m_name);
        test.m_zone.m_start.m_pathConstrains.m_jrkAccMax = 0.0;
        break;
      default:
        break;
    }
    FindWaySplitResult splitResult = zoneRefinement.findWaySplit(test.m_wayStart, test.m_wayEnd, test.m_zone, waySplit);
    LOG_TEST_RESULT(splitResult, L"\nUnexpected result for return value!", test.m_expRes);
    LOG_TEST_RESULT(waySplit, L"\nUnexpected result for the waySplit!", test.m_expWaySplit);
  }

  return S_OK;
}
