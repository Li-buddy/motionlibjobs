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
   FindWaySplitResult::SPLIT_REQUIRED , 62.83185307 / 2.0 }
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

  log(L"\n------- End Test ---------\n");
  return res;
}

HRESULT TestZoneRefinement::runSingleTestCase(const TestZoneRefinement::TestData& test)
{
  log(L"\n<b>Running test case %ls ...</b>", test.m_name);

  double waySplit;
  ZoneRefinement zoneRefinement;
  zoneRefinement.init(test.m_axisConfig);
  FindWaySplitResult splitResult = zoneRefinement.findWaySplit(test.m_wayStart, test.m_wayEnd, test.m_zone , waySplit);
  LOG_TEST_RESULT(splitResult, L"\nUnexpected result for return value!", test.m_expRes);
  LOG_TEST_RESULT(waySplit, L"\nUnexpected result for the waySplit", test.m_expWaySplit);

  return S_OK;
}

HRESULT TestZoneRefinement::runSpecialTestCasesForPathContrains(TestZoneRefinement::TestData& test)
{
  double waySplit;
  ZoneRefinement zoneRefinement;

  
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
