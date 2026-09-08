// ---------------------------------------------------------------------------
//
//! @file       test_trajectory_helper.cpp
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
//! This header file is part of the motion library and implements the tests for 
//! the trajectory helper for the ipo IVAJ.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <cmath>

#include "ipo/ivaj/trajectory_helper.h"
#include "test_trajectory_helper.h"

#include "mockup_pool.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"



REGISTER_TEST(TestTrajectoryHelper);
REGISTER_TEST_TO_GROUP(TestTrajectoryHelper, IpoIVAJ);
REGISTER_TEST_TO_GROUP(TestTrajectoryHelper, AutoTest);


using namespace motion::core::job;


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


std::vector<TestTrajectoryHelper::TestCases> TestTrajectoryHelper::s_testCases {
  // name                                     dist   velStart  velEnd  velMax  accMax  decMax  testWay  expVel
  {L"1.1 pure acceleration, check start",     6.4,     0.2,     7.0,    7.0,    3.0,    2.0,     0.0,    0.2 },
  {L"1.2 pure acceleration, check end",       6.4,     0.2,     7.0,    7.0,    3.0,    2.0,     6.4,    6.2 },
  {L"1.3 pure acceleration, check middle",    6.4,     0.2,     7.0,    7.0,    3.0,    2.0,     1.7,    3.2 },

  {L"2.1 pure deceleration, check start",     6.4,     7.0,     0.2,    7.0,    2.0,    3.0,     0.0,    6.2 },
  {L"2.2 pure deceleration, check end",       6.4,     7.0,     0.2,    7.0,    2.0,    3.0,     6.4,    0.2 },
  {L"2.3 pure deceleration, check middle",    6.4,     7.0,     0.2,    7.0,    2.0,    3.0,     4.7,    3.2 },

  {L"3.1 2 phases, check start",             14.25,    0.5,     1.0,    4.0,    2.0,    0.5,     0.0,    0.5 },
  {L"3.2 2 phases, check end",               14.25,    0.5,     1.0,    4.0,    2.0,    0.5,    14.25,   1.0 },
  {L"3.3 2 phases, check velMax",            14.25,    0.5,     1.0,    4.0,    2.0,    0.5,     3.0,    3.5 },
  {L"3.4 2 phases, check velMax==velLimit",  14.25,    0.5,     1.0,    3.5,    2.0,    0.5,     3.0,    3.5 },

  {L"4.1 3 phases, check start",             17.75,    0.5,     1.0,    3.5,    2.0,    0.5,     0.0,    0.5 },
  {L"4.2 3 phases, check end",               17.75,    0.5,     1.0,    3.5,    2.0,    0.5,    17.75,   1.0 },
  {L"4.3 3 phases, check velMax",            17.75,    0.5,     1.0,    3.5,    2.0,    0.5,     5.0,    3.5 },
};




HRESULT TestTrajectoryHelper::doTest()
{
  log(L"\n\n----------------------------------------------------------------");
  log(L"\n  Test the trajectory helper for ipo IVAJ");
  log(L"\n----------------------------------------------------------------");

  HRESULT res = S_OK;

  for (const auto& test : s_testCases)
  {
    res |= doSingleTest(test);
  }

  log(L"\n");
  return res;
}

HRESULT TestTrajectoryHelper::doSingleTest(const TestCases& test)
{
  log(L"\n\n<BLUE><b>Running test case %ls</b></BLUE>", test.m_name);

  TrajectoryHelper trajHlp;

  log(L"\nrunning init...");
  RETURN_TEST_RESULT(trajHlp.init(test.m_targDist, test.m_velStart, test.m_velEnd, test.m_velMax, test.m_accMax, test.m_decMax), L"\nUnexpected error!", true);

  log(L"\nget velocity at way=%0.2f...", test.m_testWay);
  LOG_TEST_RESULT_FLT(trajHlp.getVel(test.m_testWay), L"\nUnexpected velocity received!", test.m_expVel, motion::core::STD_EPS);

  log(L"\ncheck total way...");
  LOG_TEST_RESULT_FLT(trajHlp.getTotalWay(), L"\nUnexpected total way received!", test.m_targDist, motion::core::STD_EPS);

  return S_OK;
}

