// ---------------------------------------------------------------------------
//
//! @file       test_zone_cluster.cpp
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
//! the zone cluster helper for the ipo IVAJ.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <cmath>

#include "ipo/ivaj/zone_cluster.h"
#include "test_zone_cluster.h"

#include "mockup_pool.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"



REGISTER_TEST(TestZoneCluster);
REGISTER_TEST_TO_GROUP(TestZoneCluster, IpoIVAJ);
REGISTER_TEST_TO_GROUP(TestZoneCluster, AutoTest);


using namespace motion::core::job;


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


std::vector<TestZoneCluster::TestCases> TestZoneCluster::s_testCases {
  // name                                        Way    start zones                               expected zones 
  {L"1 single zone",                             3.5,   { 1.5 },                                     { 1.5 } },
  {L"2 three zones with equal velocity",         3.5,   { 1.5, 1.5, 1.5 },                           { 1.5 } },
  {L"3 three zones with different velocity",     3.5,   { 1.5, 1.0, 1.5 },                           { 1.5, 1.0, 1.5} },
  {L"4 three zones with one cluster",            3.5,   { 1.5, 1.0, 1.001 },                         { 1.5, 1.0} },
  {L"5 five zones with two clusters",            3.5,   { 1.5, 1.499, 1.0, 1.001, 0.995 },           {1.499, 0.995} },
  {L"6 eight zones with overlapping clusters",   3.5,   { 1.0, 0.998, 1.003, 0.996, 0.990, 0.988, 0.962, 0.963 },  {0.988, 0.962} },
  //                                 Clusters:            xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx  yyyyyyyyyyyy                  
  {L"10 ten zones become one because of length",  0.02,  {1.5, 1.4, 1.0, 1.6, 1.7, 1.5, 1.4, 1.0, 1.6, 1.7}, {1.0}},
  {L"11 nine zones become two because of length", 0.07,  {1.5, 1.55, 1.45, 1.6, 1.4, 1.6, 1.45, 1.55, 1.5}, {1.45, 1.4}},
};




HRESULT TestZoneCluster::doTest()
{
  log(L"\n\n----------------------------------------------------------------");
  log(L"\n  Test the zone cluster helper for ipo IVAJ");
  log(L"\n----------------------------------------------------------------");

  HRESULT res = S_OK;

  for (const auto& test : s_testCases)
  {
    res |= doSingleTest(test);
  }

  log(L"\n");
  return res;
}

HRESULT TestZoneCluster::doSingleTest(const TestCases& test)
{
  log(L"\n\n<BLUE><b>Running test case %ls</b></BLUE>", test.m_name);

  test::MockZoneManager zoneMgr;
  log(L"\nprepare test case...");
  std::size_t cnt = 0;
  for (const auto& vel : test.m_zoneVel)
  {
    ::motion::core::ipo::Zone zone;
    zone.m_effectiveLimits.m_wayStart = cnt * test.m_zoneWay / static_cast<double>(test.m_zoneVel.size());
    zone.m_effectiveLimits.m_dWay = test.m_zoneWay / static_cast<double>(test.m_zoneVel.size());
    zone.m_effectiveLimits.m_wayEnd = zone.m_effectiveLimits.m_wayStart + zone.m_effectiveLimits.m_dWay;
    zone.m_effectiveLimits.m_velMax = vel;
    zoneMgr.pushBackZone(zone);
    log(L"\n  add zone vel=%0.3f (way %0.3f-%0.3f)...", vel, zone.m_effectiveLimits.m_wayStart, zone.m_effectiveLimits.m_wayEnd);
    ++cnt;
  }

  ZoneCluster cluster;
  log(L"\nrunning mergeZones()...");
  cluster.mergeZones(&zoneMgr);

  log(L"\ncheck result...");
  std::size_t idx = 0;
  double wayStart = 0.0;
  for (const auto& vel : test.m_expZoneVel)
  {
    auto zone = zoneMgr.getZoneOfCmd(idx);
    RETURN_TEST_RESULT_SET_PTR(zone, L"\nDid not found a zone in the zone manager, but expected one!");
    log(L"\n  expected zone vel=%0.3f, found zone vel=%0.3f (way %0.3f-%0.3f)...", vel, zone->m_effectiveLimits.m_velMax, zone->m_effectiveLimits.m_wayStart, zone->m_effectiveLimits.m_wayEnd);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_velMax, L"\nUnexpected velocity found!", vel, ::motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_wayStart, L"\nUnexpected way start found!", wayStart, ::motion::core::STD_EPS);
    wayStart = zone->m_effectiveLimits.m_wayEnd;
    ++idx;
  }
  log(L"\ncheck end of zones...");
  LOG_TEST_RESULT_PTR(zoneMgr.getZoneOfCmd(idx), L"\nUnexpected additional zones found in zone manager!", nullptr);
  LOG_TEST_RESULT_FLT(wayStart, L"\nUnexpected total way found!", test.m_zoneWay, ::motion::core::STD_EPS);

  return S_OK;
}

