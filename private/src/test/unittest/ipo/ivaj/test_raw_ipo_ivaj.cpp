// ---------------------------------------------------------------------------
//
//! @file       test_raw_ipo_ivaj.cpp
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
//! the raw ipo for the ipo IVAJ.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <string.h>
#include <cmath>

#include "ipo/ivaj/raw_ipo_ivaj.h"

#include "test_raw_ipo_ivaj.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "motion/test/dynamics_helper.h"

#include "motion/base/utility/fpu_helper.h"


REGISTER_TEST(TestRawIpoIVAJ);
REGISTER_TEST_TO_GROUP(TestRawIpoIVAJ, IpoIVAJ);
REGISTER_TEST_TO_GROUP(TestRawIpoIVAJ, AutoTest);


using namespace motion::core::job;


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


GeoFunct Line = [] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  dest.m_axes[0] = way * 0.5;
  dest.m_axes[1] = way * 0.5 * sqrt(3.0);
  return JobResult::STS_OK;
};

GeoFunct Edge = [] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  dest.m_axes[0] = (way < 1.0) ? way : 1.0;
  dest.m_axes[1] = (way < 1.0) ? 0.0 : way - 1.0;
  return JobResult::STS_OK;
};

GeoFunct Circle = [](double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  const double RADIUS = 1.0;
  dest = ::motion::core::cmd::KinPose();
  dest.m_axes[0] = cos(way / RADIUS) * RADIUS;
  dest.m_axes[1] = sin(way / RADIUS) * RADIUS;
  return JobResult::STS_OK;
};


GeoFunct SingleAxisLine = [] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  dest.m_axes[0] = way;
  return JobResult::STS_OK;
};

GeoFunct Line45Degree = [] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  dest.m_axes[0] = way / sqrt(2);
  dest.m_axes[1] = way / sqrt(2);
  return JobResult::STS_OK;
};

const std::vector<TestRawIpoIVAJ::TestCaseStruct> TestRawIpoIVAJ::s_testCases
{
  {L"Line",   2.0,  Line,  1},
  {L"Edge",   2.0,  Edge,  14},
};


const std::vector<TestRawIpoIVAJ::PlotTestCaseStruct> TestRawIpoIVAJ::s_plotTestCases
{
  // name                             length  Geofunc  vel   acc   dec  jrkAcc jrkDec
  {L"1.1 Line, path limited",           2.0,  Line,   {0.4,  0.5,  0.6,  1.2,  1.4}},
  {L"1.2 Line, Y limited",              2.0,  Line,   {0.4,  0.5,  0.6,  1.2,  1.4}},
  {L"2.1 Edge",                         2.0,  Edge,   {0.6,  1.2,  1.5,  3.5,  4.0}},
  {L"3.1 quart Circle, path limited",   1.57, Circle, {0.25, 0.4,  0.5,  1.2,  1.4}},
  {L"3.2 quart Circle, Y limited",      1.57, Circle, {0.6,  1.2,  1.5,  3.5,  4.0}},
  {L"4.1 full Circle, path limited",    6.28, Circle, {0.25, 0.4,  0.5,  1.2,  1.4}},
  {L"4.2 full Circle, Y limited",       2.0*motion::core::math::PI, Circle, {0.6,  1.2,  1.5,  3.5,  4.0}},
};

const std::vector<TestRawIpoIVAJ::LimitedTestCaseStruct> TestRawIpoIVAJ::s_AxsLimTestCases
{
  // name                                       useLimAxsLimit     length   Geofunc          path limits                            axis1 cfg limits            axis2 cfg limits            limited axis1 cfg limits,                  limited axis2 cfg limits                  expected zone Limits (path limits)
  {L"0.1 SingleAxisLine, axsCfg = redAxsCfg",   true,              2.0,     SingleAxisLine,  {0.4, 0.5, 0.6, 1.2, 1.4, 0, 0, 0, 0}, {{-2, 2, 1, 1, 2, 2, 3, 3}, {}},                        {{-2, 2, 1, 1, 2, 2, 3, 3},                {}},                                    {0.4, 0.5, 0.6, 1.2, 1.4, 2, 2, 3, 3 }},
  {L"0.2 SingleAxisLine, axsCfg > redAxsCfg",   true,              2.0,     SingleAxisLine,  {0.4, 0.5, 0.6, 1.2, 1.4, 0, 0, 0, 0}, {{-2, 2, 1, 1, 2, 2, 3, 3}, {}},                        {{-2, 2, 0.8, 0.8, 1.2, 1.2, 2.3, 2.3},    {}},                                    {0.4, 0.5, 0.6, 1.2, 1.4, 2, 1.2, 3, 2.3 }},
  {L"0.3 SingleAxisLine, reduce path limits",   true,              2.0,     SingleAxisLine,  {0.4, 0.5, 0.6, 1.2, 1.4, 0, 0, 0, 0}, {{-2, 2, 1, 1, 2, 2, 3, 3}, {}},                        {{-2, 2, 0.2, 0.2, 0.3, 0.4, 0.5, 0.6},    {}},                                    {0.2, 0.3, 0.4, 0.5, 0.6, 2, 0.4, 3, 0.6 }},
  {L"0.4 SingleAxisLine, no redAxsCfg",         false,             2.0,     SingleAxisLine,  {0.4, 0.5, 0.6, 1.2, 1.4, 0, 0, 0, 0}, {{-2, 2, 1, 1, 2, 2, 3, 3}, {}},                        {{},                                       {}},                                    {0.4, 0.5, 0.6, 1.2, 1.4, 2, 2, 3, 3 }},


  {L"1.1 Line45degree, axsCfg = redAxsCfg",     true,              2.0,     Line45Degree,    {0.4, 0.5, 0.6, 1.2, 1.4, 0, 0, 0, 0}, {{-2, 2, 1, 1, 2, 2, 3, 3}, {-2, 2, 1, 1, 2, 2, 3, 3}}, {{-2, 2, 1, 1, 2, 2, 3, 3},               {-2, 2, 1, 1, 2, 2, 3, 3}},              {0.4, 0.5, 0.6, 1.2, 1.4, 2 * std::sqrt(2), 2 * std::sqrt(2), 3 * std::sqrt(2), 3 * std::sqrt(2)}},
  {L"1.2 Line45degree, axsCfg > redAxsCfg",     true,              2.0,     Line45Degree,    {0.4, 0.5, 0.6, 1.2, 1.4, 0, 0, 0, 0}, {{-2, 2, 1, 1, 2, 2, 3, 3}, {-2, 2, 1, 1, 2, 2, 3, 3}}, {{-2, 2, 0.9, 0.9, 1.3, 1.3, 2.5, 2.5},   {-2, 2, 0.9, 0.9, 1.3, 1.3, 2.5, 2.5}},  {0.4, 0.5, 0.6, 1.2, 1.4, 2 * std::sqrt(2), 1.3 * std::sqrt(2), 3 * std::sqrt(2), 2.5 * std::sqrt(2)}},
  {L"1.3 Line45degree, reduce path limits",     true,              2.0,     Line45Degree,    {0.4, 0.5, 0.6, 1.2, 1.4, 0, 0, 0, 0}, {{-2, 2, 1, 1, 2, 2, 3, 3}, {-2, 2, 1, 1, 2, 2, 3, 3}}, {{-2, 2, 0.2, 0.2, 0.3, 0.3, 0.6, 0.6},   {-2, 2, 0.2, 0.2, 0.3, 0.3, 0.6, 0.6}},  {0.2 * std::sqrt(2), 0.3 * std::sqrt(2), 0.3 * std::sqrt(2), 0.6 * std::sqrt(2), 0.6 * std::sqrt(2), 2 * std::sqrt(2), 0.3 * std::sqrt(2), 3 * std::sqrt(2), 0.6 * std::sqrt(2)}},

  //Test cases with using meaningful values logic (dynamic test helper)
  // name                                               useLimAxsLimit     length   Geofunc          path limits                                 axis1 cfg limits                                axis2 cfg limits     limited axis1 cfg limits,                          limited axis2 cfg limits       expected zone Limits (path limits)
  {L"2.0 SingleAxisLine, meaningful limits are used",   true,              2.0,     SingleAxisLine,  {0.0011, 11, 11, 11000, 11000, 0, 0, 0, 0}, {{-10, 10, 0.001, 0.001, 10, 10, 10000, 10000}, {}              },   {{-2, 2, 0.0009, 0.0009, 9.9, 9.9, 9999, 9999},    {}},                           {0.0009, 0.9, 0.9, 899.0, 899.0, 0.9, 0.9, 899.0, 899.0 }},
  {L"2.1 SingleAxisLine, meaningful limits with jerk = 0",   true,         2.0,     SingleAxisLine,  {0.0011, 11, 11, 0, 0, 0, 0, 0, 0},         {{-10, 10, 0.001, 0.001, 10, 10, 0, 0},         {}              },   {{-2, 2, 0.0009, 0.0009, 9.9, 9.9, 0, 0},          {}},                           {0.0009, 0.9, 0.9, 899.0, 899.0, 0.9, 0.9, 899.0, 899.0 }},

};

HRESULT TestRawIpoIVAJ::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;

  log(L"\n\n----------------------------------------------------------------");
  log(L"\n  Test the raw ipo for the ipo IVAJ");
  log(L"\n----------------------------------------------------------------");

  HRESULT res = S_OK;

  res |= axsCfgLimTest();
  res |= usageTest();
  res |= suppressRawIpoACSTest();
  res |= doFailTest();
  res |= noAxesTest();

  if (getTestController().getSeverity() == K_TST_TEST_EXTENSIVE)
  {
    plotAndExportZones();
  }

  return res;
}

HRESULT TestRawIpoIVAJ::axsCfgLimTest()
{
  log(L"\n<BLUE><b>test axes configuration with limited axes limits </b></BLUE>");

  test::MockZoneManager zoneMgr;
  RawIpoIVAJ rawIpo;

  HRESULT res = S_OK;

  for (const auto& test : s_AxsLimTestCases)
  {
    log(L"\nRunning test case %ls...", test.m_name);

    //axis cfg.
    test::MockAxsCfg axs1Cfg;
    axs1Cfg.setLim(test.m_axesCfg[0]);
    test::MockAxsCfg axs2Cfg;
    axs2Cfg.setLim(test.m_axesCfg[1]);
    ::motion::core::cmd::KinAxsCfgT axisConfig {&axs1Cfg, &axs2Cfg};
    //limited axis cfg
    test::MockAxsCfg axs1CfgLim;
    axs1CfgLim.setLim(test.m_axesCfgLim[0]);
    test::MockAxsCfg axs2CfgLim;
    axs2CfgLim.setLim(test.m_axesCfgLim[1]);
    ::motion::core::cmd::KinAxsCfgT axisConfigRed {&axs1CfgLim, &axs2CfgLim};
    test::MockDia dia;

    motion::core::ipo::ZoneLimits zoneLimits = test.m_zoneLimits;
    setZoneInitial(zoneMgr, zoneLimits, 0.0, test.m_pathLength);

    log(L"\n  init rawIpo...");
    if (test.m_useLimAxsLimits)
    {
      rawIpo.init(&zoneMgr, test.m_geoFunc, axisConfig, axisConfigRed, nullptr, zoneLimits, 0.0, false, test.m_pathLength, m_cycleTimeDummy, &dia);
    }
    else
    {
      rawIpo.init(&zoneMgr, test.m_geoFunc, axisConfig, axisConfig, nullptr, zoneLimits, 0.0, false, test.m_pathLength, m_cycleTimeDummy, &dia);
    }
    log(L"\n  run it...");
    LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected error!", true);

    motion::core::ipo::Zone *zone = zoneMgr.getFirstZoneOfCmd();

    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_velMax, L"\nUnexpected maximum velocity limit found!", test.m_expEffZoneLimits.m_velMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_accMax, L"\nUnexpected maximum acceleration limit found!", test.m_expEffZoneLimits.m_accMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_decMax, L"\nUnexpected maximum deceleration limit found!", test.m_expEffZoneLimits.m_decMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_jrkAccMax, L"\nUnexpected maximum jerk acceleration limit found!", test.m_expEffZoneLimits.m_jrkAccMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_jrkDecMax, L"\nUnexpected maximum jerk deceleration limit found!", test.m_expEffZoneLimits.m_jrkDecMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_addLimits.m_decMaxAxsCfg, L"\nUnexpected maximum additional deceleration limit found!", test.m_expEffZoneLimits.m_addLimits.m_decMaxAxsCfg, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_addLimits.m_decMaxAxsLim, L"\nUnexpected maximum limited additional deceleration limit found!", test.m_expEffZoneLimits.m_addLimits.m_decMaxAxsLim, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsCfg, L"\nUnexpected maximum jerk deceleration limit found!", test.m_expEffZoneLimits.m_addLimits.m_jrkDecMaxAxsCfg, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsLim, L"\nUnexpected maximum limited jerk deceleration limit found!", test.m_expEffZoneLimits.m_addLimits.m_jrkDecMaxAxsLim, motion::core::STD_EPS);

  }

  log(L"\n");
  return res;
}

HRESULT TestRawIpoIVAJ::usageTest()
{
  log(L"\n<BLUE><b>Usage test</b></BLUE>");

  test::MockZoneManager zoneMgr;
  RawIpoIVAJ rawIpo;

  HRESULT res = S_OK;

  for (const auto& test : s_testCases)
  {
    log(L"\nRunning test case %ls...", test.m_name);
    log(L"\n  init rawIpo...");
    ::motion::core::ipo::ZoneLimits pathLimits {2, 3, 3, 4, 4};
    test::MockAxsCfg axs1Cfg;
    axs1Cfg.setLim({-1, 1, 1, 1, 2, 2, 3, 3});
    test::MockAxsCfg axs2Cfg;
    axs2Cfg.setLim({-1, 1, 1.5, 1.5, 2.5, 2.5, 3.5, 3.5});
    ::motion::core::cmd::KinAxsCfgT axisConfig {&axs1Cfg, &axs2Cfg};
    test::MockDia dia;

    setZoneInitial(zoneMgr, pathLimits, 0.0, test.m_pathLength);
    rawIpo.init(&zoneMgr, test.m_geoFunc, axisConfig, axisConfig, nullptr, pathLimits, 0.0, false, test.m_pathLength, m_cycleTimeDummy, &dia);
    log(L"\n  run it...");
    LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected error!", true);
    res |= checkZones(test, &zoneMgr);
  }

  log( L"\n" );
  return res;
}

HRESULT TestRawIpoIVAJ::suppressRawIpoACSTest()
{
  log(L"\n<BLUE><b>Suppressed axis (ACS) part test</b></BLUE>");

  constexpr double ACC_RADIAL_LIM = 0.25;   // radial acceleration limit
  constexpr double CURVATURE = 1.0;         // norm of the second derivative -> circle with radius 1.0
  const double expVelRad = std::sqrt(ACC_RADIAL_LIM / CURVATURE);   // = 0.5
  const double pathLength = 2.0 * motion::core::math::PI;           // full circle

  test::MockZoneManager zoneMgr;
  RawIpoIVAJ rawIpo;
  TestMockGeoRead geoRead;
  test::MockDia dia;

  // the axis limits are very restrictive; they must not have any influence when the ACS part is suppressed
  test::MockAxsCfg axs1Cfg;
  axs1Cfg.setLim({-2, 2, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1});
  test::MockAxsCfg axs2Cfg;
  axs2Cfg.setLim({-2, 2, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1});
  ::motion::core::cmd::KinAxsCfgT axisConfig {&axs1Cfg, &axs2Cfg};

  log(L"\nrun a test without a radial acceleration limit (the commanded path limits must be kept)...");
  ::motion::core::ipo::ZoneLimits pathLimits {1.0, 3.0, 3.0, 4.0, 4.0};
  setZoneInitial(zoneMgr, pathLimits, 0.0, pathLength);
  geoRead.setMockCurvature(CURVATURE);
  rawIpo.init(&zoneMgr, Circle, axisConfig, axisConfig, nullptr, pathLimits, 0.0, true, pathLength, m_cycleTimeDummy, &dia, 0.0, 0.0, nullptr, &geoRead);
  LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected error!", true);
  LOG_TEST_RESULT(countZones(&zoneMgr), L"\nUnexpected number of zones found!", static_cast<std::size_t>(1));
  auto zone = zoneMgr.getFirstZoneOfCmd();
  LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_velMax, L"\nPath velocity must not be limited by the axis limits!", pathLimits.m_velMax, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_accMax, L"\nPath acceleration must not be limited by the axis limits!", pathLimits.m_accMax, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_decMax, L"\nPath deceleration must not be limited by the axis limits!", pathLimits.m_decMax, motion::core::STD_EPS);
  // without an axis relation the additional limits must be derived from the path limits
  LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_addLimits.m_decMaxAxsCfg, L"\nAdditional dec limit must be derived from the path limits!", pathLimits.m_decMax, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsCfg, L"\nAdditional jerk(dec) limit must be derived from the path limits!", pathLimits.m_jrkDecMax, motion::core::STD_EPS);

  log(L"\nrun a test with an active radial acceleration limit (the path velocity must be reduced)...");
  setZoneInitial(zoneMgr, pathLimits, 0.0, pathLength);
  geoRead.setMockCurvature(CURVATURE);
  rawIpo.init(&zoneMgr, Circle, axisConfig, axisConfig, nullptr, pathLimits, ACC_RADIAL_LIM, true, pathLength, m_cycleTimeDummy, &dia, 0.0, 0.0, nullptr, &geoRead);
  LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected error!", true);
  zone = zoneMgr.getFirstZoneOfCmd();
  while (zone)
  {
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_velMax, L"\nPath velocity must be limited by the radial acceleration!", expVelRad, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_accMax, L"\nPath acceleration must not be limited by the axis limits!", pathLimits.m_accMax, motion::core::STD_EPS);
    zone = zoneMgr.getNextZone(zone);
  }

  log( L"\n" );
  return S_OK;
}

HRESULT TestRawIpoIVAJ::checkZones(const TestRawIpoIVAJ::TestCaseStruct &test, motion::core::ipo::IZoneManager* zoneMgr)
{
  log(L"\n  check created zones...");

  log(L"\n    check number of zones (expect %u)...", test.m_expZonesCnt);
  LOG_TEST_RESULT(countZones(zoneMgr), L"\nUnexpected number of zones found!", test.m_expZonesCnt);

  return S_OK;
}

std::size_t TestRawIpoIVAJ::countZones(motion::core::ipo::IZoneManager* zoneMgr)
{
  std::size_t cnt = 0;
  while (zoneMgr->getZoneOfCmd(cnt))
  {
    ++cnt;
  }
  return cnt;
}
void TestRawIpoIVAJ::setZoneInitial(test::MockZoneManager &zoneMgr,::motion::core::ipo::ZoneLimits pathLimits,double startWay, double endWay)
{
  motion::core::ipo::Zone zoneInitial;

  zoneInitial.m_cmdLimits = pathLimits;
  zoneInitial.m_effectiveLimits = ::motion::core::ipo::ZoneEffLimits(pathLimits, startWay, endWay);
  zoneMgr.clearZoneVector();
  zoneMgr.pushBackZone(zoneInitial);
}

HRESULT TestRawIpoIVAJ::doFailTest()
{
  log(L"\n<BLUE><b>Fail function tests</b></BLUE>");

  test::MockZoneManager zoneMgr;
  TestPathConstrains pathConst;
  TestZoneRefinement zoneRef;
  RawIpoIVAJ rawIpo;

  // set the mockups
  rawIpo.setSubClasses(&pathConst, &zoneRef);

  log(L"\ninit rawIpo...");
  ::motion::core::ipo::ZoneLimits pathLimits;
  ::motion::core::cmd::KinAxsCfgT axisConfig;
  test::MockDia dia;

  log(L"\nrun a test, in which the first call to PathConstrains fails...");
  setZoneInitial(zoneMgr, pathLimits, 0.0, 1.25);

  rawIpo.init(&zoneMgr, Line, axisConfig, axisConfig, nullptr, pathLimits, 0.0, false, 1.25, m_cycleTimeDummy, &dia);
  pathConst.setErrorPos(0.0);
  LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected succes!", false);

  log(L"\nrun a test, in which a later call to PathConstrains fails...");

  const double CMD_WAY = 2.0;
  setZoneInitial(zoneMgr, pathLimits, 0.0, CMD_WAY);

  rawIpo.init(&zoneMgr, Line, axisConfig, axisConfig, nullptr, pathLimits, 0.0, false, CMD_WAY, m_cycleTimeDummy, &dia);
  pathConst.setErrorPos(0.5 * CMD_WAY);
  LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected succes!", false);
  pathConst.setErrorPos(1000.0);

  log(L"\nrun a test, in which the first call to ZoneRefinement fails...");
  zoneRef.setErrorPos(0.0);
  rawIpo.init(&zoneMgr, Line, axisConfig, axisConfig, nullptr, pathLimits, 0.0, false, 1.25, m_cycleTimeDummy, &dia);
  LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected succes!", false);
  zoneRef.setErrorPos(1000.0);

  log(L"\nrun a test, in everything works fine and ZoneRefinement stops to split at 0.25 (with a totalway of 1.0)...");
  zoneRef.setSplitSize(0.25);
  setZoneInitial(zoneMgr, pathLimits, 0.0, 1.0);

  rawIpo.init(&zoneMgr, Line, axisConfig, axisConfig, nullptr, pathLimits, 0.0, false, 1.0, m_cycleTimeDummy, &dia);
  LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected error!", true);
  log(L"\n  expect 4 zones (0-0.25, 0.25-0.5; 0.5-0.75 and 0.75-1.0)...");
  auto zone = zoneMgr.getFirstZoneOfCmd();
  double wayStart = 0.0;
  while (zone)
  {
    log(L"\n    found zone %0.2f - %0.2f ...", zone->m_effectiveLimits.m_wayStart, zone->m_effectiveLimits.m_wayEnd);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_wayStart, L"\nUnexpected way start of zone!", wayStart, ::motion::core::STD_EPS);
    wayStart += 0.25;
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_wayEnd, L"\nUnexpected way end of zone!", wayStart, ::motion::core::STD_EPS);
    zone = zoneMgr.getNextZone(zone);
  }
  log(L"\n  check number of zones...");
  LOG_TEST_RESULT(wayStart / 0.25, L"\nUnexpected number of zones!", 4);

  log( L"\n" );
  return S_OK;
}

HRESULT TestRawIpoIVAJ::noAxesTest()
{
  log(L"\n<BLUE><b>No axes test</b></BLUE>");

  test::MockZoneManager zoneMgr;
  RawIpoIVAJ rawIpo;

  HRESULT res = S_OK;

  for (const auto& test : s_testCases)
  {
    log(L"\nRunning test case %ls...", test.m_name);
    log(L"\n  init rawIpo...");
    zoneMgr.clearZoneVector();
    ::motion::core::ipo::ZoneLimits pathLimits {2, 3, 3, 4, 4};
    ::motion::core::cmd::KinAxsCfgT axisConfig {};
    test::MockDia dia;

    setZoneInitial(zoneMgr, pathLimits, 0.0, test.m_pathLength);
    rawIpo.init(&zoneMgr, test.m_geoFunc, axisConfig, axisConfig, nullptr, pathLimits, 0.0, false, test.m_pathLength, m_cycleTimeDummy, &dia);
    log(L"\n  run it...");
    LOG_TEST_RESULT(rawIpo.createZones(), L"\nUnexpected error!", true);
    log(L"\n    check number of zones (we always expect a single zone, because there are no axis limits)...");
    LOG_TEST_RESULT(countZones(&zoneMgr), L"\nUnexpected number of zones found!", 1);
  }

  log(L"\n");
  return res;
}


bool TestRawIpoIVAJ::TestPathConstrains::calculate(double way, SinglePointData& data)
{
  data.m_pathConstrains.m_velMax = way + 0.5;     // set some values, that the zones dont have all the same values in the end and are merged together
  data.m_pathConstrains.m_accMax = 1.0;  //must != 0.0
  data.m_pathConstrains.m_decMax = 1.0;  //must != 0.0
  data.m_pathConstrains.m_addLimits.m_decMaxAxsCfg = 1.0; //must != 0.0
  data.m_pathConstrains.m_addLimits.m_decMaxAxsLim = 1.0; //must != 0.0
  return (fabs(way - m_way) > 1E-3);
}

FindWaySplitResult TestRawIpoIVAJ::TestZoneRefinement::findWaySplit(double wayStart, double wayEnd, const ZoneData& /*zone*/, double& waySplit)
{
  if (fabs(wayStart - m_way) < 1E-3)
  {
    return FindWaySplitResult::ERR_ERROR;
  }
  if (wayEnd - wayStart > m_size + ::motion::core::STD_EPS)
  {
    waySplit = 0.5 * (wayEnd + wayStart);
    return FindWaySplitResult::SPLIT_REQUIRED;
  }
  return FindWaySplitResult::NO_SPLIT_REQUIRED;
}

HRESULT TestRawIpoIVAJ::plotAndExportZones()
{
  log(L"\n<BLUE><b>Plot test cases</b></BLUE>");
  for (const auto& test : s_plotTestCases)
  {
    log(L"\nRunning test case %ls...", test.m_name);
    PlotDataStruct plotData;
    if (getPlotData(test, plotData) == S_OK)
    {
      test::DynamicsHelper hlp(this);
      std::vector<const std::vector<double>*> plots {&plotData.m_pathConstrains.m_vel, &plotData.m_pathConstrains.m_acc, &plotData.m_pathConstrains.m_jrkAcc,
        &plotData.m_zoneConstrains.m_vel, &plotData.m_zoneConstrains.m_acc, &plotData.m_zoneConstrains.m_jrkAcc};
      log(L"\n  path limits: vel=%0.3f   acc=%0.3f   dec=%0.3f   jrkAcc=%0.3f   jrkDec=%0.3f", test.m_pathLimits.m_vel, test.m_pathLimits.m_acc, test.m_pathLimits.m_dec, test.m_pathLimits.m_jrkAcc, test.m_pathLimits.m_jrkDec);
      log(L"\n");
      hlp.plotArray(plots, test.m_name, plotData.m_stepSize);
      log(L"\n(violett: velocity; green: acceleration; blue: jerk)");
    }
  }
  return S_OK;
}

HRESULT TestRawIpoIVAJ::getPlotData(const PlotTestCaseStruct& test, struct PlotDataStruct& result)
{
  std::size_t STEPS = 500;
  test::MockAxsCfg axs1Cfg;
  test::MockAxsCfg axs2Cfg;
  axs1Cfg.setLim({-2, 2, 0.5, 0.6, 1, 1.2, 3, 3.4});
  axs2Cfg.setLimVelPos(axs1Cfg.getLimVelPos() * 0.5);
  axs2Cfg.setLimVelNeg(axs1Cfg.getLimVelNeg() * 0.5);
  axs2Cfg.setLimAcc(axs1Cfg.getLimAcc() * 0.5);
  axs2Cfg.setLimDec(axs1Cfg.getLimDec() * 0.5);
  axs2Cfg.setLimJerkAcc(axs1Cfg.getLimJerkAcc() * 0.5);
  axs2Cfg.setLimJerkDec(axs1Cfg.getLimJerkDec() * 0.5);
  motion::core::cmd::KinAxsCfgT kinAxsCfg {&axs1Cfg, &axs2Cfg};
  TrajectoryHelper th;
  RETURN_TEST_RESULT_S(th.init(test.m_pathLength, 0.0, 0.0, test.m_pathLimits.m_vel, test.m_pathLimits.m_acc, test.m_pathLimits.m_dec), L"\nCan't init trajectory helper!", true);
  PathConstrains pc;
  test::MockDia dia;
  motion::core::ipo::ZoneLimits pathLimits {test.m_pathLimits.m_vel, test.m_pathLimits.m_acc, test.m_pathLimits.m_dec, test.m_pathLimits.m_jrkAcc, test.m_pathLimits.m_jrkDec};
  pc.init(test.m_geoFunc, kinAxsCfg, nullptr, pathLimits, 0.0, false, &th, nullptr, 123, &dia);

  test::MockZoneManager zoneMgr;
  setZoneInitial(zoneMgr, pathLimits, 0.0, test.m_pathLength);

  RawIpoIVAJ rawIpo;
  rawIpo.init(&zoneMgr, test.m_geoFunc, kinAxsCfg, kinAxsCfg, nullptr, pathLimits, 0.0, false, test.m_pathLength, m_cycleTimeDummy, &dia);
  RETURN_TEST_RESULT_S(rawIpo.createZones(), L"\nUnexpected error!", true);

  result.m_stepSize = test.m_pathLength / static_cast<double>(STEPS);

  for (std::size_t i = 0; i <= STEPS; ++i)
  {
    double way = result.m_stepSize * i;
    SinglePointData data;
    RETURN_TEST_RESULT_S(pc.calculate(way, data), L"\nCan't calculate data!", true);
    result.m_pathConstrains.m_vel.push_back(data.m_pathConstrains.m_velMax);
    result.m_pathConstrains.m_acc.push_back(data.m_pathConstrains.m_accMax);
    result.m_pathConstrains.m_dec.push_back(data.m_pathConstrains.m_decMax);
    result.m_pathConstrains.m_jrkAcc.push_back(data.m_pathConstrains.m_jrkAccMax);
    result.m_pathConstrains.m_jrkDec.push_back(data.m_pathConstrains.m_jrkDecMax);
    getZoneData(&zoneMgr, way, result.m_zoneConstrains);
  }

  showZones(&zoneMgr);

  return S_OK;
}

void TestRawIpoIVAJ::getZoneData(motion::core::ipo::IZoneManager* zoneMgr, double way, PlotDataStructSub& result)
{
  auto zone = zoneMgr->getFirstZoneOfCmd();
  while (zone)
  {
    if (way <= zone->m_effectiveLimits.m_wayEnd)
    {
      result.m_vel.push_back(zone->m_effectiveLimits.m_velMax);
      result.m_acc.push_back(zone->m_effectiveLimits.m_accMax);
      result.m_dec.push_back(zone->m_effectiveLimits.m_decMax);
      result.m_jrkAcc.push_back(zone->m_effectiveLimits.m_jrkAccMax);
      result.m_jrkDec.push_back(zone->m_effectiveLimits.m_jrkDecMax);
      return;
    }
    zone = zoneMgr->getNextZone(zone);
  }
}

void TestRawIpoIVAJ::showZones(motion::core::ipo::IZoneManager* zoneMgr)
{
  log(L"\n  startVel=0.0; startAcc=0.0");
  log(L"\n  Zones:");
  auto zone = zoneMgr->getFirstZoneOfCmd();
  while (zone != nullptr)
  {
    log(L"\n    %u: way=%f; velMax=%f; accMax=%f; decMax=%f; jrkAccMax=%f; jrkDecMax=%f", zone->m_zoneID.m_index, zone->m_effectiveLimits.m_dWay, zone->m_effectiveLimits.m_velMax, zone->m_effectiveLimits.m_accMax, zone->m_effectiveLimits.m_decMax, zone->m_effectiveLimits.m_jrkAccMax, zone->m_effectiveLimits.m_jrkDecMax);
    zone = zoneMgr->getNextZone(zone);
  }
  log(L"\n\n  written as test case:\n");
  std::wstring str(L"  {L\"x new test case\", {");

  zone = zoneMgr->getFirstZoneOfCmd();
  while (zone != nullptr)
  {
    str += L"{{" + std::to_wstring(zone->m_effectiveLimits.m_velMax) + L", " + std::to_wstring(zone->m_effectiveLimits.m_accMax) + L", " + std::to_wstring(zone->m_effectiveLimits.m_decMax) + L", " +
      std::to_wstring(zone->m_effectiveLimits.m_jrkAccMax) + L", " + std::to_wstring(zone->m_effectiveLimits.m_jrkDecMax) + L"}, " + std::to_wstring(zone->m_effectiveLimits.m_wayStart) + L", " + std::to_wstring(zone->m_effectiveLimits.m_wayEnd) + L"},";
    zone = zoneMgr->getNextZone(zone);
    if (zone != nullptr)
    {
      str += L"\n                        ";
    }
  }
  str += L"}, ";
  str += L"0.0, 0.0, ";
  str += L"true, IpoResult::STS_OK, 1.234567},\n";
  log(str.c_str());
}
