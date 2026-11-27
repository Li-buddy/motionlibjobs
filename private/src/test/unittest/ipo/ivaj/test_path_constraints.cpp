#include "stdafx.h"
#include "test_path_constraints.h"
#include "ipo/ivaj/path_constrains.h"
#include "motion/base/defines/math_defs.h"

#include <cmath>
#include <cstring>

#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"

#include "motion/base/utility/fpu_helper.h"

REGISTER_TEST(TestPathConstraints);
REGISTER_TEST_TO_GROUP(TestPathConstraints, IpoIVAJ);
REGISTER_TEST_TO_GROUP(TestPathConstraints, AutoTest);

using namespace motion::core::job;
using namespace motion::core::math;

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test

test::MockAxsCfg TestPathConstraints::m_axs1Cfg;
test::MockAxsCfg TestPathConstraints::m_axs2Cfg;
test::MockAxsCfg TestPathConstraints::m_axs3Cfg;
test::MockAxsCfg TestPathConstraints::m_axs4Cfg;
::motion::core::ipo::ZoneLimits TestPathConstraints::m_pathLimits1{ 6.0, 5.0, 4.0, 20.0, 12.0 };
::motion::core::ipo::ZoneLimits TestPathConstraints::m_pathLimits2{ 4.0, 0.5, 6.0, 0.9, 12.0 };
::motion::core::ipo::ZoneLimits TestPathConstraints::m_pathLimits3{ 1.0E+5, 1.0E+5, 1.0E+5, 1.0E+5, 1.0E+5 };

const std::vector<TestPathConstraints::TestData> TestPathConstraints::s_testValues{
  // test cases with straights
  {L"TC 1.01 - Point at a straight",
  // way,                 geometry chain as a function,                           geometry chain with derivatives as a function for test evaluation
  5.0,                    TestPathConstraints::line(10.0,10.0),                   TestPathConstraints::lineDer(10.0,10.0),
  // configuration of the necessary axes,                                         programmed path limits
  {&TestPathConstraints::m_axs1Cfg, &TestPathConstraints::m_axs2Cfg},             TestPathConstraints::m_pathLimits1,
  // Expected calculated path limits,                       Command path length (target ipo distance),        expected return value
  { 5.6569, 4.2426, 4.0, 16.9706, 12.0 },                   std::sqrt(200),                                   true},

  {L"TC 1.02 - Point at a straight on the left boundary",
  0.0-1E-8,               TestPathConstraints::line(10.0,10.0),                   TestPathConstraints::lineDer(10.0,10.0),
  {&TestPathConstraints::m_axs2Cfg, &TestPathConstraints::m_axs3Cfg},             TestPathConstraints::m_pathLimits2,
  {  4.0, 0.5, 4.2426, 0.9, 12.0 },                         std::sqrt(200),       true},

  {L"TC 1.03 - Point at a straight on the right boundary",
  std::sqrt(200)+1E-8,    TestPathConstraints::line(10.0,10.0),                   TestPathConstraints::lineDer(10.0,10.0),
  {&TestPathConstraints::m_axs4Cfg, &TestPathConstraints::m_axs4Cfg},             TestPathConstraints::m_pathLimits3,
  {  5.0912, 7.0711, 21.2132, 35.3553, 141.4214 },          std::sqrt(200),       true},

  {L"TC 1.04 - Point outside the straight definition",
  18,                     TestPathConstraints::line(10.0,10.0),                   TestPathConstraints::lineDer(10.0,10.0),
  {&TestPathConstraints::m_axs4Cfg, &TestPathConstraints::m_axs4Cfg},             TestPathConstraints::m_pathLimits3,
  {  5.0912, 7.0711, 21.2132, 35.3553, 141.4214 },          std::sqrt(200),       false},

  {L"TC 1.05 - Error in the geometry chain (here triggered by incorrect target ipo distance)",
  15.6578,                TestPathConstraints::line(10.0,10.0),                   TestPathConstraints::lineDer(10.0,10.0),
  {&TestPathConstraints::m_axs4Cfg, &TestPathConstraints::m_axs4Cfg},             TestPathConstraints::m_pathLimits3,
  {  5.0912, 7.0711, 21.2132, 35.3553, 141.4214 },          18,                   false},

  {L"TC 1.06 - Zero dWay command - Err in initialize",
  0.0,                     TestPathConstraints::line(0.0,0.0),                   TestPathConstraints::lineDer(0.0,0.0),
  {&TestPathConstraints::m_axs4Cfg, &TestPathConstraints::m_axs4Cfg},            TestPathConstraints::m_pathLimits3,
  TestPathConstraints::m_pathLimits3,                      0.0,                  false, false},

  {L"TC 1.07 - Very long straight movement results to numerical calculation problems at derivatives",
  1e+5,                     TestPathConstraints::line(1e+5,0.0),             TestPathConstraints::lineDer(1e+5,0.0),
  {&TestPathConstraints::m_axs4Cfg, &TestPathConstraints::m_axs4Cfg},            TestPathConstraints::m_pathLimits3,
  {3.6, 5, 15, 25, 100},                      1e+5,               true},

  {L"TC 1.08 - Very short straight movement results to numerical calculation problems at derivatives",
  1e-4,                     TestPathConstraints::line(1e-4,0.0),             TestPathConstraints::lineDer(1e-4,0.0),
  {&TestPathConstraints::m_axs4Cfg, &TestPathConstraints::m_axs4Cfg},            TestPathConstraints::m_pathLimits3,
  {3.6, 5, 15, 25, 100},                      1e-4,               true},

  // test cases with circles
  {L"TC 2.01 - Point at a circle 0 degree",
  0,                    TestPathConstraints::circle(0.5),                         TestPathConstraints::circleDer(0.5),
  {&TestPathConstraints::m_axs2Cfg, &TestPathConstraints::m_axs3Cfg},             TestPathConstraints::m_pathLimits1,
  { std::sqrt(1.5), 5.0, 4.0, 20.0, 12.0 },                 2.0*PI,               true},

  {L"TC 2.02 - Point at a small circle 90 degree",
  0.5*PI*1E-3,              TestPathConstraints::circle(1E-3),                    TestPathConstraints::circleDer(1E-3),
  {&TestPathConstraints::m_axs2Cfg, &TestPathConstraints::m_axs3Cfg},             TestPathConstraints::m_pathLimits2,
  { std::cbrt(1.2E-5), 0.5, 3.0, 0.9, 12.0 },              2.0*PI * 1E-3,               true},
};


HRESULT TestPathConstraints::doTest()
{
  // ENABLE_FPU_EXCEPTIONS;

  m_axs1Cfg.setLim({ -1, 1, 4, 4, 3, 3, 0, 0 });        // Cimcorp X-Axis
  m_axs2Cfg.setLim({ -1, 1, 4, 4, 3, 3, 12, 12 });      // Cimcorp Y-Axis
  m_axs3Cfg.setLim({ -1, 1, 3.6, 3.6, 5, 5, 25, 25 });  // Cimcorp Z-Axis
  m_axs4Cfg.setLim({ -1, 1, 3.6, 5, 5, 15, 25, 100 });

  log(L"\n------- Test path constraints for raw ipo calculations -------\n");
  HRESULT res = S_OK;
  for (const auto& test : s_testValues)
  {
    res |= runSingleTestCase(test);
  }

  res |= testAccRadialLimit();
  res |= testSuppressRawIpoACS();

  if (getTestController().getSeverity() == K_TST_TEST_EXTENSIVE)
  {
    plotPathConstrains();
  }

  log(L"\n------- End Test ---------\n");
  return res;
}

HRESULT TestPathConstraints::runSingleTestCase(const TestPathConstraints::TestData& test)
{
  log(L"\n<b>Running test case %ls ...</b>", test.m_name);

  SinglePointData pointData{};
  RETURN_TEST_RESULT_S(prepareTestCase(test), L"\nCan't prepare test case!", S_OK);
  PathConstrains pathConst;
  test::MockDia dia;
  auto tempZoneLimits = test.m_pathLimitsCmd;
  auto calcRes = pathConst.init(test.m_geoFunct, test.m_axisConfig, nullptr, tempZoneLimits, test.m_accRadialLim, false, &m_trajHelper, &m_geoRead, 123, &dia);
  LOG_TEST_RESULT(calcRes, L"\nUnexpected result for initialize!", test.m_expResInit);

  HRESULT res = S_OK;
  calcRes = pathConst.calculate(test.m_way, pointData);
  LOG_TEST_RESULT(calcRes, L"\nUnexpected result for calculation!", test.m_expRes);
  res |= (test.m_expRes == calcRes) ? S_OK : E_FAIL;
  if (calcRes)
  {
    res |= checkResults(pointData, test);
  }
  return res;
}

HRESULT TestPathConstraints::prepareTestCase(const TestPathConstraints::TestData& test)
{
  m_geoRead.setMockCurvature(0.0);
  m_trajHelper.init(test.m_targetIpoWay, test.m_pathLimitsCmd.m_velMax, test.m_pathLimitsCmd.m_velMax,
                    test.m_pathLimitsCmd.m_velMax, test.m_pathLimitsCmd.m_accMax, test.m_pathLimitsCmd.m_decMax);

  return S_OK;
}

HRESULT TestPathConstraints::checkResults(SinglePointData pointData, const TestPathConstraints::TestData& test)
{
  // Check calculated axes positions and derivatives
  checkAxesPositionAndDerivatives(pointData, test.m_way, test.m_geoFunctDer);

  // Check calculated path constraints
  checkPathConstraints(pointData, test.m_pathLimitsCmd, test.m_pathLimitsExp);

  return S_OK;
}

HRESULT TestPathConstraints::checkAxesPositionAndDerivatives(SinglePointData pointData, double way, GeoFunctDer geoFunct)
{
  // Check axes position
  {
    ::motion::core::cmd::KinPose axesPos {};
    if (geoFunct(way, axesPos, 0, true) == JobResult::STS_OK)
    {
      for (std::size_t i = 0; i < ::motion::core::MAX_AXES_PER_KIN; ++i)
      {
        if (fabs(axesPos.m_axes[i] - pointData.m_axisGeoData.m_data[i].axisPos) > EPS_AXS_POS_DIFF)
        {
          error(L"\nIncorrect axis position: \t[(%0.11f), (%0.11f), (%0.11f)] \n\t(expected values: \t[(%0.5f), (%0.5f), (%0.5f)]).",
                pointData.m_axisGeoData.m_data[0].axisPos, pointData.m_axisGeoData.m_data[1].axisPos, pointData.m_axisGeoData.m_data[2].axisPos,
                axesPos.m_axes[0], axesPos.m_axes[1], axesPos.m_axes[2]);
          break;
        }
      }
    }
    else
    {
      error(L"\nInternal test error at -Check axes position-");
    }
  }

  // Check axes derivatives
  for (std::size_t der = 0; der < 3; ++der)
  {
    ::motion::core::cmd::KinPose axesPos{};
    if (geoFunct(way, axesPos, der+1, true) == JobResult::STS_OK)
    {
      for (std::size_t i = 0; i < ::motion::core::MAX_AXES_PER_KIN; ++i)
      {
        if (fabs(axesPos.m_axes[i] - pointData.m_axisGeoData.m_data[i].axisDer[der]) > std::max(EPS_AXS_DER_DIFF[der],EPS_REL_AXS_DER_DIFF[der] * fabs(axesPos.m_axes[i])))
        {
          error(L"\nIncorrect %d. axis derivative: \t[(%0.11f), (%0.11f), (%0.11f)] \n\t\t(expected values: \t[(%0.11f), (%0.11f), (%0.11f)]).", der+1,
            pointData.m_axisGeoData.m_data[0].axisDer[der], pointData.m_axisGeoData.m_data[1].axisDer[der], pointData.m_axisGeoData.m_data[2].axisDer[der],
            axesPos.m_axes[0], axesPos.m_axes[1], axesPos.m_axes[2]);
          break;
        }
      }
    }
    else
    {
      error(L"\nInternal test error at -Check axes derivatives-");
    }
  }
  return S_OK;
}

HRESULT TestPathConstraints::checkPathConstraints(const ::motion::core::job::SinglePointData pointData, const ::motion::core::ipo::ZoneLimits pathLimitsCmd, const ::motion::core::ipo::ZoneLimits pathLimitsExp)
{
  // Check if path constraints are smaller or equal to commanded path constraints
  bool checkSucc = (pointData.m_pathConstrains.m_velMax <= pathLimitsCmd.m_velMax);
  checkSucc &= (pointData.m_pathConstrains.m_accMax <= pathLimitsCmd.m_accMax);
  checkSucc &= (pointData.m_pathConstrains.m_decMax <= pathLimitsCmd.m_decMax);
  checkSucc &= (pointData.m_pathConstrains.m_jrkAccMax <= pathLimitsCmd.m_jrkAccMax);
  checkSucc &= (pointData.m_pathConstrains.m_jrkDecMax <= pathLimitsCmd.m_jrkDecMax);

  if (!checkSucc)
  {
    error(L"\nCalculated path limits \t\t[vel: %0.5f,\tacc: %0.5f,\tdec: %0.5f,\tjrkAcc: %0.5f,\tjrkDec: %0.5f]\nexceed the programmed ones \t[vel: %0.5f,\tacc: %0.5f,\tdec: %0.5f,\tjrkAcc: %0.5f,\tjrkDec: %0.5f].",
      pointData.m_pathConstrains.m_velMax, pointData.m_pathConstrains.m_accMax, pointData.m_pathConstrains.m_decMax, pointData.m_pathConstrains.m_jrkAccMax, pointData.m_pathConstrains.m_jrkDecMax,
      pathLimitsCmd.m_velMax, pathLimitsCmd.m_accMax, pathLimitsCmd.m_decMax, pathLimitsCmd.m_jrkAccMax, pathLimitsCmd.m_jrkDecMax);
  }

  // Check if path constraints are as expected one
  checkSucc = (fabs(pointData.m_pathConstrains.m_velMax - pathLimitsExp.m_velMax) <= pathLimitsExp.m_velMax * EPS_REL_PATH_CONST[0]);
  checkSucc &= (fabs(pointData.m_pathConstrains.m_accMax - pathLimitsExp.m_accMax) <= pathLimitsExp.m_accMax * EPS_REL_PATH_CONST[1]);
  checkSucc &= (fabs(pointData.m_pathConstrains.m_decMax - pathLimitsExp.m_decMax) <= pathLimitsExp.m_decMax * EPS_REL_PATH_CONST[1]);
  checkSucc &= (fabs(pointData.m_pathConstrains.m_jrkAccMax - pathLimitsExp.m_jrkAccMax) <= pathLimitsExp.m_jrkAccMax * EPS_REL_PATH_CONST[2]);
  checkSucc &= (fabs(pointData.m_pathConstrains.m_jrkDecMax - pathLimitsExp.m_jrkDecMax) <= pathLimitsExp.m_jrkDecMax * EPS_REL_PATH_CONST[2]);

  if (!checkSucc)
  {
    error(L"\nCalculated path limits \t\t[vel: %0.5f,\tacc: %0.5f,\tdec: %0.5f,\tjrkAcc: %0.5f,\tjrkDec: %0.5f]\nare not the same as expected \t[vel: %0.5f,\tacc: %0.5f,\tdec: %0.5f,\tjrkAcc: %0.5f,\tjrkDec: %0.5f].",
      pointData.m_pathConstrains.m_velMax, pointData.m_pathConstrains.m_accMax, pointData.m_pathConstrains.m_decMax, pointData.m_pathConstrains.m_jrkAccMax, pointData.m_pathConstrains.m_jrkDecMax,
      pathLimitsExp.m_velMax, pathLimitsExp.m_accMax, pathLimitsExp.m_decMax, pathLimitsExp.m_jrkAccMax, pathLimitsExp.m_jrkDecMax);
  }

  //
  return S_OK;
}

HRESULT TestPathConstraints::plotPathConstrains()
{
  GeoFunct Line = [] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
  {
    dest = ::motion::core::cmd::KinPose();
    dest.m_axes[0] = way * 0.5;
    dest.m_axes[1] = way * 0.5 * sqrt(3.0);
    return JobResult::STS_OK;
  };
  plotPathConstrains(Line, 2.0, L"Path constrains: Line");

  GeoFunct Edge = [] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
  {
    dest = ::motion::core::cmd::KinPose();
    dest.m_axes[0] = (way < 1.0) ? way : 1.0;
    dest.m_axes[1] = (way < 1.0) ? 0.0 : way - 1.0;
    return JobResult::STS_OK;
    };
  plotPathConstrains(Edge, 2.0, L"Path constrains: Edge");

  GeoFunct Circle = [] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
  {
    dest = ::motion::core::cmd::KinPose();
    dest.m_axes[0] = cos(way);
    dest.m_axes[1] = sin(way);
    return JobResult::STS_OK;
    };
  plotPathConstrains(Circle, 2.0 * PI, L"Path constrains: Full circle");

  return S_OK;
}

HRESULT TestPathConstraints::plotPathConstrains(const motion::core::job::GeoFunct& geoFunc, double totalWay, const wchar_t* name)
{
  std::size_t STEPS = 500;
  test::MockAxsCfg axs1Cfg;
  test::MockAxsCfg axs2Cfg;
  axs1Cfg.setLim({-10, 10, 1, 1, 2, 2, 3, 3});
  axs2Cfg.setLim({-10, 10, 1.5, 1.5, 2.5, 2.5, 3.5, 3.5});
  motion::core::cmd::KinAxsCfgT kinAxsCfg{&axs1Cfg, &axs2Cfg};
  motion::core::ipo::ZoneLimits pathLimits {2, 3, 3, 4, 4};
  TrajectoryHelper th;
  RETURN_TEST_RESULT_S(th.init(totalWay, 0.0, 0.0, pathLimits.m_velMax, pathLimits.m_accMax, pathLimits.m_decMax), L"\nCan't init trajectory helper!", true);
  PathConstrains pc;
  test::MockDia dia;
  pc.init(geoFunc, kinAxsCfg, nullptr, pathLimits, 0.0, false, &th, nullptr, 123, &dia);

  std::vector<double> vel;
  std::vector<double> acc;
  std::vector<double> dec;
  std::vector<double> jrkAcc;
  std::vector<double> jrkDec;
  for (std::size_t i = 0; i <= STEPS; ++i)
  {
    SinglePointData data;
    RETURN_TEST_RESULT_S(pc.calculate(totalWay * i / static_cast<double>(STEPS), data), L"\nCan't calculate data!", true);
    vel.push_back(data.m_pathConstrains.m_velMax);
    acc.push_back(data.m_pathConstrains.m_accMax);
    dec.push_back(data.m_pathConstrains.m_decMax);
    jrkAcc.push_back(data.m_pathConstrains.m_jrkAccMax);
    jrkDec.push_back(data.m_pathConstrains.m_jrkDecMax);
  }

  test::DynamicsHelper hlp(this);
  std::vector<const std::vector<double>*> plots {&vel, &acc, &jrkAcc};
  log(L"\n");
  hlp.plotArray(plots, name, totalWay / static_cast<double>(STEPS));
  log(L"\n(violet: velocity; green: acceleration; red: jerk)");
  return S_OK;
}

GeoFunctDer TestPathConstraints::lineDer(double xE, double yE, double zE)
{
  std::vector<double> p0{ 0.0, 0.0, 0.0 };
  std::vector<double> pE{ xE, yE, zE };
  // Member data, same for all lambda function calls
  double wayStart = 0.0;
  double dWay = 0.0;
  for (size_t i = 0; i < p0.size(); ++i)
  {
    dWay += POW2(pE[i] - p0[i]);
  }
  dWay = sqrt(dWay);
  double wayEnd = wayStart + dWay;

  std::vector<double> tangent;
  for (size_t i = 0; i < p0.size(); ++i)
  {
    tangent.push_back((dWay > DBL_EQL_EPS) ? (pE[i] - p0[i]) / dWay : 0.0);
  }

  const GeoFunctDer straightLineDer{
  [wayStart, wayEnd, p0, pE, dWay, tangent](double way, ::motion::core::cmd::KinPose& kinPos, size_t der, bool pullOnBnd) -> JobResult
  {
    kinPos = ::motion::core::cmd::KinPose();
    if ((way < wayStart) || (way > wayEnd))
    {
      if (pullOnBnd)
      {
        way = (way < wayStart) ? wayStart : wayEnd;
      }
      else
      {
        return JobResult::ERR_MATH;
      }
    }
    if (der == 0)
    {
      for (size_t i = 0; i < p0.size(); ++i)
      {
        kinPos.m_axes[i] = p0[i] + tangent[i] * (way - wayStart);
      }
    }
    else if (der == 1)
    {
      for (size_t i = 0; i < p0.size(); ++i)
      {
        kinPos.m_axes[i] = tangent[i];
      }
    }

    return JobResult::STS_OK;
  }
  };
  return straightLineDer;
}

GeoFunct TestPathConstraints::line(double xE, double yE, double zE)
{
  GeoFunctDer funct = lineDer(xE, yE, zE);
  const GeoFunct straightLine{
  [funct](double way, ::motion::core::cmd::KinPose& kinPos, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult {return funct(way, kinPos, 0, false); } };
  return straightLine;
}

GeoFunctDer TestPathConstraints::circleDer(double radius)
{
  const GeoFunctDer straightLineDer{
[radius](double way, ::motion::core::cmd::KinPose& kinPos, size_t der, bool pullOnBnd) -> JobResult
{
  kinPos = ::motion::core::cmd::KinPose();

  if (way < 0.0)
  {
    if (pullOnBnd)
    {
      way = 0.0;
    }
    else
    {
      return JobResult::ERR_MATH;
    }
  }
  if (der == 0)
  {
    kinPos.m_axes[0] = radius * cos(way / radius);
    kinPos.m_axes[1] = radius * sin(way / radius);
  }
  else if (der == 1)
  {
    kinPos.m_axes[0] = -sin(way / radius);
    kinPos.m_axes[1] = cos(way / radius);
  }
  else if (der == 2)
  {
    kinPos.m_axes[0] = -cos(way / radius) / radius;
    kinPos.m_axes[1] = -sin(way / radius) / radius;
  }
  else if (der == 3)
  {
    kinPos.m_axes[0] = sin(way / radius) / POW2(radius);
    kinPos.m_axes[1] = -cos(way / radius) / POW2(radius);
  }
  return JobResult::STS_OK;
}
  };
  return straightLineDer;
}

GeoFunct TestPathConstraints::circle(double radius)
{
  GeoFunctDer functCircleDer = circleDer(radius);
  const GeoFunct functCircle{
  [functCircleDer](double way, ::motion::core::cmd::KinPose& kinPos, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult {return functCircleDer(way, kinPos, 0, false); } };
  return functCircle;
}

HRESULT TestPathConstraints::testAccRadialLimit()
{
  log(L"\n\n<BLUE><b>Running test to check the limitation of the path velocity by the radial acceleration limit.</b></BLUE>");

  constexpr double ACC_RADIAL_LIM = 0.25;   // radial acceleration limit
  constexpr double CURVATURE = 1.0;         // norm of the second derivative -> circle with radius 1.0
  constexpr double VEL_CMD = 1.0;           // commanded path velocity
  const double expVelRad = std::sqrt(ACC_RADIAL_LIM / CURVATURE);   // = 0.5

  // the axis limits must not limit the path dynamics for this test
  test::MockAxsCfg axs1Cfg;
  axs1Cfg.setLim({-2, 2, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});
  test::MockAxsCfg axs2Cfg;
  axs2Cfg.setLim({-2, 2, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});
  ::motion::core::cmd::KinAxsCfgT axisConfig {&axs1Cfg, &axs2Cfg};
  test::MockDia dia;

  ::motion::core::ipo::ZoneLimits pathLimits {VEL_CMD, 5.0, 6.0, 42.0, 53.0};
  const double targetIpoWay = 2.0 * ::motion::core::math::PI;   // full circle

  log(L"\nCheck path velocity on a curved path (curvature = %0.3f)...", CURVATURE);
  m_geoRead.setMockCurvature(CURVATURE);
  m_trajHelper.init(targetIpoWay, VEL_CMD, VEL_CMD, VEL_CMD, pathLimits.m_accMax, pathLimits.m_decMax);
  PathConstrains pathConstCurved;
  RETURN_TEST_RESULT_S(pathConstCurved.init(line(10.0, 10.0), axisConfig, nullptr, pathLimits, ACC_RADIAL_LIM, false, &m_trajHelper, &m_geoRead, 123, &dia), L"\nCan't init path constrains!", true);
  SinglePointData pointDataCurved{};
  RETURN_TEST_RESULT_S(pathConstCurved.calculate(0.0, pointDataCurved), L"\nCan't calculate data!", true);
  LOG_TEST_RESULT_FLT(pointDataCurved.m_pathConstrains.m_velMax, L"\nPath velocity must be limited by the radial acceleration!", expVelRad, ::motion::core::math::DBL_EQL_EPS);

  log(L"\nCheck path velocity on a straight path (no curvature -> no limitation)...");
  m_geoRead.setMockCurvature(0.0);
  m_trajHelper.init(targetIpoWay, VEL_CMD, VEL_CMD, VEL_CMD, pathLimits.m_accMax, pathLimits.m_decMax);
  PathConstrains pathConstStraight;
  RETURN_TEST_RESULT_S(pathConstStraight.init(line(10.0, 10.0), axisConfig, nullptr, pathLimits, ACC_RADIAL_LIM, false, &m_trajHelper, &m_geoRead, 123, &dia), L"\nCan't init path constrains!", true);
  SinglePointData pointDataStraight{};
  RETURN_TEST_RESULT_S(pathConstStraight.calculate(0.0, pointDataStraight), L"\nCan't calculate data!", true);
  LOG_TEST_RESULT_FLT(pointDataStraight.m_pathConstrains.m_velMax, L"\nPath velocity must not be limited on a straight path!", VEL_CMD, ::motion::core::math::DBL_EQL_EPS);

  return S_OK;
}

HRESULT TestPathConstraints::testSuppressRawIpoACS()
{
  log(L"\n\n<BLUE><b>Running test to check the path constrains with a suppressed axis (ACS) part.</b></BLUE>");

  constexpr double ACC_RADIAL_LIM = 0.25;   // radial acceleration limit
  constexpr double CURVATURE = 1.0;         // norm of the second derivative -> circle with radius 1.0
  const double expVelRad = std::sqrt(ACC_RADIAL_LIM / CURVATURE);   // = 0.5

  // the axis limits are very restrictive; they must not have any influence when the ACS part is suppressed
  test::MockAxsCfg axs1Cfg;
  axs1Cfg.setLim({-2, 2, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1});
  test::MockAxsCfg axs2Cfg;
  axs2Cfg.setLim({-2, 2, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1});
  ::motion::core::cmd::KinAxsCfgT axisConfig {&axs1Cfg, &axs2Cfg};
  test::MockDia dia;

  ::motion::core::ipo::ZoneLimits pathLimits {1.0, 5.0, 6.0, 42.0, 53.0};
  const double targetIpoWay = 2.0 * ::motion::core::math::PI;   // full circle

  log(L"\nCheck the path constrains without a radial acceleration limit (must be the commanded path limits)...");
  m_geoRead.setMockCurvature(CURVATURE);
  m_trajHelper.init(targetIpoWay, pathLimits.m_velMax, pathLimits.m_velMax, pathLimits.m_velMax, pathLimits.m_accMax, pathLimits.m_decMax);
  PathConstrains pathConstNoAccRad;
  RETURN_TEST_RESULT_S(pathConstNoAccRad.init(line(10.0, 10.0), axisConfig, nullptr, pathLimits, 0.0, true, &m_trajHelper, &m_geoRead, 123, &dia), L"\nCan't init path constrains!", true);
  SinglePointData pointDataNoAccRad{};
  RETURN_TEST_RESULT_S(pathConstNoAccRad.calculate(0.0, pointDataNoAccRad), L"\nCan't calculate data!", true);
  LOG_TEST_RESULT_FLT(pointDataNoAccRad.m_pathConstrains.m_velMax, L"\nPath velocity must not be limited by the axis limits!", pathLimits.m_velMax, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(pointDataNoAccRad.m_pathConstrains.m_accMax, L"\nPath acceleration must not be limited by the axis limits!", pathLimits.m_accMax, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(pointDataNoAccRad.m_pathConstrains.m_decMax, L"\nPath deceleration must not be limited by the axis limits!", pathLimits.m_decMax, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(pointDataNoAccRad.m_pathConstrains.m_jrkAccMax, L"\nPath jerk(acc) must not be limited by the axis limits!", pathLimits.m_jrkAccMax, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(pointDataNoAccRad.m_pathConstrains.m_jrkDecMax, L"\nPath jerk(dec) must not be limited by the axis limits!", pathLimits.m_jrkDecMax, ::motion::core::math::DBL_EQL_EPS);
  // without an axis relation the additional limits must be derived from the path limits
  LOG_TEST_RESULT_FLT(pointDataNoAccRad.m_pathConstrains.m_addLimits.m_decMaxAxsCfg, L"\nAdditional dec limit must be derived from the path limits!", pathLimits.m_decMax, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(pointDataNoAccRad.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg, L"\nAdditional jerk(dec) limit must be derived from the path limits!", pathLimits.m_jrkDecMax, ::motion::core::math::DBL_EQL_EPS);

  log(L"\nCheck the path velocity with an active radial acceleration limit...");
  m_geoRead.setMockCurvature(CURVATURE);
  m_trajHelper.init(targetIpoWay, pathLimits.m_velMax, pathLimits.m_velMax, pathLimits.m_velMax, pathLimits.m_accMax, pathLimits.m_decMax);
  PathConstrains pathConstAccRad;
  RETURN_TEST_RESULT_S(pathConstAccRad.init(line(10.0, 10.0), axisConfig, nullptr, pathLimits, ACC_RADIAL_LIM, true, &m_trajHelper, &m_geoRead, 123, &dia), L"\nCan't init path constrains!", true);
  SinglePointData pointDataAccRad{};
  RETURN_TEST_RESULT_S(pathConstAccRad.calculate(0.0, pointDataAccRad), L"\nCan't calculate data!", true);
  LOG_TEST_RESULT_FLT(pointDataAccRad.m_pathConstrains.m_velMax, L"\nPath velocity must be limited by the radial acceleration!", expVelRad, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(pointDataAccRad.m_pathConstrains.m_accMax, L"\nPath acceleration must not be limited by the axis limits!", pathLimits.m_accMax, ::motion::core::math::DBL_EQL_EPS);

  return S_OK;
}

