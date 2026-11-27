#include "stdafx.h"

#include <cmath>

#include "test_cmd_transition.h"

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_data_defs.h"

#include "motion/base/defines/math_defs.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

#include "motion/base/utility/fpu_helper.h"

REGISTER_TEST(TestCmdTransition);
REGISTER_TEST_TO_GROUP(TestCmdTransition, JobTest);
REGISTER_TEST_TO_GROUP(TestCmdTransition, AutoTest);


using namespace motion::core::job;
using namespace motion::core::cmd;
using namespace motion::core;



/// @brief returning an error
GeoFunctTest Error1 = [] (double /*way*/, ::motion::core::cmd::KinPose& /*dest*/, ::motion::core::math::DerivOrder /*derivOrder*/, std::optional<::motion::core::cmd::PoseT>& poseMCS) -> JobResult
{
  poseMCS = ::motion::core::cmd::PoseT {.m_pos {1, 2, 3}, .m_ori = {1,2,3,4}};
  return JobResult::ERR_TRAFO_UNREACHABLE;
};

/// @brief A line from (-1;0) to (1;1) (length 2)
GeoFunctTest Line1 = [] (double way, ::motion::core::cmd::KinPose& dest, ::motion::core::math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
    dest = ::motion::core::cmd::KinPose();
    switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = way - 1.0;
      dest.m_axes[1] = way * 0.5;
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {1.0, 0.5, 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A line from (1;1) to (2;1.5) (length 1)
GeoFunctTest Line2 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = way + 1.0;
      dest.m_axes[1] = way * 0.5 + 1.0;
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {1.0, 0.5, 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A line from (0;1) to (1;1) (length 1)
GeoFunctTest Line3 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = way;
      dest.m_axes[1] = 1.0;
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {1.0, 0.0, 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A line from (1;1) to (1;3) (length 2)
GeoFunctTest Line4 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = 1.0;
      dest.m_axes[1] = 1.0 + way;
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {0.0, 1.0, 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A line from (1;1) to (1.0141;1.99) (length 1)
GeoFunctTest Line5 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = 1.0 + way * 0.99;
      dest.m_axes[1] = 1.0 + way * 0.0141;
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {0.99, 0.0141, 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A line from (1;1) to (1.0141;1.99) (length 1)
GeoFunctTest Line6 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = 1.0 + way * 0.99994;
      dest.m_axes[1] = 1.0 + way * 0.00005;
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {0.99994, 0.00005, 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A counter-clock-wise quarter circle with radius 1 from (1;1) to (2;2) (length PI/2)
GeoFunctTest Arc1 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = 1.0 + sin(way);
      dest.m_axes[1] = 2.0 - cos(way);
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {cos(way), sin(way), 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A counter-clock-wise quarter circle with radius 1 from (0;2) to (1;1) (length PI/2)
GeoFunctTest Arc2 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = 1.0 - cos(way);
      dest.m_axes[1] = 2.0 - sin(way);
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {sin(way), -cos(way), 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A clock-wise quarter circle with radius 1 from (0;0) to (1;1) (length PI/2)
GeoFunctTest Arc3 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = 1.0 - cos(way);
      dest.m_axes[1] = sin(way);
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {sin(way), cos(way), 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};

/// @brief A clock-wise quarter circle with radius 2 from (1;1) to (3;-1) (length PI)
GeoFunctTest Arc4 = [] (double way, ::motion::core::cmd::KinPose& dest, math::DerivOrder derivOrder, std::optional<::motion::core::cmd::PoseT>& /*poseMCS*/) -> JobResult
{
  double r = 2.0;
  dest = ::motion::core::cmd::KinPose();
  switch (derivOrder)
  {
    case math::DerivOrder::DER_0:
      dest.m_axes[0] = 1.0 + sin(way / r) * r;
      dest.m_axes[1] = 1.0 - r + cos(way / r) * r;
      break;
    case math::DerivOrder::DER_1:
      dest.m_pose.m_pos = {cos(way / r), -sin(way / r), 0.0};
      break;
    default:
      break;
  }
  return JobResult::STS_OK;
};



const std::vector<TestCmdTransition::TestCase> TestCmdTransition::s_testCases{
  // name                                                                                way1            way2              haveLH haveJob  LH result                          exp. result                        Geo1    Geo2    accReserve      jrkReserve     expEndVel                      expStartVel                    suppressRawIpoValue
  {L"Err1. test without look ahead object in own command",                              0,              0,               false, true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                  false},
  {L"Err2. test with look ahead failing with some error",                               0,              0,               true,  true,    JobResult::ERR_INVALID_PARAMETER,  JobResult::ERR_INVALID_PARAMETER,  Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             0,                               false},
  {L"Err3. test with last command in buffer",                                           0,              0,               true,  true,    JobResult::ERR_DATA_NOT_EXIST,     JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                  false},
  {L"Err4. test with no JobObject in next command",                                     0,              0,               true,  false,   JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                  false},
  {L"Err5. test with failing geometry job list (1. cmd)",                               1,              2,               true,  true,    JobResult::STS_OK,                 JobResult::ERR_MATH,               Error1, Line2,  {1.0, 1.0},     {1.0, 1.0},    1,                             1,                               false},
  {L"Err6. test with failing geometry job list (2. cmd)",                               1,              2,               true,  true,    JobResult::STS_OK,                 JobResult::ERR_MATH,               Line2,  Error1, {1.0, 1.0},     {1.0, 1.0},    1,                             1,                               false},
  {L"1. test with cmds on a line",                                                       2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    ipo::STD_DEFAULT_UPPER_LIMIT,  ipo::STD_DEFAULT_UPPER_LIMIT,   false},
  {L"2. test with cmds nearly on a line",                                                1,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line3,  Line5,  {1.0, 1.0},     {1.0, 1.0},    0.42553191,                    0.42553191,                     false},
  {L"3. test with othogonal line cmds",                                                  1,              2,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line3,  Line4,  {1.5, 2.0},     {2.0, 2.0},    0.009,                         0.009,                          false},
  {L"4. test with line + tangential circle",                                             1,              math::HALF_PI,   true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line3,  Arc1,   {11.0, 11.0},   {1.0, 1.0},    0.15491933,                    0.15491933,                     false},
  {L"5. test with tangential arcs (both ccw)",                                           math::HALF_PI,  math::HALF_PI,   true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Arc2,   Arc1,   {1.0, 1.0},     {1.0, 1.0},    ipo::STD_DEFAULT_UPPER_LIMIT,  ipo::STD_DEFAULT_UPPER_LIMIT,                     false},
  {L"6. test with tangential arcs (cw and ccw)",                                         math::HALF_PI,  math::HALF_PI,   true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Arc3,   Arc1,   {1.0, 1.0},     {3.0, 3.0},    0.18973666,                    0.18973666,                     false},
  {L"7. test with tangential arcs with different radius (cw and cw)",                    math::HALF_PI,  math::PI,        true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Arc3,   Arc4,   {1.0, 1.0},     {2.0, 2.0},    0.30983868,                    0.30983868,                     false},
  {L"8. test with cmds on a line, but first have no way",                                0,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false},
  // Test Cases from BUGfix 822822 Motion brake ramp jumps with polytrans values of 0 and results in fast uncontrolled behaviour: https://rb-msvs-alm.de.bosch.com/tfs/Col-DCIATE3_EDC/PD_EDC/_workitems/edit/822822
  {L"9. test with cmds on a line, but standstill because of zero AccReserve",            2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line3,  {0.0, 0.0},     {1.0, 1.0},    0,                             0,                              false},
  {L"10. test with cmds on a line, but standstill because of zero JrkReserve",           2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line3,  Arc1,   {1.0, 1.0},     {0.0, 0.0},    0,                             0,                              false},

  {L"11. suppressRawIpo=true with cmds on same line (should use max vel)",               2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    ipo::STD_MAX_PATH_VELOCITY_VAL,ipo::STD_MAX_PATH_VELOCITY_VAL, true},
  {L"12. suppressRawIpo=true with orthogonal cmds (should brake to standstill)",         1,              2,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line3,  Line4,  {1.5, 2.0},     {2.0, 2.0},    0.0,                           0.0,                            true},
  {L"13. suppressRawIpo=false with cmds on line (should use normal calculation)",        2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    ipo::STD_DEFAULT_UPPER_LIMIT,  ipo::STD_DEFAULT_UPPER_LIMIT,   false},
  {L"14. suppressRawIpo=true with tangential cmds (should use max vel)",                 1,              math::HALF_PI,   true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line3,  Arc1,   {11.0, 11.0},   {1.0, 1.0},    ipo::STD_MAX_PATH_VELOCITY_VAL,ipo::STD_MAX_PATH_VELOCITY_VAL, true},
  {L"15. suppressRawIpo=true with arcs having direction change (should use max vel)",    math::HALF_PI,  math::HALF_PI,   true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Arc3,   Arc1,   {1.0, 1.0},     {3.0, 3.0}, ipo::STD_MAX_PATH_VELOCITY_VAL, ipo::STD_MAX_PATH_VELOCITY_VAL,   true},
  {L"16. suppressRawIpo=true with zero way first cmd (should copy transition vel)",      0,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 true},
  {L"17. suppressRawIpo=true with zero way second cmd (should be zero)",                 2,              0,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0.0,                           0.0,                            true},
  {L"18. suppressRawIpo=true with nearly same direction (should use max vel)",           1,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line3,  Line6,  {1.0, 1.0},     {1.0, 1.0},    ipo::STD_MAX_PATH_VELOCITY_VAL,ipo::STD_MAX_PATH_VELOCITY_VAL, true},

  // Test cases for the look ahead over commands, that do not interrupt the continuous motion (suspended, zero way)
  {L"19. skip one suspended command",                                                    2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    ipo::STD_DEFAULT_UPPER_LIMIT,  ipo::STD_DEFAULT_UPPER_LIMIT,   false,
   {{.m_suspended = true}}},
  {L"20. skip one zero way command",                                                     2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    ipo::STD_DEFAULT_UPPER_LIMIT,  ipo::STD_DEFAULT_UPPER_LIMIT,   false,
   {{.m_zeroWay = true}}},
  {L"21. skip several suspended and zero way commands",                                  2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    ipo::STD_DEFAULT_UPPER_LIMIT,  ipo::STD_DEFAULT_UPPER_LIMIT,   false,
   {{.m_suspended = true}, {.m_zeroWay = true}, {.m_suspended = true, .m_zeroWay = true}}},
  {L"22. stop at a command without movement",                                            2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {{.m_movement = false}}},
  {L"23. stop at a command without movement after skipped commands",                     2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {{.m_suspended = true}, {.m_movement = false}}},
  {L"24. stop at a suspended command without movement",                                  2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {{.m_suspended = true, .m_movement = false}}},
  {L"25. stop at a non kinematic command",                                               2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {{.m_isKinCmd = false}}},
  {L"26. stop when the look ahead provides no command",                                  2,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {},    true},
  {L"27. buffer end reached after skipped commands",                                     2,              1,               true,  true,    JobResult::ERR_DATA_NOT_EXIST,     JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {{.m_suspended = true}, {.m_zeroWay = true}}},
  {L"28. no JobObject in the next command after skipped commands",                       2,              1,               true,  false,   JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {{.m_suspended = true}}},
  {L"29. own command with zero way and skipped commands",                                0,              1,               true,  true,    JobResult::STS_OK,                 JobResult::STS_OK,                 Line1,  Line2,  {1.0, 1.0},     {1.0, 1.0},    0,                             START_VEL_INIT,                 false,
   {{.m_suspended = true}}},
};

HRESULT TestCmdTransition::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;

  HRESULT res = testMisc();

  for (const auto& testCase : s_testCases)
  {
    res |= runSingleTestCase(testCase);
  }

  log(L"\n");

  return res;
}

HRESULT TestCmdTransition::testMisc()
{
  log(L"\n\n<BLUE><b>Misc tests...</b></BLUE>");

  CmdTransition cmdTrans;
  log(L"\nCall setCmdStartTransitionVel()...");
  cmdTrans.setCmdStartTransitionVel(1.2);      // just for code coverage

  test::MockJobDataHandler jdh;
  KinAxsCfg axsCfg;
  KinAxsCfg::registerPublish(&jdh, &SectionNameList::g_initPrep, "dummy", &axsCfg);
  log(L"\nCall registerInputs with just a few JobData sets...");
  LOG_TEST_RESULT(cmdTrans.registerInputs(&jdh), L"\nUnexpected result!", JobResult::ERR_DATA_NEVER_WRITTEN);

  return S_OK;
}

HRESULT TestCmdTransition::runSingleTestCase(const TestCase& testCase)
{
  log(L"\n\n<BLUE><b>Running test case \'%ls\'...</b></BLUE>", testCase.m_name);
  TestEnv testEnv(this, testCase);

  auto jobRes = JobResult::STS_LOOKAHEAD_REQUIRED;
  while (jobRes == JobResult::STS_LOOKAHEAD_REQUIRED)
  {
    jobRes = testEnv.m_jobList.runAllJobs();
  }

  log(L"\nCheck result...");
  LOG_TEST_RESULT(jobRes, L"\nUnexpected result!", testCase.m_expReturn);

  if (jobRes == JobResult::STS_OK)
  {
    log(L"\nCheck own command end velocity...");
    const CmdTransitionLimit* translim {};
    CmdTransitionLimit::readWhenAvailable(&testEnv.m_myCmd.m_jdh, &SectionNameList::g_modCmdTransitionLim, SectionMatchMode::MATCH_SECTION_BEFORE, translim);
    RETURN_TEST_RESULT_SET_PTR(translim, L"\nCmdTransition is not provided in the own command!");
    LOG_TEST_RESULT_FLT(translim->get().m_velLimitEnd, L"\nUnexpected result as command end velocity found!", testCase.m_expEndVel, STD_EPS);

    log(L"\nCheck next command start velocity...");
    LOG_TEST_RESULT_FLT(testEnv.m_nextVelStart, L"\nUnexpected result as command start velocity found!", testCase.m_expStartVel, STD_EPS);
  }

  return S_OK;
}

JobResult TestCmdTransition::TestLookAhead::requireAndGetNextData(::motion::core::job::IJobDataHandler*& jdh, ::motion::core::cmd::ICmd*)
{
  if (!m_didLookAhead)
  {
    m_didLookAhead = true;
    return JobResult::STS_LOOKAHEAD_REQUIRED;
  }
  if (m_cmdIdx < m_testCase.m_skipCmds.size())
  {
    // deliver one of the commands, that have to be skipped by the continuous motion
    auto& skipCmd = *m_testEnv.m_skipCmds[m_cmdIdx];
    ++m_cmdIdx;
    m_newestCmd = &skipCmd.m_cmd;
    jdh = &skipCmd.m_jdh;
    return JobResult::STS_OK;
  }
  if (m_cmdIdx > m_testCase.m_skipCmds.size())
  {
    // all commands of the test case are consumed --> behave like "no more commands in buffer"
    return JobResult::ERR_DATA_NOT_EXIST;
  }
  ++m_cmdIdx;
  m_newestCmd = &m_testEnv.m_nextCmd.m_cmd;
  jdh = &m_testEnv.m_nextCmd.m_jdh;
  return m_testCase.m_lhRes;
}

ICmd* TestCmdTransition::TestLookAhead::getNewestCmd() const
{
  if (!m_didLookAhead || m_testCase.m_newestCmdNull)
  {
    return nullptr;
  }
  return m_newestCmd;
}

TestCmdTransition::TestEnv::TestEnv(TestCmdTransition* test, const TestCase& data) :
  m_myCmd(*this, data, data.m_myWay, data.m_myGeoFct),  m_nextCmd(*this, data, data.m_nextWay, data.m_nextGeoFct), m_testObj(test, *this, data), m_objPtr(&m_testObj), m_nextJobObj(m_nextVelStart)
{
  IObjPtr::registerPublish(&m_myCmd.m_jdh, &SectionNameList::g_objData, "TestEnv", &m_objPtr);
  KinAxsCfg::registerPublish(&m_myCmd.m_jdh, &SectionNameList::g_initPrep, "TestEnv", &m_axsCfg);
  SuppressRawIpoAxisPartJD::registerPublish(&m_myCmd.m_jdh, &SectionNameList::g_initPrep, "TestEnv", &m_suppressRawIpoJD);

  m_cmdTrans.addJobsToPrepare(&m_jobList);
  m_cmdTrans.registerOutputs(&m_myCmd.m_jdh);
  m_cmdTrans.registerInputs(&m_myCmd.m_jdh);

  m_axsCfg1.setLim({-1, 1, 4, 4, 3, 3, 12, 12});        // Cimcorp Y-Axis
  m_axsCfg1.getFlatItems()->setItem<double>(cfg::AxsCfgFlatItemsEnum::AXS_ACC_RESERVE, data.m_accReserve[0]);
  m_axsCfg1.getFlatItems()->setItem<double>(cfg::AxsCfgFlatItemsEnum::AXS_JRK_RESERVE, data.m_jrkReserve[0]);
  m_axsCfg2.setLim({-1, 1, 4, 4, 3, 3, 12, 12});        // Cimcorp Y-Axis
  m_axsCfg2.getFlatItems()->setItem<double>(cfg::AxsCfgFlatItemsEnum::AXS_ACC_RESERVE, data.m_accReserve[1]);
  m_axsCfg2.getFlatItems()->setItem<double>(cfg::AxsCfgFlatItemsEnum::AXS_JRK_RESERVE, data.m_jrkReserve[1]);
  m_suppressRawIpoJD.set(data.m_suppressRawIpo);

  // the own command is marked as "zero way" when it has no way (done by the GeometryHandler in the real system)
  m_myCmd.m_cmd.setCmdFlag(cmd::kin::CmdFlag::ZERO_WAY, data.m_myWay == 0.0);

  for (const auto& skipData : data.m_skipCmds)
  {
    auto& skipCmd = m_skipCmds.emplace_back(std::make_unique<TestDataCmd>(*this, data, 1.0, Line3));
    skipCmd->setCmdFlags(skipData);
  }
}

void TestCmdTransition::TestDataCmd::setCmdFlags(const SkipCmdData& skipData)
{
  m_cmd.setCmdFlag(cmd::kin::CmdFlag::SUSPENDED, skipData.m_suspended);
  m_cmd.setCmdFlag(cmd::kin::CmdFlag::ZERO_WAY, skipData.m_zeroWay);
  m_cmd.setCmdFlag(cmd::kin::CmdFlag::MOVEMENT_CMD, skipData.m_movement);
  m_cmd.setIsKinCmd(skipData.m_isKinCmd);
}

TestCmdTransition::TestDataCmd::TestDataCmd(TestEnv& testEnv, const TestCase& testCase, double totalWay, GeoFunctTest geoFct) :
  m_cmd(testEnv, testCase, m_geoPos.getRef(), [geoFct] (double way, ::motion::core::cmd::KinPose& dest, std::optional<::motion::core::cmd::PoseT>& poseMCS){return geoFct(way, dest, math::DerivOrder::DER_0, poseMCS);}), m_cmdPtr(&m_cmd), m_frame(&m_cmd)
{
  ICmdPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestDataCmd", &m_cmdPtr);
  m_pathGeo.setMockPathLength(totalWay);
  m_pathGeo.setMockGeoFunc(geoFct);
  m_iGeoReadPtr.set(&m_pathGeo);
  IGeometryReadPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestDataCmd", &m_iGeoReadPtr);
  KinematicsPos::registerPublish(m_cmd.toICmd()->getJobDataHandler(), &SectionNameList::g_geometryPathACS, "TestDataCmd", &m_geoPos);

  // every test command is a normal movement command (like the GeometryHandler marks it in the real system)
  m_cmd.setCmdFlag(cmd::kin::CmdFlag::MOVEMENT_CMD, true);
}

JobResult TestCmdTransition::TestCmd::runGeometryJobList(double length)
{
  std::optional<::motion::core::cmd::PoseT> poseMCS {};
  return m_geoFct(length, m_geoPosDest, poseMCS);
}
