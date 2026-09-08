#include "stdafx.h"
#include <cmath>

#include "test_kin_jog_limit_helper.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/base/utility/fpu_helper.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "mockup_pool.h"

REGISTER_TEST(TestKinJogLimitHelper);
REGISTER_TEST_TO_GROUP(TestKinJogLimitHelper, JobTest);
REGISTER_TEST_TO_GROUP(TestKinJogLimitHelper, AutoTest);

using namespace motion::core::job;
using namespace motion::core;

// Define test constants
const test::TestZone TestKinJogLimitHelper::s_basicWorkAreaGoodStayInside {
  {-0.1, -0.1},   // min
  {0.4, 0.3}, // max
  cmd::OptionSafeZoneType::BASIC_WORK_AREA, // type
  "basicWorkAreaGoodStayInside"                       // name
};

const test::TestZone TestKinJogLimitHelper::s_basicWorkAreaGoodGoOutside {
  {-0.1, -0.1},   // min
  {0.15, 0.3}, // max
  cmd::OptionSafeZoneType::BASIC_WORK_AREA, // type
  "basicWorkAreaGoodGoOutside"                       // name
};

const test::TestZone TestKinJogLimitHelper::s_basicWorkAreaBadGoInside {
  {0.15, -0.1},   // min
  {0.4, 0.3}, // max
  cmd::OptionSafeZoneType::BASIC_WORK_AREA, // type
  "basicWorkAreaBadGoInside"                       // name
};

const test::TestZone TestKinJogLimitHelper::s_basicWorkAreaBadGoOutside {
  {-0.1, -0.1},   // min
  {0.0, 0.3}, // max
  cmd::OptionSafeZoneType::BASIC_WORK_AREA, // type
  "basicWorkAreaBadGoInside"                       // name
};

const test::TestZone TestKinJogLimitHelper::s_safeZone {
  {0.15, -1},   // min
  {0.2, 1}, // max
  cmd::OptionSafeZoneType::SAFE_ZONE,       // type
  "TestSafeZone"                            // name
};

// Define standard input for axis jogging
const TestKinJogLimitHelper::TestInput TestKinJogLimitHelper::s_axisJogInput {
  // startPose
  {                                 // KinPose struct
    {                               // PoseT m_pose
      {0.1, 0.2, 0.3},              // PositionT m_pos
      {0.0, 0.0, 0.0, 1.0}          // OrientationT m_ori (identity quaternion)
    },
    {0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}  // m_axes
  },
  true,                             // isAxisJog
  {0, 1, 2},                        // iterPos
  {0, 1, 2},                        // iterAxes
  {},                               // iterOri
  0.1,                              // initialIncrement  (jog to 0.2 in X direction)
  0.0,                              // factorOriPartOfJogDir
  1.0,                              // rotToLinFactor
  false,                            // oriPartInDir
  // normedDir - moving in X direction
  {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}
};

// position not reachable
const TestKinJogLimitHelper::TestInput TestKinJogLimitHelper::s_axisJogInput2 {
  // startPose
  {                                 // KinPose struct
    {                               // PoseT m_pose
      {0.1, 0.2, 0.3},              // PositionT m_pos
      {0.0, 0.0, 0.0, 1.0}          // OrientationT m_ori (identity quaternion)
    },
    {1.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}  // m_axes
  },
  true,                             // isAxisJog
  {0, 1, 2},                        // iterPos
  {0, 1, 2},                        // iterAxes
  {},                               // iterOri
  0.1,                              // initialIncrement
  0.0,                              // factorOriPartOfJogDir
  1.0,                              // rotToLinFactor
  false,                            // oriPartInDir
  // normedDir - moving in X direction
  {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}
};

// Define standard input for PCS jogging
const TestKinJogLimitHelper::TestInput TestKinJogLimitHelper::s_pcsJogInput {
  // startPose
  {                                 // KinPose struct
    {                               // PoseT m_pose
      {0.1, 0.2, 0.3},              // PositionT m_pos
      {0.0, 0.0, 0.0, 1.0}          // OrientationT m_ori (identity quaternion)
    },
    {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}  // m_axes
  },
  false,                            // isAxisJog
  {0, 1, 2},                        // iterPos
  {},                               // iterAxes
  {0, 1, 2},                        // iterOri
  0.1,                              // initialIncrement
  0.005,                            // factorOriPartOfJogDir
  2.0,                              // rotToLinFactor
  true,                             // oriPartInDir
  // normedDir - moving in X and Y directions
  {0.7071, 0.7071, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}
};

// startPose trafo not reachable
const TestKinJogLimitHelper::TestInput TestKinJogLimitHelper::s_pcsJogInput4 {
  // startPose
  {                                 // KinPose struct
    {                               // PoseT m_pose
      {1.1, -0.2, 0.3},             // PositionT m_pos
      {0.0, 0.0, 0.0, 1.0}          // OrientationT m_ori (identity quaternion)
    },
    {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}  // m_axes
  },
  false,                            // isAxisJog
  {0, 1, 2},                        // iterPos
  {},                               // iterAxes
  {0, 1, 2},                        // iterOri
  0.1,                              // initialIncrement
  0.005,                            // factorOriPartOfJogDir
  2.0,                              // rotToLinFactor
  true,                             // oriPartInDir
  // normedDir - moving in X and Y directions
  {0.7071, 0.7071, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}
};

// Define test cases
const std::vector<TestKinJogLimitHelper::TestCase> TestKinJogLimitHelper::s_testCases {
  //  name                                                                  input             safeZones                             axsCfg         forceTrafoError  expRootCause  expResult                     endPos
  {L"1. Normal axis jog, end of interpolation",                             s_axisJogInput,   {},                                   {0.0, 15.0},   false,           0,            JobResult::STS_OK,            {0.2, 0.2}},
  {L"2. Normal PCS jog, end of interpolation",                              s_pcsJogInput,    {},                                   {0.0, 15.0},   false,           0,            JobResult::STS_OK,            {0.17071, 0.27071}},
  {L"3a. Axis jog with basic work area (start inside, stay inside)",        s_axisJogInput,   {s_basicWorkAreaGoodStayInside},      {0.0, 15.0},   false,           0,            JobResult::STS_OK,            {0.2, 0.2}},
  {L"3b. Axis jog with basic work area (start inside, move outside)",       s_axisJogInput,   {s_basicWorkAreaGoodGoOutside},       {0.0, 15.0},   false,           2,            JobResult::STS_CHECK_FAILED,  {0.15, 0.2}},
  {L"3c. Axis jog with basic work area (start outside, move inside)",       s_axisJogInput,   {s_basicWorkAreaBadGoInside},         {0.0, 15.0},   false,           0,            JobResult::STS_OK,            {0.2, 0.2}},
  {L"3d. Axis jog with basic work area (start outside, move more outside)", s_axisJogInput,   {s_basicWorkAreaBadGoOutside},        {0.0, 15.0},   false,           2,            JobResult::STS_CHECK_FAILED,  {0.1, 0.2}},
  {L"4. PCS jog with safe zone",                                            s_pcsJogInput,    {s_safeZone},                         {0.0, 15.0},   false,           2,            JobResult::STS_CHECK_FAILED,  {0.156568, 0.256568}},
  {L"7. Axis limits",                                                       s_axisJogInput,   {},                                   {0.0, 0.15},   false,           1,            JobResult::STS_CHECK_FAILED,  {0.15, 0.2}},
  {L"8. Transformation error",                                              s_pcsJogInput,    {},                                   {0.0, 15.0},   true,            4,            JobResult::ERR_NOK,           {0, 0}},
  {L"9. Transformation NOT_REACHABLE",                                      s_pcsJogInput4,   {},                                   {2.0, 15.0},   false,           3,            JobResult::STS_CHECK_FAILED,  {1.1, -0.2}}
};

HRESULT TestKinJogLimitHelper::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;
  HRESULT res = S_OK;

  res |= testBasic();
  res |= testErrors();

  for (const auto& testCase : s_testCases)
  {
    res |= runSingleTestCase(testCase);
  }

  return res;
}

HRESULT TestKinJogLimitHelper::testBasic()
{
  log(L"\n<BLUE><b>------- do basic tests for KinJogLimitHelper -------</b></BLUE>");

  // Create a test environment with default values
  TestCase testCase {L"Basic Test", s_axisJogInput, {}, {}, false, 0, JobResult::STS_OK, {0,0}};
  Testenv testEnv(this, testCase);
  
  // Test findValidTargetPose with normal parameters
  {
    log(L"\nTesting findValidTargetPose with normal parameters...");
    cmd::KinPose startPose = testCase.m_input.m_startPose;
    cmd::KinPose targetPose;
    RootCause rootCause {};
    
    auto result = testEnv.m_limitHelper.findValidTargetPose(startPose, targetPose, true, rootCause);
    LOG_TEST_RESULT(result, L"\nUnexpected result!", JobResult::STS_OK);
    LOG_TEST_RESULT(rootCause.index(), L"\nUnexpected root cause!", 0);
    
    // Check that target position has changed in the direction we expected (X axis)
    bool moved = targetPose.m_axes[0] > startPose.m_axes[0];
    LOG_TEST_RESULT(moved, L"\nTarget position didn't move in the expected direction!", true);
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestKinJogLimitHelper::testErrors()
{
  log(L"\n<BLUE><b>------- do tests for error cases -------</b></BLUE>");

  // Create a test environment
  TestCase testCase{L"Error Test", s_axisJogInput, {}, {}, false, 0, JobResult::STS_OK, {0, 0}};
  Testenv testEnv(this, testCase);
  
  // Test transformation error
  {
    log(L"\nTesting transformation error...");
    
    // Set the command to fail transformation
    testEnv.m_cmd.setFwdFail(true);
    
    cmd::KinPose startPose = testCase.m_input.m_startPose;
    cmd::KinPose targetPose;
    RootCause rootCause {};
    
    auto result = testEnv.m_limitHelper.findValidTargetPose(startPose, targetPose, true, rootCause);
    LOG_TEST_RESULT(jobStatusFailed(result), L"\nExpected error result!", true);
  }

  // Create a test environment
  TestCase testCase2 {L"Error Test", s_axisJogInput2, {}, {}, false, 0, JobResult::STS_OK, {0,0}};
  Testenv testEnv2(this, testCase2);

  // Test non-reachable position
  {
    log(L"\nTesting non-reachable position...");

    testEnv2.m_cmd.setFwdFail(false);

    cmd::KinPose startPose = testCase2.m_input.m_startPose;
    cmd::KinPose targetPose;
    RootCause rootCause {};
    
    testEnv2.m_limitHelper.findValidTargetPose(startPose, targetPose, true, rootCause);
    LOG_TEST_RESULT(rootCause.index(), L"\nUnexpected root cause!", 3);    // RootCauseTrafoNotReachable
  }

  // Create a test environment
  TestCase testCase3 {L"Error Test", s_pcsJogInput, {}, {}, false, 0, JobResult::STS_OK, {0, 0}};
  Testenv testEnv3(this, testCase3);

  // Test jobStatusFailed for checkLinePCS()
  {
    log(L"\nTesting jobStatusFailed for checkLinePCS (generic error)...");

    testEnv3.m_safeZones.setCheckLinePCSResult(JobResult::ERR_NOK);

    cmd::KinPose startPose = testCase3.m_input.m_startPose;
    cmd::KinPose targetPose;
    RootCause rootCause {};

    auto result = testEnv3.m_limitHelper.findValidTargetPose(startPose, targetPose, true, rootCause);
    LOG_TEST_RESULT(jobStatusFailed(result), L"\nExpected error result!", false);

  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestKinJogLimitHelper::runSingleTestCase(const TestCase& testCase)
{
  log(L"\n<BLUE><b>------- run test case \'%ls\' -------</b></BLUE>", testCase.m_name);
  Testenv testEnv(this, testCase);

  // Configure test environment based on test case
  if (testCase.m_forceTrafoError) {
    testEnv.m_cmd.setBwdFail(true);
  }
  
  // Add safe zones if specified
  for (const auto& zone : testCase.m_safeZones) {
    testEnv.m_safeZones.addSafeZone(zone);
  }
  
  // Call the function we're testing
  cmd::KinPose startPose = testCase.m_input.m_startPose;
  cmd::KinPose targetPose;
  RootCause rootCause {};
  
  log(L"\ncall findValidTargetPose...");
  auto res = testEnv.m_limitHelper.findValidTargetPose(
      startPose, 
      targetPose, 
      testCase.m_input.m_isAxisJog, 
      rootCause
  );

  // Check results
  log(L"\ncheck for expected result...");
  LOG_TEST_RESULT(res, L"\nUnexpected result found!", testCase.m_expResult);
  
  // If we expect success, check the root cause
  if ((res == JobResult::STS_OK) || (res == JobResult::STS_CHECK_FAILED))
  {
    log(L"\ncheck for expected root cause...");
    LOG_TEST_RESULT(rootCause.index(), L"\nUnexpected root cause found!", testCase.m_expRootCause);
    
    log(L"\ncheck that the expected target position have been reached...");
    if (testCase.m_input.m_isAxisJog)
    {
      LOG_TEST_RESULT_FLT_ARRY(targetPose.m_axes, L"\nUnpexected target position found!", testCase.m_endPos, 2, STD_EPS);
    }
    else
    {
      LOG_TEST_RESULT_FLT_ARRY(targetPose.m_pose.m_pos, L"\nUnpexected target position found!", testCase.m_endPos, 2, STD_EPS);
    }
  }

  log(L"\ndone!\n");
  return S_OK;
}

TestKinJogLimitHelper::Testenv::Testenv(TestKinJogLimitHelper* /*test*/, const TestCase& testCase):
  m_frame(&m_cmd),
  m_limitHelper(
    const_cast<TestCase&>(testCase).m_input.m_isAxisJog,
    const_cast<TestCase&>(testCase).m_input.m_iterPos,
    const_cast<TestCase&>(testCase).m_input.m_iterAxes,
    const_cast<TestCase&>(testCase).m_input.m_iterOri,
    const_cast<TestCase&>(testCase).m_input.m_initialIncrement,
    const_cast<TestCase&>(testCase).m_input.m_factorOriPartOfJogDir,
    const_cast<TestCase&>(testCase).m_input.m_rotToLinFactor,
    const_cast<TestCase&>(testCase).m_input.m_oriPartInDir,
    const_cast<TestCase&>(testCase).m_input.m_normedDir,
    &m_geoIf,
    &m_cmd,
    &m_obj,
    &m_safeZones,
    &m_kinAxsCfg
  )
{
  // Initialize the mock objects and interfaces

  // Set up the geometry interface
  m_geoIf.setKinPoseInfo(cmd::KinPoseInfo());

  // Set expected root cause for different test cases
  if (testCase.m_expRootCause == 2)
  {
    m_safeZones.setBasicWorkAreaResult(BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY);
  }

  // Configure mock axes if needed
  if (testCase.m_expRootCause == 1)
  {
    // Configure axis limits in the X direction
    m_axsCfg[0].setLimPosMin(testCase.m_axsCfg[0]);
    m_axsCfg[0].setLimPosMax(testCase.m_axsCfg[1]);
  }

  for (std::uint8_t i = 0; i < 3; i++)
  {
    m_kinAxsCfg.getRef().m_axsCfg[i] = &m_axsCfg[i];
    m_kinAxsCfg.getRef().m_axsCfg[i] = &m_axsCfg[i];
  }
}
