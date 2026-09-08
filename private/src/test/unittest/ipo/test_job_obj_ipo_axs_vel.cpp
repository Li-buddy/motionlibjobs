/// @file
///
/// This file is part of the motion library and implements the unit test for a job object for
/// the axis interpolator when moving in velocity command (could be velocity mode
/// or position mode in drive).
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


#include "stdafx.h"
#include <cmath>

#include "test_job_obj_ipo_axs_vel.h"

#include "ipo/job_obj_ipo_axs_vel.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/double_vector_helper.h"


REGISTER_TEST(TestJobObjIpoAxsVel);
REGISTER_TEST_TO_GROUP(TestJobObjIpoAxsVel, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjIpoAxsVel, AutoTest);


// namespaces
using namespace motion::core;
using namespace motion::core::ipo;
using namespace motion::core::job;



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


const std::vector<TestJobObjIpoAxsVel::TestCase> TestJobObjIpoAxsVel::s_testCases{
  // name                                                     targetVel   startPos   startVel   startAcc   modulo   ovrChange                         plot      distToTargetChangeAtOvr
  {L"1.1 simple test case",                                   500,        30,        0,         0,         false,   {},                               false },
  {L"1.2 simple test case, negative target velocity",        -500,        30,        0,         0,         false,   {},                               false },
  {L"2.1 test with velocity change",                          500,        90,        0,         0,         false,   {{1000, 0.02, 1}},                false },
  {L"2.2 test with acceleration change",                      500,        10,        0,         0,         false,   {{500, 1, 0.5}},                  false },
  {L"2.3 velocity change after reached targetVel",            1000,       0,         700,       0,         false,   {{875, 0.08, 1}},                 false },
  {L"2.4 test with velocity change to zero",                  500,        90,        0,         0,         false,   {{500, 0, 1}, {1200, 0.01, 0.2}}, false },
  {L"2.5 velocity change, neg. target vel",                  -500,        90,        0,         0,         false,   {{1000, 0.02, 1}},                false },
  {L"2.6 acc change, neg. target vel",                       -500,        10,        0,         0,         false,   {{500, 1, 0.5}},                  false },
  {L"2.7 late vel change, neg. target vel",                  -1000,       0,        -700,       0,         false,   {{875, 0.08, 1}},                 false },
  {L"2.8 vel change to zero, neg. target vel",               -500,        90,        0,         0,         false,   {{500, 0, 1}, {1200, 0.01, 0.2}}, false },
  {L"3.1 simple test case with negative initial velocity",    750,       -100,      -400,       0,         false,   {},                               false },
  {L"3.2 simple test case with positive initial velocity",    750,       -100,       400,       0,         false,   {},                               false },
  {L"3.3 test case with negative initial vel and acc",        750,       -100,      -400,      -20,        false,   {},                               false },
  {L"3.4 test case with positive initial vel and acc",        750,       -100,       400,       20,        false,   {},                               false },
  {L"3.5 negative initial vel and acc; override change",      750,       -100,      -400,      -20,        false,   {{500, 0, 1}},                    false,    true },
  {L"4.1 simple test case with modulo",                       300,        10,        100,       0,         true,    {},                               false },
  {L"4.2 simple test case with modulo, faster",               1000,       25,        0,         0,         true,    {},                               false },
  {L"4.3 simple test case with modulo, neg. target vel",     -300,        10,        100,       0,         true,    {},                               false },
  {L"4.4 test case with modulo, neg. target vel, fast",      -1000,       25,        0,         0,         true,    {},                               false },
  {L"5.1 modulo and override change",                         500,        50,        0,         0,         true,    {{1000, 0.01, 1}},                false },
  {L"5.2 modulo and override change, neg. target vel",       -500,        50,        0,         0,         true,    {{1000, 0.01, 1}},                true },
};

const std::vector<TestJobObjIpoAxsVel::TestCasesDriveSLS> TestJobObjIpoAxsVel::s_testCasesDriveSLS {
  //name                                                      velSLS    opModeSLS                                                           velCmdMax   velActCmdExp
  {L"1. Lower SLS velocity set but SOM_NORMAL_MODE",          0.2,      ::motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE,          1.0,        1.0},
  {L"2. Lower SLS velocity set and SOM_SAFE_LIMITED_SPEED",   0.2,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,   1.0,        0.2},
  {L"3. Higher SLS velocity set and SOM_SAFE_LIMITED_SPEED",  3.0,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,   1.0,        1.0},
  {L"4. SLS velocity set and SOM_SAFE_HOLD",                  2.0,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_HOLD,            1.0,        0.0},
};


HRESULT TestJobObjIpoAxsVel::doTest()
{
  HRESULT res = S_OK;

  res |= testRegisterFails();
  res |= simpleTest();
  res |= testSLS();
  res |= calcTests();
  res |= testMotionCmdFlag();

  return res;
}

HRESULT TestJobObjIpoAxsVel::testMotionCmdFlag()
{
  log(L"\n<b>------- Test MOTION_CMD CmdFrameFlag (vel) -------</b>");

  // Use the first test case (positive velocity) - velocity commands always generate motion
  TestEnv testEnv(s_testCases[0]);

  // Link a MockCmdFrame to the command so getFrame() is non-null
  test::MockCmdFrame cmdFrame(&testEnv.m_cmd);

  ipo::JobObjIpoAxsVel ipoAxs;
  RETURN_TEST_RESULT_S(testEnv.registerAll(this, ipoAxs), L"\nCan't initialize test environment for testMotionCmdFlag!", S_OK);

  log(L"\n\tRun preExecution job list...");
  LOG_TEST_RESULT(testEnv.m_jlPreExec.runAllJobs(), L"\nExpected success from preexecution!", JobResult::STS_OK);

  log(L"\n\tCheck that MOTION_CMD flag is set (velocity cmd always generates motion)...");
  LOG_TEST_RESULT(testEnv.m_cmd.getFrame()->getCmdFrameFlag(cmd::CmdFrameFlags::MOTION_CMD),
                  L"\nMOTION_CMD flag expected to be true after preexecute() for velocity command!", true);

  log(L"\n");
  return (testEnv.m_cmd.getFrame()->getCmdFrameFlag(cmd::CmdFrameFlags::MOTION_CMD) ? S_OK : E_FAIL);
}

HRESULT TestJobObjIpoAxsVel::testRegisterFails()
{
  JobObjIpoAxsVel ipoAxs;
  test::MockJobList jl;
  test::MockJobDataHandler jdh;

  log(L"\n\n<BLUE><b>------- Test some error handling ---------</b></BLUE>\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipoAxs.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);
  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(ipoAxs.addJobsToJoblist(&jl, static_cast<JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipoAxs.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);
  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipoAxs.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerOutputs() normal (should return OKAY)...");
  LOG_TEST_RESULT(ipoAxs.registerOutputs(&jdh), L"Command should return OKAY.", JobResult::STS_OK);
  log(L"\nTry run registerOutputs() a second time (should return ERR_DATA_DOUBLE_WRITE)...");
  LOG_TEST_RESULT(ipoAxs.registerOutputs(&jdh), L"Command should return ERR_DATA_DOUBLE_WRITE.", JobResult::ERR_DATA_DOUBLE_WRITE);
  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(ipoAxs.addJobsToJoblist(&jl, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", JobResult::ERR_JOBLIST_IS_EMPTY);

  test::MockJobDataHandler jdh2;
  log(L"\nTry run registerInputs() without any registered job data handler (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(ipoAxs.registerInputs(&jdh2), L"Command should return ERR_DATA_NEVER_WRITTEN.", JobResult::ERR_DATA_NEVER_WRITTEN);

  return S_OK;
}

HRESULT TestJobObjIpoAxsVel::simpleTest()
{
  log(L"\n\n<BLUE><b>------- Test some simple functions ---------</b></BLUE>\n");

  JobObjIpoAxsVel ipoAxs;

  log(L"\nTry run createNew()...");
  auto dummy = ipoAxs.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  LOG_TEST_RESULT_STRING(ipoAxs.getID(), L"\nUnexpected job ID!", "motion::core::ipo::JobObjIpoAxsVel");

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(ipoAxs.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjIpoAxsVel::calcTests()
{
  HRESULT res = S_OK;

  for (const auto& testCase : s_testCases)
  {
    log(L"\n\n<BLUE><b>------- Do calculation test \"%ls\" ---------</b></BLUE>\n", testCase.m_name);
    res |= doCalcTest(testCase);
  }

  return res;
}

HRESULT TestJobObjIpoAxsVel::doCalcTest(const TestCase& testCase)
{
  TestEnv testEnv(testCase);
  JobObjIpoAxsVel ipoAxs;
  log(L"\nInit test...");
  RETURN_TEST_RESULT_S(testEnv.registerAll(this, ipoAxs), L"\nCan't initialize the test environment!", S_OK);

  testEnv.m_targetVel.set(testCase.m_targetVel);
  testEnv.m_axsObj.getData()->setIpoPos(testCase.m_startPos);
  testEnv.m_axsObj.getData()->setIpoVel(testCase.m_startVel);
  testEnv.m_axsObj.getData()->setIpoAcc(testCase.m_startAcc);

  log(L"\nRun preexecution...");
  LOG_TEST_RESULT(testEnv.m_jlPreExec.runAllJobs(), L"\nExpected success from preexecution!", JobResult::STS_OK);

  log(L"\nRun execution until velocity is constant...");
  auto ovrChange = testCase.m_ovrChange;
  std::uint32_t cycle {};
  std::uint32_t addCycles {};
  while (cycle < 5000)
  {
    while (!ovrChange.empty() && (ovrChange[0].m_cycle == cycle))
    {
      log(L"\ncycle %u: change override (vel=%f; acc=%f)...", cycle, ovrChange[0].m_velOvr, ovrChange[0].m_accOvr);
      testEnv.m_axsObj.getData()->getVelOverrideData().setOverrideValueUser(ovrChange[0].m_velOvr);
      testEnv.m_axsObj.getData()->getAccOverrideData().setOverrideValueUser(ovrChange[0].m_accOvr);
      ovrChange.erase(ovrChange.begin());
    }

    // do the first cycle with remaining time 0.0, that we see clearly the start pos and vel
    testEnv.m_axsObj.setRemainingCycleTime(cycle == 0 ? 0.0 : testEnv.m_axsObj.getCycleTime());
    testEnv.m_jlExec.resetJobListExecution();
    if (testEnv.m_jlExec.runAllJobs() != JobResult::STS_OK)
    {
      error(L"\n%ls:%d Error in execution occured (in cycle %u)!", LITERALWIDECHAR(__FILE__), __LINE__, cycle);
      return E_FAIL;
    }
    testEnv.logExecutionCycle();
    if (fabs(testEnv.m_ipoAcc->get()) < STD_EPS)
    {
      if (addCycles == 0)
      {
        log(L"\nreached acceleration 0 at cycle %u; finish test case after 250 additional cycles (when no further change)...", cycle);
      }
      ++addCycles;
      if (addCycles > 250)
      {
        break;
      }
    }
    else
    {
      addCycles = 0;
    }
    ++cycle;
  }

  return checkTestResults(testCase, testEnv);
}

HRESULT TestJobObjIpoAxsVel::checkTestResults(const TestCase& testCase, const TestEnv& env)
{
  HRESULT res = S_OK;

  log(L"\nCheck velocity at the start of the test (expected %f)...", testCase.m_startVel);
  LOG_TEST_RESULT_FLT(env.m_vel.empty() ? 0.0 : env.m_vel.front(), L"\nUnexpected velocity at the start of the test!", testCase.m_startVel, STD_EPS);
  if (env.m_vel.empty() || (fabs(env.m_vel.front() - testCase.m_startVel) > STD_EPS))
  {
    res = E_FAIL;
  }

  log(L"\nCheck position at the start of the test (expected %f)...", testCase.m_startPos);
  LOG_TEST_RESULT_FLT(env.m_pos.empty() ? 0.0 : env.m_pos.front(), L"\nUnexpected position at the start of the test!", testCase.m_startPos, STD_EPS);
  if (env.m_pos.empty() || (fabs(env.m_pos.front() - testCase.m_startPos) > STD_EPS))
  {
    res = E_FAIL;
  }

  double endOvrVel = testCase.m_ovrChange.empty() ? 1.0 : testCase.m_ovrChange.back().m_velOvr;
  double expVel = testCase.m_targetVel * endOvrVel;
  log(L"\nCheck velocity at the end of the test (expected %f)...", expVel);
  LOG_TEST_RESULT_FLT(env.m_vel.empty() ? 0.0 : env.m_vel.back(), L"\nUnexpected velocity at the end of the test!", expVel, STD_EPS);
  if (env.m_vel.empty() || (fabs(env.m_vel.back() - expVel) > STD_EPS))
  {
    res = E_FAIL;
  }

  auto hlp = std::make_unique<test::DynamicsHelper>(this);

  log(L"\nCheck the dynamics of the test case...");
  double velMin = -std::min(s_dynLim.m_vel, s_axsLim.m_velNeg);
  double velMax = std::min(s_dynLim.m_vel, s_axsLim.m_velPos);

  double accLim = std::min(s_dynLim.m_acc, s_axsLim.m_acc);
  double decLim = std::min(s_dynLim.m_dec, s_axsLim.m_dec);
  double accMax = std::max(accLim, decLim);

  auto posNonModulo = env.m_pos;
  if (testCase.m_modulo)
  {
    hlp->removeModuloGaps(posNonModulo, s_axsModulo);
  }

  hlp->setCheckData(testCase.m_name, env.m_axsObj.getCycleTime(), velMin, velMax, -accMax, accMax, 0, 0, 0.8);
  auto dynRes = hlp->checkDynamics(posNonModulo, env.m_vel, env.m_acc);
  LOG_TEST_RESULT(dynRes, L"\nGot errors from check of dynamics!", S_OK);
  if (dynRes != S_OK)
  {
    res = E_FAIL;
  }

  auto addIpoRes = checkTestResultsAddIpoData(testCase, env);
  LOG_TEST_RESULT(addIpoRes, L"\nGot errors from check of additional data!", S_OK);
  if (addIpoRes != S_OK)
  {
    res = E_FAIL;
  }

  if (testCase.m_plot || (res != S_OK))
  {
    hlp->plotTrajectory(env.m_pos, env.m_vel, env.m_acc, env.m_jrk, env.m_axsObj.getCycleTime());
    if (testCase.m_modulo)
    {
      hlp->plotArray(posNonModulo, L"Pos linearized", env.m_axsObj.getCycleTime());
    }
    log(L"\n");
    hlp->plotArray(env.m_distFromStart, L"DistFromStart", env.m_axsObj.getCycleTime());
    hlp->plotArray(env.m_distToTarget, L"DistToTarget", env.m_axsObj.getCycleTime());
    hlp->plotArray(env.m_timeFromStart, L"TimeFromStart", env.m_axsObj.getCycleTime());
    hlp->plotArray(env.m_timeToTarget, L"TimeToTarget", env.m_axsObj.getCycleTime());
  }
  return res;
}

HRESULT TestJobObjIpoAxsVel::checkTestResultsAddIpoData(const TestCase& testCase, const TestEnv& env)
{
  log(L"\nCheck the additional ipo data of the test case...");

  // timeFromStart must be steadily increasing
  RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfIncreasing(env.m_timeFromStart, this, L"TimeFromStart", false), L"\nTimeFromStart is not steadily increasing!", S_OK);

  // distFromStart must be steadily increasing, except there is a direction change (when sign(startVel) != sign(targetVel); distFromStart can be constant (e.g. when targetVel is reached or override==0)
  std::size_t dirChangeSplit = 0;
  if ((std::signbit(testCase.m_startVel) != std::signbit(testCase.m_targetVel)) && (env.m_distFromStart.size() > 1))
  {
    dirChangeSplit = env.m_distFromStart.size() - 1;
    for (std::size_t i = 0; i < env.m_vel.size()-1; ++i)
    {
      bool dirChange = env.m_distFromStart[i] < env.m_distFromStart[i+1];
      if (dirChange)
      {
        dirChangeSplit = i+1;
        break;
      }
    }

    auto splitDist = test::DoubleVectorHelper::splitVector(env.m_distFromStart, {dirChangeSplit});
    RETURN_TEST_RESULT(splitDist.size(), L"\nExpected 2 parts of the split DistanceFromStart!", 2);
    RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfDecreasing(splitDist[0], this, L"DistFromStart"), L"\nDistFromStart is not steadily decreasing before direction change!", S_OK);
    RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfIncreasing(splitDist[1], this, L"DistFromStart"), L"\nDistFromStart is not steadily increasing before direction change!", S_OK);
  }
  else
  {
    RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfIncreasing(env.m_distFromStart, this, L"DistFromStart"), L"\nDistFromStart is not steadily increasing!", S_OK);
  }

  // distFromStart and timeFromStart may have gaps whenever an override change happens --> split the vectors at the override change and validate all parts
  std::vector<std::size_t> splitIdx;
  for (const auto& ovr : testCase.m_ovrChange)
  {
    splitIdx.push_back(ovr.m_cycle);
  }
  auto splitData = test::DoubleVectorHelper::splitVector(env.m_timeToTarget, splitIdx);
  for (const auto& part : splitData)
  {
    RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfDecreasing(part, this, L"TimeToTarget"), L"\nTimeToTarget is not steadily decreasing!", S_OK);
  }

  splitIdx.push_back(dirChangeSplit);
  double dirChangeValue = env.m_distToTarget[dirChangeSplit];
  bool moveAway = true;
  splitData = test::DoubleVectorHelper::splitVector(env.m_distToTarget, splitIdx);
  for (const auto& part : splitData)
  {
    if (dirChangeSplit != 0)
    {
      if (moveAway && (fabs(part[0] - dirChangeValue) < STD_EPS))
      {
        moveAway = false;
      }
      if (moveAway)
      {
        RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfIncreasing(part, this, L"DistToTarget"), L"\nDistToTarget is not steadily increasing!", S_OK);
      }
      else
      {
        RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfDecreasing(part, this, L"DistToTarget"), L"\nDistToTarget is not steadily decreasing!", S_OK);
      }

      if (moveAway && testCase.m_distToTargetChangeAtOvr)
      {
        moveAway = false;
      }
    }
    else
    {
      RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfDecreasing(part, this, L"DistToTarget"), L"\nDistToTarget is not steadily decreasing!", S_OK);
    }
  }

  return S_OK;
}

HRESULT TestJobObjIpoAxsVel::testSLS()
{
  // init JobObject
  log(L"\n\n<u>Special TestCase for consideration of safe limited speed...</u>");
  log(L"\nInitialize test...");
  TestEnv testEnv({L"SLS Tests", 500, 30, 0, 0, false, {}, false});
  JobObjIpoAxsVel ipoAxs;
  log(L"\nInit test...");
  RETURN_TEST_RESULT_S(testEnv.registerAll(this, ipoAxs), L"\nCan't initialize the test environment!", S_OK);

  testEnv.m_targetVel.set(1.0);
  testEnv.m_axsObj.getData()->setDriveSLSOperationMode(DriveSafetyOperationMode::SOM_NORMAL_MODE);

  std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
  ipoAxs.setIpoForTesting(mockIIpo);
 
  log(L"\nRun test cases...");
  for (const auto& test : s_testCasesDriveSLS)
  {
    log(L"\n\tRunning test case: %ls ...", test.m_name);
    ipoAxs.getIpoForTesting()->setCmdMaxVelocity(test.m_velCmdMax);
    testEnv.m_axsObj.getAxsCfg()->setLimVelForDriveSLS(test.m_velDriveSLS);
    LOG_TEST_RESULT(testEnv.m_jlPreExec.runAllJobs(), L"\nExpected success from preexecution!", JobResult::STS_OK);

    testEnv.m_axsObj.getData()->setDriveSLSOperationMode(test.m_opModeDriveSLS);
    LOG_TEST_RESULT(testEnv.m_jlExec.runAllJobs(), L"\nExpected success from execution!", JobResult::STS_OK);
    LOG_TEST_RESULT_FLT(ipoAxs.getIpoForTesting()->getActCmdVelocity(), L"Not the expected command velocity from ipo!", test.velActCmdExp, STD_EPS);
  }
  return S_OK;
}

TestJobObjIpoAxsVel::TestEnv::TestEnv(const TestCase& testCase) :
  m_cmd(motion::core::cmd::axs::AxsCmdType::AXS_CMD_VELOCITY, true)
{
  m_targetVel.set(testCase.m_targetVel);
  m_dynLim.set(s_dynLim);
  m_iCmdPtr.set(&m_cmd);
  m_axsData.set(m_axsObj.getData());
  m_axsCfg.set(m_axsObj.getAxsCfg());
  m_iObjPtr.set(m_axsObj.toIObj());
  m_axsObj.getData()->getVelOverrideData().setOverrideValueUser(1.0);
  m_axsObj.getData()->getAccOverrideData().setOverrideValueUser(1.0);
  m_axsObj.getAxsCfg()->setLim(s_axsLim);
  m_axsObj.getAxsCfg()->setAxisModulo(testCase.m_modulo);
  m_axsObj.getAxsCfg()->setAxisModuloValue(s_axsModulo);
  m_axsObj.getData()->setIpoPos(testCase.m_startPos);
  m_axsObj.getData()->setIpoVel(0.0);
  m_axsObj.getData()->setIpoAcc(0.0);
  m_axsObj.getData()->setIpoJrk(0.0);
}

HRESULT TestJobObjIpoAxsVel::TestEnv::registerAll(TestJobObjIpoAxsVel* test, motion::core::job::IJobObject& jo)
{
  // register all test outputs in the JobDataHandler
  RETURN_TEST_RESULT_BASE(test, TargetIpoVelocity::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_preExec, "TestJobObjIpoAxsVel::calcTest()", &m_targetVel), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, cmd::DynamicLimits::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_cmdData, "TestJobObjIpoAxsVel::calcTest()", &m_dynLim), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, ICmdPtr::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_cmdData, "TestJobObjIpoAxsVel::calcTest()", &m_iCmdPtr), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, ObjAxsData::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_objData, "TestJobObjIpoAxsVel::calcTest()", &m_axsData), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, ObjAxsCfg::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_objData, "TestJobObjIpoAxsVel::calcTest()", &m_axsCfg), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, IObjPtr::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_objData, "TestJobObjIpoAxsVel::calcTest()", &m_iObjPtr), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, jo.registerOutputs(m_cmd.getJobDataHandler()), L"\nCan't register outputs!", JobResult::STS_OK);

  // register all test inputs in the JobDataHandler
  RETURN_TEST_RESULT_BASE(test, IpoAxsPos::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsVel::calcTest()", m_ipoPos), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, IpoAxsVel::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsVel::calcTest()", m_ipoVel), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, IpoAxsAcc::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsVel::calcTest()", m_ipoAcc), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, IpoAxsJrk::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsVel::calcTest()", m_ipoJrk), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, InterpolatedTime::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsVel::calcTest()", m_ipoTime), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, jo.registerInputs(m_cmd.getJobDataHandler()), L"\nCan't register inputs!", JobResult::STS_OK);

  // register the jobs in the JobLists
  RETURN_TEST_RESULT_BASE(test, jo.addJobsToJoblist(&m_jlPreExec, JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"\nCan't register job!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, jo.addJobsToJoblist(&m_jlExec, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nCan't register job!", JobResult::STS_OK);

  return S_OK;
}

void TestJobObjIpoAxsVel::TestEnv::logExecutionCycle()
{
  m_pos.push_back(m_ipoPos->get());
  m_vel.push_back(m_ipoVel->get());
  m_acc.push_back(m_ipoAcc->get());
  m_jrk.push_back(m_ipoJrk->get());
  m_time.push_back(m_ipoTime->get());

  const auto& addData = m_axsObj.getData()->getIpoAdditionalData();
  m_distFromStart.push_back(addData.m_distFromStart);
  m_timeFromStart.push_back(addData.m_timeFromStart);
  m_distToTarget.push_back(addData.m_distToTarget);
  m_timeToTarget.push_back(addData.m_timeToTarget);
}
