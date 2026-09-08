/// @file
///
/// @brief This file is part of the motion library and implements the unit test for a job object for
/// the axis torque interpolator (torque operation mode is required) when torque cmd is active
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


#include "stdafx.h"
#include <cmath>

#include "test_job_obj_ipo_axs_trq.h"

#include "ipo/job_obj_ipo_axs_trq.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/double_vector_helper.h"


REGISTER_TEST(TestJobObjIpoAxsTrq);
REGISTER_TEST_TO_GROUP(TestJobObjIpoAxsTrq, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjIpoAxsTrq, AutoTest);


// namespaces
using namespace motion::core;
using namespace motion::core::ipo;
using namespace motion::core::job;



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


const std::vector<TestJobObjIpoAxsTrq::TestCase> TestJobObjIpoAxsTrq::s_testCases{
  // name                                                     targetTrq   targetTrqRamp targetVelMax  startTrq   startTrqRamp    startTrqRampD1   ovrChange                         plot      distToTargetChangeAtOvr
  {L"1.1 simple test case",                                   500,        100.0,        10,           30,        0,              0,               {},                               false },
  {L"1.2 simple test case, negative target torque",          -500,        100.0,        20,           30,        0,              0,               {},                               false },
  {L"2.1 test with torque change",                            500,        100.0,        30,           90,        0,              0,               {{1000, 0.2}},                    false },
  {L"2.2 test with torque ramp change",                       500,        100.0,        40,           10,        0,              0,               {{ 500, 1  }},                    false },
  {L"2.3 torque change after reached targetTrq",              1000,       200.0,        10,            0,        0,              0,               {{ 875, 0.8}},                    false },
  {L"2.4 test with torque change to zero",                    500,        90,           20,           90,        0,              0,               {{ 500, 0  }, {1200, 0.1}},       false },
  {L"2.5 torque change, neg. target torque",                 -500,        90,           30,           90,        0,              0,               {{1000, 0.02}},                   false },
  {L"2.6 trq ramp change, neg. target trq",                  -500,        10,           40,           10,        0,              0,               {{ 500, 0.5}},                    false },
  {L"2.7 torque jump neg with trqRamp zero",                 -1000,       0,            10,           10,       -700,            0,               {{ 875, 0.5}},                    false },
  {L"2.8 torque jump pos with trqRamp zero",                  500,        0,            20,           90,        0,              0,               {{ 500, 0},   {1200, 0.1}},       false },
};                                                                                       

const std::vector<TestJobObjIpoAxsTrq::TestCasesDriveSLS> TestJobObjIpoAxsTrq::s_testCasesDriveSLS {
  //name                                                      velSLS    opModeSLS                                                           velCmdMax   velActCmdExp
  {L"1. Lower SLS velocity set but SOM_NORMAL_MODE",          0.2,      ::motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE,          1.0,        1.0},
  {L"2. Lower SLS velocity set and SOM_SAFE_LIMITED_SPEED",   0.2,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,   1.0,        0.2},
  {L"3. Higher SLS velocity set and SOM_SAFE_LIMITED_SPEED",  3.0,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,   1.0,        1.0},
  {L"4. SLS velocity set and SOM_SAFE_HOLD",                  2.0,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_HOLD,            1.0,        0.0},
};


HRESULT TestJobObjIpoAxsTrq::doTest()
{
  HRESULT res = S_OK;

  res |= testRegisterFails();
  res |= simpleTest();
  res |= testSLS();
  res |= calcTests();
  res |= testMotionCmdFlag();

  return res;
}

HRESULT TestJobObjIpoAxsTrq::testMotionCmdFlag()
{
  log(L"\n<b>------- Test MOTION_CMD CmdFrameFlag (trq) -------</b>");

  // Use the first test case (positive torque) - torque commands always generate motion
  TestEnv testEnv(s_testCases[0]);

  // Link a MockCmdFrame to the command so getFrame() is non-null
  test::MockCmdFrame cmdFrame(&testEnv.m_cmd);

  ipo::JobObjIpoAxsTrq ipoAxsTrq;
  RETURN_TEST_RESULT_S(testEnv.registerAll(this, ipoAxsTrq), L"\nCan't initialize test environment for testMotionCmdFlag!", S_OK);

  log(L"\n\tRun preExecution job list...");
  LOG_TEST_RESULT(testEnv.m_jlPreExec.runAllJobs(), L"\nExpected success from preexecution!", JobResult::STS_OK);

  log(L"\n\tCheck that MOTION_CMD flag is set (torque cmd always generates motion)...");
  LOG_TEST_RESULT(testEnv.m_cmd.getFrame()->getCmdFrameFlag(cmd::CmdFrameFlags::MOTION_CMD),
                  L"\nMOTION_CMD flag expected to be true after preexecute() for torque command!", true);

  log(L"\n");
  return (testEnv.m_cmd.getFrame()->getCmdFrameFlag(cmd::CmdFrameFlags::MOTION_CMD) ? S_OK : E_FAIL);
}

HRESULT TestJobObjIpoAxsTrq::testRegisterFails()
{
  JobObjIpoAxsTrq ipoAxs;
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

HRESULT TestJobObjIpoAxsTrq::simpleTest()
{
  log(L"\n\n<BLUE><b>------- Test some simple functions ---------</b></BLUE>\n");

  JobObjIpoAxsTrq ipoAxs;

  log(L"\nTry run createNew()...");
  auto dummy = ipoAxs.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  LOG_TEST_RESULT_STRING(ipoAxs.getID(), L"\nUnexpected job ID!", "motion::core::ipo::JobObjIpoAxsTrq");

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(ipoAxs.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjIpoAxsTrq::calcTests()
{
  HRESULT res = S_OK;

  for (const auto& testCase : s_testCases)
  {
    log(L"\n\n<BLUE><b>------- Do calculation test \"%ls\" ---------</b></BLUE>\n", testCase.m_name);
    res |= doCalcTest(testCase);
  }

  return res;
}

HRESULT TestJobObjIpoAxsTrq::doCalcTest(const TestCase& testCase)
{
  TestEnv testEnv(testCase);
  JobObjIpoAxsTrq ipoAxs;
  log(L"\nInit test...");
  RETURN_TEST_RESULT_S(testEnv.registerAll(this, ipoAxs), L"\nCan't initialize the test environment!", S_OK);

  testEnv.m_targetTrq.set(testCase.m_targetTrq);
  testEnv.m_torqueRampLimit.set(testCase.m_torqueRampLimit);

  log(L"\nRun preexecution...");
  LOG_TEST_RESULT(testEnv.m_jlPreExec.runAllJobs(), L"\nExpected success from preexecution!", JobResult::STS_OK);

  log(L"\nRun execution until velocity is constant...");
  auto ovrChange = testCase.m_ovrChange;
  std::uint32_t cycle {};
  while (cycle < 5000)
  {
    while (!ovrChange.empty() && (ovrChange[0].m_cycle == cycle))
    {
      log(L"\ncycle %u: change override (vel=%f)...", cycle, ovrChange[0].m_velOvr);
      testEnv.m_axsObj.getData()->getVelOverrideData().setOverrideValueUser(ovrChange[0].m_velOvr);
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
    ++cycle;
  }

  return checkTestResults(testCase, testEnv);
}

HRESULT TestJobObjIpoAxsTrq::checkTestResults(const TestCase& testCase, const TestEnv& env)
{
  HRESULT res = S_OK;

  auto hlp = std::make_unique<test::DynamicsHelper>(this);

  if (testCase.m_torqueRampLimit!= 0.0)
  {
    log(L"\nCheck start torque at the start of the test (expected %f)...", testCase.m_startTrq);
    LOG_TEST_RESULT_FLT(env.m_trq.empty() ? 0.0 : env.m_trq.front(), L"\nUnexpected trq at the start of the test!", testCase.m_startTrq, STD_EPS);
  }
  else
  {
    log(L"\nCheck start torque at the start of the test for zero ramp (expected %f)...", testCase.m_targetTrq);
    LOG_TEST_RESULT_FLT(env.m_trq.empty() ? 0.0 : env.m_trq.front(), L"\nUnexpected trq at the start of the test!", testCase.m_targetTrq, STD_EPS);
  }


  log(L"\nCheck the dynamics of the test case...");
  auto addIpoRes = checkTestResultsAddIpoData(testCase, env);

  LOG_TEST_RESULT(addIpoRes, L"\nGot errors from check of additional data!", S_OK);
  if (addIpoRes != S_OK)
  {
    res = E_FAIL;
  }


  if (testCase.m_plot || (res != S_OK))
  {
    log(L"\n");
    //hlp->plotTrajectory(env.m_pos, env.m_vel, env.m_acc, env.m_jrk, env.m_axsObj.getCycleTime());
    hlp->plotArray(env.m_trq, L"Interpolated torque", env.m_axsObj.getCycleTime());
    hlp->plotArray(env.m_maxVel, L"Maximum velocity", env.m_axsObj.getCycleTime());

    log(L"\n");
    hlp->plotArray(env.m_timeFromStart, L"TimeFromStart", env.m_axsObj.getCycleTime());
    hlp->plotArray(env.m_timeToTarget, L"TimeToTarget", env.m_axsObj.getCycleTime());
  }
  return res;
}

HRESULT TestJobObjIpoAxsTrq::checkVectorConst(const std::vector<double> &data, double value, double eps)
{
  for (std::uint32_t index = 0; index < data.size(); index++)
  {
    if (fabs(data[index] - value) > eps)
    {
      return E_FAIL;
    }
  }
  return S_OK;
}

HRESULT TestJobObjIpoAxsTrq::checkVectorPosOrNegLimit(const std::vector<double>& data, double posLim, double negLim)
{
  for (std::uint32_t index = 0; index < data.size(); index++)
  {
    double lim = data[index] > 0 ? posLim : negLim;
    if (fabs(data[index] > lim))
    {
      return E_FAIL;
    }
  }
  return S_OK;
}

HRESULT TestJobObjIpoAxsTrq::checkTestResultsAddIpoData(const TestCase& testCase, const TestEnv& env)
{
  log(L"\nCheck the additional ipo data of the test case...");

  // ipo distance not used => set to zero
  RETURN_TEST_RESULT(checkVectorConst(env.m_distFromStart, 0.0, motion::core::ipo::STD_IPO_EPS_WAY), L"Expect const zero values!", S_OK);
  RETURN_TEST_RESULT(checkVectorConst(env.m_distToTarget, 0.0, motion::core::ipo::STD_IPO_EPS_WAY), L"Expect const zero values!", S_OK);


  if (fabs(testCase.m_torqueRampLimit) > 0.0)
  {
    // extract running ipo additional data
    size_t split = static_cast<size_t>(fabs(testCase.m_targetTrq-testCase.m_startTrq) / testCase.m_torqueRampLimit / env.m_axsObj.getCycleTime());
    if (split > env.m_timeFromStart.size() - 1)
    {
      split = env.m_timeFromStart.size() - 1;
    }
    std::vector<double> timeFromStart(env.m_timeFromStart.begin(), env.m_timeFromStart.begin() + split);
    std::vector<double> timeToTarget(env.m_timeToTarget.begin(), env.m_timeToTarget.begin() + split);
    // timeFromStart must be steadily increasing while ipo is running
    RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfIncreasing(timeFromStart, this, L"TimeFromStart", false), L"\nTimeFromStart is not steadily increasing!", S_OK);
    // timeToTarget must be steadily decreasing while ipo is running
    RETURN_TEST_RESULT(test::DoubleVectorHelper::checkIfDecreasing(timeToTarget, this, L"TimeToTarget"), L"\nTimeToTarget is not steadily decreasing!", S_OK);
  }
  else
  {
    RETURN_TEST_RESULT(checkVectorConst(env.m_timeFromStart, 0.0, motion::core::ipo::STD_IPO_EPS_WAY), L"Expect const zero values!", S_OK);
    RETURN_TEST_RESULT(checkVectorConst(env.m_timeToTarget, 0.0, motion::core::ipo::STD_IPO_EPS_WAY), L"Expect const zero values!", S_OK);
  }

  RETURN_TEST_RESULT(checkVectorPosOrNegLimit(env.m_trq, s_axsLim.m_trqPos, s_axsLim.m_trqNeg), L"Expect torque within limit!", S_OK);

  return S_OK;
}

HRESULT TestJobObjIpoAxsTrq::testSLS()
{
  // init JobObject
  log(L"\n\n<u>Special TestCase for consideration of safe limited speed...</u>");
  log(L"\nInitialize test...");
  TestEnv testEnv({L"SLS Tests", 500, 30.0, 1.0, 200, 0, 0, {}, false});
  JobObjIpoAxsTrq ipoAxs;
  log(L"\nInit test...");
  RETURN_TEST_RESULT_S(testEnv.registerAll(this, ipoAxs), L"\nCan't initialize the test environment!", S_OK);

  testEnv.m_targetTrq.set(1.0);
  testEnv.m_torqueRampLimit.set(200.0);
  testEnv.m_axsObj.getData()->setDriveSLSOperationMode(DriveSafetyOperationMode::SOM_NORMAL_MODE);

  std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
  ipoAxs.setIpoForTesting(mockIIpo);
 
  log(L"\nRun test cases...");
  for (const auto& test : s_testCasesDriveSLS)
  {
    log(L"\n\tRunning test case: %ls ...", test.m_name);
    testEnv.m_axsObj.getAxsCfg()->setLimVelForDriveSLS(test.m_velDriveSLS);
    LOG_TEST_RESULT(testEnv.m_jlPreExec.runAllJobs(), L"\nExpected success from preexecution!", JobResult::STS_OK);

    testEnv.m_axsObj.getData()->setDriveSLSOperationMode(test.m_opModeDriveSLS);
    LOG_TEST_RESULT(testEnv.m_jlExec.runAllJobs(), L"\nExpected success from execution!", JobResult::STS_OK);
    LOG_TEST_RESULT_FLT(testEnv.m_ipoMaxVel->get(), L"Not the expected maximum commanded velocity for torque!", test.velActCmdExp, STD_EPS);
  }
  return S_OK;
}

TestJobObjIpoAxsTrq::TestEnv::TestEnv(const TestCase& testCase) :
  m_cmd(motion::core::cmd::axs::AxsCmdType::AXS_CMD_TORQUE, true)
{
  m_targetTrq.set(testCase.m_targetTrq);
  m_torqueRampLimit.set(testCase.m_startTrqRamp);
  auto patchLim = s_dynLim;
  patchLim.m_vel = std::min(testCase.m_torqueVelMax, s_dynLim.m_vel);
  m_dynLim.set(patchLim);
  m_iCmdPtr.set(&m_cmd);
  m_axsData.set(m_axsObj.getData());
  m_axsCfg.set(m_axsObj.getAxsCfg());
  m_iObjPtr.set(m_axsObj.toIObj());
  m_axsObj.getData()->getVelOverrideData().setOverrideValueUser(1.0);
  m_axsObj.getAxsCfg()->setLim(s_axsLim);
  m_axsObj.getAxsCfg()->setAxisModulo(false);
  m_axsObj.getAxsCfg()->setAxisModuloValue(360.0);
  m_axsObj.getData()->setIpoTrq(testCase.m_startTrq);
  m_axsObj.getData()->setIpoVel(0.0);
  m_axsObj.getData()->setIpoAcc(0.0);
  m_axsObj.getData()->setIpoJrk(0.0);
}

HRESULT TestJobObjIpoAxsTrq::TestEnv::registerAll(TestJobObjIpoAxsTrq* test, motion::core::job::IJobObject& jo)
{
  // register all test outputs in the JobDataHandler
  RETURN_TEST_RESULT_BASE(test, TargetIpoTorque::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_preExec, "TestJobObjIpoAxsTrq::calcTest()", &m_targetTrq), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, TorqueRampLimit::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_preExec, "TestJobObjIpoAxsTrq::calcTest()", &m_torqueRampLimit), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, cmd::DynamicLimits::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_cmdData, "TestJobObjIpoAxsTrq::calcTest()", &m_dynLim), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, ICmdPtr::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_cmdData, "TestJobObjIpoAxsTrq::calcTest()", &m_iCmdPtr), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, ObjAxsData::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_objData, "TestJobObjIpoAxsTrq::calcTest()", &m_axsData), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, ObjAxsCfg::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_objData, "TestJobObjIpoAxsTrq::calcTest()", &m_axsCfg), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, IObjPtr::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_objData, "TestJobObjIpoAxsTrq::calcTest()", &m_iObjPtr), L"\nCan't register outputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, jo.registerOutputs(m_cmd.getJobDataHandler()), L"\nCan't register outputs!", JobResult::STS_OK);

  // register all test inputs in the JobDataHandler
  RETURN_TEST_RESULT_BASE(test, IpoAxsTrq::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsTrq::calcTest()", m_ipoTrq), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, TorqueVelLimit::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsTrq::calcTest()", m_ipoMaxVel), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, InterpolatedTime::registerRead(m_cmd.getJobDataHandler(), &SectionNameList::g_execFinal, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoAxsTrq::calcTest()", m_ipoTime), L"\nCan't register inputs!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, jo.registerInputs(m_cmd.getJobDataHandler()), L"\nCan't register inputs!", JobResult::STS_OK);

  // register the jobs in the JobLists
  RETURN_TEST_RESULT_BASE(test, jo.addJobsToJoblist(&m_jlPreExec, JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"\nCan't register job!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(test, jo.addJobsToJoblist(&m_jlExec, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nCan't register job!", JobResult::STS_OK);

  return S_OK;
}

void TestJobObjIpoAxsTrq::TestEnv::logExecutionCycle()
{
  m_trq.push_back(m_ipoTrq->get());
  m_maxVel.push_back(m_ipoMaxVel->get());
  m_time.push_back(m_ipoTime->get());

  const auto& addData = m_axsObj.getData()->getIpoAdditionalData();
  m_timeFromStart.push_back(addData.m_timeFromStart);
  m_timeToTarget.push_back(addData.m_timeToTarget);
  m_distFromStart.push_back(addData.m_distFromStart);
  m_distToTarget.push_back(addData.m_distToTarget);
}
