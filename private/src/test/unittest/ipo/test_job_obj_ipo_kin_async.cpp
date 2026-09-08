#include "stdafx.h"
#include <cmath>
#include <cfenv>

#include "motion/jobs/defines/axs_cmd_data_defs.h"
#include "motion/base/defines/math_defs.h"

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/ext_dep_mgr.h"

#include "ipo/ipo_kin_async_safe_area.h"

#include "test_job_obj_ipo_kin_async.h"

#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"
#include "mockup_pool.h"

#include "motion/base/utility/fpu_helper.h"


REGISTER_TEST(TestJobObjIpoKinAsync);
REGISTER_TEST_TO_GROUP(TestJobObjIpoKinAsync, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjIpoKinAsync, AutoTest);


using namespace motion::core;



const std::size_t INIT_CYCLES = 1;                                //!< number of cycles with initial values
const std::size_t CYCLES_TIMEOUT = 8000;                          //!< number of cycles until time out
const cfg::AxsLimT AXS_LIM[2] {{-1, 1, 1, 1, 2, 2, 8, 8},
                               {-1, 1, 0.8, 0.8, 3, 3, 20, 20}};  //!< limits of the both real axes
const cmd::DynamicLimitsT DYN_LIM_FACT {0.75, 0, 0, 0.5, 0.5};    //!< dynamic limit factors


const TestJobObjIpoKinAsync::TestCases TestJobObjIpoKinAsync::s_testCaseNoMotion {
  //name                              , startPos,   targPos     targetCOS,                   relative, startVel, override,    SLS,          exp. prep result,       exp. exec result,       doPlot
  L"no motion at all",                  {1, 2, 3},  {1,2,3},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {},          {},           job::JobResult::STS_OK, job::JobResult::STS_OK, false
};

/// @brief test cases for dynamic limit helper
const std::vector<TestJobObjIpoKinAsync::TestCases> TestJobObjIpoKinAsync::s_dynLimTestCases =
{
  //name                              , startPos,   targPos     targetCOS,                   relative, startVel, override,     SLS,             exp. prep result,       exp. exec result,       doPlot
  {L"Test  dynamic limit helper",       {0, 0, 0},  {9, 0, 0},   cmd::kin::CmdTargetCOS::ACS, false,    {},     {},            {},              job::JobResult::STS_OK, job::JobResult::STS_OK, false},
};

//! @brief definition of all good test cases
const std::vector<TestJobObjIpoKinAsync::TestCases> TestJobObjIpoKinAsync::s_testCases =
{
  //name                              , startPos,   targPos     targetCOS,                   relative, startVel, override,                  SLS,                exp. prep result,       exp. exec result,       doPlot
  {L"Test ABS, with axes and non-axes", {0, 0, 0},  {1,2,3},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {},                        {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"Test REL, with axes and non-axes", {1, 2, 3},  {-1,-2,-3}, cmd::kin::CmdTargetCOS::ACS, true,     -1.0,     {},                        {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"only non-axes",                    {1, 1, 1},  {1,1,2},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {},                        {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"only real axes",                   {2, 1, 1},  {1,1,1},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {},                        {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"only real axes, override",         {0, 0, 0},  {1,1,0},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {{500, 0.0}, {800, 0.5}},  {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"all axes, override",               {1, 1, 1},  {0,0,0},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {{500, 0.0}, {800, 0.5}},  {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"ABS, with startVel",               {0, 0, 0},  {1,2,3},    cmd::kin::CmdTargetCOS::ACS, false,    1.0,      {},                        {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"ABS, neg dir, with startVel",      {2, 1, 1},  {1,0,1},    cmd::kin::CmdTargetCOS::ACS, false,    1.0,      {},                        {},                 job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"Drive SLS: SOM_SAFE_LIMITED_SPEED",{0, 0, 0},  {1,2,3},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {},                        {DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED, {150, 1000}, {true, true}, {0.2, 0.3}}, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  {L"Drive SLS: SOM_SAFE_HOLD",         {0, 0, 0},  {1,2,3},    cmd::kin::CmdTargetCOS::ACS, false,    -1.0,     {},                        {DriveSafetyOperationMode::SOM_SAFE_HOLD, {200, 1000}, {true, true}, {0.2, 0.3}}, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
  s_testCaseNoMotion,
};



HRESULT TestJobObjIpoKinAsync::doTest()
{
  std::feclearexcept(FE_ALL_EXCEPT);   //Clear all FPU exceptions
  //ENABLE_FPU_EXCEPTIONS;

  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObjIpoKin Test -------</b></BLUE>\n");

  res |= testErrorHandling();
  res |= simpleTest();
  res |= ipoAsyncTest();
  res |= geometryJobListTest();
  res |= testFwdTrafoDiagnosis();
  res |= testSLS();


  log(L"\n\n<u>Test several test cases</u>");
  for (const auto& test : s_testCases)
  {
    res |= testSingle(test);
  }
  for (const auto& test : s_dynLimTestCases)
  {
    res |= testDynamicLimitHelper(test);
  }

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}


HRESULT TestJobObjIpoKinAsync::testErrorHandling()
{
  HRESULT res = S_OK;

  ipo::JobObjIpoKinAsync ipo;
  test::MockJobList jl;
  job::JobDataHandler jdh;

  log(L"\n\n<u>Test some error handling</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return IPO_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipo.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return IPO_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(ipo.addJobsToJoblist(&jl, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(ipo.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERROR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipo.registerOutputs(nullptr), L"Command should return ERROR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERROR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipo.registerInputs(nullptr), L"Command should return ERROR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(ipo.registerInputs(&jdh), L"Command should return ERROR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  IJobObjIpoKinPtr iJobObjIpoKinPtr;
  RETURN_TEST_FAILED(IJobObjIpoKinPtr::registerPublish(&jdh, &job::SectionNameList::g_cmdData, "TestJobObjIpoKinAsync (not really written)", &iJobObjIpoKinPtr), L"\nCan't register output IJobObjIpoKinPtr");
  log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
  LOG_TEST_RESULT(ipo.registerOutputs(&jdh), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

  TestIpo testIpo;
  std::vector<cmd::SafeZoneLineT> lines;
  test::MockDia dia;
  test::MockCmdKin kinCmd;
  test::MockCmdFrame frame;
  kinCmd.setFrame(&frame);
  LOG_TEST_RESULT(ipo::IpoKinAsyncSafeArea::calcAdditionalSafeZoneLines(&kinCmd, {}, {}, testIpo, lines, &dia), L"\nUnexpected result!", job::JobResult::ERR_MATH);

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjIpoKinAsync::simpleTest()
{
  log(L"\n\n<u>Simple tests for the JobObject</u>");

  ipo::JobObjIpoKinAsync ipo;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(ipo.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run createNew()...");
  auto dummy = ipo.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  LOG_TEST_RESULT_STRING(ipo.getID(), L"getID() returned wrong ID for JobObjIpoKinAsync", "motion::core::ipo::JobObjIpoKinAsync");

  log(L"\nTry run getJobString()...");
  TestEnv env(this, s_testCases[0]);
  auto jobStr = env.m_ipo.getJobString();
  log(L"\nreceived: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());
  LOG_TEST_RESULT_STRING(jobStr, L"\nUnexpected result as JobString!", "moveDirectAsync(1.000000,2.000000,3.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,velFact=0.750000,accFact=0.000000,decFact=0.000000,jrkAccFact=0.500000,jrkDecFact=0.500000)");

  log(L"\nTry run getIpoCopy()...");
  auto ipoCopy = env.m_ipo.getIpoCopy();
  LOG_TEST_RESULT_SET_PTR(ipoCopy, L"\nExpected set pointer!");

  log(L"\nCall prepareAbs()...");
  LOG_TEST_RESULT(env.m_ipo.prepareAbs(ipoCopy), L"\nUnexpected result in call of prepareAbs!", job::JobResult::STS_OK);
  log(L"\nCall executeAbs()...");
  double pos;
  double vel;
  double acc;
  double jrk;
  LOG_TEST_RESULT(env.m_ipo.executeAbs(ipoCopy, 0.0, pos, vel, acc, jrk), L"\nUnexpected result in call of executeAbs!", ipo::IpoResult::STS_OK);
  delete ipoCopy;

  log(L"\nTry run checkParameter() ...");
  LOG_TEST_RESULT(ipo.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(ipo.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjIpoKinAsync::ipoAsyncTest()
{
  log(L"\n\n<u>Simple tests for the ipoAsync</u>");

  ipo::IpoKinAsync ipo;

  log(L"\nTry run createNew()...");
  auto dummy = ipo.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run prepare() ...");
  LOG_TEST_RESULT(ipo.prepare(), L"Command should return STS_OK.", ipo::IpoResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjIpoKinAsync::testDynamicLimitHelper(const TestCases& test)
{
  log(L"\n<b>Run test dynamic limit helper");

  TestEnv env(this, test);
  log(L"\nRun preparation and check result...");
  motion::core::cmd::DynamicLimitsT dynLimFactor = {0.00001, 1.0, 1.0, 1.0, 1.0};
  motion::core::cfg::AxsLimT axisLim = {-1000, 1000, 1000, 1000, 2000, 2000, 100000, 100000};
  env.m_axs1.setLim(axisLim);
  env.m_cmdDynamicLimits.set(dynLimFactor);                //dynamic limits as factor to the axis limits

  auto res = env.m_prepare.runAllJobs();
  LOG_TEST_RESULT(res, L"\nUnexpected result in preparation!", test.m_prepRes);
  
  if (job::jobStatusSucceeded(res))
  {
    log(L"\nRun one execution cycle...");
    env.m_execute.resetJobListExecution();
    env.m_obj.setRemainingCycleTime(STD_CYCLE_TIME);
    res = env.m_execute.runAllJobs();
    if (job::jobStatusFailed(res))
    {
      // in case of an error, we expect exactly this error
      LOG_TEST_RESULT(res, L"\nUnexpected result in execution!", test.m_execRes);
      return S_FALSE;
    }

    double time = env.m_obj.getData()->getIpoAdditionalData().m_timeToTarget;

    log(L"\n\tCalculate time to target without dynamic limit helper..");
    double refTime = 0.0;

    motion::core::cmd::DynamicLimitsT dynLim {};
    dynLim.m_vel = axisLim.m_velPos * dynLimFactor.m_vel;
    dynLim.m_acc = axisLim.m_acc * dynLimFactor.m_acc;
    dynLim.m_dec = axisLim.m_dec * dynLimFactor.m_dec;
    dynLim.m_jrkAcc = axisLim.m_jerkAcc * dynLimFactor.m_jrkAcc;
    dynLim.m_jrkDec = axisLim.m_jerkDec * dynLimFactor.m_jrkDec;
    RETURN_TEST_RESULT(calculateRefTime(test.m_targPos[0], dynLim, refTime), L"calculateRefTime failed", S_OK);
    refTime -= motion::core::STD_CYCLE_TIME; //refTime is total time but the time to target after one exec cycle is needed.

    log(L"\n\tCheck time to target..");
    RETURN_TEST_RESULT(cmp(time, refTime, motion::core::math::CmpType::LAR_NOT_EQL, motion::core::STD_CYCLE_TIME / 4), L"Expected time to target failed", true);
    RETURN_TEST_RESULT(cmp(time, refTime, motion::core::math::CmpType::EQL, motion::core::STD_CYCLE_TIME * 2), L"Expected time not in a falid range", true);

  }
  else
  {
    return S_FALSE;
  }
  return S_OK;
}

HRESULT TestJobObjIpoKinAsync::calculateRefTime(double targetPos, const motion::core::cmd::DynamicLimitsT& dynLim, double& time)
{
  std::unique_ptr<motion::core::ipo::IIpo> ipoVAJ;
  ipoVAJ.reset(motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VAJ));

  ipoVAJ->setCmdMaxVelocity(dynLim.m_vel);
  ipoVAJ->setCmdMaxAcceleration(dynLim.m_acc);
  ipoVAJ->setCmdMaxDeceleration(dynLim.m_dec);
  ipoVAJ->setCmdMaxJerkAcc(dynLim.m_jrkAcc);
  ipoVAJ->setCmdMaxJerkDec(dynLim.m_jrkDec);
  ipoVAJ->setActCmdVelocity(dynLim.m_vel);
  ipoVAJ->setTargetIpoDistance(targetPos);
  ipoVAJ->setEndAcceleration(0.0);
  ipoVAJ->setEndVelocity(0.0);
  ipoVAJ->setStartAcceleration(0.0);
  ipoVAJ->setStartVelocity(0.0);

  ipoVAJ->activateRecalculation();

  motion::core::ipo::IpoResult result = ipoVAJ->prepare();
  time = ipoVAJ->getTotalTime();
  ipoVAJ.reset();
  RETURN_TEST_RESULT(motion::core::ipo::ipoStatusFailed(result), L"ipoVAJ prepare failed", false);

  return S_OK;
}

HRESULT TestJobObjIpoKinAsync::testSingle(const TestCases& test)
{
  log(L"\n<b>Run test case \'%ls\'...</b>", test.m_name);

  TestEnv env(this, test);
  log(L"\nRun preparation and check result...");
  auto res = env.m_prepare.runAllJobs();
  LOG_TEST_RESULT(res, L"\nUnexpected result in preparation!", test.m_prepRes);
  std::vector<OvrChange> ovr = test.m_ovrChange;
  HRESULT result = S_OK;
  PosNegToggle accToggle {};
  PosNegToggle jrkToggle {};

  if (job::jobStatusSucceeded(res))
  {
    log(L"\nRun execution cyclic...");
    std::size_t cycle {};
    
    while (cycle < CYCLES_TIMEOUT)
    {
      if (!ovr.empty() && (ovr.front().m_cycle == cycle))
      {
        log(L"\nSet override to %0.3f (in cycle %u aka. %0.2fs)...", ovr.front().m_ovrVal, cycle, STD_CYCLE_TIME * cycle);
        env.m_obj.getData()->getVelOverrideData().setOverrideValueUser(ovr.front().m_ovrVal);
        ovr.erase(ovr.begin());
      }

      // set drive Operation Mode if necessary
      if ((test.m_driveSLSData.m_driveSLSOpMode != DriveSafetyOperationMode::SOM_NORMAL_MODE))
      {
        if (cycle == test.m_driveSLSData.m_setAtTick[0])
        {
          env.m_obj.toIObjKin()->getData()->setDriveSLSOperationMode(test.m_driveSLSData.m_driveSLSOpMode);
        }
        if (cycle == test.m_driveSLSData.m_setAtTick[1])
        {
          env.m_obj.toIObjKin()->getData()->setDriveSLSOperationMode(DriveSafetyOperationMode::SOM_NORMAL_MODE);
        }
      }

      env.m_execute.resetJobListExecution();
      env.m_obj.setRemainingCycleTime(STD_CYCLE_TIME);
      res = env.m_execute.runAllJobs();
      if (job::jobStatusFailed(res))
      {
        // in case of an error, we expect exactly this error
        LOG_TEST_RESULT(res, L"\nUnexpected result in execution!", test.m_execRes);
        break;
      }
      env.m_geometry.resetJobListExecution();

      // check that acceleration and jerk sign toggles
      double acc = env.m_ipoKinAcc->get();
      double jrk = env.m_ipoKinJrk->get();
      if ((accToggle == PosNegToggle::INIT) && (acc > 0.0))
      {
        accToggle = PosNegToggle::POS_VALUE;
      }
      if ((jrkToggle == PosNegToggle::INIT) && (jrk > 0.0))
      {
        jrkToggle = PosNegToggle::POS_VALUE;
      }
      if ((accToggle == PosNegToggle::POS_VALUE) && (acc < 0.0))
      {
        accToggle = PosNegToggle::NEG_VALUE;
      }
      if ((jrkToggle == PosNegToggle::POS_VALUE) && (jrk < 0.0))
      {
        jrkToggle = PosNegToggle::NEG_VALUE;
      }

      env.m_wayLength.set(env.m_ipoLength->get());
      LOG_TEST_RESULT_S(env.m_geometry.runAllJobs(), L"\nExpected success from calling the geometry JobList!", job::JobResult::STS_OK);
      env.readTestData();
      if (res == job::JobResult::STS_CMD_FINISHED)
      {
        log(L"\nJob has finished to interpolate (in cycle %u aka. %0.2fs)...", cycle, STD_CYCLE_TIME * cycle);
        break;
      }

      ++cycle;
    }

    LOG_TEST_RESULT_S(cycle >= CYCLES_TIMEOUT, L"\nTimeOut in test case!", false);
    result = cycle >= CYCLES_TIMEOUT ? E_FAIL : S_OK;
  }

  log(L"\nCheck results...");
  if (accToggle == PosNegToggle::POS_VALUE)
  {
    error(L"\nNo negative values for acceleration detected!\n");
  }
  if (jrkToggle == PosNegToggle::POS_VALUE)
  {
    error(L"\nNo negative values for jerk detected!\n");
  }
  test::DynamicsHelper hlp(this);

  if ((fabs(test.m_startPos[0] - test.m_targPos[0]) < STD_EPS) && (fabs(test.m_startPos[1] - test.m_targPos[1]) < STD_EPS))
  {
    // no real axis is moving, check the result
    result |= checkNonRealAxesMotion(test, env);
  }
  else
  {
    // real axes are moving
    result |= checkRealAxesMotion(test, env, hlp);
  }

  if (test.m_doPlot || (result != S_OK))
  {
    log(L"\nPath motion...");
    hlp.plotTrajectory(env.m_way, env.m_vel, env.m_acc, env.m_jrk, STD_CYCLE_TIME);
    log(L"\nX-Y-position...\n");
    hlp.plotArrayXY(env.m_pos[0], env.m_pos[1], L"X-Y-position");
    log(L"\n");
    for (std::size_t i = 0; i < 3; ++i)
    {
      if (fabs(test.m_targPos[i] - test.m_startPos[i]) > STD_EPS)
      {
        log(L"\nAxis %u...", i);
        std::vector<double> vel;
        std::vector<double> acc;
        std::vector<double> jrk;
        hlp.differentiate(env.m_pos[i], vel, acc, jrk, STD_CYCLE_TIME);
        hlp.plotTrajectory(env.m_pos[i], vel, acc, jrk, STD_CYCLE_TIME);
      }
    }
    log(L"\n");
    std::vector<const std::vector<double>*> data {&env.m_distFromStart, &env.m_distToTarget};
    hlp.plotArray(data, L"DistFromStart; DistToTarget", STD_CYCLE_TIME);
    data = {&env.m_timeFromStart, &env.m_timeToTarget};
    hlp.plotArray(data, L"TimeFromStart; TimeToTarget", STD_CYCLE_TIME);
    log(L"\n");
    if (!env.m_safeZoneLines.get().m_lines.empty())
    {
      std::vector<double> safeLinesX;
      std::vector<double> safeLinesY;
      for (const auto& line : env.m_safeZoneLines.get().m_lines)
      {
        safeLinesX.push_back(line.m_start.m_axes[0]);
        safeLinesY.push_back(line.m_start.m_axes[1]);
        safeLinesX.push_back(line.m_end.m_axes[0]);
        safeLinesY.push_back(line.m_end.m_axes[1]);
      }
      hlp.plotArrayXY(safeLinesX, safeLinesY, L"additional safe zone lines X-Y");
      log(L"\n");
    }
  }

  log(L"\n");
  return result;
}

HRESULT TestJobObjIpoKinAsync::checkNonRealAxesMotion(const TestCases& test, const TestEnv& env)
{
  // for a non-real axes motion, we expect, that the target position will be reached in one single cycle

  log(L"\nCheck if we reached the target after %u cycles", INIT_CYCLES + 1ull);

  log(L"\n  Check number of recorded entries...");
  RETURN_TEST_RESULT(env.m_way.size(), L"\nUnexpected number of entries!", INIT_CYCLES + 1ull);
  log(L"\n  Check if we reached the target position");
  LOG_TEST_RESULT_FLT(env.m_pos[0].back(), L"\nUnexpected position found!", test.m_targPos[0], STD_EPS);
  LOG_TEST_RESULT_FLT(env.m_pos[1].back(), L"\nUnexpected position found!", test.m_targPos[1], STD_EPS);
  LOG_TEST_RESULT_FLT(env.m_pos[2].back(), L"\nUnexpected position found!", test.m_targPos[2], STD_EPS);

  return S_OK;
}

HRESULT TestJobObjIpoKinAsync::checkRealAxesMotion(const TestCases& test, const TestEnv& env, test::DynamicsHelper& hlp)
{
  log(L"\nCheck the axes dynamic limits...");

  cmd::DynamicLimitsT dynFact {DYN_LIM_FACT};
  dynFact.m_acc = (dynFact.m_acc < STD_EPS) ? dynFact.m_vel : dynFact.m_acc;
  dynFact.m_dec = (dynFact.m_dec < STD_EPS) ? dynFact.m_acc : dynFact.m_dec;
  dynFact.m_jrkAcc = (dynFact.m_jrkAcc < STD_EPS) ? dynFact.m_dec : dynFact.m_jrkAcc;
  dynFact.m_jrkDec = (dynFact.m_jrkDec < STD_EPS) ? dynFact.m_jrkAcc : dynFact.m_jrkDec;

  HRESULT res = S_OK;
  for (std::size_t i = 0; i < 2; ++i)
  {
    log(L"\n  axis %u...", i);

    std::vector<double> vel;
    std::vector<double> acc;
    std::vector<double> jrk;
    hlp.differentiate(env.m_pos[i], vel, acc, jrk, STD_CYCLE_TIME);
    hlp.setCheckData(test.m_name, STD_CYCLE_TIME, -AXS_LIM[i].m_velNeg * dynFact.m_vel, AXS_LIM[i].m_velPos * dynFact.m_vel,
                     -AXS_LIM[i].m_dec * dynFact.m_dec, AXS_LIM[i].m_acc * dynFact.m_acc,
                     -AXS_LIM[i].m_jerkDec * dynFact.m_jrkDec, AXS_LIM[i].m_jerkAcc * dynFact.m_jrkAcc);
    auto result = hlp.checkDynamics(env.m_pos[i], vel, acc, jrk, STD_CYCLE_TIME);
    LOG_TEST_RESULT(result, L"\nError in dynamics check!", S_OK);
    res |= result;
  }
  return res;
}

HRESULT TestJobObjIpoKinAsync::geometryJobListTest()
{
  log(L"\n\n<u>Test for usage of the geometry JobList (non-synchronous calls with different way)</u>");

  log(L"\nrun the geometry job list, when no motion is commanded...");
  {
    TestEnv env(this, s_testCaseNoMotion);
    // run preparation
    RETURN_TEST_RESULT_S(env.m_prepare.runAllJobs(), L"\nExpected success from calling the preparation JobList!", job::JobResult::STS_OK);
    env.m_geometry.resetJobListExecution();
    env.m_wayLength.set(123);
    LOG_TEST_RESULT(env.m_geometry.runAllJobs(), L"\nExpected success from calling the geometry JobList!", job::JobResult::STS_OK);
    LOG_TEST_RESULT_FLT_ARRY(env.m_ipoPos->get().m_axes, L"\nUnexpected ipoPos found!", env.m_cmdKinPosition.get().m_axes, MAX_AXES_PER_KIN, STD_EPS);
    LOG_TEST_RESULT(env.m_geometryEx.runAllJobs(env.m_context), L"\nExpected success from calling the geometry JobList!", job::JobResult::STS_OK);
    LOG_TEST_RESULT_FLT_ARRY(env.m_ctxOut.get().m_axes, L"\nUnexpected ipoPos found!", env.m_cmdKinPosition.get().m_axes, MAX_AXES_PER_KIN, STD_EPS);
  }

  log(L"\nrun the geometry job list for external thread with invalid context...");
  {
    TestEnv env(this, s_testCaseNoMotion);
    env.m_wayLength.set(123);
    InterpolatedTime wrongType;
    env.m_context.m_input = &wrongType;
    LOG_TEST_RESULT(env.m_geometryEx.runAllJobs(env.m_context), L"\nExpected error from calling the geometry JobList!", job::JobResult::ERR_INVALID_POINTER);
  }

  log(L"\nrun the geometry job list with a way half of the complete path length...");
  {
    TestEnv env(this, s_testCases[0]);

    double totalWay {};
    double expect[MAX_AXES_PER_KIN] {};
    for (std::size_t i = 0; i < 3; ++i)
    {
      totalWay += (env.m_cmdKinPosition.get().m_axes[i] - env.m_cmdStartPosACS.get().m_axes[i]) * (env.m_cmdKinPosition.get().m_axes[i] - env.m_cmdStartPosACS.get().m_axes[i]);
      expect[i] = 0.5 * (env.m_cmdKinPosition.get().m_axes[i] + env.m_cmdStartPosACS.get().m_axes[i]);
    }
    totalWay = sqrt(totalWay);

    // run preparation
    RETURN_TEST_RESULT_S(env.m_prepare.runAllJobs(), L"\nExpected success from calling the preparation JobList!", job::JobResult::STS_OK);
    env.m_geometry.resetJobListExecution();
    env.m_wayLength.set(totalWay * 0.5);
    LOG_TEST_RESULT(env.m_geometry.runAllJobs(), L"\nExpected success from calling the geometry JobList!", job::JobResult::STS_OK);
    LOG_TEST_RESULT_FLT_ARRY(env.m_ipoPos->get().m_axes, L"\nUnexpected ipoPos found!", expect, MAX_AXES_PER_KIN, STD_EPS);
  }

  return S_OK;
}

HRESULT TestJobObjIpoKinAsync::testFwdTrafoDiagnosis()
{
  log(L"\n\n<u>Test the diagnoses for the forward trafo joblist</u>");

  //TestEnv env(this, s_testCaseNoMotion);
  TestEnv env(this, s_testCases[0]);
  auto dia = env.m_iObjPtr.get()->getDiagnosis();

  // run preparation
  for (std::uint32_t cnt = 0; cnt < 5; cnt++)
  {
    env.m_cmd.setResult(motion::core::job::JobResult::ERR_TRAFO_UNREACHABLE, cnt);
    log(L"\nRunAllJobs of execution joblist for should return ERR_TRAFO_UNREACHABLE (cnt = %d)...", cnt);
    LOG_TEST_RESULT(env.m_prepare.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_TRAFO_UNREACHABLE);
    LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
    LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);
  }

  // run preparation
  for (std::uint32_t cnt = 0; cnt < 5; cnt++)
  {
    env.m_cmd.setResult(motion::core::job::JobResult::ERR_NOK, cnt);
    log(L"\nRunAllJobs of execution joblist for should return ERR_NOK (cnt = %d)...", cnt);
    LOG_TEST_RESULT(env.m_prepare.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
    LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_GENERAL_ERROR);
  }


  return S_OK;
}

HRESULT TestJobObjIpoKinAsync::testSLS()
{
  // init JobObject
  log(L"\n\n<u>Special TestCase for consideration of drive safe limited speed...</u>");
  log(L"\nInitialize test...");
  std::array<double, motion::core::MAX_AXES_PER_KIN> velAxDriveSLS {12.35, 1.35E-6};
  std::array<bool, motion::core::MAX_AXES_PER_KIN> flagAxDriveSLS {false, true};
  motion::core::DriveSafetyOperationMode safeOpMode {DriveSafetyOperationMode::SOM_SAFE_HOLD};

  TestEnv testEnv(this, {L"Dummy test case", {0, 0, 0}, {1, 2, 3}, cmd::kin::CmdTargetCOS::ACS, false, -1.0, {},
                         {DriveSafetyOperationMode::SOM_NORMAL_MODE, {0,0}, {flagAxDriveSLS[0], flagAxDriveSLS[1]}, {velAxDriveSLS[0], velAxDriveSLS[1]}},
                         job::JobResult::STS_OK, job::JobResult::STS_OK, false});

  LOG_TEST_RESULT(testEnv.m_prepare.runAllJobs(), L"\nUnexpected result in preparation!", job::JobResult::STS_OK);

  std::unique_ptr<ipo::IIpoKinAsync> ipoTest {new TestIpo()};
  testEnv.m_ipo.setIpoForTesting(ipoTest);
  testEnv.m_obj.toIObjKin()->getData()->setDriveSLSOperationMode(safeOpMode);
  //LOG_TEST_RESULT(testEnv.m_execute.runAllJobs(), L"\nUnexpected result in execution!", job::JobResult::STS_OK);
  testEnv.m_execute.runAllJobs(); // results an error but replan function is called as expected before

  TestIpo* ipoTestRes = static_cast<TestIpo*>(testEnv.m_ipo.getIpoForTesting());
  std::array<double, motion::core::MAX_AXES_PER_KIN> velDriveSLSRes {};
  std::array<bool, motion::core::MAX_AXES_PER_KIN> flagDriveSLSRes {};
  DriveSafetyOperationMode opModeDriveSLSRes {};
  ipoTestRes->getDriveSLSData(velDriveSLSRes, flagDriveSLSRes, opModeDriveSLSRes);
  LOG_TEST_RESULT_ANY(opModeDriveSLSRes == safeOpMode, L"\nUnexpected operation mode for drive SLS!");
  LOG_TEST_RESULT_ANY(flagDriveSLSRes == flagAxDriveSLS, L"\nUnexpected enable flags of velocities for drive SLS!");
  LOG_TEST_RESULT_FLT_ARRY(velDriveSLSRes.data(), L"\nUnexpected velocities for drive SLS!", velAxDriveSLS.data(), motion::core::MAX_AXES_PER_KIN, math::DBL_EQL_EPS);
  return S_OK;
}


TestJobObjIpoKinAsync::TestEnv::TestEnv(TestJobObjIpoKinAsync* base, const TestCases& test) : m_iObjPtr(&m_obj), m_iCmd(&m_cmd)
{
  m_cmd.setCmdType(test.m_relative ? cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_REL : cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_ABS);
  m_frame.setCmd(&m_cmd);

  // set slave config (axis) e.g. for sls test
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&m_objMgr);
  test::MockObjMaster::MockSlaveData slaveData[MAX_AXES_PER_KIN] {};
  for (std::size_t i = 0; i < base->AXS_CNT; ++i)
  {
    m_objMgr.addObject(base->AXS_NAMES[i], &m_axsObj[i]);
    m_axsObj[i].getAxsCfg()->setEnabledForAdaptToDriveSLS(test.m_driveSLSData.m_flagAxDriveSLS[i]);
    m_axsObj[i].getAxsCfg()->setLimVelForDriveSLS(test.m_driveSLSData.m_velAxDriveSLS[i]);
    slaveData[i].m_inUse = true;
    slaveData[i].m_name = base->AXS_NAMES[i];
  }
  static_cast<test::MockObjMaster*>(m_obj.getMaster())->setSlaveData(slaveData);
  m_obj.toIObjKin()->getData()->setDriveSLSOperationMode(DriveSafetyOperationMode::SOM_NORMAL_MODE);

  m_kinAxsCfg.getRef().m_axsCfg[0] = &m_axs1;
  m_kinAxsCfg.getRef().m_axsCfg[1] = &m_axs2;
  m_axs1.setLim(AXS_LIM[0]);
  m_axs2.setLim(AXS_LIM[1]);

  auto& start = m_cmdStartPosACS.getRef().m_axes;
  auto& targ = m_cmdKinPosition.getRef().m_axes;
  for (std::size_t i = 0; i < 3; ++i)
  {
    start[i] = test.m_startPos[i];
    targ[i] = test.m_targPos[i];
  }
  m_cmdTargetCOS.set(test.m_cmdTargetCOS);
  m_obj.getData()->getVelOverrideData().setOverrideValueUser(1.0);
  m_obj.getData()->getAccOverrideData().setOverrideValueUser(1.0);
  m_cmdDynamicLimits.set(DYN_LIM_FACT);

  m_iKinData.set(m_iObjPtr.get()->toIObjKin()->getData());

  auto jdh = m_cmd.getJobDataHandler();


  cmd::CmdKinPosition::registerPublish(jdh, &job::SectionNameList::g_setCmdEndPosACS, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_cmdEndPosACS);
  IObjPtr::registerPublish(jdh, &job::SectionNameList::g_objData, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_iObjPtr);
  ICmdPtr::registerPublish(jdh, &job::SectionNameList::g_cmdData, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_iCmd);
  ObjKinData::registerPublish(jdh, &job::SectionNameList::g_objData, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_iKinData);
  cmd::DynamicLimitsFact::registerPublish(jdh, &job::SectionNameList::g_cmdData, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_cmdDynamicLimits);
  KinStartPos::registerPublish(jdh, &job::SectionNameList::g_objData, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_cmdStartPosACS);
  KinAxsCfg::registerPublish(jdh, &job::SectionNameList::g_initPrep, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_kinAxsCfg);
  GeometryInputLength::registerPublish(jdh, &job::SectionNameList::g_geometryInput, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", &m_wayLength);
  SafeZoneLines::registerPublishMutable(jdh, &job::SectionNameList::g_safeZoneInit, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", m_safeZoneLines);
  if (test.m_startVel >= 0.0)
  {
    m_pathStartVel.set(test.m_startVel);
    RequestedPathVelStart::registerPublishMutable(jdh, &job::SectionNameList::g_modCmdTransitionLim, "TestJobObjIpoKinAsync::TestEnv::TestEnv()", m_pathStartVel);
  }

  m_ipo.addJobsToJoblist(&m_execute, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION);
  m_ipo.addJobsToJoblist(&m_prepare, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION);
  m_ipo.addJobsToJoblist(&m_geometry, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY);
  m_ipo.addJobsToJoblist(&m_geometryEx, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT);
  m_ipo.registerOutputs(jdh);
  m_ipo.registerInputs(jdh);

  KinematicsPos::registerRead(jdh, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoKinAsync::testSingle()", m_ipoPos);
  InterpolatedLength::registerRead(jdh, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoKinAsync::testSingle()", m_ipoLength);
  IpoKinVel::registerRead(jdh, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoKinAsync::testSingle()", m_ipoKinVel);
  IpoKinAcc::registerRead(jdh, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoKinAsync::testSingle()", m_ipoKinAcc);
  IpoKinJrk::registerRead(jdh, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoKinAsync::testSingle()", m_ipoKinJrk);
  InterpolatedTime::registerRead(jdh, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjIpoKinAsync::testSingle()", m_ipoTime);

  m_context.m_input = &m_wayLength;
  m_context.m_work = &m_ctxOut;

  // add some initial values at the start of our buffers
  for (std::size_t i = 0; i < 3; ++i)
  {
    m_pos[i].insert(m_pos[i].begin(), 1, test.m_startPos[i]);
    if (test.m_relative)
    {
      m_cmdEndPosACS.getRef().m_axes[i] = test.m_startPos[i] + test.m_targPos[i];
    }
    else
    {
      m_cmdEndPosACS.getRef().m_axes[i] = test.m_targPos[i];
    }
  }
  m_way.insert(m_way.begin(), 1, 0.0);
  m_time.insert(m_time.begin(), 1, 0.0);
  m_vel.insert(m_vel.begin(), 1, test.m_startVel >= 0.0 ? test.m_startVel : 0.0);
  m_acc.insert(m_acc.begin(), 1, 0.0);
  m_jrk.insert(m_jrk.begin(), 1, 0.0);
}

void TestJobObjIpoKinAsync::TestEnv::readTestData()
{
  const auto& pos = m_ipoPos->get().m_axes;
  for (std::size_t i = 0; i < 3; ++i)
  {
    m_pos[i].push_back(pos[i]);
  }
  m_way.push_back(m_ipoLength->get());
  m_time.push_back(m_ipoTime->get());
  m_vel.push_back(m_ipoKinVel->get());
  m_acc.push_back(m_ipoKinAcc->get());
  m_jrk.push_back(m_ipoKinJrk->get());

  m_distFromStart.push_back(m_obj.getData()->getIpoAdditionalData().m_distFromStart);
  m_distToTarget.push_back(m_obj.getData()->getIpoAdditionalData().m_distToTarget);
  m_timeFromStart.push_back(m_obj.getData()->getIpoAdditionalData().m_timeFromStart);
  m_timeToTarget.push_back(m_obj.getData()->getIpoAdditionalData().m_timeToTarget);
}

TestJobObjIpoKinAsync::TestEnv::~TestEnv()
{
  m_objMgr.clear();
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(nullptr);
}
