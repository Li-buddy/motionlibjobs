#include "stdafx.h"
#include <cmath>
#include <cfenv>
#include "motion/base/utility/fpu_helper.h"

#include "motion/jobs/defines/axs_cmd_data_defs.h"

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/ext_dep_mgr.h"

#include "test_job_obj_kin_chasing.h"

#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"
#include "mockup_pool.h"

REGISTER_TEST(TestJobObjKinChasing);
REGISTER_TEST_TO_GROUP(TestJobObjKinChasing, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinChasing, AutoTest);


using namespace motion::core;



const std::size_t INIT_CYCLES = 3;                                //!< number of cycles with initial values
const std::size_t CYCLES_TIMEOUT = 8000;                          //!< number of cycles until time out
const double CYCLES_INCREMENT = 0.002;                            //!< cycle time (must be the same as in the MockObj)

//                                                                  pos        vel         acc      jrk
const std::array<motion::core::cfg::AxsLimT, 2> AXS_LIM_SLOW    {{{-5, 5,    1,   1,      3, 3,    12, 12},
                                                                  {-5, 5,    0.7, 0.7,    2, 2,    8,  8}}};  //!< limits of the both axes
const std::array<motion::core::cfg::AxsLimT, 2> AXS_LIM_CIMCORP {{{-10, 10,  1.5, 1.5,    6, 6,    20, 20},
                                                                  {0, 5,     1,   1,      5, 5,    18, 18}}};  //!< limits of the both axes
const std::array<motion::core::cfg::AxsLimT, 2> AXS_LIM_ASYM    {{{-5, 5,    1,   2,      5, 6,    18, 24},
                                                                  {-5, 5,    1.8, 2.2,    6, 8,    22, 29}}};  //!< limits of the both axes
const std::array<motion::core::cfg::AxsLimT, 2> AXS_LIM_NOJRK   {{{-5, 5,    1,   2,      5, 6,    0,  0},
                                                                  {-5, 5,    1.8, 2.2,    6, 8,    0,  0}}};    //!< limits of the both axes

//! @brief definition of all good test cases
const std::vector<TestJobObjKinChasing::TestCases> TestJobObjKinChasing::s_testCases =
{
  //name                                        startPos,  targPos    masterLimits        axs Limits        Slave start                               overide           doPlot
  {L"1 first test",                             {0, 0},    {3, 1},    {1, 2, 2, 4, 4},    AXS_LIM_SLOW,     {{0.5, 0.2, 1, 0}, {0,  -0.3, 0, 0}},     {},               false},
  {L"2 CimCorp use case",                       {0, 1},    {3, 3},    {1, 6, 6, 20, 20},  AXS_LIM_CIMCORP,  {{0,     0, 0, 0}, {0.95, -1, 0, 0}},     {},               false},
  {L"3 Can't follow",                           {1, 1},    {2, 0.2},  {1, 2, 2, 8, 8},    AXS_LIM_SLOW,     {{1.02,0.7, 0, 0}, {1.02,0.7, 0, 0}},     {},               false},
  {L"4 negative direction",                     {2, 2},    {0, 1},    {1, 2, 2, 4, 4},    AXS_LIM_SLOW,     {{0.5, 0.2, 1, 0}, {0,  -0.3, 0, 0}},     {},               false},
  {L"5 first test + override",                  {0, 0},    {3, 1},    {1, 2, 2, 4, 4},    AXS_LIM_SLOW,     {{0.5, 0.2, 1, 0}, {0,  -0.3, 0, 0}},     {{150, 0.6}},     false},
  {L"6 override exceeds vMax",                  {0, 0},    {3, 1},    {1, 2, 2, 4, 4},    AXS_LIM_SLOW,     {{0.5, 0.2, 1, 0}, {0,  -0.3, 0, 0}},     {{500, 0.5}},     false},
  {L"7 asymmetric axis limits, fast master",    {0, 0},    {2, 1},    {1.1,5, 7, 19, 25}, AXS_LIM_ASYM,     {{0,    -1,-2, 0}, {0,     1, 2, 0}},     {},               false},
  {L"8 asymmetric axis limits, slow master",    {0, 0},    {2, 1},    {0.7,3, 4, 16, 20}, AXS_LIM_ASYM,     {{0,    -1,-2, 0}, {0,     1, 2, 0}},     {},               false},
  {L"9 no jerk limit for axes",                 {0, 0},    {3, 1},    {1, 3, 4, 15, 14},  AXS_LIM_NOJRK,    {{0.5, 0.2, 1, 0}, {0,  -0.3, 0, 0}},     {},               false},
  {L"10 no jerk limit for axes",                {3, 1},    {0, 0},    {1, 3, 4, 15, 14},  AXS_LIM_NOJRK,    {{3.1, 0.2, 1, 0}, {1.1,-0.3, 0, 0}},     {},               false},
  {L"11 no jerk limit for axes and master",     {0, 0},    {2, 1},    {0.7,3, 4, 1E5, 1E5}, AXS_LIM_NOJRK,  {{0,    -1,-2, 0}, {0,     1, 2, 0}},     {},               false},
};

const std::vector<TestJobObjKinChasing::TestCasesDriveSLS> TestJobObjKinChasing::s_testCasesDriveSLS {
  //name                                                        velSLS            enableFlagSLS   opModeSLS                                                       velCmdMax   velActCmdExp
  {L"1. No SLS velocity set and SOM_NORMAL_MODE",               {0.1, 0.1},      {false, false},  ::motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE,           1.0,        {1.0, 0.7}},
  {L"2. Lower SLS velocity set but SOM_NORMAL_MODE",            {0.1, 0.2},      {false, true},   ::motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE,           1.0,        {1.0, 0.7}},
  {L"3. Lower SLS velocity set and SOM_SAFE_LIMITED_SPEED",     {3.0, 0.2},      {true, true},    ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,    1.0,        {1.0, 0.2}},
  {L"4. No SLS velocity set and SOM_SAFE_LIMITED_SPEED",        {0.2, 0.1},      {true, false},   ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,    1.0,        {0.2, 0.7}},
  {L"5. SLS velocity set and SOM_SAFE_HOLD",                    {0.1, 0.5},      {false, true},   ::motion::core::DriveSafetyOperationMode::SOM_SAFE_HOLD,             1.0,        {1.0, 0.0}},
};


HRESULT TestJobObjKinChasing::doTest()
{
  std::feclearexcept(FE_ALL_EXCEPT);   //Clear all FPU exceptions
  //ENABLE_FPU_EXCEPTIONS;

  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObjKinChasing Test -------</b></BLUE>\n");

  log(L"\n\n<u>Test several test cases</u>");
  for (const auto& test : s_testCases)
  {
    res |= testSingle(test);
  }
  res |= testFwdTrafoDiagnosis();
  res |= testErrorHandling();
  res |= testSLS();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}


HRESULT TestJobObjKinChasing::testErrorHandling()
{
  HRESULT res = S_OK;

  ipo::JobObjKinChasing ipo;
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

  IpoKinPos ipoKinPos;
  RETURN_TEST_FAILED(IpoKinPos::registerPublish(&jdh, &job::SectionNameList::g_execPostProcess, "TestJobObjKinChasing (not really written)", &ipoKinPos), L"\nCan't register output IJobObjIpoKinPtr");
  log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
  LOG_TEST_RESULT(ipo.registerOutputs(&jdh), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

  {
    auto env = std::make_unique<TestEnv>(this, s_testCases[0]);
    env->m_axsObj[0].getAxsCfg()->setAxisModulo(true);
    log(L"\nTry run prepare with a modulo axis (should return an error)...");
    LOG_TEST_RESULT(env->m_prepare.runAllJobs(), L"Error expected!", job::JobResult::ERR_NOK);
  }

  {
    auto env = std::make_unique<TestEnv>(this, s_testCases[0]);
    test::MockObjMaster::MockSlaveData slaveData[MAX_AXES_PER_KIN] {};
    slaveData[0].m_inUse = true;
    slaveData[0].m_name = "invalid";
    slaveData[1].m_inUse = true;
    slaveData[1].m_name = "Y";
    static_cast<test::MockObjMaster*>(env->m_obj.getMaster())->setSlaveData(slaveData);
    log(L"\nTry run prepare with invalid slave axis name (should return an error)...");
    LOG_TEST_RESULT(env->m_prepare.runAllJobs(), L"Error expected!", job::JobResult::ERR_NOK);
  }

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjKinChasing::testFwdTrafoDiagnosis()
{
  log(L"\n<b>Test the diagnoses for the forward trafo joblist</b>");

  TestEnv env(this,s_testCases[0]);
  log(L"\nRun preparation and check result...");
  auto dia = env.m_iObjPtr.get()->getDiagnosis();

  // run preparation joblist
  for (std::uint32_t cnt = 0; cnt < 3; cnt++)
  {
    env.m_cmd.setResult(motion::core::job::JobResult::ERR_TRAFO_UNREACHABLE, cnt);
    log(L"\nRunAllJobs of execution joblist for should return ERR_TRAFO_UNREACHABLE (cnt = %d)...", cnt);
    LOG_TEST_RESULT(env.m_prepare.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_TRAFO_UNREACHABLE);
    LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
    LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);
  }
  for (std::uint32_t cnt = 0; cnt < 3; cnt++)
  {
    env.m_cmd.setResult(motion::core::job::JobResult::ERR_NOK, cnt);
    log(L"\nRunAllJobs of execution joblist for should return ERR_NOK (cnt = %d)...", cnt);
    LOG_TEST_RESULT(env.m_prepare.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
    LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_GENERAL_ERROR);
  }
  return S_OK;
}

HRESULT TestJobObjKinChasing::testSingle(const TestCases& test)
{
  log(L"\n<b>Run test case \'%ls\'...</b>", test.m_name);

  TestEnv env(this, test);
  log(L"\nRun preparation and check result...");
  RETURN_TEST_RESULT(env.m_prepare.runAllJobs(), L"\nUnexpected result in preparation!", job::JobResult::STS_OK);
  std::vector<OvrChange> ovr = test.m_ovrChange;
  HRESULT result = S_OK;

  log(L"\nsetup the master ipo...");
  RETURN_TEST_RESULT(env.m_ipoMaster->prepare(), L"\nPreparation of master ipo returned error!", ipo::IpoResult::STS_OK);

  log(L"\nRun execution cyclic...");
  std::size_t cycle {};
  double timeStamp = 0.0;
  std::uint32_t overtime = 0;
  while (cycle < CYCLES_TIMEOUT)
  {
    if (!ovr.empty() && (ovr.front().m_cycle == cycle))
    {
      double newOvr = ovr.front().m_ovrVal;
      log(L"\nSet override to %0.3f (in cycle %u aka. %0.2fs)...", newOvr, cycle, STD_CYCLE_TIME * cycle);
      env.m_obj.getData()->getVelOverrideData().setOverrideValueUser(newOvr);
      RETURN_TEST_RESULT_S(setMasterOverride(test, env, timeStamp, newOvr), L"\nPreparation of master ipo returned error!", S_OK);
      ovr.erase(ovr.begin());
    }

    double masterPos[AXS_CNT] {};
    if (interpolateMaster(test, env, timeStamp, masterPos) != S_OK)
    {
      break;
    }
    env.m_mPos[0].push_back(masterPos[0]);
    env.m_mPos[1].push_back(masterPos[1]);

    env.m_masterPos.getRef().m_axes[0] = masterPos[0];
    env.m_masterPos.getRef().m_axes[1] = masterPos[1];

    env.m_execute.resetJobListExecution();
    auto res = env.m_execute.runAllJobs();
    if (job::jobStatusFailed(res))
    {
      // in case of an error, we expect exactly this error
      error(L"\nUnexpected result in execution!");
      return E_FAIL;
    }
    env.readTestData();
    if (env.m_ipo.allSyncd())
    {
      if (overtime == 0)
      {
        log(L"\nJob has finished to interpolate (in cycle %u aka. %0.2fs)...", cycle, STD_CYCLE_TIME * cycle);
      }
      if (overtime > 10)
      {
        break;
      }
      ++overtime;
    }

    ++cycle;
  }

  LOG_TEST_RESULT_S(cycle >= CYCLES_TIMEOUT, L"\nTimeOut in test case!", false);
  result = cycle >= CYCLES_TIMEOUT ? E_FAIL : S_OK;

  log(L"\nCheck results...");
  test::DynamicsHelper hlp(this);

  result |= checkAxesMotion(test, env, hlp);

  if (test.m_doPlot || (result != S_OK))
  {
    log(L"\nX-Y-position...\n");
    hlp.plotArrayXY(env.m_mPos[0], env.m_mPos[1], L"X-Y-position Master");
    hlp.plotArrayXY(env.m_pos[0], env.m_pos[1], L"X-Y-position");
    log(L"\n");
    for (std::size_t i = 0; i < AXS_CNT; ++i)
    {
      if (fabs(test.m_targPos[i] - test.m_startPos[i]) > STD_EPS)
      {
        log(L"\nAxis %ls (index=%u)...", test::StringHelper::utf8ToWide(AXS_NAMES[i]).c_str(), i);
        std::vector<double> vel;
        std::vector<double> acc;
        std::vector<double> jrk;
        hlp.differentiate(env.m_pos[i], vel, acc, jrk, STD_CYCLE_TIME);
        std::vector<double> mVel;
        std::vector<double> mAcc;
        std::vector<double> mJrk;
        hlp.differentiate(env.m_mPos[i], mVel, mAcc, mJrk, STD_CYCLE_TIME);
        std::vector<const std::vector<double>*> allPos {&env.m_pos[i], &env.m_mPos[i]};
        std::vector<const std::vector<double>*> allVel {&vel, &mVel};
        std::vector<const std::vector<double>*> allAcc {&acc, &mAcc};
        std::vector<const std::vector<double>*> allJrk {&jrk, &mJrk};
        hlp.plotTrajectory(allPos, allVel, allAcc, allJrk, STD_CYCLE_TIME);
      }
    }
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

HRESULT TestJobObjKinChasing::checkAxesMotion(const TestCases& test, TestEnv& env, test::DynamicsHelper& hlp)
{
  HRESULT res = S_OK;
  for (std::size_t i = 0; i < AXS_CNT; ++i)
  {
    if (env.m_pos[i].size() < 3)
    {
      error(L"Not enough positions of axis %ls (idx=%u) logged!", test::StringHelper::utf8ToWide(AXS_NAMES[i]).c_str(), i);
      return E_FAIL;
    }

    log(L"\nCheck dynamics of axis %ls (idx=%u)...", test::StringHelper::utf8ToWide(AXS_NAMES[i]).c_str(), i);
    std::vector<double> vel;
    std::vector<double> acc;
    std::vector<double> jrk;
    hlp.differentiate(env.m_pos[i], vel, acc, jrk, STD_CYCLE_TIME);
    const double VEL_EPS = 1E-4;
    hlp.setCheckData(test.m_name, STD_CYCLE_TIME, -test.m_axsLim[i].m_velNeg - VEL_EPS, test.m_axsLim[i].m_velPos + VEL_EPS, -test.m_axsLim[i].m_dec, test.m_axsLim[i].m_acc, -test.m_axsLim[i].m_jerkDec, test.m_axsLim[i].m_jerkAcc);
    auto lastRes = hlp.checkDynamics(env.m_pos[i], vel, acc, jrk);
    LOG_TEST_RESULT(lastRes, L"\nDynamic limits of axis exceeded!", S_OK);
    res |= lastRes;

    std::vector<double> mVel;
    std::vector<double> mAcc;
    std::vector<double> mJrk;
    hlp.differentiate(env.m_mPos[i], mVel, mAcc, mJrk, STD_CYCLE_TIME);

    log(L"\nCheck final position of axis %ls (idx=%u) must be equal to master position...", test::StringHelper::utf8ToWide(AXS_NAMES[i]).c_str(), i);
    LOG_TEST_RESULT_FLT(env.m_pos[i].back(), L"\nExpected end positions of slave and master to be equal!", env.m_mPos[i].back(), STD_EPS);
    log(L"\nCheck final velocity of axis %ls (idx=%u) must be equal to master velocity...", test::StringHelper::utf8ToWide(AXS_NAMES[i]).c_str(), i);
    LOG_TEST_RESULT_FLT(vel.back(), L"\nExpected end velocities of slave and master to be equal!", mVel.back(), STD_EPS);
    log(L"\nCheck final acceleration of axis %ls (idx=%u) must be equal to master acceleration...", test::StringHelper::utf8ToWide(AXS_NAMES[i]).c_str(), i);
    LOG_TEST_RESULT_FLT(acc.back(), L"\nExpected end accelerations of slave and master to be equal!", mAcc.back(), STD_EPS);
  }

  return res;
}

HRESULT TestJobObjKinChasing::interpolateMaster(const TestCases& test, TestEnv& env, double& timeStamp, double newPos[])
{
  timeStamp += CYCLES_INCREMENT;
  double masterPos;
  auto masterRes = env.m_ipoMaster->execute(timeStamp - env.m_masterTimeDone, &masterPos, &env.m_masterCur.m_vel, &env.m_masterCur.m_acc, &env.m_masterCur.m_jrk);
  if (ipo::ipoStatusFailed(masterRes))
  {
    error(L"\n%ls:%d Execution of master ipo returned error!", LITERALWIDECHAR(__FILE__), __LINE__);
    return E_FAIL;
  }

  masterPos += env.m_masterWayDone;
  double totalWay = test.getTotalWayMaster();

  for (std::size_t i = 0; i < AXS_CNT; ++i)
  {
    // do a simple line interpolation for the master axes
    newPos[i] = (test.m_targPos[i] - test.m_startPos[i]) * masterPos / totalWay + test.m_startPos[i];
  }
  env.m_masterCur.m_way = masterPos;
  return S_OK;
}

HRESULT TestJobObjKinChasing::setMasterOverride(const TestCases& test, TestEnv& env, double timeStamp, double newOvr)
{
  env.m_masterWayDone = env.m_masterCur.m_way;
  env.m_masterTimeDone = timeStamp;
  double newDist = test.getTotalWayMaster() - env.m_masterWayDone;
  env.m_ipoMaster->setTargetIpoDistance(newDist);
  env.m_ipoMaster->setActCmdVelocity(env.m_ipoMaster->getCmdMaxVelocity() * newOvr);
  env.m_ipoMaster->setStartVelocity(env.m_masterCur.m_vel);
  env.m_ipoMaster->setStartAcceleration(env.m_masterCur.m_acc);
  env.m_ipoMaster->activateRecalculation();
  RETURN_TEST_RESULT_S(env.m_ipoMaster->prepare(), L"\nPreparation of master ipo returned error!", ipo::IpoResult::STS_OK);

  return S_OK;
}

TestJobObjKinChasing::TestEnv::TestEnv(TestJobObjKinChasing* base, const TestCases& test): m_iObjPtr(&m_obj), m_iCmd(&m_cmd)
{
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&m_objMgr);
  test::MockObjMaster::MockSlaveData slaveData[MAX_AXES_PER_KIN] {};

  double startPos[MAX_AXES_PER_KIN] {};
  for (std::size_t i = 0; i < AXS_CNT; ++i)
  {
    m_objMgr.addObject(base->AXS_NAMES[i], &m_axsObj[i]);
    m_axsObj[i].getData()->setIpoData({test.m_slaveStart[i].m_way, test.m_slaveStart[i].m_vel, test.m_slaveStart[i].m_acc, test.m_slaveStart[i].m_jrk, 0.0, 0.0, std::nullopt});
    m_kinAxsCfg.getRef().m_axsCfg[i] = &m_axs[i];
    m_axs[i].setLim(test.m_axsLim[i]);
    slaveData[i].m_inUse = true;
    slaveData[i].m_name = base->AXS_NAMES[i];
    m_cmdEndPosACS.getRef().m_axes[i] = test.m_targPos[i];
    startPos[i] = test.m_startPos[i];
  }
  static_cast<test::MockObjMaster*>(m_obj.getMaster())->setSlaveData(slaveData);
  m_obj.getData()->setIpoPos(startPos);

  m_frame.setCmd(&m_cmd);

  m_obj.getData()->getVelOverrideData().setOverrideValueUser(1.0);
  m_obj.getData()->getAccOverrideData().setOverrideValueUser(1.0);
  m_iKinData.set(m_iObjPtr.get()->toIObjKin()->getData());

  auto jdh = m_cmd.getJobDataHandler();

  IpoKinPos::registerPublish(jdh, &job::SectionNameList::g_execGeometry, "TestJobObjKinChasing::TestEnv::TestEnv()", &m_masterPos);
  IObjPtr::registerPublish(jdh, &job::SectionNameList::g_objData, "TestJobObjKinChasing::TestEnv::TestEnv()", &m_iObjPtr);
  ObjKinData::registerPublish(jdh, &job::SectionNameList::g_objData, "TestJobObjKinChasing::TestEnv::TestEnv()", &m_iKinData);
  ICmdPtr::registerPublish(jdh, &job::SectionNameList::g_cmdData, "TestJobObjKinChasing::TestEnv::TestEnv()", &m_iCmd);
  KinAxsCfg::registerPublish(jdh, &job::SectionNameList::g_initPrep, "TestJobObjKinChasing::TestEnv::TestEnv()", &m_kinAxsCfg);
  cmd::CmdKinPosition::registerPublish(jdh, &job::SectionNameList::g_setCmdEndPosACS, "TestJobObjKinChasing::TestEnv::TestEnv()", &m_cmdEndPosACS);
  SafeZoneLines::registerPublishMutable(jdh, &job::SectionNameList::g_safeZoneInit, "TestJobObjKinChasing::TestEnv::TestEnv()", m_safeZoneLines);

  m_ipo.addJobsToJoblist(&m_execute, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION);
  m_ipo.addJobsToJoblist(&m_prepare, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION);
  m_ipo.registerOutputs(jdh);
  m_ipo.registerInputs(jdh);

  IpoKinPos::registerRead(jdh, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinChasing::testSingle()", m_slavePos);

  m_ipoMaster.reset(ipo::getIpo(ipo::IpoTypeID::IPO_TYPE_ID_VAJ));
  m_ipoMaster->setActCmdVelocity(test.m_masterLim.m_vel);
  m_ipoMaster->setCmdMaxVelocity(test.m_masterLim.m_vel);
  m_ipoMaster->setCmdMaxAcceleration(test.m_masterLim.m_acc);
  m_ipoMaster->setCmdMaxDeceleration(test.m_masterLim.m_dec);
  m_ipoMaster->setCmdMaxJerkAcc(test.m_masterLim.m_jrkAcc);
  m_ipoMaster->setCmdMaxJerkDec(test.m_masterLim.m_jrkDec);
  m_ipoMaster->setStartVelocity(0.0);
  m_ipoMaster->setEndVelocity(0.0);
  m_ipoMaster->setStartAcceleration(0.0);
  m_ipoMaster->setEndAcceleration(0.0);
  m_ipoMaster->setTargetIpoDistance(test.getTotalWayMaster());
  m_ipoMaster->activateRecalculation();
}

TestJobObjKinChasing::TestEnv::~TestEnv()
{
  m_objMgr.clear();
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(nullptr);
}

void TestJobObjKinChasing::TestEnv::readTestData()
{
  const auto& pos = m_slavePos->get().m_axes;
  for (std::size_t i = 0; i < AXS_CNT; ++i)
  {
    m_pos[i].push_back(pos[i]);
  }
}

double TestJobObjKinChasing::TestCases::getTotalWayMaster() const
{
  double sum = 0.0;
  for (std::size_t i = 0; i < AXS_CNT; ++i)
  {
    sum += POW2(m_targPos[i] - m_startPos[i]);
  }
  return sqrt(sum);
}

HRESULT TestJobObjKinChasing::testSLS()
{
  // init JobObject
  log(L"\n\n<u>Special TestCase for consideration of safe limited speed...</u>");

  log(L"\nRun test cases...");
  for (const auto& test : s_testCasesDriveSLS)
  {
    TestEnv testEnv(this, {L"Simple Test", {0, 0}, {3, 1}, {1, 2, 2, 4, 4}, AXS_LIM_SLOW, {{0.5, 0.2, 1, 0}, {0, -0.3, 0, 0}}, {}, false});
    testEnv.m_obj.toIObjKin()->getData()->setDriveSLSOperationMode(DriveSafetyOperationMode::SOM_NORMAL_MODE);
    log(L"\n\tRunning test case: %ls ...", test.m_name);
    testEnv.m_axsObj[0].getAxsCfg()->setEnabledForAdaptToDriveSLS(test.m_flagVelDriveSLS[0]);
    testEnv.m_axsObj[0].getAxsCfg()->setLimVelForDriveSLS(test.m_velDriveSLS[0]);
    testEnv.m_axsObj[1].getAxsCfg()->setEnabledForAdaptToDriveSLS(test.m_flagVelDriveSLS[1]);
    testEnv.m_axsObj[1].getAxsCfg()->setLimVelForDriveSLS(test.m_velDriveSLS[1]);
    testEnv.m_prepare.resetJobListExecution();
    LOG_TEST_RESULT(testEnv.m_prepare.runAllJobs(), L"\nUnexpected result in preparation!", job::JobResult::STS_OK);

    std::vector<std::unique_ptr<ipo::IChasingIpo>> mockIIpo {};
    mockIIpo.push_back(std::move(std::unique_ptr<ipo::IChasingIpo>(new TestIIpo())));
    mockIIpo.push_back(std::move(std::unique_ptr<ipo::IChasingIpo>(new TestIIpo())));
    testEnv.m_ipo.setIpoForTesting(mockIIpo);
    testEnv.m_ipo.getIpoForTesting(0)->setCmdMaxVelocity(test.m_velCmdMax);
    testEnv.m_ipo.getIpoForTesting(1)->setCmdMaxVelocity(test.m_velCmdMax);

    testEnv.m_obj.toIObjKin()->getData()->setDriveSLSOperationMode(test.m_opModeDriveSLS);
    testEnv.m_execute.resetJobListExecution();
    LOG_TEST_RESULT(testEnv.m_execute.runAllJobs(), L"\nUnexpected result in execution!", job::JobResult::STS_OK);

    LOG_TEST_RESULT_FLT(testEnv.m_ipo.getIpoForTesting(0)->getActCmdVelocity(), L"Not the expected command velocity from first ipo!", test.velActCmdExp[0], STD_EPS);
    LOG_TEST_RESULT_FLT(testEnv.m_ipo.getIpoForTesting(1)->getActCmdVelocity(), L"Not the expected command velocity from second ipo!", test.velActCmdExp[1], STD_EPS);

  }
  return S_OK;
}
