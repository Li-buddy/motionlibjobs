#include "stdafx.h"
#include <cfenv>

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/ext_dep_mgr.h"

#include "test_job_obj_kin_nonbuffered.h"

#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"

REGISTER_TEST(TestJobObjKinNonbuffered);
REGISTER_TEST_TO_GROUP(TestJobObjKinNonbuffered, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinNonbuffered, AutoTest);


using namespace motion::core;


HRESULT TestJobObjKinNonbuffered::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObjKinNonbuffered Test -------</b></BLUE>\n");

  res |= testErrorHandling();
  res |= simpleTest();
  res |= doGoodTest();
  res |= reduceStartVelTest();
  res |= errorStartVelTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}


HRESULT TestJobObjKinNonbuffered::testErrorHandling()
{
  HRESULT res = S_OK;

  job::JobObjKinNonbuffered nonbuff;
  test::MockJobList jl;
  job::JobDataHandler jdh;

  log(L"\n\n<u>Test some error handling</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return IPO_INVALID_POINTER)...");
  LOG_TEST_RESULT(nonbuff.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(nonbuff.addJobsToJoblist(&jl, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(nonbuff.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERROR_INVALID_POINTER)...");
  LOG_TEST_RESULT(nonbuff.registerOutputs(nullptr), L"Command should return ERROR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERROR_INVALID_POINTER)...");
  LOG_TEST_RESULT(nonbuff.registerInputs(nullptr), L"Command should return ERROR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(nonbuff.registerInputs(&jdh), L"Command should return ERROR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  {
    log(L"\nTry run prepare with an invalid axis slave configuration (should return error)...");
    TestEnv env(false);
    LOG_TEST_RESULT(env.m_prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
  }

  {
    log(L"\nTry run prepare with the geometry job list failing (should return error)...");
    TestEnv env;
    env.m_kinCmd.setGeoFailing();
    LOG_TEST_RESULT(env.m_prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
  }

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjKinNonbuffered::simpleTest()
{
  log(L"\n\n<u>Simple tests for the JobObject</u>");

  job::JobObjKinNonbuffered nonbuff;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(nonbuff.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run createNew()...");
  auto dummy = nonbuff.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  LOG_TEST_RESULT_STRING(nonbuff.getID(), L"getID() returned wrong ID for JobObjKinNonbuffered", "motion::core::job::JobObjKinNonbuffered");

  log(L"\nTry run getJobString()...");
  LOG_TEST_RESULT_STRING(nonbuff.getJobString(), L"\nUnexpected result as JobString!", "nonBufferedCmd");

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(nonbuff.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjKinNonbuffered::doGoodTest()
{
  log(L"\n\n<u>Try to do a good test...</u>");
  TestEnv env;

  log(L"\nRun preparation joblist (valid)...");
  env.m_prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(env.m_prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);

  const KinStartPos* immediateStartPosACS {};
  LOG_TEST_FAILED(KinStartPos::registerRead(&env.m_handler, &job::SectionNameList::g_startposReady, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinNonbuffered::doGoodTest( )", immediateStartPosACS), L"\nCan't register output");
  log(L"\n  Check expected positions...");
  const double ipoPos[MAX_AXES_PER_KIN] {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
  bool foundErr {false};
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (immediateStartPosACS->get().m_axes[i] != ipoPos[i])
    {
      error(L"<b>found.</b> (at index %u)", i);
      foundErr = true;
    }
  }
  LOG_TEST_RESULT(foundErr, L"\nnot found!", false);

  log(L"\n  Check expected start velocity...");
  const RequestedPathVelStart* startVel {};
  LOG_TEST_FAILED(RequestedPathVelStart::registerRead(&env.m_handler, &job::SectionNameList::g_prepDynLimits, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinNonbuffered::doGoodTest( )", startVel), L"\nCan't register output");
  LOG_TEST_RESULT_FLT(startVel->get(), L"\nUnexpected start velocity!", 0.22, STD_EPS);

  return S_OK;
}

HRESULT TestJobObjKinNonbuffered::reduceStartVelTest()
{
  log(L"\n\n<u>Run tests for change start velocity ...</u>");
  TestEnv env;

  test::MockZoneManager mockZoneMgr;
  motion::core::ipo::Zone zone;
  motion::core::IZoneMgr iZoneMgr {&mockZoneMgr};

  log(L"\ntest: startVel < startVel limit trajectory (do not change start vel...)");
  zone.m_limitTrajectory.m_velStart = 1.0; //calculated start velocity is 0.22. 
  mockZoneMgr.pushBackZone(zone);
  LOG_TEST_RESULT(IZoneMgr::registerPublish(&env.m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinNonbuffered::reduceStartVelTest()", &iZoneMgr), L"\nCan't registerPublish iZoneMgr!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(env.m_nonbuff.registerInputs(&env.m_handler), L"\nCan't registerInputs!", job::JobResult::STS_OK); //Call registerInputs again to get access to env.m_iZoneMgr

  log(L"\n  Run preparation joblist (valid)...");
  env.m_prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(env.m_prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);

  log(L"\n  Check expected start velocity...");
  const RequestedPathVelStart* startVel {};
  LOG_TEST_FAILED(RequestedPathVelStart::registerRead(&env.m_handler, &job::SectionNameList::g_prepDynLimits, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinNonbuffered::doGoodTest( )", startVel), L"\nCan't register output");
  LOG_TEST_RESULT_FLT(startVel->get(), L"\nUnexpected start velocity!", 0.22, STD_EPS);

  log(L"\ntest: startVel > startVel limit trajectory (change start vel...)");
  zone.m_limitTrajectory.m_velStart = 0.01; //Change start vel of zone
  mockZoneMgr.clearZoneVector(); 
  mockZoneMgr.pushBackZone(zone);

  log(L"\n  Run preparation joblist (valid)...");
  env.m_prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(env.m_prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);

  log(L"\n  Check expected start velocity...");
  LOG_TEST_RESULT_FLT(startVel->get(), L"\nUnexpected start velocity!", zone.m_limitTrajectory.m_velStart, STD_EPS);

  return S_OK;
}

HRESULT TestJobObjKinNonbuffered::errorStartVelTest()
{
  log(L"\n\n<u>Error test: register iZoneMgr in a wrong section ...</u>");
  TestEnv env;
  test::MockZoneManager mockZoneMgr;
  motion::core::IZoneMgr iZoneMgr {&mockZoneMgr};
  log(L"\n  publish and register inputs...");
  RETURN_TEST_RESULT(IZoneMgr::registerPublish(&env.m_handler, &job::SectionNameList::g_preWait, "TestJobObjKinNonbuffered::doGoodTest( )", &iZoneMgr), L"\nCan't registerPublish iZoneMgr!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(env.m_nonbuff.registerInputs(&env.m_handler), L"\nunexpected result registerInputs()!", job::JobResult::ERR_DATA_NOT_EXIST);

  return S_OK;
}

TestJobObjKinNonbuffered::TestEnv::TestEnv(bool validSlaves)
{
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&m_mockObjMgr);
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"X", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                                  {"Y", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                                  {"Z", KinAxsDir::NEGATIVE, cfg::AxsType::LINEAR, true}};
  static_cast<test::MockObjMaster*>(m_kinObj.getMaster())->setSlaveData(slaveData);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("X", &m_axsObj1);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Y", &m_axsObj2);
  if (validSlaves)
  {
    motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Z", &m_axsObj3);
  }
  double ipoPos[MAX_AXES_PER_KIN] {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
  m_kinObj.getData()->setIpoPos(ipoPos);

  m_axsObj1.getData()->setIpoVel(0.66);
  m_axsObj2.getData()->setIpoVel(0.5);
  m_axsObj3.getData()->setIpoVel(0.75);
  memcpy(m_kinGeoPos.getRef().m_axes, ipoPos, sizeof(double) * MAX_AXES_PER_KIN);
  m_kinGeoPos.getRef().m_axes[0] += 3 * 1E-5;    // this is the dominant axis of the motion (has the greatest part of the start direction vector)
  m_kinGeoPos.getRef().m_axes[1] += 2 * 1E-5;
  m_kinGeoPos.getRef().m_axes[2] += 1 * 1E-5;

  m_nonbuff.addJobsToJoblist(&m_prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION);
  m_kinData.set(m_kinObj.getData());
  m_objPtr.set(&m_kinObj);
  m_cmdPtr.set(&m_kinCmd);
  ObjKinData::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjKinNonbuffered::doGoodTest( )", &m_kinData);
  IObjPtr::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjKinNonbuffered::doGoodTest( )", &m_objPtr);
  ICmdPtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinNonbuffered::doGoodTest( )", &m_cmdPtr);
  KinematicsPos::registerPublish(&m_handler, &job::SectionNameList::g_geometryPathACS, "TestJobObjKinNonbuffered::doGoodTest( )", &m_kinGeoPos);

  m_nonbuff.registerOutputs(&m_handler);
  m_nonbuff.registerInputs(&m_handler);
}

TestJobObjKinNonbuffered::TestEnv::~TestEnv()
{
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("X");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Y");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Z");
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(nullptr);
}
