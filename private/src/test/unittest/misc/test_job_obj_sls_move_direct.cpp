#include "stdafx.h"
#include <cmath>
#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "job/job_list_reentrant.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "test_job_obj_sls_move_direct.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobObjSLS);
REGISTER_TEST_TO_GROUP(TestJobObjSLS, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjSLS, AutoTest);

using namespace motion::core;



HRESULT TestJobObjSLS::doInit()
{
  delete m_jobObjSLS;
  m_jobObjSLS = new job::JobObjSLSMoveDirect( );

  return S_OK;
}

HRESULT TestJobObjSLS::doEnd()
{
  delete m_jobObjSLS;
  m_jobObjSLS = nullptr;

  return S_OK;
}

HRESULT TestJobObjSLS::doTest( )
{
  log( L"\n\n----------------------------------------------------------------" );
  log( L"\n  Test for job object sls" );
  log( L"\n----------------------------------------------------------------" );

  HRESULT res = S_OK;

  res |= doErrorTests( );
  res |= doGoodTest( );
  res |= simpleTest();
  log( L"\n\n" );

  return res;
}

HRESULT TestJobObjSLS::doErrorTests( )
{
  log(L"\n------- Test some error handling ---------\n");

  // register jobs to joblist
  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobObjSLS->addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  job::JobList jobList;
  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(m_jobObjSLS->addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);
  
  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(m_jobObjSLS->addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(m_jobObjSLS->addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobObjSLS->registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobObjSLS->registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run prepJobList without registered input (should return ERR_INVALID_POINTER)...");
  job::JobList prepJobList;
  RETURN_TEST_FAILED(m_jobObjSLS->addJobsToJoblist(&prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_INVALID_POINTER);

  // register inputs test cases
  job::JobDataHandler handler;
  log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjSLS->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  IObjPtr objPtr;
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjSLS (not really written)", &objPtr), L"\nCan't register output IObjPtr");
  log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjSLS->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  // some more general test cases
  log( L"\nTry to create an instance (expect success)..." );
  IAmCreatable *instance = m_jobObjSLS->createNew( );
  LOG_TEST_RESULT_ANY( instance, L"\nTried to create an instance but got none!" );
  delete instance;

  log( L"\nTry to get the ID (expect success)..." );
  LOG_TEST_RESULT_ANY( std::string( "motion::core::job::JobObjSLSMoveDirect" ) == m_jobObjSLS->getID(), L"\nTried to get the ID but got not the right one!" );

  return S_OK;
}

HRESULT TestJobObjSLS::doGoodTest()
{
  log(L"\n\nTry to do a good test...");
  doInit();

  log(L"\n\nCreate some objects...");
  test::MockObjManager mockObjMgr;
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&mockObjMgr);
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"X", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                                  {"Y", KinAxsDir::POSITIVE, cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Z", KinAxsDir::NEGATIVE, cfg::AxsType::UNDEFINED, true}};
  test::MockKinObject kinObj;
  static_cast<test::MockObjMaster*>(kinObj.getMaster())->setSlaveData(slaveData);
  test::MockAxsObject axsObj1;
  test::MockAxsObject axsObj2;
  test::MockAxsObject axsObj3;
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("X", &axsObj1);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Y", &axsObj2);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Z", &axsObj3);

  job::JobList prepJobList;

  RETURN_TEST_FAILED(m_jobObjSLS->addJobsToJoblist(&prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");
  job::JobDataHandler handler;

  IObjPtr objPtr(kinObj.toIObj());
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjSLS::doGoodTest( )", &objPtr), L"\nCan't register output");

  TestGeoR geoMock;
  IGeometryReadPtr geoIf {&geoMock};
  RETURN_TEST_FAILED(IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjSLS::doGoodTest()", &geoIf), L"\nCan't register output");
  VelDriveSLSKinJD velSLS {1.432e10};
  RETURN_TEST_FAILED(VelDriveSLSKinJD::registerPublish(&handler, &job::SectionNameList::g_initPrep, "TestJobObjSLS::doGoodTest()", &velSLS), L"\nCan't register output");

  RETURN_TEST_FAILED(m_jobObjSLS->registerOutputs(&handler), L"\nCan't register outputs!");
  RETURN_TEST_FAILED(m_jobObjSLS->registerInputs(&handler), L"\nCan't register inputs!");

  log(L"\nTest setVelSafeLimitedSpeed()...");
  const VelDriveSLSKinJD* velSLSKin {};

  {
    log(L"\nNormal case: active safe limited speed at all axes ...");
    geoMock.setJobResult(job::JobResult::STS_OK);
    cmd::KinPose kinPoseDer1 {{}, {1.0 / sqrt(2.0), 1.0 / sqrt(2.0), 1e10}};
    geoMock.setKinPoseDer1(kinPoseDer1);
    cmd::KinPoseInfo kinPoseInfo {{cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::NOT_ASSIGNED}};
    geoMock.setKinPoseInfo(kinPoseInfo);
    axsObj1.getAxsCfg()->setLimVelForDriveSLS(1.0);
    axsObj1.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    axsObj2.getAxsCfg()->setLimVelForDriveSLS(2.0);
    axsObj2.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    axsObj3.getAxsCfg()->setLimVelForDriveSLS(3.0);
    axsObj3.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    double velSLSExpected = sqrt(2);
    prepJobList.resetJobListExecution();
    LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);
    LOG_TEST_FAILED(VelDriveSLSKinJD::registerRead(&handler, &job::SectionNameList::g_dynamicsPreparationInit, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjSLS::doGoodTest( )", velSLSKin), L"\nCan't read input");
    LOG_TEST_RESULT_FLT(velSLSKin->get(), L"\nUnexpected SLS velocity!", velSLSExpected, STD_EPS);
  }
  {
    log(L"\nNormal case: no SLS active at axis ...");
    geoMock.setJobResult(job::JobResult::STS_OK);
    cmd::KinPose kinPoseDer1 {{}, {1.0 / sqrt(2.0), 1.0 / sqrt(2.0), 1e10}};
    geoMock.setKinPoseDer1(kinPoseDer1);
    cmd::KinPoseInfo kinPoseInfo {{cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::NOT_ASSIGNED}};
    geoMock.setKinPoseInfo(kinPoseInfo);
    axsObj1.getAxsCfg()->setLimVelForDriveSLS(1.0);
    axsObj1.getAxsCfg()->setEnabledForAdaptToDriveSLS(false);
    axsObj2.getAxsCfg()->setLimVelForDriveSLS(2.0);
    axsObj2.getAxsCfg()->setEnabledForAdaptToDriveSLS(false);
    axsObj3.getAxsCfg()->setLimVelForDriveSLS(3.0);
    axsObj3.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    double velSLSExpected = 0.0;
    prepJobList.resetJobListExecution();
    LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);
    LOG_TEST_FAILED(VelDriveSLSKinJD::registerRead(&handler, &job::SectionNameList::g_dynamicsPreparationInit, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjSLS::doGoodTest( )", velSLSKin), L"\nCan't read input");
    LOG_TEST_RESULT_FLT(velSLSKin->get(), L"\nUnexpected SLS velocity!", velSLSExpected, STD_EPS);
  }
  {
    log(L"\nSpecial case: no axis at kinPoseInfo ...");
    geoMock.setJobResult(job::JobResult::STS_OK);
    cmd::KinPose kinPoseDer1 {{}, {1.0 / sqrt(2.0), 1.0 / sqrt(2.0), 1e10}};
    geoMock.setKinPoseDer1(kinPoseDer1);
    cmd::KinPoseInfo kinPoseInfo {{cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED}};
    geoMock.setKinPoseInfo(kinPoseInfo);
    axsObj1.getAxsCfg()->setLimVelForDriveSLS(1.0);
    axsObj1.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    axsObj2.getAxsCfg()->setLimVelForDriveSLS(2.0);
    axsObj2.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    axsObj3.getAxsCfg()->setLimVelForDriveSLS(3.0);
    axsObj3.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    double velSLSExpected = 0.0;
    prepJobList.resetJobListExecution();
    LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);
    LOG_TEST_FAILED(VelDriveSLSKinJD::registerRead(&handler, &job::SectionNameList::g_dynamicsPreparationInit, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjSLS::doGoodTest( )", velSLSKin), L"\nCan't read input");
    LOG_TEST_RESULT_FLT(velSLSKin->get(), L"\nUnexpected SLS velocity!", velSLSExpected, STD_EPS);
  }
  {
    log(L"\nError testcase: error at geo interface getGeoDeriv() ...");
    geoMock.setJobResult(job::JobResult::ERR_NOK);
    prepJobList.resetJobListExecution();
    LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
  }
  {
    log(L"\nSpecial case: active safe limited speed at all axes but zero axis tangents ...");
    geoMock.setJobResult(job::JobResult::STS_OK);
    cmd::KinPose kinPoseDer1 {{}, {}};
    geoMock.setKinPoseDer1(kinPoseDer1);
    cmd::KinPoseInfo kinPoseInfo {{cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::NOT_ASSIGNED}};
    geoMock.setKinPoseInfo(kinPoseInfo);
    axsObj1.getAxsCfg()->setLimVelForDriveSLS(1.0);
    axsObj1.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    axsObj2.getAxsCfg()->setLimVelForDriveSLS(2.0);
    axsObj2.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    axsObj3.getAxsCfg()->setLimVelForDriveSLS(3.0);
    axsObj3.getAxsCfg()->setEnabledForAdaptToDriveSLS(true);
    double velSLSExpected = 0.0;
    prepJobList.resetJobListExecution();
    LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);
    LOG_TEST_FAILED(VelDriveSLSKinJD::registerRead(&handler, &job::SectionNameList::g_dynamicsPreparationInit, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjSLS::doGoodTest( )", velSLSKin), L"\nCan't read input");
    LOG_TEST_RESULT_FLT(velSLSKin->get(), L"\nUnexpected SLS velocity!", velSLSExpected, STD_EPS);
  }

  motion::core::job::JobObjSLSMoveDirect slsJO;
  log(L"\nTry run copyOutputs() ...");
  RETURN_TEST_RESULT(m_jobObjSLS->copyOutputs(static_cast<job::IJobObject*>(&slsJO)), L"Command should return STS_OK.", job::JobResult::STS_OK);
  
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("X");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Y");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Z");

  return S_OK;
}

HRESULT TestJobObjSLS::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  // Create a new job object
  doInit();

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(m_jobObjSLS->setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run getJobString()...");
  auto jobStr = m_jobObjSLS->getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(m_jobObjSLS->checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(m_jobObjSLS->copyToInsertCmd(), L"Command should return false", false);

  motion::core::job::JobObjSLSMoveDirect slsJO;
  log(L"\nTry run copyOutputs() ...");
  RETURN_TEST_RESULT(m_jobObjSLS->copyOutputs(static_cast<job::IJobObject*>(&slsJO)), L"Command should return STS_OK.", job::JobResult::STS_OK);

  return S_OK;
}
