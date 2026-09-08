// ---------------------------------------------------------------------------
//
//! @file       test_job_obj_kin_common.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and implements the tests for 
//! the common kinematics job object.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <cmath>
#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "job/job_list_reentrant.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "test_job_obj_kin_common.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobObjKinCommon);
REGISTER_TEST_TO_GROUP(TestJobObjKinCommon, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinCommon, AutoTest);

using namespace motion::core;



HRESULT TestJobObjKinCommon::doInit()
{
  delete m_jobObjKinCommon;
  m_jobObjKinCommon = new job::JobObjKinCommon( );

  return S_OK;
}

HRESULT TestJobObjKinCommon::doEnd()
{
  delete m_jobObjKinCommon;
  m_jobObjKinCommon = nullptr;

  return S_OK;
}

HRESULT TestJobObjKinCommon::doTest( )
{
  log( L"\n\n----------------------------------------------------------------" );
  log( L"\n  Test for job object kin_common" );
  log( L"\n----------------------------------------------------------------" );

  HRESULT res = S_OK;

  res |= doErrorTests( );
  res |= doGoodTest( );
  res |= simpleTest();
  res |= doBwdTrafoDiaTest();
  res |= testSuppressCheckAxisPosLimits();
  log( L"\n\n" );

  return res;
}

HRESULT TestJobObjKinCommon::doErrorTests( )
{
  log(L"\n------- Test some error handling ---------\n");

  // register jobs to joblist
  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  job::JobList jobList;
  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);
  
  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(m_jobObjKinCommon->addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run prepJobList without registered input (should return ERR_INVALID_POINTER)...");
  job::JobList prepJobList;
  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_INVALID_POINTER);

  // register inputs test cases
  job::JobDataHandler handler;
  log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  ICmdPtr cmdPtr;
  RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjKinCommon (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr");
  log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  InterpolatedLength ipoLength;
  RETURN_TEST_FAILED(InterpolatedLength::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjKinCommon (not really written)", &ipoLength), L"\nCan't register output InterpolatedLength");
  log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  IObjPtr objPtr;
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon (not really written)", &objPtr), L"\nCan't register output IObjPtr");
  log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  KinematicsPos geoIpoPos;
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryPCSReady, "TestJobObjKinCommon (not really written)", &geoIpoPos), L"\nCan't register output KinematicPos");
  log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  KinStartPos cmdStartPosACS{};
  RETURN_TEST_FAILED(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon (not really written)", &cmdStartPosACS), L"\nCan't register output KinStartPos");
  log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  cmd::CmdKinPosition cmdEndPosACS{};

  KinematicsPos kinPos;
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryInput, "TestJobObjKinCommon (not really written)", &kinPos), L"\nCan't register output KinematicsPos");
  log(L"\nTry to register the outputs: this will register the named types BwdTrafoPos and FwdTrafoPos at later sections...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  // register outputs test cases
  job::JobDataHandler initPrepHandler;
  KinAxsCfg kinAxsCfg;
  RETURN_TEST_FAILED(KinAxsCfg::registerPublish(&initPrepHandler, &job::SectionNameList::g_initPrep, "TestJobObjKinCommon (not really written)", &kinAxsCfg), L"\nCan't register output KinAxsCfg");
  log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerOutputs(&initPrepHandler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

  job::JobDataHandler execGeometryHandler;
  IpoKinPos ipoKinPos;
  RETURN_TEST_FAILED(IpoKinPos::registerPublish(&execGeometryHandler, &job::SectionNameList::g_execGeometry, "TestJobObjKinCommon (not really written)", &ipoKinPos), L"\nCan't register output IpoKinPos");
  log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
  LOG_TEST_RESULT(m_jobObjKinCommon->registerOutputs(&execGeometryHandler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

  // some more general test cases
  log( L"\nTry to create an instance (expect success)..." );
  IAmCreatable *instance = m_jobObjKinCommon->createNew( );
  LOG_TEST_RESULT_ANY( instance, L"\nTried to create an instance but got none!" );
  delete instance;

  log( L"\nTry to get the ID (expect success)..." );
  LOG_TEST_RESULT_ANY( std::string( "motion::core::job::JobObjKinCommon" ) == m_jobObjKinCommon->getID(), L"\nTried to get the ID but got not the right one!" );

  return S_OK;
}

HRESULT TestJobObjKinCommon::doGoodTest()
{
  log(L"\n\nTry to do a good test...");
  doInit();

  log(L"\n\nCreate some objects...");
  test::MockObjManager mockObjMgr;
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&mockObjMgr);
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"X", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                                  {"Y", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                                  {"Z", KinAxsDir::NEGATIVE, cfg::AxsType::LINEAR, true}};
  test::MockKinObject kinObj;
  double velSLSExpected = 1.234;   // just a test value for the path limit in case of SLS is active
  kinObj.getKinCfg()->setPathLimVelForDriveSLS(velSLSExpected);
  static_cast<test::MockObjMaster*>(kinObj.getMaster())->setSlaveData(slaveData);
  test::MockAxsObject axsObj1;
  test::MockAxsObject axsObj2;
  test::MockAxsObject axsObj3;
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("X", &axsObj1);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Y", &axsObj2);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Z", &axsObj3);

  job::JobList prepJobList;
  job::JobList execJobList;
  job::JobListReentrant fwdTrafoJobList;
  job::JobListReentrant bwdTrafoJobList;

  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");
  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&execJobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nCan't add execution jobs!");
  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&fwdTrafoJobList, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"\n Can't add forward trafo jobs!");
  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&bwdTrafoJobList, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"\nCan't add backward trafo jobs!");

  job::JobDataHandler handler;
  TestCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjKinCommon::doGoodTest( )", &cmdPtr), L"\nCan't register output");
  InterpolatedLength ipoLength;
  RETURN_TEST_FAILED(InterpolatedLength::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjKinCommon::doGoodTest( )", &ipoLength), L"\nCan't register output");
  KinematicsPos geoOut;
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryPathACS, "TestJobObjKinCommon::doGoodTest( )", &geoOut), L"\nCan't register output");
  FwdTrafoPos fwdPos {};
  RETURN_TEST_FAILED(FwdTrafoPos::registerPublish(&handler, &job::FwdTrafoSectionNameList::g_TCPtoPCS, "TestJobObjKinCommon::doGoodTest( )", &fwdPos), L"\nCan't register output");
  BwdTrafoPos bwdPos {};
  RETURN_TEST_FAILED(BwdTrafoPos::registerPublish(&handler, &job::BwdTrafoSectionNameList::g_MCStoACS, "TestJobObjKinCommon::doGoodTest( )", &bwdPos), L"\nCan't register output");
  IObjPtr objPtr(kinObj.toIObj());
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::doGoodTest( )", &objPtr), L"\nCan't register output");
  KinStartPos cmdStartPosACS {};
  RETURN_TEST_FAILED(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::doGoodTest( )", &cmdStartPosACS), L"\nCan't register output");
  ObjKinCfg iKinCfg(kinObj.getKinCfg());
  RETURN_TEST_FAILED(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::doGoodTest( )", &iKinCfg), L"\nCan't register output");
  
  TestGeoRW geoMock;
  IGeometryReadPtr geoIf {&geoMock};
  IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjActivePlane::testInterface()", &geoIf);

  RETURN_TEST_FAILED(m_jobObjKinCommon->registerOutputs(&handler), L"\nCan't register outputs!");
  RETURN_TEST_FAILED(m_jobObjKinCommon->registerInputs(&handler), L"\nCan't register inputs!");

  log(L"\nRun execution joblist...");
  cmd.setResult(job::JobResult::STS_OK);
  LOG_TEST_RESULT(execJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);

  log(L"\nReturn something bad...");
  cmd.setResult(job::JobResult::ERR_MATH);
  execJobList.resetJobListExecution();
  LOG_TEST_RESULT(execJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_MATH);


  log(L"\nRun preparation joblist (valid)...");
  prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);

  log(L"\nTest check resulting kinPoseCapACS ...");
  const KinPoseCapACSJD* kinPoseCapACS {};
  LOG_TEST_FAILED(KinPoseCapACSJD::registerRead(&handler, &job::SectionNameList::g_initPrep, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinCommon::doGoodTest( )", kinPoseCapACS), L"\nCan't read input");
  LOG_TEST_RESULT(kinPoseCapACS->get().m_posCap, L"\nUnexpected position capability!", cmd::PosCap::NO_POS);
  LOG_TEST_RESULT(kinPoseCapACS->get().m_oriCap, L"\nUnexpected orientation capability!", cmd::OriCap::NO_ORI);
  cmd::AxisInfo axsCapExp[MAX_AXES_PER_KIN] {cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::NOT_ASSIGNED};
  for (size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    LOG_TEST_RESULT(kinPoseCapACS->get().m_axsCap[i], L"\nUnexpected axis capability", axsCapExp[i]);
  }

  log(L"\nTest setCmdEndPosACS() ...");
  auto info = geoMock.getKinPoseInfo();
  info.m_COS = cmd::CoordSys::ACS;
  geoMock.setGeoKinPoseInfo(info);
  cmd::KinPose kinPose {{{1.0, 2.0, 3.0}, {0.1, 0.2, 0.3, 0.4}}, {0.9, 0.8}}; // exceeding negative limit
  geoMock.setGeoKinPoseEnd(kinPose);
  prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::STS_OK);
  const cmd::CmdKinPosition *cmdEndPosACS {};
  LOG_TEST_FAILED(cmd::CmdKinPosition::registerRead(&handler, &job::SectionNameList::g_setCmdEndPosACS, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinCommon::doGoodTest( )", cmdEndPosACS), L"\nCan't read input");
  LOG_TEST_RESULT_ANY(cmdEndPosACS->get().m_pose.m_pos.isApprox(kinPose.m_pose.m_pos, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(cmdEndPosACS->get().m_pose.m_ori.isApprox(kinPose.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation!");
  LOG_TEST_RESULT_FLT_ARRY(cmdEndPosACS->get().m_axes, L"\nUnexpected additional axes position!", kinPose.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nRun preparation joblist with invalid target position (exceeding min)...");
  kinPose.m_axes[0] = -1E10; // exceeding negative limit
  geoMock.setGeoKinPoseEnd(kinPose);
  kinPose.m_axes[0] = 0.0;
  geoMock.setGeoKinPoseStart(kinPose);
  prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_LIMITS);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", DETAILED_DIAG_MIN_POS_LIMIT_EXCEEDED);

  log(L"\nRun preparation joblist with invalid target position (exceeding max)...");
  kinPose.m_axes[0] = 1E10;  // exceeding positive limit
  geoMock.setGeoKinPoseEnd(kinPose);
  kinPose.m_axes[0] = 0.0;
  geoMock.setGeoKinPoseStart(kinPose);
  prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_LIMITS);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", DETAILED_DIAG_MAX_POS_LIMIT_EXCEEDED);

  log(L"\nTest setVelSafeLimitedSpeed()...");
  const VelDriveSLSKinJD* velSLSKin {};
  LOG_TEST_FAILED(VelDriveSLSKinJD::registerRead(&handler, &job::SectionNameList::g_initPrep, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinCommon::doGoodTest( )", velSLSKin), L"\nCan't read input");
  LOG_TEST_RESULT_FLT(velSLSKin->get(), L"\nUnexpected SLS velocity!", velSLSExpected, STD_EPS);

  cmd::KinPose pos = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0.0, 0.0, 0.0, 0.0, 180.0 - 1.0E14, -180.0 + 1.0E14, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

  // create context for forward and backward trafo
  KinematicsPos input(pos);
  KinematicsPos work(pos);
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;

  log(L"\nRun forward trafo joblist...");
  cmd.setResult(job::JobResult::STS_OK);
  LOG_TEST_RESULT(fwdTrafoJobList.runAllJobs(context), L"\nCan't run all jobs!", job::JobResult::STS_OK);

  pos = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0.0, 0.0, 0.0, 0.0, -1.0E14, -90.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  input.set(pos);
  work.set(pos);
  log(L"\nRun backward trafo joblist...");
  cmd.setResult(job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdTrafoJobList.runAllJobs(context), L"\nCan't run all jobs!", job::JobResult::STS_OK);

  motion::core::job::JobObjKinCommon kinCommonJO;
  log(L"\nTry run copyOutputs() ...");
  RETURN_TEST_RESULT(m_jobObjKinCommon->copyOutputs(static_cast<job::IJobObject*>(&kinCommonJO)), L"Command should return STS_OK.", job::JobResult::STS_OK);
  
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("X");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Y");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Z");

  return S_OK;
}

HRESULT TestJobObjKinCommon::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  // Create a new job object
  doInit();

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(m_jobObjKinCommon->setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run getJobString()...");
  auto jobStr = m_jobObjKinCommon->getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(m_jobObjKinCommon->checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(m_jobObjKinCommon->copyToInsertCmd(), L"Command should return false", false);

  motion::core::job::JobObjKinCommon kinCommonJO;
  log(L"\nTry run copyOutputs() ...");
  RETURN_TEST_RESULT(m_jobObjKinCommon->copyOutputs(static_cast<job::IJobObject*>(&kinCommonJO)), L"Command should return STS_OK.", job::JobResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjKinCommon::doBwdTrafoDiaTest()
{
  log(L"\n\nTest the diagnoses for the backward trafo joblist ...");
  doInit();

  job::JobDataHandler handler;
  TestCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  test::MockKinObject kinObj;

  job::JobList prepJobList;
  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");

  
  RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjKinCommon::doGoodTest( )", &cmdPtr), L"\nCan't register output");
  InterpolatedLength ipoLength;
  RETURN_TEST_FAILED(InterpolatedLength::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjKinCommon::doGoodTest( )", &ipoLength), L"\nCan't register output");
  KinematicsPos geoOut;
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryPathACS, "TestJobObjKinCommon::doGoodTest( )", &geoOut), L"\nCan't register output");
  FwdTrafoPos fwdPos {};
  RETURN_TEST_FAILED(FwdTrafoPos::registerPublish(&handler, &job::FwdTrafoSectionNameList::g_TCPtoPCS, "TestJobObjKinCommon::doGoodTest( )", &fwdPos), L"\nCan't register output");
  BwdTrafoPos bwdPos {};
  RETURN_TEST_FAILED(BwdTrafoPos::registerPublish(&handler, &job::BwdTrafoSectionNameList::g_MCStoACS, "TestJobObjKinCommon::doGoodTest( )", &bwdPos), L"\nCan't register output");
  IObjPtr objPtr(kinObj.toIObj());
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::doGoodTest( )", &objPtr), L"\nCan't register output");
  KinStartPos cmdStartPosACS {};
  RETURN_TEST_FAILED(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::doGoodTest( )", &cmdStartPosACS), L"\nCan't register output");
  TestGeoRW geoMock;
  IGeometryReadPtr geoIf {&geoMock};
  IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjActivePlane::testInterface()", &geoIf);
  ObjKinCfg iKinCfg(kinObj.getKinCfg());
  RETURN_TEST_FAILED(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::doGoodTest( )", &iKinCfg), L"\nCan't register output");

  RETURN_TEST_FAILED(m_jobObjKinCommon->registerInputs(&handler), L"\nCan't register inputs!");

  log(L"\n\nTest diagnosis in backward transformation joblist: position limit exceeded...");
  cmd.setBwdTrafoResult(job::JobResult::ERR_TRAFO_UNREACHABLE);
  prepJobList.resetJobListExecution();
  auto dia = kinObj.getDiagnosis();
  log(L"\nRunAllJobs of preparation joblist should return ERR_TRAFO_UNREACHABLE ...");
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_TRAFO_UNREACHABLE);
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_BWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);

  log(L"\nTest diagnosis in backward transformation joblist: General error...");
  cmd.setBwdTrafoResult(job::JobResult::ERR_NOK);
  log(L"\nRunAllJobs of preparation joblist should return ERR_NOK)...");
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nRun preparation of second command (should return ERR_NOK)", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_BWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_GENERAL_ERROR);

  return S_OK;
}

HRESULT TestJobObjKinCommon::testSuppressCheckAxisPosLimits()
{
  log(L"\n\n<u>Test suppressCheckAxisPosLimits functionality:</u>");
  doInit();

  test::MockObjManager mockObjMgr;
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&mockObjMgr);
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = { {"X", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true} };
  test::MockKinObject kinObj;
  static_cast<test::MockObjMaster*>(kinObj.getMaster())->setSlaveData(slaveData);
  test::MockAxsObject axsObj1;
  mockObjMgr.addObject("X", &axsObj1);

  job::JobList prepJobList;
  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");

  job::JobDataHandler handler;
  TestCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &cmdPtr), L"\nCan't register output");
  InterpolatedLength ipoLength;
  RETURN_TEST_FAILED(InterpolatedLength::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits( )", &ipoLength), L"\nCan't register output");
  KinematicsPos geoOut;
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryPathACS, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits( )", &geoOut), L"\nCan't register output");
  IObjPtr objPtr(kinObj.toIObj());
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &objPtr), L"\nCan't register output");
  TestGeoRW geoMock;
  IGeometryReadPtr geoIf {&geoMock};
  RETURN_TEST_FAILED(IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &geoIf), L"\nCan't register output");

  ObjKinCfg iKinCfg(kinObj.getKinCfg());
  RETURN_TEST_FAILED(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &iKinCfg), L"\nCan't register output");

  log(L"\nTest WITHOUT suppressCheckAxisPosLimits flag (should fail for exceeding limit)...");
  RETURN_TEST_FAILED(m_jobObjKinCommon->registerOutputs(&handler), L"\nCan't register outputs!");
  RETURN_TEST_FAILED(m_jobObjKinCommon->registerInputs(&handler), L"\nCan't register inputs!");

  auto info = geoMock.getKinPoseInfo();
  info.m_COS = cmd::CoordSys::ACS;
  geoMock.setGeoKinPoseInfo(info);
  cmd::KinPose kinPose {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {1E10, 0.0}}; // exceeding max limit
  geoMock.setGeoKinPoseEnd(kinPose);
  kinPose.m_axes[0] = 0.0;
  geoMock.setGeoKinPoseStart(kinPose);

  prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nShould fail with ERR_NOK!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_LIMITS);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", DETAILED_DIAG_MAX_POS_LIMIT_EXCEEDED);
  kinObj.getDiagnosis()->clear();
  log(L"\nTest WITH suppressCheckAxisPosLimits flag (should pass despite exceeding limit)...");
  doInit();
  job::JobDataHandler handler2;
  RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler2, &job::SectionNameList::g_cmdData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &cmdPtr), L"\nCan't register output");
  RETURN_TEST_FAILED(InterpolatedLength::registerPublish(&handler2, &job::SectionNameList::g_execDynamics, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits( )", &ipoLength), L"\nCan't register output");
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler2, &job::SectionNameList::g_geometryPathACS, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits( )", &geoOut), L"\nCan't register output");
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler2, &job::SectionNameList::g_objData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &objPtr), L"\nCan't register output");
  RETURN_TEST_FAILED(IGeometryReadPtr::registerPublish(&handler2, &job::SectionNameList::g_cmdData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &geoIf), L"\nCan't register output");
  RETURN_TEST_FAILED(ObjKinCfg::registerPublish(&handler2, &job::SectionNameList::g_objData, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", &iKinCfg), L"\nCan't register output");
  RETURN_TEST_FAILED(m_jobObjKinCommon->registerOutputs(&handler2), L"\nCan't register outputs!");
  RETURN_TEST_FAILED(m_jobObjKinCommon->registerInputs(&handler2), L"\nCan't register inputs!");
  SuppressCheckAxisPosLimitsInPrepJD* suppressFlag;
  RETURN_TEST_FAILED(SuppressCheckAxisPosLimitsInPrepJD::registerReadMutable(&handler2, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinCommon::testSuppressCheckAxisPosLimits()", suppressFlag), L"\nCan't register read suppress flag!");
  suppressFlag->set(true);

  job::JobList prepJobList2;
  RETURN_TEST_FAILED(m_jobObjKinCommon->addJobsToJoblist(&prepJobList2, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");

  prepJobList2.resetJobListExecution();
  LOG_TEST_RESULT(prepJobList2.runAllJobs(), L"\nShould succeed with STS_OK!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", 0x0);
  LOG_TEST_RESULT(kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", 0x0);

  mockObjMgr.removeObject("X");

  return S_OK;
}
