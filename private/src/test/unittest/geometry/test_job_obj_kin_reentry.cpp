///
/// @brief Unit tests for JobObjKinReEntry
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "test_job_obj_kin_reentry.h"
#include "geometry/job_obj_kin_reentry.h"
#include "motion/jobs/defines/job_section_defs.h"

#include "motion/base/interface/i_obj_factory.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "motion/math/obj_register.h"
#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

REGISTER_TEST(TestJobObjKinReEntry);
REGISTER_TEST_TO_GROUP(TestJobObjKinReEntry, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinReEntry, AutoTest);

using namespace motion::core;

// ---------------------------------------------------------------------------
// Test Implementation
// ---------------------------------------------------------------------------

HRESULT TestJobObjKinReEntry::doInit()
{
  m_objFactory.reset(motion::core::getObjFactory());
  motion::jobs::ObjRegister::registerAllObj(m_objFactory.get());

  IAmCreatable* newObj;

  delete m_list;
  m_objFactory->createObj("motion::core::JobList", ObjFactoryType::JOB_LIST, newObj);
  m_list = static_cast<motion::core::job::IJobList*>(newObj);

  delete m_handler;
  m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
  m_handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

  // Register common publish data
  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjKinReEntry::doInit", &m_objPtr);
  ICmdPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinReEntry::doInit", &m_cmdPtr);
  cmd::kin::KinCmdReentryData::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinReEntry::doInit", &m_cmdData);
  ObjKinData::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjKinReEntry::doInit", &m_kinData);
  ObjKinCfg::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjKinReEntry::doInit", &m_kinCfg);
  IGeometryReadWritePtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinReEntry::doInit", &m_iGeoIfPtr);
  motion::core::cmd::DynamicLimits::registerPublishMutable(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinReEntry::doInit", m_cmdDynamicLimits);

  // Initialize test data
  m_kinData.set(m_kinObj.getData());
  m_kinCfg.set(m_kinObj.getKinCfg());
  m_iGeoIfPtr.set(&m_mockGeometry);
  m_cmdData.getRef().m_approachPointSelection = motion::core::cmd::ReEntryApproach::START_POINT;

  return S_OK;
}

HRESULT TestJobObjKinReEntry::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjKinReEntry::doTest()
{
  HRESULT res = S_OK;

  // create an object factory 
  std::unique_ptr<motion::core::IObjFactory> objFactory;
  objFactory.reset(motion::core::getObjFactory());
  motion::math::ObjRegister::registerAllObj(objFactory.get());
  motion::jobs::ExtDepMgr::getInstance()->setObjFactory(objFactory.get());

  log(L"\n<BLUE><b>------- JobObject JobObjKinReEntry Test -------</b></BLUE>\n");

  res |= testRegisterFails();
  res |= simpleTest();
  res |= testAddJobsToJoblist();
  res |= testDetermineTargetPos();
  res |= testPrepareReEntry();
  res |= testPrepareTargetPosThreadStates();
  res |= testTakeOverLimits();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjKinReEntry::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjKinReEntry reEntry;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(reEntry.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(reEntry.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable* newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    log(L"\nTry run registerInputs() without any input published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(reEntry.registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    motion::core::IObjPtr iObjPtr;
    RETURN_TEST_FAILED(IObjPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjKinReEntry", &iObjPtr), L"\nCan't register output IObjPtr");
    log(L"\nTry run registerInputs() with IObjPtr published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(reEntry.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    delete handler;
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjKinReEntry::simpleTest()
{
  log(L"\n\n<u>Simple test for basic methods:</u>");

  job::JobObjKinReEntry reEntry;

  log(L"\nTry run createNew()...");
  auto dummy = reEntry.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = reEntry.getID();
  if (strcmp(id, "motion::core::job::JobObjKinReEntry") != 0)
  {
    error(L"getID() returned wrong ID for JobObjKinReEntry, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = reEntry.getJobString();
  if (jobStr.compare("JobObjKinReEntry()") != 0)
  {
    error(L"getJobString() returned wrong string for JobObjKinReEntry, received: %ls", test::StringHelper::utf8ToWide(jobStr.c_str()).c_str());
    return E_FAIL;
  }

  log(L"\nTry run copyToInsertCmd()...");
  LOG_TEST_RESULT(reEntry.copyToInsertCmd(), L"Command should return false", false);

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjKinReEntry::testAddJobsToJoblist()
{
  log(L"\n\n<u>Test addJobsToJoblist method:</u>");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjKinReEntry reEntry;

  log(L"\nTry run addJobsToJoblist() for JOB_JOBLISTTYPE_PREPARATION (should return STS_OK)...");
  LOG_TEST_RESULT(reEntry.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for unused joblist type (should return STS_OK)...");
  LOG_TEST_RESULT(reEntry.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(reEntry.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjKinReEntry::testDetermineTargetPos()
{
  log(L"\n\n<u>Test determineTargetPos method:</u>");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjKinReEntry reEntry;
  LOG_TEST_RESULT(reEntry.registerInputs(m_handler), L"registerInputs should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(reEntry.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"addJobsToJoblist should return STS_OK.", job::JobResult::STS_OK);

  // Setup test data using the MockKinObject's reentry data
  auto& reEntryData = m_kinObj.getData()->getReEntryData();

  motion::core::cmd::KinPose startPose;
  startPose.m_pose.m_pos.x() = 100.0;
  startPose.m_pose.m_pos.y() = 200.0;
  startPose.m_pose.m_pos.z() = 300.0;

  motion::core::cmd::KinPose breakPose;
  breakPose.m_pose.m_pos.x() = 150.0;
  breakPose.m_pose.m_pos.y() = 250.0;
  breakPose.m_pose.m_pos.z() = 350.0;

  auto endPose = startPose;

  reEntryData.getReEntryTargetKinPosePCSRef() = endPose;
  reEntryData.getInterruptedKinPosePCSRef() = startPose;
  reEntryData.setReEntryDataValid(true);
  static_cast<test::MockKinReEntryData&>(reEntryData).setThreadState(data::IKinReEntryData::ThreadState::DONE);
  log(L"\nVerify mock geometry interface is ready...");
  LOG_TEST_RESULT_SET_PTR(m_iGeoIfPtr.get(), L"Geometry interface should be set");

  const struct testCase_t
  {
    motion::core::cmd::ReEntryApproach approach;
    motion::core::cmd::KinPose ExpectedPose;
    job::JobResult m_expRes;
  } testCases[] = { //                     approach                pose (x,y,z), orientation (w,x,y,z)  expected result
    {motion::core::cmd::ReEntryApproach::USE_CONFIGURATION_VALUE, startPose,                           job::JobResult::STS_OK},
    {motion::core::cmd::ReEntryApproach::START_POINT,             startPose,                           job::JobResult::STS_OK},
    {motion::core::cmd::ReEntryApproach::INTERRUPTED_POINT,       startPose,                           job::JobResult::STS_OK},
    {motion::core::cmd::ReEntryApproach::END_POINT,               endPose,                             job::JobResult::STS_OK},
    {static_cast<motion::core::cmd::ReEntryApproach>(1000),       startPose,                           job::JobResult::ERR_NOK},
  };


  m_list->resetJobListExecution();
  log(L"\n  run the background calculation");
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_PRE_WAIT_ACTIVE);

  for (const auto& testCase : testCases)
  {
    log(L"\nTest determineTargetPos with approach point: %ls...", test::StringHelper::utf8ToWide(motion::core::cmd::reEntryApproachToString(testCase.approach)).c_str());
    m_cmdData.getRef().m_approachPointSelection = testCase.approach;
    // run the jobs
    m_list->resetJobListExecution();
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_expRes);
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");

    // compare Pose for valid expected result
    motion::core::cmd::KinPose determinedPose;
    m_iGeoIfPtr.get()->getGeoKinPoseEnd(determinedPose);
    if (determinedPose.m_pose.m_pos == testCase.ExpectedPose.m_pose.m_pos ||
        testCase.m_expRes != job::JobResult::STS_OK )
    {
      log(L"success");
    }
    else
    {
      error(L"  determined target pose does NOT match expected pose for approach point: %ls", test::StringHelper::utf8ToWide(motion::core::cmd::reEntryApproachToString(testCase.approach)).c_str());
      error(L"  Expected Pose: x=%.2f, y=%.2f, z=%.2f", testCase.ExpectedPose.m_pose.m_pos.x(), testCase.ExpectedPose.m_pose.m_pos.y(), testCase.ExpectedPose.m_pose.m_pos.z());
      error(L"  Determined Pose: x=%.2f, y=%.2f, z=%.2f", determinedPose.m_pose.m_pos.x(), determinedPose.m_pose.m_pos.y(), determinedPose.m_pose.m_pos.z());
      return E_FAIL;
    }
  }

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjKinReEntry::testTakeOverLimits()
{
  log(L"\n\n<u>Test take over dynamic limits method:</u>");

  test::MockCmdKin restartCmd;
  test::MockJobDataHandler dataHandler;
  motion::core::cmd::DynamicLimits dynamicLimits;
  dynamicLimits.set({1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0});

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjKinReEntry reEntry;
  LOG_TEST_RESULT(reEntry.registerInputs(m_handler), L"registerInputs should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(reEntry.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"addJobsToJoblist should return STS_OK.", job::JobResult::STS_OK);

  auto jobDataHandler = restartCmd.getJobDataHandler();
  motion::core::cmd::DynamicLimits::registerPublish(jobDataHandler, &motion::core::job::SectionNameList::g_cmdData, "TestJobObjKinReEntry", &dynamicLimits);
  // Setup test data using the MockKinObject's reentry data
  auto& reEntryData = m_kinObj.getData()->getReEntryData();


  m_list->resetJobListExecution();
  log(L"\n  run the background calculation");
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_PRE_WAIT_ACTIVE);
  m_cmdData.getRef().m_approachPointSelection = motion::core::cmd::ReEntryApproach::START_POINT;
  // run the jobs
  m_list->resetJobListExecution();
  reEntryData.setRestartCommandStorage(nullptr);
  log(L"\n  run the jobs without restart command (internal warning)...");
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

  log(L"\n  run the jobs without restart command (expect success)...");
  reEntryData.setRestartCommandStorage(&restartCmd);
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

  if (m_cmdDynamicLimits.get().m_vel != dynamicLimits.get().m_vel ||
      m_cmdDynamicLimits.get().m_acc != dynamicLimits.get().m_acc ||
      m_cmdDynamicLimits.get().m_dec != dynamicLimits.get().m_dec
      )
  {
    error(L"Expected restart cmd limits not found: reent vel(%f) acc(%f) dec(%f) != restart vel(%f) acc(%f) dec(%f)!",
          m_cmdDynamicLimits.get().m_vel,
          m_cmdDynamicLimits.get().m_acc,
          m_cmdDynamicLimits.get().m_dec,
          dynamicLimits.get().m_vel,
          dynamicLimits.get().m_acc,
          dynamicLimits.get().m_dec );
    return E_FAIL;
  }

  reEntryData.setRestartCommandStorage(nullptr);

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjKinReEntry::testPrepareReEntry()
{
  log(L"\n\n<u>Test prepareReEntry method:</u>");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjKinReEntry reEntry;

  log(L"\nSetup job object...");
  LOG_TEST_RESULT(reEntry.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"addJobsToJoblist should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(reEntry.registerInputs(m_handler), L"registerInputs should return STS_OK.", job::JobResult::STS_OK);

  // Access the MockKinReEntryData through the MockKinObject
  auto& reEntryData = m_kinObj.getData()->getReEntryData();

  log(L"\nTest prepareReEntry without valid re-entry data...");
  reEntryData.setReEntryDataValid(false);
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"Should fail without valid re-entry data", job::JobResult::ERR_NOK);

  log(L"\nTest prepareReEntry with valid re-entry data (first call)...");
  reEntryData.setReEntryDataValid(true);
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"Should return with PRE_WAIT when re-entry completes", job::JobResult::STS_PRE_WAIT_ACTIVE);

  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"Should succeed when re-entry completes", job::JobResult::STS_OK);

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjKinReEntry::testPrepareTargetPosThreadStates()
{
  log(L"\n\n<u>Test prepareTargetPos thread state handling:</u>");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjKinReEntry reEntry;
  LOG_TEST_RESULT(reEntry.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"addJobsToJoblist should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(reEntry.registerInputs(m_handler), L"registerInputs should return STS_OK.", job::JobResult::STS_OK);

  auto& reEntryData = m_kinObj.getData()->getReEntryData();
  auto& mockReEntryData = static_cast<test::MockKinReEntryData&>(reEntryData);

  reEntryData.setReEntryDataValid(true);
  mockReEntryData.setThreadState(data::IKinReEntryData::ThreadState::IDLE);

  log(L"\nFirst run should request re-entry recreation and wait...");
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"First run should return STS_PRE_WAIT_ACTIVE.", job::JobResult::STS_PRE_WAIT_ACTIVE);

  log(L"\nThread RUNNING should keep waiting...");
  mockReEntryData.setThreadState(data::IKinReEntryData::ThreadState::RUNNING);
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"RUNNING state should return STS_PRE_WAIT_ACTIVE.", job::JobResult::STS_PRE_WAIT_ACTIVE);

  log(L"\nThread FAILED should return error...");
  mockReEntryData.setThreadState(data::IKinReEntryData::ThreadState::FAILED);
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"FAILED state should return ERR_NOK.", job::JobResult::ERR_NOK);

  log(L"\nThread DONE should continue and return success...");
  mockReEntryData.setThreadState(data::IKinReEntryData::ThreadState::DONE);
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"DONE state should return STS_OK.", job::JobResult::STS_OK);

  log(L"\ndone!\n");

  return S_OK;
}
