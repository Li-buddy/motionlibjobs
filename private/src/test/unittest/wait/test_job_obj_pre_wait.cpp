// ---------------------------------------------------------------------------
//
//! @file       job_obj_pre_wait.cpp
//!
//! @author     DC-AE/ENG6
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines test for the pre-wait
//! object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "stdafx.h"
#include "test_job_obj_pre_wait.h"

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/jobs/mockup/mock_cmd_frame.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "motion/core/mockup/mock_object.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core;


// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------
REGISTER_TEST(TestJobObjPreWait);
REGISTER_TEST_TO_GROUP(TestJobObjPreWait, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjPreWait, AutoTest);


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------
HRESULT TestJobObjPreWait::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjPreWait Test -------</b></BLUE>");

  res |= testRegisterFails();
  res |= simpleTest();
  res |= checkWaitActiveTest();

  log(L"\n\ndone!");

  return res;
}

HRESULT TestJobObjPreWait::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjPreWait jobObjWait;
  job::JobList jobList;
  test::MockJobList joblist;

  log(L"\n\n<u>Register Job Test:</u>");

  log(L"\nTry run addJobsToJoblist() for joblist type preparation ...");
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"joblist should be added to preparation section.", job::JobResult::STS_OK);

  log(L"\n\n<u>Test some error handling:</u>");
  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION),    L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO),     L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY),     L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(jobObjWait.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO),     L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  {
    // register inputs test cases
    job::JobDataHandler handler;

    log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
    LOG_TEST_RESULT(jobObjWait.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

    log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(jobObjWait.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    IObjPtr iObjPtr;
    RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjPreWait (not really written)", &iObjPtr), L"\nCan't register output IObjPtr");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(jobObjWait.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    ICmdPtr cmdPtr;
    RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjPreWait (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr");
    log(L"\nTry run registerInputs() with all outputs defined (should return STS_OK)...");
    LOG_TEST_RESULT(jobObjWait.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  return res;
}

HRESULT TestJobObjPreWait::simpleTest()
{
  log(L"\n\n<u>Simple test:</u>");

  job::JobObjPreWait jobObjWait;

  log(L"\nTry run createNew()...");
  auto dummy = jobObjWait.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = jobObjWait.getID();
  LOG_TEST_RESULT_STRING(id, L"get an error job object ID", "motion::core::job::JobObjPreWait");

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(jobObjWait.copyToInsertCmd(), L"Command should return false", false);

  log(L"\nTry to get preparation trigger function when it is not set...");
  RETURN_TEST_RESULT((motion::jobs::ExtDepMgr::getInstance()->getPreparationTrigger() == nullptr) , L"Expect nullptr as trigger func", true);

  return S_OK;
}

HRESULT TestJobObjPreWait::checkWaitActiveTest()
{
  HRESULT res = S_OK;
  job::JobObjPreWait jobObjWait;
  job::JobDataHandler handler;
  job::JobList testJobList;

  // create some mockup command and frame
  test::MockCmdAxs cmdCurr(cmd::axs::AxsCmdType::AXS_CMD_DUMMY);  // current command
  test::MockCmdAxs cmdNext(cmd::axs::AxsCmdType::AXS_CMD_DUMMY);  // old command
  test::MockCmdFrame frameCurr(&cmdCurr); // currnt frame
  test::MockCmdFrame frameNext(&cmdNext); // old frame

  ICmdPtr cmdPtr;
  test::MockObject mockObj;
  IObjPtr objPtr;

  // add job object to joblist
  jobObjWait.addJobsToJoblist(&testJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION);

  // create mockup data to JobDataHandler
  RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjPreWait (not really written)", &objPtr), L"\nCan't register output IObjPtr");
  RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjPreWait (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr");
  RETURN_TEST_FAILED(jobObjWait.registerInputs(&handler), L"\nCan't register input to the job.");
  cmdPtr.set(&cmdCurr); // set to current command
  mockObj.setActiveCommand(&frameCurr); // set current command as active command
  objPtr.set(&mockObj); // set motion objext

  log(L"\n\n<u>chectWaitActive test:</u>");

  log(L"\nTry run clearAndCheckWaitActive while previous command <BLUE><b>not exist</BLUE></b> and active command <BLUE><b>NOT DONE</BLUE></b> (should return STS_PRE_WAIT_ACTIVE)...");
  frameCurr.setCmdState(cmd::CmdState::CMD_STATE_ACTIVE);
  testJobList.resetJobListExecution(); // execute from start section
  LOG_TEST_RESULT(testJobList.runAllJobs(), L"Command should return STS_PRE_WAIT_ACTIVE.", job::JobResult::STS_PRE_WAIT_ACTIVE);

  log(L"\nSet preparation trigger function...");
  motion::jobs::ExtDepMgr::getInstance()->setPreparationTrigger([self = this]() { return self->testPrepTriggerFunc(); });
  m_prepTriggerCnt = 0; //Reset trigger counter
  log(L"\nTry run clearAndCheckWaitActive while previous command <BLUE><b>not exist</BLUE></b> and active command has <BLUE><b>DONE</BLUE></b> (should return STS_OK)...");
  frameCurr.setCmdState(cmd::CmdState::CMD_STATE_DONE);
  testJobList.resetJobListExecution();
  LOG_TEST_RESULT(testJobList.runAllJobs(), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(m_prepTriggerCnt, L"Unexpected value for m_prepTriggerCnt", 1); //Check Trigger count
  log(L"\nReset preparation trigger function...");
  motion::jobs::ExtDepMgr::getInstance()->setPreparationTrigger(nullptr);
  log(L"\nCheck that preparation trigger function is not set...");
  RETURN_TEST_RESULT((motion::jobs::ExtDepMgr::getInstance()->getPreparationTrigger() == nullptr), L"Expect nullptr as trigger func", true);

  log(L"\nTry run clearAndCheckWaitActive while previous command <BLUE><b>exist</BLUE></b> and previous command has <BLUE><b>NOT DONE</BLUE></b> (should return STS_PRE_WAIT_ACTIVE)...");
  frameCurr.setOlder(&frameNext);
  frameNext.setCmdState(cmd::CmdState::CMD_STATE_ACTIVE);
  testJobList.resetJobListExecution();
  LOG_TEST_RESULT(testJobList.runAllJobs(), L"Command should return STS_PRE_WAIT_ACTIVE.", job::JobResult::STS_PRE_WAIT_ACTIVE);

  log(L"\nTry run clearAndCheckWaitActive while the cmdStreaming of the kinObj is set (should return ER_NOK)...");
  test::MockKinObject kinObj;
  objPtr.set(&kinObj); // set motion objext
  frameCurr.setOlder(&frameNext);
  frameNext.setCmdState(cmd::CmdState::CMD_STATE_ACTIVE);
  frameCurr.setCmdFrameFlag(motion::core::cmd::CmdFrameFlags::WAIT_ACTIVE, false);
  kinObj.getData()->setCmdStreaming(true);
  testJobList.resetJobListExecution();
  LOG_TEST_RESULT(testJobList.runAllJobs(), L"Command should return STS_PRE_WAIT_ACTIVE.", job::JobResult::STS_PRE_WAIT_ACTIVE);

  log(L"\nTry run clearAndCheckWaitActive while previous command <BLUE><b>exist</BLUE></b> and previous command has <BLUE><b>NOT DONE</BLUE></b> (should return STS_OK)...");
  m_prepTriggerCnt = 0; //Reset trigger counter
  frameNext.setCmdState(cmd::CmdState::CMD_STATE_DONE);
  testJobList.resetJobListExecution();
  LOG_TEST_RESULT(testJobList.runAllJobs(), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(m_prepTriggerCnt, L"Unexpected value for m_prepTriggerCnt", 0); //Check Trigger count. Trigger function isn't set so Trigger count should not increased

  return res;
}

void TestJobObjPreWait::testPrepTriggerFunc()
{
  m_prepTriggerCnt++;
}
