///
/// @brief Unit tests for the retrace point manager
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "retrace/job_obj_retrace.h"

#include "test_job_object_retrace.h"
#include "motion/jobs/mockup/mock_cmd.h"
#include "motion/jobs/mockup/mock_cmd_frame.h"
#include "motion/jobs/mockup/mock_job_datahandler.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/core/mockup/mock_kin_object.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobObjectRetrace);
REGISTER_TEST_TO_GROUP(TestJobObjectRetrace, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjectRetrace, AutoTest);

using namespace motion::core;
using namespace motion::core::job;
using namespace motion::core::cmd;

// ---------------------------------------------------------------------------
// Test Implementation
// ---------------------------------------------------------------------------


HRESULT TestJobObjectRetrace::doTest()
{
  HRESULT res = S_OK;

  res |= testMiscAndErrorHandling();
  res |= testAddJobsToJoblist();
  res |= testRegisterInputs();
  res |= testExecutionJob();

  return res;
}

HRESULT TestJobObjectRetrace::testMiscAndErrorHandling()
{
  log(L"\n\n<b><BLUE>------- Test misc and error handling -------</BLUE></b>");
  JobObjRetrace jobObj;

  log(L"\nTry to create a new instance...");
  std::unique_ptr<IAmCreatable> newInstance {jobObj.createNew()};
  RETURN_TEST_RESULT_SET_PTR(newInstance.get(), L"\nExpected valid instance!");
  LOG_TEST_RESULT_STRING(newInstance->getID(), L"\nUnexpected ID of new instance!", jobObj.getID());

  log(L"\nRead object ID...");
  LOG_TEST_RESULT_STRING(jobObj.getID(), L"\nUnexpected ID!", "motion::core::job::JobObjRetrace");

  log(L"\nRead job string...");
  LOG_TEST_RESULT_STRING(jobObj.getJobString(), L"\nUnexpected job string!", "JobObjRetrace()");

  log(L"\nCall addJobsToJoblist() with nullptr...");
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result!", JobResult::ERR_INVALID_POINTER);

  log(L"\nCall registerInputs() with nullptr...");
  LOG_TEST_RESULT(jobObj.registerInputs(nullptr), L"\nUnexpected result!", JobResult::ERR_INVALID_POINTER);

  return S_OK;
}

HRESULT TestJobObjectRetrace::testAddJobsToJoblist()
{
  log(L"\n\n<b><BLUE>------- Test addJobsToJoblist() -------</BLUE></b>");

  JobObjRetrace jobObj;
  test::MockJobList jobList;

  log(L"\nTry to add jobs to execution list (should be empty)...");
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected result!", JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry to add jobs to preparation list with failing addJob()...");
  jobList.setReturnValue(JobResult::ERR_NOK);
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result!", JobResult::ERR_NOK);

  log(L"\nTry to add jobs to preparation list with successful addJob()...");
  jobList.setReturnValue(JobResult::STS_OK);
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result!", JobResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjectRetrace::testRegisterInputs()
{
  log(L"\n\n<b><BLUE>------- Test registerInputs() -------</BLUE></b>");

  JobObjRetrace jobObj;

  test::MockJobDataHandler emptyHandler;
  log(L"\nCall registerInputs() with empty handler...");
  LOG_TEST_RESULT(jobObj.registerInputs(&emptyHandler), L"\nUnexpected result!", JobResult::ERR_DATA_NEVER_WRITTEN);

  test::MockKinData kinData;
  ObjKinData kinDataPtr(&kinData);
  test::MockJobDataHandler noCmdHandler;
  LOG_TEST_RESULT(ObjKinData::registerPublish(&noCmdHandler, &SectionNameList::g_objData, "TestJobObjectRetrace::testRegisterInputs", &kinDataPtr),
                  L"\nFailed to publish kinematics data pointer!", JobResult::STS_OK);

  log(L"\nCall registerInputs() with missing command pointer...");
  LOG_TEST_RESULT(jobObj.registerInputs(&noCmdHandler), L"\nUnexpected result!", JobResult::ERR_DATA_NEVER_WRITTEN);

  test::MockCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  test::MockJobDataHandler validHandler;
  LOG_TEST_RESULT(ObjKinData::registerPublish(&validHandler, &SectionNameList::g_objData, "TestJobObjectRetrace::testRegisterInputs", &kinDataPtr),
                  L"\nFailed to publish kinematics data pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(ICmdPtr::registerPublish(&validHandler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testRegisterInputs", &cmdPtr),
                  L"\nFailed to publish command pointer!", JobResult::STS_OK);

  log(L"\nCall registerInputs() with required data only (geometry optional)...");
  LOG_TEST_RESULT(jobObj.registerInputs(&validHandler), L"\nUnexpected result!", JobResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjectRetrace::testExecutionJob()
{
  log(L"\n\n<b><BLUE>------- Test execution of registered preparation job -------</BLUE></b>");

  test::MockKinData kinData;
  ObjKinData kinDataPtr(&kinData);
  test::MockCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  auto& pointMgr = kinData.getRetraceData().getPointMgr();

  log(L"\nRun preparation job without optional geometry input...");
  {
    JobObjRetrace jobObj;
    test::MockJobDataHandler handler;
    LOG_TEST_RESULT(ObjKinData::registerPublish(&handler, &SectionNameList::g_objData, "TestJobObjectRetrace::testExecutionJob", &kinDataPtr),
                    L"\nFailed to publish kinematics data pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(ICmdPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &cmdPtr),
                    L"\nFailed to publish command pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"\nUnexpected result for registerInputs()!", JobResult::STS_OK);

    test::MockJobListRun prepList;
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&prepList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result for addJobsToJoblist()!", JobResult::STS_OK);
    LOG_TEST_RESULT(prepList.runAllJobs(), L"\nUnexpected result while running preparation job!", JobResult::STS_OK);
    LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected number of stored points!", 0); // no point stored, because no geometry interface was provided
    pointMgr.clear();
  }

  log(L"\nRun preparation job with optional geometry input...");
  {
    JobObjRetrace jobObj;
    GeometryMockup geo;
    IGeometryReadPtr geoIf(&geo);
    test::MockJobDataHandler handler;
    LOG_TEST_RESULT(ObjKinData::registerPublish(&handler, &SectionNameList::g_objData, "TestJobObjectRetrace::testExecutionJob", &kinDataPtr),
                    L"\nFailed to publish kinematics data pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(ICmdPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &cmdPtr),
                    L"\nFailed to publish command pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(IGeometryReadPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &geoIf),
                    L"\nFailed to publish geometry pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"\nUnexpected result for registerInputs()!", JobResult::STS_OK);

    test::MockJobListRun prepList;
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&prepList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result for addJobsToJoblist()!", JobResult::STS_OK);
    LOG_TEST_RESULT(prepList.runAllJobs(), L"\nUnexpected result while running preparation job!", JobResult::STS_OK);
    LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected number of stored points!", 1); // only one point stored, because start and end are the same
    pointMgr.clear();
  }

  log(L"\nRun preparation job with optional geometry input and different start and end poses...");
  {
    JobObjRetrace jobObj;
    GeometryMockup geo;
    IGeometryReadPtr geoIf(&geo);
    test::MockJobDataHandler handler;
    LOG_TEST_RESULT(ObjKinData::registerPublish(&handler, &SectionNameList::g_objData, "TestJobObjectRetrace::testExecutionJob", &kinDataPtr),
                    L"\nFailed to publish kinematics data pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(ICmdPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &cmdPtr),
                    L"\nFailed to publish command pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(IGeometryReadPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &geoIf),
                    L"\nFailed to publish geometry pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"\nUnexpected result for registerInputs()!", JobResult::STS_OK);

    geo.m_kinPoseStart.m_pose.m_pos = {1.0, 2.0, 3.0};
    geo.m_kinPoseEnd.m_pose.m_pos = {4.0, 5.0, 6.0};
    test::MockJobListRun prepList;
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&prepList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result for addJobsToJoblist()!", JobResult::STS_OK);
    LOG_TEST_RESULT(prepList.runAllJobs(), L"\nUnexpected result while running preparation job!", JobResult::STS_OK);
    LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected number of stored points!", 2); // start and end pose stored
    pointMgr.clear();
  }

  log(L"\nRun preparation job with optional geometry input, but reading the start position fails...");
  {
    JobObjRetrace jobObj;
    GeometryMockup geo;
    IGeometryReadPtr geoIf(&geo);
    test::MockJobDataHandler handler;
    LOG_TEST_RESULT(ObjKinData::registerPublish(&handler, &SectionNameList::g_objData, "TestJobObjectRetrace::testExecutionJob", &kinDataPtr),
                    L"\nFailed to publish kinematics data pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(ICmdPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &cmdPtr),
                    L"\nFailed to publish command pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(IGeometryReadPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &geoIf),
                    L"\nFailed to publish geometry pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"\nUnexpected result for registerInputs()!", JobResult::STS_OK);

    geo.m_jobResultStart = JobResult::ERR_NOK;
    test::MockJobListRun prepList;
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&prepList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result for addJobsToJoblist()!", JobResult::STS_OK);
    LOG_TEST_RESULT(prepList.runAllJobs(), L"\nUnexpected result while running preparation job!", JobResult::ERR_NOK);
    LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected number of stored points!", 0); // no points stored because of error
    pointMgr.clear();
  }

  log(L"\nRun preparation job with optional geometry input, but reading the end position fails...");
  {
    JobObjRetrace jobObj;
    GeometryMockup geo;
    IGeometryReadPtr geoIf(&geo);
    test::MockJobDataHandler handler;
    LOG_TEST_RESULT(ObjKinData::registerPublish(&handler, &SectionNameList::g_objData, "TestJobObjectRetrace::testExecutionJob", &kinDataPtr),
                    L"\nFailed to publish kinematics data pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(ICmdPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &cmdPtr),
                    L"\nFailed to publish command pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(IGeometryReadPtr::registerPublish(&handler, &SectionNameList::g_cmdData, "TestJobObjectRetrace::testExecutionJob", &geoIf),
                    L"\nFailed to publish geometry pointer!", JobResult::STS_OK);
    LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"\nUnexpected result for registerInputs()!", JobResult::STS_OK);

    geo.m_jobResultEnd = JobResult::ERR_NOK;
    test::MockJobListRun prepList;
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&prepList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result for addJobsToJoblist()!", JobResult::STS_OK);
    LOG_TEST_RESULT(prepList.runAllJobs(), L"\nUnexpected result while running preparation job!", JobResult::ERR_NOK);
    LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected number of stored points!", 1); // only one point (start) stored because of error
    pointMgr.clear();
  }

  return S_OK;
}

