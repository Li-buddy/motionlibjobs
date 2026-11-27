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

#include "retrace/job_obj_retrace_generated.h"

#include "test_job_object_retrace_generated.h"
#include "motion/jobs/mockup/mock_cmd.h"
#include "motion/jobs/mockup/mock_cmd_frame.h"
#include "motion/jobs/mockup/mock_geometry_read_write.h"
#include "motion/jobs/mockup/mock_job_datahandler.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/core/mockup/mock_object.h"
#include "motion/core/mockup/mock_kin_object.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobObjectRetraceGenerated);
REGISTER_TEST_TO_GROUP(TestJobObjectRetraceGenerated, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjectRetraceGenerated, AutoTest);

using namespace motion::core;
using namespace motion::core::job;
using namespace motion::core::cmd;

// ---------------------------------------------------------------------------
// Test Implementation
// ---------------------------------------------------------------------------


HRESULT TestJobObjectRetraceGenerated::doTest()
{
  HRESULT res = S_OK;

  res |= testMiscAndErrorHandling();
  res |= testJobDataAndAddJobs();
  res |= testRegisterOutputs();
  res |= testRegisterInputsAndExecution();
  res |= testCheckInterpolationErrorPath();
  res |= testDiagnosisGeneration();

  return res;
}

HRESULT TestJobObjectRetraceGenerated::testMiscAndErrorHandling()
{
  log(L"\n\n<b><BLUE>------- Test misc and error handling -------</BLUE></b>");
  JobObjRetraceGenerated jobObj;

  log(L"\nTry to create a new instance...");
  std::unique_ptr<IAmCreatable> newInstance {jobObj.createNew()};
  RETURN_TEST_RESULT_SET_PTR(newInstance.get(), L"\nExpected valid instance!");
  LOG_TEST_RESULT_STRING(newInstance->getID(), L"\nUnexpected ID of new instance!", jobObj.getID());

  log(L"\nRead object ID...");
  LOG_TEST_RESULT_STRING(jobObj.getID(), L"\nUnexpected ID!", "motion::core::job::JobObjRetraceGenerated");

  log(L"\nRead default job string...");
  LOG_TEST_RESULT_STRING(jobObj.getJobString(), L"\nUnexpected default job string!", "JobObjRetraceGenerated(0/0)");

  log(L"\nCall addJobsToJoblist() with nullptr...");
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected result!", JobResult::ERR_INVALID_POINTER);

  log(L"\nCall registerInputs() with nullptr...");
  LOG_TEST_RESULT(jobObj.registerInputs(nullptr), L"\nUnexpected result!", JobResult::ERR_INVALID_POINTER);

  log(L"\nCall registerOutputs() with nullptr...");
  LOG_TEST_RESULT(jobObj.registerOutputs(nullptr), L"\nUnexpected result!", JobResult::ERR_INVALID_POINTER);

  log(L"\nCall setJobData() with nullptr...");
  LOG_TEST_RESULT(jobObj.setJobData(nullptr), L"\nUnexpected result!", JobResult::ERR_INVALID_PARAMETER);

  log(L"\nCall setJobData() with invalid container type...");
  OptRadialAccLimitData invalidData;
  LOG_TEST_RESULT(jobObj.setJobData(&invalidData), L"\nUnexpected result!", JobResult::ERR_INVALID_PARAMETER);

  return S_OK;
}

HRESULT TestJobObjectRetraceGenerated::testJobDataAndAddJobs()
{
  log(L"\n\n<b><BLUE>------- Test set/get job data and addJobsToJoblist() -------</BLUE></b>");
  JobObjRetraceGenerated jobObj;

  OptionRetraceGeneratedT optData {};
  optData.m_retracePointIndex = {17, 18};
  optData.m_isEndOfPoints = false;
  OptRetraceGeneratedData data;
  data.set(optData);

  log(L"\nSet job data without end-of-points marker...");
  LOG_TEST_RESULT(jobObj.setJobData(&data), L"\nUnexpected result while setting job data!", JobResult::STS_OK);

  log(L"\nRead job data back...");
  auto readContainer = jobObj.getJobData();
  RETURN_TEST_RESULT_SET_PTR(readContainer, L"\nExpected valid data pointer!");
  auto readParam = OptRetraceGeneratedData::safeCast(readContainer);
  RETURN_TEST_RESULT_SET_PTR(readParam, L"\nExpected valid retrace data pointer!");
  LOG_TEST_RESULT(readParam->get().m_retracePointIndex.first, L"\nUnexpected retrace point index!", static_cast<std::uint64_t>(17));
  LOG_TEST_RESULT(readParam->get().m_retracePointIndex.second, L"\nUnexpected retrace point index!", static_cast<std::uint64_t>(18));
  LOG_TEST_RESULT(readParam->get().m_isEndOfPoints, L"\nUnexpected end-of-points marker!", false);
  LOG_TEST_RESULT_STRING(jobObj.getJobString(), L"\nUnexpected job string!", "JobObjRetraceGenerated(17/18)");

  test::MockJobList addJobList;
  log(L"\nTry to add jobs while end-of-points marker is false...");
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(&addJobList, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected result!", JobResult::ERR_JOBLIST_IS_EMPTY);

  optData.m_retracePointIndex = {42, 43};
  optData.m_isEndOfPoints = true;
  data.set(optData);
  LOG_TEST_RESULT(jobObj.setJobData(&data), L"\nUnexpected result while setting end-of-points data!", JobResult::STS_OK);
  LOG_TEST_RESULT_STRING(jobObj.getJobString(), L"\nUnexpected job string!", "JobObjRetraceGenerated(42/43, End)");
  log(L"\nTry to add jobs to a non-execution joblist...");
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(&addJobList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result!", JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry to add jobs to execution joblist with failing addJob()...");
  addJobList.setReturnValue(JobResult::ERR_NOK);
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(&addJobList, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected result!", JobResult::ERR_NOK);

  return S_OK;
}

HRESULT TestJobObjectRetraceGenerated::testRegisterOutputs()
{
  log(L"\n\n<b><BLUE>------- Test registerOutputs() -------</BLUE></b>");

  JobObjRetraceGenerated jobObj;
  OptionRetraceGeneratedT optData {};
  optData.m_retracePointIndex = {42, 43};
  optData.m_isEndOfPoints = true;
  OptRetraceGeneratedData data;
  data.set(optData);
  LOG_TEST_RESULT(jobObj.setJobData(&data), L"\nUnexpected result while setting job data!", JobResult::STS_OK);

  test::MockJobDataHandler outputHandler;
  LOG_TEST_RESULT(jobObj.registerOutputs(&outputHandler), L"\nUnexpected result for registerOutputs()!", JobResult::STS_OK);

  const RetracePointIdx* retracePointIdx {};
  LOG_TEST_RESULT(RetracePointIdx::registerRead(&outputHandler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT,
                                                "TestJobObjectRetraceGenerated::testRegisterOutputs", retracePointIdx),
                  L"\nUnexpected result for reading published retrace index!", JobResult::STS_OK);
  RETURN_TEST_RESULT_SET_PTR(retracePointIdx, L"\nExpected valid retrace point index pointer!");
  LOG_TEST_RESULT(retracePointIdx->get().first, L"\nUnexpected published retrace point index!", static_cast<std::uint64_t>(42));
  LOG_TEST_RESULT(retracePointIdx->get().second, L"\nUnexpected published retrace point index!", static_cast<std::uint64_t>(43));

  log(L"\nTry to register outputs a second time (expect double write)...");
  LOG_TEST_RESULT(jobObj.registerOutputs(&outputHandler), L"\nUnexpected result!", JobResult::ERR_DATA_DOUBLE_WRITE);

  return S_OK;
}

HRESULT TestJobObjectRetraceGenerated::testRegisterInputsAndExecution()
{
  log(L"\n\n<b><BLUE>------- Test registerInputs() and execution job -------</BLUE></b>");

  OptionRetraceGeneratedT optData {};
  optData.m_retracePointIndex = {42, 43};
  optData.m_isEndOfPoints = true;
  OptRetraceGeneratedData data(optData);

  JobObjRetraceGenerated jobObjInput;
  LOG_TEST_RESULT(jobObjInput.setJobData(&data), L"\nUnexpected result while setting job data!", JobResult::STS_OK);

  test::MockJobDataHandler inputHandlerEmpty;
  log(L"\nCall registerInputs() with empty handler...");
  LOG_TEST_RESULT(jobObjInput.registerInputs(&inputHandlerEmpty), L"\nUnexpected result!", JobResult::ERR_DATA_NEVER_WRITTEN);

  test::MockObject obj;
  IObjPtr objPtr(&obj);
  test::MockJobDataHandler inputHandlerNoCmd;
  LOG_TEST_RESULT(IObjPtr::registerPublish(&inputHandlerNoCmd, &SectionNameList::g_objData, "TestJobObjectRetraceGenerated::testRegisterInputsAndExecution", &objPtr),
                  L"\nFailed to publish object pointer!", JobResult::STS_OK);
  log(L"\nCall registerInputs() with missing command pointer...");
  LOG_TEST_RESULT(jobObjInput.registerInputs(&inputHandlerNoCmd), L"\nUnexpected result!", JobResult::ERR_DATA_NEVER_WRITTEN);

  test::MockCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  test::MockKinData kinData;
  ObjKinData objKinData(&kinData);
  test::MockJobDataHandler inputHandlerNoGeo;
  LOG_TEST_RESULT(IObjPtr::registerPublish(&inputHandlerNoGeo, &SectionNameList::g_objData, "TestJobObjectRetraceGenerated::testRegisterInputsAndExecution", &objPtr),
                  L"\nFailed to publish object pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(ICmdPtr::registerPublish(&inputHandlerNoGeo, &SectionNameList::g_cmdData, "TestJobObjectRetraceGenerated::testRegisterInputsAndExecution", &cmdPtr),
                  L"\nFailed to publish command pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(ObjKinData::registerPublish(&inputHandlerNoGeo, &SectionNameList::g_objData, "TestJobObjectRetraceGenerated::testRegisterInputsAndExecution", &objKinData),
                  L"\nFailed to publish command pointer!", JobResult::STS_OK);

  log(L"\nCall registerInputs() without optional geometry and interpolated-length data...");
  LOG_TEST_RESULT(jobObjInput.registerInputs(&inputHandlerNoGeo), L"\nUnexpected result!", JobResult::STS_OK);

  test::MockJobListRun runListNoGeo;
  LOG_TEST_RESULT(jobObjInput.addJobsToJoblist(&runListNoGeo, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected addJobs result!", JobResult::STS_OK);
  log(L"\nRun execution job without optional inputs (should return STS_OK)...");
  LOG_TEST_RESULT(runListNoGeo.runAllJobs(), L"\nUnexpected execution result!", JobResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjectRetraceGenerated::testCheckInterpolationErrorPath()
{
  log(L"\n\n<b><BLUE>------- Test checkInterpolationDone() error path -------</BLUE></b>");

  OptionRetraceGeneratedT optData {};
  optData.m_retracePointIndex = {42, 43};
  optData.m_isEndOfPoints = true;
  OptRetraceGeneratedData data;
  data.set(optData);

  JobObjRetraceGenerated jobObjGeoFail;
  LOG_TEST_RESULT(jobObjGeoFail.setJobData(&data), L"\nUnexpected result while setting job data!", JobResult::STS_OK);

  test::MockObject obj;
  IObjPtr objPtr(&obj);
  test::MockCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  test::MockKinData kinData;
  ObjKinData objKinData(&kinData);

  test::MockGeometryReadWrite geoFail;
  geoFail.m_jobResult = JobResult::ERR_NOK;
  IGeometryReadPtr geoIfFail(&geoFail);
  InterpolatedLength ipoLengthFail;
  ipoLengthFail.set(5.0);

  test::MockJobDataHandler inputHandlerGeoFail;
  LOG_TEST_RESULT(IObjPtr::registerPublish(&inputHandlerGeoFail, &SectionNameList::g_objData, "TestJobObjectRetraceGenerated::testCheckInterpolationErrorPath", &objPtr),
                  L"\nFailed to publish object pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(ICmdPtr::registerPublish(&inputHandlerGeoFail, &SectionNameList::g_cmdData, "TestJobObjectRetraceGenerated::testCheckInterpolationErrorPath", &cmdPtr),
                  L"\nFailed to publish command pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(ObjKinData::registerPublish(&inputHandlerGeoFail, &SectionNameList::g_objData, "TestJobObjectRetraceGenerated::testRegisterInputsAndExecution", &objKinData),
                  L"\nFailed to publish command pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(IGeometryReadPtr::registerPublish(&inputHandlerGeoFail, &SectionNameList::g_cmdData, "TestJobObjectRetraceGenerated::testCheckInterpolationErrorPath", &geoIfFail),
                  L"\nFailed to publish geometry pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(InterpolatedLength::registerPublish(&inputHandlerGeoFail, &SectionNameList::g_cmdData, "TestJobObjectRetraceGenerated::testCheckInterpolationErrorPath", &ipoLengthFail),
                  L"\nFailed to publish interpolated length!", JobResult::STS_OK);
  LOG_TEST_RESULT(jobObjGeoFail.registerInputs(&inputHandlerGeoFail), L"\nUnexpected result for registerInputs()!", JobResult::STS_OK);

  test::MockJobListRun runListGeoFail;
  LOG_TEST_RESULT(jobObjGeoFail.addJobsToJoblist(&runListGeoFail, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected addJobs result!", JobResult::STS_OK);
  LOG_TEST_RESULT(runListGeoFail.runAllJobs(), L"\nUnexpected execution result!", JobResult::ERR_NOK);

  return S_OK;
}

HRESULT TestJobObjectRetraceGenerated::testDiagnosisGeneration()
{
  log(L"\n\n<b><BLUE>------- Test diagnosis generation and one-shot behavior -------</BLUE></b>");

  OptionRetraceGeneratedT optData {};
  optData.m_retracePointIndex = {42, 43};
  optData.m_isEndOfPoints = true;
  OptRetraceGeneratedData data;
  data.set(optData);

  JobObjRetraceGenerated jobObjDiag;
  LOG_TEST_RESULT(jobObjDiag.setJobData(&data), L"\nUnexpected result while setting job data!", JobResult::STS_OK);

  test::MockObject obj;
  IObjPtr objPtr(&obj);
  test::MockCmd cmd;
  test::MockCmdFrame frame(&cmd);
  ICmdPtr cmdPtr(&cmd);
  test::MockKinData kinData;
  ObjKinData objKinData(&kinData);

  test::MockGeometryReadWrite geoOk;
  geoOk.setIpoLength(10.0);
  IGeometryReadPtr geoIfOk(&geoOk);
  InterpolatedLength ipoLengthOk;
  ipoLengthOk.set(10.0);

  test::MockJobDataHandler inputHandlerDiag;
  LOG_TEST_RESULT(IObjPtr::registerPublish(&inputHandlerDiag, &SectionNameList::g_objData, "TestJobObjectRetraceGenerated::testDiagnosisGeneration", &objPtr),
                  L"\nFailed to publish object pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(ICmdPtr::registerPublish(&inputHandlerDiag, &SectionNameList::g_cmdData, "TestJobObjectRetraceGenerated::testDiagnosisGeneration", &cmdPtr),
                  L"\nFailed to publish command pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(ObjKinData::registerPublish(&inputHandlerDiag, &SectionNameList::g_objData, "TestJobObjectRetraceGenerated::testRegisterInputsAndExecution", &objKinData),
                  L"\nFailed to publish command pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(IGeometryReadPtr::registerPublish(&inputHandlerDiag, &SectionNameList::g_cmdData, "TestJobObjectRetraceGenerated::testDiagnosisGeneration", &geoIfOk),
                  L"\nFailed to publish geometry pointer!", JobResult::STS_OK);
  LOG_TEST_RESULT(InterpolatedLength::registerPublish(&inputHandlerDiag, &SectionNameList::g_cmdData, "TestJobObjectRetraceGenerated::testDiagnosisGeneration", &ipoLengthOk),
                  L"\nFailed to publish interpolated length!", JobResult::STS_OK);
  LOG_TEST_RESULT(jobObjDiag.registerInputs(&inputHandlerDiag), L"\nUnexpected result for registerInputs()!", JobResult::STS_OK);

  test::MockJobListRun runListDiag;
  LOG_TEST_RESULT(jobObjDiag.addJobsToJoblist(&runListDiag, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected addJobs result!", JobResult::STS_OK);
  LOG_TEST_RESULT(runListDiag.runAllJobs(), L"\nUnexpected execution result!", JobResult::STS_OK);

  auto* dia = obj.getDiagnosis();
  RETURN_TEST_RESULT_SET_PTR(dia, L"\nExpected valid diagnosis object!");
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code!", MAIN_DIAG_MOTION_CORE_CMDKIN_JOG_MESSAGE);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code!", DETAILED_DIAG_JOG_POS_LIMIT_REACHED);

  log(L"\nRun job again and ensure diagnosis is not generated twice...");
  dia->clear();
  LOG_TEST_RESULT(runListDiag.runAllJobs(), L"\nUnexpected execution result!", JobResult::STS_OK);
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code after second run!", 0u);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code after second run!", 0u);

  return S_OK;
}

