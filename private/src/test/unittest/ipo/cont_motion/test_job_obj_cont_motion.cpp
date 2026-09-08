#include "stdafx.h"

#include "test_job_obj_cont_motion.h"

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_data_defs.h"


#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

REGISTER_TEST(TestJobObjContMotion);
REGISTER_TEST_TO_GROUP(TestJobObjContMotion, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjContMotion, AutoTest);


using namespace motion::core::job;
using namespace motion::core::cmd;
using namespace motion::core;



HRESULT TestJobObjContMotion::doTest()
{
  HRESULT res = S_OK;

  res |= testFails( );
  res |= testMisc();

  log(L"\n");

  return res;
}

HRESULT TestJobObjContMotion::testFails()
{
  log(L"\n\n<b><BLUE>------- Test some error handling ---------</BLUE></b>");

  JobObjContMotion contMotion;
  test::MockJobList jobList;
  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(contMotion.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);
  log(L"\nTry run addJobsToJoblist() with a joblist, that is not required (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(contMotion.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", JobResult::ERR_JOBLIST_IS_EMPTY);
  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(contMotion.addJobsToJoblist(&jobList, static_cast<JobListTypes>(12345)), L"Command should return ERR_JOBLIST_IS_EMPTY.", JobResult::ERR_JOB_NOT_FOUND);
  log(L"\nTry run addJobsToJoblist() with everything is good (should return STS_OK)...");
  LOG_TEST_RESULT(contMotion.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", JobResult::STS_OK);

  log(L"\nTry run registerInputs() without a jobDataHandler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(contMotion.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);
  log(L"\nTry run registerOutputs() without a jobDataHandler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(contMotion.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);
  test::MockJobDataHandler jdh;
  log(L"\nTry run registerInputs() with empty jobDataHandler (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(contMotion.registerInputs(&jdh), L"Command should return ERR_DATA_NEVER_WRITTEN.", JobResult::ERR_DATA_NEVER_WRITTEN);
  DynamicLimits dynLim;
  RETURN_TEST_RESULT_S(DynamicLimits::registerPublish(&jdh, &SectionNameList::g_prepDynLimits, "dummy", &dynLim), L"\nCan't register output!", JobResult::STS_OK);
  log(L"\nTry run registerInputs() with some (but not all) data in jobDataHandler (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(contMotion.registerInputs(&jdh), L"Command should return ERR_DATA_NEVER_WRITTEN.", JobResult::ERR_DATA_NEVER_WRITTEN);
  IObjPtr objPtr;
  RETURN_TEST_RESULT_S(IObjPtr::registerPublish(&jdh, &SectionNameList::g_objData, "dummy", &objPtr), L"\nCan't register output!", JobResult::STS_OK);
  log(L"\nTry run registerInputs() with nullptr in data in jobDataHandler (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(contMotion.registerInputs(&jdh), L"Command should return ERR_DATA_NEVER_WRITTEN.", JobResult::ERR_DATA_NEVER_WRITTEN);


  return S_OK;
}

HRESULT TestJobObjContMotion::testMisc()
{
  log(L"\n\n<b><BLUE>------- Test misc functions ---------</BLUE></b>");

  JobObjContMotion contMotion;
  log(L"\nRead the JobString...");
  LOG_TEST_RESULT_STRING(contMotion.getJobString(), L"\nUnexpected JobString found!", "contMotion()");
  log(L"\nCreate a new instance...");
  auto newOne = static_cast<JobObjContMotion*>(contMotion.createNew());
  RETURN_TEST_RESULT_SET_PTR(newOne, L"\nExpected valid instance!");
  LOG_TEST_RESULT_STRING(newOne->getJobString(), L"\nUnexpected JobString found!", "contMotion()");
  delete newOne;
  log(L"\nRead the object ID...");
  LOG_TEST_RESULT_STRING(contMotion.getID(), L"\nUnexpected ID found!", "motion::core::ipo::JobObjContMotion");
  log(L"\nCall setJobData()...");
  LOG_TEST_RESULT(contMotion.setJobData(nullptr), L"\nExpected success!", JobResult::STS_OK);
  log(L"\nCall checkParameter()...");
  LOG_TEST_RESULT(contMotion.checkParameter(nullptr, nullptr), L"\nExpected success!", JobResult::STS_OK);
  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(contMotion.copyToInsertCmd(), L"Command should return true", true);
  log(L"\nSet the command transition velocity (just for coverage, the real test must be done in the function test) ...");
  contMotion.setCmdStartTransitionVel(0.0);
  return S_OK;
}
