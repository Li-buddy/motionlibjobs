#include "stdafx.h"

#include "motion/jobs/interface/job_object_base.h"

#include "test_job_obj_base.h"
#include "mockup_pool.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

using namespace motion::core::job;

REGISTER_TEST(TestJobObjBase);
REGISTER_TEST_TO_GROUP(TestJobObjBase, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjBase, AutoTest);




///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


HRESULT TestJobObjBase::doTest()
{
  log( L"\n<BLUE><b>------- JobObjBase test (tests default implementations) -------</b></BLUE>\n" );
  TestJobObj base;
  test::MockJobDataHandler jdh;

  log(L"\nCheck, if type of the interface is the same as the type of the implementation...");
  LOG_TEST_RESULT(base.getType(), L"\nExpected type of the interface is the same as the type of the implementation!", IJobObject::getTypeStatic());

  log(L"\ncall registerOutputs without handler...");
  LOG_TEST_RESULT(base.registerOutputs(nullptr), L"Expected error!", JobResult::ERR_INVALID_POINTER);
  log(L"\ncall registerOutputs with handler...");
  LOG_TEST_RESULT(base.registerOutputs(&jdh), L"Expected success!", JobResult::STS_OK);

  log(L"\ncall registerInputs without handler...");
  LOG_TEST_RESULT(base.registerInputs(nullptr), L"Expected error!", JobResult::ERR_INVALID_POINTER);
  log(L"\ncall registerInputs with handler...");
  LOG_TEST_RESULT(base.registerInputs(&jdh), L"Expected success!", JobResult::STS_OK);

  log(L"\ncall setJobData...");
  LOG_TEST_RESULT(base.setJobData(nullptr), L"Expected success!", JobResult::STS_OK);

  log(L"\ncall checkParameter...");
  LOG_TEST_RESULT(base.checkParameter(nullptr, nullptr), L"Expected success!", JobResult::STS_OK);

  log(L"\ncall getJobString...");
  LOG_TEST_RESULT_STRING(base.getJobString(), L"Expected empty string!", "");

  log(L"\ncall getJobData...");
  LOG_TEST_RESULT_PTR(base.getJobData(), L"Expected nullptr!", nullptr);

  log(L"\ncall copyToInsertCmd...");
  LOG_TEST_RESULT(base.copyToInsertCmd(), L"Expected true!", true);

  log(L"\ncall copyOutputs...");
  LOG_TEST_RESULT(base.copyOutputs(nullptr), L"Expected success!", JobResult::STS_OK);

  log(L"\ncall setCmdOptMetaInfo...");
  LOG_TEST_RESULT(base.setCmdOptMetaInfo(OptMetaInfo::OPT_ONCE_FIRST), L"Expected success!", JobResult::STS_OK);

  log(L"\ncall getCmdOptMetaInfo...");
  LOG_TEST_RESULT(base.getCmdOptMetaInfo(), L"Expected success!", OptMetaInfo::OPT_PERM_AVERAGE);

  log(L"\n\n<BLUE><b>------- Test end -------</b></BLUE>\n");

  return S_OK;
}

