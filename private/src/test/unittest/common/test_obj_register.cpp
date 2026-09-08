#include "stdafx.h"
#include "test_obj_register.h"
#include "motion/jobs/obj_register.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "motion/test/test_helper.h"

#include "motion/base/mockup/mock_obj_factory.h"

using namespace motion::core;

REGISTER_TEST(TestObjRegister);
REGISTER_TEST_TO_GROUP(TestObjRegister, CommonTest);
REGISTER_TEST_TO_GROUP(TestObjRegister, AutoTest);


//////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Constructor/Destructor

TestObjRegister::TestObjRegister()
{
}

TestObjRegister::~TestObjRegister(void)
{
}


const std::map<motion::core::job::JobResult, std::string> TestObjRegister::s_testDataFPUErrors {
  {job::JobResult::ERR_FPU_DIV_BY_ZERO, "FPU_DIV_BY_ZERO"},
  {job::JobResult::ERR_FPU_OVERFLOW, "FPU_OVERFLOW"},
  {job::JobResult::ERR_FPU_INVALID, "FPU_INVALID"},
  {job::JobResult::ERR_FPU_UNKNOWN, "FPU_UNKNOWN"},
  {job::JobResult::ERR_NOK, "UNKNOWN ERROR"},
};

const std::map<motion::core::job::JobResult, std::string> TestObjRegister::s_testDataJobStatus {
  {job::JobResult::STS_OK, "STS_OK"},
  {job::JobResult::STS_CHECK_FAILED, "STS_CHECK_FAILED"},
  {job::JobResult::STS_LOOKAHEAD_REQUIRED, "STS_LOOKAHEAD_REQUIRED"},
  {job::JobResult::STS_PENDING, "STS_PENDING"},
  {job::JobResult::STS_PRE_WAIT_ACTIVE, "STS_PRE_WAIT_ACTIVE"},
  {job::JobResult::STS_SWITCH_CMD, "STS_SWITCH_CMD"},
  {job::JobResult::STS_CMD_FINISHED, "STS_CMD_FINISHED"},
  {job::JobResult::STS_DO_SWITCH_DONT_FINISH, "STS_DO_SWITCH_DONT_FINISH"},
  {job::JobResult::STS_DONT_SWITCH_DONT_FINISH, "STS_DONT_SWITCH_DONT_FINISH"},
  {job::JobResult::STS_DONT_FINISH, "STS_DONT_FINISH"},
  {job::JobResult::STS_INSERT_CMD, "STS_INSERT_CMD"},
  {job::JobResult::STS_MORE_CMDS_REQUIRED, "STS_MORE_CMDS_REQUIRED"},
  {job::JobResult::ERR_NOK, "ERR_NOK"},
  {job::JobResult::ERR_SECTION_NOT_FOUND, "ERR_SECTION_NOT_FOUND"},
  {job::JobResult::ERR_SECTION_NOT_LISTED, "ERR_SECTION_NOT_LISTED"},
  {job::JobResult::ERR_JOB_NOT_FOUND, "ERR_JOB_NOT_FOUND"},
  {job::JobResult::ERR_INVALID_POINTER, "ERR_INVALID_POINTER"},
  {job::JobResult::ERR_DATA_DOUBLE_WRITE, "ERR_DATA_DOUBLE_WRITE"},
  {job::JobResult::ERR_DATA_NEVER_WRITTEN, "ERR_DATA_NEVER_WRITTEN"},
  {job::JobResult::ERR_DATA_READ_TOO_EARLY, "ERR_DATA_READ_TOO_EARLY"},
  {job::JobResult::ERR_DATA_NOT_EXIST, "ERR_DATA_NOT_EXIST"},
  {job::JobResult::ERR_MATH, "ERR_MATH"},
  {job::JobResult::ERR_JOBLIST_NOT_FOUND, "ERR_JOBLIST_NOT_FOUND"},
  {job::JobResult::ERR_JOBLIST_IS_EMPTY, "ERR_JOBLIST_IS_EMPTY"},
  {job::JobResult::ERR_FPU_DIV_BY_ZERO, "ERR_FPU_DIV_BY_ZERO"},
  {job::JobResult::ERR_FPU_INVALID, "ERR_FPU_INVALID"},
  {job::JobResult::ERR_FPU_OVERFLOW, "ERR_FPU_OVERFLOW"},
  {job::JobResult::ERR_FPU_UNKNOWN, "ERR_FPU_UNKNOWN"},
  {job::JobResult::ERR_OUT_OF_MEMORY, "ERR_OUT_OF_MEMORY"},
  {job::JobResult::ERR_BUSY, "ERR_BUSY"},
  {job::JobResult::ERR_INVALID_PARAMETER, "ERR_INVALID_PARAMETER"},
  {job::JobResult::ERR_INVALID_JOBLIST, "ERR_INVALID_JOBLIST"},
  {job::JobResult::ERR_READ_ONLY_JOBDATA, "ERR_READ_ONLY_JOBDATA"},
  {job::JobResult::ERR_PATH_LENGTH_ZERO, "ERR_PATH_LENGTH_ZERO"},
  {job::JobResult::ERR_TIMEOUT, "ERR_TIMEOUT"},
  {job::JobResult::ERR_SINGULARITY, "ERR_SINGULARITY"},
  {job::JobResult::ERR_FKT_NOT_SUPPORTED, "ERR_FKT_NOT_SUPPORTED"},
  {job::JobResult::ERR_TRAFO_UNREACHABLE, "ERR_TRAFO_UNREACHABLE"},
  {job::JobResult::ERR_EXPORT_RESTR_AXES, "ERR_EXPORT_RESTR_AXES"},
  {static_cast<job::JobResult>(1000), "UNKNOWN ERROR"},
};


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test

HRESULT TestObjRegister::doTest()
{
  log(L"\n<BLUE><b>------- Object Register Test -------</b></BLUE>");

  HRESULT res = S_OK;
  res |= runValidTestCase();
  res |= runErrorTestCase();

  auto hlp = std::make_unique<test::TestHelper>(this);
  res |= hlp->testStringifier<job::JobResult>(L"getFPUErrorString(JobResult)", job::getFPUErrorString, s_testDataFPUErrors);
  res |= hlp->testStringifier<job::JobResult>(L"jobStatusToString(JobResult)", job::jobStatusToString, s_testDataJobStatus);

  log(L"\n<BLUE><b>------- Test end -------</b></BLUE>");

  return res;
}


HRESULT TestObjRegister::runValidTestCase()
{
  log(L"<b>\n---Run valid test case ---</b>");

  test::MockObjFactory2 fac;
  motion::jobs::ObjRegister objRegister;
  log(L"\nRegister all objects expecting success...");
  RETURN_TEST_RESULT(objRegister.registerAllObj(&fac), L"registerAllObj at ObjectFactory failed!", ObjFactoryResult::STS_OK);

  return S_OK;
}

HRESULT TestObjRegister::runErrorTestCase()
{
  log(L"\n<b>---Run error test case ---</b>");

  test::MockObjFactory2 fac;
  motion::jobs::ObjRegister objRegister;
  log(L"\nRegister all valid objects expecting success...");
  RETURN_TEST_RESULT(objRegister.registerAllObj(&fac), L"registerAllObj at ObjectFactory failed!", ObjFactoryResult::STS_OK);
  log(L"\nSet return value of factory to ObjFactoryResult::ERR_ERROR.");
  auto objErrorResult = motion::core::ObjFactoryResult::ERR_ERROR;
  fac.m_result = objErrorResult;
  log(L"\nRegister all objects again expecting error...");
  auto objResult = objRegister.registerAllObj(&fac);
  if ( objResult != objErrorResult )
  {
    error(L"registerAllObj at ObjectFactory succeded but shoud fail!");
    return E_FAIL;
  }
  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>"); \
  return S_OK;
}
