// ---------------------------------------------------------------------------
//
//! @file       test_job_obj_kin_axs_dyn_lim.cpp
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
//! the job object for dynamic reduction of kinematics axes.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"

#include "misc/job_obj_kin_axs_dyn_lim.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "test_job_obj_kin_axs_dyn_lim.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "mockup_pool.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobObjKinAxsDynLim);
REGISTER_TEST_TO_GROUP(TestJobObjKinAxsDynLim, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinAxsDynLim, AutoTest);

using namespace motion::core;



HRESULT TestJobObjKinAxsDynLim::doTest( )
{
  log( L"\n\n----------------------------------------------------------------" );
  log( L"\n  Test for job object kinAxsDynLim" );
  log( L"\n----------------------------------------------------------------" );

  HRESULT res = S_OK;

  res |= doErrorTests( );
  res |= doMiscTests();
  res |= doGoodTest( );

  log( L"\n\n" );

  return res;
}

HRESULT TestJobObjKinAxsDynLim::doErrorTests()
{
  log(L"\n------- Test some error handling ---------\n");

  job::JobObjKinAxsDynLim lim;

  // register jobs to joblist
  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(lim.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);
  test::MockJobList jl;
  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(lim.addJobsToJoblist(&jl, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);
  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(lim.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(lim.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);
  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(lim.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);
  log(L"\nTry run setJobData() without job data (should return ERR_INVALID_PARAMETER)...");
  LOG_TEST_RESULT(lim.setJobData(nullptr), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER);


  // register inputs test cases
  test::MockJobDataHandler jdh;
  log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(lim.registerInputs(&jdh), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  log(L"\n\n");

  return S_OK;
}

HRESULT TestJobObjKinAxsDynLim::doMiscTests()
{
  log(L"\n------- Test some misc functions ---------\n");

  job::JobObjKinAxsDynLim lim;

  log(L"\nTry to create an instance (expect success)...");
  IAmCreatable* instance = lim.createNew();
  LOG_TEST_RESULT_ANY(instance, L"\nTried to create an instance but got none!");
  delete instance;

  log(L"\nTry to get the ID (expect success)...");
  LOG_TEST_RESULT_STRING(lim.getID(), L"\nTried to get the ID but got not the right one!", "motion::core::job::JobObjKinAxsDynLim");

  log(L"\nTry to set valid parameters (expect success)...");
  cmd::OptionKinAxsDynLim param;
  param.getRef().m_reducedLimits["X"] = {1, 2, 3, 4, 5};
  param.getRef().m_reducedLimits["Y"] = {6, 7, 8, 9, 10};
  RETURN_TEST_RESULT(lim.setJobData(&param), L"\nUnexpected error while setting job parameters!", job::JobResult::STS_OK);
  log(L"\nGenerate the JobString...");
  auto jobStr = lim.getJobString();
  log(L"\nJobString=<b>%ls</b>...", test::StringHelper::utf8ToWide(jobStr).c_str());
  LOG_TEST_RESULT_STRING(jobStr, L"\nUnexpected job string received!", "kinAxsDynLim(\"X\",1,2,3,4,5);kinAxsDynLim(\"Y\",6,7,8,9,10)");
  log(L"\nRead job data...");
  auto container = lim.getJobData();
  auto jobData = motion::core::cmd::OptionKinAxsDynLim::safeCast(container);
  LOG_TEST_RESULT_SET_PTR(jobData, L"Pointer must be valid!");
  LOG_TEST_RESULT_FLT(jobData->get().m_reducedLimits.find("X")->second.m_vel, L"Commanded value should be 1.0", 1.0, STD_EPS);
  log(L"\n\n");

  return S_OK;
}

HRESULT TestJobObjKinAxsDynLim::doGoodTest( )
{
  log(L"\n------- Test a successful run ---------\n");
  test::MockAxsCfg axsCfg;
  axsCfg.setLim({0, 1, 8, 4, 12, 13, 0, 0});
  KinAxsCfg outKinAxsCfg;
  outKinAxsCfg.getRef().m_axsCfg[0] = &axsCfg;
  outKinAxsCfg.getRef().m_axsCfg[1] = &axsCfg;
  outKinAxsCfg.getRef().m_axsCfg[2] = &axsCfg;
  test::MockJobDataHandler jdh;
  KinAxsCfg::registerPublish(&jdh, &job::SectionNameList::g_initPrep, "TestJobObjKinAxsDynLim::doGoodTest()", &outKinAxsCfg);
  test::MockObjManager mockObjMgr;
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&mockObjMgr);
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"X", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                                  {"Y", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                                  {"Z", KinAxsDir::NEGATIVE, cfg::AxsType::LINEAR, true}};
  test::MockKinObject kinObj;
  static_cast<test::MockObjMaster*>(kinObj.getMaster())->setSlaveData(slaveData);
  IObjPtr objPtr {&kinObj};
  IObjPtr::registerPublish(&jdh, &job::SectionNameList::g_objData, "TestJobObjKinAxsDynLim::doGoodTest()", &objPtr);

  job::JobObjKinAxsDynLim lim;
  cmd::OptionKinAxsDynLim param;
  // parameters are: change limits of Y axis
  //   overwrite positive velocity limit to 6
  //   overwrite negative velocity limit to 6  (but will not be overwritten, because the configured limit is 4)
  //   do not overwrite acc and dec (set to 0.0)
  //   overwrite jrkAcc limit to 7
  //   overwrite jrkDec limit to 8
  param.getRef().m_reducedLimits["Y"] = {6, 0, 0, 7, 8};

  // parameters are: change all limits of Z axis
  param.getRef().m_reducedLimits["Z"] = {1, 1, 1, 1, 1};
  RETURN_TEST_RESULT_S(lim.setJobData(&param), L"\nUnexpected error while setting job parameters!", job::JobResult::STS_OK);

  log(L"\nRegister outputs...");
  RETURN_TEST_RESULT(lim.registerOutputs(&jdh), L"\nCan't register outputs!", job::JobResult::STS_OK);
  log(L"\nRegister inputs...");
  RETURN_TEST_RESULT(lim.registerInputs(&jdh), L"\nCan't register inputs!", job::JobResult::STS_OK);

  log(L"\nRegister jobs...");
  test::MockJobListRun jl;
  RETURN_TEST_RESULT(lim.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add jobs to JobList!", job::JobResult::STS_OK);

  log(L"\nRun all jobs...");
  LOG_TEST_RESULT(jl.runAllJobs(), L"\nExpected success from running all jobs!", job::JobResult::STS_OK);

  log(L"\nTry to read the modified axis config...");
  const KinAxsCfg* modCfg {};
  RETURN_TEST_RESULT(KinAxsCfg::readWhenAvailable(&jdh, &job::SectionNameList::g_commonPrepDataReady, job::SectionMatchMode::MATCH_SECTION_BEFORE, modCfg), L"\nCan't read modified config!", job::JobResult::STS_OK);
  log(L"\n\tPointer of the second entry should be different...");
  LOG_TEST_RESULT_ANY(modCfg->get().m_axsCfg[1] != &axsCfg, L"\nExpected pointer ot be changed!");
  log(L"\n\tCheck velPos (should be overwritten to 6)...");
  LOG_TEST_RESULT_FLT(modCfg->get().m_axsCfg[1]->getLimVelPos(), L"\nUnexpected velPos!", 6, STD_EPS);
  log(L"\n\tCheck velNeg (should not be overwritten, because the overwrite value is 6 and the configured value is 4)...");
  LOG_TEST_RESULT_FLT(modCfg->get().m_axsCfg[1]->getLimVelNeg(), L"\nUnexpected velNeg!", 4, STD_EPS);
  log(L"\n\tCheck acc (should be not overwritten and be still 12)...");
  LOG_TEST_RESULT_FLT(modCfg->get().m_axsCfg[1]->getLimAcc(), L"\nUnexpected acc!", 12, STD_EPS);
  log(L"\n\tCheck dec (should be not overwritten and be still 13)...");
  LOG_TEST_RESULT_FLT(modCfg->get().m_axsCfg[1]->getLimDec(), L"\nUnexpected dec!", 13, STD_EPS);
  log(L"\n\tCheck jrkAcc (should be overwritten to 7)...");
  LOG_TEST_RESULT_FLT(modCfg->get().m_axsCfg[1]->getLimJerkAcc(), L"\nUnexpected jrkAcc!", 7, STD_EPS);
  log(L"\n\tCheck jrkDec (should be overwritten to 8)...");
  LOG_TEST_RESULT_FLT(modCfg->get().m_axsCfg[1]->getLimJerkDec(), L"\nUnexpected jrkDec!", 8, STD_EPS);


  return S_OK;
}
