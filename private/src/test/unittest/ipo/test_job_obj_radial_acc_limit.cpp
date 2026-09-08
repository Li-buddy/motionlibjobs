/// @file
///
/// @brief This file is part of the motion library and implements the unit test for a job object for
/// the radial acceleration limit for kinematics paths
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


#include "stdafx.h"

#include "ipo/job_obj_radial_acc_limit.h"

#include "test_job_obj_radial_acc_limit.h"

#include "motion/jobs/mockup/mock_job_datahandler.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobObjRadialAccLimit);
REGISTER_TEST_TO_GROUP(TestJobObjRadialAccLimit, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjRadialAccLimit, AutoTest);


// namespaces
using namespace motion::core;
using namespace motion::core::job;



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test



HRESULT TestJobObjRadialAccLimit::doTest()
{
  HRESULT res = S_OK;

  res |= testMisc();
  res |= testJobParameters();
  res |= testRegisterOutputs();

  return res;
}

HRESULT TestJobObjRadialAccLimit::testMisc()
{
  log(L"\n\n<b><BLUE>------- Test some misc functions -------</BLUE></b>\n");
  auto jobObj = std::make_unique<JobObjRadialAccLimit>();

  log(L"\nTry to create a new instance...");
  std::unique_ptr<IAmCreatable> jobObj2 {jobObj->createNew()};
  LOG_TEST_RESULT(jobObj2.operator bool(), L"\nExpected some set pointer!", true);
  log(L"\nTry to read the ID of the new created instance...");
  LOG_TEST_RESULT_STRING(jobObj2->getID(), L"\nExpected same ID a originally JobObject!", jobObj->getID());
  jobObj2.reset();

  log(L"\nTry to read the ID of the JobObject...");
  LOG_TEST_RESULT_STRING(jobObj->getID(), L"\nUnexpected ID of the JobObject!", "motion::core::job::JobObjRadialAccLimit");

  log(L"\nCall addJobsToJoblist() which always returns ERR_JOBLIST_IS_EMPTY because the JobObject does not have any jobs...");
  LOG_TEST_RESULT(jobObj->addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nUnexpected result for addJobsToJoblist()!", JobResult::ERR_JOBLIST_IS_EMPTY);

  jobObj.reset();
  return S_OK;
}

HRESULT TestJobObjRadialAccLimit::testJobParameters()
{
  log(L"\n\n<b><BLUE>------- Test JobObject parameter handling -------</BLUE></b>\n");
  auto jobObj = std::make_unique<JobObjRadialAccLimit>();

  const double ACC_LIMIT = 2.3;
  cmd::OptRadialAccLimitData data;
  data.set(ACC_LIMIT);
  log(L"\nSet JobObject parameter (acceleration limit) to %0.1f...", ACC_LIMIT);
  LOG_TEST_RESULT(jobObj->setJobData(&data), L"\nUnexpected result while setting JobObject parameters!", JobResult::STS_OK);

  log(L"\nRead JobObject parameter (acceleration limit) back (expect %0.1f)...", ACC_LIMIT);
  auto readContainer = jobObj->getJobData();
  RETURN_TEST_RESULT_SET_PTR(readContainer, L"\nExpected valid pointer!");
  auto readParam = cmd::OptRadialAccLimitData::safeCast(readContainer);
  RETURN_TEST_RESULT_SET_PTR(readParam, L"\nExpected valid pointer!");
  LOG_TEST_RESULT_FLT(readParam->get(), L"\nUnexpected result while reading JobObject parameters!", ACC_LIMIT, STD_EPS);

  log(L"\nRead job string with the set parameter (acceleration limit == %0.1f)...", ACC_LIMIT);
  LOG_TEST_RESULT_STRING(jobObj->getJobString(), L"\nUnexpected job string found!", "radialAccLimit(2.3)");

  log(L"\nTry to call setJobData with nullptr (expect error)...");
  LOG_TEST_RESULT(jobObj->setJobData(nullptr), L"\nUnexpected result!", JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTry to call setJobData with invalid container (expect error)...");

  LOG_TEST_RESULT(jobObj->setJobData(nullptr), L"\nUnexpected result!", JobResult::ERR_INVALID_PARAMETER);
  cmd::OptBlending blendData;
  LOG_TEST_RESULT(jobObj->setJobData(&blendData), L"\nUnexpected result!", JobResult::ERR_INVALID_PARAMETER);

  jobObj.reset();
  return S_OK;
}

HRESULT TestJobObjRadialAccLimit::testRegisterOutputs()
{
  log(L"\n\n<b><BLUE>------- Test JobObject parameter handling -------</BLUE></b>\n");
  auto jobObj = std::make_unique<JobObjRadialAccLimit>();

  log(L"\nCall registerOutputs() with a nullptr and expect an error...");
  LOG_TEST_RESULT(jobObj->registerOutputs(nullptr), L"\nUnexpected result for registerOutputs() with nullptr!", JobResult::ERR_INVALID_POINTER);

  test::MockJobDataHandler jd;

  log(L"\nCall registerOutputs() with valid JobDataHandler (expect success)...");
  LOG_TEST_RESULT(jobObj->registerOutputs(&jd), L"\nUnexpected result for registerOutputs() with valid JobDataHandler!", JobResult::STS_OK);

  log(L"\nCall registerOutputs() a second time to check, if the JobData was really published (expect ERR_DATA_DOUBLE_WRITE)...");
  LOG_TEST_RESULT(jobObj->registerOutputs(&jd), L"\nUnexpected result for registerOutputs() with valid JobDataHandler a second time!", JobResult::ERR_DATA_DOUBLE_WRITE);

  jobObj.reset();
  return S_OK;
}
