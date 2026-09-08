/// @file
///
/// @brief Implementation of the unit test class for the sdk adapter job object.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include "test_sdk_job_object_adapter.h"
#include "motion/test/result_helper.h"
#include "motion/common/mockup/mock_dia.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/jobs/mockup/mock_job_datahandler.h"

REGISTER_TEST(TestSDKJobObjectAdapter);
REGISTER_TEST_TO_GROUP(TestSDKJobObjectAdapter, JobTest);
REGISTER_TEST_TO_GROUP(TestSDKJobObjectAdapter, AutoTest);

HRESULT TestSDKJobObjectAdapter::doTest()
{
  using namespace motion::core::job;

  log(L"\n\n<BLUE><b>Test to prove that SDKJobObjectAdapter correctly forwards calls to user sdk::IJobObject instance.</b></BLUE>...");
  auto createJobObjCB = [] () -> std::unique_ptr<motion::sdk::v1::IJobObject>
    {
      return std::make_unique<test::MockSDKIJobObject>();
    };
  auto jobObject = createJobObjCB();
  std::string jobObjName = "TestJobObjectAdapter";
  SDKJobObjectAdapter classUnderTest(jobObjName, createJobObjCB, std::move(jobObject));

  log(L"\nCheck createNew...");
  auto createNew = classUnderTest.createNew();
  LOG_TEST_RESULT_SET_PTR(createNew, L"Unexpected return value for createNew!");
  log(L"\nCheck getID of object obtained with createNew...");
  LOG_TEST_RESULT_STRING(createNew->getID(), L"Unexpected return value for getID!", jobObjName);
  delete createNew;

  log(L"\nCheck addJobsToJoblist with mockups...");
  test::MockJobList jobList;
  JobListTypes listType = JobListTypes::JOB_JOBLISTTYPE_GEOMETRY;
  LOG_TEST_RESULT(JobResult::STS_OK, L"Unexpected return value for addJobsToJoblist!",
                  classUnderTest.addJobsToJoblist(&jobList, listType));
  log(L"\nCheck addJobsToJoblist with null job list...");
  LOG_TEST_RESULT(JobResult::STS_OK, L"Unexpected return value for addJobsToJoblist!",
                  classUnderTest.addJobsToJoblist(nullptr, listType));

  log(L"\nCheck registerOutputs with mockups...");
  test::MockJobDataHandler jobDataHandler;
  LOG_TEST_RESULT(JobResult::STS_OK, L"Unexpected return value for registerOutputs!",
                  classUnderTest.registerOutputs(&jobDataHandler));

  log(L"\nCheck registerInputs with mockups...");
  LOG_TEST_RESULT(JobResult::STS_OK, L"Unexpected return value for registerInputs!",
                  classUnderTest.registerInputs(&jobDataHandler));

  log(L"\nCheck setJobData with mockups...");
  test::MockIContainer container;
  LOG_TEST_RESULT(JobResult::STS_OK, L"Unexpected return value for setJobData!",
                  classUnderTest.setJobData(&container));

  log(L"\nCheck checkParameter with mockups...");
  test::MockDia diagnosis;
  LOG_TEST_RESULT(JobResult::STS_OK, L"Unexpected return value for checkParameter!",
                  classUnderTest.checkParameter(&container, &diagnosis));

  log(L"\nCheck getJobString with mockups...");
  LOG_TEST_RESULT_STRING(createJobObjCB()->getJobString(), L"Unexpected return value for getJobString!",
                         classUnderTest.getJobString());
  
  log(L"\nCheck getJobData with mockups...");
  LOG_TEST_RESULT_ANY(nullptr == classUnderTest.getJobData(), L"Unexpected return value for getJobData!");
  
  log(L"\nCheck copyToInsertCmd with mockups...");
  LOG_TEST_RESULT_ANY(createJobObjCB()->copyToInsertCmd() == classUnderTest.copyToInsertCmd(),
                      L"Unexpected return value for copyToInsertCmd!");
  
  log(L"\nCheck copyOutputs with mockups...");
  SDKJobObjectAdapter destination(jobObjName, createJobObjCB, createJobObjCB());
  LOG_TEST_RESULT_ANY(createJobObjCB()->copyOutputs(createJobObjCB().get()) ==
                      classUnderTest.copyOutputs(&destination),
                      L"Unexpected return value for copyOutputs!");
  
  log(L"\nCheck setCmdOptMetaInfo...");
  OptMetaInfo metaInfo {OptMetaInfo::OPT_PERM_INSERT};
  LOG_TEST_RESULT(JobResult::STS_OK, L"Unexpected return value for setCmdOptMetaInfo!",
                  classUnderTest.setCmdOptMetaInfo(metaInfo));
  log(L"\nCheck getCmdOptMetaInfo...");
  LOG_TEST_RESULT(metaInfo, L"Unexpected return value for getCmdOptMetaInfo!",
                  classUnderTest.getCmdOptMetaInfo());

  return S_OK;
}
