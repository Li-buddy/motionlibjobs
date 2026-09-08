#pragma once
/// @file
///
/// @brief Declaration of the unit test class for the sdk adapter job object.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include "stdafx.h"
#include "xTST_Test.h"
#include <optional>
#include "motion/jobs/interface/sdk_job_object_adapter.h"

/// @brief Test class for the adapter job object.
class TestSDKJobObjectAdapter : public xTST_Test2
{
public:
  virtual ~TestSDKJobObjectAdapter() noexcept = default;

  TEST_DECLARE_NAME("JobObject.SDKAdapter");
  TEST_DECLARE_DESCRIPTION("Test of the job object adapter");
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  HRESULT doTest();
};

namespace test
{
  class MockIContainer : public motion::core::IContainer
  {
  public:
    size_t rt_getID;
    motion::core::DataID getID() const
    {
      return rt_getID;
    }
  };

  struct MockSDKIJobObject : public motion::sdk::v1::IJobObject
  {
  public:
    std::string rt_getJobString {"getJobString"};
    std::string getJobString() const override
    {
      return rt_getJobString;
    }
    motion::core::job::JobResult rt_addJobsToJoblist {motion::core::job::JobResult::STS_OK};
    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList& /*jobList*/,
                                                  motion::core::job::JobListTypes /*jobListType*/) override
    {
      return rt_addJobsToJoblist;
    }
  };
}
