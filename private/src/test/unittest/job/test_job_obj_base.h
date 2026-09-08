#pragma once

#include "xTST_Test.h"
#include "motion/test/result_helper.h"


//! @brief  Test class for the job-list.
class TestJobObjBase : public xTST_Test2
{
public: // methods

  //! C'tor.
  TestJobObjBase() = default;
  //! D'tor.
  virtual ~TestJobObjBase() noexcept = default;

  //! Name of test.
  TEST_DECLARE_NAME("Job.JobObjBase");

  //! Description of test.
  TEST_DECLARE_DESCRIPTION("Test of job object base class.");

  //! Timeout of test.
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  //! Responsible developer.
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);

  //! Substitute developer.
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RAK);

  //! Entry method for test.
  //!
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();

private: // types

  /// @brief test class, that implementes the missing virtual methods
  class TestJobObj : public motion::core::job::JobObjectBase
  {
  public:
    /// @brief Constructor
    TestJobObj() = default;
    /// @brief Destructor
    virtual ~TestJobObj() noexcept = default;

    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) final { return motion::core::job::JobResult::STS_OK; }
    motion::core::IAmCreatable* createNew() const final { return nullptr; }
    motion::core::IAmCreatable::IDType getID() const final { return ""; }
  };
};
