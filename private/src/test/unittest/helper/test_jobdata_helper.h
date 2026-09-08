#pragma once

#include <vector>
#include "xTST_Test.h"
#include "motion/jobs/job_named_type.h"
#include "motion/jobs/interface/i_job_object.h"



//! @class TestJobDataHelper
//! Test class for the job-data-handler.
class TestJobDataHelper : public xTST_Test2
{
public: // methods

  //! C'tor.
  TestJobDataHelper();

  //! D'tor.
  virtual ~TestJobDataHelper() noexcept;

  //! Name of test.
  TEST_DECLARE_NAME("Job.JobDataHelper");

  //! Description of test.
  TEST_DECLARE_DESCRIPTION("Test of job data handler.");

  //! Timeout of test.
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  //! Responsible developer.
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_DS);

  //! Substitute developer.
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JF);

  //! Entry method for test.
  //!
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();

  //! @brief List defined named types by string and values
  //! @return Return value indicating success (>=0) or error (<0).
  HRESULT testToString();

  private:
    xTST_Test *m_base = nullptr;
};



