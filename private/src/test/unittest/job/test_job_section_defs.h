#pragma once

#include <vector>
#include "xTST_Test.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"


//! @brief  Test class for the job-list.
class TestJobSectionDefs : public xTST_Test2
{
public: // methods

  //! C'tor.
  TestJobSectionDefs();

  //! D'tor.
  virtual ~TestJobSectionDefs() noexcept;

  //! Name of test.
  TEST_DECLARE_NAME("Job.JobSectionDefs");

  //! Description of test.
  TEST_DECLARE_DESCRIPTION("Test of job section defines.");

  //! Timeout of test.
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  //! Responsible developer.
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);

  //! Substitute developer.
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RAK);

  //! Entry method for test.
  //!
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();

  //! @brief find namelist names in the static section list.
  //! @param[in] lookupList         pre defined section names
  //! @param[in] definedSections    global list of all declared section names
  //! @return Indicates success or error
  HRESULT findSection(const std::vector<std::string>& lookupList, std::vector<std::string> &definedSections );
};
