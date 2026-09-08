#pragma once

#include "xTST_Test.h"
#include <map>
#include <vector>

#include "motion/base/interface/i_obj_factory.h"
#include "motion/jobs/defines/job_statusdefs.h"


//! @class TestObjRegister
//! Test class for the ObjRegister Test
class TestObjRegister : public xTST_Test2
{
public: // methods

  //! C'tor.
  TestObjRegister();

  //! D'tor.
  virtual ~TestObjRegister() noexcept;

  //! Name of test.
  TEST_DECLARE_NAME("Common.ObjRegister");
  TEST_DECLARE_DESCRIPTION("Test of object registration.");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_RL);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RAK);

  //! Entry method for test.
  //!
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();

private: // methods

  //! @brief Run valid test case where everything should work as expected
  //! @return Indicates success or error
  HRESULT runValidTestCase();

  //! @brief Tests errerneous test cases
  //! @return Indicates success or error
  HRESULT runErrorTestCase();

private: // data

  static const std::map<motion::core::job::JobResult, std::string> s_testDataFPUErrors;               //!< test data for FPU errors
  static const std::map<motion::core::job::JobResult, std::string> s_testDataJobStatus;               //!< test data for jobStatus return codes

};
