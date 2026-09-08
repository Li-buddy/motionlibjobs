#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include <array>
#include "motion/jobs/defines/job_statusdefs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! @class TestJobDataIdMgr
//! Test class for the dummy command of an axis object.
class TestJobDataIdMgr : public xTST_Test2
{

public: // methods

  //! @brief Constructor
  TestJobDataIdMgr();

  //! @brief Destructor
  virtual ~TestJobDataIdMgr() noexcept;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.DataIdManager");
  TEST_DECLARE_DESCRIPTION("Test of the job data id manager");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);

  //! @brief Init necessary motion system objects on test call.
  //! @return S_OK, when initialization successful.
  HRESULT doInit();

  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest();

  //! @brief Free memory of allocated objects in doInit() test function.
  //! @return S_OK, when deletion successful.
  HRESULT doEnd();

private: // methods


  //! @brief find namelist of ids in the id name map.
  //! @param[in] lookupList         pre defined ids
  //! @param[in] definedIds         global list of all defined named ids
  //! @return Indicates success or error
  HRESULT findId(const std::vector<std::string>& lookupList, std::vector<std::string> &definedIds );

  //! @brief get all id names as a vector of strings
  //! @param[in] dataMgr          global data manager of id administration
  //! @return vector of id names
  std::vector<std::string> getDefinedIds( motion::core::job::IJobDataIDMgr *dataMgr );

};

