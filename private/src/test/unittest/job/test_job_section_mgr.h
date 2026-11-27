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
//! @class TestJobSectionMgr
//! Test class for the dummy command of an axis object.
class TestJobSectionMgr : public xTST_Test2
{
private: // typedefs

  //! Expected values for a test case.
  struct SectMgrTestExpectedVal
  {
    motion::core::job::Section* m_expSection {}; //!< Expected section.
    std::uint32_t m_expSeq {};                    //!< Expected sequence.
    motion::core::job::JobResult m_expRes {};     //!< Expected check result.
  };

  //! Test case values.
  struct SectMgrTestCase
  {
    const wchar_t *m_name {};  //!< Name of the test.
    const char *m_sectList {}; //!< String with sequence of the sections.
    motion::core::job::JobResult m_parseRes {};        //!< Expected result of reading the sequence.
    std::array<SectMgrTestExpectedVal, 5> m_expSeq {}; //!< Array of expected values of a sequence.
    bool m_dump {};  //!< Boolean to turn on debug output for sequence.
  };


public: // methods

  //! @brief Constructor
  TestJobSectionMgr() = default;

  //! @brief Destructor
  virtual ~TestJobSectionMgr() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.SectionManager");
  TEST_DECLARE_DESCRIPTION("Test of the job section manager");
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

  //! @brief Check sequence numbers without setting a sequence by string
  //!
  //! Test without setting any section sequence.
  //! @return S_OK, when the test was successful.
  HRESULT testWithoutSectionSequence();

  //! @brief Several test cases with setting a sequence by string
  //!
  //! Several test cases with setting a section sequence.
  //! @return S_OK, when the test was successful.
  HRESULT testSectionSequences();

  //! @brief Several error tests
  //!
  //! Several error tests
  //! @return S_OK, when the test was successful.
  HRESULT testErrorCases();

  //! @brief Late register tests
  //!
  //! This test shows, how a bundle, that is loaded later, will register it's sections to the section manager.
  //! @return S_OK, when the test was successful.
  HRESULT testLateRegister();

  //! @brief Test a local Section manager
  //! @return S_OK, when the test was successful.
  HRESULT testLocalSectionManager( );

  //! @brief Test a local JobID manager
  //! @return S_OK, when the test was successful.
  HRESULT testLocalJobDataIDManager( );

  //! @brief Test a local JobID manager
  //! @return S_OK, when the test was successful.
  HRESULT testFindSection();

  //! @brief Check the sequence
  //!
  //! @param[in]      smgr            Pointer to section manager.
  //! @param[in]      expectedValues  Expected values for the check.
  //! @param[in,out]  errorCount      Error counter. Gets incremented when an error occurs.
  void checkSequence( const motion::core::job::SectionManager *smgr, const SectMgrTestExpectedVal* expectedValues, std::uint32_t* errorCount );

  //! @brief Run test case.
  //!
  //! @param[in]  sectMgrTest  test case
  //! @return S_OK, when the test was successful.
  HRESULT testCaseRunner(const TestJobSectionMgr::SectMgrTestCase *sectMgrTest);


private: // data

  //! Array with test cases for the section sequence test.
  static const SectMgrTestCase m_sectMgrSeqTest[]; 
};

