#pragma once

#include <vector>
#include "xTST_Test.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"


//! @class TestJobList
//! Test class for the job-list.
class TestJobList : public xTST_Test2
{
public: // methods

  //! C'tor.
  TestJobList();

  //! D'tor.
  virtual ~TestJobList() noexcept = default;

  //! Name of test.
  TEST_DECLARE_NAME("Job.Joblist");

  //! Description of test.
  TEST_DECLARE_DESCRIPTION("Test of joblist.");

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

  //! @brief log a job running
  //! @param[in]  jobId  the job with this ID is running
  void addJobEntry(std::uint32_t jobId);

private: // types

  //! class DummyJobObject
  //! @brief test mockup for JobObjects
  class DummyJobObject
  {
  public:
    //! @brief Constructor
    //! @param[in]  myId      ID of this JobObject (for test result analysis)
    //! @param[in]  base      Pointer to the test
    //! @param[in]  result    result that should be returned from the job
    DummyJobObject(std::uint32_t myId, TestJobList *base, motion::core::job::JobResult result = motion::core::job::JobResult::STS_OK) : m_id(myId), m_base(base), m_result(result) {}

    //! @brief Destructor
    virtual ~DummyJobObject() = default;

    //! @brief Job, that can be called
    //! @return job result (as configured)
    motion::core::job::JobResult myJob()
    {
      m_base->addJobEntry(m_id);
      return m_result;
    }

    //! @brief return the ID of this JobObject
    //! @return the ID of this JobObject
    std::uint32_t getId() const { return m_id; }

    //! @brief set the result, that should be returned from the job
    //! @param[in]  res    result that should be returned from the job
    void setResult(motion::core::job::JobResult res) { m_result = res; }

  private:
    std::uint32_t m_id;                            //!< ID of the JobObject
    TestJobList *m_base;                      //!< Pointer to the test
    motion::core::job::JobResult m_result;    //!< result that should be returned from the job
  };


  //! @brief structure with test data
  struct TestJobData
  {
    motion::core::job::JobResult m_result;      //!< the job should return this result
    std::int32_t m_jobSectId[10];                    //!< these jobs should be in the section
  };

  static const std::uint32_t NUMBER_OF_JOBS = 4;     //!< number of jobs to be created for the tests
  static const std::uint32_t NUMBER_OF_JOBS_FOR_SET_START_SECTION = 6;   //!< number of jobs to be created for the start section tests
  static const std::uint32_t FINAL_SECTION_ID = 1000;  //!< number of the final section

  //! @brief structure for test cases
  struct TestCasesJL
  {
    const wchar_t *m_name;                      //!< name of the test case
    TestJobData m_job[NUMBER_OF_JOBS];          //!< jobs in the test case (that are put into the job list)
    std::int32_t m_runToSectId;                      //!< run to this section ID
    motion::core::job::JobResult m_result;      //!< result of the test
    motion::core::job::JobResult m_result2;     //!< result of the test
    bool m_doDump;                              //!< dump the running order?
  };


private: // methods

  HRESULT runAllTestCases(std::vector<DummyJobObject> &jobObjects);

  HRESULT runSingleTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase);
  HRESULT setupTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t &jobCnt);
  HRESULT executeTestCase(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t jobCnt);
  HRESULT checkJobSequence(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::int32_t runToSectID=-1);
  void dumpExpected(const std::map< std::int32_t, std::vector<std::uint32_t> > &expected);
  void dumpRunningOrder(const std::vector<std::uint32_t> &runningOrder);
  void removeErrorJobs(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::map< std::int32_t, std::vector<std::uint32_t> > &expected);

  //! @brief Tests an error-case in getSeqNr:
  //! Try to add a job with a sectionID not known by the section manager
  //! @param[in]   jobObject   Job Object for addJob.
  //! @return  S_OK, when the test was successful
  HRESULT testGetSeqNrError(DummyJobObject& jobObject);


  //! @brief Test for simple things.
  //! @return  S_OK, when the test was successful
  HRESULT simpleTest();

  //! @brief test FPU errors occurring in a JobObject
  //! @return success or error of test
  HRESULT testFPUErrors( );

  //! @brief test setting a start section in the joblist
  //! @return success or error of test
  HRESULT testSetStartSection();

  //! @brief set a start section runs the joblist and checks expected return values and the run order of the jobs
  //! @param[in]  startSecID      at this section id should start the joblist
  //! @param[in]  expOrder        vector with the expected job order (for an compare with the running order).
  //! @param[in]  expRes          expected result when calling setStartSection().
  //! @param[in]  jobsPerSection  number of jobs in each section. All section has the same number of jobs.
  void doSetStartSectionAndCheckRunningOrder(const motion::core::job::SectionID startSecID, const std::vector<std::uint32_t> &expOrder, const motion::core::job::JobResult expRes, const std::uint32_t jobsPerSection = 1);

  //! @brief runs the joblist and checks expected run order of the jobs
  //! @param[in]  expOrder        vector with the expected job order (for an compare with the running order).
  //! @param[in]  expRes          expected Result of runAllJobs()
  //! @param[in]  jobsPerSection  number of jobs in each section.All section has the same number of jobs.
  void runJobListAndCheckRunningOrder(const std::vector<std::uint32_t> &expOrder, const motion::core::job::JobResult expRes = motion::core::job::JobResult::STS_OK,  const std::uint32_t jobsPerSection = 1);

  //! @brief add jobs to the joblist in the parameter
  //! @param[in]  numberOfJobsToAdd    number of jobs which get added to the joblist
  //! @param[in]  startSectionID       section id of the first added job. Is incremented with each added job.
  //! @param[in]  jobObjects           vector with job objects for addJob().
  //! @return     true jobs added to list,  false error
  bool addJobsToJobList(const std::uint32_t numberOfJobsToAdd, const motion::core::job::SectionID startSectionID, std::vector<DummyJobObject> &jobObjects);


private: // data

  //! Contains the running order of the jobs. The jobs insert their ID in this vector during execution.
  std::vector<std::uint32_t> m_runningOrder;

  motion::core::job::IJobList *m_jobList;       //!< the job list to be tested
  std::vector<TestCasesJL> m_testCasesJL;      //!< Test cases
};
