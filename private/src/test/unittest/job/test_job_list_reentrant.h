#pragma once

#include <vector>
#include "xTST_Test.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_data_defs.h"


//! @class TestJobListReentrant
//! Test class for the job-list.
class TestJobListReentrant : public xTST_Test2
{
public: // methods

  //! C'tor.
  TestJobListReentrant();

  //! D'tor.
  virtual ~TestJobListReentrant() noexcept = default;

  //! Name of test.
  TEST_DECLARE_NAME("Job.JoblistReentrant");

  //! Description of test.
  TEST_DECLARE_DESCRIPTION("Test of reentrant joblist.");

  //! Timeout of test.
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  //! Responsible developer.
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);

  //! Substitute developer.
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ME);

  //! Entry method for test.
  //!
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();

  //! @brief log a job running
  //! @param[in]  jobId  the job with this ID is running
  //! @param[in]  value  the value of the work context in this job (after modifying it)
  void addJobEntry(std::uint32_t jobId, double value);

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
    DummyJobObject(std::uint32_t myId, TestJobListReentrant *base, motion::core::job::JobResult result = motion::core::job::JobResult::STS_OK) : m_id(myId), m_base(base), m_result(result) {}

    //! @brief Destructor
    virtual ~DummyJobObject() = default;

    //! @brief Job, that can be called
    //! @param[in] context   context of the job
    //! @return job result (as configured)
    motion::core::job::JobResult myJob(const motion::core::job::JobListContext &context)
    {
      auto inputPtr = motion::core::TargetIpoDistance::safeCast(context.m_input);
      auto workPtr = motion::core::TargetIpoDistance::safeCast(context.m_work);
      double value = workPtr->get() + inputPtr->get();
      workPtr->set(value);
      m_base->addJobEntry(m_id, value);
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
    TestJobListReentrant *m_base;                      //!< Pointer to the test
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
    std::int32_t m_startSectSeq;                     //!< start at this section sequence
    std::int32_t m_endSectSeq;                       //!< run to this section sequence
    motion::core::job::JobResult m_result;      //!< result of the test
    bool m_doDump;                              //!< dump the running order?
  };

  //! @brief data of the called jobs with their data
  struct RunningOrder
  {
    std::uint32_t m_jobID{};                         //!< ID of the called job
    double m_value{};                           //!< calue of the called job (after modifying it)
  };


private: // methods

  HRESULT runAllTestCases(std::vector<DummyJobObject> &jobObjects);

  HRESULT runSingleTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase);
  HRESULT setupTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t &jobCnt);
  HRESULT executeTestCase(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t jobCnt);
  HRESULT checkJobSequence(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase);
  void dumpExpected(const std::map< std::int32_t, std::vector<std::uint32_t> > &expected);
  void dumpRunningOrder(const std::vector<RunningOrder> &runningOrder);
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


private: // data

  //! Contains the running order of the jobs. The jobs insert their ID in this vector during execution.
  std::vector<RunningOrder> m_runningOrder;

  motion::core::job::IJobList *m_jobList;      //!< the job list to be tested
  std::vector<TestCasesJL> m_testCasesJL;      //!< Test cases

  const double CONTEXT_INPUT_VALUE = 1.0;      //!< input value for all test cases
  const double CONTEXT_WORK_INIT_VALUE = 3.0;  //!< initial work value for all test cases
};
