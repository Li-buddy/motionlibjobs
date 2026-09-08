#include "stdafx.h"
#include <map>
#include <string>
#include <algorithm>
#include <cmath>
#include "test_job_list_reentrant.h"
#include "job/job_list_reentrant.h"
#include "job/job_section_mgr.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

using namespace motion::core;

REGISTER_TEST(TestJobListReentrant);
REGISTER_TEST_TO_GROUP(TestJobListReentrant, JobTest);
REGISTER_TEST_TO_GROUP(TestJobListReentrant, AutoTest);


#ifdef WIN32
#define RUNNING_ON_VALGRIND 0
#else
#include "../thirdparty/valgrind.h"     // required for macro RUNNING_ON_VALGRIND
#endif



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Constructor/Destructor

TestJobListReentrant::TestJobListReentrant() : m_jobList(nullptr), m_testCasesJL({
    {L"one job per section, run all",         { {job::JobResult::STS_OK, 4, -1},                    {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1},    {job::JobResult::STS_OK, 1, -1} },    -1, -1, job::JobResult::STS_OK,                 false},
    {L"two jobs per section, run all",        { {job::JobResult::STS_OK, 3, -1},                    {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1},    {job::JobResult::STS_OK, 2, -1} },    -1, -1, job::JobResult::STS_OK,                 false},
    {L"two jobs per section B, run all",      { {job::JobResult::STS_OK, 7, -1},                    {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 7, -1},    {job::JobResult::STS_OK, 2, -1} },    -1, -1, job::JobResult::STS_OK,                 false},
    {L"job two times, run all",               { {job::JobResult::STS_OK, 1, 1, 3, 4, -1},           {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} },    -1, -1, job::JobResult::STS_OK,                 false},
    {L"job two times, run to section 2",      { {job::JobResult::STS_OK, 1, 1, 3, 4, -1},           {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} },    -1,  2, job::JobResult::STS_OK,                 false},
    {L"job two times, run to section 1",      { {job::JobResult::STS_OK, 1, 1, 3, 4, -1},           {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} },    -1,  1, job::JobResult::STS_OK,                 false},
    {L"job two times, run to section 5",      { {job::JobResult::STS_OK, 1, 1, 3, 4, -1},           {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} },    -1, -1, job::JobResult::STS_OK,                 false},
    {L"run all, return FINSHED",              { {job::JobResult::STS_CMD_FINISHED, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, -1, -1, job::JobResult::STS_CMD_FINISHED,       false},
    {L"run to section 2, return FINSHED in 3",{ {job::JobResult::STS_CMD_FINISHED, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, -1,  2, job::JobResult::STS_OK,                 false},
    {L"run to section 3, return FINSHED in 3",{ {job::JobResult::STS_CMD_FINISHED, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, -1,  3, job::JobResult::STS_CMD_FINISHED,       false},
    {L"run all, return ERROR",                { {job::JobResult::ERR_MATH, 6, 3, 3, 4, -1},         {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, -1, -1, job::JobResult::ERR_MATH,               false},
    {L"run to section 2, return FINSHED in 3",{ {job::JobResult::ERR_MATH, 6, 3, 3, 4, -1},         {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, -1,  2, job::JobResult::STS_OK,                 false},
    {L"have no jobs, run all",                { {job::JobResult::STS_OK, -1},                       {job::JobResult::STS_OK, -1},    {job::JobResult::STS_OK, -1},       {job::JobResult::STS_OK, -1} },       -1, -1, job::JobResult::STS_OK,                 false},
    {L"have no jobs, run to section 2",       { {job::JobResult::STS_OK, -1},                       {job::JobResult::STS_OK, -1},    {job::JobResult::STS_OK, -1},       {job::JobResult::STS_OK, -1} },       -1, -1, job::JobResult::STS_OK,                 false},
    {L"check for status lookahead",           { {job::JobResult::STS_LOOKAHEAD_REQUIRED, 4, -1},    {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1},    {job::JobResult::STS_OK, 1, -1} },    -1, -1, job::JobResult::STS_LOOKAHEAD_REQUIRED, false},
    {L"check for status pending",             { {job::JobResult::STS_PENDING, 4, -1},               {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1},    {job::JobResult::STS_OK, 1, -1} },    -1, -1, job::JobResult::STS_PENDING,            false},
    {L"two jobs per section, start at 3",     { {job::JobResult::STS_OK, 3, -1},                    {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1},    {job::JobResult::STS_OK, 2, -1} },     3, -1, job::JobResult::STS_OK,                 false},
    {L"job two times, start at 2, run to 2",  { {job::JobResult::STS_OK, 1, 1, 3, 4, -1},           {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} },     2,  2, job::JobResult::STS_OK,                 false},
    {L"prevent flags",                        { {job::JobResult::STS_DONT_SWITCH_DONT_FINISH, 1, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 1, -1},  {job::JobResult::STS_OK, 2, -1} },    -1, -1, job::JobResult::STS_OK,                 false},
   })
{
}



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test








HRESULT TestJobListReentrant::doTest()
{
  log(L"\n<BLUE><b>------- JobList Test -------</b></BLUE>\n");

  std::vector<DummyJobObject> jobObjects;
  for (std::uint32_t i = 0; i < NUMBER_OF_JOBS; ++i)
  {
    jobObjects.push_back(DummyJobObject(i + 1, this));
  }

  HRESULT res = runAllTestCases(jobObjects);

#ifndef WIN32
  if ( RUNNING_ON_VALGRIND == 0 )
#endif
  {
    // can't run these test cases, because Valgrind clears the FPU errors
    // res |= testFPUErrors( );
  }

  DummyJobObject test(1, this);
  res |= testGetSeqNrError(test);
  res |= simpleTest();

  log(L"\n\n<BLUE><b>------- Test end -------</b></BLUE>\n");

  return res;
}

void TestJobListReentrant::addJobEntry(std::uint32_t jobId, double value)
{
  m_runningOrder.push_back({ jobId, value });
}


HRESULT TestJobListReentrant::runAllTestCases(std::vector<DummyJobObject> &jobObjects)
{
  HRESULT result = S_OK;
  for(const auto &testCase : m_testCasesJL)
  {
    log(L"\nrunning test case '%ls' ...", testCase.m_name);

    HRESULT res = runSingleTestCase(jobObjects, testCase);
    if (res != S_OK)
    {
      result = res;
    }
    else
    {
      log(L" <DARK_GREEN><b>success.</b></DARK_GREEN>");
    }
  }

  return result;
}

HRESULT TestJobListReentrant::runSingleTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase)
{
  HRESULT result = S_OK;

  delete m_jobList;
  m_jobList = new job::JobListReentrant();

  std::uint32_t jobCnt;
  if (setupTestCase(jobObjects, testCase, jobCnt) == S_OK)
  {
    m_runningOrder.clear();
    HRESULT res = executeTestCase(jobObjects, testCase, jobCnt);
    if (res != S_OK)
    {
      result = res;
    }
    else
    {
      // do the test case again after a reset
      m_runningOrder.clear();
      res = executeTestCase(jobObjects, testCase, jobCnt);
      if (res != S_OK)
      {
        result = res;
      }
    }
  }

  delete m_jobList;
  m_jobList = nullptr;

  return result;
}

HRESULT TestJobListReentrant::setupTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t &jobCnt)
{
  HRESULT result = S_OK;
  jobCnt = 0;

  for (std::uint32_t jobIdx = 0; jobIdx < NUMBER_OF_JOBS; ++jobIdx)
  {
    std::uint32_t sectIdx = 0;
    while (testCase.m_job[jobIdx].m_jobSectId[sectIdx] >= 0)
    {
      m_jobList->addJob([self = &jobObjects[jobIdx]](const motion::core::job::JobListContext &context) { return self->myJob(context); }, "DummyJobObject::myJob()", testCase.m_job[jobIdx].m_jobSectId[sectIdx]);
      jobCnt++;
      sectIdx++;
    }
    jobObjects[jobIdx].setResult(testCase.m_job[jobIdx].m_result);
  }

  return result;
}

HRESULT TestJobListReentrant::executeTestCase(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t jobCnt)
{
  HRESULT result = S_OK;

  // the function finishedAllJobs() should return true (because there are no jobs)
  if (!m_jobList->finishedAllJobs())
  {
    error(L"\n  Test %ls: finishedAllJobs() returned false, although there are no jobs!", testCase.m_name);
    result = E_FAIL;
  }
  log(L"\n  test registered %u jobs...", jobCnt);

  // create the context
  job::JobListContext context;
  TargetIpoDistance inputValue(CONTEXT_INPUT_VALUE);
  TargetIpoDistance workValue(CONTEXT_WORK_INIT_VALUE);
  context.m_input = &inputValue;
  context.m_work = &workValue;

  if ((testCase.m_startSectSeq < 0) && (testCase.m_endSectSeq < 0))
  {
    job::JobResult res = m_jobList->runAllJobs(context);
    if (res != testCase.m_result)
    {
      error(L"\n  Test %ls: unexpected result from running all jobs (expected 0x%x, found 0x%x)!", testCase.m_name, testCase.m_result, res);
      result = E_FAIL;
    }
  }
  else
  {
    auto startSeq = (testCase.m_startSectSeq < 0) ? job::NO_SECTION_FINISHED : testCase.m_startSectSeq;
    auto endSeq = (testCase.m_endSectSeq < 0) ? job::LAST_SECTION_FINISHED : testCase.m_endSectSeq;

    job::JobResult res = m_jobList->runJobsBySecSeq(context, startSeq, endSeq);
    if (res != testCase.m_result)
    {
      error(L"\n  Test %ls: unexpected result from running jobs from section %d to section %d (expected 0x%x, found 0x%x)!", testCase.m_name, testCase.m_startSectSeq, testCase.m_endSectSeq, testCase.m_result, res);
      result = E_FAIL;
    }
  }

  if (checkJobSequence(jobObjects, testCase) != S_OK)
  {
    result = E_FAIL;
  }

  return result;
}

void TestJobListReentrant::removeErrorJobs(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::map< std::int32_t, std::vector<std::uint32_t> > &expected)
{
  for (auto it = expected.begin(); it != expected.end(); ++it)
  {
    for (auto it2 = it->second.begin(); it2 != it->second.end(); ++it2)
    {
      for (std::uint32_t jobIdx = 0; jobIdx < NUMBER_OF_JOBS; ++jobIdx)
      {
        if (jobObjects[jobIdx].getId() == *it2)
        {
          if (jobStatusFailed(testCase.m_job[jobIdx].m_result))
          {
            {
              auto next = it;
              ++next;
              expected.erase(next, expected.end());
            }

            if (it2 != it->second.end())
            {
              auto next = it2;
              ++next;
              it->second.erase(next, it->second.end());
            }
          }
          break;
        }
      }
      if (it->second.empty())
      {
        break;
      }
    }
  }
}


HRESULT TestJobListReentrant::testGetSeqNrError(DummyJobObject& jobObject)
{
  HRESULT result = S_OK;

  log(L"\nTest error - section not found...");

  delete m_jobList;
  m_jobList = new job::JobListReentrant();

  job::SectionManager::getMgr()->readSectionSequence("TST_Input");

  // If you add a new job increase this number here by one otherwise you get a ERR_SECTION_NOT_FOUND
  job::JobResult jobResult = m_jobList->addJob([self = &jobObject](const motion::core::job::JobListContext &context) { return self->myJob(context); }, "TestError::getName()", 124);
  
  if (jobResult != job::JobResult::ERR_SECTION_NOT_FOUND)
  {
    error(L"The expected error %x did not return. Actual %x", job::JobResult::ERR_SECTION_NOT_FOUND, jobResult);
    result = S_FALSE;
  }
  else
  {
    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }

  job::SectionManager::getMgr()->readSectionSequence(nullptr);

  delete m_jobList;
  m_jobList = nullptr;

  return result;
}

HRESULT TestJobListReentrant::checkJobSequence(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase)
{
  // expect, that every job call increased the work value by the init value
  double work = CONTEXT_WORK_INIT_VALUE;
  for (const auto &entry : m_runningOrder)
  {
    work += CONTEXT_INPUT_VALUE;      // every job increases the work value with the input value
    if (fabs(entry.m_value - work) > 1E-5)
    {
      error(L"\nUnexpected value at entry %3d (%0.1f); expected value %0.1f!", entry.m_jobID, entry.m_value, work);
      log(L"\n  Basic data:");
      dumpRunningOrder(m_runningOrder);
      log(L"\n  ");
      return E_FAIL;
    }
  }

  std::map< std::int32_t, std::vector<std::uint32_t> > expected;
  std::map< std::int32_t, std::vector<std::uint32_t> > expCopy;
  auto startSectSeq = (testCase.m_startSectSeq < 0) ? 0 : testCase.m_startSectSeq;

  for (std::uint32_t jobIdx = 0; jobIdx < NUMBER_OF_JOBS; ++jobIdx)
  {
    std::uint32_t sectIdx = 0;
    while (testCase.m_job[jobIdx].m_jobSectId[sectIdx] >= 0)
    {
      if (testCase.m_job[jobIdx].m_jobSectId[sectIdx] >= startSectSeq)
      {
        expected[testCase.m_job[jobIdx].m_jobSectId[sectIdx]].push_back(jobObjects[jobIdx].getId());
      }
      sectIdx++;
    }
  }

  // now remove the first and all following sections, that return an error
  removeErrorJobs(jobObjects, testCase, expected);

  // make a copy, so we can dump the original later
  expCopy = expected;

  if (testCase.m_doDump)
  {
    log(L"\n  Basic data:");
    dumpRunningOrder(m_runningOrder);
    dumpExpected(expCopy);
    log(L"\n  ");
  }

  // special case: the job list is empty
  if (expected.empty())
  {
    if (!m_runningOrder.empty())
    {
      error(L"\n  there were no jobs expected, but the job with id %u was run!\n", m_runningOrder.front());
      return E_FAIL;
    }
    return S_OK;
  }

  // when we did run all sections, set here to correct end sectionID
  auto endSectSeq = (testCase.m_endSectSeq < 0) ? expected.crbegin()->first : testCase.m_endSectSeq;

  // make a copy to work with
  std::vector<RunningOrder> runningOrder = m_runningOrder;

  // now check for every section (in increasing sequence), if all jobs of this section have been executed
  for (auto &jobsInSect : expected)
  {
    while (!runningOrder.empty())
    {
      // try to find the jobID from the running order in the expected array of the current section
      std::vector<std::uint32_t>::iterator it = std::find(jobsInSect.second.begin(), jobsInSect.second.end(), runningOrder.front().m_jobID);
      if (it != jobsInSect.second.end())
      {
        // found the JobID --> now indicate that this job have been run by setting this ID to -1 in the expected map and remove it from the running order
        *it = static_cast<std::uint32_t>(-1);
        runningOrder.erase(runningOrder.begin());
      }
      else
      {
        // the JobID was not found in this section
        // we assume, that all jobs of this section were completed --> go to the next section and check there
        break;
      }
    }

    // check, if all jobs int the section have been run
    for (auto &jid : jobsInSect.second)
    {
      if (jid != static_cast<std::uint32_t>(-1))
      {
        if (runningOrder.empty())
        {
          error(L"\n  the job with id %u should be executed in section with id %d, but no job was executed!\n",
            jid, jobsInSect.first);
        }
        else
        {
          error(L"\n  the job with id %u should be executed in section with id %d, but we found job with id %u!\n",
            jid, jobsInSect.first, runningOrder.front().m_jobID);
        }
        log(L"\n  Basic data:");
        dumpRunningOrder(m_runningOrder);
        dumpExpected(expCopy);
        log(L"\n  Work data:");
        dumpRunningOrder(runningOrder);
        dumpExpected(expected);
        return E_FAIL;
      }
    }

    // break we checked the last run section
    if (jobsInSect.first == endSectSeq)
    {
      break;
    }
  }

  // now, the running order should be empty
  if (!runningOrder.empty())
  {
    error(L"\n  we expect, that all jobs were done, be job with id %u was run additionally!\n", runningOrder.front());
    log(L"\n  Basic data:");
    dumpRunningOrder(m_runningOrder);
    dumpExpected(expCopy);
    log(L"\n  Work data:");
    dumpRunningOrder(runningOrder);
    dumpExpected(expected);
    return E_FAIL;
  }

  return S_OK;
}

void TestJobListReentrant::dumpExpected(const std::map< std::int32_t, std::vector<std::uint32_t> > &expected)
{
  log(L"\n    Expected: ");
  for (auto &jobsInSect : expected)
  {
    log(L"\n      Section ID %3d: ", jobsInSect.first);
    for (auto &jobID : jobsInSect.second)
    {
      log(L" %3d", jobID);
    }
  }
}


void TestJobListReentrant::dumpRunningOrder(const std::vector<RunningOrder> &runningOrder)
{
  log(L"\n    Running order: ");
  for (auto &job : runningOrder)
  {
    log(L" %3d (%0.1f)", job.m_jobID, job.m_value);
  }
}

HRESULT TestJobListReentrant::testFPUErrors( )
{
  // create the context
  job::JobListContext context;
  TargetIpoDistance inputValue(3.0);
  TargetIpoDistance workValue(0.0);
  context.m_input = &inputValue;
  context.m_work = &workValue;

  delete m_jobList;
  m_jobList = new job::JobListReentrant( );
  log( L"\nTry to run a job with divide by zero error (expect error in result)... " );
  m_jobList->addJob( [] (const motion::core::job::JobListContext& /*context*/) { double a = 0.0; double b = 3 / a; (void)b; return job::JobResult::STS_OK; }, "TestJobListReentrant::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs(context), L"\nExpected FPU error!", job::JobResult::ERR_FPU_DIV_BY_ZERO );

  delete m_jobList;
  m_jobList = new job::JobListReentrant( );
  log( L"\nTry to run a job with inexact error (expect success in result)... " );
  m_jobList->addJob( [] (const motion::core::job::JobListContext& /*context*/) { float a = 1.1f; float b = 1.2f; float c = a * b * 1.3f; (void)c; return job::JobResult::STS_OK; }, "TestJobListReentrant::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs(context), L"\nExpected success!", job::JobResult::STS_OK );

  delete m_jobList;
  m_jobList = new job::JobListReentrant( );
  log( L"\nTry to run a job with invalid error (expect error in result)... " );
  m_jobList->addJob( [] (const motion::core::job::JobListContext& /*context*/) { double a = -1; double b = std::sqrt( a ); (void)b; return job::JobResult::STS_OK; }, "TestJobListReentrant::testFPUErrors( )", 1 );      // cppcheck-suppress invalidFunctionArg ; Accepted: test should create a FPU exception
  LOG_TEST_RESULT( m_jobList->runAllJobs(context), L"\nExpected FPU error!", job::JobResult::ERR_FPU_INVALID );

  delete m_jobList;
  m_jobList = new job::JobListReentrant( );
  log( L"\nTry to run a job with underflow error (expect success in result)... " );
  m_jobList->addJob( [] (const motion::core::job::JobListContext& /*context*/) { double a = DBL_MIN; float c = static_cast<float>( a ); return (c==0.0) ? job::JobResult::STS_OK : job::JobResult::ERR_MATH; }, "TestJobListReentrant::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs(context), L"\nExpected success!", job::JobResult::STS_OK );

  delete m_jobList;
  m_jobList = new job::JobListReentrant( );
  log( L"\nTry to run a job with overflow error (expect error in result)... " );
  m_jobList->addJob( [] (const motion::core::job::JobListContext& /*context*/) { double a = DBL_MAX; float c = static_cast<float>( a ); (void)c; return job::JobResult::STS_OK; }, "TestJobListReentrant::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs(context), L"\nExpected FPU error!", job::JobResult::ERR_FPU_OVERFLOW );

  log( L"\nExpected ErrorJobName == TestJobListReentrant::testFPUErrors( ) ..." );
  LOG_TEST_RESULT( m_jobList->getErrJobName().compare("TestJobListReentrant::testFPUErrors( )"), L"\n didn't occur", 0 );

  delete m_jobList;
  m_jobList = nullptr;

  return S_OK;
}

HRESULT TestJobListReentrant::simpleTest()
{
  log(L"\n\n<u>Simple test for TestJobListReentrant:</u>");

  job::JobListReentrant jobList;

  log(L"\nTry run createNew()...");
  auto dummy = jobList.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;
  dummy = nullptr;

  log(L"\nTry run getID()...");
  const char* id = jobList.getID();
  if (strcmp(id, "motion::core::JobListReentrant") != 0)
  {
    error(L"getID() returned wrong ID for JobListReentrant, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nRun some base methods with constant return values...");
  LOG_TEST_RESULT(jobList.getLastFinishedSectionSeq(), L"\nUnexpected result from getLastFinishedSectionSeq()!", job::LAST_SECTION_FINISHED);
  LOG_TEST_RESULT(jobList.getStartSection(), L"\nUnexpected result from getStartSection()!", 0);

  log(L"\nTry methods of the non-reentrant job list...");
  LOG_TEST_RESULT(jobList.addJob([]() { return job::JobResult::STS_OK; }, "TestJobListReentrant::simpleTest( )", 1), L"\nExpected error from using methods of the non-reentrant job list!", job::JobResult::ERR_INVALID_JOBLIST);
  LOG_TEST_RESULT(jobList.runAllJobs(), L"\nExpected error from using methods of the non-reentrant job list!", job::JobResult::ERR_INVALID_JOBLIST);
  LOG_TEST_RESULT(jobList.runJobsBySecSeq(100), L"\nExpected error from using methods of the non-reentrant job list!", job::JobResult::ERR_INVALID_JOBLIST);
  LOG_TEST_RESULT(jobList.setStartSection(100), L"\nExpected error from using methods of the non-reentrant job list!", job::JobResult::ERR_INVALID_JOBLIST);

  return S_OK;
}
