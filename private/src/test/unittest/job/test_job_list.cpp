#include "stdafx.h"
#include <map>
#include <string>
#include <algorithm>
#include <cmath>
#include "test_job_list.h"
#include "job/job_list.h"
#include "job/job_section_mgr.h"
#include "motion/jobs/defines/job_section_defs.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

using namespace motion::core;

REGISTER_TEST(TestJobList);
REGISTER_TEST_TO_GROUP(TestJobList, JobTest);
REGISTER_TEST_TO_GROUP(TestJobList, AutoTest);


#ifdef WIN32
#define RUNNING_ON_VALGRIND 0
#else
#include "../thirdparty/valgrind.h"     // required for macro RUNNING_ON_VALGRIND
#endif



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Constructor/Destructor

TestJobList::TestJobList() : m_jobList(nullptr), m_testCasesJL({
    {L"one job per section, run all",    { {job::JobResult::STS_OK, 4, -1}, {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 1, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"two jobs per section, run all",   { {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"two jobs per section B, run all", { {job::JobResult::STS_OK, 7, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 7, -1}, {job::JobResult::STS_OK, 2, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"job two times, run all",          { {job::JobResult::STS_OK, 1, 1, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"job two times, run to section 2", { {job::JobResult::STS_OK, 1, 1, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} }, 2, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"job two times, run to section 1", { {job::JobResult::STS_OK, 1, 1, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} }, 1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"job two times, run to section 5", { {job::JobResult::STS_OK, 1, 1, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 2, 2, -1}, {job::JobResult::STS_OK, 2, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"run all, return FINSHED",         { {job::JobResult::STS_CMD_FINISHED, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, -1, job::JobResult::STS_CMD_FINISHED, job::JobResult::STS_OK, false},
    {L"run to section 2, return FINSHED in 3",{ {job::JobResult::STS_CMD_FINISHED, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, 2, job::JobResult::STS_OK, job::JobResult::STS_CMD_FINISHED, false},
    {L"run to section 3, return FINSHED in 3",{ {job::JobResult::STS_CMD_FINISHED, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, 3, job::JobResult::STS_CMD_FINISHED, job::JobResult::STS_CMD_FINISHED, false},
    {L"run all, return ERROR",           { {job::JobResult::ERR_MATH, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, -1, job::JobResult::ERR_MATH, job::JobResult::STS_OK, false},
    {L"run to section 2, return FINSHED in 3",{ {job::JobResult::ERR_MATH, 6, 3, 3, 4, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 3, 1, -1}, {job::JobResult::STS_OK, 2, 3, -1} }, 2, job::JobResult::STS_OK, job::JobResult::ERR_MATH, false},
    {L"have no jobs, run all",           { {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"have no jobs, run to section 2",  { {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {nullptr, { {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1}, {job::JobResult::STS_OK, -1} }, -1, job::JobResult::STS_OK, job::JobResult::STS_OK, false},
    {L"check for status lookahead",    { {job::JobResult::STS_LOOKAHEAD_REQUIRED, 4, -1}, {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 1, -1} }, -1, job::JobResult::STS_LOOKAHEAD_REQUIRED, job::JobResult::STS_LOOKAHEAD_REQUIRED, false },
    {L"check for status pending",      { {job::JobResult::STS_PENDING, 4, -1}, {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 1, -1} }, -1, job::JobResult::STS_PENDING, job::JobResult::STS_PENDING, false},
    {L"check for status insert command", { {job::JobResult::STS_INSERT_CMD, 4, -1}, {job::JobResult::STS_OK, 3, -1}, {job::JobResult::STS_OK, 2, -1}, {job::JobResult::STS_OK, 1, -1} }, -1, job::JobResult::STS_INSERT_CMD, job::JobResult::STS_INSERT_CMD, false},
  })
{
}



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test








HRESULT TestJobList::doTest()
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
    res |= testFPUErrors( );
  }

  DummyJobObject test(1, this);
  res |= testGetSeqNrError(test);

  res |= simpleTest();

  res |= testSetStartSection();

  log(L"\n\n<BLUE><b>------- Test end -------</b></BLUE>\n");

  return res;
}

void TestJobList::addJobEntry(std::uint32_t jobId)
{
  m_runningOrder.push_back(jobId);
}


HRESULT TestJobList::runAllTestCases(std::vector<DummyJobObject> &jobObjects)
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

HRESULT TestJobList::runSingleTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase)
{
  HRESULT result = S_OK;

  delete m_jobList;
  m_jobList = new job::JobList();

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
      m_jobList->resetJobListExecution();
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

HRESULT TestJobList::setupTestCase(std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t &jobCnt)
{
  HRESULT result = S_OK;
  jobCnt = 0;

  for (std::uint32_t jobIdx = 0; jobIdx < NUMBER_OF_JOBS; ++jobIdx)
  {
    std::uint32_t sectIdx = 0;
    while (testCase.m_job[jobIdx].m_jobSectId[sectIdx] >= 0)
    {
      m_jobList->addJob([self = &jobObjects[jobIdx]]() { return self->myJob(); }, "DummyJobObject::myJob()", testCase.m_job[jobIdx].m_jobSectId[sectIdx]);
      jobCnt++;
      sectIdx++;
    }
    jobObjects[jobIdx].setResult(testCase.m_job[jobIdx].m_result);
  }

  return result;
}

HRESULT TestJobList::executeTestCase(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::uint32_t jobCnt)
{
  HRESULT result = S_OK;

  if (jobCnt > 0)
  {
    // the function finishedAllJobs() should return false
    if (m_jobList->finishedAllJobs())
    {
      error(L"\n  Test %ls: finishedAllJobs() returned true, although we did not run any jobs!", testCase.m_name);
      result = E_FAIL;
    }
  }
  else
  {
    // the function finishedAllJobs() should return true (because there are no jobs)
    if (!m_jobList->finishedAllJobs())
    {
      error(L"\n  Test %ls: finishedAllJobs() returned false, although there are no jobs!", testCase.m_name);
      result = E_FAIL;
    }
  }

  if (testCase.m_runToSectId < 0)
  {
    job::JobResult res = m_jobList->runAllJobs();
    if (res != testCase.m_result)
    {
      error(L"\n  Test %ls: unexpected result from running all jobs (expected 0x%x, found 0x%x)!", testCase.m_name, testCase.m_result, res);
      result = E_FAIL;
    }
  }
  else
  {
    job::JobResult res = m_jobList->runJobsBySecSeq(testCase.m_runToSectId);
    if (res != testCase.m_result)
    {
      error(L"\n  Test %ls: unexpected result from running jobs to section id %d (expected 0x%x, found 0x%x)!", testCase.m_name, testCase.m_runToSectId, testCase.m_result, res);
      result = E_FAIL;
    }
    if (static_cast<std::int32_t>(m_jobList->getLastFinishedSectionSeq()) != testCase.m_runToSectId )
    {
      error( L"\n  Test %ls: unexpected LastFinishedSectionSeq from running jobs to section id %d (expected 0x%x, found 0x%x)!", testCase.m_name, testCase.m_runToSectId, testCase.m_runToSectId, m_jobList->getLastFinishedSectionSeq() );
      result = E_FAIL;
    }
    if (checkJobSequence(jobObjects, testCase, testCase.m_runToSectId) != S_OK)
    {
      result = E_FAIL;
    }

    // run remaining jobs
    res = m_jobList->runJobsBySecSeq(FINAL_SECTION_ID);
    if (res != testCase.m_result2)
    {
      error(L"\n  Test %ls: unexpected result from running jobs after section id %d (expected 0x%x, found 0x%x)!", testCase.m_name, testCase.m_runToSectId, testCase.m_result2, res);
      result = E_FAIL;
    }
  }

  // the function finishedAllJobs() should return true, when there was no error
  if (jobStatusSucceeded(testCase.m_result) &&
      jobStatusSucceeded(testCase.m_result2) &&
      !m_jobList->finishedAllJobs() &&
      (testCase.m_result != job::JobResult::STS_LOOKAHEAD_REQUIRED) &&
      (testCase.m_result != job::JobResult::STS_PENDING) &&
      (testCase.m_result != job::JobResult::STS_INSERT_CMD))
  {
    error(L"\n  Test %ls: finishedAllJobs() returned false, although we done all!", testCase.m_name);
    result = E_FAIL;
  }

  if (checkJobSequence(jobObjects, testCase) != S_OK)
  {
    result = E_FAIL;
  }

  return result;
}

void TestJobList::removeErrorJobs(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::map< std::int32_t, std::vector<std::uint32_t> > &expected)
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


HRESULT TestJobList::testGetSeqNrError(DummyJobObject& jobObject)
{
  HRESULT result = S_OK;

  log(L"\nTest error - section not found...");

  delete m_jobList;
  m_jobList = new job::JobList();

  job::SectionManager::getMgr()->readSectionSequence("TST_Input");

  // If you add a new job increase this number here by one otherwise you get a ERR_SECTION_NOT_FOUND
  job::JobResult jobResult = m_jobList->addJob([self = &jobObject]() { return self->myJob(); }, "TestError::getName()", 125);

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

HRESULT TestJobList::checkJobSequence(const std::vector<DummyJobObject> &jobObjects, const TestCasesJL &testCase, std::int32_t runToSectID)
{
  std::map< std::int32_t, std::vector<std::uint32_t> > expected;
  std::map< std::int32_t, std::vector<std::uint32_t> > expCopy;

  for (std::uint32_t jobIdx = 0; jobIdx < NUMBER_OF_JOBS; ++jobIdx)
  {
    std::uint32_t sectIdx = 0;
    while (testCase.m_job[jobIdx].m_jobSectId[sectIdx] >= 0)
    {
      expected[testCase.m_job[jobIdx].m_jobSectId[sectIdx]].push_back(jobObjects[jobIdx].getId());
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
  if (runToSectID < 0)
  {
    runToSectID = expected.crbegin()->first;
  }

  // make a copy to work with
  std::vector<std::uint32_t> runningOrder = m_runningOrder;

  // now check for every section (in increasing sequence), if all jobs of this section have been executed
  for (auto &jobsInSect : expected)
  {
    while (!runningOrder.empty())
    {
      // try to find the jobID from the running order in the expected array of the current section
      std::vector<std::uint32_t>::iterator it = std::find(jobsInSect.second.begin(), jobsInSect.second.end(), runningOrder.front());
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
            jid, jobsInSect.first, runningOrder.front());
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
    if (jobsInSect.first == runToSectID)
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

void TestJobList::dumpExpected(const std::map< std::int32_t, std::vector<std::uint32_t> > &expected)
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


void TestJobList::dumpRunningOrder(const std::vector<std::uint32_t> &runningOrder)
{
  log(L"\n    Running order: ");
  for (auto &jobID : runningOrder)
  {
    log(L" %3d", jobID);
  }
}

HRESULT TestJobList::testFPUErrors( )
{
  delete m_jobList;
  m_jobList = new job::JobList( );
  log( L"\nTry to run a job with divide by zero error (expect error in result)... " );
  m_jobList->addJob( [] ( ) { double a = 0.0; double b = 3 / a; (void)b; return job::JobResult::STS_OK; }, "TestJobList::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs( ), L"\nExpected FPU error!", job::JobResult::ERR_FPU_DIV_BY_ZERO );

  delete m_jobList;
  m_jobList = new job::JobList( );
  log( L"\nTry to run a job with inexact error (expect success in result)... " );
  m_jobList->addJob( [] ( ) { float a = 1.1f; float b = 1.2f; float c = a * b * 1.3f; (void)c; return job::JobResult::STS_OK; }, "TestJobList::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs( ), L"\nExpected success!", job::JobResult::STS_OK );

  delete m_jobList;
  m_jobList = new job::JobList( );
  log( L"\nTry to run a job with invalid error (expect error in result)... " );
  m_jobList->addJob( [] ( ) { double a = -1; double b = std::sqrt( a ); (void)b; return job::JobResult::STS_OK; }, "TestJobList::testFPUErrors( )", 1 );      // cppcheck-suppress invalidFunctionArg ; Accepted: test should create a FPU exception
  LOG_TEST_RESULT( m_jobList->runAllJobs( ), L"\nExpected FPU error!", job::JobResult::ERR_FPU_INVALID );

  delete m_jobList;
  m_jobList = new job::JobList( );
  log( L"\nTry to run a job with underflow error (expect success in result)... " );
  m_jobList->addJob( [] () { double a = DBL_MIN; float c = static_cast<float>( a ); return (c == 0.0) ? job::JobResult::STS_OK : job::JobResult::ERR_MATH; }, "TestJobList::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs( ), L"\nExpected success!", job::JobResult::STS_OK );

  delete m_jobList;
  m_jobList = new job::JobList( );
  log( L"\nTry to run a job with overflow error (expect error in result)... " );
  m_jobList->addJob( [] ( ) { double a = DBL_MAX; float c = static_cast<float>( a ); (void)c; return job::JobResult::STS_OK; }, "TestJobList::testFPUErrors( )", 1 );
  LOG_TEST_RESULT( m_jobList->runAllJobs( ), L"\nExpected FPU error!", job::JobResult::ERR_FPU_OVERFLOW );

  log( L"\nExpected ErrorJobName == TestJobList::testFPUErrors( ) ..." );
  LOG_TEST_RESULT( m_jobList->getErrJobName().compare("TestJobList::testFPUErrors( )"), L"\n didn't occur", 0 );

  delete m_jobList;
  m_jobList = nullptr;

  return S_OK;
}

HRESULT TestJobList::simpleTest()
{
  log(L"\n\n<u>Simple test for TestJobList:</u>");

  motion::core::job::JobList jobList;

  log(L"\nTry run createNew()...");
  auto dummy = jobList.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;
  dummy = nullptr;

  log(L"\nTry run getID()...");
  const char* id = jobList.getID();
  if (strcmp(id, "motion::core::JobList") != 0)
  {
    error(L"getID() returned wrong ID for JobList, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nRead Try run getID()...");

  log(L"\nTry methods of the reentrant job list...");
  job::JobListContext context;
  LOG_TEST_RESULT(jobList.addJob([](const job::JobListContext& /*context*/) { return job::JobResult::STS_OK; }, "TestJobListReentrant::simpleTest( )", 1), L"\nExpected error from using methods of the reentrant job list!", job::JobResult::ERR_INVALID_JOBLIST);
  LOG_TEST_RESULT(jobList.runAllJobs(context), L"\nExpected error from using methods of the reentrant job list!", job::JobResult::ERR_INVALID_JOBLIST);
  LOG_TEST_RESULT(jobList.runJobsBySecSeq(context,100), L"\nExpected error from using methods of the reentrant job list!", job::JobResult::ERR_INVALID_JOBLIST);

  return S_OK;
}

void TestJobList::doSetStartSectionAndCheckRunningOrder(const motion::core::job::SectionID startSecID, const std::vector<std::uint32_t> &expOrder, const job::JobResult expRes, std::uint32_t jobsPerSection)
{
  LOG_TEST_RESULT(m_jobList->setStartSection(startSecID), L"\n\n STS_OK", expRes);
  if (expRes == job::JobResult::STS_OK)
  {
    runJobListAndCheckRunningOrder(expOrder, expRes, jobsPerSection);
  }
}

void TestJobList::runJobListAndCheckRunningOrder(const std::vector<std::uint32_t> &expOrder, const motion::core::job::JobResult expRes, const std::uint32_t jobsPerSection)
{
  m_runningOrder.clear();
  LOG_TEST_RESULT(m_jobList->runAllJobs(), L"\n\n Error: result of runAllJobs()", expRes);

  std::uint32_t orderIdx = 0;
  bool allFound = true;
  //check if all expected jobs are in the correct section. Within a section jobs can be executed in any order.
  for (const auto &expected : expOrder)
  {
    bool found = false;
    std::uint32_t modulo = orderIdx % jobsPerSection;

    //Check if the expected job was running in its section
    for (std::uint32_t jobIdx = 0; (jobIdx < jobsPerSection) || (found == false) ; ++jobIdx)
    {
      std::uint32_t runOrderIdx = orderIdx + jobIdx - modulo;
      if (runOrderIdx >= m_runningOrder.size())      // cppcheck-suppress [compareValueOutOfTypeRangeError,unsignedPositive] ; False positive: m_runningOrder is filled in the jobs
      {
        break;
      }
      
      if (m_runningOrder[runOrderIdx] == expected)
      {
        found = true;
        break;
      }
    }

    if (found == false)
    {
      allFound = false;
      break;
    }

    orderIdx++;
  }

  LOG_TEST_RESULT((allFound == true) ? true : false, L"\n job runnig order is wrong", true);

  //dumpRunningOrder(m_runningOrder);
}

bool TestJobList::addJobsToJobList(const std::uint32_t numberOfJobsToAdd, const motion::core::job::SectionID startSectionID, std::vector<DummyJobObject> &jobObjects)
{
  if (numberOfJobsToAdd > jobObjects.size())
  {
    return false;
  }
  //add jobs to m_jobList. In each section is just one job.
  job::SectionID sectionID = startSectionID;
  for (std::uint32_t jobIdx = 0; jobIdx < numberOfJobsToAdd ; ++jobIdx, ++sectionID )
  {
    m_jobList->addJob([self = &jobObjects[jobIdx]]() { return self->myJob(); }, "DummyJobObject::myJob()", sectionID);
  }

  return true;
}

HRESULT TestJobList::testSetStartSection()
{
  log(L"\n\n<u>Test setting a start section in the joblist:</u>\n");

  job::JobResult res;
  job::SectionID sectionID;
  delete m_jobList;
  m_jobList = new job::JobList();
  std::vector<std::string> sectionSeq;
  std::vector<std::uint32_t> expectOrder;
  std::vector<DummyJobObject> jobObjects;

  // runAllTestCases() has damaged JobObjects. We have to make it new 
  jobObjects.clear();
  for (std::uint32_t i = 0; i < NUMBER_OF_JOBS_FOR_SET_START_SECTION; ++i)
  {
    jobObjects.push_back(DummyJobObject(i + 1, this));
  }

  log(L"\nError test: Try to set start section when joblist is empty ...");
  sectionID = 0;
  LOG_TEST_RESULT(m_jobList->setStartSection(sectionID), L"\n Expected ERR_JOB_NOT_FOUND", job::JobResult::ERR_SECTION_NOT_FOUND);


  sectionSeq.push_back("section_1");
  sectionSeq.push_back("section_2");
  job::SectionManager::getMgr()->readSectionSequence(sectionSeq);
  log(L"\nError test: Try to set start section when joblist is empty, a user section sequence is set and sectionId is less than existing sections ...");
  sectionID = 0;
  LOG_TEST_RESULT(m_jobList->setStartSection(sectionID), L"\n Expected ERR_SECTION_NOT_LISTED", job::JobResult::ERR_SECTION_NOT_LISTED);

  log(L"\nError test: Try to set start section when joblist is empty, a user section sequence is set and sectionId is bigger than existing sections ...");
  sectionID = FINAL_SECTION_ID + 1;
  LOG_TEST_RESULT(m_jobList->setStartSection(sectionID), L"\n Expected ERR_SECTION_NOT_FOUND", job::JobResult::ERR_SECTION_NOT_FOUND);
  //This is very importend. At the End of the test the modified job sections sequenz must be set to default. 
  res = job::SectionManager::getMgr()->readSectionSequence(nullptr);
  if (res != job::JobResult::STS_OK)
  { //Error during readSectionSequence(nullptr). Job section sequence couldn't reset to default.
    return S_FALSE;
  }

  log(L"\nTest: Try to set the start section before the first section (section ID = 0) ...");
  delete m_jobList;
  m_jobList = new job::JobList();
  //add to joblist 3 sections (1,2,3). In each section is just one job.
  addJobsToJobList(3, 1, jobObjects);
  sectionID = 0;
  expectOrder.clear();
  expectOrder = {1,2,3};
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::STS_OK);
  log(L"\nTest: Reset the job list. Expect the same order like the testcase before...");
  m_jobList->resetJobListExecution();
  runJobListAndCheckRunningOrder(expectOrder);
  log(L"\nTest: Run joblist without resetJobListExecution(). No jobs should be runnig, because all jobs are finished... ");
  expectOrder.clear();
  runJobListAndCheckRunningOrder(expectOrder);

  log(L"\nTest: Try to set the start section at the first section (section ID = 1) ...");
  delete m_jobList;
  m_jobList = new job::JobList();
  //add to joblist 3 sections (1,2,3). In each section is just one job
  addJobsToJobList(3, 1, jobObjects);
  sectionID = 1;
  expectOrder.clear();
  expectOrder = {1,2,3};
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::STS_OK);
  log(L"\nTest: Reset the job list. Expect the same order like the testcase before...");
  m_jobList->resetJobListExecution();
  runJobListAndCheckRunningOrder(expectOrder);
  log(L"\nTest: Run joblist without resetJobListExecution(). No jobs should be runnig, because all jobs are finished... ");
  expectOrder.clear();
  runJobListAndCheckRunningOrder(expectOrder);

  log(L"\nTest: Try to set the start section behind the first section and before last section (section ID = 2) ...");
  delete m_jobList;
  m_jobList = new job::JobList();
  //add to joblist 3 sections (1,2,3). In each section is just one job
  addJobsToJobList(3, 1, jobObjects);
  sectionID = 2;
  expectOrder.clear();
  expectOrder = {2,3};
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::STS_OK);
  log(L"\nTest: Reset the job list. Expect the same order like the testcase before...");
  m_jobList->resetJobListExecution();
  runJobListAndCheckRunningOrder(expectOrder);
  log(L"\nTest: Run joblist without resetJobListExecution(). No jobs should be runnig, because all jobs are finished... ");
  expectOrder.clear();
  runJobListAndCheckRunningOrder(expectOrder);

  log(L"\nTest: Try to set the start section at the last section (section ID = 3) ...");
  delete m_jobList;
  m_jobList = new job::JobList();
  //add to joblist 3 sections (1,2,3). In each section is just one job
  addJobsToJobList(3, 1, jobObjects);
  sectionID = 3;
  expectOrder.clear();
  expectOrder = {3};
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::STS_OK);
  log(L"\nTest: Reset the job list. Expect the same order like the testcase before...");
  m_jobList->resetJobListExecution();
  runJobListAndCheckRunningOrder(expectOrder);
  log(L"\nTest: Run joblist without resetJobListExecution(). No jobs should be runnig, because all jobs are finished... ");
  expectOrder.clear();
  runJobListAndCheckRunningOrder(expectOrder);

  log(L"\nTest: Error case: Try to set the start section behind the last section (section ID = 4) ...");
  delete m_jobList;
  m_jobList = new job::JobList();
  //add to joblist 3 sections (1,2,3). In each section is just one job
  addJobsToJobList(3, 1, jobObjects);

  sectionID = 4;
  expectOrder.clear();
  expectOrder = {1,2,3}; //The setStartSection() returns an error and do not a new startection
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::ERR_SECTION_NOT_FOUND);
  log(L"\nTest: Reset the job list. Expect the same order like the testcase before...");
  m_jobList->resetJobListExecution();
  runJobListAndCheckRunningOrder(expectOrder);
  log(L"\nTest: Run joblist without resetJobListExecution(). No jobs should be runnig, because all jobs are finished... ");
  expectOrder.clear();
  runJobListAndCheckRunningOrder(expectOrder);

  log(L"\nTest: Add 2 jobs per section. Set the start section at the first section (section ID = 1) ...");
  //Section 1 includes job 1 and 2 ; Section 2 includes job 3 and 4 ; Section 3 includes job 5 and 6 
  delete m_jobList;
  m_jobList = new job::JobList();
  //add to joblist 3 sections (1,2,3). In each section are 2 jobs.
  job::SectionID sectIdx = 1;
  for (std::uint32_t jobIdx = 0; jobIdx < NUMBER_OF_JOBS_FOR_SET_START_SECTION; ++jobIdx)
  {
    m_jobList->addJob([self = &jobObjects[jobIdx]]() { return self->myJob(); }, "DummyJobObject::myJob()", sectIdx);
    if (jobIdx % 2)
    {
      sectIdx++;
    }
  }
  sectionID = 1;
  expectOrder.clear();
  expectOrder = {2,1,4,3,6,5}; //This Order is also allowed {1,2,3,4,5,6}. Within a section jobs can change
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::STS_OK, 2);
  LOG_TEST_RESULT(m_jobList->getStartSection(), L"\nUnexpected start section returned!", sectionID);
  log(L"\nTest: Reset the job list. Expect the same order like the testcase before...");
  m_jobList->resetJobListExecution();
  runJobListAndCheckRunningOrder(expectOrder, job::JobResult::STS_OK, 2);
  log(L"\nTest: Run joblist without resetJobListExecution(). No jobs should be runnig, because all jobs are finished... ");
  expectOrder.clear();
  runJobListAndCheckRunningOrder(expectOrder, job::JobResult::STS_OK, 2);

  log(L"\nTest: Set the start section behind the first and before the last section (section ID = 2) ...");
  sectionID = 2;
  expectOrder.clear();
  expectOrder = {3,4,5,6}; 
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::STS_OK, 2);
  log(L"\nTest: Reset the job list. Expect the same order like the testcase before...");
  m_jobList->resetJobListExecution();
  runJobListAndCheckRunningOrder(expectOrder, job::JobResult::STS_OK, 2);

  log(L"\nTest: Run joblist without resetJobListExecution(). No jobs should be runnig, because all jobs are finished... ");
  expectOrder.clear();
  runJobListAndCheckRunningOrder(expectOrder, job::JobResult::STS_OK, 2);

  log(L"\nTest: Reset the job list. The begin should be section 2. Execute until section 2... ");
  m_jobList->resetJobListExecution();
  m_jobList->runJobsBySecSeq(2);
  expectOrder.clear();
  expectOrder = {5,6};
  runJobListAndCheckRunningOrder(expectOrder, job::JobResult::STS_OK, 2);

  log(L"\nTest: SetStartSection() to section 1 and runAllJobs()... ");
  sectionID = 1;
  expectOrder.clear();
  expectOrder = {1,2,3,4,5,6};
  doSetStartSectionAndCheckRunningOrder(sectionID, expectOrder, job::JobResult::STS_OK, 2);

  delete m_jobList;
  m_jobList = nullptr;

  return S_OK;
}

