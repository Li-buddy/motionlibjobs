#include "stdafx.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "job/job_section_mgr.h"
#include "job/job_data_id_mgr.h"
#include "test_job_section_mgr.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobSectionMgr);
REGISTER_TEST_TO_GROUP(TestJobSectionMgr, JobTest);
REGISTER_TEST_TO_GROUP(TestJobSectionMgr, AutoTest);

using namespace motion::core;



// ---------------------------------------------------------------------------
// Define some additional sections
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      job::Section g_testSection1( "TEST_SECT1" );
      job::Section g_testSection2( "TEST_SECT2" );
      job::Section g_testSection3( "TEST_SECT3" );
      job::Section g_testSection4( "TEST_SECT4" );
      job::Section g_testSection5( "TEST_SECT5" );
    }
  }
}


const std::uint32_t NOTDEF = static_cast<std::uint32_t>(-1);


const TestJobSectionMgr::SectMgrTestCase TestJobSectionMgr::m_sectMgrSeqTest[] =
{
  {
    L"plain sequence", "TEST_SECT1\nTEST_SECT2\nTEST_SECT3\nTEST_SECT4\nTEST_SECT5\n", job::JobResult::STS_OK,
    {{ { &job::g_testSection1, 0, job::JobResult::STS_OK },
       { &job::g_testSection2, 1, job::JobResult::STS_OK },
       { &job::g_testSection3, 2, job::JobResult::STS_OK },
       { &job::g_testSection4, 3, job::JobResult::STS_OK },
       { &job::g_testSection5, 4, job::JobResult::STS_OK } }}, false
  },
  {
    L"reverse sequence", "TEST_SECT5\nTEST_SECT4\nTEST_SECT3\nTEST_SECT2\nTEST_SECT1\n", job::JobResult::STS_OK,
    {{ { &job::g_testSection1, 4, job::JobResult::STS_OK },
       { &job::g_testSection2, 3, job::JobResult::STS_OK },
       { &job::g_testSection3, 2, job::JobResult::STS_OK },
       { &job::g_testSection4, 1, job::JobResult::STS_OK },
       { &job::g_testSection5, 0, job::JobResult::STS_OK } }}, true
  },
  {
    L"only section 3", "TEST_SECT3", job::JobResult::STS_OK,
    {{ { &job::g_testSection1, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED },
       { &job::g_testSection2, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED },
       { &job::g_testSection3, 0,      job::JobResult::STS_OK },
       { &job::g_testSection4, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED },
       { &job::g_testSection5, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED } }}, false
  },
  {
    L"invalid section name", "foo bar baz", job::JobResult::ERR_SECTION_NOT_FOUND,
    {{ { &job::g_testSection1, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED },
       { &job::g_testSection2, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED },
       { &job::g_testSection3, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED },
       { &job::g_testSection4, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED },
       { &job::g_testSection5, NOTDEF, job::JobResult::ERR_SECTION_NOT_LISTED } }}, false
  },
};


HRESULT TestJobSectionMgr::doInit()
{
  return S_OK;
}


HRESULT TestJobSectionMgr::doEnd()
{
  job::SectionManager *smgr = job::SectionManager::getMgr();
  // restore state of the section sequence
  smgr->readSectionSequence(nullptr);
  return S_OK;
}


HRESULT TestJobSectionMgr::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- SectionManager Test -------</b></BLUE>\n");

  res |= testWithoutSectionSequence( );
  res |= testSectionSequences( );
  res |= testErrorCases( );
  res |= testLateRegister( );
  res |= testLocalSectionManager( );
  res |= testLocalJobDataIDManager( );
  res |= testFindSection( );

  log(L"\ncall to getSectionMgr() should return a pointer to the singleton...");
  LOG_TEST_RESULT_PTR(job::getSectionMgr(), L"\nUnexpected pointer received!", job::SectionManager::getMgr());

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobSectionMgr::testLocalSectionManager( )
{
  log( L"\n---------------------- Test 5: Test local section manager -----------------------------" );
  log( L"\nSave the original section manager..." );
  auto sectionMgrPointer = job::SectionManager::getMgrPointer();
  auto sectionMgr = *sectionMgrPointer;

  log( L"\nTry to create a new section manager..." );
  // cppcheck-suppress redundantAssignment ; the singleton pointer is intentionally replaced for this test
  *sectionMgrPointer = nullptr;
  LOG_TEST_RESULT_SET_PTR( job::SectionManager::getMgr( ), L"\nExpected a new SectionManager!" );

  log( L"\nTry to delete the new created section manager..." );
  delete job::SectionManager::getMgr( );

  log( L"\nFinally, restore the saved section manager..." );
  // cppcheck-suppress redundantAssignment ; restore the singleton pointer after the test
  *sectionMgrPointer = sectionMgr;

  log( L"\n--------------------------------- Test 5 End --------------------------------------\n" );
  return S_OK;
}

HRESULT TestJobSectionMgr::testLocalJobDataIDManager( )
{
  log( L"\n---------------------- Test 6: Test local job data id manager -----------------------------" );
  log( L"\nSave the original job id manager..." );
  auto jobIDMgrPointer = motion::core::job::JobDataIDMgr::getInstancePointer();
  auto jobIDMgr = *jobIDMgrPointer;

  log( L"\nTry to create a new job id manager..." );
  // cppcheck-suppress redundantAssignment ; the singleton pointer is intentionally replaced for this test
  *jobIDMgrPointer = nullptr;
  LOG_TEST_RESULT_SET_PTR( job::JobDataIDMgr::getInstance( ), L"\nExpected a new JobIDManager!" );

  log( L"\nTry to delete the new created job id manager..." );
  delete job::JobDataIDMgr::getInstance( );

  log( L"\nFinally, restore the saved job id manager..." );
  // cppcheck-suppress redundantAssignment ; restore the singleton pointer after the test
  *jobIDMgrPointer = jobIDMgr;

  log( L"\n--------------------------------- Test 6 End --------------------------------------\n" );
  return S_OK;
}

HRESULT TestJobSectionMgr::testWithoutSectionSequence()
{
  job::SectionManager *smgr = job::SectionManager::getMgr();
  log(L"\n\nDump of the sections (sorted by name):\n%ls\n\n", test::StringHelper::utf8ToWide(smgr->toString().c_str()).c_str());

  log(L"\n---------------------- Test 1: Test without setting any section sequence -----------------------------");

  log(L"\nClear the section sequence data...");
  LOG_TEST_RESULT(smgr->readSectionSequence(nullptr), L"\nUnexpected error on clearing section sequence!", job::JobResult::STS_OK);

  log(L"\nwe don't have set anything --> section ID == sequence number.\nChecking now...");
  job::SectionID sectionID = 0;
  while (true)
  {
    const char *name = smgr->getName(sectionID);
    if (!name)
    {
      // seems we reached the end, but let's do an sanity check
      if (sectionID == 0)
      {
        // there were no section!?!? (we defined some above...)
        error(L"\nThere were no sections in the section manager, although we defined some!");
        return E_FAIL;
      }
      break;
    }

    // now, we got a name from an ID, let check, if the reverse works too
    job::SectionID id {};
    LOG_TEST_RESULT_ANY(smgr->findID(name, id), L"\nName cannot be found!");
    if (id != sectionID)
    {
      error(L"\nunexpected ID for section %ls found! (expected %u, found %u)", test::StringHelper::utf8ToWide(name).c_str(), sectionID, id);
      return E_FAIL;
    }

    // try to get the sequence number (that must be equal to the sectionID)
    std::uint32_t secSeq {};
    RETURN_TEST_FAILED(smgr->getSeqNr(sectionID, secSeq), L"getSeqNr failed!");
    if (secSeq != sectionID)
    {
      error(L"\nunexpected sequence number for section %ls found! (expected %u, found %u)", test::StringHelper::utf8ToWide(name).c_str(), sectionID, secSeq);
      return E_FAIL;
    }

    // try to get the section ID (that must be equal to the sequence number)
    RETURN_TEST_FAILED(smgr->getSectId(secSeq, sectionID), L"getSectId failed!");
    if (secSeq != sectionID)
    {
      error(L"\nunexpected section ID for section sequence %ls found! (expected %u, found %u)", test::StringHelper::utf8ToWide(name).c_str(), secSeq, sectionID);
      return E_FAIL;
    }

    // try to get the section by the sequence number (that must be have the same sectionID as the sequence number)
    auto section = smgr->findBySeq(secSeq);
    RETURN_TEST_RESULT_SET_PTR(section, L"\nExpected a section pointer!");
    LOG_TEST_RESULT_S(section->getID(), L"\nUnexpected section ID found!", sectionID);

    sectionID++;
  }

  // try to get the section by the sequence number with an invalid section ID (expect nullptr)
  LOG_TEST_RESULT_PTR(smgr->findBySeq(NOTDEF), L"\nUnexpected to find a section!", nullptr);

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");

  log(L"\nTest the section sequence...");
  LOG_TEST_RESULT(smgr->isSectionEarlier(1, 2), L"\nUnexpected section sequence!", true);

  log(L"\n--------------------------------- Test 1 End --------------------------------------\n");

  return S_OK;
}


HRESULT TestJobSectionMgr::testSectionSequences()
{
  log(L"\n---------------------- Test 2: Setting a section sequence -----------------------------");

  HRESULT res       = S_OK;
  for ( std::uint32_t i = 0; i < ARRAYSIZE( m_sectMgrSeqTest ); i++ )
  {
    res |= testCaseRunner( &m_sectMgrSeqTest[i] );
  }

  log(L"\n--------------------------------- Test 2 End --------------------------------------\n");

  log(L"\nTest the section sequence with invalid section ID...");
  LOG_TEST_RESULT(job::SectionManager::getMgr()->isSectionEarlier(static_cast<std::uint32_t>(-1), 2), L"\nUnexpected section sequence!", false);


  return res;
}


HRESULT TestJobSectionMgr::testErrorCases()
{
  HRESULT res = S_OK;
  job::SectionManager *smgr = job::SectionManager::getMgr();

  log(L"\n---------------------- Test 3: Error tests -----------------------------");
  // setup the test case
  std::uint32_t dummy;
  LOG_TEST_RESULT_S(smgr->readSectionSequence("TEST_SECT1\nTEST_SECT2\nTEST_SECT3\nTEST_SECT4\nTEST_SECT5\n"), L"readSectionSequence failed", job::JobResult::STS_OK);
  log(L"\nTry to get a sequence number of a invalid section ID...");
  LOG_TEST_RESULT(smgr->getSeqNr(NOTDEF, dummy), L"Expected error!", job::JobResult::ERR_SECTION_NOT_FOUND);
  log(L"\nTry to get a section by sequence number of a invalid sequence ...");
  LOG_TEST_RESULT_PTR(smgr->findBySeq(4711), L"Expected error!", nullptr);
  log(L"\nTry to get a section ID by sequence number of a invalid sequence ...");
  LOG_TEST_RESULT(smgr->getSectId(4711, dummy), L"getSectId failed", job::JobResult::ERR_SECTION_NOT_LISTED);
  log(L"\n--------------------------------- Test 3 End --------------------------------------\n");

  return res;
}


HRESULT TestJobSectionMgr::testLateRegister()
{
  HRESULT res = S_OK;

  log(L"\n---------------------- Test 4: Late register tests -----------------------------");
  log(L"\n now register the new sections");

  // Create some additional local sections and add it to the section-manager
  job::Section testSectionA( "TEST_LOCAL_SECT_A" );
  job::Section testSectionB( "TEST_LOCAL_SECT_B" );
  job::Section testSectionC( "TEST_LOCAL_SECT_C" );

  const SectMgrTestCase testCaseLateRegister =
  {
    L"Late register test", "TEST_LOCAL_SECT_A\nTEST_LOCAL_SECT_B\nTEST_SECT3\nTEST_SECT4\nTEST_LOCAL_SECT_C", job::JobResult::STS_OK,
    {{ { &testSectionA,        0, job::JobResult::STS_OK },
       { &testSectionB,        1, job::JobResult::STS_OK },
       { &job::g_testSection3, 2, job::JobResult::STS_OK },
       { &job::g_testSection4, 3, job::JobResult::STS_OK },
       { &testSectionC,        4, job::JobResult::STS_OK } }}, false
  };

  res = testCaseRunner( &testCaseLateRegister );

  //Remove the test sections
  job::SectionManager* smgr = job::SectionManager::getMgr();
  //Remove from typ ID map (sorted by name)
  smgr->m_typeMap.erase(testSectionA.getName());
  smgr->m_typeMap.erase(testSectionB.getName());
  smgr->m_typeMap.erase(testSectionC.getName());
  //Remove from typ name map (sorted by IDs)
  smgr->m_nameMap.erase(testSectionA.getID());
  smgr->m_nameMap.erase(testSectionB.getID());
  smgr->m_nameMap.erase(testSectionC.getID());
  //Remove from section list (unsorted list)
  smgr->m_sectionList.erase(smgr->m_sectionList.find(testSectionA.getID()));
  smgr->m_sectionList.erase(smgr->m_sectionList.find(testSectionB.getID()));
  smgr->m_sectionList.erase(smgr->m_sectionList.find(testSectionC.getID()));

  log(L"\n--------------------------------- Test 4 End --------------------------------------\n");
  return res;
}

HRESULT TestJobSectionMgr::testFindSection()
{
  HRESULT res = S_OK;
  job::SectionManager *smgr = job::SectionManager::getMgr();
  log(L"\n---------------------- Test 7: find registered section by name -----------------------------");

  log(L"\nFind registered section...");
  LOG_TEST_RESULT_ANY(smgr->findSection("TEST_SECT4") == &job::g_testSection4, L"findSection failed!");
  log(L"\nTry to find unregisterd section...");
  LOG_TEST_RESULT_ANY(smgr->findSection("UNDEFINED_SECTION") == nullptr, L"findSection didn't return nullptr!");

  log(L"\n--------------------------------- Test 7 End --------------------------------------\n");

  return res;
}


HRESULT TestJobSectionMgr::testCaseRunner( const TestJobSectionMgr::SectMgrTestCase *sectMgrTest )
{
  HRESULT res = S_OK;
  job::SectionManager *smgr = job::SectionManager::getMgr();

  log(L"\nRunning test case: %ls ...", sectMgrTest->m_name);
  // setup the test case
  LOG_TEST_RESULT_S( smgr->readSectionSequence( sectMgrTest->m_sectList ), L"readSectionSequence failed", sectMgrTest->m_parseRes );

  if ( sectMgrTest->m_dump )
  {
    log(L"\nDump of the sections (sorted by sequence):\n%ls", test::StringHelper::utf8ToWide( smgr->toString(true).c_str() ).c_str());
  }

  std::uint32_t errorCount = 0;
  for ( std::uint32_t i = 0; i < sectMgrTest->m_expSeq.size(); i++ )
  {
    checkSequence( smgr, &sectMgrTest->m_expSeq[i], &errorCount );
  }

  if ( 0 == errorCount )
  {
    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }
  else
  {
    res = E_FAIL;
  }

  return res;
}


void TestJobSectionMgr::checkSequence( const job::SectionManager *smgr, const SectMgrTestExpectedVal* expectedValues, std::uint32_t* errorCount )
{
  std::uint32_t sequenceNr = 0;

  LOG_TEST_RESULT_S( smgr->getSeqNr( expectedValues->m_expSection->getID(), sequenceNr ), L"getSeqNr failed", expectedValues->m_expRes );
  if ( sequenceNr != expectedValues->m_expSeq )
  {
    error( L"\nUnexpected sequence number for section %ls found! (expected %u, found %u)", test::StringHelper::utf8ToWide( expectedValues->m_expSection->getName() ).c_str(), expectedValues->m_expSeq, sequenceNr );
    (*errorCount)++;
  }

  if (sequenceNr == NOTDEF)
  {
    return;
  }

  std::uint32_t sectId {};
  LOG_TEST_RESULT_S(smgr->getSectId(sequenceNr, sectId), L"getSectId failed", expectedValues->m_expRes);
  if (sectId != expectedValues->m_expSection->getID())
  {
    error(L"\nUnexpected section ID for section %ls found! (expected %u, found %u)", test::StringHelper::utf8ToWide(expectedValues->m_expSection->getName()).c_str(), expectedValues->m_expSection->getID(), sectId);
    (*errorCount)++;
  }

  auto section = smgr->findBySeq(sequenceNr);
  LOG_TEST_RESULT_PTR(section, L"expected a section to be found", expectedValues->m_expSection);
}
