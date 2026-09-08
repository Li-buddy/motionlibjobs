#include "stdafx.h"
#include <map>
#include <algorithm>
#include <cmath>
#include "job/job_section_mgr.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "test_job_section_defs.h"
#include "motion/test/result_helper.h"

using namespace motion::core;

REGISTER_TEST(TestJobSectionDefs);
REGISTER_TEST_TO_GROUP(TestJobSectionDefs, JobTest);
REGISTER_TEST_TO_GROUP(TestJobSectionDefs, AutoTest);

static std::vector<std::string> s_testSections{
"TEST_SECT2",
"TEST_SECT3",
"TEST_SECT1",
"TEST_SECT4",
"TEST_SECT5",
"TST_DummySection",
"TST_ExecGeometry",
"TST_ExecIpo",
"TST_Input",
"TST_Output",
"TST_PrepGeometry",
"TST_PrepIpo",
"TST_PrepOffset",
"TST_TargetPosReady",
"TST_Error",
};


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Constructor/Destructor

TestJobSectionDefs::TestJobSectionDefs()
{
}

TestJobSectionDefs::~TestJobSectionDefs(void)
{
}


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test
HRESULT TestJobSectionDefs::findSection(const std::vector<std::string>& lookupList, std::vector<std::string> &definedSections )
{
  HRESULT res = S_OK;

  for ( auto sectionName : lookupList )
  {
    wchar_t wsectionName[ 50 ];

    mbstowcs( wsectionName, sectionName.c_str(), sectionName.length() + 1 );
    log( L"\nSearch %ls ...", wsectionName );
    auto index = std::find( definedSections.begin(), definedSections.end(), sectionName );
    bool found = index != definedSections.end();
    RETURN_TEST_RESULT_ANY(found, L" not found!");
    definedSections.erase(index);
  }

  return res;
}

HRESULT TestJobSectionDefs::doTest()
{
  HRESULT res = S_OK;
  motion::core::job::ISectionManager *sectionMgr = motion::core::job::SectionManager::getMgr();
  std::vector<std::string> definedSections = sectionMgr->toStringVec();

  log( L"\n<BLUE><b>------- Section definition test -------</b></BLUE>\n" );
  std::size_t Cnt = definedSections.size();
  log( L"\nExpect some static sections (%d)...", Cnt );
  LOG_TEST_RESULT_ANY( Cnt, L" ... but nothing found!" );

  log( L"\n\nStandard motion sections:" );
  findSection( motion::core::job::SectionNameList::getSectionNameList(), definedSections );

  log( L"\n\nBackward transformation sections:" );
  findSection(motion::core::job::BwdTrafoSectionNameList::getSectionNameList(), definedSections );

  log( L"\n\nForward transformation sections:" );
  findSection(motion::core::job::FwdTrafoSectionNameList::getSectionNameList(), definedSections );

  log(L"\n\nBackward transformation2 sections:");
  findSection(motion::core::job::BwdTrafo2SectionNameList::getSectionNameList(), definedSections);

  log(L"\n\nForward transformation2 sections:");
  findSection(motion::core::job::FwdTrafo2SectionNameList::getSectionNameList(), definedSections);

  log( L"\n\nTest sections (should be removed after test):" );
  findSection( s_testSections, definedSections );

  Cnt = definedSections.size();
  log( L"\nExpect no more static sections exist (%d)...", Cnt );
  LOG_TEST_RESULT_ANY( !Cnt, L" ... unnamed additional section found" );

  for ( std::size_t i = 0; i < Cnt; i++ )
  {
    wchar_t wsectionName[ 50 ];
    std::string sectionName = definedSections[ i ];
    mbstowcs( wsectionName, sectionName.c_str(), sectionName.length() + 1 );
    log( L"\n%d - %ls", i, wsectionName );
  }


  log(L"\n\n<BLUE><b>------- Test end -------</b></BLUE>\n");

  return res;
}

