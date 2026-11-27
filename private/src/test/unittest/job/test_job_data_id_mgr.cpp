#include "stdafx.h"
#include <algorithm>

#include "motion/jobs/job_named_type.h"

#include "motion/jobs/defines/job_defs.h"
#include "job/job_section_mgr.h"
#include "job/job_data_id_mgr.h"
#include "test_job_data_id_mgr.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestJobDataIdMgr);
REGISTER_TEST_TO_GROUP(TestJobDataIdMgr, JobTest);
REGISTER_TEST_TO_GROUP(TestJobDataIdMgr, AutoTest);

using namespace motion::core;


TestJobDataIdMgr::TestJobDataIdMgr()
{
}

TestJobDataIdMgr::~TestJobDataIdMgr()
{
}

using namespace motion::core;

// ---------------------------------------------------------------------------
// Define some additional data types
// ---------------------------------------------------------------------------

struct ADDAuxiliaryPosT
{
  // cppcheck-suppress unusedStructMember ; Multiple false positives: the elements of the structure are used in tests via JobData
  double m_pos[ 3 ] = { 0 };  //!< the array itself
};

//! Command data for KinCmdMoveCircular
struct KinCmdMoveCircularT
{
  // cppcheck-suppress unusedStructMember ; Multiple false positives: the elements of the structure are used in tests via JobData
  ADDAuxiliaryPosT m_centerPos;                            //!< Commanded center position of the circle
  // cppcheck-suppress unusedStructMember ; Multiple false positives: the elements of the structure are used in tests via JobData
  bool m_direction {false};                                //!< Commanded direction
};

//! Define some additional static ID's:
DECLARE_JOB_DATA_TYPE(ADD_AuxiliaryPos, ADDAuxiliaryPosT);
DECLARE_JOB_DATA_TYPE(ADD_DirectionCW, bool);
DECLARE_JOB_DATA_TYPE(KinCmdMoveCircularData, KinCmdMoveCircularT);



HRESULT TestJobDataIdMgr::doInit()
{
  REGISTER_DATA_TYPE(ADD_AuxiliaryPos, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(ADD_DirectionCW, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(KinCmdMoveCircularData, ::motion::core::job::getJobDataIdMgr());
  return S_OK;
}


HRESULT TestJobDataIdMgr::doEnd()
{
  job::SectionManager *smgr = job::SectionManager::getMgr();
  // restore state of the section sequence
  smgr->readSectionSequence(nullptr);
  return S_OK;
}

HRESULT TestJobDataIdMgr::findId(const std::vector<std::string>& lookupList, std::vector<std::string> &definedIds )
{
  HRESULT res = S_OK;

  for ( auto idName : lookupList )
  {
    wchar_t widName[ 50 ];

    mbstowcs( widName, idName.c_str(), idName.length() + 1 );
    log( L"\nSearch %ls ...", widName );
    auto index = std::find( definedIds.begin(), definedIds.end(), idName );
    bool found = index != definedIds.end();
    LOG_TEST_RESULT_ANY( found, L" not found!" );

    if ( found )
      definedIds.erase( index );
  }

  return res;
}

std::vector<std::string>TestJobDataIdMgr::getDefinedIds( motion::core::job::IJobDataIDMgr *dataMgr)
{
  std::string allIds = dataMgr->toString();
  std::vector<std::string> allIdsVector;
  std::size_t lastpos = 0;
  for ( std::size_t pos = 0; pos < allIds.length(); lastpos = allIds.find( '\n', pos ) + 1 )
  {
    pos = allIds.find( ':', lastpos );
    allIdsVector.push_back( allIds.substr( lastpos, pos - lastpos ));
  }

  return allIdsVector;
}


HRESULT TestJobDataIdMgr::doTest()
{
  HRESULT res = S_OK;
  std::vector<std::string> staticIdNames =
  {
     "ADD_AuxiliaryPos",
     "ADD_DirectionCW",
     "KinCmdMoveCircularData"
  };

  log(L"\n<BLUE><b>------- DataIdManager Test -------</b></BLUE>\n");

  // register new data types
  motion::core::job::IJobDataIDMgr *dataMgr = motion::core::job::getJobDataIdMgr();
  std::vector<std::string> definedIds = getDefinedIds(dataMgr);
  std::size_t cnt = definedIds.size();

  log( L"\n\nTest if static ids added to list ..." );
  findId( staticIdNames, definedIds );

  definedIds = getDefinedIds(dataMgr);
  cnt = definedIds.size() - cnt;
  log( L"\nExpect no new data ids (%d)...", cnt );
  LOG_TEST_RESULT_ANY( ( cnt == 0 ), L" ... but nothing found!" );

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}
