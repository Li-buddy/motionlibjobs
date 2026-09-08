#include "stdafx.h"
#include "test_job_obj_geo_linear_pos.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_linear_pos.h"
#include "motion/jobs/geometry/geometry_handler.h"

#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"
#include "motion/base/utility/fpu_helper.h"

REGISTER_TEST(TestJobObjGeoLinearPos);
REGISTER_TEST_TO_GROUP(TestJobObjGeoLinearPos, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeoLinearPos, AutoTest);


using namespace motion::core;


std::vector<TestJobObjGeoLinearPos::TestCases> TestJobObjGeoLinearPos::s_testCases =
{
  //                                              -------------------------------------------- INPUT -------------------------------------------   ------------------- OUTPUT ----------------------
  //  Name                                        start position          target position         interpolated path way        total path length   interpolated position      expected result

  {L"1.1 single axis",                            {  0.0,  0.0,  0.0 },   { 10.0,  0.0,  0.0 },   { 5.0},                      10.0,               {  5.0,  0.0,  0.0 },      job::JobResult::STS_OK },
  {L"2.1 three axis A",                           {  0.0,  0.0,  0.0 },   { 10.0, 20.0, 40.0 },   {12.0},                      -1.0,               {  0.0,  0.0,  0.0 },      job::JobResult::STS_OK },
  {L"2.2 three axis B",                           {  0.0,  0.0,  0.0 },   { 10.0, 20.0, 40.0 },   { 1.0},                      -1.0,               {  0.0,  0.0,  0.0 },      job::JobResult::STS_OK },
  {L"3.1 three axis (path length 0)",             { 10.0, 20.0, 40.0 },   { 10.0, 20.0, 40.0 },   { 0.0},                       0.0,               { 10.0, 20.0, 40.0 },      job::JobResult::STS_OK },
  {L"3.2 three axis (path way 0)",                {  0.0,  0.0,  0.0 },   {  0.0,  3.0,  4.0 },   { 0.0},                       5.0,               {  0.0,  0.0,  0.0 },      job::JobResult::STS_OK },
  {L"3.3 three axis (path way == path length)",   {  0.0,  0.0,  0.0 },   {  0.0,  3.0,  4.0 },   { 5.0},                       5.0,               {  0.0,  3.0,  4.0 },      job::JobResult::STS_OK },
  {L"3.4 three axis (negative direction)",        {  0.0,  3.0,  4.0 },   {  0.0,  0.0,  0.0 },   { 2.5},                       5.0,               {  0.0,  1.5,  2.0 },      job::JobResult::STS_OK },
  {L"4.1 three axis (extrapolate)",               {  0.0,  0.0,  0.0 },   {  0.0,  3.0,  4.0 },   {10.0},                       5.0,               {  0.0,  6.0,  8.0 },      job::JobResult::STS_OK },
};


HRESULT TestJobObjGeoLinearPos::doInit()
{
  //ENABLE_FPU_EXCEPTIONS;
  m_objFactory.reset(motion::core::getObjFactory());
  motion::jobs::ObjRegister::registerAllObj(m_objFactory.get());
  prepareTestData();

  IAmCreatable *newObj;

  delete m_list;
  m_objFactory->createObj("motion::core::JobList", ObjFactoryType::JOB_LIST, newObj);
  m_list = static_cast<motion::core::job::IJobList*>(newObj);

  delete m_handler;
  m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
  m_handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

  return S_OK;
}

HRESULT TestJobObjGeoLinearPos::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeoLinearPos::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjGeoLinearPos Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= runAllTestCases( );
  res |= simpleTest( );
  res |= geoPosInterfaceTest();
  res |= checkPosCap();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeoLinearPos::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeoLinearPos geoLinearPos;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoLinearPos.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(geoLinearPos.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geoLinearPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoLinearPos.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoLinearPos.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable *newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    log(L"\nTry run registerInputs() without IObjPtr:: is published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT( geoLinearPos.registerInputs( handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    delete handler;
  }

  {
    // register outputs test cases
    {
      IAmCreatable* newObj;
      m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
      motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

      ::motion::core::IGeoPosPtr iGeoPosPtr;
      RETURN_TEST_FAILED(IGeoPosPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoLinearPos::testRegisterFails() (not really written)", &iGeoPosPtr), L"\nCan't register output IGeoPosPtr");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(geoLinearPos.registerOutputs(handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

      delete handler;
    }
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoLinearPos::runAllTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeoLinearPos geoLinearPos;
  job::GeometryHandler geoHandler{};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\n\n<u>Test good case:</u>");
  log(L"\nTry run addJobsToJoblist() (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geoLinearPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoLinearPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry to read GroupGeometry and check value...");
  GroupParGeometry m_groupParGeometry {cmd::GroupParamGeometry::SINGLE_PARAMETRIZATION};
  RETURN_TEST_FAILED(GroupParGeometry::registerPublishMutable(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoPoly5Pos", m_groupParGeometry), L"\nCan't register publish groupParGeometry");

  GroupParGeometry* groupGeo {};
  LOG_TEST_RESULT(GroupParGeometry::registerReadMutable(m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoLinearPos::runAllTestCases()", groupGeo), L"\n registerRead failed for GroupGeometry", job::JobResult::STS_OK);
  LOG_TEST_RESULT(groupGeo->get(), L"\n Unexpected value for GroupGeometry", cmd::GroupParamGeometry::SINGLE_PARAMETRIZATION);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoLinearPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto &testCase : s_testCases)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_targetPos[0], testCase.m_targetPos[1], testCase.m_targetPos[2]};

    geoLinearPos.setPosCapInfo(cmd::PosCap::POS_3D);
    geoLinearPos.setGeoPosStart(posStart);
    geoLinearPos.setGeoPosEnd(posEnd);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_result == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_result);

    log( L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide( geoLinearPos.getJobString( ).c_str( ) ).c_str( ) );

    if (testCase.m_result == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      double pathWayPos {};
      LOG_TEST_RESULT(geoLinearPos.getGeoParamMax(pathWayPos), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(pathWayPos, L"\nUnexpected path length found!", testCase.m_pathLenght, STD_EPS);

      log(L"\n  check interpolated pos...");
      cmd::PositionT ipoPos;
      LOG_TEST_RESULT(geoLinearPos.getGeoPos(testCase.m_pathWay, ipoPos, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      cmd::PositionT ipoPosExp{testCase.m_ipoPos[0], testCase.m_ipoPos[1], testCase.m_ipoPos[2]};
      LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected position found!");
    }
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoLinearPos::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeoLinearPos geoLinearPos;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(geoLinearPos.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = geoLinearPos.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = geoLinearPos.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeoLinearPos") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoLinearPos, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(geoLinearPos.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(geoLinearPos.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeoLinearPos::geoPosInterfaceTest()
{
  log(L"\n\n<u>Some tests for the geometry part position interface of the JobObject:</u>");

  job::JobObjGeoLinearPos geoLinearPos;
  auto geoPos = static_cast<job::IGeoPos*>(&geoLinearPos);
  cmd::PosCap posCap = cmd::PosCap::POS_3D;
  cmd::PositionT pos{};
  cmd::PositionT startPos {1.0, 1.0, 1.0};
  cmd::PositionT endPos {1.0, 4.0, 5.0};
  cmd::PositionT midPos {1.0, 2.5, 3.0};
  cmd::PositionT deriv1Pos {0.0, 3.0 / 5.0, 4.0 / 5.0};
  cmd::PositionT derivNPos {0.0, 0.0, 0.0};

  geoLinearPos.registerInputs(m_handler);

  std::uint32_t consistCnt;
  consistCnt = geoPos->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 1);

  log(L"\nSet a new pos capability...");
  geoPos->setPosCapInfo(posCap);
  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoPos->setGeoPosEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new start pos...");
  LOG_TEST_RESULT(geoPos->setGeoPosStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet start pos...");
  log(L"\nCheck consistency counter...");
  consistCnt = geoPos->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 3);

  LOG_TEST_RESULT(geoPos->getGeoPosStart(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet end pos...");
  LOG_TEST_RESULT(geoPos->getGeoPosEnd(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet mid pos...");
  LOG_TEST_RESULT(geoPos->getGeoPos(2.5, pos, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(midPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet mid pos as derivation...");
  LOG_TEST_RESULT(geoPos->getGeoPosDeriv(2.5, pos, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(midPos, STD_EPS), L"\nUnexpected position!");

  log(L"\nGet path length...");
  double pathWayPos {};
  geoPos->getGeoParamMax(pathWayPos);
  LOG_TEST_RESULT_FLT(pathWayPos, L"\nUnexpected path length!", 5.0, STD_EPS);
  geoPos->getGeoPosPathLength(pathWayPos);
  LOG_TEST_RESULT_FLT(pathWayPos, L"\nUnexpected path length!", 5.0, STD_EPS);

  log(L"\nGet path type...");
  job::GeoPosPathType pathType;
  pathType = geoPos->getGeoPosPathType();
  LOG_TEST_RESULT(pathType, L"\nUnexpected path type!", job::GeoPosPathType::LINEAR);

  log(L"\nGet pos capability...");
  cmd::PosCap capInfo;
  capInfo = geoPos->getPosCapInfo();
  LOG_TEST_RESULT(capInfo, L"\nUnexpected pos cap info!", posCap);

  log(L"\nCheck consistency counter...");
  consistCnt = geoPos->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 3);

  log(L"\nCheck movement flag...");
  bool flagPosMove {false};
  LOG_TEST_RESULT(geoPos->getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", true);

  log(L"\nGet 1st derivation...");
  LOG_TEST_RESULT(geoPos->getGeoPosDeriv(1.5, pos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(deriv1Pos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 2nd derivation...");
  LOG_TEST_RESULT(geoPos->getGeoPosDeriv(1.9, pos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(derivNPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 3rd derivation...");
  LOG_TEST_RESULT(geoPos->getGeoPosDeriv(4, pos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(derivNPos, STD_EPS), L"\nUnexpected position!");

  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoPos->setGeoPosEnd(midPos), L"\nExpected success!", job::JobResult::STS_OK);
  pathWayPos = 1.23;
  log(L"\nGet path length...");
  LOG_TEST_RESULT(geoPos->getGeoParamMax(pathWayPos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(pathWayPos, L"\nUnexpected path length!", 2.5, STD_EPS);

  log(L"\nSet end to start pos to check movement flag ...");
  LOG_TEST_RESULT(geoPos->setGeoPosEnd(startPos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoPos->getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", false);

  log(L"\nCheck the geometry interface for position (should return STS_OK)...");
  IAmCreatable* newObj;
  motion::core::job::IJobDataHandler* handler;
  m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
  handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

  LOG_TEST_RESULT(geoLinearPos.registerOutputs(handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  log(L"\nTry to read geometry interface for position, IGeoPosPtr::readRegister() (should return STS_OK)...");
  const motion::core::IGeoPosPtr* iGeoPosPtr {};
  LOG_TEST_RESULT(IGeoPosPtr::registerRead(handler, &motion::core::job::SectionNameList::g_cmdData, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoLinearPos::geoPosInterfaceTest", iGeoPosPtr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nGet path type...");
  job::GeoPosPathType pathTypeItf;
  pathTypeItf = iGeoPosPtr->get()->getGeoPosPathType();
  LOG_TEST_RESULT(pathTypeItf, L"\nUnexpected path type!", job::GeoPosPathType::LINEAR);
  delete handler;




  return S_OK;
}

HRESULT TestJobObjGeoLinearPos::checkPosCap()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }
  log(L"\n\n<u>Tests for the position capability:</u>");

  job::JobObjGeoLinearPos geoLinearPos;
  geoLinearPos.registerInputs(m_handler);

  cmd::PositionT actEndPos {}, expEndPos {};
  cmd::PositionT startPos {1.0, 2.0, 3.0};
  cmd::PositionT endPos {10.0, 20.0, 30.0};

  std::vector<cmd::PosCap> posCaps {};
  posCaps.push_back(cmd::PosCap::NO_POS);
  posCaps.push_back(cmd::PosCap::POS_3D);
  posCaps.push_back(cmd::PosCap::POS_X);
  posCaps.push_back(cmd::PosCap::POS_XY);
  posCaps.push_back(cmd::PosCap::POS_Y);
  posCaps.push_back(cmd::PosCap::POS_YZ);
  posCaps.push_back(cmd::PosCap::POS_Z);
  posCaps.push_back(cmd::PosCap::POS_ZX);

  for (const auto& cap : posCaps)
  {
    log(L"\nSet position capability %ls...", test::StringHelper::utf8ToWide(cmd::posCapToString(cap)).c_str());
    geoLinearPos.setPosCapInfo(cap);

    log(L"\n  Set a new start pos...");
    LOG_TEST_RESULT(geoLinearPos.setGeoPosStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
    log(L"\n  Set a new end pos...");
    LOG_TEST_RESULT(geoLinearPos.setGeoPosEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geoLinearPos.getJobString().c_str()).c_str());


    double xLength = 0.0;
    double yLength = 0.0;
    double zLength = 0.0;
    expEndPos = {0.0, 0.0, 0.0};

    if (cmd::posCapHasCoord(cap, cmd::POS_CAP_X))
    {
      expEndPos.x() = endPos.x();
      xLength = (endPos.x() - startPos.x()) * (endPos.x() - startPos.x());
    }
    if (cmd::posCapHasCoord(cap, cmd::POS_CAP_Y))
    {
      expEndPos.y() = endPos.y();
      yLength = (endPos.y() - startPos.y()) * (endPos.y() - startPos.y());
    }
    if (cmd::posCapHasCoord(cap, cmd::POS_CAP_Z))
    {
      expEndPos.z() = endPos.z();
      zLength = (endPos.z() - startPos.z()) * (endPos.z() - startPos.z());
    }

    double expPathWay = sqrt(xLength + yLength + zLength);

    log(L"\n  Get end pos...");
    LOG_TEST_RESULT(geoLinearPos.getGeoPosEnd(actEndPos), L"\nExpected success!", job::JobResult::STS_OK);
    LOG_TEST_RESULT_ANY(actEndPos.isApprox(expEndPos, STD_EPS), L"\nUnexpected position!");

    log(L"\n  Get path length...");
    double pathWayPos = 0.0;
    geoLinearPos.getGeoParamMax(pathWayPos);
    LOG_TEST_RESULT_FLT(pathWayPos, L"\nUnexpected path length!", expPathWay, STD_EPS);
  }

  return S_OK;
}

void TestJobObjGeoLinearPos::prepareTestData( )
{
  for ( auto &testCase : s_testCases )
  {
    if ( testCase.m_pathLenght < 0.0 )
    {
      // we set the path length and interpolated pos right, when not set in the test case initialization
      testCase.m_pathLenght = getGeoPathLength( testCase.m_startPos, testCase.m_targetPos);
      getIpoPos( testCase.m_ipoPos, testCase.m_startPos, testCase.m_targetPos, testCase.m_pathWay);
    }
  }
}

double TestJobObjGeoLinearPos::getGeoPathLength(const double* sp, const double* ep)
{
  double sum = 0.0;

  for (std::uint32_t i = 0; i < motion::core::MAX_POS_CRDS; ++i)
  {
    sum += (ep[i] - sp[i]) * (ep[i] - sp[i]);
  }

  return std::sqrt(sum);
}

void TestJobObjGeoLinearPos::getIpoPos(double* ip, const double *sp, const double *ep, double len)
{
  double totalLenght = getGeoPathLength(sp, ep);
  double factor = len / totalLenght;

  for (std::uint32_t i = 0; i < motion::core::MAX_POS_CRDS; ++i)
  {
    ip[i] = (ep[i] - sp[i]) * factor + sp[i];
  }
}
