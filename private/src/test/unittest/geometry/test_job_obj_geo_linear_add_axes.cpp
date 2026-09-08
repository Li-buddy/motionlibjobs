#include "stdafx.h"
#include "test_job_obj_geo_linear_add_axes.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_linear_add_axes.h"
#include "geometry/job_obj_geo_async_add_axes.h"
#include "motion/jobs/geometry/geometry_handler.h"

#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"

#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"

REGISTER_TEST(TestJobObjGeoLinearAddAxes);
REGISTER_TEST_TO_GROUP(TestJobObjGeoLinearAddAxes, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeoLinearAddAxes, AutoTest);


using namespace motion::core;


std::vector<TestJobObjGeoLinearAddAxes::TestCases> TestJobObjGeoLinearAddAxes::s_testCases =
{
  //                                              -------------------------------------------- INPUT -------------------------------------------   ------------------- OUTPUT ----------------------
  //  Name                                        axis info,
  //                                              start position          target position         interpolated path length     total path length   expected position                        expected result

  {L"1.1 no axis",                                {cmd::AxisInfo::NOT_ASSIGNED},
                                                  { 0.0 },                { 10.0, 0.0 },          0.5,                         0.0,                {0.0},                                   job::JobResult::STS_OK },

  {L"2.1 X Z trafo. L,R,L add. axis path=0",      {cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS},
                                                  { 0.0, 0.0, 40.0, 0.0, 0.0, 0.0, 20.0, 0.0, 0.0 },
                                                                          {10.0, 0.0, 40.0, 0.0, 0.0, 0.0, 20.0, 0.0, 0.0 },
                                                                                                  0.1,                         0.0,                {0.0},                                   job::JobResult::STS_OK },
  {L"2.1 X Z trafo. L,R,L add. axis",             {cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS},
                                                  { 0.0 },                {10.0, 0.0, 40.0, 0.0, 0.0,0.0, 20.0, 0.0, 0.0},
                                                                                                  0.1,                         20.0,               {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0},
                                                                                                                                                                                            job::JobResult::STS_OK },

  {L"3.1 16  add. axis, ipo 10%",                 {
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                  },

                                                  { 0.0 },
                                                                           { 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0,  10.0,  11.0,  12.0,  13.0,  14.0,  15.0,  21.0},
                                                                                                 0.1,                           30.6757354,                {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 2.1},
                                                                                                                                                                                            job::JobResult::STS_OK},
  {L"3.2 16  add. axis, ipo 100%",                 {
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                    cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS,
                                                  },

                                                  { 0.0 },
                                                                           { 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0,  10.0,  11.0,  12.0,  13.0,  14.0,  15.0,  21.0},
                                                                                                 1.0,                           30.6757354,                {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 21.0},
                                                                                                                                                                                            job::JobResult::STS_OK},
};


HRESULT TestJobObjGeoLinearAddAxes::doInit()
{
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

  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjGeoLinearAddAxes::doInit()", &m_objPtr);

  m_objPtr.get()->toIObjKin()->getKinCfg()->setRot2LinConversionFactor(0.001);

  return S_OK;
}

HRESULT TestJobObjGeoLinearAddAxes::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeoLinearAddAxes::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjGeoLinearAddAxes Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= runAllTestCases( );
  res |= geoAddAxesInterfaceTest( );
  res |= simpleTest( );
  res |= testGeoAsyncAddAxes( );

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeoLinearAddAxes::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeoLinearAddAxes geoLinearAddAxes;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoLinearAddAxes.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(geoLinearAddAxes.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geoLinearAddAxes.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoLinearAddAxes.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoLinearAddAxes.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable* newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    log(L"\nTry run registerInputs() without IObjPtr:: is published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(geoLinearAddAxes.registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    delete handler;
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoLinearAddAxes::runAllTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeoLinearAddAxes geoLinearAddAxes;
  job::GeometryHandler geoHandler{};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  // test environment for reentrant geometry JobList
  IAmCreatable* newObj;
  m_objFactory->createObj("motion::core::JobListReentrant", ObjFactoryType::JOB_LIST, newObj);
  std::unique_ptr<motion::core::job::IJobList> geoJLRe;
  geoJLRe.reset(static_cast<motion::core::job::IJobList*>(newObj));
  GeometryInputLength ctxInp;
  KinematicsPos ctxOut;
  job::JobListContext ctx;
  ctx.m_input = &ctxInp;
  ctx.m_work = &ctxOut;

  m_objPtr.get()->toIObjKin()->getKinCfg()->setRot2LinConversionFactor(0.001);

  log(L"\n\n<u>Test good case:</u>");
  log(L"\nTry run addJobsToJoblist() (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geoLinearAddAxes.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoLinearAddAxes.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto &testCase : s_testCases)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    geoLinearAddAxes.setAddAxesTypeInfo(testCase.m_axisInfo);
    LOG_TEST_RESULT(geoLinearAddAxes.setGeoAddAxesStart(testCase.m_startPos),L"\nUnexpected result while running setGeoAddAxesStart",job::JobResult::STS_OK);
    LOG_TEST_RESULT(geoLinearAddAxes.setGeoAddAxesEnd(testCase.m_targetPos) ,L"\nUnexpected result while running setGeoAddAxesEnd",job::JobResult::STS_OK);

    ctxInp.set(testCase.m_ipoLength);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_result == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_result);

    // run the jobs for reentrant
    log(L"\n  run the jobs for reentrant (expect %ls)...", testCase.m_result == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(geoJLRe->runAllJobs(ctx), L"\nUnexpected result while running the jobs", testCase.m_result);

    //simulate geometry handler
    simulateGeoHandler(testCase, geoLinearAddAxes);

    log( L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide( geoLinearAddAxes.getJobString( ).c_str( ) ).c_str( ) );

    if (testCase.m_result == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      LOG_TEST_RESULT(geoLinearAddAxes.getGeoParamMax(m_pathLength), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(m_pathLength, L"\nUnexpected path length found!", testCase.m_pathLength, STD_EPS);
    }
  }

  log(L"\ndone!\n");

  return res;
}
HRESULT TestJobObjGeoLinearAddAxes::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeoLinearAddAxes geoLinearAddAxes;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(geoLinearAddAxes.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = geoLinearAddAxes.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = geoLinearAddAxes.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeoLinearAddAxes") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoLinearAddAxes, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(geoLinearAddAxes.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(geoLinearAddAxes.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeoLinearAddAxes::geoAddAxesInterfaceTest()
{
  log(L"\n\n<u>Some tests for the geometry part position interface of the JobObject:</u>");

  job::JobObjGeoLinearAddAxes geoLinearAddAxes;
  auto geoAddAxes = static_cast<job::IGeoAddAxes*>(&geoLinearAddAxes);
  double addAxes[MAX_AXES_PER_KIN]   = {0.0};
  double START_POS[MAX_AXES_PER_KIN] = {1.0, 1.0, 1.0};
  double END_POS[MAX_AXES_PER_KIN]   = {1.0, 4.0, 5.0};
  double MID_POS[MAX_AXES_PER_KIN]   = {1.0, 2.5, 3.0};
  double DERIV_1[MAX_AXES_PER_KIN]   = {0.0, 3.0 / 5.0, 4.0 / 5.0};
  double DERIV_N[MAX_AXES_PER_KIN]   = {0.0, 0.0, 0.0};
  cmd::AxisInfo TYPE_INFO[MAX_AXES_PER_KIN] = { cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS };

  geoLinearAddAxes.registerInputs(m_handler);

  std::uint32_t consistCnt;
  consistCnt = geoAddAxes->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 1);

  log(L"\nSet axes type information...");
  geoAddAxes->setAddAxesTypeInfo(TYPE_INFO);
  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoAddAxes->setGeoAddAxesEnd(END_POS), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new start pos...");
  LOG_TEST_RESULT(geoAddAxes->setGeoAddAxesStart(START_POS), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet start pos...");
  log(L"\nCheck consistency counter...");
  consistCnt = geoAddAxes->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 4);

  LOG_TEST_RESULT(geoAddAxes->getGeoAddAxesStart(addAxes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(addAxes, L"\nUnexpected position!", START_POS, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet end pos...");
  LOG_TEST_RESULT(geoAddAxes->getGeoAddAxesEnd(addAxes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(addAxes, L"\nUnexpected position!", END_POS, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet mid pos...");
  LOG_TEST_RESULT(geoAddAxes->getGeoAddAxes(2.5, addAxes, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(addAxes, L"\nUnexpected position!", MID_POS, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet mid pos as derivation...");
  LOG_TEST_RESULT(geoAddAxes->getGeoAddAxesDeriv(2.5, addAxes, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(addAxes, L"\nUnexpected position!", MID_POS, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet path length...");
  double pathLength {};
  geoAddAxes->getGeoParamMax(pathLength);
  LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length!", 5.0, STD_EPS);
  geoAddAxes->getGeoAddAxesPathLength(pathLength);
  LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length!", 5.0, STD_EPS);


  log(L"\nGet path type...");
  job::GeoAddAxesPathType pathType;
  pathType = geoAddAxes->getGeoAddAxesPathType();
  LOG_TEST_RESULT(pathType, L"\nUnexpected path type!", job::GeoPosPathType::LINEAR);

  log(L"\nGet pos type info...");
  const ::motion::core::cmd::AxisInfo *typeInfo;
  typeInfo = geoAddAxes->getAddAxesTypeInfo();
  double axisInfoExp[MAX_AXES_PER_KIN] = {static_cast<double>(cmd::AxisInfo::LIN_AXIS), static_cast<double>(cmd::AxisInfo::LIN_AXIS), static_cast<double>(cmd::AxisInfo::LIN_AXIS)};
  LOG_TEST_RESULT_FLT_ARRY(typeInfo, L"\nUnexpected position!", axisInfoExp, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nCheck consistency counter...");
  consistCnt = geoAddAxes->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 4);

  log(L"\nCheck movement flag...");
  bool flagAddAxesMove {false};
  LOG_TEST_RESULT(geoAddAxes->getFlagAddAxesMove(flagAddAxesMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagAddAxesMove, L"\nUnexpected movement flag!", true);

  log(L"\nGet 1st derivation...");
  LOG_TEST_RESULT(geoAddAxes->getGeoAddAxesDeriv(1.5, addAxes, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(addAxes, L"\nUnexpected derivation!", DERIV_1, MAX_POS_CRDS, STD_EPS);
  log(L"\nGet 2nd derivation...");
  LOG_TEST_RESULT(geoAddAxes->getGeoAddAxesDeriv(1.9, addAxes, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(addAxes, L"\nUnexpected derivation!", DERIV_N, MAX_POS_CRDS, STD_EPS);
  log(L"\nGet 3rd derivation...");
  LOG_TEST_RESULT(geoAddAxes->getGeoAddAxesDeriv(4, addAxes, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(addAxes, L"\nUnexpected derivation!", DERIV_N, MAX_POS_CRDS, STD_EPS);

  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoAddAxes->setGeoAddAxesEnd(MID_POS), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nSet end to start pos to check movement flag ...");
  LOG_TEST_RESULT(geoAddAxes->setGeoAddAxesEnd(START_POS), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoAddAxes->getFlagAddAxesMove(flagAddAxesMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagAddAxesMove, L"\nUnexpected movement flag!", false);

  {
    log(L"\nCheck the geometry interface for additional axes (should return STS_OK)...");
    IAmCreatable* newObj;
    motion::core::job::IJobDataHandler* handler;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    LOG_TEST_RESULT(geoLinearAddAxes.registerOutputs(handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
    log(L"\nTry to read geometry interface for additional axes, IGeoAddAxesPtr::readRegister() (should return STS_OK)...");
    const motion::core::IGeoAddAxesPtr* iGeoAddAxesPtr{};
    LOG_TEST_RESULT(IGeoAddAxesPtr::registerRead(handler, &motion::core::job::SectionNameList::g_cmdData, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoLinearPos::geoPosInterfaceTest", iGeoAddAxesPtr), L"Command should return STS_OK.", job::JobResult::STS_OK);

    log(L"\nGet path type...");
    job::GeoAddAxesPathType pathTypeItf;
    pathTypeItf = iGeoAddAxesPtr->get()->getGeoAddAxesPathType();
    LOG_TEST_RESULT(pathTypeItf, L"\nUnexpected path type!", job::GeoAddAxesPathType::LINEAR);
    delete handler;
  }

  return S_OK;
}

void TestJobObjGeoLinearAddAxes::prepareTestData( )
{
  for ( auto &testCase : s_testCases )
  {
    if ( testCase.m_pathLength < 0.0 )
    {
      // we set the path length and interpolated pos right, when not set in the test case initialization
      testCase.m_pathLength = getGeoPathLength( testCase.m_startPos, testCase.m_targetPos);
      getIpoPos( testCase.m_ipoPos, testCase.m_startPos, testCase.m_targetPos, testCase.m_ipoLength);
    }
  }
}

double TestJobObjGeoLinearAddAxes::getGeoPathLength(const double* sp, const double* ep)
{
  double sum = 0.0;

  for (std::uint32_t i = 0; i < motion::core::MAX_POS_CRDS; ++i)
  {
    sum += (ep[i] - sp[i]) * (ep[i] - sp[i]);
  }

  return std::sqrt(sum);
}

void TestJobObjGeoLinearAddAxes::getIpoPos(double* ip, const double* sp, const double* ep, double len)
{
  double totalLenght = getGeoPathLength(sp, ep);
  double factor = len / totalLenght;

  for (std::uint32_t i = 0; i < motion::core::MAX_POS_CRDS; ++i)
  {
    ip[i] = (ep[i] - sp[i]) * factor + sp[i];
  }
}

HRESULT TestJobObjGeoLinearAddAxes::simulateGeoHandler(const TestCases &testCase, job::JobObjGeoLinearAddAxes &geoLinearAddAxes)
{
  double pathWayAddAxes;
  double ipoLength = testCase.m_ipoLength; // [0.0 ... 1.0];
  LOG_TEST_RESULT(geoLinearAddAxes.getGeoParamMax(pathWayAddAxes), L"\nUnexpected result for getGeoAddAxesPathLength", testCase.m_result);
  double addAxes[MAX_AXES_PER_KIN] {};

  LOG_TEST_RESULT(geoLinearAddAxes.getGeoAddAxes(pathWayAddAxes*ipoLength, addAxes), L"\nUnexpected result for getGeoAddAxes", testCase.m_result);

  log(L"\n  check interpolated pos...");

  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if ((testCase.m_axisInfo[i] == cmd::AxisInfo::LIN_AXIS) ||
        (testCase.m_axisInfo[i] == cmd::AxisInfo::ROT_AXIS))
    {
      LOG_TEST_RESULT( (fabs(addAxes[i] - (testCase.m_startPos[i] + (testCase.m_targetPos[i] - testCase.m_startPos[i]) * ipoLength)) < 1E-13), L"\nUnexpected additional ipo axis value found!", true);
    }
    else
    {
      LOG_TEST_RESULT((addAxes[i] == 0.0), L"\nUnexpected axis value in none additional axis found!", true);
    }
  }

  return S_OK;
}

HRESULT TestJobObjGeoLinearAddAxes::testGeoAsyncAddAxes()
{
  log(L"\n\n<u>Simple tests for geoAsyncAddAxes</u>");

  job::JobObjGeoAsyncAddAxes geoAsyncAddAxes {};

  log(L"\nTry run createNew() for geoAsyncAddAxes...");
  auto dummy = geoAsyncAddAxes.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID() for geoAsyncAddAxes...");
  LOG_TEST_RESULT_STRING(geoAsyncAddAxes.getID(), L"\nUnexpected ID found!", "motion::core::job::JobObjGeoAsyncAddAxes");

  log(L"\nGet path type of geoAsyncAddAxes ...");
  RETURN_TEST_RESULT(geoAsyncAddAxes.getGeoAddAxesPathType(), L"Expected EMPTY in add to job list Async", job::GeoAddAxesPathType::ASYNC);

  return S_OK;
}
