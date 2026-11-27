#include "stdafx.h"
#include "test_job_obj_geo_2d_circular_pos.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_2d_circular_pos.h"
#include "motion/jobs/geometry/geometry_handler.h"

#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

REGISTER_TEST(TestJobObjGeo2dCircularPos);
REGISTER_TEST_TO_GROUP(TestJobObjGeo2dCircularPos, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeo2dCircularPos, AutoTest);


using namespace motion::core;


std::vector<TestJobObjGeo2dCircularPos::TestCasesRadius> TestJobObjGeo2dCircularPos::s_testCasesRadius =
{
  // name,            cmdType,
  // startPos,        endPos,        circleData
  // jobResult,       expWay,        expCP, expPos, expDeriv, expDeriv2, expDeriv3
  {L"1.1 radius+ CW",  cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.2, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.101072, {0.05, -0.193649, 0.0}, {0.05, 0.0063508, 0.0}, {1.0, 0.0, 0.0}, {0.0, -5.0, 0.0}, {-25.0, 0.0, 0.0}},
  {L"1.2 radius+ CCW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.2, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.101072, {0.05, 0.193649, 0.0}, {0.05, -0.0063508, 0.0}, {1.0, 0.0, 0.0}, {0.0, 5.0, 0.0}, {-25.0, 0.0, 0.0}},
  {L"1.3 radius- CW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{-0.2, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 1.155564, {0.05, 0.193649, 0.0}, {0.05, 0.393649, 0.0}, {1.0, 0.0, 0.0}, {0.0, -5.0, 0.0}, {-25.0, 0.0, 0.0}},
  {L"1.4 radius- CCW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{-0.2, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 1.155564, {0.05, -0.193649, 0.0}, {0.05, -0.393649, 0.0}, {1.0, 0.0, 0.0}, {0.0, 5.0, 0.0}, {-25.0, 0.0, 0.0}},
  {L"1.5 radius half circle CW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.05, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.157079, {0.05, 0.0, 0.0}, {0.05, 0.05, 0.0}, {1.0, 0.0, 0.0}, {0.0, -20.0, 0.0}, {-400.0, 0.0, 0.0}},
  {L"1.6 radius half circle CCW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.05, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.157079, {0.05, 0.0, 0.0}, {0.05, -0.05, 0.0}, {1.0, 0.0, 0.0}, {0.0, 20.0, 0.0}, {-400.0, 0.0, 0.0}},
};

std::vector<TestJobObjGeo2dCircularPos::TestCasesCenterPoint> TestJobObjGeo2dCircularPos::s_testCasesCenterPoint =
{
  // name,            cmdType,
  // startPos,        endPos,        circleData
  // jobResult,       expWay,        expRadius, expPos, expDeriv, expDeriv2, expDeriv3
  {L"2.1 CP CW IC()", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 1.0}, {0.05, -0.05, 1.0}, {{{0.0, cmd::CircleMeaning::CP_X, cmd::AddAttributes::UNDEF}, {-0.05, cmd::CircleMeaning::CP_Y, cmd::AddAttributes::INCR_VALUE}}, 2},
   job::JobResult::STS_OK, 0.078539, 0.05, {0.0353553, -0.0146446, 1.0}, {0.7071067, -0.7071067, 0.0}, {-14.1421356, -14.1421356, 0.0}, {-282.8427124, 282.8427124, 0.0}},
  {L"2.2 CP CCW AC()", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 1.0}, {0.05, -0.05, 1.0}, {{{0.0, cmd::CircleMeaning::CP_X, cmd::AddAttributes::ABS_VALUE}, {-0.05, cmd::CircleMeaning::CP_Y, cmd::AddAttributes::ABS_VALUE}}, 2},
   job::JobResult::STS_OK, 0.235619, 0.05, {-0.0353553, -0.0853553, 1.0}, {0.7071067, -0.7071067, 0.0}, {14.1421356, 14.1421356, 0.0}, {-282.8427124, 282.8427124, 0.0}},
  {L"2.3 CP correction CW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.04999, cmd::CircleMeaning::CP_X, cmd::AddAttributes::UNDEF}, {-0.05, cmd::CircleMeaning::CP_Y, cmd::AddAttributes::UNDEF}}, 2},
   job::JobResult::STS_OK, 0.111072, 0.0707106, {0.05, 0.0207106, 0.0}, {1.0, 0.0, 0.0}, {0.0, -14.1421356, 0.0}, {-199.999996, 0.0, 0.0}},
  {L"2.4 CP correction CCW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.04999, cmd::CircleMeaning::CP_X, cmd::AddAttributes::UNDEF}, {0.05, cmd::CircleMeaning::CP_Y, cmd::AddAttributes::UNDEF}}, 2},
   job::JobResult::STS_OK, 0.111072, 0.0707106, {0.05, -0.0207106, 0.0}, {1.0, 0.0, 0.0}, {0.0, 14.1421356, 0.0}, {-199.999996, 0.0, 0.0}},
  {L"2.5 Full circle CW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {{{0.1, cmd::CircleMeaning::CP_X, cmd::AddAttributes::ABS_VALUE}}, 1},
   job::JobResult::STS_OK, 0.628318, 0.1, {0.2, 0.0, 0.0}, {0.0, -1.0, 0.0}, {-10.0, 0.0, 0.0}, {0.0, 100.0, 0.0}},
  {L"2.6 Full circle CCW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {{{0.1, cmd::CircleMeaning::CP_X, cmd::AddAttributes::ABS_VALUE}}, 1},
   job::JobResult::STS_OK, 0.628318, 0.1, {0.2, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-10.0, 0.0, 0.0}, {0.0, -100.0, 0.0}},
  {L"2.7 No circle - no movement", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
  {1.0, 2.0, 3.0}, {1.0+1E-12, 2.0-1E-12, 3.0}, {{{}}, 0},
  job::JobResult::STS_OK, 0.0, 0.1, {1.0, 2.0, 3.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false},
};

std::vector<TestJobObjGeo2dCircularPos::TestCasesInvalidData> TestJobObjGeo2dCircularPos::s_testCasesInvalidData =
{
  // name,            cmdType,
  // startPos,        endPos,        circleData
  // jobResult,       planeConfig
  {L"3.1 invalid plane config", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.049, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::ERR_FKT_NOT_SUPPORTED, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_NO_ACTIVE_PLANE,
   {job::UNSET_IDX, job::UNSET_IDX, job::UNSET_IDX}},
  {L"3.2 invalid command type", cmd::kin::KinCmdType::KIN_CMD_MOVE_ABS,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.049, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::ERR_FKT_NOT_SUPPORTED, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_WRONG_KIN_CMD},
  {L"3.3 circle param twice", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.049, cmd::CircleMeaning::CP_X, cmd::AddAttributes::UNDEF}, {0.049, cmd::CircleMeaning::CP_X, cmd::AddAttributes::UNDEF}}, 2},
   job::JobResult::ERR_NOK, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
  {L"3.4 wrong circle param", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.049, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::UNDEF}, {0.049, cmd::CircleMeaning::IP_X, cmd::AddAttributes::UNDEF}}, 2},
   job::JobResult::ERR_INVALID_PARAMETER, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
  {L"3.5 radius is to small", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.049, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::ERR_INVALID_PARAMETER, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_RADIUS},
  {L"3.6 invalid center point", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {{{0.4, cmd::CircleMeaning::CP_X, cmd::AddAttributes::UNDEF}, {-0.5, cmd::CircleMeaning::CP_Y, cmd::AddAttributes::UNDEF}}, 2},
   job::JobResult::ERR_INVALID_PARAMETER, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_CENTER_POINT},
  {L"3.7 center point outside act plane", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {{{0.4, cmd::CircleMeaning::CP_Z, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::ERR_INVALID_PARAMETER, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
  {L"3.8 revolutions commanded twice", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {{{2, cmd::CircleMeaning::REV, cmd::AddAttributes::UNDEF}, {4, cmd::CircleMeaning::REV, cmd::AddAttributes::UNDEF}}, 2},
   job::JobResult::ERR_NOK, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
  {L"3.9 invalid revolutions value", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {{{2.01, cmd::CircleMeaning::REV, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::ERR_INVALID_PARAMETER, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_REVOLUTIONS},
  {L"3.10 invalid radius circle", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {{{0.05, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::ERR_INVALID_PARAMETER, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_RADIUS_NOT_ALLOWED},
  {L"3.11 pos with missing circle data ", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {{}, 0},
   job::JobResult::ERR_INVALID_PARAMETER, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
  {L"3.12 circle data without radius and center point", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {{{1, cmd::CircleMeaning::REV, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::ERR_NOK, MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
};

std::vector<TestJobObjGeo2dCircularPos::TestCasesSafeZoneLines> TestJobObjGeo2dCircularPos::s_testCasesSafeZoneLines =
{
  // name,            cmdType,
  // startPos,        endPos,        circleData
  // jobResult,       expWay
  {L"1. radius+ CW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.2, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.101072},
  {L"2. radius+ CCW", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.2, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.101072 },
  {L"3. radius=SafeZonesEPS", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 1.0, 0.0}, {0.002, 1.0, 0.0}, {{{0.001, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.0031416},
  {L"4. radius=0.5*SafeZonesEPS", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {1.0, 2.3, 0.0}, {1.0009, 2.3, 0.0}, {{{0.0005, cmd::CircleMeaning::RADIUS, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.00111977},
  {L"5. full circle", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {{{0.05, cmd::CircleMeaning::CP_Y, cmd::AddAttributes::UNDEF}}, 1},
   job::JobResult::STS_OK, 0.314159},
  {L"6. helical", cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,
   {5.0, 6.0, 0.0}, {5.0, 6.0, 7.0}, {{{0.04, cmd::CircleMeaning::CP_Y, cmd::AddAttributes::UNDEF}, {2.0, cmd::CircleMeaning::REV, cmd::AddAttributes::UNDEF}}, 2},
   job::JobResult::STS_OK, 7.018024},
};

HRESULT TestJobObjGeo2dCircularPos::doInit()
{
  m_objFactory.reset(motion::core::getObjFactory());
  motion::jobs::ObjRegister::registerAllObj(m_objFactory.get());

  IAmCreatable *newObj;

  delete m_list;
  m_objFactory->createObj("motion::core::JobList", ObjFactoryType::JOB_LIST, newObj);
  m_list = static_cast<motion::core::job::IJobList*>(newObj);

  delete m_handler;
  m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
  m_handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

  m_actPlane.set(&m_mockActivePlane);
  IActivePlanePtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo2dCircularPos::doInit()", &m_actPlane);
  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObj2dCircularPos::doInit", &m_objPtr);
  ICmdPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObj2dCircularPos::doInit",&m_cmdPtr);
  cmd::CmdCircleDataJD::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo2dCircularPos::doInit()", &m_cmdCircleData);
  GroupParGeometry::registerPublishMutable(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoPoly5Pos", m_groupParGeometry);

  return S_OK;
}

HRESULT TestJobObjGeo2dCircularPos::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeo2dCircularPos::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjGeo2dCircularPos Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= simpleTest( );
  res |= geoPosInterfaceTest();
  res |= runRadiusTestCases( );
  res |= runCenterPointTestCases( );
  res |= runInvalidDataTestCases();
  res |= run2DTestCases();
  res |= checkSafeZoneLines();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeo2dCircularPos::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeo2dCircularPos geoPos;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoPos.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable *newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    log( L"\nTry run registerInputs() without any input published (should return ERR_DATA_NEVER_WRITTEN..." );
    LOG_TEST_RESULT( geoPos.registerInputs( handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    motion::core::IActivePlanePtr iActPlanePtr;
    RETURN_TEST_FAILED(IActivePlanePtr::registerPublish(handler, &job::SectionNameList::g_posPCSReady, "TestJobObjGeo2dCircularPos", &iActPlanePtr), L"\nCan't register output IActPlanePtr");
    log(L"\nTry run registerInputs() with IActPlanePtr:: is published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(geoPos.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    delete handler;
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo2dCircularPos::runRadiusTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeo2dCircularPos geoPos;
  job::GeometryHandler geoHandler{};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\n\n<u>Test cases with given radius:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto &testCase : s_testCasesRadius)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};

    // write positions via geometry interface
    geoPos.setPosCapInfo(cmd::PosCap::POS_3D);
    geoPos.setGeoPosStart(posStart);
    geoPos.setGeoPosEnd(posEnd);

    // set data for circle jobObj
    m_cmd.setCmdType(testCase.m_cmdType);
    m_cmdCircleData.set(testCase.m_circleData);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_expRes);

    log( L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide( geoPos.getJobString( ).c_str( ) ).c_str( ) );

    if (testCase.m_expRes == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geoPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_expPathLength, STD_EPS);

      log(L"\n  check calculated center point...");
      cmd::PositionT ipoPos;
      LOG_TEST_RESULT(geoPos.getCenterPoint(ipoPos), L"\nUnexpected result while reading center point", job::JobResult::STS_OK);
      cmd::PositionT ipoPosExp {testCase.m_expCenterPoint[0], testCase.m_expCenterPoint[1], testCase.m_expCenterPoint[2]};
      LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected center point found!");

      log(L"\n  check interpolated intermediate pos...");
      LOG_TEST_RESULT(geoPos.getGeoPos(0.5*pathLength, ipoPos, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {testCase.m_expInterPos[0], testCase.m_expInterPos[1], testCase.m_expInterPos[2]};
      LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected position found!");

      log(L"\n  check interpolated intermediate deriv...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {testCase.m_expInterDeriv[0], testCase.m_expInterDeriv[1], testCase.m_expInterDeriv[2]};
      LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv found!");

      log(L"\n  check interpolated intermediate deriv2...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {testCase.m_expInterDeriv2[0], testCase.m_expInterDeriv2[1], testCase.m_expInterDeriv2[2]};
      LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv2 found!");

      log(L"\n  check interpolated intermediate deriv3...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {testCase.m_expInterDeriv3[0], testCase.m_expInterDeriv3[1], testCase.m_expInterDeriv3[2]};
      LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv3 found!");

      log(L"\n  check interpolated intermediate INT1 (not implemented)...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::INT_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {0.0, 0.0, 0.0};
      LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv4 found!");
    }
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo2dCircularPos::runCenterPointTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeo2dCircularPos geoPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\n\n<u>Test cases with given center point:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto& testCase : s_testCasesCenterPoint)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};

    // write positions via geometry interface
    geoPos.setPosCapInfo(cmd::PosCap::POS_3D);
    geoPos.setGeoPosStart(posStart);
    geoPos.setGeoPosEnd(posEnd);

    // set data for circle jobObj
    m_cmd.setCmdType(testCase.m_cmdType);
    m_cmdCircleData.set(testCase.m_circleData);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_expRes);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geoPos.getJobString().c_str()).c_str());

    if (testCase.m_expRes == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geoPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_expPathLength, STD_EPS);

      log(L"\n  check calculated radius...");
      double radius {};
      LOG_TEST_RESULT(geoPos.getRadius(radius), L"\nUnexpected result while reading circle radius", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(radius, L"\nUnexpected radius value found!", testCase.m_expRadius, STD_EPS);

      log(L"\n  check interpolated intermediate pos...");
      cmd::PositionT ipoPos;
      LOG_TEST_RESULT(geoPos.getGeoPos(0.5 * pathLength, ipoPos, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      cmd::PositionT ipoPosExp = {testCase.m_expInterPos[0], testCase.m_expInterPos[1], testCase.m_expInterPos[2]};
      // LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected position found!");
      cmd::PositionT diffVec = ipoPos - ipoPosExp;
      double diff = diffVec.norm();
      LOG_TEST_RESULT_FLT(diff, L"\nUnexpected position found!", 0.0, STD_EPS);

      log(L"\n  check interpolated intermediate deriv...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {testCase.m_expInterDeriv[0], testCase.m_expInterDeriv[1], testCase.m_expInterDeriv[2]};
      // LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv found!");
      diffVec = ipoPos - ipoPosExp;
      diff = diffVec.norm();
      LOG_TEST_RESULT_FLT(diff, L"\nUnexpected deriv found!", 0.0, STD_EPS);

      log(L"\n  check interpolated intermediate deriv2...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {testCase.m_expInterDeriv2[0], testCase.m_expInterDeriv2[1], testCase.m_expInterDeriv2[2]};
      //  LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv2 found!");
      diffVec = ipoPos - ipoPosExp;
      diff = diffVec.norm();
      LOG_TEST_RESULT_FLT(diff, L"\nUnexpected deriv2 found!", 0.0, STD_EPS);

      log(L"\n  check interpolated intermediate deriv3...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {testCase.m_expInterDeriv3[0], testCase.m_expInterDeriv3[1], testCase.m_expInterDeriv3[2]};
      //  LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv3 found!");
      diffVec = ipoPos - ipoPosExp;
      diff = diffVec.norm();
      LOG_TEST_RESULT_FLT(diff, L"\nUnexpected deriv3 found!", 0.0, STD_EPS);

      log(L"\n  check interpolated intermediate INT1 (not implemented)...");
      LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.5 * pathLength, ipoPos, math::DerivOrder::INT_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      ipoPosExp = {0.0, 0.0, 0.0};
      //  LOG_TEST_RESULT_ANY(ipoPos.isApprox(ipoPosExp, STD_EPS), L"\nUnexpected deriv4 found!");
      diffVec = ipoPos - ipoPosExp;
      diff = diffVec.norm();
      LOG_TEST_RESULT_FLT(diff, L"\nUnexpected deriv4 found!", 0.0, STD_EPS);

      log(L"\n  check movement flag...");
      bool flagPosMove {false};
      LOG_TEST_RESULT(geoPos.getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
      LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", testCase.m_expFlagPosMove);
    }
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo2dCircularPos::checkSafeZoneLines()
{
  log(L"\nTest cases for check of safe zone lines;");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  SafeZoneLines safeZoneLines {};
  RETURN_TEST_FAILED(SafeZoneLines::registerPublishMutable(m_handler, &job::SectionNameList::g_safeZoneInit, "JobObjSafeZones::initPathLinesJob()", safeZoneLines), L"\nCan't register mutable output SafeZoneLines");

  job::JobObjGeo2dCircularPos geoPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\n\n<u>Test cases for check of calculated safe zone lines:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto& testCase : s_testCasesSafeZoneLines)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};

    // write positions via geometry interface
    geoPos.setPosCapInfo(cmd::PosCap::POS_3D);
    geoPos.setGeoPosStart(posStart);
    geoPos.setGeoPosEnd(posEnd);

    // write straight line from start to end point into the safe zone line vector
    cmd::SafeZoneLineT addLine {};
    addLine.m_start.m_pose.m_pos = posStart;
    addLine.m_end.m_pose.m_pos = posEnd;
    safeZoneLines.set({{addLine}});

    m_cmd.setCmdType(testCase.m_cmdType);
    m_cmdCircleData.set(testCase.m_circleData);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_expRes);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geoPos.getJobString().c_str()).c_str());

    if (testCase.m_expRes == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geoPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_expPathLength, STD_EPS);

      log(L"\n  check safe zone lines...");
      const auto& lines = safeZoneLines.get().m_lines;
      auto nofElems = lines.size();

      if (nofElems)
      {
        cmd::PositionT centerPoint {};
        LOG_TEST_RESULT(geoPos.getCenterPoint(centerPoint), L"\nUnexpected result while getting center point", job::JobResult::STS_OK);
        double radius;
        LOG_TEST_RESULT(geoPos.getRadius(radius), L"\nUnexpected result while reading radius value", job::JobResult::STS_OK);

        for (std::uint8_t idx=0; idx < nofElems; idx++)
        {
          cmd::PositionT idmPoint = 0.5 * (lines[idx].m_start.m_pose.m_pos + lines[idx].m_end.m_pose.m_pos);
          cmd::PositionT radVector = idmPoint - centerPoint;
          double eps = radius - radVector.norm(); // norm < radius
          RETURN_TEST_RESULT_ANY(eps <= geo::STD_GEO_SAFE_ZONES_PREC, L"\nUnexpected deviation for safe zone line");
        }
      }
    }
  }

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjGeo2dCircularPos::runInvalidDataTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeo2dCircularPos geoPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\n\n<u>Test cases with given invalid data:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto& testCase : s_testCasesInvalidData)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};

    // write positions via geometry interface
    geoPos.setPosCapInfo(cmd::PosCap::POS_3D);
    geoPos.setGeoPosStart(posStart);
    geoPos.setGeoPosEnd(posEnd);

    // set data for circle jobObj
    m_cmd.setCmdType(testCase.m_cmdType);
    m_cmdCircleData.set(testCase.m_circleData);

    // configure active plane
    m_mockActivePlane.setPlaneConfig(testCase.m_planeConfig);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_expRes);
    LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", testCase.m_expMainDiag);
    LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", testCase.m_expDetailDiag);
  }

  // reset active plane
  m_mockActivePlane.resetPlaneConfig();

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo2dCircularPos::run2DTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeo2dCircularPos geoPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\n\n<u>Test cases with 2D kinematics:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  m_mockActivePlane.setPlaneConfig({0, 1, motion::core::job::UNSET_IDX});

  for (const auto& testCase : s_testCasesRadius)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    // Z position should not be accessed, start value is set to NaN!
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], geo::STD_GEO_VALUE_UNUSED};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], 9876543210.123456789};

    // write positions via geometry interface
    geoPos.setPosCapInfo(cmd::PosCap::POS_XY);
    geoPos.setGeoPosStart(posStart);
    geoPos.setGeoPosEnd(posEnd);

    // set data for circle jobObj
    m_cmd.setCmdType(testCase.m_cmdType);
    m_cmdCircleData.set(testCase.m_circleData);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_expRes);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geoPos.getJobString().c_str()).c_str());

    if (testCase.m_expRes == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  preparation was ok");
    }
  }

  m_mockActivePlane.resetPlaneConfig();

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo2dCircularPos::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeo2dCircularPos geoPos;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(geoPos.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = geoPos.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = geoPos.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeo2dCircularPos") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeo2dCircularPos, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(geoPos.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(geoPos.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeo2dCircularPos::geoPosInterfaceTest()
{
  log(L"\n\n<u>Some tests for the geometry part position interface of the JobObject:</u>");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeo2dCircularPos geoPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  m_cmd.setCmdType(cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW);
  cmd::PosCap posCap = cmd::PosCap::POS_3D;
  cmd::PositionT pos{};
  cmd::PositionT startPos {1.0, 1.0, 0.0};
  cmd::PositionT endPos {2.0, 2.0, 2.0};
  cmd::PositionT centerPoint {2.0, 1.0, 0.0};
  double radius {1.0};
  double value {};
  cmd::PositionT derivPos {0.0, 0.0, 1.0};
  cmd::PositionT derivNPos {0.0, 0.0, 0.0};

  std::uint32_t consistCnt;
  consistCnt = geoPos.getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 0);

  log(L"\nSet a new pos capability...");
  geoPos.setPosCapInfo(posCap);
  log(L"\nSet a new pos capability...");
  geoPos.setDirty();

  // write circle data
  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoPos.setGeoPosEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new start pos...");
  LOG_TEST_RESULT(geoPos.setGeoPosStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new center point...");
  LOG_TEST_RESULT(geoPos.setCenterPoint(centerPoint), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new radius...");
  LOG_TEST_RESULT(geoPos.setRadius(radius), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nDelete full circle flag...");
  geoPos.deleteFullCircle();

  log(L"\nCheck consistency counter...");
  consistCnt = geoPos.getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 4);

  // check writtencircle data
  log(L"\nGet start pos...");
  LOG_TEST_RESULT(geoPos.getGeoPosStart(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos, STD_EPS), L"\nUnexpected start position!");
  log(L"\nGet end pos...");
  LOG_TEST_RESULT(geoPos.getGeoPosEnd(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos, STD_EPS), L"\nUnexpected end position!");
  log(L"\nGet center point...");
  LOG_TEST_RESULT(geoPos.getCenterPoint(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(centerPoint, STD_EPS), L"\nUnexpected center point!");
  log(L"\nGet radius...");
  LOG_TEST_RESULT(geoPos.getRadius(value), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(value, L"\nUnexpected radius!", radius);

  log(L"\nGet path type...");
  job::GeoPosPathType pathType;
  pathType = geoPos.getGeoPosPathType();
  LOG_TEST_RESULT(pathType, L"\nUnexpected path type!", job::GeoPosPathType::CIRCULAR);

  log(L"\nGet pos capability...");
  cmd::PosCap capInfo;
  capInfo = geoPos.getPosCapInfo();
  LOG_TEST_RESULT(capInfo, L"\nUnexpected pos cap info!", posCap);

  log(L"\nCheck consistency counter...");
  consistCnt = geoPos.getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 4);

  log(L"\nCheck movement flag...");
  bool flagPosMove {false};
  LOG_TEST_RESULT(geoPos.getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", true);

  // run the jobs
  m_cmdCircleData.getRef().m_size = 0;
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::ERR_INVALID_PARAMETER);

  // read some data
  double pathLength;
  LOG_TEST_RESULT(geoPos.getGeoParamMax(pathLength), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(pathLength, L"\nUnexpected paramMax!", 2.5431085);
  LOG_TEST_RESULT(geoPos.getGeoPosPathLength(pathLength), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(pathLength, L"\nUnexpected pathLength!", 2.5431085);

  double startAngle;
  double endAngle;
  LOG_TEST_RESULT(geoPos.getStartAngle(startAngle), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(startAngle, L"\nUnexpected radius!", math::PI);
  LOG_TEST_RESULT(geoPos.getEndAngle(endAngle), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(endAngle, L"\nUnexpected radius!", math::HALF_PI);

  Eigen::Vector3d rotAxis;
  Eigen::Vector3d refRotAxis {0.0, 0.0, 1.0};
  LOG_TEST_RESULT(geoPos.getRotationAxis(rotAxis), L"\nExpected success!", job::JobResult::STS_OK);
  auto diffVector = rotAxis - refRotAxis;
  auto norm = diffVector.norm();
  LOG_TEST_RESULT_FLT(norm, L"\nUnexpected rotAxis found!", 0.0, STD_EPS);

  cmd::RotationDirection rotDir;
  LOG_TEST_RESULT(geoPos.getRotationDir(rotDir), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(rotDir, L"\nUnexpected radius!", cmd::RotationDirection::CW);

  LOG_TEST_RESULT(geoPos.getGeoPosDeriv(0.0, pos, math::DerivOrder::DER_0, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos, STD_EPS), L"\nUnexpected start position!");

  // set radius to 0: circle will degenerate to a single point
  geoPos.setRadius(0.0);
  LOG_TEST_RESULT(geoPos.getGeoPosDeriv(1.0, pos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(derivPos, STD_EPS), L"\nUnexpected deriv1 for degenerated circle!");

  LOG_TEST_RESULT(geoPos.getGeoPosDeriv(1.0, pos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(derivNPos, STD_EPS), L"\nUnexpected deriv2 for degenerated circle!");

  LOG_TEST_RESULT(geoPos.getGeoPosDeriv(1.0, pos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(derivNPos, STD_EPS), L"\nUnexpected deriv3 for degenerated circle!");
  return S_OK;
}

