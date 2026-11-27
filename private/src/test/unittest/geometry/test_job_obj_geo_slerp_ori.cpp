#include "stdafx.h"
#include "test_job_obj_geo_slerp_ori.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_slerp_ori.h"
#include "motion/jobs/geometry/geometry_handler.h"

#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"

#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"

#include "motion/kinematics/interface/euler_angle.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"

REGISTER_TEST(TestJobObjGeoSlerpOri);
REGISTER_TEST_TO_GROUP(TestJobObjGeoSlerpOri, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeoSlerpOri, AutoTest);


using namespace motion::core;



std::vector<TestJobObjGeoSlerpOri::TestCases> TestJobObjGeoSlerpOri::s_testCases =
{
  //                                              -------------------------------------------- INPUT ---------------------------------------------------------------------------   ------------------- OUTPUT ----------------------
  //  Name                                        start orientation  target orientation      additional attribute                           ori capability                        interpolated path length total path length   interpolated orientation  expected result         expected ori mode                    expected axis limits    expected main diagnosis                   expected detailed diagnosis
  {L"1.1 same ori (path length 0)",             {10.0, 20.0, 40.0},  {10.0, 20.0, 40.0},     motion::core::cmd::AddAttributes::UNDEF,       motion::core::cmd::OriCap::ORI_2A,    {0.0},                   0.0,               {1.0, 0.0, 0.0},           job::JobResult::STS_OK},
  {L"1.2 two ori axes",                         {0.0},               {0.0, 3.0, 4.0},        motion::core::cmd::AddAttributes::UNDEF,       motion::core::cmd::OriCap::ORI_2A,    {0.0049996343993333},    0.004999634,       {1.0, 0.0, 0.0},           job::JobResult::STS_OK},
  {L"1.3 neg rot dir",                          { 10.0, 20.0, 40.0 },{ 10.0, 20.0, 40.0 },   motion::core::cmd::AddAttributes::NEG_ROT_DIR, motion::core::cmd::OriCap::ORI_1D_X,  {0.0},                   0.0,               {1.0, 0.0, 0.0},           job::JobResult::STS_OK, motion::core::cmd::OriMode::NEG_DIR},
  {L"1.4 pos rot dir",                          { 0.0 },             { 0.0, 3.0, 4.0 },      motion::core::cmd::AddAttributes::POS_ROT_DIR, motion::core::cmd::OriCap::ORI_1D_Z,  {0.0049996343993333},    0.004999634,       {1.0, 0.0, 0.0},           job::JobResult::STS_OK, motion::core::cmd::OriMode::POS_DIR},
  {L"1.5 determine dir",                        { 0.0 },             { 0.0, 0.0, 270.0 },    motion::core::cmd::AddAttributes::UNDEF,       motion::core::cmd::OriCap::ORI_1D_Z,  {0.270},                 0.270,             {0.0, 0.0, 270.0},         job::JobResult::STS_OK, motion::core::cmd::OriMode::POS_DIR, {-5, 1000.0}},
  {L"1.6 direction with non-1D orientation",    { 0.0 },             { 0.0, 3.0, 4.0 },      motion::core::cmd::AddAttributes::POS_ROT_DIR, motion::core::cmd::OriCap::ORI_2A,    {0.0049996343993333},    0.004999634,       {1.0, 0.0, 0.0},           job::JobResult::STS_OK, motion::core::cmd::OriMode::DEFAULT, {-1000.0, 1000.0},      MAIN_DIAG_MOTION_CORE_F2_CMDKIN_GEOMETRY, DETAILED_DIAG_GEO_INVALID_ORI_ATTRIBUTE},

};
HRESULT TestJobObjGeoSlerpOri::doInit()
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

  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjGeoSlerpOri::doInit()", &m_objPtr);
  ICmdPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoSlerpOri::doInit()", &m_cmdPtr);
  IGeometryReadPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoSlerpOri::doInit()", &m_geoItf);
  KinAxsCfg::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoSlerpOri::doInit()", &m_kinAxsCfg);
  OriDir1D::registerPublish(m_handler, &job::SectionNameList::g_getAbsEndPos, "TestJobObjGeoSlerpOri::doInit()", &m_oriDir);
  KinStartPos::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjGeoSlerpOri::doInit()", &m_startPosACS);

  m_objPtr.get()->toIObjKin()->getKinCfg()->setRot2LinConversionFactor(0.001);

  return S_OK;
}

HRESULT TestJobObjGeoSlerpOri::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeoSlerpOri::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjGeoSlerpOri Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= runAllTestCases( );
  res |= simpleTest( );
  res |= geoOriInterfaceTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeoSlerpOri::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeoSlerpOri geoSlerpOri;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoSlerpOri.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(geoSlerpOri.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geoSlerpOri.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoSlerpOri.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoSlerpOri.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable *newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    motion::core::IGeometryReadWritePtr iGeoItfPtr;
    RETURN_TEST_FAILED(IGeometryReadWritePtr::registerPublish( handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoLinearPos (not really written)", &iGeoItfPtr), L"\nCan't register output IGeometryReadWritePtr" );
    log( L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)..." );
    LOG_TEST_RESULT( geoSlerpOri.registerInputs( handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    RETURN_TEST_FAILED(IGeometryReadPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "testRegisterFails", &m_geoItf), L"\nCan't register output GeoIF");
    RETURN_TEST_FAILED(KinAxsCfg::registerPublish(handler, &job::SectionNameList::g_cmdData, "testRegisterFails", &m_kinAxsCfg), L"\nCan't register output KinAxsCfg");
    RETURN_TEST_FAILED(IObjPtr::registerPublish(handler, &job::SectionNameList::g_objData, "testRegisterFails", &m_objPtr), L"\nCan't register output IObjPtr");
    RETURN_TEST_FAILED(ICmdPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "testRegisterFails", &m_cmdPtr), L"\nCan't register output ICmdPtr");
    RETURN_TEST_FAILED(OriDir1D::registerPublish(handler, &job::SectionNameList::g_getAbsEndPos, "testRegisterFails", &m_oriDir), L"\nCan't register output OriDir1D");

    log(L"\nTry run registerInputs() with all outputs defined (should return STS_OK)...");
    LOG_TEST_RESULT(geoSlerpOri.registerInputs(handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
    delete handler;
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoSlerpOri::runAllTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeoSlerpOri geoSlerpOri;
  job::GeometryHandler geoHandler{};
  test::MockGeoAddAxes mockGeoAddAxes {};
  geoHandler.setGeoOriItf(&geoSlerpOri);
  geoHandler.setGeoAddAxesItf(&mockGeoAddAxes);
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));
  m_geoItf.set(dynamic_cast<job::IGeometryRead*>(&geoHandler));

  log(L"\n\n<u>Test good case:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoSlerpOri.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoSlerpOri.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(motion::core::OriMode1DJD::registerRead(m_handler, &job::SectionNameList::g_checkGeo, job::SectionMatchMode::MATCH_SECTION_EXACT,
    "TestJobObjGeoSlerpOri::runAllTestCases()", m_oriMode1D), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoSlerpOri.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto &testCase : s_testCases)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    m_mockObj.getDiagnosis()->clear();
    m_oriDir.set(testCase.m_rotDir);

    geoHandler.setKinPoseInfo({{motion::core::cmd::AxisInfo::TRAFO_MEMBER}, {}, {testCase.m_oriCap}, motion::core::cmd::CoordSys::PCS});
    m_axs.getAxsCfg()->setLimPosMin(testCase.m_axisPosLimits[0]);
    m_axs.getAxsCfg()->setLimPosMax(testCase.m_axisPosLimits[1]);
    m_kinAxsCfg.getRef().m_axsCfg[0] = m_axs.getAxsCfg();

    orientation::EulerAngles eulerAngles;
    orientation::Orientation orientation;

    // calculate start quaternion
    eulerAngles.initFromEulerAngles(orientation::EulerConvention::ZYZ_intrinsic, testCase.m_startOri[0], testCase.m_startOri[1], testCase.m_startOri[2]);
    orientation = eulerAngles.toOrientation();
    geoSlerpOri.setGeoOriStart(orientation.getQuaternion());

    // calculate start quaternion
    eulerAngles.initFromEulerAngles(orientation::EulerConvention::ZYZ_intrinsic, testCase.m_targetOri[0], testCase.m_targetOri[1], testCase.m_targetOri[2]);
    orientation = eulerAngles.toOrientation();
    cmd::OrientationT orientationEnd = orientation.getQuaternion();
    geoSlerpOri.setGeoOriEnd(orientationEnd);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_result == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_result);

    if (testCase.m_expectedMainDiagCode != 0U)
    {
      LOG_TEST_RESULT(m_mockObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis!", testCase.m_expectedMainDiagCode);
      LOG_TEST_RESULT(m_mockObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis!", testCase.m_expectedDetailedDiagCode);
    }
    else
    { // Ori mode has to be set only if there was no diagnosis error
      LOG_TEST_RESULT(m_oriMode1D->get(), L"\nUnexpected orientation mode found!", testCase.m_expectedOriMode);
    }

    log( L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide( geoSlerpOri.getJobString( ).c_str( ) ).c_str( ) );

    if (testCase.m_result == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      LOG_TEST_RESULT(geoSlerpOri.getGeoParamMax(m_pathWayOri), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(m_pathWayOri, L"\nUnexpected path length found!", testCase.m_pathLenght, STD_EPS);

      log(L"\n  check interpolated ori...");
      cmd::OrientationT ipoOri;
      LOG_TEST_RESULT(geoSlerpOri.getGeoOri(testCase.m_ipoLength, ipoOri, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
      LOG_TEST_RESULT_ANY(ipoOri.isApprox(orientationEnd, STD_EPS), L"\nUnexpected position found!");
    }
  }

  log(L"\ndone!\n");

  return res;
}
HRESULT TestJobObjGeoSlerpOri::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeoSlerpOri geoSlerpOri;
  geoSlerpOri.setDirty();

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(geoSlerpOri.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = geoSlerpOri.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = geoSlerpOri.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeoSlerpOri") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoSlerpOri, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(geoSlerpOri.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(geoSlerpOri.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeoSlerpOri::geoOriInterfaceTest()
{
  log(L"\n\n<u>Some tests for the geometry part orientation interface of the JobObject:</u>");

  job::JobObjGeoSlerpOri geoSlerpOri;
  auto geoOri = static_cast<job::IGeoOri*>(&geoSlerpOri);
  cmd::OriCap oriCap = cmd::OriCap::ORI_3D;
  cmd::OrientationT pos {};
  cmd::OrientationT startPos{0.5, 0.5, 0.5, 0.5};
  cmd::OrientationT endPos{0.2581989, 0.5163978, 0.7745967, 0.2581989};
  cmd::OrientationT midPos{1.0, 0.0, 0.0, 0.0};
  cmd::OrientationT deriv1Pos{0.0, -5.2623656949971274, 15.787097084991382, 5.2623656949971274};
  cmd::OrientationT derivNPos{0.0, 0.0, 0.0, 0.0};

  geoSlerpOri.registerInputs(m_handler);

  std::uint32_t consistCnt;
  consistCnt = geoOri->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 1);

  log(L"\nSet a new end ori...");
  LOG_TEST_RESULT(geoOri->setGeoOriEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new start ori...");
  LOG_TEST_RESULT(geoOri->setGeoOriStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new ori capability info...");
  geoOri->setOriCapInfo(oriCap);
  log(L"\nCheck consistency counter...");
  consistCnt = geoOri->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 3);
  log(L"\nGet start ori...");
  LOG_TEST_RESULT(geoOri->getGeoOriStart(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet end ori...");
  LOG_TEST_RESULT(geoOri->getGeoOriEnd(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet mid ori...");
  LOG_TEST_RESULT(geoOri->getGeoOri(0.0, pos, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet mid ori as derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(2.5, pos, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet 1st derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(1.5, pos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(deriv1Pos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 2nd derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(1.9, pos, math::DerivOrder::DER_2, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(derivNPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 3rd derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(4, pos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(derivNPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 4rd derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(3.2, pos, static_cast<math::DerivOrder>(4), job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::ERR_INVALID_PARAMETER);
  log(L"\nCheck movement flag...");
  bool flagOriMove {false};
  LOG_TEST_RESULT(geoOri->getFlagOriMove(flagOriMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagOriMove, L"\nUnexpected movement flag!", true);

  log(L"\nSet a new end ori...");
  LOG_TEST_RESULT(geoOri->setGeoOriEnd(startPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet path length...");
  double pathWayOri {};
  geoOri->getGeoParamMax(pathWayOri);
  LOG_TEST_RESULT_FLT(pathWayOri, L"\nUnexpected path length!", 0.0, STD_EPS);
  log(L"\nCheck movement flag...");
  LOG_TEST_RESULT(geoOri->getFlagOriMove(flagOriMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagOriMove, L"\nUnexpected movement flag!", false);

  log(L"\nGet path type...");
  job::GeoOriPathType pathType;
  pathType = geoOri->getGeoOriPathType();
  LOG_TEST_RESULT(pathType, L"\nUnexpected path type!", job::GeoOriPathType::SLERP);

  log(L"\nGet ori capability info...");
  cmd::OriCap capInfo;
  capInfo = geoOri->getOriCapInfo();
  LOG_TEST_RESULT(capInfo, L"\nUnexpected ori cap info!", oriCap);

  log(L"\nCheck consistency counter...");
  consistCnt = geoOri->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 4);

  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoOri->setGeoOriEnd(midPos), L"\nExpected success!", job::JobResult::STS_OK);
  pathWayOri = 1.23;
  log(L"\nGet path length...");
  LOG_TEST_RESULT(geoOri->getGeoParamMax(pathWayOri), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(pathWayOri, L"\nUnexpected path length!", 0.12, STD_EPS);
  LOG_TEST_RESULT(geoOri->getGeoOriPathLength(pathWayOri), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(pathWayOri, L"\nUnexpected path length!", 0.12, STD_EPS);

  log(L"\nCheck the geometry interface for orientation (should return STS_OK)...");
  IAmCreatable* newObj;
  motion::core::job::IJobDataHandler* handler;
  m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
  handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

  LOG_TEST_RESULT(geoSlerpOri.registerOutputs(handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  log(L"\nTry to read geometry interface for orientation, IGeoPosPtr::readRegister() (should return STS_OK)...");
  const motion::core::IGeoOriPtr* iGeoOriPtr {};
  LOG_TEST_RESULT(IGeoOriPtr::registerRead(handler, &motion::core::job::SectionNameList::g_cmdData, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoSlerpOri::geoOriInterfaceTest()", iGeoOriPtr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nGet path type...");
  job::GeoOriPathType pathTypeItf;
  pathTypeItf = iGeoOriPtr->get()->getGeoOriPathType();
  LOG_TEST_RESULT(pathTypeItf, L"\nUnexpected path type!", job::GeoOriPathType::SLERP);
  delete handler;


  return S_OK;
}

