#include "stdafx.h"
#include "test_job_obj_geo_bspline_polytrans_ori.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_bspline_polytrans_ori.h"
#include "motion/jobs/geometry/geometry_handler.h"

#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"

#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"

#include "motion/kinematics/interface/euler_angle.h"

REGISTER_TEST(TestJobObjGeoBSplineOri);
REGISTER_TEST_TO_GROUP(TestJobObjGeoBSplineOri, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeoBSplineOri, AutoTest);


using namespace motion::core;

HRESULT TestJobObjGeoBSplineOri::doInit()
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

  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjGeoBSplineOri::doInit()", &m_objPtr);

  m_objPtr.get()->toIObjKin()->getKinCfg()->setRot2LinConversionFactor(0.001);

  return S_OK;
}

HRESULT TestJobObjGeoBSplineOri::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeoBSplineOri::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjGeoBSplinePolytransOri Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= simpleTest( );
  res |= geoOriInterfaceTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeoBSplineOri::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeoBSplinePolytransOri geoBSplineOri;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoBSplineOri.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(geoBSplineOri.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geoBSplineOri.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoBSplineOri.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geoBSplineOri.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable *newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    motion::core::IGeometryReadWritePtr iGeoItfPtr;
    RETURN_TEST_FAILED(IGeometryReadWritePtr::registerPublish( handler, &job::SectionNameList::g_cmdData, "testRegisterFails", &iGeoItfPtr), L"\nCan't register output IGeometryReadWritePtr" );

    log(L"\nTry run registerInputs() with all outputs defined (should return STS_OK)...");
    LOG_TEST_RESULT(geoBSplineOri.registerInputs(handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
    delete handler;
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoBSplineOri::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeoBSplinePolytransOri geoBSplineOri;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(geoBSplineOri.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = geoBSplineOri.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = geoBSplineOri.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeoBSplinePolytransOri") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoBSplinePolytransOri, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(geoBSplineOri.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(geoBSplineOri.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeoBSplineOri::geoOriInterfaceTest()
{
  log(L"\n\n<u>Some tests for the geometry part orientation interface of the JobObject:</u>");

  job::JobObjGeoBSplinePolytransOri geoBSplineOri;
  auto geoOri = static_cast<job::IGeoBSplinePolytransOri*>(&geoBSplineOri);
  cmd::OriCap oriCap = cmd::OriCap::ORI_3D;
  cmd::OrientationT pos {};
  std::array<cmd::OrientationT, 3> startPos {{cmd::OrientationT {0.5, 0.5, 0.5, 0.5}, cmd::OrientationT {0.0, 1.0, 1.0, 1.0}, cmd::OrientationT {0.0, 1.0, 1.0, 1.0}}};
  std::array<cmd::OrientationT, 3> endPos {{cmd::OrientationT {0.2773501, 0.5547002, 0.5547002, 0.5547002}, cmd::OrientationT {0.0, 2.0, 2.0, 2.0}, cmd::OrientationT {0.0, 2.0, 2.0, 2.0}}};
  cmd::OrientationT oriDerivZero {0.0, 0.0, 0.0, 0.0};
  double curveParam = 1.0;

  geoBSplineOri.registerInputs(m_handler);

  std::uint32_t consistCnt;
  consistCnt = geoOri->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 1);

  log(L"\nSet a new start ori and the derivatives...");
  LOG_TEST_RESULT(geoOri->setGeoOriStart(startPos[0]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_1, startPos[1]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_2, startPos[2]), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nSet a new end ori and the derivatives...");
  LOG_TEST_RESULT(geoOri->setGeoOriEnd(endPos[0]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoEndDeriv(math::DerivOrder::DER_1, endPos[1]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoEndDeriv(math::DerivOrder::DER_2, endPos[2]), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nGet start ori...");
  LOG_TEST_RESULT(geoOri->getGeoOriStart(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet end ori...");
  LOG_TEST_RESULT(geoOri->getGeoOriEnd(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nSet geo curve parameter");
  LOG_TEST_RESULT(geoOri->setGeoParamMax(curveParam), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet geo curve parameter");
  double readValue = 0.0;
  LOG_TEST_RESULT(geoOri->getGeoParamMax(readValue), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(readValue, L"\nUnexpected curve parameter!", curveParam);
  LOG_TEST_RESULT(geoOri->getGeoOriPathLength(readValue), L"\nExpected success!", job::JobResult::ERR_FKT_NOT_SUPPORTED);
  // todo: check Ori path length LOG_TEST_RESULT(readValue, L"\nUnexpected curve parameter!", curveParam);
  log(L"\nCheck consistency counter...");
  consistCnt = geoOri->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 8);
  log(L"\nCheck movement flag...");
  bool flagOriMove {false};
  LOG_TEST_RESULT(geoOri->getFlagOriMove(flagOriMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagOriMove, L"\nUnexpected movement flag!", true);

  log(L"\nGet start ori using getGeoOri...");
  LOG_TEST_RESULT(geoOri->getGeoOri(0.0, pos, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet start ori as derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 1st start ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos[1], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 2nd start ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos[2], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 3rd start ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  if (pos.x() == 0 || pos.y() == 0 || pos.z() == 0)
  {
    error(L"\nUnexpected position!");
  }
  else
  {
    log(L"success");
  }

  log(L"\nGet end ori using getGeoOri...");
  LOG_TEST_RESULT(geoOri->getGeoOri(0.0, pos, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet end ori as derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_0, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 1st end ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_1, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos[1], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 2nd end ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_2, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos[2], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 3rd end ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_3, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  if (pos.x() == 0 || pos.y() == 0 || pos.z() == 0)
  {
    error(L"\nUnexpected position!");
  }
  else
  {
    log(L"success");
  }

  log(L"\nGet path type...");
  job::GeoOriPathType pathType;
  pathType = geoOri->getGeoOriPathType();
  LOG_TEST_RESULT(pathType, L"\nUnexpected path type!", job::GeoOriPathType::SPLINE);

  log(L"\nSet a new ori capability info...");
  geoOri->setOriCapInfo(oriCap);
  log(L"\nGet ori capability info...");
  cmd::OriCap capInfo;
  capInfo = geoOri->getOriCapInfo();
  LOG_TEST_RESULT(capInfo, L"\nUnexpected ori cap info!", oriCap);

  log(L"\nGet all derivations at once...");
  motion::core::cmd::OriAndOriDerivs dummyOut;
  LOG_TEST_RESULT(geoOri->getGeoOriDerivAll(0.0, dummyOut, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  if (!(dummyOut.m_oriDerivs.m_oriD1 && dummyOut.m_oriDerivs.m_oriD2 && dummyOut.m_oriDerivs.m_oriD3))
  {
    error(L"\nNot all derivs are set!");
    return E_FAIL;
  }
  LOG_TEST_RESULT_ANY(dummyOut.m_ori.isApprox(startPos[0], STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(dummyOut.m_oriDerivs.m_oriD1.value().isApprox(startPos[1], STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(dummyOut.m_oriDerivs.m_oriD2.value().isApprox(startPos[2], STD_EPS), L"\nUnexpected position!");

  LOG_TEST_RESULT(geoOri->getGeoOriDerivAll(0.0, dummyOut, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  if (!(dummyOut.m_oriDerivs.m_oriD1 && dummyOut.m_oriDerivs.m_oriD2 && dummyOut.m_oriDerivs.m_oriD3))
  {
    error(L"\nNot all derivs are set!");
    return E_FAIL;
  }
  LOG_TEST_RESULT_ANY(dummyOut.m_ori.isApprox(endPos[0], STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(dummyOut.m_oriDerivs.m_oriD1.value().isApprox(endPos[1], STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(dummyOut.m_oriDerivs.m_oriD2.value().isApprox(endPos[2], STD_EPS), L"\nUnexpected position!");

  log(L"\nTest no ori movement at command handling");
  double curveParamZero = geo::STD_GEO_EPS_WAY - geo::STD_GEO_EPS;
  LOG_TEST_RESULT(geoOri->setGeoParamMax(curveParamZero), L"\nExpected success!", job::JobResult::STS_OK);
  // check single getter functions
  LOG_TEST_RESULT(geoOri->getGeoOri(curveParamZero, pos, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet start ori as derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(curveParamZero, pos, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos[0], STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 1st start ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(curveParamZero, pos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(oriDerivZero, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 2nd start ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(curveParamZero, pos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(oriDerivZero, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet 3rd start ori derivation...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(curveParamZero, pos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(oriDerivZero, STD_EPS), L"\nUnexpected position!");

  LOG_TEST_RESULT(geoOri->getGeoOriDerivAll(curveParamZero, dummyOut, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  if (!(dummyOut.m_oriDerivs.m_oriD1 && dummyOut.m_oriDerivs.m_oriD2 && dummyOut.m_oriDerivs.m_oriD3))
  {
    error(L"\nNot all derivs are set!");
    return E_FAIL;
  }
  LOG_TEST_RESULT_ANY(dummyOut.m_ori.isApprox(startPos[0], STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(dummyOut.m_oriDerivs.m_oriD1.value().isApprox(oriDerivZero, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(dummyOut.m_oriDerivs.m_oriD2.value().isApprox(oriDerivZero, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(dummyOut.m_oriDerivs.m_oriD3.value().isApprox(cmd::OrientationT{0, 0, 0, 0}, STD_EPS), L"\nUnexpected position!");
  //reset curveParam
  LOG_TEST_RESULT(geoOri->setGeoParamMax(curveParam), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nTest equal start and end ori and derivatives to check movement flag...");
  LOG_TEST_RESULT(geoOri->setGeoOriEnd(startPos[0]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_1, oriDerivZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_2, oriDerivZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoEndDeriv(math::DerivOrder::DER_1, oriDerivZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoEndDeriv(math::DerivOrder::DER_2, oriDerivZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->getFlagOriMove(flagOriMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagOriMove, L"\nUnexpected movement flag!", false);

  log(L"\nCheck consistency counter...");
  consistCnt = geoOri->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 15);

  log(L"\nReset start/end ori and the derivatives...");
  LOG_TEST_RESULT(geoOri->setGeoOriStart(startPos[0]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_1, startPos[1]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_2, startPos[2]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoOriEnd(endPos[0]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoEndDeriv(math::DerivOrder::DER_1, endPos[1]), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoOri->setGeoEndDeriv(math::DerivOrder::DER_2, endPos[2]), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nTry run getJobString()...");
  std::string jobString = geoBSplineOri.getJobString();
  if (jobString.compare("geoBSplineOri()") != 0)
  {
    error(L"getJobString() returned wrong string for JobObjGeoBSplinePolytransOri, received: %ls", test::StringHelper::utf8ToWide(jobString).c_str());
    return E_FAIL;
  }

  log(L"\nCall getGeoOriDeriv with wrong derivative order...");
  LOG_TEST_RESULT(geoOri->getGeoOriDeriv(4, pos, math::DerivOrder::INT_1, job::PathReference::PATH_START), L"\nExpected error!", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nCall setGeoStartDeriv & setGeoEndDeriv with wrong derivative order...");
  LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_3, cmd::OrientationT {0, 0, 0, 0}), L"\nExpected error!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(geoOri->setGeoEndDeriv(math::DerivOrder::DER_3, cmd::OrientationT {0, 0, 0, 0}), L"\nExpected error!", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nCall setDirty...");
  geoOri->setDirty(); // codeCoverage

  {
    log(L"\nCheck the geometry interface for orientation (should return STS_OK)...");
    IAmCreatable* newObj;
    motion::core::job::IJobDataHandler* handler;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    LOG_TEST_RESULT(geoBSplineOri.registerOutputs(handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
    log(L"\nTry to read geometry interface for orientation, IGeoPosPtr::readRegister() (should return STS_OK)...");
    const motion::core::IGeoOriPtr* iGeoOriPtr{};
    LOG_TEST_RESULT(IGeoOriPtr::registerRead(handler, &motion::core::job::SectionNameList::g_cmdData, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoBSplineOri::geoOriInterfaceTest()", iGeoOriPtr), L"Command should return STS_OK.", job::JobResult::STS_OK);

    log(L"\nGet path type...");
    job::GeoOriPathType pathTypeItf;
    pathTypeItf = iGeoOriPtr->get()->getGeoOriPathType();
    LOG_TEST_RESULT(pathTypeItf, L"\nUnexpected path type!", job::GeoOriPathType::SPLINE);
    delete handler;
  }

  {
    log(L"\nUse IOrientationCurve mockup and do some error test cases...");
    MockOrientationCurve* oriCurve = new MockOrientationCurve(); //will be deleted with geoBSplineOri object
    geoBSplineOri.setIpoSpline(oriCurve);
    log(L"\nTest getGeoOri, getGeoOriDeriv, getGeoOriDerivAll (expect error)...");
    LOG_TEST_RESULT(geoBSplineOri.getGeoOri(0.0, pos, job::PathReference::PATH_START), L"\nExpected error!", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(geoBSplineOri.getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected error!", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(geoBSplineOri.getGeoOriDerivAll(0.0, dummyOut, job::PathReference::PATH_START), L"\nExpected error!", job::JobResult::ERR_NOK);

    log(L"\nSet new start deriv and test getGeoOri, getGeoOriDeriv, getGeoOriDerivAll again (expect error)...");
    LOG_TEST_RESULT(geoOri->setGeoStartDeriv(math::DerivOrder::DER_2, cmd::OrientationT {0, 0, 0, 0}), L"\nExpected succes!", job::JobResult::STS_OK);
    LOG_TEST_RESULT(geoBSplineOri.getGeoOri(0.0, pos, job::PathReference::PATH_START), L"\nExpected error!", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(geoBSplineOri.getGeoOriDeriv(0.0, pos, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected error!", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(geoBSplineOri.getGeoOriDerivAll(0.0, dummyOut, job::PathReference::PATH_START), L"\nExpected error!", job::JobResult::ERR_NOK);
  }

  return S_OK;
}

