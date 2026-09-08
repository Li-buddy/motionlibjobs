#include "stdafx.h"
#include "test_job_obj_geo_poly5_pos.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_poly5_pos.h"
#include "motion/jobs/interface/i_geo_poly5_pos.h"
#include "motion/jobs/obj_register.h"

#include "motion/test/test_helper.h"
#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"
#include "motion/kinematics/helper/result_helper_kin.h"

REGISTER_TEST(TestJobObjGeoPoly5Pos);
REGISTER_TEST_TO_GROUP(TestJobObjGeoPoly5Pos, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeoPoly5Pos, AutoTest);

using namespace motion::core;

TestJobObjGeoPoly5Pos::~TestJobObjGeoPoly5Pos()
{
}

// ToDo KinPose
const cmd::KinPose POS1{ cmd::poseFromVect({9, 0, 0},    {1,0,0,0}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0} };
const cmd::KinPose POS2{ cmd::poseFromVect({10, 1, 0},   {1,0,0,0}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 0} };
const cmd::KinPose DRV1{ cmd::poseFromVect({1, 0, 0},    {1,0,0,0}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 0} };
const cmd::KinPose DRV2{ cmd::poseFromVect({0, 1, 0},    {1,0,0,0}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 0} };
const cmd::KinPose DERIV_N{ cmd::poseFromVect({0, 0, 0}, {1,0,0,0}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 0} };

std::vector<TestJobObjGeoPoly5Pos::TestCases> TestJobObjGeoPoly5Pos::s_testCases =
{
   //                                                                 -------------------------------------------- INPUT --------------------------------------------   ---------- OUTPUT ---------                                
   //  Name                                                           start position  end position  start deriv1  start deriv2  end deriv1  end deriv 2  curve length     interpolated position          expected result         sample points
   {L"1.1 90 degree corner, c = 1.701 * Lx",                          POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     1.707107,        {10.0, 1.0},                   job::JobResult::STS_OK, 1000          },
   {L"1.2 90 degree corner, large c",                                 POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     5.707107,        {10.0, 1.0},                   job::JobResult::STS_OK, 1000          },
   {L"1.3 90 degree corner, small c",                                 POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     0.707107,        {10.0, 1.0},                   job::JobResult::STS_OK, 1000          },
   {L"1.4 Same start and end position and derivatives",               {{{0, 0, 0}}},  {{{0, 0, 0}}}, {{{1, 2, 0}}}, {{{-2, 1, 0}}}, {{{1, 2, 0}}}, {{{-2, 1, 0}}}, 1.0,   {},                            job::JobResult::STS_OK, 1000},
   {L"1.5 Same start and end position and zero derivatives",          {{{1, 2, 3}}},  {{{1, 2, 3}}}, DERIV_N,     DERIV_N,      DERIV_N,    DERIV_N,      1.0,            {},                            job::JobResult::STS_OK, 1000, false},
   {L"1.6 Same start and end position and nearly zero derivatives",   {{{1, 2, 3}}},  {{{1, 2, 3}}}, {{{1E-13, -2E-11, 5E-12}}}, {{{-2E-11, 7E-12, 1E-13}}}, {{{-2E-12, -3E-13, 6E-11}}}, {{{2E-11, 4E-12, 6E-14}}}, 1.0, {}, job::JobResult::STS_OK, 1000, false},
   {L"1.7 Nearly same start and end position and zero derivatives",   {{{1, 2+5E-10, 3}}}, {{{1+1E-10, 2, 3-2E-10}}}, DERIV_N, DERIV_N, DERIV_N, DERIV_N, 1.0,            {},                            job::JobResult::STS_OK, 1000, false},
   {L"1.8 Zero curve param at 90 degree corner",                      POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     geo::STD_GEO_EPS_WAY-geo::STD_GEO_EPS, {},      job::JobResult::STS_OK, 1000, false   },

};

HRESULT TestJobObjGeoPoly5Pos::doInit()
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

  return S_OK;
}

HRESULT TestJobObjGeoPoly5Pos::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeoPoly5Pos::doTest()
{
  HRESULT res = S_OK;
  log(L"\n<BLUE><b>------- JobObject JobObjGeoPoly5Pos Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= runAllTestCases( );
  res |= simpleTest( );
  res |= geoInterfaceTest();
  res |= checkSafeZoneLines();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeoPoly5Pos::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeoPoly5Pos psb;

  log(L"\n------- Test some error handling ---------\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(psb.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(psb.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(psb.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(psb.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(psb.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable *newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    log( L"\nTry run registerInputs() without any outputs defined but with a valid handler(should return STS_OK)..." );
    LOG_TEST_RESULT( psb.registerInputs( handler ), L"Command should return STS_OK.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    GroupParGeometry* groupParGeometry {};
    RETURN_TEST_FAILED(GroupParGeometry::registerPublish(handler, &job::SectionNameList::g_posPCSReady, "TestJobObjGeoPoly5Pos", groupParGeometry), L"\nCan't register publish groupParGeometry");
    log(L"\nTry run registerInputs() with GroupParGeometry is published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(psb.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    delete handler;
  }

  {
    // register outputs test cases
    {
      IAmCreatable* newObj;
      m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
      motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

      ::motion::core::IGeoPosPtr iGeoPosPtr;
      RETURN_TEST_FAILED(IGeoPosPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoPoly5Pos::testRegisterFails() (not really written)", &iGeoPosPtr), L"\nCan't register output IGeoPosPtr");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(psb.registerOutputs(handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

      delete handler;
    }
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoPoly5Pos::runAllTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeoPoly5Pos psb;

  log(L"\n------- Test good case ---------\n");

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(psb.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry to read GroupGeometry and check value...");
  GroupParGeometry m_groupParGeometry {cmd::GroupParamGeometry::GROUP_PARAMETRIZATION};
  RETURN_TEST_FAILED(GroupParGeometry::registerPublishMutable(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoPoly5Pos", m_groupParGeometry), L"\nCan't register publish groupParGeometry");


  GroupParGeometry* groupGeo{};
  LOG_TEST_RESULT(GroupParGeometry::registerReadMutable(m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoSplinePos::runAllTestCases()", groupGeo), L"\n registerRead failed for GroupGeometry", job::JobResult::STS_OK);
  LOG_TEST_RESULT(groupGeo->get(), L"\n Unexpected value for GroupGeometry", cmd::GroupParamGeometry::GROUP_PARAMETRIZATION);

  const ::motion::core::IGeoPosPtr* iGeoPosPtr {};
  LOG_TEST_RESULT(IGeoPosPtr::registerRead(m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoPoly5Pos::runAllTestCases()", iGeoPosPtr),L"\n registerRead failed for IGeoPosPtr", job::JobResult::STS_OK);

  job::IGeoPoly5Pos* splineIF = static_cast<job::IGeoPoly5Pos*>(iGeoPosPtr->get());
  
  for (const auto &testCase : s_testCases)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    splineIF->setPosCapInfo(::motion::core::cmd::PosCap::POS_3D);
    splineIF->setGeoPosStart( testCase.m_startPos.m_pose.m_pos);
    splineIF->setGeoPosEnd( testCase.m_endPos.m_pose.m_pos);
    splineIF->setGeoStartDeriv(motion::core::math::DerivOrder::DER_1, testCase.m_startDeriv1.m_pose.m_pos);
    splineIF->setGeoStartDeriv(motion::core::math::DerivOrder::DER_2, testCase.m_startDeriv2.m_pose.m_pos);
    splineIF->setGeoEndDeriv(motion::core::math::DerivOrder::DER_1, testCase.m_endDeriv1.m_pose.m_pos);
    splineIF->setGeoEndDeriv(motion::core::math::DerivOrder::DER_2, testCase.m_endDeriv2.m_pose.m_pos);
    splineIF->setGeoParamMax(testCase.m_curveLength);

    bool flagPosMove {};
    LOG_TEST_RESULT(splineIF->getFlagPosMove(flagPosMove), L"\nUnexpected result while getFlagPosMove", job::JobResult::STS_OK);
    LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", testCase.m_isPosMoveExp);

    if (testCase.m_isPosMoveExp)
    {
      double curveParamMax;
      splineIF->getGeoParamMax(curveParamMax);

      // run the jobs
      m_list->resetJobListExecution();
      log(L"\n  run the jobs (expect %ls)...", testCase.m_result == job::JobResult::STS_OK ? L"success" : L"error");
      LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_result);

      log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(psb.getJobString().c_str()).c_str());

      // clear sample data
      m_posVector[0].clear();
      m_posVector[1].clear();
      m_posVector[2].clear();
      std::uint32_t nofSamples = testCase.m_nofSamples;
      if (nofSamples > 1)
      {
        cmd::KinPose pos {};
        for (std::uint32_t cnt = 0; cnt < (nofSamples + 1); cnt++)
        {
          double actCurveParam = curveParamMax * cnt / nofSamples;
          splineIF->getGeoPos(actCurveParam, pos.m_pose.m_pos);
          m_posVector[0].push_back(pos.m_pose.m_pos.x());
          m_posVector[1].push_back(pos.m_pose.m_pos.y());
          m_posVector[2].push_back(pos.m_pose.m_pos.z());
        }

        test::DynamicsHelper helper(this);
        // plot curve
        helper.plotArrayXY(m_posVector[0], m_posVector[1], L"X/Y, polynomial");

        std::vector<double> path;
        path.clear();
        std::vector < std::vector<double> > data;
        data.clear();
        data.push_back(m_posVector[0]);
        data.push_back(m_posVector[1]);
        data.push_back(m_posVector[2]);
        path.clear();
        helper.get1DPos(data, path);
        // plot path length over time
        helper.plotArray(path, L"way(t)", 1.0 / nofSamples);

        std::vector<double> vel;
        std::vector<double> acc;
        std::vector<double> jrk;
        helper.differentiate(path, vel, acc, jrk, 1.0 / nofSamples);

        // plot vel over time
        helper.plotArray(vel, L"pathVel(t)", 1.0 / nofSamples);
      }
    }
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoPoly5Pos::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeoPoly5Pos psb;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(psb.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = psb.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = psb.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeoPoly5Pos") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoPoly5Pos, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(psb.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(psb.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeoPoly5Pos::geoInterfaceTest()
{
  log(L"\n\n<u>Some tests for the path geometry interface of the JobObject:</u>");

  auto geoPoly5Pos = std::make_unique<job::JobObjGeoPoly5Pos>();
  auto geo = static_cast<job::IGeoPoly5Pos*>(geoPoly5Pos.get());
  cmd::KinPose pos;

  //Simulate two commands which are connected in the corner with a poly5 spline (poly transition).
  //First Command runs from [0|0|0] to [2|0|0]. Second command runs from [2|0|0] to [2|2|0].
  //Poly5 spline starts at [1|0|0] and ends at [2|1|0]. So, the length to the edge [2|0|0] is for L1=1 and L2=1
  //Derivation 1 at start point is [1|0|0], only changes in X-Direction
  //Derivation 1 at end point is   [0|1|0], only changes in Y-Direction
  //Derivation 2 at start point is [0|0|0]
  //Derivation 2 at end point is   [0|0|0]
  const cmd::KinPose START_POS {cmd::poseFromVect({1, 0}), {}};
  const cmd::KinPose END_POS {cmd::poseFromVect({2, 1}), {}};

  double l1 = END_POS.m_pose.m_pos.x() - START_POS.m_pose.m_pos.x();
  double l2 = END_POS.m_pose.m_pos.y() - START_POS.m_pose.m_pos.y();
  //CURVE_PARAM_MAX = (L1+L2+Dist(L1,L2))*0,5
  const double CURVE_PARAM_MAX {0.5 * (l1 + l2 + sqrt((l1 * l1) + (l2 * l2)))};

  //Expected values, are determined with the excel - sheet:
  //https://inside-docupedia.bosch.com/confluence/download/attachments/1857094814/RechnerQuintischesPolynom.xlsx?version=1&modificationDate=1684236573000&api=v2
  const cmd::KinPose EXP_POS_CURVE_PAR_1 {cmd::poseFromVect({1.853680294, 0.338961668}), {}};
  const cmd::KinPose EXP_DER1_CURVE_PAR_1 {cmd::poseFromVect({0.524102019, 0.778936014}), {}};
  const cmd::KinPose EXP_DER2_CURVE_PAR_1 {cmd::poseFromVect({-0.978336206, 0.727291279}), {}};
  const cmd::KinPose EXP_DER3_CURVE_PAR_1 {cmd::poseFromVect({-0.451880867, -1.158374904}), {}};
  const cmd::KinPose DERIV_1_START {cmd::poseFromVect({1, 0}), {}};
  const cmd::KinPose DERIV_1_END {cmd::poseFromVect({0, 1}), {}};
  const double CURVE_PAR_1 = 1.0; //Test path: Distance from spline start

  geoPoly5Pos->registerInputs(m_handler);
  
  log(L"\nCheck consistency counter...");
  LOG_TEST_RESULT(geo->getConsistencyCounter(), L"\nUnexpected consistency counter value!", 1);
  log(L"\nSet a cap Info...");
  geo->setPosCapInfo(::motion::core::cmd::PosCap::POS_3D);
  log(L"\nCheck consistency counter behind setter function ...");
  LOG_TEST_RESULT(geo->getConsistencyCounter(), L"\nUnexpected consistency counter value!", 2);

  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geo->setGeoPosEnd(END_POS.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new start pos...");
  LOG_TEST_RESULT(geo->setGeoPosStart(START_POS.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a corner pos...");
  LOG_TEST_RESULT(geo->setGeoCornerPos(START_POS.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet corner pos...");
  LOG_TEST_RESULT(geo->getGeoCornerPos(pos.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", START_POS.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nSet geo curve param...");
  LOG_TEST_RESULT(geo->setGeoParamMax(CURVE_PARAM_MAX), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet start pos...");
  LOG_TEST_RESULT(geo->getGeoPosStart(pos.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", START_POS.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet end pos...");
  LOG_TEST_RESULT(geo->getGeoPosEnd(pos.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", END_POS.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nSet start and end derivates ...");
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_1, DERIV_1_START.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_1, DERIV_1_END.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_2, DERIV_N.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_2, DERIV_N.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nCheck if the start derivates are set...");
  cmd::KinPose deriv;
  LOG_TEST_RESULT(geo->getGeoPosDeriv(0.0, deriv.m_pose.m_pos, motion::core::math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_pose.m_pos.data(), L"\nUnexpected derivation!", DERIV_1_START.m_pose.m_pos.data(), deriv.m_pose.m_pos.size(), STD_EPS);
  LOG_TEST_RESULT(geo->getGeoPosDeriv(0.0, deriv.m_pose.m_pos, motion::core::math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_pose.m_pos.data(), L"\nUnexpected derivation!", DERIV_N.m_pose.m_pos.data(), deriv.m_pose.m_pos.size(), STD_EPS);
  log(L"\nCheck if the end derivates are set...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(0.0, deriv.m_pose.m_pos, motion::core::math::DerivOrder::DER_1, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_pose.m_pos.data(), L"\nUnexpected derivation!", DERIV_1_END.m_pose.m_pos.data(), deriv.m_pose.m_pos.size(), STD_EPS);
  LOG_TEST_RESULT(geo->getGeoPosDeriv(0.0, deriv.m_pose.m_pos, motion::core::math::DerivOrder::DER_2, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_pose.m_pos.data(), L"\nUnexpected derivation!", DERIV_N.m_pose.m_pos.data(), deriv.m_pose.m_pos.size(), STD_EPS);


  log(L"\nGet pos from start...");
  LOG_TEST_RESULT(geo->getGeoPos(CURVE_PAR_1, pos.m_pose.m_pos, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", EXP_POS_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet pos as derivation...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_0), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected derivation!", EXP_POS_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet derivation1 at way 1...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_1), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected derivation!", EXP_DER1_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet derivation2 at way 1...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_2), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected derivation!", EXP_DER2_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet derivation3 at way 1...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_3), L"\nExpected error!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected derivation!", EXP_DER3_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);

  double curveParamMax {};
  log(L"\nGet max curve parameter...");
  LOG_TEST_RESULT(geo->getGeoParamMax(curveParamMax), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet pos from end...");
  LOG_TEST_RESULT(geo->getGeoPos(curveParamMax - CURVE_PAR_1, pos.m_pose.m_pos, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", EXP_POS_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet pos as derivation from end...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(curveParamMax - CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_0, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", EXP_POS_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet derivation1 from end...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(curveParamMax - CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_1, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", EXP_DER1_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet derivation2 from end...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(curveParamMax - CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_2, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", EXP_DER2_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);
  log(L"\nGet derivation3 from end...");
  LOG_TEST_RESULT(geo->getGeoPosDeriv(curveParamMax - CURVE_PAR_1, pos.m_pose.m_pos, motion::core::math::DerivOrder::DER_3, job::PathReference::PATH_END), L"\nExpected error!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_pose.m_pos.data(), L"\nUnexpected position!", EXP_DER3_CURVE_PAR_1.m_pose.m_pos.data(), pos.m_pose.m_pos.size(), STD_EPS);

  log(L"\nCheck movement flag...");
  bool flagPosMove {false};
  LOG_TEST_RESULT(geo->getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", true);

  log(L"\nDo some general Checks...");
  log(L"\nGet path type...");
  job::GeoPosPathType type = geo->getGeoPosPathType();
  LOG_TEST_RESULT(type, L"\nUnexpected path type!", job::GeoPosPathType::SPLINE);

  log(L"\nSet an invalid curve param and run calculation...");
  LOG_TEST_RESULT(geo->setGeoParamMax(0.0), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->getGeoPos(1.0, pos.m_pose.m_pos, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(geo->getGeoPosDeriv(1.0, pos.m_pose.m_pos), L"\nExpected success!", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nSet an valid curve param...");
  LOG_TEST_RESULT(geo->getGeoParamMax(curveParamMax), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(curveParamMax, L"\nUnexpected curveParamMax!", 0.0, STD_EPS);
  LOG_TEST_RESULT(geo->setGeoParamMax(CURVE_PARAM_MAX), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->getGeoParamMax(curveParamMax), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(curveParamMax, L"\nExpected success!", CURVE_PARAM_MAX);
  double wayPosMax {};
  LOG_TEST_RESULT(geo->getGeoPosPathLength(wayPosMax), L"\nExpected success!", job::JobResult::ERR_FKT_NOT_SUPPORTED);
  // todo: check if valid wayPosMax LOG_TEST_RESULT(wayPosMax, L"\nExpected success!", ???);

  log(L"\nSet end to start pos to check movement flag ...");
  LOG_TEST_RESULT(geo->setGeoPosEnd(START_POS.m_pose.m_pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_1, {0, 0, 0}), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_2, {0, 0, 0}), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_1, {0, 0, 0}), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_2, {0, 0, 0}), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", false);

  log(L"\nError test for Set and get derivations of not existing order...");
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::INT_1, DERIV_N.m_pose.m_pos), L"\nExpected invalid parameter!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::INT_1, DERIV_N.m_pose.m_pos), L"\nExpected invalid parameter!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(geo->getGeoPosDeriv(0.0, deriv.m_pose.m_pos, motion::core::math::DerivOrder::INT_1, job::PathReference::PATH_END), L"\nExpected invalid parameter!", job::JobResult::ERR_INVALID_PARAMETER);

  return S_OK;
}


HRESULT TestJobObjGeoPoly5Pos::checkSafeZoneLines()
{
  log(L"\nTest cases for check of safe zone lines;");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  SafeZoneLines safeZoneLines {};
  GroupParGeometry groupParGeo {};
  cmd::PositionT corner {10, 10, 0};
  RETURN_TEST_FAILED(SafeZoneLines::registerPublishMutable(m_handler, &job::SectionNameList::g_safeZoneInit, "JobObjSafeZones::initPathLinesJob()", safeZoneLines), L"\nCan't register mutable output SafeZoneLines");
  RETURN_TEST_FAILED(GroupParGeometry::registerPublishMutable(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoPoly5Pos", groupParGeo), L"\nCan't register mutable output GroupParGeometry");

  job::JobObjGeoPoly5Pos geoPos;
  geoPos.setPosCapInfo(cmd::PosCap::POS_3D);
  cmd::PositionT posS {8, 0, 0};
  cmd::PositionT posE {10, 2, 0};
  geoPos.setGeoPosStart(posS);
  geoPos.setGeoPosEnd(posE);
  geoPos.getGeoCornerPos(corner);

  log(L"\n\n<u>Test cases for check of calculated safe zone lines:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);


  // write straight line from start to end point into the safe zone line vector
  cmd::SafeZoneLineT addLine {};
  addLine.m_start.m_pose.m_pos = posS;
  addLine.m_end.m_pose.m_pos = posE;
  safeZoneLines.set({{addLine}});

  // run the jobs
  m_list->resetJobListExecution();
  job::JobResult expRes = job::JobResult::STS_OK;
  log(L"\n  run the jobs (expect %ls)...", expRes == job::JobResult::STS_OK ? L"success" : L"error");
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", expRes);


  log(L"\n  check safe zone lines...");
  const auto& lines = safeZoneLines.get().m_lines;
  size_t nofElems = lines.size();
  size_t expSize = 3;
  RETURN_TEST_RESULT_ANY(nofElems == expSize, L"\nUnexpected number of lines");

  cmd::KinPose expKinPose {};
  expKinPose.m_pose.m_pos = posS;
  LOG_TEST_RESULT_KINPOSE(lines[0].m_start, L"\nUnexpected line point at lines[0].m_start", expKinPose, 0.0);
  LOG_TEST_RESULT_KINPOSE(lines[1].m_start, L"\nUnexpected line point at lines[1].m_start", expKinPose, 0.0);

  expKinPose.m_pose.m_pos = corner;
  LOG_TEST_RESULT_KINPOSE(lines[1].m_end, L"\nUnexpected line point at lines[1].m_end", expKinPose, 0.0);
  LOG_TEST_RESULT_KINPOSE(lines[2].m_start, L"\nUnexpected line point at lines[2].m_start", expKinPose, 0.0);

  expKinPose.m_pose.m_pos = posE;
  LOG_TEST_RESULT_KINPOSE(lines[0].m_end, L"\nUnexpected line point at lines[0].m_end", expKinPose, 0.0);
  LOG_TEST_RESULT_KINPOSE(lines[2].m_end, L"\nUnexpected line point at lines[2].m_end", expKinPose, 0.0);

  log(L"\ndone!\n");

  return S_OK;
}
