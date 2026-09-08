#include "stdafx.h"
#include "test_job_obj_geo_poly5_add_axes.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_poly5_add_axes.h"
#include "motion/jobs/interface/i_geo_poly5_add_axes.h"
#include "motion/jobs/obj_register.h"

#include "motion/test/test_helper.h"
#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"

REGISTER_TEST(TestJobObjGeoPoly5AddAxes);
REGISTER_TEST_TO_GROUP(TestJobObjGeoPoly5AddAxes, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeoPoly5AddAxes, AutoTest);

using namespace motion::core;

TestJobObjGeoPoly5AddAxes::~TestJobObjGeoPoly5AddAxes()
{
}

// ToDo KinPose
const cmd::KinPose POS1{ cmd::poseFromVect({0, 0, 0},    {1,0,0,0}), {9, 0, 0, 0, 0, 0, 0, 0, 0, 0} };
const cmd::KinPose POS2{ cmd::poseFromVect({0, 0, 0},    {1,0,0,0}), {10, 0, 0, 0, 0, 0, 0, 0, 0, 1} };
const cmd::KinPose DRV1{ cmd::poseFromVect({0, 0, 0},    {1,0,0,0}), {1, 0, 0, 0, 0, 0, 0, 0, 0, 0} };
const cmd::KinPose DRV2{ cmd::poseFromVect({0, 0, 0},    {1,0,0,0}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 1} };
const cmd::KinPose DERIV_N{ cmd::poseFromVect({0, 0, 0}, {1,0,0,0}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 0} };

std::vector<TestJobObjGeoPoly5AddAxes::TestCases> TestJobObjGeoPoly5AddAxes::s_testCases =
{
   //                                                                 -------------------------------------------- INPUT --------------------------------------------   ---------- OUTPUT ---------                                
   //  Name                                                           start position  end position  start deriv1  start deriv2  end deriv1  end deriv 2  curve length     interpolated position          expected result         sample points
   {L"1.1 90 degree corner, c = 1.701 * Lx",                          POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     1.707107,        {10.0, 1.0},                   job::JobResult::STS_OK, 1000          },
   {L"1.2 90 degree corner, large c",                                 POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     5.707107,        {10.0, 1.0},                   job::JobResult::STS_OK, 1000          },
   {L"1.3 90 degree corner, small c",                                 POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     0.707107,        {10.0, 1.0},                   job::JobResult::STS_OK, 1000          },
   {L"1.6 Same start and end position and nearly zero derivatives",   {{}, {1, 2, 3}}, {{}, {1, 2, 3}}, {{}, {1E-13, -2E-11, 5E-12}}, {{}, {-2E-11, 7E-12, 1E-13}}, {{}, {-2E-12, -3E-13, 6E-11}}, {{}, {2E-11, 4E-12, 6E-14}}, 1.0, {}, job::JobResult::STS_OK, 1000, false},
   {L"1.7 Nearly same start and end position and zero derivatives",   {{}, {1, 2+5E-10, 3}}, {{}, {1+1E-10, 2, 3-2E-10}}, DERIV_N, DERIV_N, DERIV_N, DERIV_N, 1.0,            {},                        job::JobResult::STS_OK, 1000, false   },
   {L"1.8 Zero curve param at 90 degree corner",                      POS1,           POS2,         DRV1,         DERIV_N,      DRV2,       DERIV_N,     geo::STD_GEO_EPS_WAY-geo::STD_GEO_EPS, {},      job::JobResult::STS_OK, 1000, false   },

};

HRESULT TestJobObjGeoPoly5AddAxes::doInit()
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

HRESULT TestJobObjGeoPoly5AddAxes::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeoPoly5AddAxes::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjGeoPoly5AddAxes Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= runAllTestCases( );
  res |= simpleTest( );
  res |= geoInterfaceTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeoPoly5AddAxes::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeoPoly5AddAxes psb;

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
    LOG_TEST_RESULT( psb.registerInputs( handler ), L"Command should return STS_OK.", job::JobResult::STS_OK);

    delete handler;
  }

  {
    // register outputs test cases
    {
      IAmCreatable* newObj;
      m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
      motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

      ::motion::core::IGeoAddAxesPtr iGeoAddAxesPtr;
      RETURN_TEST_FAILED(IGeoAddAxesPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoPoly5AddAxes::testRegisterFails() (not really written)", &iGeoAddAxesPtr), L"\nCan't register output IGeoAddAxesPtr");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(psb.registerOutputs(handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

      delete handler;
    }
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoPoly5AddAxes::runAllTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeoPoly5AddAxes psb;

  log(L"\n------- Test good case ---------\n");
  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(psb.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  const ::motion::core::IGeoAddAxesPtr* iGeoAddAxesPtr {};
  LOG_TEST_RESULT(IGeoAddAxesPtr::registerRead(m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoPoly5AddAxes::runAllTestCases()", iGeoAddAxesPtr),L"\n registerRead failed for IGeoAddAxesPtr", job::JobResult::STS_OK);

  job::IGeoPoly5AddAxes* splineIF = static_cast<job::IGeoPoly5AddAxes*>(iGeoAddAxesPtr->get());
  
  for (const auto& testCase : s_testCases)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    splineIF->setAddAxesTypeInfo(&m_addAxesType[0]);
    splineIF->setGeoAddAxesStart(testCase.m_startPos.m_axes);
    splineIF->setGeoAddAxesEnd(testCase.m_endPos.m_axes);
    splineIF->setGeoStartDeriv(motion::core::math::DerivOrder::DER_1, testCase.m_startDeriv1.m_axes);
    splineIF->setGeoStartDeriv(motion::core::math::DerivOrder::DER_2, testCase.m_startDeriv2.m_axes);
    splineIF->setGeoEndDeriv(motion::core::math::DerivOrder::DER_1, testCase.m_endDeriv1.m_axes);
    splineIF->setGeoEndDeriv(motion::core::math::DerivOrder::DER_2, testCase.m_endDeriv2.m_axes);
    splineIF->setGeoParamMax(testCase.m_curveLength);

    bool flagAddAxesMove {};
    LOG_TEST_RESULT(splineIF->getFlagAddAxesMove(flagAddAxesMove), L"\nUnexpected result while getFlagPosMove", job::JobResult::STS_OK);
    LOG_TEST_RESULT(flagAddAxesMove, L"\nUnexpected movement flag!", testCase.m_isAddAxesMoveExp);

    if (testCase.m_isAddAxesMoveExp)
    {
      double curveParamMax;
      splineIF->getGeoParamMax(curveParamMax);

      // run the jobs
      m_list->resetJobListExecution();
      log(L"\n  run the jobs (expect %ls)...", testCase.m_result == job::JobResult::STS_OK ? L"success" : L"error");
      LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_result);

      log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(psb.getJobString().c_str()).c_str());

      // clear sample data
      for (std::uint32_t i = 0; i < motion::core::MAX_ADD_CRDS; i++)
      {
        m_posVector[i].clear();
      }

      std::uint32_t nofSamples = testCase.m_nofSamples;
      if (nofSamples > 1)
      {
        cmd::KinPose pos {};
        for (std::uint32_t cnt = 0; cnt < (nofSamples + 1); cnt++)
        {
          double actCurveParam = curveParamMax * cnt / nofSamples;
          splineIF->getGeoAddAxes(actCurveParam, pos.m_axes);
          for (std::uint32_t i = 0; i < motion::core::MAX_ADD_CRDS; i++)
          {
            m_posVector[i].push_back(pos.m_axes[i]);
          }
        }

        test::DynamicsHelper helper(this);
        // plot curve
        helper.plotArrayXY(m_posVector[0], m_posVector[9], L"AddAxis1/AddAxis10, polynomial");

        std::vector<double> path;
        path.clear();
        std::vector < std::vector<double> > data;
        data.clear();
        data.push_back(m_posVector[0]);
        data.push_back(m_posVector[9]);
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

HRESULT TestJobObjGeoPoly5AddAxes::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeoPoly5AddAxes psb;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(psb.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = psb.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = psb.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeoPoly5AddAxes") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoPoly5AddAxes, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(psb.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(psb.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeoPoly5AddAxes::geoInterfaceTest()
{
  log(L"\n\n<u>Some tests for the path geometry interface of the JobObject:</u>");

  job::JobObjGeoPoly5AddAxes geoPoly5AddAxes;
  auto geo = static_cast<job::IGeoPoly5AddAxes*>(&geoPoly5AddAxes);
  cmd::KinPose pos;
  //Axis 1 and Axis 10 are LIN_AXIS axis, all other axis are NOT_ASSIGNED
  //Simulate two commands which are connected in the corner with a poly5 spline (poly transition).
  //First Command runs addAxes from {0, 0, 0, 0, 0, 0, 0, 0, 0, 0} to {2, 0, 0, 0, 0, 0, 0, 0, 0, 0}. Second command runs from {2, 0, 0, 0, 0, 0, 0, 0, 0, 0} to {2, 0, 0, 0, 0, 0, 0, 0, 0, 2}.
  //Poly5 spline starts at {1, 0, 0, 0, 0, 0, 0, 0, 0, 0} and ends at {2, 0, 0, 0, 0, 0, 0, 0, 0, 1}. So, the length to the edge {2, 0, 0, 0, 0, 0, 0, 0, 0, 0} is for L1=1 and L2=1
  //Derivation 1 at start point is {1, 0, 0, 0, 0, 0, 0, 0, 0, 0}, only changes in the first add axis
  //Derivation 1 at end point is   {0, 0, 0, 0, 0, 0, 0, 0, 0, 1}, only changes in the last add axis
  //Derivation 2 at start point is {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}
  //Derivation 2 at end point is   {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}
  const cmd::KinPose START_POS_WITH_UNASSIGNED_AXS {cmd::poseFromVect({0, 0, 0}), {1, 2, 3, 4, 5, 6, 7, 8, 9, 0}};
  const cmd::KinPose START_POS {cmd::poseFromVect({0, 0, 0}), {1, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  const cmd::KinPose END_POS {cmd::poseFromVect({0, 0, 0}), {2, 0, 0, 0, 0, 0, 0, 0, 0, 1}};

  double l1 = END_POS.m_axes[0] - START_POS.m_axes[0];
  double l2 = END_POS.m_axes[9] - START_POS.m_axes[9];
  //CURVE_PARAM_MAX = (L1+L2+Dist(L1,L2))*0,5
  const double CURVE_PARAM_MAX {0.5 * (l1 + l2 + sqrt((l1 * l1) + (l2 * l2)))};

  //Expected values, are determined with the excel - sheet:
  //https://inside-docupedia.bosch.com/confluence/download/attachments/1857094814/RechnerQuintischesPolynom.xlsx?version=1&modificationDate=1684236573000&api=v2
  const cmd::KinPose EXP_POS_CURVE_PAR_1 {cmd::poseFromVect({}), {1.853680294, 0, 0, 0, 0, 0, 0, 0, 0, 0.338961668}};
  const cmd::KinPose EXP_DER1_CURVE_PAR_1 {cmd::poseFromVect({}), {0.52410201, 0, 0, 0, 0, 0, 0, 0, 0, 0.778936014}};
  const cmd::KinPose EXP_DER2_CURVE_PAR_1 {cmd::poseFromVect({}), {-0.978336206, 0, 0, 0, 0, 0, 0, 0, 0, 0.727291279}};
  const cmd::KinPose EXP_DER3_CURVE_PAR_1 {cmd::poseFromVect({}), {-0.451880867, 0, 0, 0, 0, 0, 0, 0, 0, -1.158374904}};
  const cmd::KinPose DERIV_1_START {cmd::poseFromVect({}), {1, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  const cmd::KinPose DERIV_1_END {cmd::poseFromVect({}), {0, 0, 0, 0, 0, 0, 0, 0, 0, 1}};
  const double CURVE_PAR_1 = 1.0; //Test path: Distance from spline start

  geoPoly5AddAxes.registerInputs(m_handler);

  log(L"\nCheck consistency counter...");
  LOG_TEST_RESULT(geo->getConsistencyCounter(), L"\nUnexpected consistency counter value!", 1);
  log(L"\nSet and get axis type info...");
  geo->setAddAxesTypeInfo(&m_addAxesType[0]);
  LOG_TEST_RESULT(std::memcmp(geo->getAddAxesTypeInfo(), &m_addAxesType[0], motion::core::MAX_ADD_CRDS), L"\nUnexpected axes type info!",0);
  log(L"\nCheck consistency counter behind setter function...");
  LOG_TEST_RESULT(geo->getConsistencyCounter(), L"\nUnexpected consistency counter value!", 2);

  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geo->setGeoAddAxesEnd(END_POS.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new start pos...");
  LOG_TEST_RESULT(geo->setGeoAddAxesStart(START_POS_WITH_UNASSIGNED_AXS.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet geo curve param...");
  LOG_TEST_RESULT(geo->setGeoParamMax(CURVE_PARAM_MAX), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet start pos...");
  LOG_TEST_RESULT(geo->getGeoAddAxesStart(pos.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", START_POS.m_axes, motion::core::MAX_ADD_CRDS, STD_EPS);
  log(L"\nGet end pos...");
  LOG_TEST_RESULT(geo->getGeoAddAxesEnd(pos.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", END_POS.m_axes, motion::core::MAX_ADD_CRDS, STD_EPS);
  log(L"\nSet start and end derivates ...");
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_1, DERIV_1_START.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_1, DERIV_1_END.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_2, DERIV_N.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_2, DERIV_N.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nCheck if the start derivates are set...");
  cmd::KinPose deriv;
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(0.0, deriv.m_axes, motion::core::math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_axes, L"\nUnexpected derivation!", DERIV_1_START.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(0.0, deriv.m_axes, motion::core::math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_axes, L"\nUnexpected derivation!", DERIV_N.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nCheck if the end derivates are set...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(0.0, deriv.m_axes, motion::core::math::DerivOrder::DER_1, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_axes, L"\nUnexpected derivation!", DERIV_1_END.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(0.0, deriv.m_axes, motion::core::math::DerivOrder::DER_2, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_axes, L"\nUnexpected derivation!", DERIV_N.m_axes, MAX_AXES_PER_KIN, STD_EPS);

 
  log(L"\nGet pos from start...");
  LOG_TEST_RESULT(geo->getGeoAddAxes(CURVE_PAR_1, pos.m_axes, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_POS_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet pos as derivation...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_0), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_POS_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet derivation1 at way 1...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_1), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_DER1_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet derivation2 at way 1...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_2), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_DER2_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet derivation3 at way 1...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_3), L"\nExpected error!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_DER3_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  double curveParamMax {};
  log(L"\nGet max curve parameter...");
  LOG_TEST_RESULT(geo->getGeoParamMax(curveParamMax), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nGet pos from end...");
  LOG_TEST_RESULT(geo->getGeoAddAxes(curveParamMax - CURVE_PAR_1, pos.m_axes, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_POS_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet pos as derivation from end...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(curveParamMax - CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_0, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_POS_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet derivation1 from end...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(curveParamMax - CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_1, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_DER1_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet derivation2 from end...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(curveParamMax - CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_2, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_DER2_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);
  log(L"\nGet derivation3 from end...");
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(curveParamMax - CURVE_PAR_1, pos.m_axes, motion::core::math::DerivOrder::DER_3, job::PathReference::PATH_END), L"\nExpected error!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected position!", EXP_DER3_CURVE_PAR_1.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nCheck movement flag...");
  bool flagAddAxesMove {false};
  LOG_TEST_RESULT(geo->getFlagAddAxesMove(flagAddAxesMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagAddAxesMove, L"\nUnexpected movement flag!", true);

  log(L"\nDo some general Checks...");
  log(L"\nGet path type...");
  job::GeoAddAxesPathType type = geo->getGeoAddAxesPathType();
  LOG_TEST_RESULT(type, L"\nUnexpected path type!", job::GeoAddAxesPathType::SPLINE);

  log(L"\nSet an invalid curve param and run calculation...");
  LOG_TEST_RESULT(geo->setGeoParamMax(0.0), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->getGeoAddAxes(1.0, pos.m_axes, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(1.0, pos.m_axes), L"\nExpected success!", job::JobResult::ERR_INVALID_PARAMETER);
  
  log(L"\nSet an valid curve param...");
  LOG_TEST_RESULT(geo->getGeoParamMax(curveParamMax), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(curveParamMax, L"\nUnexpected curveParamMax!", 0.0, STD_EPS);
  LOG_TEST_RESULT(geo->setGeoParamMax(CURVE_PARAM_MAX), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->getGeoParamMax(curveParamMax), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(curveParamMax, L"\nExpected success!", CURVE_PARAM_MAX);
  double wayAddMax {};
  LOG_TEST_RESULT(geo->getGeoAddAxesPathLength(wayAddMax), L"\nExpected success!", job::JobResult::ERR_FKT_NOT_SUPPORTED);
  // todo: check if valid wayAddMax LOG_TEST_RESULT(wayAddMax, L"\nExpected success!", ???);

  log(L"\nSet end to start pos to check movement flag ...");
  double addAxesDerZero[MAX_AXES_PER_KIN] {};
  LOG_TEST_RESULT(geo->setGeoAddAxesEnd(START_POS.m_axes), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_1, addAxesDerZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::DER_2, addAxesDerZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_1, addAxesDerZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::DER_2, addAxesDerZero), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geo->getFlagAddAxesMove(flagAddAxesMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagAddAxesMove, L"\nUnexpected movement flag!", false);

  log(L"\nSet and get derivations of not exiting order...");
  LOG_TEST_RESULT(geo->setGeoStartDeriv(motion::core::math::DerivOrder::INT_1, DERIV_N.m_axes), L"\nExpected invalid parameter!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(geo->setGeoEndDeriv(motion::core::math::DerivOrder::INT_1, DERIV_N.m_axes), L"\nExpected invalid parameter!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(geo->getGeoAddAxesDeriv(0.0, deriv.m_axes, motion::core::math::DerivOrder::INT_1, job::PathReference::PATH_END), L"\nExpected invalid parameter!", job::JobResult::ERR_INVALID_PARAMETER);

  return S_OK;
}
