/// @file test_job_obj_poly_trans.cpp
///
/// This file is part of the motion library and defines the test for the job object poly trans
/// 
///
/// @copyright  (c) 2021 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include "stdafx.h"

#include "test_job_obj_poly_trans.h"

#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/kinematics/helper/result_helper_kin.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"

#include "motion/kinematics/interface/euler_angle.h"

REGISTER_TEST(TestJobObjPolyTrans);
REGISTER_TEST_TO_GROUP(TestJobObjPolyTrans, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjPolyTrans, AutoTest);

using namespace motion::core;

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test



void Binomiale_Filter(const std::vector<double> &vecIn, std::vector<double> &vecOut, size_t order)
{
  vecOut = vecIn;
  if (order == 1)
  {
    for (size_t i = 1; i < vecIn.size(); ++i)
    {
      vecOut[i] = 1./2.*vecIn[i-1] + 1./2.*vecIn[i];
    }
  }
  if (order == 2)
  {
    for (size_t i = 1; i < vecIn.size()-1; ++i)
    {
      vecOut[i] = 1./4.*vecIn[i-1] + 1./2.*vecIn[i] + 1./4.*vecIn[i+1];
    }
  }
  if (order == 3)
  {
    for (size_t i = 2; i < vecIn.size()-1; ++i)
    {
      vecOut[i] = 1./8.*vecIn[i-2] + 3./8.*vecIn[i-1] + 3./8.*vecIn[i] + 1./8.*vecIn[i+1];
    }
  }
  if (order == 4)
  {
    for (size_t i = 2; i < vecIn.size()-2; ++i)
    {
      vecOut[i] = 1./16.*vecIn[i-2] + 4./16.*vecIn[i-1] + 6./16.*vecIn[i] + 4./16.*vecIn[i+1] + 1./16.*vecIn[i+2];
    }
  }
  if (order == 5)
  {
    for (size_t i = 3; i < vecIn.size()-2; ++i)
    {
      vecOut[i] = 1./32.*vecIn[i-3] + 5./32.*vecIn[i-2] +10./32.*vecIn[i-1] + 10./32.*vecIn[i] + 5./32.*vecIn[i+1] + 1./32.*vecIn[i+2];
    }
  }
  // shift half cycle
  if (order == 1 || order == 3 || order == 5)
  {
    for (size_t i = 1; i < vecOut.size(); ++i)
    {
      vecOut[i] = 1./2. * (vecOut[i-1] + vecOut[i]);
    }
  }
}



HRESULT TestJobObjPolyTrans::doTest( )
{
  log(L"\n\n----------------------------------------------------------------");
  log(L"\n Test for the job object of the polynomial transition functionality.");
  log(L"\n----------------------------------------------------------------");



  //Eigen::Quaterniond q1 {0.996194698, 0.050319392, 0.050319392, 0.050319392};
  //Eigen::AngleAxisd qDiff {};
  //qDiff.axis() = {0.577350269, 0.577350269, 0.577350269};
  //qDiff.angle() = 40 * 3.14159265358979323846 / 180;
  //Eigen::Quaterniond q2 = qDiff*q1;
  //qDiff.angle() = 15 * 3.14159265358979323846 / 180;
  //Eigen::Quaterniond q3 = qDiff * q2;


  HRESULT res = S_OK;
  res |= testInitialization();
  res |= simpleTest();
  res |= runTestCases();

  return res;
}


HRESULT TestJobObjPolyTrans::testInitialization()
{
  log(L"\n<b>Check initialization of job object class with all possible errors.</b>");

  transition::JobObjPolyTrans polyTrans;

  log(L"\nCheck method addJobsToJoblist()...");
  test::MockJobList jobList;
  LOG_TEST_RESULT(polyTrans.addJobsToJoblist(nullptr,  job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Unexpected addJobsToJoblist() result!", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_RESULT(polyTrans.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Unexpected addJobsToJoblist() result!", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(polyTrans.addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Unexpected addJobsToJoblist() result!", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run setJobData() with nullptr should result in an error...");
  LOG_TEST_RESULT(polyTrans.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::ERR_INVALID_PARAMETER);
  log(L"\nTry run checkParameter() ...");
  LOG_TEST_RESULT(polyTrans.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nCheck method registerInputs()...");
  test::MockJobDataHandler jdh;
  LOG_TEST_RESULT_S(polyTrans.registerInputs(nullptr), L"Unexpected registerInputs() result!", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_RESULT_S(polyTrans.registerInputs(&jdh), L"Unexpected registerInputs() result!", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  log(L"\nCheck method registerOutputs()...");
  LOG_TEST_RESULT_S(polyTrans.registerOutputs(nullptr), L"Unexpected registerOutputs() result!", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_RESULT_S(polyTrans.registerOutputs(&jdh), L"Unexpected registerOutputs() result!", job::JobResult::STS_OK);
  log(L"\nTry to call method registerOutputs() again...");
  LOG_TEST_RESULT_S(polyTrans.registerOutputs(&jdh), L"Unexpected registerOutputs() result!", job::JobResult::ERR_DATA_DOUBLE_WRITE);

  log(L"\n");
  return S_OK;
}

HRESULT TestJobObjPolyTrans::simpleTest()
{
  log(L"\n<b>Some simple tests with unregistered data and error test cases (lookAhead, InserCmdHelper, ...).</b>");

  transition::JobObjPolyTrans polyTrans;

  log(L"\nCreate and check IAmCreatable instance from existing JobObjPolyTrans.");
  IAmCreatable* newJobObjPolyTrans = polyTrans.createNew();
  LOG_TEST_RESULT_SET_PTR(newJobObjPolyTrans, L"\nCould not create creatable object!");
  delete newJobObjPolyTrans;

  log(L"\nGet and check IAmCreatable ID from JobObjPolyTrans.");
  LOG_TEST_RESULT_STRING(polyTrans.getID(), L"\nUnexpected IAmCreatable ID", "motion::core::transition::JobObjPolyTrans");

  log(L"\nSet and register some minimal inputs ...");
  //set some correct data and run jobs with some lookAhead results
  motion::core::cmd::OptPolyTrans polyTransData;
  polyTransData.getRef().m_l1 = 1.0;
  polyTransData.getRef().m_l2 = 1.0;
  LOG_TEST_RESULT(polyTrans.setJobData(&polyTransData), L"Command should return STS_OK.", job::JobResult::STS_OK);
  
  //getter test
  const IContainer* getDataRef = polyTrans.getJobData();
  auto getData = motion::core::cmd::OptPolyTrans::safeCast(getDataRef);
  cmd::OptPolyTrans data = *getData;
  LOG_TEST_RESULT(data.get().m_l1, L"Poly trans get job data does not work.", polyTransData.get().m_l1);
  LOG_TEST_RESULT(data.get().m_l2, L"Poly trans get job data does not work.", polyTransData.get().m_l2);
  LOG_TEST_RESULT_STRING(polyTrans.getJobString(), L"\nUnexpected JobString!", "polyTrans(D1=1,D2=1)");

  polyTransData.getRef().m_mode = cmd::PolyTransMode::MODE_EPS;
  polyTransData.getRef().m_eps = 3.0;
  LOG_TEST_RESULT(polyTrans.setJobData(&polyTransData), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT_STRING(polyTrans.getJobString(), L"\nUnexpected JobString!", "polyTrans(EPS=3)");

  TestCmd testCmd;   // has intern an MockJobDataHandler
  test::MockCmdFrame frame(&testCmd);
  test::MockCmdKin newerCmd;
  test::MockCmdFrame newerFrame(&newerCmd);
  frame.setNewer(&newerFrame);
  newerFrame.setOlder(&frame);
  ICmdPtr iCmd {&testCmd}; 
  IObjPtr iObjPtr {&m_obj};
  static_cast<TestLookAhead*>(m_obj.getLookAhead())->setNewestCmd(nullptr);
  cmd::CmdKinPosition cmdKinPos;
  cmdKinPos.getRef().m_pose.m_pos = cmd::PositionT {1, 2, 3};
  cmd::DynamicLimits cmdDynamicLimits {{5, 6, 7, 8, 9}};
  KinCmdTargetCOS cmdCos {cmd::kin::CmdTargetCOS::WCS};
  test::MockJOFeedGroup feedGroup;
  IJobObjFeedGroupPtr iFeedGroup {&feedGroup};
  test::MockKinCfg kinCfgMock {};
  ObjKinCfg kinCfg {&kinCfgMock};


  // register minimal inputs (only for lookAhead logic)
  RETURN_TEST_RESULT(ICmdPtr::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iCmd), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(IObjPtr::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_objData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iObjPtr), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(cmd::CmdKinPosition::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_setCmdEndPosACS, "TestJobObjPolyTrans::testCalculateTransitionJob()", &cmdKinPos), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(cmd::DynamicLimits::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &cmdDynamicLimits), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(KinCmdTargetCOS::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &cmdCos), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(IJobObjFeedGroupPtr::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iFeedGroup), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(ObjKinCfg::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_objData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &kinCfg), L"\nCan't register output!", job::JobResult::STS_OK);
 
  RETURN_TEST_RESULT(polyTrans.registerInputs(testCmd.getJobDataHandler()), L"\nCan't register inputs!", job::JobResult::STS_OK);

  TestJobListRun jobList;
  RETURN_TEST_RESULT(polyTrans.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't register jobs!", job::JobResult::STS_OK);

  log(L"\nTry runAllJobs() with some look ahead results...");
  test::MockJobDataHandler jdhNext;
  static_cast<test::MockLookAhead*>(m_obj.getLookAhead())->setJDH(&jdhNext);


  static_cast<test::MockLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::STS_LOOKAHEAD_REQUIRED);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::STS_LOOKAHEAD_REQUIRED);
  static_cast<test::MockLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::ERR_DATA_NOT_EXIST);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::STS_OK);
  static_cast<test::MockLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::ERR_NOK);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_NOK);

  log(L"\nlook ahead good, but no geometry interface...");
  static_cast<TestLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::STS_OK);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::STS_OK);

  log(L"\nAdd geometry Interface, but no new command...");
  TestSplinePos splinePos;
  TestSplineGeometry pathGeo;
  IGeometryReadWritePtr iPathGeo {&pathGeo};
  TestSplineGeometry pathGeoNext;
  IGeometryReadWritePtr iPathGeoNext {&pathGeoNext};
  // set path geometry
  pathGeo.setGeoKinPoseStart({cmd::poseFromVect({0, 0})});
  pathGeo.setGeoKinPoseEnd({cmd::poseFromVect({5, 5})});
  pathGeoNext.setGeoKinPoseStart({cmd::poseFromVect({5, 5})});
  pathGeoNext.setGeoKinPoseEnd({cmd::poseFromVect({5, 0})});

  pathGeo.setGeoKinPoseInfo(cmd::KIN_POSE_INFO_FULL);
  pathGeoNext.setGeoKinPoseInfo(cmd::KIN_POSE_INFO_FULL);

  pathGeo.setGeoPosPathType(motion::core::job::GeoPosPathType::LINEAR);
  pathGeoNext.setGeoPosPathType(motion::core::job::GeoPosPathType::LINEAR);
  // Note that it is not required to setKinPoseInfo to POS_3D, WCS for the tests

  RETURN_TEST_RESULT(IGeometryReadWritePtr::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iPathGeo), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(IGeometryReadWritePtr::registerPublish(&jdhNext, &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iPathGeoNext), L"\nCan't register output!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(IJobObjFeedGroupPtr::registerPublish(&jdhNext, &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iFeedGroup), L"\nCan't register output!", job::JobResult::STS_OK);

  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::STS_OK);

  log(L"\nAdd new command (with the command option) and have a change of the coordinate system...");
  transition::JobObjPolyTrans secondJobObj;
  secondJobObj.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);         // second job object cannot be a first in sequence in order to transition to it
  TestCmd secondCmd(&secondJobObj);
  static_cast<TestLookAhead*>(m_obj.getLookAhead())->setNewestCmd(&secondCmd);
  secondCmd.setCOSChangeCounter({1, 1, 0});

  log(L"\nA failing backward transformation of the post corner command has to be reported...");
  secondCmd.setBwdTrafoResult(job::JobResult::ERR_BUSY);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_BUSY);
  secondCmd.setBwdTrafoResult(job::JobResult::STS_OK);

  log(L"\nA failing forward transformation into the pre corner command has to be reported...");
  testCmd.setFwdTrafoResult(job::JobResult::ERR_INVALID_PARAMETER);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_INVALID_PARAMETER);
  testCmd.setFwdTrafoResult(job::JobResult::STS_OK);

  log(L"\nThe change of the coordinate system is compensated now, so the job continues (but there is no insert command helper)...");
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  log(L"\nHave no change of the coordinate system, but no insert command helper...");
  secondCmd.setCOSChangeCounter({0, 0, 0});
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  log(L"\nAdd insert command helper and test some error cases...");
  // set & register insert command helper
  TestInsertCmdHelper insertCmdHelper;
  IInsertCmdHelperPtr iInsertCmdHelperPtr {&insertCmdHelper};
  RETURN_TEST_RESULT(IInsertCmdHelperPtr::registerPublish(testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iInsertCmdHelperPtr), L"\nCan't register output!", job::JobResult::STS_OK);
  // no IGeometryReadWritePtr set
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_NOK);

  // set IGeometryReadWritePtr without required spline geometry object
  IGeometryReadWritePtr iPathGeoInsertTemp {};
  insertCmdHelper.setGeoPath(&iPathGeoInsertTemp);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_NOK);
  // set IGeometryReadWritePtr with required spline geometry object, but wrong path type
  TestSplineGeometry splineGeoInsert;
  splineGeoInsert.setGeoPosPathType(motion::core::job::GeoPosPathType::LINEAR);
  IGeometryReadWritePtr iPathGeoInsert {&splineGeoInsert};
  insertCmdHelper.setGeoPath(&iPathGeoInsert);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_NOK);

  // set ok result, but set errors for shorten the pre and post corner command
  splineGeoInsert.setReturnValue(job::JobResult::STS_OK);
  pathGeo.setReturnValue(job::JobResult::ERR_INVALID_POINTER);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_INVALID_POINTER);
  pathGeo.setReturnValue(job::JobResult::STS_OK);
  pathGeoNext.setReturnValue(job::JobResult::ERR_BUSY);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::ERR_BUSY);

  polyTransData.getRef().m_l1 = 1.1;
  polyTransData.getRef().m_l2 = 1.2;
  polyTransData.getRef().m_mode = cmd::PolyTransMode::MODE_L1L2;
  LOG_TEST_RESULT(polyTrans.setJobData(&polyTransData), L"Command should return STS_OK.", job::JobResult::STS_OK);

  // complete successful polyTrans job with a inserted command
  pathGeoNext.setReturnValue(job::JobResult::STS_OK);
  splineGeoInsert.setGeoPosPathType(motion::core::job::GeoPosPathType::SPLINE);
  splineGeoInsert.setGeoOriPathType(motion::core::job::GeoOriPathType::SPLINE);
  splineGeoInsert.setGeoAddAxesPathType(motion::core::job::GeoAddAxesPathType::SPLINE);
  m_obj.getData()->getASUBData().setAdditionalReentryDataCollection(true); //enable re-entry data collection to test that the pre-corner logic is called
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::STS_INSERT_CMD);
  auto mockPreCorner = static_cast<test::MockPreCorner*>(&testCmd.toIKinCmd()->getPreCorner());
  RETURN_TEST_RESULT_PTR(mockPreCorner->getFinalCmd(), L"\nUnexpected final cmd in pre-corner! Expect the newer cmd frame", static_cast<cmd::ICmdFrame*>(&newerFrame));
  m_obj.getData()->getASUBData().setAdditionalReentryDataCollection(false); //disable re-entry data collection

  LOG_TEST_RESULT(checkTransitionPathAdaptFctInterface(polyTrans, testCmd), L"\ncheckTransitionPathAdaptFctInterface() for original command failed!", S_OK);

  // remove GeoOriIF and run again, should work without orientation information
  log(L"\nRemove GeoOriIF and run polyTrans jobs again...");
  pathGeo.setGeoOriItf(nullptr);
  RETURN_TEST_RESULT(jobList.runAllJobs(), L"\nUnexpected result from running the jobs!", job::JobResult::STS_INSERT_CMD);

  log(L"\n");

  return S_OK;
}

HRESULT TestJobObjPolyTrans::runSingleTestCase(const TestCase& test)
{
  log(L"\n<b>Running test case \'%ls\'...</b>", test.m_name);
  Testenv env(this, test);
  if (jobStatusFailed(test.m_result))
  {
    return S_OK;
  }

  double ipoLengthPoly {};
  env.m_geoPoly.getGeoIpoLength(ipoLengthPoly);
  if (ipoLengthPoly == 0.0) { LOG_TEST_RESULT(false, L"\nUnexpected result: It was expected that a polynomial was inserted or not!", test.m_expInsertedPolynomial); return S_OK; }

  cmd::KinPose pos;
  cmd::KinPose posPoly;
  std::vector<job::JobResult> result;
  result.push_back(env.m_geoPre.getGeoKinPoseEnd(pos));
  result.push_back(env.m_geoPoly.getGeoKinPoseFromIpoParam(0.0, posPoly));
  if (test.m_checkExp && (std::find_if(result.begin(), result.end(), [] (job::JobResult res) { return jobStatusFailed(res); }) == result.end()))
  {
    log(L"\nCheck for expected start position of the inserted command...");
    stripKinPoseCapability(pos, env.m_iGeoPoly.get()->getKinPoseInfo());
    alignOriSign(pos, test.m_insStartPos);
    LOG_TEST_RESULT_KINPOSE(pos, std::wstring(L"\nStart kinPose for inserted polynomial is not the same like expected from testCase."), test.m_insStartPos, STD_EPS);
    alignOriSign(posPoly, pos);
    LOG_TEST_RESULT_KINPOSE(posPoly, std::wstring(L"\nStart kinPose of inserted polynomial is not the same like preCornerCmd."), pos, STD_EPS);
  }

  result.push_back(env.m_geoPost.getGeoKinPoseStart(pos));
  result.push_back(env.m_geoPoly.getGeoKinPoseFromIpoParam(0.0, posPoly, job::PathReference::PATH_END));
  if (test.m_cosChange.m_active)
  {
    // the start pose of the post corner command stays in its own PCS, so transform it back for the comparison
    pos = toMcs(test.m_cosChange.m_framePostPcsInMcs, pos);
  }
  if (test.m_checkExp && (std::find_if(result.begin(), result.end(), [](job::JobResult res) { return jobStatusFailed(res); }) == result.end()))
  {
    log(L"\nCheck for expected end position of the inserted command...");
    stripKinPoseCapability(pos, env.m_iGeoPoly.get()->getKinPoseInfo());
    alignOriSign(pos, test.m_insEndPos);
    LOG_TEST_RESULT_KINPOSE(pos, std::wstring(L"\nEnd kinPose for inserted polynomial is not the same like expected from testCase."), test.m_insEndPos, STD_EPS);
    alignOriSign(posPoly, pos);
    LOG_TEST_RESULT_KINPOSE(posPoly, std::wstring(L"\nEnd kinPose of inserted polynomial is not the same like postCornerCmd."), pos, STD_EPS);

  }

  if ((std::find_if(result.begin(), result.end(), [](job::JobResult res) { return jobStatusFailed(res); }) != result.end()))
  {
    error(L"\nUnexpected result at geometry functions");
    return S_FALSE;
  }

  // check belt sync control flag. Test disable if first flag is not set.
  if (test.m_beltSyncCtrlFlag.m_beltSyncCntrlFlag != motion::core::BeltSyncControlFlags::UNDEF)
  {
    checkBeltSyncFlags(env, test.m_beltSyncCtrlFlag);
  }

  // Check Transition
  if (test.m_checkTrans)
  {
    checkTransitionPoints(env, test);
  }

  //Plot
  if (test.m_doPlot)
  {
    plotTestCase(env);
  }

  log(L"\n");
  return S_OK;

}

HRESULT TestJobObjPolyTrans::runTestCases()
{

  HRESULT res = S_OK;

  using PTM = motion::core::cmd::PolyTransMode;
  using FG = motion::core::cfg::FeedGroup;
  using JR = motion::core::job::JobResult;
  using BSFlg = motion::core::BeltSyncControlFlags;
  std::vector<TestCase> testCases {
    // name                                              //geoPath1: start, end  //geoPath2              //polyTransOpt: l1, l2, eps, mode /feedGroup  //m_preventPolyTrans //beltSyncCtrlFlag //result              // ins start pos   // ins end pos   //expectInsertedPolynomial //check  //plot // geoPathLengthError
    {L"1.1 no polynomial transition possible (l1=0.0)",   {{{{0.0, 0.0, 0.0}, {/*ori*/}}, {/*add*/}}, {{{1.0, 1.0, 0.0}, {/*ori*/}}, {/*add*/}}}, {{{{1.0, 1.0, 0.0}, {/*ori*/}}, {/*add*/}}, {{{0.0, 2.0, 0.0}, {/*ori*/}}, {/*add*/}}}, {0.0, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{1.0, 1.0, 0.0}, {}}, {}}, {{{1.0, 1.0, 0.0}, {}}, {}}, true, false, false},
    {L"1.2 no polynomial transition possible (l2=0.0)",   {{{{0, 0, 0}}}, {{{1, 1, 0}}}},       {{{{1, 1, 0}}}, {{{0, 2, 0}}}},      {0.1, 0.0, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{1, 1,0}}}, {{{1, 1,0}}}, true, false, false},
    {L"1.3 no polynomial transition possible (eps=0.0)",  {{{{0, 0, 0}}}, {{{1, 1, 0}}}},       {{{{1, 1, 0}}}, {{{0, 2, 0}}}},       {0.1, 0.2, 0.0, PTM::MODE_EPS},  FG::FG_XYZ, false, {}, JR::STS_OK, {{{1, 1, 0}}}, {{{1, 1, 0}}}, true, false, false},
    {L"1.4 no polynomial transition possible (prevent)",  {{{{0, 0, 0}}}, {{{1, 1, 0}}}},       {{{{1, 1, 0}}}, {{{0, 2, 0}}}},       {0.1, 0.2, 0.2, PTM::MODE_EPS},  FG::FG_XYZ, true, {}, JR::STS_OK, {{{1, 1, 0}}}, {{{1, 1, 0}}}, true, false, false},
    {L"1.5 pathLengt to small for polynomial transition", {{{{0, 0, 0}}}, {{{0, (motion::core::transition::MIN_PATH_LENGTH * 0.1), 0}}}},       {{{{1, 1, 0}}}, {{{0, 2, 0}}}},       {0.1, 0.2, 0.1, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{0, (motion::core::transition::MIN_PATH_LENGTH * 0.1), 0}}}, {{{1, 1, 0}}}, true, false, false},
    {L"1.6 angle to small for polynomial transition",     {{{{0, 0, 0}}}, {{{0.5, 0.004, 0}}}}, {{{{0.5, 0.004, 0}}}, {{{1, 0, 0}}}}, {0.1, 0.1, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{0.4000031998, 3.200025599E-3, 0}}}, {{{0.5999968002, 3.200025599E-3, 0}}}, true, false, false},
    {L"2.1 polynomial transition angle=90 degree (L1/L2)", {{{{0, 0, 0}}}, {{{1, 1, 0}}}},      {{{{1, 1, 0}}}, {{{0, 2, 0}}}},       {sqrt(2) * 0.5, sqrt(2) * 0.5, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}}, {{{0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 1.5 - transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}}, true},
    {L"3.1 Eps, angle=90 deg, symmetric",                 {{{{0, 0, 0}}}, {{{1, 1, 0}}}},       {{{{1, 1, 0}}}, {{{0, 2, 0}}}},       {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{0.709091121094, 0.709091121094, 0}}}, {{{0.709091121094, 1.29090887890, 0}, }}, true},
    {L"3.2 Eps, angle=90 deg, asymmetric, 1st run ok",    {{{{0, 0, 0}}}, {{{2, 0, 0}}}},       {{{{2, 0, 0}}}, {{{2, 1, 0}}}},       {0.3, 0.3, sqrt(0.125), PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{1.0 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0, 0}}}, {{{2, 0.5 - transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}}, true},
    {L"3.3 Eps, angle=90 deg, asymmetric",                {{{{0, 0, 0}}}, {{{2, 0, 0}}}},       {{{{2, 0, 0}}}, {{{2, 1, 0}}}},       {0.3, 0.3, sqrt(0.005), PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::STS_OK,        {{{1.85454588417, 0, 0}}},          {{{2, 0.145454115829, 0}}}, true},
    {L"3.4 Eps, angle=90 deg, asymmetric, Eps large",     {{{{0, 0, 0}}}, {{{2, 0, 0}}}},       {{{{2, 0, 0}}}, {{{2, 1, 0}}}},       {0.3, 0.3, 3,   PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::STS_OK,           {{{1 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0, 0}}},            {{{2, 0.5 - transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}}, true},
    {L"3.5 Eps, error in getGeoPathLength()",             {{{{0, 0, 0}}}, {{{2, 0, 0}}}},       {{{{2, 0, 0}}}, {{{2, 1, 0}}}},       {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::ERR_MATH,         {{{2, 0, 0}}},            {{{2, 0, 0}}}, true, false, true, false,  true},
    {L"4.1 Eps, angle=90 deg, symmetric, with addAxs and FeedGroup XYZ",          {{{{0, 0, 0},},{1E10, 0, 0}}, {{{1, 1, 0},},{1E12, 1, 1}}},       {{{{1, 1, 0},},{1E12, 1, 1}}, {{{0, 2, 0},},{1E11, 0, 2}}},       {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::STS_OK,           {{{0.709091121094, 0.709091121094, 0}}, {0, 0.709091121094, 0.709091121094}},    {{{0.709091121094, 1.29090887890, 0}}, {0, 0.709091121094, 1.29090887890}}, true},
    {L"4.2 Eps, angle=90 deg, symmetric, with addAxs and FeedGroup XYZ_A",        {{{{0, 0, 0},},{1E9, 0, 0}}, {{{1, 1, 0},},{1E7, 1, 1}}},       {{{{1, 1, 0},},{1E7, 1, 1}}, {{{0, 2, 0},},{1E12, 0, 2}}},       {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ_A, false, {}, JR::STS_OK,         {{{0.794296502170, 0.794296502170, 0}}, {0, 0.794296502170, 0.794296502170}},    {{{0.794296502170, 1.20570349782, 0}}, {0, 0.794296502170, 1.20570349782}}, true},
    {L"4.3 Same direction but polyTrans needed, with addAxs and FeedGroup XYZ", {{{{0, 0, 0}, }, {0, 0, 0}}, {{{1, 1, 0}, }, {0, 0, 10}}}, {{{{1, 1, 0}, }, {0, 0, 10}}, {{{2, 2, 0}, }, {0, 0, 90}}}, {0.3, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{1-sqrt(0.3*0.3/2), 1-sqrt(0.3 * 0.3 / 2), 0}}, {0, 0.0, 10*(1-sqrt(0.3*0.3/2))}}, {{{1 + sqrt(0.3*0.3/2), 1+sqrt(0.3*0.3/2), 0}}, {0, 0.0, 10+80*sqrt(0.3*0.3/2)}}, true},
    {L"4.4 Same direction but polyTrans needed, with addAxs and FeedGroup XYZ_A", {{{{0, 0, 0}, }, {0, 0, 0}}, {{{1, 1, 0}, }, {0, 0, 10}}}, {{{{1, 1, 0}, }, {0, 0, 10}}, {{{2, 2, 0}, }, {0, 0, 90}}}, {0.3, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ_A, false, {}, JR::STS_OK, {{{0.788396315242, 0.788396315242, 0}}, {0, 0.0, 7.88396315242}}, {{{1.18463723646, 1.18463723646, 0}}, {0, 0.0, 24.7709789175}}, true},
    {L"5.1 90 deg egde at xyz and same direction ori change",                                        {{{{0, 0, 0}, {0.050319392, 0.050319392, 0.050319392, 0.996194698}}, }, {{{1, 1, 0}, {0.243998767533, 0.243998767533, 0.243998767533, 0.906307786686}}, }}, {{{{1, 1, 0}, {0.243998767533, 0.243998767533, 0.243998767533, 0.906307786686}}, }, {{{2, 0, 0}, {0.310210073815, 0.310210073815, 0.310210073815, 0.843391445403}}, }}, {0.3, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{0.787867965644, 0.787867965644, 0}, {0.204619371976, 0.204619371976, 0.204619371976, 0.935089695052}}, }, {{{1.21213203435, 0.787867965644, 0}, {0.258432648443, 0.258432648443, 0.258432648443, 0.894224635388}},}, true},
    {L"5.2 Same direction xyz but polyTrans needed, with complex Ori change and FeedGroup XYZ",   {{{{0, 0, 0}, {1, 0, 0, 0}}, }, {{{1, 1, 0}, {0.889615614, 0.223808872, 0.045980141, -0.395448449}}, }}, {{{{1, 1, 0}, {0.889615614, 0.223808872, 0.045980141, -0.395448449}}, }, {{{2, 2, 0}, {0.881628077, -0.386220404, -0.269255641, -0.032667013}}, }}, {0.3, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK, {{{0.787867965644, 0.787867965644, 0}, {0.930990054450, 0.178888573358, 0.0367515449804, -0.316078662326}}, }, {{{1.21213203435, 1.21213203435, 0}, {0.938160065522, 0.0929617664079, -0.0255849460228, -0.332504455645}}, }, true},
    {L"5.3 Same direction xyz but polyTrans needed, with complex Ori change and FeedGroup XYZ_O", {{{{0, 0, 0}, {1, 0, 0, 0}}, }, {{{1, 1, 0}, {0.889615614, 0.223808872, 0.045980141, -0.395448449}}, }}, {{{{1, 1, 0}, {0.889615614, 0.223808872, 0.045980141, -0.395448449}}, }, {{{2, 2, 0}, {0.881628077, -0.386220404, -0.269255641, -0.032667013}}, }}, {0.3, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ_O, false, {}, JR::STS_OK, {{{0.801987426659, 0.801987426659, 0}, {0.928524578100, 0.181939791446, 0.0373783987626, -0.321469867105}}, }, {{{1.17816107235, 1.17816107235, 0}, {0.932160964480, 0.114192909462, -0.0141203993401, -0.343273260088}}, }, true},
    {L"6.1 Full KinPoseChange", {{{{0, 0, 0}, {0.050319392, 0.050319392, 0.050319392, 0.996194698}}, {0, 0, 0}}, {{{0.3, 0.3, 0}, {0.243998767533, 0.243998767533, 0.243998767533, 0.906307786686}}, {0, 0.4, 25}}}, {{{{0.3, 0.3, 0}, {0.243998767533, 0.243998767533, 0.243998767533, 0.906307786686}}, {0, 0.4, 25}}, {{{0, 0.35, 0}, {0.310210073815, 0.310210073815, 0.310210073815, 0.843391445403}}, {0, 0.7, -20}}}, {0.3, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ_O_A, false, {}, JR::STS_OK, {{{0.179999999989, 0.179999999989, 0}, {0.168800882825, 0.168800882825, 0.168800882825, 0.956304755728}}, {0, 0.239999999986, 14.9999999991, 0}}, {{{0.159013118999, 0.323497813500, 0}, {0.275706197666, 0.275706197666, 0.275706197666, 0.878611562400}}, {0, 0.540986881000, 3.85196784994, 0}}, true},
    // The following test cases use a coordinate system change between the pre and the post corner command. The geometry of the post corner command is
    // expressed in the shifted/rotated PCS, so the job object has to compensate this. The expected results are the same as without the COS change.
    {L"7.1 COS change (pure translation), angle=90 deg (L1/L2)",
     {{{{0, 0, 0}}}, {{{1, 1, 0}}}}, {{{{1, 1, 0}}}, {{{0, 2, 0}}}},
     {sqrt(2) * 0.5, sqrt(2) * 0.5, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK,
     {{{0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}},
     {{{0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 1.5 - transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}},
     true, true, false, false, false, {true, {{{10.0, -20.0, 5.0}}}}},
    {L"7.2 COS change (translation), angle=90 deg (L1/L2)",
     {{{{0, 0, 0}}}, {{{1, 1, 0}}}}, {{{{1, 1, 0}}}, {{{0, 2, 0}}}},
     {sqrt(2) * 0.5, sqrt(2) * 0.5, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ, false, {}, JR::STS_OK,
     {{{0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}},
     {{{0.5 + transition::KEEP_WAY_OF_ORIGINAL_CMD, 1.5 - transition::KEEP_WAY_OF_ORIGINAL_CMD, 0}}},
     true, true, false, false, false, {true, {{{-3.0, 7.0, 0.0}}}}},
    {L"7.3 COS change (translation), Eps mode, symmetric",
     {{{{0, 0, 0}}}, {{{1, 1, 0}}}}, {{{{1, 1, 0}}}, {{{0, 2, 0}}}},
     {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::STS_OK,
     {{{0.709091121094, 0.709091121094, 0}}}, {{{0.709091121094, 1.29090887890, 0}}},
     true, true, false, false, false, {true, {{{1.5, 2.5, -0.5}}}}},
    {L"7.4 COS change (translation), Eps mode, asymmetric -> many iterations of the eps logic",
     {{{{0, 0, 0}}}, {{{2, 0, 0}}}}, {{{{2, 0, 0}}}, {{{2, 1, 0}}}},
     {0.3, 0.3, sqrt(0.005), PTM::MODE_EPS}, FG::FG_XYZ, false, {}, JR::STS_OK,
     {{{1.85454588417, 0, 0}}}, {{{2, 0.145454115829, 0}}},
     true, true, false, false, false, {true, {{{-8.0, 4.0, 2.0}}}}},
    {L"7.5 COS change (translation), Eps mode, with addAxs and FeedGroup XYZ_A -> many iterations of the eps logic",
     {{{{0, 0, 0}, }, {1E9, 0, 0}}, {{{1, 1, 0}, }, {1E7, 1, 1}}}, {{{{1, 1, 0}, }, {1E7, 1, 1}}, {{{0, 2, 0}, }, {1E12, 0, 2}}},
     {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ_A, false, {}, JR::STS_OK,
     {{{0.794296502170, 0.794296502170, 0}}, {0, 0.794296502170, 0.794296502170}},
     {{{0.794296502170, 1.20570349782, 0}}, {0, 0.794296502170, 1.20570349782}},
     true, true, false, false, false, {true, {{{6.0, -1.0, 3.0}}, {0, 100.0, -50.0}}}},
    // This test case uses a COS change with a rotated frame together with FG_XYZ_O, so that the orientation is part of the feed group
    // and the transformation of the quaternions (and their derivatives) is actually verified. It is based on test case 5.3.
    {L"7.6 COS change (translation and rotation of 90 deg around z), complex Ori change and FeedGroup XYZ_O",
     {{{{0, 0, 0}, {1, 0, 0, 0}}, }, {{{1, 1, 0}, {0.889615614, 0.223808872, 0.045980141, -0.395448449}}, }},
     {{{{1, 1, 0}, {0.889615614, 0.223808872, 0.045980141, -0.395448449}}, }, {{{2, 2, 0}, {0.881628077, -0.386220404, -0.269255641, -0.032667013}}, }},
     {0.3, 0.3, 0.2, PTM::MODE_L1L2}, FG::FG_XYZ_O, false, {}, JR::STS_OK,
     {{{0.801987426659, 0.801987426659, 0}, {0.928524578100, 0.181939791446, 0.0373783987626, -0.321469867105}}, },
     {{{1.17816107235, 1.17816107235, 0}, {0.932160964480, 0.114192909462, -0.0141203993401, -0.343273260088}}, },
     true, true, true, false, false, {true, {{{-3.0, 7.0, 1.0}, {0, 0, sqrt(0.5), sqrt(0.5)}}}}},
   };

  log(L"\n<b>Run some test cases to check standard functionality:</b>");
  for (const auto& test : testCases)
  {
    res |= runSingleTestCase(test);
  }

  std::vector<TestCase> testCasesComplex {
    {L"1.1 90 degree transition; just position; simple transition derivatives",
    {{{{0.5, 0.5, 0}}},   {{{1, 1, 0}}},        {{{{1/sqrt(2), 1/sqrt(2), 0}}}}},
    {{{{1, 1, 0}}},       {{{0.5, 1.5, 0}}},    {{{{-1/sqrt(2), 1/sqrt(2), 0}}}}},
    {0.3, 0.3, 0, PTM::MODE_L1L2},},
    {L"1.2 90 degree transition; just position; predefined transition derivatives",
    {{{{0.5, 0.5, 0}}},   {{{1, 1, 0}}},        {{{{1 / sqrt(2), 1 / sqrt(2), 0}}},         {{{3 / sqrt(2), -3 / sqrt(2), 0}}}}},
    {{{{1, 1, 0}}},       {{{0.5, 1.5, 0}}},    {{{{-1 / sqrt(2), 1 / sqrt(2), 0}}},        {{{2 / sqrt(2), 2 / sqrt(2), 0}}}}},
    {0.3, 0.3, 0, PTM::MODE_L1L2},},
    {L"1.3 90 degree transition; just position; predefined transition derivatives that are not path length parametrized -> resulting inserting polynomial is c2 but not transition to pre/post corner cmd",
    {{{{0.5, 0.5, 0}}},   {{{1, 1, 0}}},        {{{{1 / sqrt(2), 1 / sqrt(2), 0}}},         {{{3, 2, 0}}}}},
    {{{{1, 1, 0}}},       {{{0.5, 1.5, 0}}},    {{{{-1 / sqrt(2), 1 / sqrt(2), 0}}},        {{{1, 3, 0}}}}},
    {0.3, 0.3, 0, PTM::MODE_L1L2}, FG::FG_XYZ_A, false, {}, job::JobResult::STS_OK, {}, {}, false, false},
    {L"1.4 90 degree transition; just position; predefined high transition derivatives, leads to overshoot at contour",
    {{{{0.5, 0.5, 0}}},   {{{1, 1, 0}}},        {{{{1 / sqrt(2), 1 / sqrt(2), 0}}},         {{{60, -60, 0}}}}},
    {{{{1, 1, 0}}},       {{{0.5, 1.5, 0}}},    {{{{-1 / sqrt(2), 1 / sqrt(2), 0}}},        {{{40, 40, 0}}}}},
    {0.3, 0.3, 0, PTM::MODE_L1L2}, },

    {L"2.1 90 degree transition; position and add axes; simple transition, same magnitude for pos and addAxis and with derivatives given",
    {{{{0.5, 0.5, 0}},  {0, 0.5, 0.5}},    {{{1, 1, 0}},      {0, 1, 1}},       {{{{1/sqrt(2), 1/sqrt(2), 0}},  {0, 1/sqrt(2), 1/sqrt(2)}}}},
    {{{{1, 1, 0}},      {0, 1, 1}},        {{{0.5, 1.5, 0}},  {0, 0.5, 1.5}},   {{{{-1/sqrt(2), 1/sqrt(2), 0}}, {0, -1/sqrt(2), 1/sqrt(2)}}}},
    {0.3, 0.3, 0, PTM::MODE_L1L2},},
    {L"2.2 90 degree transition; position and add axes; addAxes movement is much larger than position movement",
    {{{{0.5, 0.5, 0}},  {0, 0.5, 0.5}},   {{{1, 1, 0}},       {0, 1, 90}}},
    {{{{1, 1, 0}},      {0, 1, 90}},      {{{0.5, 1.5, 0}},   {0, 0.5, 100}}},
    {0.3, 0.3, 0, PTM::MODE_L1L2},},
    {L"2.3 90 degree transition; position and add axes; addAxes movement is much larger than position movement and with derivatives given",
    {{{{0.5, 0.5, 0}},  {0, 0.5, 0.5}},   {{{1, 1, 0}},       {0, 1, 90}},      {{{{1/sqrt(2), 1/sqrt(2), 0}},      {0, 0.5/sqrt(POW2(0.5)+POW2(89.5)), 89.5/sqrt(POW2(0.5)+POW2(89.5))}},  {{{3/ sqrt(2), -3/sqrt(2), 0}},     {0, -5*89.5/sqrt(POW2(0.5)+POW2(89.5)), 5*0.5/sqrt(POW2(0.5)+POW2(89.5))}}}},
    {{{{1, 1, 0}},      {0, 1, 90}},      {{{0.5, 1.5, 0}},   {0, 0.5, 100}},   {{{{-1 / sqrt(2), 1 / sqrt(2), 0}}, {0, -0.5/sqrt(POW2(0.5) + POW2(10)), 10/sqrt(POW2(0.5) + POW2(10))}},   {{{2 / sqrt(2), 2 / sqrt(2), 0}},   {0, -2*10/sqrt(POW2(0.5) + POW2(10)), 2*-0.5/sqrt(POW2(0.5) + POW2(10))}}}},
    {0.3, 0.3, 0, PTM::MODE_L1L2},},

  };
  log(L"\n<b>Run some test cases to c2 continuity at transition points between original commands and inserted polynomial :</b>");
  for (const auto& test : testCasesComplex)
  {
    res |= runSingleTestCase(test);
  }
  
  std::vector<TestCase> testCasesBS {
    {L"1.1 BeltSync ON (synchronizing)",    {{{{0, 0, 0}}}, {{{1, 1, 0}}}}, {{{{1, 1, 0}}}, {{{0, 2, 0}}}}, {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {
      //input BSFlag   Expected BSFlag  Expected BSFlag in inserted command
      BSFlg::ON,       BSFlg::ON_FIRST, BSFlg::ON_LAST}, },

    {L"1.2 BeltSync OFF (desynchronizing)", {{{{0, 0, 0}}}, {{{1, 1, 0}}}}, {{{{1, 1, 0}}}, {{{0, 2, 0}}}}, {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {
      //input BSFlag   Expected BSFlag    Expected BSFlag in inserted command
      BSFlg::OFF,      BSFlg::OFF_FIRST,  BSFlg::OFF_LAST}, },

    {L"1.3 BeltSync SWITCH (switch)",       {{{{0, 0, 0}}}, {{{1, 1, 0}}}}, {{{{1, 1, 0}}}, {{{0, 2, 0}}}}, {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {
      //input BSFlag   Expected BSFlag       Expected BSFlag in inserted command
      BSFlg::SWITCH,   BSFlg::SWITCH_FIRST,  BSFlg::SWITCH_LAST}, },

    {L"1.4 BeltSync NTD",                   {{{{0, 0, 0}}}, {{{1, 1, 0}}}}, {{{{1, 1, 0}}}, {{{0, 2, 0}}}}, {0.3, 0.3, 0.2, PTM::MODE_EPS}, FG::FG_XYZ, false, {
      //input BSFlag   Expected BSFlag  Expected BSFlag in inserted command
      BSFlg::NTD,      BSFlg::NTD,      BSFlg::UNDEF}, },
  };


  log(L"\n<b>Run some test cases to check the belt sync logic :</b>");
  for (const auto& test : testCasesBS)
  {
    res |= runSingleTestCase(test);
  }
  log(L"\n");
  return res;
}

HRESULT TestJobObjPolyTrans::checkTransitionPoints(Testenv& env, const TestCase& test)
{

  cmd::KinPoseAndDerivs kinPoseDerivsOrigPreCmd {}, kinPoseDerivsStartPolyCmd {}, kinPoseDerivsEndPolyCmd {}, kinPoseDerivsOrigPostCmd {};
  env.m_geoPre.getGeoKinPoseDerivsAllFromIpoParam(0.0, kinPoseDerivsOrigPreCmd, math::DerivOrder::DER_3, job::PathReference::PATH_END);
  env.m_geoPoly.getGeoKinPoseDerivsAllFromIpoParam(0.0, kinPoseDerivsStartPolyCmd, math::DerivOrder::DER_3, job::PathReference::PATH_START);
  env.m_geoPoly.getGeoKinPoseDerivsAllFromIpoParam(0.0, kinPoseDerivsEndPolyCmd, math::DerivOrder::DER_3, job::PathReference::PATH_END);
  env.m_geoPost.getGeoKinPoseDerivsAllFromIpoParam(0.0, kinPoseDerivsOrigPostCmd, math::DerivOrder::DER_3, job::PathReference::PATH_START);


  if (!kinPoseDerivsOrigPreCmd.m_kinPoseDerivs.m_kinPoseD1   || !kinPoseDerivsOrigPreCmd.m_kinPoseDerivs.m_kinPoseD2   || !kinPoseDerivsOrigPreCmd.m_kinPoseDerivs.m_kinPoseD3 ||
      !kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD1 || !kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD2 || !kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD3 ||
      !kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD1   || !kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD2   || !kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD3 ||
      !kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD1  || !kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD2  || !kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD3)
  {
    error(L"\nInserted or original pre or post corner command have no first, second, third derivative.");
    return S_FALSE;
  }

  log(L"\nCheck pre corner transition before inserted polynomial command...");
  stripKinPoseCapability(kinPoseDerivsOrigPreCmd.m_kinPose, env.m_iGeoPoly.get()->getKinPoseInfo());
  stripKinPoseCapability(kinPoseDerivsOrigPreCmd.m_kinPoseDerivs.m_kinPoseD1.value(), env.m_iGeoPoly.get()->getKinPoseInfo());
  LOG_TEST_RESULT_KINPOSE(kinPoseDerivsStartPolyCmd.m_kinPose, std::wstring(L"\nStart kinPos of inserted polynomial is not the same like preCornerCmd."), kinPoseDerivsOrigPreCmd.m_kinPose, geo::STD_GEO_EPS_WAY);
  LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD1.value(), std::wstring(L"\nStart kinPoseDeriv1 of inserted polynomial is not the same like preCornerCmd."), kinPoseDerivsOrigPreCmd.m_kinPoseDerivs.m_kinPoseD1.value(), 1E1 * geo::STD_GEO_EPS_WAY);
  if (!geo::compareKinPoseEqual(kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD2.value(), kinPoseDerivsOrigPreCmd.m_kinPoseDerivs.m_kinPoseD2.value(), 1E2*geo::STD_GEO_EPS_WAY, 1E2*geo::STD_GEO_EPS_WAY, 1E2*geo::STD_GEO_EPS_WAY) &&
      math::isEqual(0.0, geo::scalarProdKinPoseDerivs(kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD1.value(), kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD2.value(), env.m_geoPoly.getKinPoseInfo(), env.m_geoPoly.getRotToLinFactor()), geo::STD_GEO_EPS_WAY))
  {
    log(L"\nStart kinPoseDeriv2 of inserted polynomial is not the same like preCornerCmd. Maybe the preCornerCmd is not path length parametrized, but inserted polynomial is it at start transition point!");
  }
  else
  {
  LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsStartPolyCmd.m_kinPoseDerivs.m_kinPoseD2.value(), std::wstring(L"\nStart kinPoseDeriv2 of inserted polynomial is not the same like preCornerCmd."), kinPoseDerivsOrigPreCmd.m_kinPoseDerivs.m_kinPoseD2.value(), geo::STD_GEO_EPS_WAY);
  }

  log(L"\nCheck post corner transition after inserted polynomial command...");
  if (test.m_cosChange.m_active)
  {
    // the post corner command keeps its own PCS, so transform its data back into the MCS to be able to compare it with the inserted polynomial
    const cmd::KinPose& framePostPcsInMcs {test.m_cosChange.m_framePostPcsInMcs};
    kinPoseDerivsOrigPostCmd.m_kinPose = toMcs(framePostPcsInMcs, kinPoseDerivsOrigPostCmd.m_kinPose);
    kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD1 = toMcsDeriv(framePostPcsInMcs, kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD1.value());
    kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD2 = toMcsDeriv(framePostPcsInMcs, kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD2.value());
    kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD3 = toMcsDeriv(framePostPcsInMcs, kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD3.value());
  }
  stripKinPoseCapability(kinPoseDerivsOrigPostCmd.m_kinPose, env.m_iGeoPoly.get()->getKinPoseInfo());
  stripKinPoseCapability(kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD1.value(), env.m_iGeoPoly.get()->getKinPoseInfo());
  alignOriSign(kinPoseDerivsEndPolyCmd.m_kinPose, kinPoseDerivsOrigPostCmd.m_kinPose);
  LOG_TEST_RESULT_KINPOSE(kinPoseDerivsEndPolyCmd.m_kinPose, std::wstring(L"\nEnd kinPos of inserted polynomial is not the same like postCornerCmd."), kinPoseDerivsOrigPostCmd.m_kinPose, geo::STD_GEO_EPS_WAY);
  LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD1.value(), std::wstring(L"\nEnd kinPoseDeriv1 of inserted polynomial is not the same like postCornerCmd."), kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD1.value(), 1E1 * geo::STD_GEO_EPS_WAY);
  if (!geo::compareKinPoseEqual(kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD2.value(), kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD2.value(), 1E2*geo::STD_GEO_EPS_WAY, 1E2*geo::STD_GEO_EPS_WAY, 1E2*geo::STD_GEO_EPS_WAY) &&
      math::isEqual(0.0, geo::scalarProdKinPoseDerivs(kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD1.value(), kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD2.value(), env.m_geoPoly.getKinPoseInfo(), env.m_geoPoly.getRotToLinFactor()), geo::STD_GEO_EPS_WAY))
  {
    log(L"\nEnd kinPoseDeriv2 of inserted polynomial is not the same like postCornerCmd. Maybe the postCornerCmd is not path length parametrized, but inserted polynomial is it at end transition point!");
  }
  else
  {
  LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsEndPolyCmd.m_kinPoseDerivs.m_kinPoseD2.value(), std::wstring(L"\nEnd kinPoseDeriv2 of inserted polynomial is not the same like postCornerCmd."), kinPoseDerivsOrigPostCmd.m_kinPoseDerivs.m_kinPoseD2.value(), geo::STD_GEO_EPS_WAY);
  }
  return S_OK;
}

HRESULT TestJobObjPolyTrans::plotTestCase(Testenv& env)
{
  log(L"\nPlot results of test case...");

  std::array <std::array<std::vector<double>, 4>, 3> posList {{}};
  std::array <std::array<std::vector<double>, 4>, 4> oriList {{}};
  std::array <std::array<std::vector<double>, 4>, MAX_AXES_PER_KIN> addAxsList {{}};
  std::array <std::array<std::vector<double>, 4-1>, 3> posNumList {{}};
  std::array <std::array<std::vector<double>, 4-1>, 4> oriNumList {{}};
  std::array <std::array<std::vector<double>, 4-1>, MAX_AXES_PER_KIN> addAxsNumList {{}};

  double wayIpoMaxPre {}, wayIpoMaxPoly {}, wayIpoMaxPost {};
  env.m_geoPre.getGeoIpoLength(wayIpoMaxPre);
  env.m_geoPoly.getGeoIpoLength(wayIpoMaxPoly);
  env.m_geoPost.getGeoIpoLength(wayIpoMaxPost);
  double wayIpoStart = wayIpoMaxPre - std::min(wayIpoMaxPre, 0.2 * wayIpoMaxPoly);
  double wayIpoEnd = wayIpoMaxPre + wayIpoMaxPoly + std::min(wayIpoMaxPost, 0.2 * wayIpoMaxPoly);
  double dWayIpo = (wayIpoEnd - wayIpoStart) / 1000;

  cmd::KinPoseAndDerivs kinPoseADNumLast {};

  for (double wayIpo = wayIpoStart; wayIpo <= wayIpoEnd; wayIpo += dWayIpo)
  {
    cmd::KinPoseAndDerivs kinPoseAD {};
    if (wayIpo <= wayIpoMaxPre)
    {
      env.m_geoPre.getGeoKinPoseDerivsAllFromIpoParam(wayIpo, kinPoseAD, math::DerivOrder::DER_3);
    }
    else if (wayIpo <= wayIpoMaxPre + wayIpoMaxPoly)
    {
      env.m_geoPoly.getGeoKinPoseDerivsAllFromIpoParam(wayIpo-wayIpoMaxPre, kinPoseAD, math::DerivOrder::DER_3);
    }
    else
    {
      env.m_geoPost.getGeoKinPoseDerivsAllFromIpoParam(wayIpo-(wayIpoMaxPre+wayIpoMaxPoly), kinPoseAD, math::DerivOrder::DER_3);
    }
    size_t iD = 0;
    for (const cmd::KinPose& kinPose : {kinPoseAD.m_kinPose, kinPoseAD.m_kinPoseDerivs.m_kinPoseD1.value(), kinPoseAD.m_kinPoseDerivs.m_kinPoseD2.value(), kinPoseAD.m_kinPoseDerivs.m_kinPoseD3.value()})
    {
      //Position
      for (size_t ixyz = 0; ixyz < MAX_POS_CRDS; ++ixyz)
      {
        posList[ixyz][iD].push_back(kinPose.m_pose.m_pos[ixyz]);
      }
      //Orientation
      if (iD == 0)
      {
        oriList[0][iD].push_back(kinPose.m_pose.m_ori.w()); oriList[1][iD].push_back(kinPose.m_pose.m_ori.x()); oriList[2][iD].push_back(kinPose.m_pose.m_ori.y()); oriList[3][iD].push_back(kinPose.m_pose.m_ori.z());
      }
      else
      {
        const double lenDer {kinPose.m_pose.m_ori.vec().norm()};
        const auto vecDer {kinPose.m_pose.m_ori.vec().normalized()};
        oriList[0][iD].push_back(lenDer);
        oriList[1][iD].push_back(vecDer[0]); oriList[2][iD].push_back(vecDer[1]); oriList[3][iD].push_back(vecDer[2]);
      }
      // Add Axes
      for (size_t iAdd = 0; iAdd < MAX_AXES_PER_KIN; ++iAdd)
      {
        addAxsList[iAdd][iD].push_back(kinPose.m_axes[iAdd]);
      }
      ++iD;
    }

    // numerical calculations
    if (posList[0][0].size() > 1)
    {
      cmd::KinPoseAndDerivs kinPoseADNum {kinPoseAD.m_kinPose, {}};
      kinPoseDerivNumerical(kinPoseADNumLast, kinPoseADNum, dWayIpo);
      kinPoseADNumLast = kinPoseADNum;
    }
    else
    {
      kinPoseADNumLast = kinPoseAD;
    }
    iD = 0;
    for (const cmd::KinPose& kinPose : {kinPoseADNumLast.m_kinPoseDerivs.m_kinPoseD1.value(), kinPoseADNumLast.m_kinPoseDerivs.m_kinPoseD2.value(), kinPoseADNumLast.m_kinPoseDerivs.m_kinPoseD3.value()})
    {
      //Position
      for (size_t ixyz = 0; ixyz < MAX_POS_CRDS; ++ixyz)
      {
        posNumList[ixyz][iD].push_back(kinPose.m_pose.m_pos[ixyz]);
      }
      //Orientation
      const double lenDer {kinPose.m_pose.m_ori.vec().norm()};
      const auto vecDer {kinPose.m_pose.m_ori.vec().normalized()};
      oriNumList[0][iD].push_back(lenDer);
      oriNumList[1][iD].push_back(vecDer[0]); oriNumList[2][iD].push_back(vecDer[1]); oriNumList[3][iD].push_back(vecDer[2]);
      // Add Axes
      for (size_t iAdd = 0; iAdd < MAX_AXES_PER_KIN; ++iAdd)
      {
        addAxsNumList[iAdd][iD].push_back(kinPose.m_axes[iAdd]);
      }
      ++iD;
    }
  }

  // plot data
  // -----------------------------------------------------
  log(L"\nPlot %d automatically generated test sets.\n\t#red ... results from Polytrans JobObject class \n\t#purple ... results from numerical calculations ", posList[0][0].size());
  test::DynamicsHelper helper(this);
  std::array<bool, 3> isActivePos {{}};
  for (size_t i = 0; i < posList.size(); ++i)
  {
    std::pair minMax = std::minmax_element(posList[i][0].begin(), posList[i][0].end());
    isActivePos[i] = (math::isEqual(*minMax.first, *minMax.second, geo::STD_GEO_EPS_WAY)) ? false : true;
  }
  bool isActiveOri {};
  for (size_t i = 0; i < oriList.size(); ++i)
  {
    std::pair minMax = std::minmax_element(oriList[i][0].begin(), oriList[i][0].end());
    isActiveOri |= (math::isEqual(*minMax.first, *minMax.second, geo::STD_GEO_EPS_WAY)) ? false : true;
  }

  std::array<bool, MAX_AXES_PER_KIN> isActiveAdd {{}};
  for (size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    std::pair minMax = std::minmax_element(addAxsList[i][0].begin(), addAxsList[i][0].end());
    isActiveAdd[i] = (math::isEqual(*minMax.first, *minMax.second, geo::STD_GEO_EPS_WAY)) ? false : true;
  }


  log(L"\n Plane plots\n");
  bool posActive[MAX_POS_CRDS] {};
  posActive[0] = (*std::max_element(posList[0][0].begin(), posList[0][0].end()) != *std::min_element(posList[0][0].begin(), posList[0][0].end()));
  posActive[1] = (*std::max_element(posList[1][0].begin(), posList[1][0].end()) != *std::min_element(posList[1][0].begin(), posList[1][0].end()));
  posActive[2] = (*std::max_element(posList[2][0].begin(), posList[2][0].end()) != *std::min_element(posList[2][0].begin(), posList[2][0].end()));
  if (posActive[0] && posActive[1])
  {
    helper.plotArrayXY(posList[0][0], posList[1][0], L"XY-Path");
  }
  if (posActive[0] && posActive[2])
  {
    helper.plotArrayXY(posList[0][0], posList[2][0], L"XZ-Path");
  }
  if (posActive[1] && posActive[2])
  {
    helper.plotArrayXY(posList[1][0], posList[2][0], L"YZ-Path");
  }

  log(L"\n Positions plots\n");
  for (size_t ixyz = 0; ixyz < posList.size(); ++ixyz)
  {
    if (!posActive[ixyz])
    {
      continue;
    }
    helper.plotArray(posList[ixyz][0], (ixyz == 0) ? L"Position x" : (ixyz == 1) ? L"Position y" : L"Position z", dWayIpo);
  }
  for (size_t iD = 0; iD < posList[0].size()-1; ++iD)
  {
    log(L"\n");
    for (size_t ixyz = 0; ixyz < posList.size(); ++ixyz)
    {
      if (!posActive[ixyz])
      {
        continue;
      }
      std::wstring text = L"d";  text += (iD == 0) ? L"" : (iD == 1) ? L"^2" : L"^3";  text += (ixyz == 0) ? L"x" : (ixyz == 1) ? L"y" : L"z";
      text += (iD == 0) ? L"/dpar_2^1" : (iD == 1) ? L"/dpar_2^2" : L"/dpar_2^3";
      Binomiale_Filter(posNumList[ixyz][iD], posNumList[ixyz][iD], 5);
      const std::vector<const std::vector<double>*> plotData = {&posNumList[ixyz][iD], &posList[ixyz][iD+1]};
      helper.plotArray(plotData, text.c_str(), dWayIpo);
    }
  }

  log(L"\n Orientation plots\n");
  if (isActiveOri)
  {
    //helper.differentiate(posList[2][0], posDiffList[2][0], posDiffList[2][1], posDiffList[2][2], dWayIpo);
    helper.plotArray(oriList[0][0], L"Orientation w", dWayIpo);
    helper.plotArray(oriList[1][0], L"Orientation x", dWayIpo);
    helper.plotArray(oriList[2][0], L"Orientation y", dWayIpo);
    helper.plotArray(oriList[3][0], L"Orientation z", dWayIpo);
    for (size_t iD = 0; iD < oriList[0].size() - 1; ++iD)
    {
      log(L"\n");
      for (size_t iOri = 0; iOri < oriList.size(); ++iOri)
      {
        Binomiale_Filter(oriNumList[iOri][iD], oriNumList[iOri][iD], 5);
        const std::vector<const std::vector<double>*> plotData = {&oriNumList[iOri][iD], &oriList[iOri][iD+1]};
        std::wstring text = L"d";
        text += (iD == 0) ? L"" : (iD == 1) ? L"^2" : L"^3";
        text += (iOri == 0) ? L"|w|" : (iOri == 1) ? L"w_x" : (iOri == 2) ? L"w_y" : L"w_z";
        text += (iD == 0) ? L"/dpar_2^1" : (iD == 1) ? L"/dpar_2^2" : L"/dpar_2^3";
        helper.plotArray(plotData, text.c_str(), dWayIpo);
      }
    }
  }

  log(L"\n Additional Axes plots\n");
  bool addActive[MAX_AXES_PER_KIN] {};
  for (size_t iAxs = 0; iAxs < MAX_AXES_PER_KIN; ++iAxs)
  {
    addActive[iAxs] = (*max_element(addAxsList[iAxs][0].begin(), addAxsList[iAxs][0].end()) != *min_element(addAxsList[iAxs][0].begin(), addAxsList[iAxs][0].end()));
    if (!addActive[iAxs])
    {
      continue;
    }
    helper.plotArray(addAxsList[iAxs][0], (L"Axis " + std::to_wstring(iAxs)).c_str(), dWayIpo);
  }
  for (size_t iD = 0; iD < addAxsList[0].size()-1; ++iD)
  {
    log(L"\n");
    for (size_t iAdd = 0; iAdd < MAX_AXES_PER_KIN; ++iAdd)
    {
      if (!addActive[iAdd])
      {
        continue;
      }
      Binomiale_Filter(addAxsNumList[iAdd][iD], addAxsNumList[iAdd][iD], 5);
      const std::vector<const std::vector<double>*> plotData = {&addAxsNumList[iAdd][iD], &addAxsList[iAdd][iD+1]};
      std::wstring text = L"d"; text += (iD == 0) ? L"" : (iD == 1) ? L"^2" : L"^3";
      text += L"A_" + std::to_wstring(iAdd); text += (iD == 0) ? L"/dpar_2^1" : (iD == 1) ? L"/dpar_2^2" : L"/dpar_2^3";
      helper.plotArray(plotData, text.c_str(), dWayIpo);
    }
  }
 
  return S_OK;
}

TestJobObjPolyTrans::Testenv::Testenv(TestJobObjPolyTrans* test, const TestCase& testCase)
{
  m_polyTrans2.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);         // second job object cannot be a first in sequence in order to transition to it
  static_cast<TestLookAhead*>(m_obj.getLookAhead())->setNewestCmd(&m_testNextCmd);
  
  m_geoPre.setGeoPosPathType(motion::core::job::GeoPosPathType::LINEAR);
  m_geoPost.setGeoPosPathType(motion::core::job::GeoPosPathType::LINEAR);
  m_geoPre.setFeedGroup(testCase.m_feedGroup);
  m_geoPost.setFeedGroup(testCase.m_feedGroup);
  m_geoPoly.setGeoPosItf(&m_geoPolyPos);
  m_geoPoly.setGeoOriItf(&m_geoPolyOri);
  m_geoPoly.setGeoAddAxesItf(&m_geoPolyAdd);
  m_geoPoly.setGroupParGeometry(cmd::GroupParamGeometry::GROUP_PARAMETRIZATION);
  m_geoPoly.setFeedgroupItf(m_iFeedGroup.get());

  cmd::KinPoseInfo kinPosInfo {{cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::NOT_ASSIGNED}, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, cmd::CoordSys::PCS};
  m_geoPre.setGeoKinPoseInfo(kinPosInfo);
  m_geoPost.setGeoKinPoseInfo(kinPosInfo);
  double rotToLinFactor = 1E-2;
  m_geoPre.setRotToLinFactor(rotToLinFactor);
  m_geoPost.setRotToLinFactor(rotToLinFactor);
  m_geoPoly.setRotToLinFactor(rotToLinFactor);

  // set insert command helper
  m_insertCmdHelper.setGeoPath(&m_iGeoPoly);

  // set some kin command data
  cmd::CmdKinPosition cmdKinPos;
  cmdKinPos.getRef().m_pose.m_pos = cmd::PositionT {1, 2, 3};
  cmd::DynamicLimits cmdDynamicLimits {{5, 6, 7, 8, 9}};
  KinCmdTargetCOS cmdCos {cmd::kin::CmdTargetCOS::WCS};

  test->log(L"\nRegister in- & outputs & jobs of the JobObject...");
  std::vector<job::JobResult> result;
  result.push_back(ICmdPtr::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &m_cmdPtr));
  result.push_back(IObjPtr::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_objData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &m_objPtr));

  // register kin command data job::SectionNameList::g_setCmdEndPosACS
  result.push_back(cmd::CmdKinPosition::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_setCmdEndPosACS, "TestJobObjPolyTrans::testCalculateTransitionJob()", &cmdKinPos));
  result.push_back(cmd::DynamicLimits::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &cmdDynamicLimits));
  result.push_back(KinCmdTargetCOS::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &cmdCos));
  result.push_back(IJobObjFeedGroupPtr::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "JobObjFeedGroup::registerOutputs()", &m_iFeedGroup));
  result.push_back(ObjKinCfg::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_objData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &m_kinCfg));

  // register belt sync control flag
  m_beltsyncCtrlFlagJD.getRef() = testCase.m_beltSyncCtrlFlag.m_beltSyncCntrlFlag;
  result.push_back(BeltSyncControlFlagsJD::registerPublishMutable(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", m_beltsyncCtrlFlagJD));

  //special registrations for belt sync logic
  m_insertCmdHelper.setFrameForInsteredCmd(&m_cmdFrameForInsertedCmd);
  test::MockCmdFrame frameNewer;
  test::MockCmdKin kinCmdNewer;
  frameNewer.setCmd(&kinCmdNewer);
  m_cmdFrameForInsertedCmd.setNewer(&frameNewer);
  result.push_back(BeltSyncControlFlagsJD::registerPublishMutable(m_insertCmdHelper.getInsertedCmd()->getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", m_beltsyncCtrlFlagJDInsertedCmd));

  result.push_back(m_polyTrans.registerOutputs(m_testNextCmd.getJobDataHandler()));   // publish the preventPolytrans in the second command
  result.push_back(m_polyTrans.registerInputs(m_testCmd.getJobDataHandler()));

  result.push_back(m_polyTrans.addJobsToJoblist(&m_jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION));

  // register geo interfaces
  result.push_back(IGeometryReadWritePtr::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &m_iGeoPre));
  result.push_back(IGeometryReadWritePtr::registerPublish(&m_jdhNext, &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &m_iGeoPost));
  result.push_back(IJobObjFeedGroupPtr::registerPublish(&m_jdhNext, &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &m_iFeedGroup));

  // register insert command helper
  result.push_back(IInsertCmdHelperPtr::registerPublish(m_testCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &m_iInsertCmdHelperPtr));

  // set correct return value
  static_cast<test::MockLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::STS_OK);
  static_cast<test::MockLookAhead*>(m_obj.getLookAhead())->setJDH(&m_jdhNext);

  // set polynomial transition options
  motion::core::cmd::OptPolyTrans polyTransData;
  polyTransData.getRef() = testCase.m_polyTransOpt;
  result.push_back(m_polyTrans.setJobData(&polyTransData));

  auto badRes = std::find_if(result.begin(), result.end(), [](job::JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    test->error(L"Error while setup the test environment! Error code: %x", *badRes);
  }

  // set path geometry
  m_geoPre.setGeoKinPoseStart(testCase.m_geoPath.m_start);
  m_geoPre.setGeoKinPoseEnd(testCase.m_geoPath.m_end);
  if (testCase.m_geoPath.m_derTrans.size() >= 2)
  {
    m_geoPre.setDerivAtTrans(testCase.m_geoPath.m_derTrans[0], testCase.m_geoPath.m_derTrans[1]);
  }

  m_geoPost.setGeoKinPoseStart(testCase.m_cosChange.m_active ? toLocalPcs(testCase.m_cosChange.m_framePostPcsInMcs, testCase.m_geoPathNext.m_start)
                                                            : testCase.m_geoPathNext.m_start);
  m_geoPost.setGeoKinPoseEnd(testCase.m_cosChange.m_active ? toLocalPcs(testCase.m_cosChange.m_framePostPcsInMcs, testCase.m_geoPathNext.m_end)
                                                           : testCase.m_geoPathNext.m_end);
  if (testCase.m_geoPathNext.m_derTrans.size() >= 2)
  {
    m_geoPost.setDerivAtTrans(testCase.m_geoPathNext.m_derTrans[0], testCase.m_geoPathNext.m_derTrans[1]);
  }

  // simulate a change of the coordinate system between the pre and the post corner command
  if (testCase.m_cosChange.m_active)
  {
    m_testNextCmd.setPcsFrameInMcs(testCase.m_cosChange.m_framePostPcsInMcs);
    m_testNextCmd.setCOSChangeCounter({1, 1, 0});
  }

  m_feedGroup.overwriteFeedGroup(testCase.m_feedGroup);

  // set prevent flag
  if (testCase.m_preventPolyTrans)
  {
    NoPolyTransToPrevCmd* noPolyTransToPrevCmdPtr {};
    (void)NoPolyTransToPrevCmd::registerReadMutable(m_testNextCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "", noPolyTransToPrevCmdPtr);
    if (noPolyTransToPrevCmdPtr)
    {
      noPolyTransToPrevCmdPtr->set(true);
    }
  }

  // Set hidden use param using key-value pairs
  motion::core::kv_pair::KVPairMapWithMutex& kinKVPairMap = m_kinCfgMock.getKVPairMap();
  motion::core::kv_pair::KeyValuePairMapWithMutex::setValueAndType(kinKVPairMap, transition::KEY_POLY_TRANS_CURVE_PARAM_FACTOR, static_cast<double>(1.0));

  job::JobResult res = m_jobList.runAllJobs();
  if (jobStatusFailed(res))
  {
    test->error(L"Error while run all jobs of the test environment! Error code: %x", res);
  }
  m_geoPolyPos.registerInputs(m_testCmd.getJobDataHandler());
  m_geoPolyAdd.registerInputs(m_testCmd.getJobDataHandler());
}

void TestJobObjPolyTrans::kinPoseDerivNumerical(const cmd::KinPoseAndDerivs& kPAD1, cmd::KinPoseAndDerivs& kPAD2, const double stepSize)
{
  // positions derivatives
  kPAD2.m_kinPoseDerivs.m_kinPoseD1.emplace().m_pose.m_pos = (kPAD2.m_kinPose.m_pose.m_pos - kPAD1.m_kinPose.m_pose.m_pos) / stepSize;
  kPAD2.m_kinPoseDerivs.m_kinPoseD2.emplace().m_pose.m_pos = (kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_pos - kPAD1.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_pos) / stepSize;
  if (kPAD1.m_kinPoseDerivs.m_kinPoseD2)
  {
    kPAD2.m_kinPoseDerivs.m_kinPoseD3.emplace().m_pose.m_pos = (kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_pos - kPAD1.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_pos) / stepSize;
  }

  // orientation derivatives
  auto angleAxisDiff = Eigen::AngleAxisd(kPAD1.m_kinPose.m_pose.m_ori.inverse() * kPAD2.m_kinPose.m_pose.m_ori);
  kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec() = kPAD1.m_kinPose.m_pose.m_ori * angleAxisDiff.axis() * angleAxisDiff.angle() / stepSize;
  kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.w() = 0.0; // real part always 0 in case of angular vel vec

  kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.vec() = (kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec() - kPAD1.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec()) / stepSize;
  kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.w() = 0.0; // real part always 0 in case of angular vel vec

  if (kPAD1.m_kinPoseDerivs.m_kinPoseD2)
  {
    kPAD2.m_kinPoseDerivs.m_kinPoseD3.value().m_pose.m_ori.vec() = (kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.vec() - kPAD1.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.vec()) / stepSize;
    kPAD2.m_kinPoseDerivs.m_kinPoseD3.value().m_pose.m_ori.w() = 0.0; // real part always 0 in case of angular vel vec 
  }

  //additional axis derivatives
  for (size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_axes[i] = (kPAD2.m_kinPose.m_axes[i] - kPAD1.m_kinPose.m_axes[i]) / stepSize;
    kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_axes[i] = (kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_axes[i] - kPAD1.m_kinPoseDerivs.m_kinPoseD1.value().m_axes[i]) / stepSize;
    if (kPAD1.m_kinPoseDerivs.m_kinPoseD2)
    {
      kPAD2.m_kinPoseDerivs.m_kinPoseD3.value().m_axes[i] = (kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_axes[i] - kPAD1.m_kinPoseDerivs.m_kinPoseD2.value().m_axes[i]) / stepSize;
    }
  }
}

cmd::KinPose TestJobObjPolyTrans::toLocalPcs(const cmd::KinPose& frame, const cmd::KinPose& poseInMcs)
{
  cmd::KinPose poseInPcs {poseInMcs};
  const Eigen::Quaterniond oriInv {frame.m_pose.m_ori.conjugate()};
  poseInPcs.m_pose.m_pos = oriInv * (poseInMcs.m_pose.m_pos - frame.m_pose.m_pos);
  poseInPcs.m_pose.m_ori = oriInv * poseInMcs.m_pose.m_ori;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    poseInPcs.m_axes[i] = poseInMcs.m_axes[i] - frame.m_axes[i];
  }
  return poseInPcs;
}

cmd::KinPose TestJobObjPolyTrans::toMcs(const cmd::KinPose& frame, const cmd::KinPose& poseInPcs)
{
  cmd::KinPose poseInMcs {poseInPcs};
  poseInMcs.m_pose.m_pos = frame.m_pose.m_ori * poseInPcs.m_pose.m_pos + frame.m_pose.m_pos;
  poseInMcs.m_pose.m_ori = frame.m_pose.m_ori * poseInPcs.m_pose.m_ori;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    poseInMcs.m_axes[i] = poseInPcs.m_axes[i] + frame.m_axes[i];
  }
  return poseInMcs;
}

cmd::KinPose TestJobObjPolyTrans::toMcsDeriv(const cmd::KinPose& frame, const cmd::KinPose& derivInPcs)
{
  cmd::KinPose derivInMcs {derivInPcs};
  derivInMcs.m_pose.m_pos = frame.m_pose.m_ori * derivInPcs.m_pose.m_pos;
  const Eigen::Vector3d angVelInPcs {derivInPcs.m_pose.m_ori.x(), derivInPcs.m_pose.m_ori.y(), derivInPcs.m_pose.m_ori.z()};
  const Eigen::Vector3d angVelInMcs {frame.m_pose.m_ori * angVelInPcs};
  derivInMcs.m_pose.m_ori = Eigen::Quaterniond {0.0, angVelInMcs.x(), angVelInMcs.y(), angVelInMcs.z()};
  return derivInMcs;
}

void TestJobObjPolyTrans::alignOriSign(cmd::KinPose& kinPose, const cmd::KinPose& reference)
{
  if (kinPose.m_pose.m_ori.coeffs().dot(reference.m_pose.m_ori.coeffs()) < 0.0)
  {
    kinPose.m_pose.m_ori.coeffs() *= -1.0;
  }
}

void TestJobObjPolyTrans::stripKinPoseCapability(cmd::KinPose& kinPose, const cmd::KinPoseInfo kinPoseInfo)
{

  // handle pos cap
  switch (kinPoseInfo.m_posCap)
  {
    case cmd::PosCap::POS_X:
    {
      kinPose.m_pose.m_pos.y() = 0.0;
      kinPose.m_pose.m_pos.z() = 0.0;
      break;
    }
    case cmd::PosCap::POS_Y:
    {
      kinPose.m_pose.m_pos.x() = 0.0;
      kinPose.m_pose.m_pos.z() = 0.0;
      break;
    }
    case cmd::PosCap::POS_Z:
    {
      kinPose.m_pose.m_pos.x() = 0.0;
      kinPose.m_pose.m_pos.y() = 0.0;
      break;
    }
    case cmd::PosCap::POS_XY:
    {
      kinPose.m_pose.m_pos.z() = 0.0;
      break;
    }
    case cmd::PosCap::POS_YZ:
    {
      kinPose.m_pose.m_pos.x() = 0.0;
      break;
    }
    case cmd::PosCap::POS_ZX:
    {
      kinPose.m_pose.m_pos.y() = 0.0;
      break;
    }
    case cmd::PosCap::NO_POS:
    {
      kinPose.m_pose.m_pos.x() = 0.0;
      kinPose.m_pose.m_pos.y() = 0.0;
      kinPose.m_pose.m_pos.z() = 0.0;
      break;
    }
    default:
      break;
  }


  // handle ori cap
  switch (kinPoseInfo.m_oriCap)
  {
    case cmd::OriCap::ORI_1D_X:
    {
      kinPose.m_pose.m_ori.y() = 0.0;
      kinPose.m_pose.m_ori.z() = 0.0;
      kinPose.m_pose.m_ori.normalize();
      break;
    }
    case cmd::OriCap::ORI_1D_Y:
    {
      kinPose.m_pose.m_ori.x() = 0.0;
      kinPose.m_pose.m_ori.z() = 0.0;
      kinPose.m_pose.m_ori.normalize();
      break;
    }
    case cmd::OriCap::ORI_1D_Z:
    {
      kinPose.m_pose.m_ori.x() = 0.0;
      kinPose.m_pose.m_ori.y() = 0.0;
      kinPose.m_pose.m_ori.normalize();
      break;
    }
    case cmd::OriCap::NO_ORI:
    {
      kinPose.m_pose.m_ori.x() = 0.0;
      kinPose.m_pose.m_ori.y() = 0.0;
      kinPose.m_pose.m_ori.z() = 0.0;
      kinPose.m_pose.m_ori.w() = 1.0;
      break;
    }
    default:
      break;
  }


  // handle add axes
  for (size_t idx = 0u; idx < MAX_AXES_PER_KIN; ++idx)
  {
    if (!geo::isAddAxis(kinPoseInfo.m_axisInfo[idx]))
    {
      kinPose.m_axes[idx] = 0.0;
    }
  }
}

HRESULT TestJobObjPolyTrans::checkTransitionPathAdaptFctInterface(transition::JobObjPolyTrans& polyTrans, ::motion::core::cmd::kin::IKinCmd& testCmd)
{
  log(L"\nCheck, if we can read the distance parameters via generic TransitionPathAdaptFct interface...");
  RETURN_TEST_RESULT(polyTrans.registerOutputs(testCmd.toICmd()->getJobDataHandler()), L"\nRegisterOutputs failed!", job::JobResult::STS_OK);
  const ITransitionPathAdaptFctPtr* fctIF {};
  if ((ITransitionPathAdaptFctPtr::readWhenAvailable(testCmd.toICmd()->getJobDataHandler(), &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, fctIF) != job::JobResult::STS_OK) || !fctIF)
  {
    error(L"Cannot read the ITransitionPathAdaptFctPtr...");
    return E_FAIL;
  }

  double d1 {};
  double d2 {};
  fctIF->get()->getDistances(d1, d2);

  // we only get the distances for the inserted command, all other commands return 0s as distances (and due to the mockups we cannot test this here)
  LOG_TEST_RESULT_FLT(d1, L"\nUnexpected value read via interface (D1)!", 0.0, STD_EPS);
  LOG_TEST_RESULT_FLT(d2, L"\nUnexpected value read via interface (D2)!", 0.0, STD_EPS);

  return S_OK;
}

HRESULT TestJobObjPolyTrans::checkBeltSyncFlags(Testenv& env, const TestBeltSyncCtrlFlag& test)
{
  //check results
  //read belt sync flags
  const motion::core::BeltSyncControlFlagsJD* beltsyncCtrlFlagJD {};
  const motion::core::BeltSyncControlFlagsJD* beltsyncCtrlFlagJDInsertedCmd {};

  motion::core::job::JobResult res = motion::core::BeltSyncControlFlagsJD::registerRead(env.m_testCmd.getJobDataHandler(), &job::SectionNameList::g_prepPolyTrans, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjPolyTrans::testCalculateTransitionJob()", beltsyncCtrlFlagJD);
  if (motion::core::job::jobStatusFailed(res))
  {
    error(L"\nUnexpected result at reading BeltSyncControlFlagsJD");
    return S_FALSE;
  }

  res = motion::core::BeltSyncControlFlagsJD::registerRead(env.m_insertCmdHelper.getInsertedCmd()->getJobDataHandler(), &job::SectionNameList::g_prepPolyTrans, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjPolyTrans::testCalculateTransitionJob()", beltsyncCtrlFlagJDInsertedCmd);
  if (motion::core::job::jobStatusFailed(res))
  {
    error(L"\nUnexpected result at reading BeltSyncControlFlagsJD for Inserted Command");
    return S_FALSE;
  }

  if (!beltsyncCtrlFlagJD || beltsyncCtrlFlagJD->get() != test.m_expBSCntrlFlag)
  {
    error(L"\nUnexpected BeltSyncControlFlag in command!");
    return S_FALSE;
  }

  if (!beltsyncCtrlFlagJDInsertedCmd || beltsyncCtrlFlagJDInsertedCmd->get() != test.m_expBSCntrlFlagInsertCmd)
  {
    error(L"\nUnexpected BeltSyncControlFlag in inserted command!");
    return S_FALSE;
  }
  return S_OK;
}

