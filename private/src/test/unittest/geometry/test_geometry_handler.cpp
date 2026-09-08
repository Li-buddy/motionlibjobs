#include "stdafx.h"
#include "test_geometry_handler.h"
#include <cmath>

#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "geometry/job_obj_geo_linear_pos.h"
#include "geometry/job_obj_geo_slerp_ori.h"
#include "geometry/job_obj_geo_linear_add_axes.h"
#include "motion/jobs/geometry/geometry_handler.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

#include "motion/jobs/obj_register.h"
#include "motion/base/utility/fpu_helper.h"


REGISTER_TEST(TestGeometryHandler);
REGISTER_TEST_TO_GROUP(TestGeometryHandler, JobTest);
REGISTER_TEST_TO_GROUP(TestGeometryHandler, AutoTest);


using namespace motion::core;


HRESULT TestGeometryHandler::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- Geometry Handler Test -------</b></BLUE>\n");

  res |= readWriteInterfaceTest();
  res |= checkGeoIpoLength();
  res |= errorTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestGeometryHandler::errorTest()
{
  log(L"\n\n<u>Some error test cases for the geometry handler:\n</u>");

  auto resultError = job::JobResult::ERR_NOK;

  job::GeometryHandler geoHandler {};
  test::MockGeoPos mockGeoPos {};
  test::MockGeoOri mockGeoOri {};
  test::MockGeoAddAxes mockGeoAddAxes {};
  cmd::KinPose kinPose {};

  log(L"\nTests with interface errors...");

  LOG_TEST_RESULT(geoHandler.getGeoPosPathType(), L"\nerror expected!", job::GeoPosPathType::NO_POS);
  LOG_TEST_RESULT(geoHandler.getGeoOriPathType(), L"\nerror expected!", job::GeoOriPathType::NO_ORI);
  LOG_TEST_RESULT(geoHandler.getGeoAddAxesPathType(), L"\nerror expected!", job::GeoAddAxesPathType::NO_ADD_AXES);

  log(L"\nTests with invalid parameter errors...");

  geoHandler.setGeoPosItf(dynamic_cast<job::IGeoPos*>(&mockGeoPos));
  geoHandler.setGeoOriItf(dynamic_cast<job::IGeoOri*>(&mockGeoOri));
  geoHandler.setGeoAddAxesItf(dynamic_cast<job::IGeoAddAxes*>(&mockGeoAddAxes));

  LOG_TEST_RESULT(geoHandler.getGeoDerivFromIpoParam(0.0, kinPose, math::DerivOrder::INT_1), L"\nerror expected!", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTests with position errors...");

  mockGeoPos.m_jobResult = resultError;
  mockGeoOri.m_jobResult = job::JobResult::STS_OK;
  mockGeoAddAxes.m_jobResult = job::JobResult::STS_OK;
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(kinPose), L"\nerror expected!", resultError);
  mockGeoPos.m_consistCounter = 1;
  mockGeoPos.m_jobResult = job::JobResult::STS_OK;
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseFromIpoParam(0.0, kinPose), L"\nerror expected!", job::JobResult::STS_OK);
  mockGeoPos.m_jobResult = resultError;
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseFromIpoParam(0.0, kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseStart(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseEnd(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoDerivFromIpoParam(0.0, kinPose), L"\nerror expected!", resultError);

  log(L"\nTests with orientation errors...");

  mockGeoPos.m_jobResult = job::JobResult::STS_OK;
  mockGeoOri.m_jobResult = resultError;
  mockGeoAddAxes.m_jobResult = job::JobResult::STS_OK;
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseFromIpoParam(0.0, kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseStart(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseEnd(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoDerivFromIpoParam(0.0, kinPose), L"\nerror expected!", resultError);

  log(L"\nTests with additional axes errors...");

  mockGeoPos.m_jobResult = job::JobResult::STS_OK;
  mockGeoOri.m_jobResult = job::JobResult::STS_OK;
  mockGeoAddAxes.m_jobResult = resultError;
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseFromIpoParam(0.0, kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseStart(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseEnd(kinPose), L"\nerror expected!", resultError);
  LOG_TEST_RESULT(geoHandler.getGeoDerivFromIpoParam(0.0, kinPose), L"\nerror expected!", resultError);

  return S_OK;
}

HRESULT TestGeometryHandler::readWriteInterfaceTest()
{
  log(L"\n\n<u>Some tests for the geometry handler interface:</u>");

  job::GeometryHandler geoHandler {};
  job::JobObjGeoLinearPos geoLinPos {};
  job::JobObjGeoSlerpOri geoSlerpOri {};
  job::JobObjGeoLinearAddAxes geoLinAddAxes {};

  geoHandler.setGeoPosItf(dynamic_cast<job::IGeoPos*>(&geoLinPos));
  log(L"\nGet geoPos interface...");
  RETURN_TEST_RESULT_PTR(geoHandler.getGeoPosItf(), L"\nExpected geoPos interface!", dynamic_cast<job::IGeoPos*>(&geoLinPos));

  geoHandler.setGeoOriItf(dynamic_cast<job::IGeoOri*>(&geoSlerpOri));
  log(L"\nGet geoOri interface...");
  RETURN_TEST_RESULT_PTR(geoHandler.getGeoOriItf(), L"\nExpected geoOri interface!", dynamic_cast<job::IGeoOri*>(&geoSlerpOri));

  geoHandler.setGeoAddAxesItf(dynamic_cast<job::IGeoAddAxes*>(&geoLinAddAxes));
  log(L"\nGet geoAddAxes interface...");
  RETURN_TEST_RESULT_PTR(geoHandler.getGeoAddAxesItf(), L"\nExpected geoAddAxes interface!", dynamic_cast<job::IGeoAddAxes*>(&geoLinAddAxes));

  cmd::KinPose startPos, endPos, derivPos, pos, deriv, expEndPos;
  startPos    = {{{0.0, 0.0, 1.0},         {1.0, 0.0, 0.0, 0.0}}, {1.0}};
  endPos      = {{{0.0, 0.0, 5.0},         {1.0, 0.0, 0.0, 0.0}}, {4.0}};
  derivPos    = {{{0.0, 0.0, 0.8},         {0.0, 0.0, 0.0, 0.0}}, {0.6}};  // Derivative according to the path length of the sub kinPose (pos, ori, add) at the an arbitrary parameter (ipo, path, subpath)
  expEndPos   = {{{0.0, 0.0, 5.0},         {1.0, 0.0, 0.0, 0.0}}, {4.0}};  //expected pose after the calculation

  cmd::KinPoseInfo poseInfo = {{cmd::AxisInfo::LIN_AXIS}, cmd::PosCap::POS_3D, cmd::OriCap::NO_ORI, cmd::CoordSys::PCS};


  log(L"\nSet a new pose info...");
  geoHandler.setKinPoseInfo(poseInfo);
  log(L"\nSet a new start pos...");
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nGet start pos...");
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseStart(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.m_pose.m_pos.isApprox(startPos.m_pose.m_pos, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(pos.m_pose.m_ori.isApprox(startPos.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation!");
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected additional axes position!", startPos.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet end pos...");
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseEnd(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.m_pose.m_pos.isApprox(endPos.m_pose.m_pos, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(pos.m_pose.m_ori.isApprox(endPos.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation!");
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected additional axes position!", endPos.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet path length...");
  double pathLength {};
  geoHandler.getGeoPathLength(pathLength);
  LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length!", 5.0, STD_EPS);

  log(L"\nGet ipo length...");
  double ipoLength {};
  geoHandler.getGeoIpoLength(ipoLength);
  LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected ipo length!", 5.0, STD_EPS);

  log(L"\nGet position length...");
  double wayXXXMax {};
  geoHandler.getGeoPosPathLength(wayXXXMax);
  LOG_TEST_RESULT_FLT(wayXXXMax, L"\nUnexpected position length factor!", 4.0, STD_EPS);

  log(L"\nGet orientation length...");
  geoHandler.getGeoOriPathLength(wayXXXMax);
  LOG_TEST_RESULT_FLT(wayXXXMax, L"\nUnexpected orientation length factor!", 0.0, STD_EPS);

  log(L"\nGet additional axes length...");
  geoHandler.getGeoAddAxesPathLength(wayXXXMax);
  LOG_TEST_RESULT_FLT(wayXXXMax, L"\nUnexpected additional axes length factor!", 3.0, STD_EPS);

  log(L"\nGet pos from ipoParm with ipoLength...");
  LOG_TEST_RESULT(geoHandler.getGeoDerivFromIpoParam(ipoLength, pos, math::DerivOrder::DER_0, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.m_pose.m_pos.isApprox(expEndPos.m_pose.m_pos, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(pos.m_pose.m_ori.isApprox(expEndPos.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation!");
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected additional axes position!", expEndPos.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet derivation from ipoParam with ipoLenth...");
  LOG_TEST_RESULT(geoHandler.getGeoDerivFromIpoParam(ipoLength, deriv, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(deriv.m_pose.m_pos.isApprox(derivPos.m_pose.m_pos, STD_EPS), L"\nUnexpected position derivation!");
  LOG_TEST_RESULT_ANY(deriv.m_pose.m_ori.isApprox(derivPos.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation derivation!");
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_axes, L"\nUnexpected additional axes position derivation!", derivPos.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet 1st derivation from ipoParam with ipoLenth using GeoDerivsAll...");
  cmd::KinPoseAndDerivs poseDerivs {};
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseDerivsAllFromIpoParam(ipoLength, poseDerivs, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(poseDerivs.m_kinPose.m_pose.m_pos.isApprox(endPos.m_pose.m_pos, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(poseDerivs.m_kinPose.m_pose.m_ori.isApprox(endPos.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation!");
  LOG_TEST_RESULT_FLT_ARRY(poseDerivs.m_kinPose.m_axes, L"\nUnexpected additional axes position!", endPos.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  LOG_TEST_RESULT_ANY(poseDerivs.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_pos.isApprox(derivPos.m_pose.m_pos, STD_EPS), L"\nUnexpected position derivation!");
  LOG_TEST_RESULT_ANY(poseDerivs.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.isApprox(derivPos.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation derivation!");
  LOG_TEST_RESULT_FLT_ARRY(poseDerivs.m_kinPoseDerivs.m_kinPoseD1.value().m_axes, L"\nUnexpected additional axes position derivation!", derivPos.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet position path type...");
  job::GeoPosPathType posPathType = geoHandler.getGeoPosPathType();
  LOG_TEST_RESULT(posPathType, L"\nUnexpected path type!", job::GeoPosPathType::LINEAR);

  log(L"\nGet orientation path type...");
  job::GeoOriPathType oriPathType = geoHandler.getGeoOriPathType();
  LOG_TEST_RESULT(oriPathType, L"\nUnexpected path type!", job::GeoOriPathType::SLERP);

  log(L"\nGet additional axes path type...");
  job::GeoAddAxesPathType addPathType = geoHandler.getGeoAddAxesPathType();
  LOG_TEST_RESULT(addPathType, L"\nUnexpected path type!", job::GeoAddAxesPathType::LINEAR);

  log(L"\nGet kinematics pose type info...");
  cmd::KinPoseInfo poseInfoRead = geoHandler.getKinPoseInfo();
  LOG_TEST_RESULT(poseInfoRead.m_axisInfo[0], L"\nUnexpected axis info", poseInfo.m_axisInfo[0]);
  LOG_TEST_RESULT(poseInfoRead.m_posCap, L"\nUnexpected position capability", poseInfo.m_posCap);
  LOG_TEST_RESULT(poseInfoRead.m_oriCap, L"\nUnexpected orientation capability", poseInfo.m_oriCap);
  LOG_TEST_RESULT(poseInfoRead.m_COS, L"\nUnexpected coordinate system", poseInfo.m_COS);

  log(L"\nGet kinematics capabilities info...");
  cmd::KinPoseInfo kinCapInfoRead = geoHandler.getKinCapInfo();
  LOG_TEST_RESULT(kinCapInfoRead.m_axisInfo[0], L"\nUnexpected axis info", poseInfo.m_axisInfo[0]);
  LOG_TEST_RESULT(kinCapInfoRead.m_posCap, L"\nUnexpected position capability", poseInfo.m_posCap);
  LOG_TEST_RESULT(kinCapInfoRead.m_oriCap, L"\nUnexpected orientation capability", poseInfo.m_oriCap);
  LOG_TEST_RESULT(kinCapInfoRead.m_COS, L"\nUnexpected coordinate system", poseInfo.m_COS);

  log(L"\nGet position movement flag...");
  bool flagPosMove {false};
  LOG_TEST_RESULT(geoHandler.getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected position move flag!", true);

  log(L"\nGet orientation movement flag...");
  bool flagOriMove {true};
  LOG_TEST_RESULT(geoHandler.getFlagOriMove(flagOriMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagOriMove, L"\nUnexpected orientation move flag!", false);

  log(L"\nGet additional axes movement flag...");
  bool flagAddAxesMove {false};
  LOG_TEST_RESULT(geoHandler.getFlagAddAxesMove(flagAddAxesMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagAddAxesMove, L"\nUnexpected additional axes move flag!", true);

  log(L"\nTest start and end pos are equal ...");
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(endPos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nGet path length, start and end pos are equal...");
  pathLength = std::numeric_limits<double>::max(); //set length to an unexpected value
  LOG_TEST_RESULT(geoHandler.getGeoPathLength(pathLength), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length!", 0.0, STD_EPS);

  log(L"\nGet ipo length, start and end pos are equal...");
  ipoLength = std::numeric_limits<double>::max(); //set length to an unexpected value;
  LOG_TEST_RESULT(geoHandler.getGeoIpoLength(ipoLength), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected ipo length!", 0.0, STD_EPS);

  log(L"\nGet position length factor, start and end pos are equal...");
  wayXXXMax = std::numeric_limits<double>::max(); //set factor to an unexpected value;
  LOG_TEST_RESULT(geoHandler.getGeoPosPathLength(wayXXXMax), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(wayXXXMax, L"\nUnexpected position length factor!", 0.0, STD_EPS);

  log(L"\nGet orientation length factor, start and end pos are equal...");
  wayXXXMax = std::numeric_limits<double>::max(); //set factor to an unexpected value;
  LOG_TEST_RESULT(geoHandler.getGeoOriPathLength(wayXXXMax), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(wayXXXMax, L"\nUnexpected orientation length factor!", 0.0, STD_EPS);

  log(L"\nGet additional axes length factor, start and end pos are equal...");
  wayXXXMax = std::numeric_limits<double>::max(); //set factor to an unexpected value;
  LOG_TEST_RESULT(geoHandler.getGeoAddAxesPathLength(wayXXXMax), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_FLT(wayXXXMax, L"\nUnexpected additional axes length factor!", 0.0, STD_EPS);

  log(L"\nGet pos from ipoParm, start and end pos are equal...");
  pos = {}; //reset pose
  LOG_TEST_RESULT(geoHandler.getGeoKinPoseFromIpoParam(ipoLength, pos, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.m_pose.m_pos.isApprox(expEndPos.m_pose.m_pos, STD_EPS), L"\nUnexpected position!");
  LOG_TEST_RESULT_ANY(pos.m_pose.m_ori.isApprox(expEndPos.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation!");
  LOG_TEST_RESULT_FLT_ARRY(pos.m_axes, L"\nUnexpected additional axes position!", expEndPos.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet derivation from ipoParam, start and end pos are equal...");
  deriv = {{{9.9, 9.9, 9.9}, {9.9, 9.9, 9.9, 9.9}}, {9.9}}; //set deriv to an unexpected value;
  cmd::KinPose expDeriv = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0}}; //expected deriv for ipoLength = 0
  LOG_TEST_RESULT(geoHandler.getGeoDerivFromIpoParam(ipoLength, deriv, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(deriv.m_pose.m_pos.isApprox(expDeriv.m_pose.m_pos, STD_EPS), L"\nUnexpected position derivation!");
  LOG_TEST_RESULT_ANY(deriv.m_pose.m_ori.isApprox(expDeriv.m_pose.m_ori, STD_EPS), L"\nUnexpected orientation derivation!");
  LOG_TEST_RESULT_FLT_ARRY(deriv.m_axes, L"\nUnexpected additional axes position derivation!", expDeriv.m_axes, MAX_AXES_PER_KIN, STD_EPS);

  log(L"\nGet position movement flag...");
  flagPosMove = true;
  LOG_TEST_RESULT(geoHandler.getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected position move flag!", false);

  log(L"\nGet orientation movement flag...");
  flagOriMove = true;
  LOG_TEST_RESULT(geoHandler.getFlagOriMove(flagOriMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagOriMove, L"\nUnexpected orientation move flag!", false);

  log(L"\nGet additional axes movement flag...");
  flagAddAxesMove = true;
  LOG_TEST_RESULT(geoHandler.getFlagAddAxesMove(flagAddAxesMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagOriMove, L"\nUnexpected additional axes move flag!", false);
  return S_OK;
}

HRESULT TestGeometryHandler::checkGeoIpoLength()
{
  log(L"\n\n<u>Special test for GeoIpoLength (GeoPosIpoLength = 0.0) :</u>");

  job::GeometryHandler geoHandler{};
  job::JobObjGeoLinearPos geoLinPos{};
  job::JobObjGeoSlerpOri geoSlerpOri{};
  job::JobObjGeoLinearAddAxes geoLinAddAxes{};
  std::unique_ptr <motion::core::job::IJobDataHandler> jdh;       // dummy JobDataHandler
  IAmCreatable* newObj;
  std::unique_ptr<motion::core::IObjFactory> objFactory;          // object factory for job list and job data handler
  // create joblists and jobdatahandler
  objFactory.reset(motion::core::getObjFactory());
  motion::jobs::ObjRegister::registerAllObj(objFactory.get());
  objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);

  jdh.reset(static_cast<motion::core::job::IJobDataHandler*>(newObj));

  TestJOFeedGroup mockJOFeedGroup;                          // test subject JobObjFeedGroup
  ::motion::core::IJobObjFeedGroupPtr iJOFeedGroupPtr;      // provided feed group interface
  iJOFeedGroupPtr.set(&mockJOFeedGroup);
  geoHandler.setFeedgroupItf(iJOFeedGroupPtr.get());

  geoHandler.setGeoPosItf(dynamic_cast<job::IGeoPos*>(&geoLinPos));
  geoHandler.setGeoOriItf(dynamic_cast<job::IGeoOri*>(&geoSlerpOri));
  geoHandler.setGeoAddAxesItf(dynamic_cast<job::IGeoAddAxes*>(&geoLinAddAxes));

  // no motion in XYZ
  log(L"\nTest FeedGroup_XYZ: set no motion in XYZ ... :");
  mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ);
  cmd::PositionT geoPos{ 0.0, 0.0, 0.0 };
  geoHandler.getGeoPosItf()->setPosCapInfo(motion::core::cmd::PosCap::POS_3D);
  geoHandler.getGeoPosItf()->setGeoPosStart(geoPos);
  geoHandler.getGeoPosItf()->setGeoPosEnd(geoPos);
  double ipoLength;
  double pathLength;

  {
    log(L"\nTest FeedGroup_XYZ: no motion in XYZ , but motion with additional axes ... :");
    mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ);
    geoHandler.getGeoOriItf()->setOriCapInfo(motion::core::cmd::OriCap::ORI_3D);
    double startAddAxes[MAX_AXES_PER_KIN] = { 0.0, 0.0, 0.0 };
    double endAddAxes[MAX_AXES_PER_KIN] = { 0.0, 3.0, 4.0 };
    cmd::AxisInfo TYPE_INFO[MAX_AXES_PER_KIN] = { cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS };
    geoHandler.getGeoAddAxesItf()->setAddAxesTypeInfo(TYPE_INFO);
    geoHandler.getGeoAddAxesItf()->setGeoAddAxesStart(startAddAxes);
    geoHandler.getGeoAddAxesItf()->setGeoAddAxesEnd(endAddAxes);

    geoHandler.getGeoAddAxesItf()->getGeoParamMax(pathLength);
    LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected value for additional axes pathLength!", 5.0, STD_EPS);
    geoHandler.getGeoIpoLength(ipoLength);
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", pathLength, STD_EPS);
  }

  { // ori and add axes have same prio, both must be added to the FG
    log(L"\nTest FeedGroup_XYZ: no motion in XYZ , but motion with orientation and add axes ...:");
    mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ);
    cmd::OrientationT startOri{ 1.0, 0.0, 0.0, 0.0 };
    cmd::OrientationT endOri{ 0.5, 0.5, 0.5, 0.5 };
    geoHandler.getGeoOriItf()->setOriCapInfo(motion::core::cmd::OriCap::ORI_3D);
    geoHandler.getGeoOriItf()->setGeoOriStart(startOri);
    geoHandler.getGeoOriItf()->setGeoOriEnd(endOri);

    double startAddAxes[MAX_AXES_PER_KIN] = {0.0, 0.0, 0.0};
    double endAddAxes[MAX_AXES_PER_KIN] = {0.0, 3.0, 4.0};
    cmd::AxisInfo TYPE_INFO[MAX_AXES_PER_KIN] = {cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS};
    geoHandler.getGeoAddAxesItf()->setAddAxesTypeInfo(TYPE_INFO);
    geoHandler.getGeoAddAxesItf()->setGeoAddAxesStart(startAddAxes);
    geoHandler.getGeoAddAxesItf()->setGeoAddAxesEnd(endAddAxes);

    geoHandler.getGeoOriItf()->getGeoParamMax(pathLength);
    LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected value for orientation pathLength!", 120.0, STD_EPS);
    geoHandler.getGeoIpoLength(ipoLength);
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", sqrt(POW2(120) + POW2(5)), STD_EPS);
  }

  {
    log(L"\nTest too small motion in XYZ , but small motion with additional axes ... :");
    mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ);
    cmd::KinPose startPos, endPos;
    startPos = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0.0}};
    endPos = {{{1.0E-10, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {1.0E-9}};

    cmd::KinPoseInfo poseInfo = {{cmd::AxisInfo::LIN_AXIS}, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, cmd::CoordSys::PCS};
    geoHandler.setKinPoseInfo(poseInfo);
    LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
    LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

    geoHandler.getGeoIpoLength(ipoLength);
    double expPos = 1.0E-9;
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", expPos, STD_EPS);
  }

  {
    log(L"\nTest too small motion in XYZ , and small but significant motion with additional axes ... :");
    mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ);
    cmd::KinPose startPos, endPos;
    startPos = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0.0}};
    endPos = {{{1.0E-9, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {1.0E-9}};

    cmd::KinPoseInfo poseInfo = {{cmd::AxisInfo::LIN_AXIS}, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, cmd::CoordSys::PCS};
    geoHandler.setKinPoseInfo(poseInfo);
    LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
    LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

    geoHandler.getGeoIpoLength(ipoLength);
    double expPos = 1.0E-9;
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", expPos, STD_EPS);
  }

  {
    log(L"\nTest too small motion in XYZ , but big motion with orientation ... :");
    mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ);

    cmd::KinPose startPos, endPos;
    startPos = {{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}}, {0.0}};
    endPos = {{{0.9E-9, 0.0, 0.0}, {0.5, 0.5, 0.5, 0.5}}, {0.0}};

    cmd::KinPoseInfo poseInfo = {{cmd::AxisInfo::LIN_AXIS}, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, cmd::CoordSys::PCS};
    geoHandler.setKinPoseInfo(poseInfo);

    LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
    LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

    geoHandler.getGeoIpoLength(ipoLength);
    double expPos = 120.0;
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", expPos, STD_EPS);
  }


  {
    log(L"\nTest too small motion in XYZ, but large motion with orientation and additional axis ... :");
    mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ);

    cmd::KinPose startPos, endPos;
    startPos = {{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}}, {0.0}};
    endPos = {{{0.9E-9, 0.0, 0.0}, {0.5, 0.5, 0.5, 0.5}}, {300.0}};  //orientation length see mockup TestMockGeoOri

    cmd::KinPoseInfo poseInfo = {{cmd::AxisInfo::LIN_AXIS}, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, cmd::CoordSys::PCS};
    geoHandler.setKinPoseInfo(poseInfo);

    LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
    LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

    geoHandler.getGeoIpoLength(ipoLength);
    double expPos = sqrt(POW2(120.0) + POW2(endPos.m_axes[0]));
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", expPos, STD_EPS);
  }

  {
    log(L"\nTest too small motion in XYZ and add axes, but large orientation ... :");
    mockJOFeedGroup.overwriteFeedGroup(cfg::FeedGroup::FG_XYZ_A);

    cmd::KinPose startPos, endPos;
    startPos = {{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}}, {0.0}};
    endPos = {{{0.9E-9, 0.0, 0.0}, {0.5, 0.5, 0.5, 0.5}}, {0.999E-9}};

    cmd::KinPoseInfo poseInfo = {{cmd::AxisInfo::LIN_AXIS}, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, cmd::CoordSys::PCS};
    geoHandler.setKinPoseInfo(poseInfo);

    LOG_TEST_RESULT(geoHandler.setGeoKinPoseStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
    LOG_TEST_RESULT(geoHandler.setGeoKinPoseEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);

    geoHandler.getGeoIpoLength(ipoLength);
    double expPos = 120;
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", expPos, STD_EPS);
  }

  {
    log(L"\nTest No FeedGroup Pointer: motion in XYZ and ori and additional axes ... :");
    geoHandler.setFeedgroupItf(nullptr);
    cmd::PositionT startPos = {0.0, 0.0, 0.0};
    cmd::PositionT endPos = {1.0, 2.0, 3.0};
    geoHandler.getGeoPosItf()->setPosCapInfo(cmd::PosCap::POS_3D);
    geoHandler.getGeoPosItf()->setGeoPosStart(startPos);
    geoHandler.getGeoPosItf()->setGeoPosEnd(endPos);

    double startAddAxes[MAX_AXES_PER_KIN] = {0.0, 0.0, 0.0};
    double endAddAxes[MAX_AXES_PER_KIN] = {0.0, 3.0, 4.0};
    cmd::AxisInfo TYPE_INFO[MAX_AXES_PER_KIN] = {cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS};
    geoHandler.getGeoAddAxesItf()->setAddAxesTypeInfo(TYPE_INFO);
    geoHandler.getGeoAddAxesItf()->setGeoAddAxesStart(startAddAxes);
    geoHandler.getGeoAddAxesItf()->setGeoAddAxesEnd(endAddAxes);

    cmd::OrientationT startOri{ 1.0, 0.0, 0.0, 0.0 };
    cmd::OrientationT endOri{ 0.5, 0.5, 0.5, 0.5 };
    geoHandler.getGeoOriItf()->setOriCapInfo(motion::core::cmd::OriCap::ORI_3D);
    geoHandler.getGeoOriItf()->setGeoOriStart(startOri);
    geoHandler.getGeoOriItf()->setGeoOriEnd(endOri);

    geoHandler.getGeoIpoLength(ipoLength);
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected value for ipoLength!", sqrt(14 + POW2(5) + POW2(120)), STD_EPS);
  }
  return S_OK;
}
