#include "stdafx.h"
#include <algorithm>
#include <cmath>

#include "motion/kinematics/interface/i_joint_trafo.h"
#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "job/job_list_reentrant.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_mcs.h"
#include "motion/base/interface/i_obj_factory.h"
#include "motion/kinematics/common/obj_register.h"
#include "motion/jobs/ext_dep_mgr.h"

#include "test_job_obj_mcs.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

#include "motion/base/utility/fpu_helper.h"
#include "motion/jobs/interface/i_geometry_read.h"

#include "motion/jobs/defines/job_defs.h"

REGISTER_TEST(TestJobObjMCS);
REGISTER_TEST_TO_GROUP(TestJobObjMCS, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjMCS, AutoTest);


using namespace motion::core;




HRESULT TestJobObjMCS::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjMCS Test -------</b></BLUE>");

  auto jntTrafo = new MockJointTrafoExt();
  jntTrafo->setParamDeclaration({test::MOCK_TEST_VAR_DECLARATION,
                                {{{"Rot", "", "", ""}, joint_trafo::RequiredAxisType::ROTATIONAL},
                                {{"Lin", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                {{"Any", "", "", ""}, joint_trafo::RequiredAxisType::ANY},
                                {{"Opt", "", "", ""}, joint_trafo::RequiredAxisType::ANY, false}}, });

  // create an object factory and let the joint trafos register themselfs there,
  // after that, we can use the joint trafo "Scara_LinearAxisFlange"
  std::unique_ptr<motion::core::IObjFactory> objFactory;
  objFactory.reset(motion::core::getObjFactory());
  motion::kinematics::ObjRegister::registerAllObj(objFactory.get());
  std::unique_ptr<IAmCreatable> trafoPtr(jntTrafo);
  objFactory->registerObj(trafoPtr, ObjFactoryType::AXIS_TRANSFORMATION);

  // create an orientation trafo with axisOrientation
  auto oriTrafo = new MockJointTrafoExt();
  oriTrafo->setParamDeclaration({test::MOCK_TEST_VAR_DECLARATION,
                                {{{"Lin1", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                {{"Lin2", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                {{"Lin3", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                {{"Rot1", "", "", ""}, joint_trafo::RequiredAxisType::ROTATIONAL},
                                {{"Rot2", "", "", ""}, joint_trafo::RequiredAxisType::ROTATIONAL},
                                {{"Rot3", "", "", ""}, joint_trafo::RequiredAxisType::ROTATIONAL}}});
  auto capa = test::MOCK_TEST_CAPABILITIES;
  capa[joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE] = cmd::OriCap::ORI_1A_Z;
  oriTrafo->setCapabilities(capa);
  oriTrafo->m_name = "AxisOriTrafo";
  std::unique_ptr<IAmCreatable> oriTrafoPtr(oriTrafo);
  objFactory->registerObj(oriTrafoPtr, ObjFactoryType::AXIS_TRANSFORMATION);

  // create an orientation trafo as dummy
  auto dummyOriTrafo = new MockJointTrafoExt();
  dummyOriTrafo->setParamDeclaration({test::MOCK_TEST_VAR_DECLARATION,
                                     {{{"Lin1", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                     {{"Lin2", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                     {{"Lin3", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                     {{"Rot1", "", "", ""}, joint_trafo::RequiredAxisType::ROTATIONAL},
                                     {{"Rot2", "", "", ""}, joint_trafo::RequiredAxisType::ROTATIONAL},
                                     {{"Rot3", "", "", ""}, joint_trafo::RequiredAxisType::ROTATIONAL}}});
  capa[joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE] = cmd::OriCap::ORI_1D_Z;
  dummyOriTrafo->setCapabilities(capa);
  dummyOriTrafo->m_name = "DummyOriTrafo";
  std::unique_ptr<IAmCreatable> dummyOriTrafoPtr(dummyOriTrafo);
  objFactory->registerObj(dummyOriTrafoPtr, ObjFactoryType::AXIS_TRANSFORMATION);

  // create a trafo with expected hints
  auto hintTrafo = new MockJointTrafoWithHints();
  hintTrafo->setCapabilities(capa);
  hintTrafo->m_name = "MockJointTrafoWithHints";
  std::unique_ptr<IAmCreatable> hintTrafoPtr(hintTrafo);
  objFactory->registerObj(hintTrafoPtr, ObjFactoryType::AXIS_TRANSFORMATION);

  auto trafo = new test::MockJointTrafo();
  trafo->m_trafoType = static_cast<joint_trafo::JntTrafoType>(100);
  trafo->m_name = "InvalidPOW";
  std::unique_ptr<IAmCreatable> trafoCnt {trafo};
  objFactory->registerObj(trafoCnt, ObjFactoryType::AXIS_TRANSFORMATION);

  motion::jobs::ExtDepMgr::getInstance()->setObjFactory(objFactory.get());

  res |= testRegisterFails(false);
  res |= testRegisterFails(true);
  res |= testFails();
  res |= simpleTest();
  res |= trafoTest();
  res |= axisOriTrafoTest();
  res |= dummyOriTrafoTest();
  res |= fallbackTrafoTest();
  res |= cartesianSimpleTrafoTest();
  res |= axisCheckTest();
  res |= hintsGetPassedToTrafoTest();
  res |= hintCalculationHandlesJumpsTest();
  res |= hintCalculationHandlesUnnecessaryHintsTest();
  res |= hintsGetCalculatedAndPassedTest();

  motion::jobs::ExtDepMgr::getInstance()->setObjFactory(nullptr);
  objFactory.reset();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>");

  return res;
}

HRESULT TestJobObjMCS::testRegisterFails(bool isEternal)
{
  HRESULT res = S_OK;

  job::JobObjMCS jointTrafoJobObj;
  job::JobList jobList;
  test::MockDia dia;
  motion::core::cmd::OptMCS  mcsContainer;
  mcsContainer.getRef().m_trafoName = "Scara_LinearAxisFlange";
  mcsContainer.getRef().m_isEternal = isEternal;
  RETURN_TEST_RESULT_S(jointTrafoJobObj.checkParameter(&mcsContainer, &dia), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  test::MockJobList joblist;

  if (isEternal)
  {
    log(L"\n<BLUE><b>------- eternal command option Trafo Test -------</b></BLUE>");
  }
  else
  {
    log(L"\n<BLUE><b>------- MCS Trafo Test -------</b></BLUE>");
  }

  log(L"\nTry run addJobsToJoblist() for joblist type geometry ...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"joblist should be added to geometry section.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for joblist type backward transformation ...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"joblist should be added to backward trafo section.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for joblist type forward transformation ...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"joblist should be added to forward trafo section.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for joblist type preparation ...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"joblist should be added to preparation trafo section.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for joblist type insert cmd init ...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT), L"joblist should be added to geometry section.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for joblist type backward transformation 2 ...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2), L"joblist should be added to geometry section.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for joblist type forward transformation 2 ...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2), L"joblist should be added to geometry section.", job::JobResult::STS_OK);

  log(L"\n------- Test some error handling ---------\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jointTrafoJobObj.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jointTrafoJobObj.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    job::JobDataHandler handler;

    log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(jointTrafoJobObj.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    IObjPtr iObj;
    RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &iObj), L"\nCan't register output IObjPtr");
    motion::core::KinematicsPos kinPos;
    RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &kinPos), L"\nCan't register output KinematicsPos");
    JointTrafoCapabilities jtCapa;
    RETURN_TEST_FAILED(JointTrafoCapabilities::registerPublishMutable(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", jtCapa), L"\nCan't register output JointTrafoCapabilities");
    motion::core::ObjKinData kinData;
    RETURN_TEST_FAILED(ObjKinData::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &kinData), L"\nCan't register output ObjKinData");
    motion::core::KinStartPos startPosACS;
    RETURN_TEST_FAILED(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &startPosACS), L"\nCan't register output KinStartPos");
    motion::core::ObjKinCfg kinCfg;
    RETURN_TEST_FAILED(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &kinCfg), L"\nCan't register output ObjKinCfg");
    motion::core::ICmdPtr cmdPtr;
    RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr");
    IGeometryReadPtr geoIF;
    RETURN_TEST_FAILED(IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &geoIF), L"\nCan't register output GeoIF");
    motion::core::OriMode1DJD oriMode1D;
    RETURN_TEST_FAILED(motion::core::OriMode1DJD::registerPublish(&handler, &job::SectionNameList::g_checkGeo, "TestJobObjMCS (not really written)", &oriMode1D), L"\nCan't register output OriMode1D");
    motion::core::KinPoseCapACSJD kinPoseCapACS;
    RETURN_TEST_FAILED(motion::core::KinPoseCapACSJD::registerPublish(&handler, &job::SectionNameList::g_initPrep, "TestJobObjMCS::trafoTest()", &kinPoseCapACS), L"\nCan't register output kinPoseCapACS");

    log(L"\nTry run registerInputs() with only some outputs defined (should return STS_OK)...");
    LOG_TEST_RESULT(jointTrafoJobObj.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK); // register some JD that is needed for registerInputs
    LOG_TEST_RESULT(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  // register outputs test cases
  {
    job::JobDataHandler handler;
    KinematicsPos pos;
    RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryACSTrafo, "TestJobObjMCS (not really written)", &pos), L"\nCan't register output KinematicsPos");
    log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
    LOG_TEST_RESULT(jointTrafoJobObj.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);
  }

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjMCS::testFails()
{
  log(L"\n\n<u>Fail test:</u>");
  job::JobObjMCS jointTrafoJobObj;

  test::MockDia dia;
  motion::core::cmd::OptMCS mcsContainer;
  mcsContainer.getRef().m_trafoName = "InvalidPOW";
  LOG_TEST_RESULT(jointTrafoJobObj.checkParameter(&mcsContainer, &dia), L"\nUnexpected result!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(dia.getMainDiagCode(), L"\nUnexpected main diagnosis!", MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS);
  LOG_TEST_RESULT(dia.getDetailedDiagCode(), L"\nUnexpected detail diagnosis!", DETAILED_DIAG_MCS_INVALID_POW);

  return S_OK;
}

HRESULT TestJobObjMCS::simpleTest()
{
  log(L"\n\n<u>Simple test:</u>");

  job::JobObjMCS jointTrafoJobObj;

  log(L"\nTry run setJobData() with nullptr should always return ERR_INVALID_PARAMETER...");
  RETURN_TEST_RESULT(jointTrafoJobObj.setJobData(nullptr), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTry run createNew()...");
  auto dummy = jointTrafoJobObj.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = jointTrafoJobObj.getID();
  if (strcmp(id, "motion::core::job::JobObjMCS") != 0)
  {
    error(L"getID() returned wrong ID for JobObjMCS, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = jointTrafoJobObj.getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  test::MockDia dia;
  motion::core::cmd::OptMCS  mcsContainer;
  mcsContainer.getRef().m_trafoName = "die trafo gibt es gar nicht";
  log(L"\nTry run checkParameter() without anything ...");
  RETURN_TEST_RESULT(jointTrafoJobObj.checkParameter(nullptr, nullptr), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER);
  log(L"\nTry run checkParameter() with invalid joint transformation name ...");
  RETURN_TEST_RESULT(jointTrafoJobObj.checkParameter(&mcsContainer, &dia), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTry run checkParameter() with everything is good ...");
  mcsContainer.getRef().m_trafoName = "Scara_LinearAxisFlange";
  RETURN_TEST_RESULT(jointTrafoJobObj.checkParameter(&mcsContainer, &dia), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nSet job data and read it back...");
  LOG_TEST_RESULT(jointTrafoJobObj.setJobData(&mcsContainer), L"Command should return STS_OK.", job::JobResult::STS_OK);
  auto container = jointTrafoJobObj.getJobData();
  auto jobData = motion::core::cmd::OptMCS::safeCast(container);
  LOG_TEST_RESULT_SET_PTR(jobData, L"Pointer must be valid!");
  LOG_TEST_RESULT_STRING(jobData->get().m_trafoName, L"Commanded value should be \'Scara_LinearAxisFlange\'", "Scara_LinearAxisFlange");

  log(L"\nSet job data with an empty trafo name...");
  mcsContainer.getRef().m_trafoName = "";
  LOG_TEST_RESULT(jointTrafoJobObj.setJobData(&mcsContainer), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER);

  return S_OK;
}

HRESULT TestJobObjMCS::trafoTest()
{
  log(L"\n\n<u>Simple trafo test:</u>");
  HRESULT res = S_OK;

  const double R1_AXIS_OFFSET = 110;
  const double Z_AXIS_OFFSET = -100;
  const double Z_PCS_POS = 0.15;
  const double Z_REF_Z = 0.0;
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"R1_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"R2_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Z_Axis", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"ROri_Axis", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  test::MockKinObject kinObj;
  kinObj.m_master.setSlaveData(slaveData);
  IObjPtr iObj {&kinObj};
  job::JobObjMCS jointTrafoJobObj;
  KinStartPos startPosContainer {};
  cmd::CmdTargetKinPose targetPoseContainer {};
  ObjKinData kinDataContainer(kinObj.getData());
  ObjKinCfg kinCfgContainer(kinObj.getKinCfg());
  motion::core::cmd::OptMCS  mcsContainer;
  job::JobDataHandler handler;
  job::JobList prepareJobList;
  mcsContainer.getRef().m_trafoName = "Scara_LinearAxisFlange";
  const joint_trafo::CfgParamGroup PARAM {{"l1", 0.2}, {"l2", 0.1}};
  const joint_trafo::CfgParams ALL_PARAMS {{"geometry", PARAM}};
  const std::map<std::string, std::uint32_t> AXS_ASSIGN {{"Rot1", 0}, {"Rot2", 1}, {"Lin1", 2}, {"Rot3", 3}};
  joint_trafo::ParamValues param {ALL_PARAMS, AXS_ASSIGN};
  mcsContainer.getRef().m_parameters = &param;
  mcsContainer.getRef().m_axsOffset["R1_Axis"] = R1_AXIS_OFFSET;
  mcsContainer.getRef().m_axsOffset["Z_Axis"] = Z_AXIS_OFFSET;
  mcsContainer.getRef().m_setName = "MyMCSSet";
  motion::core::cmd::KinPose basePos;
  basePos.m_pose.m_pos = {0.2, 0.1, Z_PCS_POS};
  basePos.m_pose.m_ori = {cos(42.5 * motion::core::math::DEG_TO_RAD), 0, 0, sin(42.5 * motion::core::math::DEG_TO_RAD)};
  const std::vector<double> EXPECTED_ACS_POS {0.0 + R1_AXIS_OFFSET, 90, (Z_PCS_POS + Z_REF_Z + Z_AXIS_OFFSET) * -1.0};
  KinematicsPos input(basePos);
  KinematicsPos work(basePos);
  JointTrafoCapabilities jtCapa;
  motion::core::ICmdPtr cmdPtr;
  test::MockCmdKin mockCmdKin {};
  cmdPtr.set(static_cast<motion::core::cmd::ICmd*>(&mockCmdKin));
  IGeometryReadPtr geoIF;
  test::MockGeometryRead mockGeoRead {};
  mockGeoRead.setKinPoseInfo({.m_oriCap = motion::core::cmd::OriCap::ORI_1D_Z});
  geoIF.set(static_cast<motion::core::job::IGeometryRead*>(&mockGeoRead));

  motion::core::OriMode1DJD oriMode1D {};
  motion::core::KinCapabilities kinCapa {};
  motion::core::KinPoseCapACSJD kinPoseCapACS {{cmd::PosCap::NO_POS, cmd::OriCap::NO_ORI, {cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::ROT_AXIS, }}};

  RETURN_TEST_RESULT_S(jointTrafoJobObj.checkParameter(&mcsContainer, kinObj.getDiagnosis()), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &iObj), L"\nCan't register output IObjPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &work), L"\nCan't register output KinematicsPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &startPosContainer), L"\nCan't register output KinStartPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(cmd::CmdTargetKinPose::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS::trafoTest()", &targetPoseContainer), L"\nCan't register output CmdKinPose", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinData::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinDataContainer), L"\nCan't register output ObjKinData", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinCfgContainer), L"\nCan't register output ObjKinCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(JointTrafoCapabilities::registerPublishMutable(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", jtCapa), L"\nCan't register output JointTrafoCapabilities", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &geoIF), L"\nCan't register output GeoIF", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::OriMode1DJD::registerPublish(&handler, &job::SectionNameList::g_checkGeo, "TestJobObjMCS (not really written)", &oriMode1D), L"\nCan't register output OriMode1D", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::KinCapabilities::registerPublish(&handler, &job::SectionNameList::g_getAbsEndPos, "TestJobObjMCS::trafoTest()", &kinCapa), L"\nCan't register output KinCapabilities", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapACSJD::registerPublish(&handler, &job::SectionNameList::g_initPrep, "TestJobObjMCS::trafoTest()", &kinPoseCapACS), L"\nCan't register output kinPoseCapACS", job::JobResult::STS_OK);

  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.addJobsToJoblist(&prepareJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"jobs should be added to preparation job list.", job::JobResult::STS_OK);

  log(L"\nCreate a joint trafo instance and put it into the KinData by executing the preparation job list ..");
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);

  {
    log(L"\nCheck MCS and WCS kinPoseCaps..");
    const motion::core::KinPoseCapWCSJD* kinPoseCapWCS {};
    const motion::core::KinPoseCapMCSJD* kinPoseCapMCS {};
    LOG_TEST_RESULT(KinPoseCapWCSJD::registerRead(&handler, &job::SectionNameList::g_initJointTrafo, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoBase::registerInputs()", kinPoseCapWCS), L"\nCan't register input kinPoseCapWCS", job::JobResult::STS_OK);
    LOG_TEST_RESULT(KinPoseCapMCSJD::registerRead(&handler, &job::SectionNameList::g_initJointTrafo, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjGeoBase::registerInputs()", kinPoseCapMCS), L"\nCan't register input kinPoseCapWCS", job::JobResult::STS_OK);
    LOG_TEST_RESULT(kinPoseCapWCS->get().m_posCap, L"\nWrong PosCap for WCS.", cmd::PosCap::POS_3D);
    LOG_TEST_RESULT(kinPoseCapWCS->get().m_oriCap, L"\nWrong OriCap for WCS.", cmd::OriCap::ORI_1D_Z);
    LOG_TEST_RESULT(kinPoseCapMCS->get().m_posCap, L"\nWrong PosCap for MCS.", cmd::PosCap::POS_3D);
    LOG_TEST_RESULT(kinPoseCapMCS->get().m_oriCap, L"\nWrong OriCap for MCS.", cmd::OriCap::ORI_1D_Z);
    cmd::AxisInfo axsCapExp[MAX_AXES_PER_KIN] {cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::ROT_AXIS, };
    for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
    {
      LOG_TEST_RESULT(kinPoseCapWCS->get().m_axsCap[i], L"\nWrong AxsCap for WCS.", axsCapExp[i]);
      LOG_TEST_RESULT(kinPoseCapMCS->get().m_axsCap[i], L"\nWrong AxsCap for MCS.", axsCapExp[i]);
    }
  }

  log(L"\nCheck the data in KinData..");
  LOG_TEST_RESULT_STRING(kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0]->getID(), L"\nUnexpected name of joint transformation found!", mcsContainer.get().m_trafoName);
  LOG_TEST_RESULT(kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0].use_count(), L"\nUnexpected exactly 2 references of the joint transformation (one in the job object, one in the kinData)!", 2);

  log(L"\nNow run the preparation job list again (simulating another command accessing the same)..");
  prepareJobList.resetJobListExecution();
  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK); // reset the job data to reset some internal data
  jointTrafoJobObj.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);
  LOG_TEST_RESULT_STRING(kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0]->getID(), L"\nUnexpected name of joint transformation found!", mcsContainer.get().m_trafoName);
  LOG_TEST_RESULT(kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0].use_count(), L"\nUnexpected exactly 2 references of the joint transformation (one in the job object, one in the kinData)!", 2);

  log(L"\nNow simulate some assigned axes and run the joblist again (simulating another command accessing the same)..");
  test::MockAxsCfg axsLin;
  test::MockAxsCfg axsRot;
  axsRot.setAxisType(cfg::AxsType::ROTATIONAL);
  KinAxsCfg kinAxsCfg;
  kinAxsCfg.getRef().m_axsCfg[0] = &axsRot;   // axis Rot1
  kinAxsCfg.getRef().m_axsCfg[1] = &axsRot;   // axis Rot2
  kinAxsCfg.getRef().m_axsCfg[2] = &axsLin;   // axis Lin1
  kinAxsCfg.getRef().m_axsCfg[3] = &axsRot;   // axis Rot3
  RETURN_TEST_RESULT_S(KinAxsCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinAxsCfg), L"\nCan't register output KinAxsCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  prepareJobList.resetJobListExecution();
  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK); // reset the job data to reset some internal data
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);


  log(L"\nSet base position..");
  // create context for forward and backward trafo
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;

  log(L"\nTry run a backward transformation job list...");
  job::JobListReentrant bwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&bwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"jobs should be added to backward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  log(L"\nCheck the calculated ACS position...");
  LOG_TEST_RESULT_FLT_ARRY(work.get().m_axes, L"\nUnexpected ACS position!", EXPECTED_ACS_POS.data(), EXPECTED_ACS_POS.size(), STD_EPS);
  KinematicsPos saveACS(work);   // we will use this in the test case of the geometry job list

  log(L"\nTry run a forward transformation job list with the result of the backward trafo...");
  input = work;
  job::JobListReentrant fwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&fwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"jobs should be added to forward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(fwdTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < 3; ++i)
  {
    LOG_TEST_RESULT_FLT(work.get().m_pose.m_pos[i], L"\nUnexpected result found!", basePos.m_pose.m_pos[i], 1E-5);
  }
  LOG_TEST_RESULT(work.get().m_pose.m_ori.isApprox(basePos.m_pose.m_ori, 1E-5), L"\nUnexpected result found!", true);

  log(L"\nTry run a geometry list with the result of the backward trafo...");
  job::JobList geoList;
  const KinematicsPos* geoJobListResult {};
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&geoList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"jobs should be added to geometry job list.", job::JobResult::STS_OK);
  RETURN_TEST_FAILED(KinematicsPos::readWhenAvailable(&handler, &job::SectionNameList::g_geometryOutput, job::SectionMatchMode::MATCH_SECTION_BEFORE, geoJobListResult), L"\nCan't register to output of geometry job list");
  LOG_TEST_RESULT(geoList.runAllJobs(), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    LOG_TEST_RESULT_FLT(geoJobListResult->get().m_axes[i], L"\nUnexpected result found!", saveACS.get().m_axes[i], 1E-5);
  }

  log(L"\nTry run backward and forward transformation job list with an invalid context...");
  InterpolatedLength dummy;
  context.m_work = &dummy;
  bwdTrafo.resetJobListExecution();
  fwdTrafo.resetJobListExecution();
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExpected error from running job list!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(fwdTrafo.runAllJobs(context), L"\nExpected error from running job list!", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTry run getAdditionalJointPoses() with the selected scara trafo...");
  motion::core::cmd::KinPose kinPose;
  kinPose.m_axes[0] = 1.0;
  kinPose.m_axes[1] = 2.0;
  kinPose.m_axes[2] = 3.0;
  std::unique_ptr<::motion::core::cmd::PoseT[]> joints;
  LOG_TEST_RESULT(jointTrafoJobObj.getAdditionalJointPoses(kinPose, joints), L"\nExpected success!", motion::core::joint_trafo::JntTrafoResult::STS_OK);

  {
    // check bwdTrafoWCS and fwdTrafoWCS
    motion::core::cmd::KinPose basePosWcs;
    basePosWcs.m_pose.m_pos = {0.2, 0.1, Z_PCS_POS};
    basePosWcs.m_pose.m_ori = {cos(42.5 * motion::core::math::DEG_TO_RAD), 0, 0, sin(42.5 * motion::core::math::DEG_TO_RAD)};
    const std::vector<double> EXPECTED_MCS_POS {0.2, 0.1, Z_PCS_POS};
    KinematicsPos inputWcs(basePosWcs);
    KinematicsPos workWcs(basePosWcs);
    AddDataForTrafoJobListJD addData(job::AdditionalDataForTrafoJobList {USE_ACTIVE_CAPABILITY}); // use given active capability

    // write inputs
    kinCapa.getRef().m_posCap = cmd::PosCap::POS_3D;
    kinCapa.getRef().m_oriCap = cmd::OriCap::NO_ORI;

    log(L"\nSet base position..");
    // create context for forward and backward trafo wcs
    job::JobListContext contextWcs;
    contextWcs.m_input = &inputWcs;
    contextWcs.m_work = &workWcs;
    contextWcs.m_addData = &addData;

    log(L"\nTry run a backward transformation 2 job list...");
    job::JobListReentrant bwdTrafoWCS;
    LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&bwdTrafoWCS, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2), L"jobs should be added to backward trafo 2 section.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(bwdTrafoWCS.runAllJobs(contextWcs), L"\nExpected success from running job list!", job::JobResult::STS_OK);
    log(L"\nCheck the calculated MCS position...");
    LOG_TEST_RESULT_FLT_ARRY(workWcs.get().m_pose.m_pos, L"\nUnexpected MCS position!", EXPECTED_MCS_POS.data(), EXPECTED_MCS_POS.size(), STD_EPS);
    LOG_TEST_RESULT(workWcs.get().m_pose.m_ori.isApprox(basePosWcs.m_pose.m_ori, 1E-5), L"\nUnexpected result found!", true);
    KinematicsPos saveMCS(workWcs);   // we will use this in the test case of the geometry job list

    log(L"\nTry run a forward transformation 2 job list with the result of the backward trafo...");
    inputWcs = workWcs;
    job::JobListReentrant fwdTrafoWCS;
    LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&fwdTrafoWCS, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2), L"jobs should be added to forward trafo 2 section.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(fwdTrafoWCS.runAllJobs(contextWcs), L"\nExpected success from running job list!", job::JobResult::STS_OK);
    for (std::uint32_t i = 0; i < 3; ++i)
    {
      LOG_TEST_RESULT_FLT(workWcs.get().m_pose.m_pos[i], L"\nUnexpected result found!", basePosWcs.m_pose.m_pos[i], 1E-5);
    }
    LOG_TEST_RESULT(workWcs.get().m_pose.m_ori.isApprox(basePosWcs.m_pose.m_ori, 1E-5), L"\nUnexpected result found!", true);

    log(L"\nTry run backward and forward transformation job list with an invalid context...");
    InterpolatedLength dummyWCS;
    contextWcs.m_work = &dummyWCS;
    bwdTrafoWCS.resetJobListExecution();
    fwdTrafoWCS.resetJobListExecution();
    LOG_TEST_RESULT(bwdTrafoWCS.runAllJobs(contextWcs), L"\nExpected error from running job list!", job::JobResult::ERR_INVALID_PARAMETER);
    LOG_TEST_RESULT(fwdTrafoWCS.runAllJobs(contextWcs), L"\nExpected error from running job list!", job::JobResult::ERR_INVALID_PARAMETER);
  }

  // check one return value from the scara trafo
  double checkPos[3] {0.1, 0.0, 97.0};
  double resultPos[3] {joints.get()[2].m_pos.x(), joints.get()[2].m_pos.y(), joints.get()[2].m_pos.z()};
  LOG_TEST_RESULT_FLT_ARRY(checkPos, L"got wrong resulting position!", resultPos, 3, STD_EPS);

  log(L"\nTry run getPointOfWorkIndex()...");
  LOG_TEST_RESULT_FLT(jointTrafoJobObj.getPointOfWorkIndex(), L"Wrong point of work index!", 0, 0.0);

  log(L"\nTry run getAllJointTrafoCapabilities()...");
  ::motion::core::joint_trafo::AllCapabilities allCapa;
  jointTrafoJobObj.getAllJointTrafoCapabilities(allCapa);
  LOG_TEST_RESULT_FLT(allCapa.size(), L"unexpected size of trafo capabilities!", 7, 0.0);

  log(L"\nRead job string...");
  LOG_TEST_RESULT_STRING(jointTrafoJobObj.getJobString(), L"\nUnexpected JobString!", "setMCS(MyMCSSet)");

  log(L"\nRead meta info...");
  LOG_TEST_RESULT(jointTrafoJobObj.getCmdOptMetaInfo(), L"\nUnexpected meta info!", job::OptMetaInfo::OPT_PERM_AVERAGE);

  // code coverage
  log(L"\nTry run from() function...");
  motion::core::job::IJobObjMCS* dummyJobObj = job::JobObjMCS::from(&jointTrafoJobObj);
  LOG_TEST_RESULT(dummyJobObj->getAllJointTrafoCapabilities(allCapa), L"Expected success!", motion::core::job::JobResult::STS_OK);

  log(L"\nTry run getAllJointTrafoCapabilities() & getAdditionalJointPoses() with job object without a trafo...");
  motion::core::job::JobObjMCS emptyJobObjMCS;
  LOG_TEST_RESULT(emptyJobObjMCS.getAllJointTrafoCapabilities(allCapa), L"No trafo defined. Expected error!", motion::core::job::JobResult::ERR_DATA_NOT_EXIST);
  LOG_TEST_RESULT(emptyJobObjMCS.getAdditionalJointPoses(kinPose, joints), L"No trafo defined. Expected error!", motion::core::joint_trafo::JntTrafoResult::ERR_NOK);

  return res;
}

HRESULT TestJobObjMCS::axisOriTrafoTest()
{
  log(L"\n\n<u>Simple test for axis based orientation trafo:</u>");
  HRESULT res = S_OK;

  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"X_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Y_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Z_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Ori_Axis1", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Ori_Axis2", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Ori_Axis3", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  test::MockKinObject kinObj;
  kinObj.m_master.setSlaveData(slaveData);
  IObjPtr iObj {&kinObj};
  job::JobObjMCS jointTrafoJobObj;
  KinStartPos startPosContainer {};
  cmd::CmdTargetKinPose targetPoseContainer {};
  ObjKinData kinDataContainer(kinObj.getData());
  ObjKinCfg kinCfgContainer(kinObj.getKinCfg());
  motion::core::cmd::OptMCS  mcsContainer;
  job::JobDataHandler handler;
  job::JobList prepareJobList;


  mcsContainer.getRef().m_trafoName = "AxisOriTrafo";

  const joint_trafo::CfgParamGroup PARAM {{"l1", 0.2}, {"l2", 0.1}};
  const joint_trafo::CfgParams ALL_PARAMS {{"geometry", PARAM}};
  const std::map<std::string, std::uint32_t> AXS_ASSIGN {{"Lin1", 0}, {"Lin2", 1}, {"Lin3", 2}, {"Rot1", 3}, {"Rot2", 4}, {"Rot3", 5}};
  joint_trafo::ParamValues param {ALL_PARAMS, AXS_ASSIGN};
  mcsContainer.getRef().m_parameters = &param;

  mcsContainer.getRef().m_setName = "MyMCSSet";
  motion::core::cmd::KinPose basePos;
  basePos.m_pose.m_pos = {0.1, 0.2, 0.3};
  basePos.m_pose.m_ori = {cos(45 * motion::core::math::DEG_TO_RAD), 0, 0, sin(45 * motion::core::math::DEG_TO_RAD)};
  motion::core::cmd::KinPose finalPos;
  finalPos.m_pose.m_pos = {100.1, 0.0, 6.9666666};
  finalPos.m_pose.m_ori = {1, 0, 0, 0};
  double finalGeoPos[MAX_AXES_PER_KIN] = {300.2, -30.9, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  const std::vector<double> EXPECTED_ACS_POS {100.2, -10.9, -4.0, 0.0, 0.0, 0.0};
  KinematicsPos input(basePos);
  KinematicsPos work(basePos);
  JointTrafoCapabilities jtCapa;
  motion::core::ICmdPtr cmdPtr;
  IGeometryReadPtr geoIF;
  test::MockGeometryRead mockGeoRead {};
  geoIF.set(static_cast<motion::core::job::IGeometryRead*>(&mockGeoRead));
  motion::core::OriMode1DJD oriMode1D {};
  motion::core::KinPoseCapACSJD kinPoseCapACS {};
  motion::core::KinPoseCapMCSJD kinPoseCapMCS {};
  motion::core::KinPoseCapWCSJD kinPoseCapWCS {};
  motion::core::ForbidWCSCommandingJD forbidWCSCmd {};

  RETURN_TEST_RESULT_S(jointTrafoJobObj.checkParameter(&mcsContainer, kinObj.getDiagnosis()), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &iObj), L"\nCan't register output IObjPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &work), L"\nCan't register output KinematicsPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &startPosContainer), L"\nCan't register output KinStartPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(cmd::CmdTargetKinPose::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS::trafoTest()", &targetPoseContainer), L"\nCan't register output CmdKinPose", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinData::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinDataContainer), L"\nCan't register output ObjKinData", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinCfgContainer), L"\nCan't register output ObjKinCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(JointTrafoCapabilities::registerPublishMutable(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", jtCapa), L"\nCan't register output JointTrafoCapabilities", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &geoIF), L"\nCan't register output GeoIF", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::OriMode1DJD::registerPublish(&handler, &job::SectionNameList::g_checkGeo, "TestJobObjMCS (not really written)", &oriMode1D), L"\nCan't register output OriMode1D", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapACSJD::registerPublish(&handler, &job::SectionNameList::g_initPrep, "TestJobObjMCS (not really written)", &kinPoseCapACS), L"\nCan't register output kinPoseCapACS", job::JobResult::STS_OK);
  // do register some JD from BASE POW:
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapMCSJD::registerPublishMutable(&handler, &job::SectionNameList::g_initJointTrafo, "Can't set KinPoseCapMCSJD", kinPoseCapMCS), L"\nCan't register output KinPoseCapMCSJD", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapWCSJD::registerPublishMutable(&handler, &job::SectionNameList::g_initJointTrafo, "Can't set KinPoseCapWCSJD", kinPoseCapWCS), L"\nCan't register output KinPoseCapWCSJD", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::ForbidWCSCommandingJD::registerPublishMutable(&handler, &job::SectionNameList::g_initJointTrafo, "Can't set ForbidWCSCommandingJD", forbidWCSCmd), L"\nCan't register output ForbidWCSCommandingJD", job::JobResult::STS_OK);

  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  RETURN_TEST_RESULT_S(jointTrafoJobObj.addJobsToJoblist(&prepareJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"jobs should be added to preparation job list.", job::JobResult::STS_OK);

  log(L"\nCreate a joint trafo instance and put it into the KinData by executing the preparation job list ..");
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);

  log(L"\nNow simulate some assigned axes and run the joblist again (simulating another command accessing the same)..");
  test::MockAxsCfg axsLin;
  test::MockAxsCfg axsRot;
  axsRot.setAxisType(cfg::AxsType::ROTATIONAL);
  KinAxsCfg kinAxsCfg;
  kinAxsCfg.getRef().m_axsCfg[0] = &axsRot;   // axis Lin1
  kinAxsCfg.getRef().m_axsCfg[1] = &axsRot;   // axis Lin2
  kinAxsCfg.getRef().m_axsCfg[2] = &axsLin;   // axis Lin3
  kinAxsCfg.getRef().m_axsCfg[3] = &axsRot;   // axis Rot1
  kinAxsCfg.getRef().m_axsCfg[4] = &axsLin;   // axis Rot2
  kinAxsCfg.getRef().m_axsCfg[5] = &axsRot;   // axis Rot3
  RETURN_TEST_RESULT_S(KinAxsCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinAxsCfg), L"\nCan't register output KinAxsCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  prepareJobList.resetJobListExecution();
  kinPoseCapMCS.set({}); // reset JD that was written from runAllJobs before.
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);

  log(L"\nSet base position..");
  // create context for forward and backward trafo
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;

  log(L"\nTry run a backward transformation job list...");
  job::JobListReentrant bwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&bwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"jobs should be added to backward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExprected success from running job list!", job::JobResult::STS_OK);
  log(L"\nCheck the calculated ACS position...");
  LOG_TEST_RESULT_FLT_ARRY(work.get().m_axes, L"\nUnexpected ACS position!", EXPECTED_ACS_POS.data(), EXPECTED_ACS_POS.size(), STD_EPS);
  basePos.m_pose.m_pos = {0.1, 0.2, 0.3};
  basePos.m_pose.m_ori = {cos(45 * motion::core::math::DEG_TO_RAD), 0, 0, sin(45 * motion::core::math::DEG_TO_RAD)};
  log(L"\nTry run a forward transformation job list with the result of the backward trafo...");
  input = work;
  job::JobListReentrant fwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&fwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"jobs should be added to forward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(fwdTrafo.runAllJobs(context), L"\nExprected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < 3; ++i)
  {
    LOG_TEST_RESULT_FLT(work.get().m_pose.m_pos[i], L"\nUnexpected result found!", finalPos.m_pose.m_pos[i], 1E-5);
  }
  LOG_TEST_RESULT(work.get().m_pose.m_ori.isApprox(finalPos.m_pose.m_ori, 1E-5), L"\nUnexpected result found!", true);

  log(L"\nTry run a geometry list with the result of the backward trafo...");
  job::JobList geoList;
  const KinematicsPos* geoJobListResult {};
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&geoList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"jobs should be added to geometry job list.", job::JobResult::STS_OK);
  RETURN_TEST_FAILED(KinematicsPos::readWhenAvailable(&handler, &job::SectionNameList::g_geometryOutput, job::SectionMatchMode::MATCH_SECTION_BEFORE, geoJobListResult), L"\nCan't register to output of geometry job list");
  LOG_TEST_RESULT(geoList.runAllJobs(), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    LOG_TEST_RESULT_FLT(geoJobListResult->get().m_axes[i], L"\nUnexpected result found!", finalGeoPos[i], 1E-5);
  }

  return res;
}

HRESULT TestJobObjMCS::dummyOriTrafoTest()
{
  log(L"\n\n<u>Simple test for a dummy orientation trafo:</u>");
  HRESULT res = S_OK;

  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"X_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Y_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Z_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Ori_Axis1", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Ori_Axis2", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Ori_Axis3", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  test::MockKinObject kinObj;
  kinObj.m_master.setSlaveData(slaveData);
  IObjPtr iObj {&kinObj};
  job::JobObjMCS jointTrafoJobObj;
  KinStartPos startPosContainer {};
  cmd::CmdTargetKinPose targetPoseContainer {};
  ObjKinData kinDataContainer(kinObj.getData());
  ObjKinCfg kinCfgContainer(kinObj.getKinCfg());
  motion::core::cmd::OptMCS  mcsContainer;
  job::JobDataHandler handler;
  job::JobList prepareJobList;


  mcsContainer.getRef().m_trafoName = "DummyOriTrafo";

  const joint_trafo::CfgParamGroup PARAM {{"l1", 0.2}, {"l2", 0.1}};
  const joint_trafo::CfgParams ALL_PARAMS {{"geometry", PARAM}};
  const std::map<std::string, std::uint32_t> AXS_ASSIGN {{"Lin1", 0}, {"Lin2", 1}, {"Lin3", 2}, {"Rot1", 3}, {"Rot2", 4}, {"Rot3", 5}};
  joint_trafo::ParamValues param {ALL_PARAMS, AXS_ASSIGN};
  mcsContainer.getRef().m_parameters = &param;

  mcsContainer.getRef().m_setName = "MyMCSSet";
  motion::core::cmd::KinPose basePos;
  basePos.m_pose.m_pos = {0.1, 0.2, 0.3};
  basePos.m_pose.m_ori = {cos(45 * motion::core::math::DEG_TO_RAD), 0, 0, sin(45 * motion::core::math::DEG_TO_RAD)};
  motion::core::cmd::KinPose finalPos;
  finalPos.m_pose.m_pos = {100.1, 0.0, 6.9666666};
  finalPos.m_pose.m_ori = {cos(45 * motion::core::math::DEG_TO_RAD), 0, 0, sin(45 * motion::core::math::DEG_TO_RAD)};
  double finalGeoPos[MAX_AXES_PER_KIN] = {300.2, -30.9, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  const std::vector<double> EXPECTED_ACS_POS {100.2, -10.9, -4.0, 0.0, 0.0, 0.0};
  KinematicsPos input(basePos);
  KinematicsPos work(basePos);
  JointTrafoCapabilities jtCapa;
  motion::core::ICmdPtr cmdPtr;
  IGeometryReadPtr geoIF;
  test::MockGeometryRead mockGeoRead {};
  geoIF.set(static_cast<motion::core::job::IGeometryRead*>(&mockGeoRead));
  motion::core::OriMode1DJD oriMode1D {};
  motion::core::KinPoseCapACSJD kinPoseCapACS {};
  motion::core::KinPoseCapMCSJD kinPoseCapMCS {};
  motion::core::KinPoseCapWCSJD kinPoseCapWCS {};
  motion::core::ForbidWCSCommandingJD forbidWCSCmd {};

  RETURN_TEST_RESULT_S(jointTrafoJobObj.checkParameter(&mcsContainer, kinObj.getDiagnosis()), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &iObj), L"\nCan't register output IObjPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &work), L"\nCan't register output KinematicsPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &startPosContainer), L"\nCan't register output KinStartPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(cmd::CmdTargetKinPose::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS::trafoTest()", &targetPoseContainer), L"\nCan't register output CmdKinPose", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinData::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinDataContainer), L"\nCan't register output ObjKinData", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinCfgContainer), L"\nCan't register output ObjKinCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(JointTrafoCapabilities::registerPublishMutable(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", jtCapa), L"\nCan't register output JointTrafoCapabilities", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &geoIF), L"\nCan't register output GeoIF", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapACSJD::registerPublish(&handler, &job::SectionNameList::g_initPrep, "TestJobObjMCS (not really written)", &kinPoseCapACS), L"\nCan't register output kinPoseCapACS", job::JobResult::STS_OK);
  // do register some JD from BASE POW:
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapMCSJD::registerPublishMutable(&handler, &job::SectionNameList::g_initJointTrafo, "Can't set KinPoseCapMCSJD", kinPoseCapMCS), L"\nCan't register output KinPoseCapMCSJD", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapWCSJD::registerPublishMutable(&handler, &job::SectionNameList::g_initJointTrafo, "Can't set KinPoseCapWCSJD", kinPoseCapWCS), L"\nCan't register output KinPoseCapWCSJD", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::ForbidWCSCommandingJD::registerPublishMutable(&handler, &job::SectionNameList::g_initJointTrafo, "Can't set ForbidWCSCommandingJD", forbidWCSCmd), L"\nCan't register output ForbidWCSCommandingJD", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::OriMode1DJD::registerPublish(&handler, &job::SectionNameList::g_checkGeo, "TestJobObjMCS (not really written)", &oriMode1D), L"\nCan't register output OriMode1D", job::JobResult::STS_OK);

  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  RETURN_TEST_RESULT_S(jointTrafoJobObj.addJobsToJoblist(&prepareJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"jobs should be added to preparation job list.", job::JobResult::STS_OK);

  log(L"\nCreate a joint trafo instance and put it into the KinData by executing the preparation job list ..");
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);

  log(L"\nNow simulate some assigned axes and run the joblist again (simulating another command accessing the same)..");
  test::MockAxsCfg axsLin;
  test::MockAxsCfg axsRot;
  axsRot.setAxisType(cfg::AxsType::ROTATIONAL);
  KinAxsCfg kinAxsCfg;
  kinAxsCfg.getRef().m_axsCfg[0] = &axsRot;   // axis Lin1
  kinAxsCfg.getRef().m_axsCfg[1] = &axsRot;   // axis Lin2
  kinAxsCfg.getRef().m_axsCfg[2] = &axsLin;   // axis Lin3
  kinAxsCfg.getRef().m_axsCfg[3] = &axsRot;   // axis Rot1
  kinAxsCfg.getRef().m_axsCfg[4] = &axsLin;   // axis Rot2
  kinAxsCfg.getRef().m_axsCfg[5] = &axsRot;   // axis Rot3
  RETURN_TEST_RESULT_S(KinAxsCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinAxsCfg), L"\nCan't register output KinAxsCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  prepareJobList.resetJobListExecution();
  kinPoseCapMCS.set({}); // reset JD that was written from runAllJobs before.
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);

  log(L"\nSet base position..");
  // create context for forward and backward trafo
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;

  log(L"\nTry run a backward transformation job list...");
  job::JobListReentrant bwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&bwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"jobs should be added to backward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExprected success from running job list!", job::JobResult::STS_OK);
  log(L"\nCheck the calculated ACS position...");
  LOG_TEST_RESULT_FLT_ARRY(work.get().m_axes, L"\nUnexpected ACS position!", EXPECTED_ACS_POS.data(), EXPECTED_ACS_POS.size(), STD_EPS);
  basePos.m_pose.m_pos = {0.1, 0.2, 0.3};
  basePos.m_pose.m_ori = {cos(45 * motion::core::math::DEG_TO_RAD), 0, 0, sin(45 * motion::core::math::DEG_TO_RAD)};
  log(L"\nTry run a forward transformation job list with the result of the backward trafo...");
  input = work;
  job::JobListReentrant fwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&fwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"jobs should be added to forward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(fwdTrafo.runAllJobs(context), L"\nExprected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < 3; ++i)
  {
    LOG_TEST_RESULT_FLT(work.get().m_pose.m_pos[i], L"\nUnexpected result found!", finalPos.m_pose.m_pos[i], 1E-5);
  }
  LOG_TEST_RESULT(work.get().m_pose.m_ori.isApprox(finalPos.m_pose.m_ori, 1E-5), L"\nUnexpected result found!", true);

  log(L"\nTry run a geometry list with the result of the backward trafo...");
  job::JobList geoList;
  const KinematicsPos* geoJobListResult {};
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&geoList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"jobs should be added to geometry job list.", job::JobResult::STS_OK);
  RETURN_TEST_FAILED(KinematicsPos::readWhenAvailable(&handler, &job::SectionNameList::g_geometryOutput, job::SectionMatchMode::MATCH_SECTION_BEFORE, geoJobListResult), L"\nCan't register to output of geometry job list");
  LOG_TEST_RESULT(geoList.runAllJobs(), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    LOG_TEST_RESULT_FLT(geoJobListResult->get().m_axes[i], L"\nUnexpected result found!", finalGeoPos[i], 1E-5);
  }

  return res;
}


HRESULT TestJobObjMCS::fallbackTrafoTest()
{
  log(L"\n\n<u>Fallback trafo test:</u>");
  HRESULT res = S_OK;

  const double R1_AXIS_OFFSET = 110;
  const double Z_AXIS_OFFSET = -100;
  const double Z_PCS_POS = 0.15;
  const double Z_REF_Z = 0.0;
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"R1_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"R2_Axis", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Z_Axis", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"ROri_Axis", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  test::MockKinObject kinObj;
  kinObj.m_master.setSlaveData(slaveData);
  IObjPtr iObj {&kinObj};
  job::JobObjMCS jointTrafoJobObj;
  KinStartPos startPosContainer {};
  cmd::CmdTargetKinPose targetPoseContainer {};
  ObjKinData kinDataContainer(kinObj.getData());
  ObjKinCfg kinCfgContainer(kinObj.getKinCfg());
  motion::core::cmd::OptMCS  mcsContainer;
  job::JobDataHandler handler;
  job::JobList prepareJobList;
  auto& jntTrafoData = static_cast<test::MockKinJointTrafoData&>(kinObj.getData()->getJointTrafoData());
  jntTrafoData.m_baseTrafoMCSsetName = "MyMCSSet";
  auto objFact = motion::jobs::ExtDepMgr::getInstance()->getObjFactory();
  IAmCreatable* trafoObj;
  RETURN_TEST_RESULT_S(objFact->createObj("Scara_LinearAxisFlange", ObjFactoryType::AXIS_TRANSFORMATION, trafoObj), L"\nCan't crate joint trafo!", ObjFactoryResult::STS_OK);
  jntTrafoData.m_baseTrafo.reset(static_cast<joint_trafo::IJointTrafo*>(trafoObj));
  jntTrafoData.m_mcsSetBase.m_trafoName = "Scara_LinearAxisFlange";
  const joint_trafo::CfgParamGroup PARAM {{"l1", 0.2}, {"l2", 0.1}};
  const joint_trafo::CfgParams ALL_PARAMS {{"geometry", PARAM}};
  const std::map<std::string, std::uint32_t> AXS_ASSIGN {{"Rot1", 0}, {"Rot2", 1}, {"Lin1", 2}, {"Rot3", 3}};
  joint_trafo::ParamValues param {ALL_PARAMS, AXS_ASSIGN};
  RETURN_TEST_RESULT_S(jntTrafoData.m_baseTrafo->init(param), L"\nCan't initialize joint trafo!", joint_trafo::JntTrafoResult::STS_OK);
  jntTrafoData.m_mcsSetBase.m_param = param;
  jntTrafoData.m_mcsSetBase.m_axsOffset["R1_Axis"] = R1_AXIS_OFFSET;
  jntTrafoData.m_mcsSetBase.m_axsOffset["Z_Axis"] = Z_AXIS_OFFSET;
  motion::core::cmd::KinPose basePos;
  basePos.m_pose.m_pos = {0.2, 0.1, Z_PCS_POS};
  basePos.m_pose.m_ori = {cos(42.5 * motion::core::math::DEG_TO_RAD), 0, 0, sin(42.5 * motion::core::math::DEG_TO_RAD)};
  const std::vector<double> EXPECTED_ACS_POS {0.0 + R1_AXIS_OFFSET, 90, (Z_PCS_POS + Z_REF_Z + Z_AXIS_OFFSET) * -1.0};
  KinematicsPos input(basePos);
  KinematicsPos work(basePos);
  JointTrafoCapabilities jtCapa;
  motion::core::ICmdPtr cmdPtr;
  test::MockCmdKin mockCmdKin {};
  cmdPtr.set(static_cast<motion::core::cmd::ICmd*>(&mockCmdKin));
  IGeometryReadPtr geoIF;
  test::MockGeometryRead mockGeoRead {};
  mockGeoRead.setKinPoseInfo({.m_oriCap = motion::core::cmd::OriCap::ORI_1D_Z});
  geoIF.set(static_cast<motion::core::job::IGeometryRead*>(&mockGeoRead));
  motion::core::OriMode1DJD oriMode1D {};
  motion::core::KinPoseCapACSJD kinPoseCapACS {};
  mcsContainer.getRef().m_pointOfWork = joint_trafo::JntTrafoType::BASE;
  mcsContainer.getRef().m_setName = "MyMCSSet";
  mcsContainer.getRef().m_isEternal = true;

  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &iObj), L"\nCan't register output IObjPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &work), L"\nCan't register output KinematicsPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(KinStartPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &startPosContainer), L"\nCan't register output KinStartPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(cmd::CmdTargetKinPose::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS::trafoTest()", &targetPoseContainer), L"\nCan't register output CmdKinPose", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinData::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinDataContainer), L"\nCan't register output ObjKinData", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ObjKinCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinCfgContainer), L"\nCan't register output ObjKinCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(JointTrafoCapabilities::registerPublishMutable(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", jtCapa), L"\nCan't register output JointTrafoCapabilities", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(IGeometryReadPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &geoIF), L"\nCan't register output GeoIF", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::OriMode1DJD::registerPublish(&handler, &job::SectionNameList::g_checkGeo, "TestJobObjMCS (not really written)", &oriMode1D), L"\nCan't register output OriMode1D", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(motion::core::KinPoseCapACSJD::registerPublish(&handler, &job::SectionNameList::g_initPrep, "TestJobObjMCS::trafoTest()", &kinPoseCapACS), L"\nCan't register output kinPoseCapACS", job::JobResult::STS_OK);

  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.addJobsToJoblist(&prepareJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"jobs should be added to preparation job list.", job::JobResult::STS_OK);

  log(L"\nCreate a joint trafo instance and put it into the KinData by executing the preparation job list ..");
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);

  log(L"\nNow simulate some assigned axes and run the joblist again (simulating another command accessing the same)..");
  test::MockAxsCfg axsLin;
  test::MockAxsCfg axsRot;
  axsRot.setAxisType(cfg::AxsType::ROTATIONAL);
  KinAxsCfg kinAxsCfg;
  kinAxsCfg.getRef().m_axsCfg[0] = &axsRot;   // axis Rot1
  kinAxsCfg.getRef().m_axsCfg[1] = &axsRot;   // axis Rot2
  kinAxsCfg.getRef().m_axsCfg[2] = &axsLin;   // axis Lin1
  kinAxsCfg.getRef().m_axsCfg[3] = &axsRot;   // axis Rot3
  RETURN_TEST_RESULT_S(KinAxsCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &kinAxsCfg), L"\nCan't register output KinAxsCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  prepareJobList.resetJobListExecution();
  RETURN_TEST_RESULT_S(jointTrafoJobObj.setJobData(&mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK); // reset the job data to reset some internal data
  RETURN_TEST_RESULT_S(jointTrafoJobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK); // determine further mcs job data data again
  RETURN_TEST_RESULT(prepareJobList.runAllJobs(), L"Can't run all the jobs of the preparation job list.", job::JobResult::STS_OK);


  log(L"\nSet base position..");
  // create context for forward and backward trafo
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;

  log(L"\nTry run a backward transformation job list...");
  job::JobListReentrant bwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&bwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"jobs should be added to backward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExprected success from running job list!", job::JobResult::STS_OK);
  log(L"\nCheck the calculated ACS position...");
  LOG_TEST_RESULT_FLT_ARRY(work.get().m_axes, L"\nUnexpected ACS position!", EXPECTED_ACS_POS.data(), EXPECTED_ACS_POS.size(), STD_EPS);
  KinematicsPos saveACS(work);   // we will use this in the test case of the geometry job list

  log(L"\nTry run a forward transformation job list with the result of the backward trafo...");
  input = work;
  job::JobListReentrant fwdTrafo;
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&fwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"jobs should be added to forward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(fwdTrafo.runAllJobs(context), L"\nExprected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < 3; ++i)
  {
    LOG_TEST_RESULT_FLT(work.get().m_pose.m_pos[i], L"\nUnexpected result found!", basePos.m_pose.m_pos[i], 1E-5);
  }
  LOG_TEST_RESULT(work.get().m_pose.m_ori.isApprox(basePos.m_pose.m_ori, 1E-5), L"\nUnexpected result found!", true);

  log(L"\nTry run a geometry list with the result of the backward trafo...");
  job::JobList geoList;
  const KinematicsPos* geoJobListResult {};
  LOG_TEST_RESULT(jointTrafoJobObj.addJobsToJoblist(&geoList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"jobs should be added to geometry job list.", job::JobResult::STS_OK);
  RETURN_TEST_FAILED(KinematicsPos::readWhenAvailable(&handler, &job::SectionNameList::g_geometryOutput, job::SectionMatchMode::MATCH_SECTION_BEFORE, geoJobListResult), L"\nCan't register to output of geometry job list");
  LOG_TEST_RESULT(geoList.runAllJobs(), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    LOG_TEST_RESULT_FLT(geoJobListResult->get().m_axes[i], L"\nUnexpected result found!", saveACS.get().m_axes[i], 1E-5);
  }

  log(L"\nTry run backward and forward transformation job list with an invalid context...");
  InterpolatedLength dummy;
  context.m_work = &dummy;
  bwdTrafo.resetJobListExecution();
  fwdTrafo.resetJobListExecution();
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExpected error from running job list!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(fwdTrafo.runAllJobs(context), L"\nExpected error from running job list!", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTry run getAdditionalJointPoses() with the selected scara trafo...");
  motion::core::cmd::KinPose kinPose;
  kinPose.m_axes[0] = 1.0;
  kinPose.m_axes[1] = 2.0;
  kinPose.m_axes[2] = 3.0;
  std::unique_ptr<::motion::core::cmd::PoseT[]> joints;
  LOG_TEST_RESULT(jointTrafoJobObj.getAdditionalJointPoses(kinPose, joints), L"\nExpected success!", motion::core::joint_trafo::JntTrafoResult::STS_OK);

  // check one return value from the scara trafo
  double checkPos[3] {0.1, 0.0, 97.0};
  double resultPos[3] {joints.get()[2].m_pos.x(), joints.get()[2].m_pos.y(), joints.get()[2].m_pos.z()};
  LOG_TEST_RESULT_FLT_ARRY(checkPos, L"got wrong resulting position!", resultPos, 3, STD_EPS);

  log(L"\nReinit for new command...");
  jointTrafoJobObj.reinitTrafoForUnbufferedCmd();

  log(L"\nTry run getPointOfWorkIndex()...");
  LOG_TEST_RESULT_FLT(jointTrafoJobObj.getPointOfWorkIndex(), L"Wrong point of work index!", 0, 0.0);

  log(L"\nTry run getAllJointTrafoCapabilities()...");
  ::motion::core::joint_trafo::AllCapabilities allCapa;
  jointTrafoJobObj.getAllJointTrafoCapabilities(allCapa);
  LOG_TEST_RESULT_FLT(allCapa.size(), L"unexpected size of trafo capabilities!", 7, 0.0);

  log(L"\nRead job string...");
  LOG_TEST_RESULT_STRING(jointTrafoJobObj.getJobString(), L"\nUnexpected JobString!", "setMCS(MyMCSSet,fallback)");

  // code coverage
  log(L"\nTry run from() function...");
  motion::core::job::IJobObjMCS* dummyJobObj = job::JobObjMCS::from(&jointTrafoJobObj);
  LOG_TEST_RESULT(dummyJobObj->getAllJointTrafoCapabilities(allCapa), L"Expected success!", motion::core::job::JobResult::STS_OK);

  log(L"\nTry run getAllJointTrafoCapabilities() & getAdditionalJointPoses() with job object without a trafo...");
  motion::core::job::JobObjMCS emptyJobObjMCS;
  LOG_TEST_RESULT(emptyJobObjMCS.getAllJointTrafoCapabilities(allCapa), L"No trafo defined. Expected error!", motion::core::job::JobResult::ERR_DATA_NOT_EXIST);
  LOG_TEST_RESULT(emptyJobObjMCS.getAdditionalJointPoses(kinPose, joints), L"No trafo defined. Expected error!", motion::core::joint_trafo::JntTrafoResult::ERR_NOK);

  return res;
}

HRESULT TestJobObjMCS::cartesianSimpleTrafoTest()
{
  log(L"\n\n<u>Simple eternal trafo test (cartesianSimpleTrafo):</u>");
  HRESULT res = S_OK;

  auto env = std::make_unique<TestEnv>();
  env->m_mcsContainer.getRef().m_isEternal = true;
  RETURN_TEST_RESULT_S(env->init(this), L"\nTest environment initialization failed!", S_OK);

  log(L"\nTry some register calls...");
  test::MockJobList jl;
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT), L"\nUnexpected result!", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nUnexpected result!", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2), L"\nUnexpected result!", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2), L"\nUnexpected result!", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT), L"\nUnexpected result!", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, static_cast<job::JobListTypes>(100)), L"\nUnexpected result!", job::JobResult::ERR_JOB_NOT_FOUND);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"\nUnexpected result!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&jl, job::JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT), L"\nUnexpected result!", job::JobResult::STS_OK);

  // init some kinPosT values
  cmd::KinPose kinPos = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16}};
  env->m_work.set(kinPos);
  kinPos.m_pose.m_pos = {0.0, 0.0, 0.0};

  cmd::KinPose expectedOutput;
  memcpy(expectedOutput.m_axes, kinPos.m_axes, sizeof(double) * MAX_AXES_PER_KIN);
  expectedOutput.m_pose.m_pos[0] = 0.0;
  expectedOutput.m_pose.m_pos[1] = 0.0;
  expectedOutput.m_pose.m_pos[2] = 0.0;

  // create context for forward and backward trafo
  job::JobListContext context;
  env->m_work.set(kinPos);
  context.m_work = &env->m_work;

  log(L"\nTry run a forward transformation job list without assigned axis...");
  //activateXYZAxs(0b000, &kinPos, &work, expectedOutput.m_posType);
  job::JobListReentrant fwdSimpleTrafo;
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&fwdSimpleTrafo, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"jobs should be added to forward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(fwdSimpleTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_ANY((checkPosResultsSimpleTrafo(&(env->m_work.getRef()), &expectedOutput)), L"KinPose data != expected KinPose data");

  //log(L"\nRun the cartesian simple trafo by executing the preparation job list with linear axis but without a correct axis direction ..");
  //fwdSimpleTrafo.resetJobListExecution();
  //activateXYZAxs(0b101, &kinPos, &work, expectedOutput.m_posType);
  //LOG_TEST_RESULT(fwdSimpleTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::ERR_NOK);

  log(L"\nRun the cartesian simple trafo by executing the preparation job list with 2 linear axis (X & Z)..");
  fwdSimpleTrafo.resetJobListExecution();

  //set direction of the axis
  test::MockObjMaster::MockSlaveData slaveData[MAX_AXES_PER_KIN] {{"X", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                  {"Y", KinAxsDir::POSITIVE, cfg::AxsType::LINEAR, true},
                                                                  {"Z", KinAxsDir::NEGATIVE, cfg::AxsType::LINEAR, true}};
  static_cast<test::MockObjMaster*>(env->m_kinObj.getMaster())->setSlaveData(slaveData);

  // set correct expected output
  expectedOutput.m_pose.m_pos[0] = kinPos.m_axes[0];
  expectedOutput.m_pose.m_pos[2] = kinPos.m_axes[2] * -1.0; //neg. direction
  //expectedOutput.m_axisInfo[0] = cmd::AxisInfo::TRAFO_MEMBER;
  //expectedOutput.m_axisInfo[2] = cmd::AxisInfo::TRAFO_MEMBER;

  //activateXYZAxs(0b101, &kinPos, &work, expectedOutput.m_posType);
  LOG_TEST_RESULT(fwdSimpleTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_ANY((checkPosResultsSimpleTrafo(&(env->m_work.getRef()), &expectedOutput)), L"KinPose data != expected KinPose data");
  LOG_TEST_FAILED(env->m_capabilitiesMCS->get().m_posCap == motion::core::cmd::PosCap::POS_3D, L"Unexpected kinCap.m_posCap for MCS");
  LOG_TEST_FAILED(env->m_capabilitiesMCS->get().m_oriCap == motion::core::cmd::OriCap::NO_ORI, L"Unexpected kinCap.m_oriCap for MCS");
  LOG_TEST_FAILED(env->m_capabilitiesWCS->get().m_posCap == env->m_capabilitiesMCS->get().m_posCap, L"Unexpected kinCap.m_posCap for WCS");
  LOG_TEST_FAILED(env->m_capabilitiesWCS->get().m_oriCap == env->m_capabilitiesMCS->get().m_oriCap, L"Unexpected kinCap.m_oriCap for WCS");

  // todo refactoring: Exception double overflow because of uninitialized m_dirFactors because initTrafo was not called.
  //log(L"\nCheck all possible position types (POS_X - POS_3D)...");
  //for (int b = 0; b <= 7; b++)
  //{
  //  fwdSimpleTrafo.resetJobListExecution();
  //  //activateXYZAxs(b, &kinPos, &work, expectedOutput.m_posType);
  //  LOG_TEST_RESULT(fwdSimpleTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  //  //check posType
  //  //RETURN_TEST_RESULT(work.getRef().m_posType, L"Unexpected posType result!", expectedOutput.m_posType);
  //}

  // check last iteration -> POS_3D
  expectedOutput.m_pose.m_pos[1] = kinPos.m_axes[1];
  //expectedOutput.m_axisInfo[1] = cmd::AxisInfo::TRAFO_MEMBER;
  RETURN_TEST_RESULT_ANY((checkPosResultsSimpleTrafo(&(env->m_work.getRef()), &expectedOutput)), L"KinPose data != expected KinPose data");

  log(L"\nTry run a backward transformation job list with the result of the forward trafo...");
  job::JobListReentrant bwdSimpleTrafo;
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&bwdSimpleTrafo, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"jobs should be added to backward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdSimpleTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_ANY((checkPosResultsSimpleTrafo(&(env->m_work.getRef()), &expectedOutput)), L"KinPose data != expected KinPose data");

  log(L"\nTry run a backward & forward transformation job list with wrong input type...");
  GeometryInputLength wrongWork;
  context.m_work = &wrongWork;
  bwdSimpleTrafo.resetJobListExecution();
  fwdSimpleTrafo.resetJobListExecution();
  LOG_TEST_RESULT(fwdSimpleTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(bwdSimpleTrafo.runAllJobs(context), L"\nExpected success from running job list!", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nRun preparation job list for simple cartesian trafo...");
  job::JobList preparation;
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&preparation, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"jobs should be added to preparation job list.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(preparation.runAllJobs(), L"\nExpected success from running job list!", job::JobResult::STS_OK);

  log(L"\nCheck error handling, when Cartesian fallback is selected for non BASE trafo...");
  env->m_mcsContainer.getRef().m_pointOfWork = joint_trafo::JntTrafoType::ORIENTATION;
  env->m_jointTrafoJobObj.setJobData(&env->m_mcsContainer);
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.registerInputs(&env->m_handler), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_JOB_NOT_FOUND);

  return res;
}

HRESULT TestJobObjMCS::axisCheckTest()
{
  log(L"\n\n<u>Test the axis check</u>");

  auto env = std::make_unique<TestEnv>();

  env->m_jntTrafo.setParamDeclaration({test::MOCK_TEST_VAR_DECLARATION,
                                      {{{"Rot", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                      {{"Lin", "", "", ""}, joint_trafo::RequiredAxisType::LINEAR},
                                      {{"Any", "", "", ""}, joint_trafo::RequiredAxisType::ANY},
                                      {{"Opt", "", "", ""}, joint_trafo::RequiredAxisType::ANY, false}}, });

  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"A", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"B", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"C", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"D", motion::core::KinAxsDir::NEGATIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  env->m_kinObj.m_master.setSlaveData(slaveData);
  env->m_mcsContainer.getRef().m_trafoName = "MockAxisTrafo";
  env->m_mcsContainer.getRef().m_parameters = &env->m_param;
  env->m_oriMode1D.set(cmd::OriMode::POS_DIR);
  env->m_simulateBaseInits = true;

  RETURN_TEST_RESULT_S(env->init(this), L"\nTest environment initialization failed!", S_OK);


  log(L"\nRun preparation, but with init() of joint trafo fails ..");
  getTestTrafoPtr()->setInitReturnValue(joint_trafo::JntTrafoResult::ERR_NOK);
  LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with init() of joint trafo fails", job::JobResult::ERR_INVALID_PARAMETER);
  getTestTrafoPtr()->setInitReturnValue(joint_trafo::JntTrafoResult::STS_OK);
  env->m_kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0].reset();      // free the axis trafo, that it will be newly allocated

  {
    log(L"\nRun preparation, but with cmdInit() of joint trafo fails with UNREACHABLE..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Lin", 1}, {"Any", 2}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    getTestTrafoPtr()->setCmdInitReturnValue(joint_trafo::JntTrafoResult::ERR_UNREACHABLE);
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with cmdInit() of joint trafo fails", job::JobResult::ERR_TRAFO_UNREACHABLE);
    LOG_TEST_RESULT(env->m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis!", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);
    getTestTrafoPtr()->setCmdInitReturnValue(joint_trafo::JntTrafoResult::STS_OK);
    env->m_kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0].reset();      // free the axis trafo, that it will be newly allocated
  }

  {
    log(L"\nRun preparation, but with cmdInit() of joint trafo fails ..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Lin", 1}, {"Any", 2}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    getTestTrafoPtr()->setCmdInitReturnValue(joint_trafo::JntTrafoResult::ERR_NOK);
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with cmdInit() of joint trafo fails", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(env->m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis!", DETAILED_DIAG_GENERAL_ERROR);
    getTestTrafoPtr()->setCmdInitReturnValue(joint_trafo::JntTrafoResult::STS_OK);
    env->m_kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0].reset();      // free the axis trafo, that it will be newly allocated
  }

  {
    log(L"\nRun preparation, with an optional axis missing in assignment ..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Lin", 1}, {"Any", 2}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with an optional axis missing in assignment", job::JobResult::STS_OK);
  }

  {
    log(L"\nRun preparation, with mandatory axis missing in assignment ..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Any", 2}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with mandatory axis missing in assignment", job::JobResult::ERR_INVALID_PARAMETER);
  }

  {
    log(L"\nRun preparation, with axis assignment index out of range ..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Lin", 1}, {"Any", 200}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with axis assignment index out of range", job::JobResult::ERR_INVALID_PARAMETER);
  }

  {
    log(L"\nRun preparation, with assigned axis missing (not added to kinematics) ..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Lin", 1}, {"Any", 14}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with assigned axis missing (not added to kinematics)", job::JobResult::ERR_INVALID_PARAMETER);
  }

  {
    log(L"\nRun preparation, with assigned axis of invalid type ..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Lin", 3}, {"Any", 2}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with assigned axis of invalid type", job::JobResult::ERR_NOK);
  }

  {
    log(L"\nRun preparation, with posType capability missing ..");
    env->resetMCS(this);
    env->m_param = {{}, {{"Rot", 0}, {"Lin", 1}, {"Any", 2}, }};       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
    getTestTrafoPtr()->setCapabilities({{::motion::core::joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI}});
    env->m_kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[0].reset();      // free the axis trafo, that it will be newly allocated
    env->m_prepareJobList.resetJobListExecution();
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with posType capability missing", job::JobResult::ERR_INVALID_PARAMETER);
    getTestTrafoPtr()->setCapabilities({{::motion::core::joint_trafo::Capability::POS_BWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::POS_3D},
                                       {::motion::core::joint_trafo::Capability::POS_FWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::NO_POS},
                                       {::motion::core::joint_trafo::Capability::ORI_BWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI},
                                       {::motion::core::joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI}});

    log(L"\nRun init MCS, with posType capability at pos and ori POW ..");
    env->resetMCS(this);
    getTestTrafoPtr()->setCapabilities({{::motion::core::joint_trafo::Capability::POS_FWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::POS_3D},
                                       {::motion::core::joint_trafo::Capability::POS_BWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::NO_POS},
                                       {::motion::core::joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI},
                                       {::motion::core::joint_trafo::Capability::ORI_BWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI}});
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with posType capability missing", job::JobResult::STS_OK);
    env->m_prepareJobList.resetJobListExecution();
    getTestTrafoPtr()->setCapabilities({{::motion::core::joint_trafo::Capability::POS_FWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::POS_3D},
                                       {::motion::core::joint_trafo::Capability::POS_BWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::NO_POS},
                                       {::motion::core::joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::ORI_3D},
                                       {::motion::core::joint_trafo::Capability::ORI_BWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI}});
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with posType capability missing", job::JobResult::ERR_INVALID_PARAMETER);

    log(L"\nRun init MCS, with oriType capability at pos and ori POW ..");
    env->resetMCS(this);
    getTestTrafoPtr()->setCapabilities({{::motion::core::joint_trafo::Capability::POS_FWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::POS_3D},
                                       {::motion::core::joint_trafo::Capability::POS_BWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::NO_POS},
                                       {::motion::core::joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::ORI_3D},
                                       {::motion::core::joint_trafo::Capability::ORI_BWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI}});
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with posType capability missing", job::JobResult::STS_OK);
    env->m_prepareJobList.resetJobListExecution();
    getTestTrafoPtr()->setCapabilities({{::motion::core::joint_trafo::Capability::POS_FWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::NO_POS},
                                       {::motion::core::joint_trafo::Capability::POS_BWD_TYPE_RESULT_POSTYPE, ::motion::core::cmd::PosCap::NO_POS},
                                       {::motion::core::joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::ORI_3D},
                                       {::motion::core::joint_trafo::Capability::ORI_BWD_TYPE_RESULT_ORITYPE, ::motion::core::cmd::OriCap::NO_ORI}});
    LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nUnexpected result from preparation with posType capability missing", job::JobResult::ERR_INVALID_PARAMETER);


  }

  return S_OK;
}

HRESULT TestJobObjMCS::hintsGetPassedToTrafoTest()
{
  log(L"\n\n<u>Hints get passed to trafo test:</u>");

  // initialize environment
  auto env = std::make_unique<TestEnv>();
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"A", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"B", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"C", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  env->m_kinObj.m_master.setSlaveData(slaveData);
  env->m_mcsContainer.getRef().m_trafoName = "MockJointTrafoWithHints";
  env->m_mcsContainer.getRef().m_parameters = &env->m_param;
  env->m_param = {{}, {{"R1", 0}, {"R2", 1}, {"R3", 2}}};
  RETURN_TEST_RESULT_S(env->init(this), L"\nTest environment initialization failed!", S_OK);

  // create some arbitrary hints and set them as expected hints in the mock trafo
  job::TrafoHints hints;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (i % 2U == 0U)
    {
      hints.m_values[i] = i;
      hints.m_hintValid[i] = true;
    }
  }
  LOG_TEST_RESULT_ANY(std::any_of(std::begin(hints.m_hintValid), std::end(hints.m_hintValid), [] (const bool valid){ return valid; }), L"\nSome hints should be set");
  setExpectedTrafoHints(hints);

  // create context for backward trafo, including the hints
  motion::core::cmd::KinPose basePos;
  basePos.m_pose.m_pos = {0, 0, 0};
  basePos.m_pose.m_ori = {1, 0, 0, 0};
  KinematicsPos input(basePos);
  KinematicsPos work(basePos);
  job::AdditionalDataForTrafoJobList addData = {.m_hints = hints};
  AddDataForTrafoJobListJD addDataJD(addData);
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;
  context.m_addData = &addDataJD;

  log(L"\nRun preparation...");
  LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nExpected success from running preparation job list", job::JobResult::STS_OK);
  log(L"\nTry run a backward transformation job list...");
  job::JobListReentrant bwdTrafo;
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&bwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"jobs should be added to backward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExpected success from running job list, i.e. the hints arrive in the bwdTrafo correctly!", job::JobResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjMCS::hintCalculationHandlesJumpsTest()
{
  log(L"\n\n<u>Preparation hint calculation handles jumps test:</u>");

  // initialize environment
  auto env = std::make_unique<TestEnv>();
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"A", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"B", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"C", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  env->m_kinObj.m_master.setSlaveData(slaveData);
  env->m_mcsContainer.getRef().m_trafoName = "MockJointTrafoWithHints";
  env->m_mcsContainer.getRef().m_parameters = &env->m_param;
  env->m_param = {{}, {{"R1", 0}, {"R2", 1}, {"R3", 2}}};
  RETURN_TEST_RESULT_S(env->init(this), L"\nTest environment initialization failed!", S_OK);

  cmd::KinPoseInfo kinPoseInfo {};
  kinPoseInfo.m_oriCap = cmd::OriCap::ORI_1D_Z;
  kinPoseInfo.m_axisInfo[0] = cmd::AxisInfo::TRAFO_MEMBER;
  env->m_mockGeoRead.setKinPoseInfo(kinPoseInfo);
  env->m_mockGeoRead.m_startPose.m_axes[0] = 0.0;
  env->m_mockGeoRead.m_idmPose.m_axes[0] = 10.0;
  env->m_mockGeoRead.m_endPose.m_axes[0] = 20.0;
  env->m_cmd.m_startPose = env->m_mockGeoRead.m_startPose;
  env->m_cmd.m_endPose = env->m_mockGeoRead.m_endPose;
  env->m_cmd.m_wiggleAxis = 0;
  env->m_cmd.m_letHintsInfluenceEndPose = true;
  env->m_cmd.m_letHintsCreateJumpOnStartPose = true;
  env->m_oriMode1D.set(cmd::OriMode::POS_DIR);

  log(L"\nRun preparation...");
  LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nExpected trafo unreachable from running preparation job list", job::JobResult::ERR_TRAFO_UNREACHABLE);
  LOG_TEST_RESULT(env->m_kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis!", MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS);
  LOG_TEST_RESULT(env->m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis!", DETAILED_DIAG_JOINT_TRAFO_ORIDIR_IMPLIES_JUMP);

  return S_OK;
}

HRESULT TestJobObjMCS::hintCalculationHandlesUnnecessaryHintsTest()
{
  log(L"\n\n<u>Preparation hint calculation handles unnecessary hints test:</u>");

  // initialize environment
  auto env = std::make_unique<TestEnv>();
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"A", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"B", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"C", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  env->m_kinObj.m_master.setSlaveData(slaveData);
  env->m_mcsContainer.getRef().m_trafoName = "MockJointTrafoWithHints";
  env->m_mcsContainer.getRef().m_parameters = &env->m_param;
  env->m_param = {{}, {{"R1", 0}, {"R2", 1}, {"R3", 2}}};
  RETURN_TEST_RESULT_S(env->init(this), L"\nTest environment initialization failed!", S_OK);

  cmd::KinPoseInfo kinPoseInfo {};
  kinPoseInfo.m_oriCap = cmd::OriCap::ORI_1D_Z;
  kinPoseInfo.m_axisInfo[0] = cmd::AxisInfo::TRAFO_MEMBER;
  env->m_mockGeoRead.setKinPoseInfo(kinPoseInfo);
  env->m_mockGeoRead.m_startPose.m_axes[0] = 0.0;
  env->m_mockGeoRead.m_idmPose.m_axes[0] = 10.0;
  env->m_mockGeoRead.m_endPose.m_axes[0] = 20.0;
  env->m_cmd.m_startPose = env->m_mockGeoRead.m_startPose;
  env->m_cmd.m_endPose = env->m_mockGeoRead.m_endPose;
  env->m_cmd.m_wiggleAxis = 0;
  env->m_cmd.m_letHintsInfluenceEndPose = false;
  env->m_cmd.m_letHintsCreateJumpOnStartPose = true;
  env->m_oriMode1D.set(cmd::OriMode::POS_DIR);

  log(L"\nRun preparation...");
  LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nExpected success from running preparation job list", job::JobResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjMCS::hintsGetCalculatedAndPassedTest()
{
  log(L"\n\n<u>Preparation hint calculation calculates and passes hints test:</u>");

  // initialize environment
  auto env = std::make_unique<TestEnv>();
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"A", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"B", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"C", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true}};
  env->m_kinObj.m_master.setSlaveData(slaveData);
  env->m_mcsContainer.getRef().m_trafoName = "MockJointTrafoWithHints";
  env->m_mcsContainer.getRef().m_parameters = &env->m_param;
  env->m_param = {{}, {{"R1", 0}, {"R2", 1}, {"R3", 2}}};
  RETURN_TEST_RESULT_S(env->init(this), L"\nTest environment initialization failed!", S_OK);

  cmd::KinPoseInfo kinPoseInfo {};
  kinPoseInfo.m_oriCap = cmd::OriCap::ORI_1D_Z;
  kinPoseInfo.m_axisInfo[0] = cmd::AxisInfo::TRAFO_MEMBER;
  env->m_mockGeoRead.setKinPoseInfo(kinPoseInfo);
  env->m_mockGeoRead.m_startPose.m_axes[0] = 0.0;
  env->m_mockGeoRead.m_idmPose.m_axes[0] = 10.0;
  env->m_mockGeoRead.m_endPose.m_axes[0] = 20.0;
  env->m_cmd.m_startPose = env->m_mockGeoRead.m_startPose;
  env->m_cmd.m_endPose = env->m_mockGeoRead.m_endPose;
  env->m_cmd.m_wiggleAxis = 0;
  env->m_cmd.m_letHintsInfluenceEndPose = true;
  env->m_cmd.m_letHintsCreateJumpOnStartPose = false;
  env->m_oriMode1D.set(cmd::OriMode::POS_DIR);

  // create hints that we expect the JobObjMcs to calculate as default hints and set them as expected hints in the mock trafo
  job::TrafoHints hints {} ;
  hints.m_values[0] = 10;
  hints.m_hintValid[0] = true;

  setExpectedTrafoHints(hints);

  // create context for backward trafo
  motion::core::cmd::KinPose basePos;
  basePos.m_pose.m_pos = {0, 0, 0};
  basePos.m_pose.m_ori = {1, 0, 0, 0};
  KinematicsPos input(basePos);
  KinematicsPos work(basePos);
  job::AdditionalDataForTrafoJobList addData { }; // no hints -> bwdTrafo job list should use default hints
  AddDataForTrafoJobListJD addDataJD(addData);
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;
  context.m_addData = &addDataJD;

  log(L"\nRun preparation...");
  LOG_TEST_RESULT(env->m_prepareJobList.runAllJobs(), L"\nExpected success from running preparation job list", job::JobResult::STS_OK);

  log(L"\nTry run a backward transformation job list...");
  job::JobListReentrant bwdTrafo;
  LOG_TEST_RESULT(env->m_jointTrafoJobObj.addJobsToJoblist(&bwdTrafo, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"jobs should be added to backward trafo section.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(bwdTrafo.runAllJobs(context), L"\nExpected success from running job list, i.e. the hints arrive in the bwdTrafo correctly!", job::JobResult::STS_OK);

  return S_OK;
}

bool TestJobObjMCS::checkPosResultsSimpleTrafo(const cmd::KinPose* /*checkData*/, const cmd::KinPose* /*expectedData*/)
{
  //// check position, axis info of first three axis
  //for (size_t i = 0; i < MAX_POS_CRDS; i++)
  //{
  //  if ((checkData->m_pose.m_pos[i] != expectedData->m_pose.m_pos[i]) ||
  //      (checkData->m_axisInfo[i] != expectedData->m_axisInfo[i]))
  //  {
  //    error(L"Axis(%u) KinPos data is incorrect!\n\t\tm_pose.m_pos: %f, expected: %f\n\t\taxisInfo: %u, expected: %u\n ",
  //          i, checkData->m_pose.m_pos[i], expectedData->m_pose.m_pos[i], checkData->m_axisInfo[i], expectedData->m_axisInfo[i]);
  //    return false;
  //  }
  //}
  //for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  //{
  //  if (checkData->m_axes[i] != expectedData->m_axes[i])
  //  {
  //    error(L"Axis(%u) KinPos data is incorrect!\n\t\tm_axes: %f, expected: %f\n",
  //          i, checkData->m_axes[i], expectedData->m_axes[i]);
  //    return false;
  //  }
  //}
  //// also check posType and coordinated system
  //if ((checkData->m_posType != expectedData->m_posType) ||
  //    (checkData->m_COS != expectedData->m_COS))
  //{
  //  error(L"KinPos data is incorrect!\n\t\tposType: %u, expected: %u\n\t\tCOS: %u, expected: %u\n ",
  //        checkData->m_posType, expectedData->m_posType, checkData->m_COS, expectedData->m_COS);
  //  return false;
  //}

  return true;
}

void TestJobObjMCS::activateXYZAxs(int /*xyz*/, cmd::KinPose* /*kinPosData*/, KinematicsPos* /*kinPos*/, cmd::PosCap& /*posTypeResult*/)
{
  //kinPosData->m_axisInfo[0] = cmd::AxisInfo::NOT_ASSIGNED;
  //kinPosData->m_axisInfo[1] = cmd::AxisInfo::NOT_ASSIGNED;
  //kinPosData->m_axisInfo[2] = cmd::AxisInfo::NOT_ASSIGNED;

  //// bit0 -> X axis
  //// bit1 -> Y axis
  //// bit2 -> Z axis
  //switch (xyz)
  //{
  //  case 0b001:
  //    kinPosData->m_axisInfo[0] = cmd::AxisInfo::LIN_AXIS;
  //    posTypeResult = cmd::PosCap::POS_X;
  //    break ;
  //  case 0b010:
  //    kinPosData->m_axisInfo[1] = cmd::AxisInfo::LIN_AXIS;
  //    posTypeResult = cmd::PosCap::POS_Y;
  //    break ;
  //  case 0b100:
  //    kinPosData->m_axisInfo[2] = cmd::AxisInfo::LIN_AXIS;
  //    posTypeResult = cmd::PosCap::POS_Z;
  //    break ;
  //  case 0b011:
  //    kinPosData->m_axisInfo[0] = cmd::AxisInfo::LIN_AXIS;
  //    kinPosData->m_axisInfo[1] = cmd::AxisInfo::LIN_AXIS;
  //    posTypeResult = cmd::PosCap::POS_XY;
  //    break ;
  //  case 0b101:
  //    kinPosData->m_axisInfo[0] = cmd::AxisInfo::LIN_AXIS;
  //    kinPosData->m_axisInfo[2] = cmd::AxisInfo::LIN_AXIS;
  //    posTypeResult = cmd::PosCap::POS_ZX;
  //    break ;
  //  case 0b110:
  //    kinPosData->m_axisInfo[1] = cmd::AxisInfo::LIN_AXIS;
  //    kinPosData->m_axisInfo[2] = cmd::AxisInfo::LIN_AXIS;
  //    posTypeResult = cmd::PosCap::POS_YZ;
  //    break ;
  //  case 0b111:
  //    kinPosData->m_axisInfo[0] = cmd::AxisInfo::LIN_AXIS;
  //    kinPosData->m_axisInfo[1] = cmd::AxisInfo::LIN_AXIS;
  //    kinPosData->m_axisInfo[2] = cmd::AxisInfo::LIN_AXIS;
  //    posTypeResult = cmd::PosCap::POS_3D;
  //    break ;
  //  default:
  //    posTypeResult = cmd::PosCap::NO_POS;
  //    break;
  //}
  //kinPos->set(*kinPosData);
  return;
}

void TestJobObjMCS::setExpectedTrafoHints(job::TrafoHints hints) const
{
  auto objFactory = motion::jobs::ExtDepMgr::getInstance()->getObjFactory();
  const IAmCreatable* obj;
  LOG_TEST_RESULT_S(objFactory->getConstObj("MockJointTrafoWithHints", ObjFactoryType::AXIS_TRANSFORMATION, obj), L"\nCant find mockup trafo in ObjectFactory! System will crash...", ObjFactoryResult::STS_OK);
  const_cast<MockJointTrafoWithHints*>(static_cast<const MockJointTrafoWithHints*>(obj))->setHints(hints);      // note, that this is bad style, but required to set values in the object, that is owned by the object factory
}

void TestJobObjMCS::setExpectedActiveTrafoHints(TestEnv& env, job::TrafoHints hints) const
{
  auto& trafo = env.m_kinObj.getData()->getActiveJointTrafoData().m_jointTrafo[static_cast<std::size_t>(joint_trafo::JntTrafoType::BASE)];
  static_cast<MockJointTrafoWithHints*>(trafo.get())->setHints(hints);
}

test::MockJointTrafo* TestJobObjMCS::getTestTrafoPtr() const
{
  auto objFactory = motion::jobs::ExtDepMgr::getInstance()->getObjFactory();
  const IAmCreatable* obj;
  LOG_TEST_RESULT_S(objFactory->getConstObj("MockAxisTrafo", ObjFactoryType::AXIS_TRANSFORMATION, obj), L"\nCant find mockup trafo in ObjectFactory! System will crash...", ObjFactoryResult::STS_OK);
  return const_cast<test::MockJointTrafo*>(static_cast<const test::MockJointTrafo*>(obj));      // note, that this is bad style, but required to set values in the object, that is owned by the object factory
}

TestJobObjMCS::TestEnv::TestEnv()
{
  m_kinDataContainer.set(m_kinObj.getData());
  m_kinCfgContainer.set(m_kinObj.getKinCfg());
  m_input.set(m_basePos);
  m_work.set(m_basePos);
  m_cmdPtr.set(&m_cmd);
  m_frame.setCmd(&m_cmd);
  m_geoIF.set(static_cast<motion::core::job::IGeometryRead*>(&m_mockGeoRead));
}

HRESULT TestJobObjMCS::TestEnv::init(xTST_Test* test)
{
  RETURN_TEST_RESULT_BASE_S(test, m_jointTrafoJobObj.setJobData(&m_mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, IObjPtr::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjMCS (not really written)", &m_iObj), L"\nCan't register output IObjPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, KinematicsPos::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &m_work), L"\nCan't register output KinematicsPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, KinStartPos::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &m_startPosContainer), L"\nCan't register output KinStartPos", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, cmd::CmdTargetKinPose::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS::trafoTest()", &m_targetPoseContainer), L"\nCan't register output CmdKinPose", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, ObjKinData::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &m_kinDataContainer), L"\nCan't register output ObjKinData", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, ObjKinCfg::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjMCS::trafoTest()", &m_kinCfgContainer), L"\nCan't register output ObjKinCfg", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, JointTrafoCapabilities::registerPublishMutable(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", m_jtCapa), L"\nCan't register output JointTrafoCapabilities", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, ICmdPtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &m_cmdPtr), L"\nCan't register output ICmdPtr", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, IGeometryReadPtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjMCS (not really written)", &m_geoIF), L"\nCan't register output GeoIF", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, motion::core::OriMode1DJD::registerPublish(&m_handler, &job::SectionNameList::g_checkGeo, "TestJobObjMCS::hintCalculationHandlesJumpsTest()", &m_oriMode1D), L"\nCan't register output OriMode1D", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, motion::core::KinPoseCapACSJD::registerPublish(&m_handler, &job::SectionNameList::g_initPrep, "TestJobObjMCS (not really written)", &m_kinPoseCapACS), L"\nCan't register output kinPoseCapACS", job::JobResult::STS_OK);
  if (m_simulateBaseInits)
  {
    RETURN_TEST_RESULT_BASE_S(test, motion::core::KinPoseCapMCSJD::registerPublishMutable(&m_handler, &job::SectionNameList::g_initJointTrafo, "Can't set KinPoseCapMCSJD", m_kinPoseCapMCS), L"\nCan't register output KinPoseCapMCSJD", job::JobResult::STS_OK);
    RETURN_TEST_RESULT_BASE_S(test, motion::core::KinPoseCapWCSJD::registerPublishMutable(&m_handler, &job::SectionNameList::g_initJointTrafo, "Can't set KinPoseCapWCSJD", m_kinPoseCapWCS), L"\nCan't register output KinPoseCapWCSJD", job::JobResult::STS_OK);
    RETURN_TEST_RESULT_BASE_S(test, motion::core::ForbidWCSCommandingJD::registerPublishMutable(&m_handler, &job::SectionNameList::g_initJointTrafo, "Can't set ForbidWCSCommandingJD", m_forbidWCSCmd), L"\nCan't register output ForbidWCSCommandingJD", job::JobResult::STS_OK);
  }
  RETURN_TEST_RESULT_BASE_S(test, m_jointTrafoJobObj.registerOutputs(&m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, m_jointTrafoJobObj.registerInputs(&m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, m_jointTrafoJobObj.addJobsToJoblist(&m_prepareJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"jobs should be added to preparation job list.", job::JobResult::STS_OK);

  RETURN_TEST_RESULT_BASE_S(test, KinPoseCapMCSJD::registerRead(&m_handler, &job::SectionNameList::g_initJointTrafo, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjMCS", m_capabilitiesMCS), L"\nCan't register input KinPoseCapMCSJD", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, KinPoseCapWCSJD::registerRead(&m_handler, &job::SectionNameList::g_initJointTrafo, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjMCS", m_capabilitiesWCS), L"\nCan't register input KinPoseCapMCSJD", job::JobResult::STS_OK);
  return S_OK;
}

HRESULT TestJobObjMCS::TestEnv::resetMCS(xTST_Test* test)
{
  m_kinPoseCapMCS.set({cmd::PosCap::NO_POS, cmd::OriCap::NO_ORI, {}});
  RETURN_TEST_RESULT_BASE_S(test, m_jointTrafoJobObj.setJobData(&m_mcsContainer), L"\nCan't set the job object parameters!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE_S(test, m_jointTrafoJobObj.registerInputs(&m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  return S_OK;
}
