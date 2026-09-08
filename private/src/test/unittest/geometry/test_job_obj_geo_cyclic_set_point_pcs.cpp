#include "stdafx.h"
#include <cmath>

#include "test_job_obj_geo_cyclic_set_point_pcs.h"
#include "geometry/job_obj_geo_cyclic_set_point_pcs.h"

#include "motion/base/interface/i_obj_factory.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "motion/math/obj_register.h"
#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

REGISTER_TEST(TestJobObjGeoCyclicSetPointPCS);
REGISTER_TEST_TO_GROUP(TestJobObjGeoCyclicSetPointPCS, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeoCyclicSetPointPCS, AutoTest);


using namespace motion::core;



HRESULT TestJobObjGeoCyclicSetPointPCS::doInit()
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

  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjGeoCyclicSetPointPCS::runJobsTest", &m_objPtr);
  ICmdPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoCyclicSetPointPCS::doInit",&m_cmdPtr);
  cmd::kin::KinCmdCyclicSetPointPCSData::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoCyclicSetPointPCS::runJobsTest()", &m_cmdData);
  KinStartPos::registerPublish(m_handler, &job::SectionNameList::g_commonPrepDataReady, "TestJobObjGeoCyclicSetPointPCS::doInit", &m_cmdStartPosACS);
  KinPoseInfoJD::registerPublish(m_handler, &job::SectionNameList::g_initPrep, "TestJobObjGeoCyclicSetPointPCS::breakRampTest", &m_cmdKinPoseInfo);
  m_iJOFeedGroupPtr.set(&m_mockJOFeedGroup);
  m_mockJOFeedGroup.setIsPart(true);
  IJobObjFeedGroupPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeoCyclicSetPointPCS::doInit", &m_iJOFeedGroupPtr);

  return S_OK;
}

HRESULT TestJobObjGeoCyclicSetPointPCS::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeoCyclicSetPointPCS::doTest()
{
  HRESULT res = S_OK;

  // create an object factory 
  std::unique_ptr<motion::core::IObjFactory> objFactory;
  objFactory.reset(motion::core::getObjFactory());
  motion::math::ObjRegister::registerAllObj(objFactory.get());
  motion::jobs::ExtDepMgr::getInstance()->setObjFactory(objFactory.get());

  log(L"\n<BLUE><b>------- JobObject JobObjGeo2dCircularPos Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= simpleTest( );
  res |= runJobsTest();
  res |= breakRampTest(0.0);
  res |= breakRampTest(0.01);

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeoCyclicSetPointPCS::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeoCyclicSetPointPCS cycPCS;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(cycPCS.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(cycPCS.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable *newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    log( L"\nTry run registerInputs() without any input published (should return ERR_DATA_NEVER_WRITTEN..." );
    LOG_TEST_RESULT(cycPCS.registerInputs( handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    motion::core::IObjPtr iObjPtr;
    RETURN_TEST_FAILED(IObjPtr::registerPublish(handler, &job::SectionNameList::g_posPCSReady, "TestJobObjGeoCyclicSetPointPCS", &iObjPtr), L"\nCan't register output IObjPtr");
    log(L"\nTry run registerInputs() with IObjPtr:: is published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(cycPCS.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    delete handler;
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeoCyclicSetPointPCS::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeoCyclicSetPointPCS cycPCS;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(cycPCS.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = cycPCS.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = cycPCS.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeoCyclicSetPointPCS") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoCyclicSetPointPCS, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = cycPCS.getJobString();
  if (jobStr.compare("cyclicSetPointPCS") != 0)
  {
    error(L"getJobString() returned wrong ID for JobObjGeoCyclicSetPointPCS, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(cycPCS.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(cycPCS.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeoCyclicSetPointPCS::runJobsTest()
{
  log(L"\n\n<u>Some tests for the jobLists of the JobObject:</u>");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeoCyclicSetPointPCS cycPCS;

  log(L"\nTry run addJobsToJoblist() for JOB_JOBLISTTYPE_PREPARATION (should return STS_OK)...");
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for JOB_JOBLISTTYPE_GEOMETRY (should return STS_OK)...");
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() for JOB_JOBLISTTYPE_GEOMETRY (should return STS_OK)...");
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(cycPCS.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(cycPCS.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  
  // run the jobs
  m_cmdData.getRef().m_dTimeSyncIn = 0;
  m_cmdData.getRef().m_dTimeSyncOut = 0;
  m_list->resetJobListExecution();

  log(L"\nTry run runAllJobs() with FwdTrafo returns Error (should return ERR_NOK)...");
  m_cmd.setJobResult(motion::core::job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getFirstErrorDetailedDiagCode(), L"\nUnexpected detailed diagnosis", DETAILED_DIAG_GENERAL_ERROR);
  LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getFirstErrorMainDiagCode(), L"\nUnexpected main diagnosis", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CYCLIC_SET_POINT_PCS);
  m_cmd.setJobResult(motion::core::job::JobResult::STS_OK); //reset return value to STS_OK 

  log(L"\nTry to run runAllJobs() (should return STS_OK)...");
  m_list->resetJobListExecution();
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

  log(L"\nCheck that MOTION_CMD flag is set after preparation of kinCyclicSetPointPCS...");
  LOG_TEST_RESULT(m_frame.getCmdFrameFlag(cmd::CmdFrameFlags::MOTION_CMD),
                  L"\nMOTION_CMD flag expected to be true for kinCyclicSetPointPCS after preparation!", true);

  log(L"\nTry to run runAllJobs() with override 0.0 (should return STS_CMD_FINISHED)...");
  m_list->resetJobListExecution();
  m_objPtr.get()->toIObjKin()->getData()->getVelOverrideData().setOverrideValueUser(0.0);
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_CMD_FINISHED);

  m_objPtr.get()->toIObjKin()->getData()->getVelOverrideData().setOverrideValueUser(1.0); //reset override to 1.0 

  return S_OK;
}

HRESULT TestJobObjGeoCyclicSetPointPCS::breakRampTest(double syncOutTime)
{
  log(L"\n\n<u>Tests for the break ramp with syncOutTime=%f of the JobObject:</u>", syncOutTime);

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  job::JobObjGeoCyclicSetPointPCS cycPCS;

  //create a seperate joblist for preparation. Preparation job runs only once. 
  IAmCreatable* newObj;
  motion::core::job::IJobList* prepList {};
  m_objFactory->createObj("motion::core::JobList", ObjFactoryType::JOB_LIST, newObj);
  prepList = static_cast<motion::core::job::IJobList*>(newObj);

  log(L"\nDo some initializations...");
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(prepList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(cycPCS.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(cycPCS.registerOutputs(m_handler), L"should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(cycPCS.registerInputs(m_handler), L"should return STS_OK.", job::JobResult::STS_OK);

  // run the jobs
  m_cmdData.getRef().m_dTimeSyncIn = 0.0;
  m_cmdData.getRef().m_dTimeSyncOut = syncOutTime;
  cmd::KinPoseInfo poseInfo {};
  poseInfo.m_posCap = cmd::PosCap::POS_3D;
  poseInfo.m_oriCap = cmd::OriCap::ORI_3D;
  poseInfo.m_axisInfo[15] = cmd::AxisInfo::LIN_AXIS;
  m_cmdKinPoseInfo.set(poseInfo);
  double setpoint[MAX_AXES_PER_KIN] {0.0001, 0.0, 0.0,  0.0, 0.0, 0.00001,  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0001} ;
  m_objPtr.get()->toIObjKin()->getData()->setCyclicSetPointPCS(setpoint);

  log(L"\nTry to run preparation list runAllJobs() (normal run)...");
  LOG_TEST_RESULT(prepList->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

  log(L"\nTry to run runAllJobs() with override 0.0 (initalize break ramp)...");
  m_list->resetJobListExecution();
  m_objPtr.get()->toIObjKin()->getData()->getVelOverrideData().setOverrideValueUser(0.0);
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

  job::JobResult jobRes = job::JobResult::STS_OK;
  size_t cnt = 0;
  const size_t MAX_CNT = 20;

  const motion::core::IpoKinPos* ipoKinPos {nullptr};
  const motion::core::IpoKinVel* ipoKinVel {nullptr};
  IpoKinPos::registerRead(m_handler, &job::SectionNameList::g_geometryPathPCS, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoCyclicSetPointPCS::breakRampTest()", ipoKinPos);
  IpoKinVel::registerRead(m_handler, &job::SectionNameList::g_geometryPathPCS, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjGeoCyclicSetPointPCS::breakRampTest()", ipoKinVel);
  double oldVel = ipoKinVel->get();
  cmd::KinPose oldKinPose = ipoKinPos->get();
  log(L"\nTry to run runAllJobs() in a loop to move the break ramp ...");
  for ( ; (cnt < MAX_CNT) && (jobRes == job::JobResult::STS_OK); cnt++)
  {
    m_list->resetJobListExecution();
    jobRes = m_list->runAllJobs();
    if (jobRes != job::JobResult::STS_CMD_FINISHED)
    { //check position. Old pos must be smaller then new pos)
      LOG_TEST_RESULT((oldKinPose.m_pose.m_pos.x() < ipoKinPos->get().m_pose.m_pos.x()), L"\n Old postion for X must be smaller than new X position", true);
      LOG_TEST_RESULT((oldKinPose.m_pose.m_ori.z() < ipoKinPos->get().m_pose.m_ori.z()), L"\n Old ori must be smaller than new ori", true);
      LOG_TEST_RESULT((oldKinPose.m_axes[15] < ipoKinPos->get().m_axes[15]), L"\n Old axis postion must be smaller than new axis position", true);
      LOG_TEST_RESULT((oldVel > ipoKinVel->get()), L"\n Old velocity must be smaller than new velocity", true);
      oldKinPose = ipoKinPos->get();
      oldVel = ipoKinVel->get();
    }
  }

  log(L"\nCheck break ramp end conditions...");
  LOG_TEST_RESULT((cnt < MAX_CNT), L"\nTimeout, max execution cycle reached without return value job::JobResult::STS_CMD_FINISHED", true);

  //check end condition. Old positions must be equal to new position
  LOG_TEST_RESULT(math::cmp(oldKinPose.m_pose.m_pos.x(), ipoKinPos->get().m_pose.m_pos.x(), math::CmpType::EQL), L"\n positions must be equal", true);
  LOG_TEST_RESULT(math::cmp(oldKinPose.m_pose.m_ori.z(), ipoKinPos->get().m_pose.m_ori.z(), math::CmpType::EQL), L"\n orientation  must be equal", true);
  LOG_TEST_RESULT(math::cmp(oldKinPose.m_axes[15], ipoKinPos->get().m_axes[15], math::CmpType::EQL), L"\n axis positions must be equal", true);
  LOG_TEST_RESULT(math::cmp(ipoKinVel->get(), 0.0, math::CmpType::EQL, ipo::STD_IPO_EPS_VEL), L"\n velocity must 0.0", true);
  if (syncOutTime != 0.0)
  {
    LOG_TEST_RESULT(cnt, L"\n Number of exec cycles for break ramp with a given time is wrong", ceil(syncOutTime/m_objPtr.get()->getCycleTime()));
  }

  //reset data
  m_cmdData.getRef().m_dTimeSyncIn = 0.0;
  m_cmdData.getRef().m_dTimeSyncOut = 0.0;
  m_objPtr.get()->toIObjKin()->getData()->getVelOverrideData().setOverrideValueUser(1.0);
  m_cmdKinPoseInfo.set({});
  double resetSetpoints[MAX_AXES_PER_KIN] {};
  m_objPtr.get()->toIObjKin()->getData()->setCyclicSetPointPCS(resetSetpoints);
  delete prepList;

  return S_OK;
}
