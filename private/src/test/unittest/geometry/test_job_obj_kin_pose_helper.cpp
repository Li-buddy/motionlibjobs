#include "stdafx.h"
#include "test_job_obj_kin_pose_helper.h"
#include <cmath>

#include "motion/jobs/interface/i_job_list.h"
#include "job/job_list_reentrant.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "motion/jobs/interface/kin_basic_helper.h"
#include "motion/base/utility/fpu_helper.h"

#include "motion/jobs/ext_dep_mgr.h"

REGISTER_TEST(TestJobObjKinPoseHelper);
REGISTER_TEST_TO_GROUP(TestJobObjKinPoseHelper, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinPoseHelper, AutoTest);


using namespace motion::core;
using namespace motion::core::job;
using namespace motion::core::cmd;

HRESULT TestJobObjKinPoseHelper::doInit()
{
  m_objFactory.reset(motion::core::getObjFactory());
  motion::jobs::ObjRegister::registerAllObj(m_objFactory.get());

  IAmCreatable* newObj;

  delete m_handler;
  m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
  m_handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

  delete m_list;
  m_objFactory->createObj("motion::core::JobList", ObjFactoryType::JOB_LIST, newObj);
  m_list = static_cast<motion::core::job::IJobList*>(newObj);

  RETURN_TEST_RESULT(IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjKinPoseHelper::doInit", &m_objPtr), L"registerPublish should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(ICmdPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinPoseHelper::doInit", &m_cmdPtr), L"registerPublish should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(CmdMainDiagnosis::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinPoseHelper::doInit", &m_cmdMainDiag), L"registerPublish should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(KinCmdTargetCOS::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinPoseHelper::doInit", &m_cmdTargetCOS), L"registerPublish should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(KinematicsPos::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinPoseHelper::doInit", &m_currentPosACS), L"registerPublish should return STS_OK.", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(KinematicsPos::registerPublish(m_handler, &SectionNameList::g_geometryOutput, "TestJobObjKinPoseHelper::doInit()", &m_geoIpoPos), L"registerPublish should return STS_OK.", job::JobResult::STS_OK);

  // init slave configuration
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"X", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Y", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Z", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false}};
  m_kinObj.m_master.setSlaveData(slaveData);
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&m_mockObjMgr);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("X", &m_axsObj1);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Y", &m_axsObj2);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Z", &m_axsObj3);
  return S_OK;
}

HRESULT TestJobObjKinPoseHelper::doEnd()
{
  delete m_handler;
  m_handler = nullptr;

  delete m_list;
  m_list = nullptr;

  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("X");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Y");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Z");
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(nullptr);

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjKinPoseHelper::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjKinPoseHelper Test -------</b></BLUE>\n");

  res |= simpleTest( );
  res |= errorTest();
  res |= runJobTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjKinPoseHelper::simpleTest()
{
  log(L"\n\n<u>Simple test for JobObjKinPoseHelper:</u>");

  job::JobObjKinPoseHelper kinPoseHelper;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(kinPoseHelper.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto kinPoseHlp = kinPoseHelper.createNew( );
  LOG_TEST_RESULT_SET_PTR(kinPoseHlp, L"\nExpected set pointer!" );
  delete kinPoseHlp;

  log(L"\nTry run getID()...");
  const char* id = kinPoseHelper.getID();
  if ( strcmp(id, "motion::core::job::JobObjKinPoseHelper") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjKinPoseHelper, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(kinPoseHelper.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(kinPoseHelper.copyToInsertCmd(), L"Command should return false", false);

  log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(kinPoseHelper.getJobString().c_str()).c_str());

  log(L"\nTry run copyOutputs() ...");
  job::JobObjKinPoseHelper kinPoseHelperChild;
  RETURN_TEST_RESULT(kinPoseHelper.copyOutputs(static_cast<job::IJobObject*>(&kinPoseHelperChild)), L"Command should return STS_OK.", job::JobResult::STS_OK);



  return S_OK;
}

HRESULT TestJobObjKinPoseHelper::errorTest()
{

  log(L"\n\n<u>Error test for JobObjKinPoseHelper:</u>");

  job::JobObjKinPoseHelper kinPoseHelper;

  LOG_TEST_RESULT(kinPoseHelper.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_RESULT(kinPoseHelper.registerOutputs(nullptr), L"Command should return STS_OK.", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_RESULT(kinPoseHelper.registerInputs(nullptr), L"Command should return STS_OK.", job::JobResult::ERR_INVALID_POINTER);

  LOG_TEST_RESULT(kinPoseHelper.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(kinPoseHelper.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);
  return S_OK;

}

HRESULT TestJobObjKinPoseHelper::runJobTest()
{

  log(L"\n\n<u>Test run jobs for JobObjKinPoseHelper:</u>");

  job::JobObjKinPoseHelper kinPoseHelper;

  log(L"\naddJobsToJoblist...");
  LOG_TEST_RESULT(kinPoseHelper.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(kinPoseHelper.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(kinPoseHelper.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(kinPoseHelper.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  // run the jobs
  LOG_TEST_RESULT(JointTrafoCapabilities::registerReadMutable(m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinPoseHelper::runJobTest", m_capabilities), L"registerReadMutable should return STS_OK.", job::JobResult::STS_OK);

  {
    log(L"\nrun jobList for test kinPoseInfo...");
    // write mutable output of job
    m_capabilities->getRef().m_capAll[0] = {PosCap::POS_3D, PosCap::POS_3D, OriCap::ORI_3D, OriCap::ORI_3D};
    m_capabilities->getRef().m_capAll[1] = {PosCap::POS_3D, PosCap::POS_3D, OriCap::ORI_3D, OriCap::ORI_3D};
    m_capabilities->getRef().m_capAll[2] = {PosCap::POS_3D, PosCap::POS_3D, OriCap::ORI_3D, OriCap::ORI_3D};

    for (std::uint8_t i = 0; i < MAX_AXES_PER_KIN; i++)
    {
      m_capabilities->getRef().m_jointTrafoAxes[i] = motion::core::joint_trafo::AxisJntTrafoAssign::BASE;
    }

    m_list->resetJobListExecution();
    LOG_TEST_RESULT(m_list->runAllJobs(), L"unexpected return value", JobResult::STS_OK);

    const KinPoseInfoJD* cmdKinPoseInfo {}; ///< kinPoseInfo current command
    LOG_TEST_RESULT(motion::core::KinPoseInfoJD::registerRead(m_handler, &SectionNameList::g_getAbsEndPos, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinPoseHelper::runJobTest", cmdKinPoseInfo), L"Command should return STS_OK.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_posCap, L"unexpected PosCap in kinPoseInfoJD", PosCap::POS_3D);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_oriCap, L"unexpected OriCap in kinPoseInfoJD", OriCap::ORI_3D);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_COS, L"unexpected COS in kinPoseInfoJD", CoordSys::PCS);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_axisInfo[0], L"unexpected axis in kinPoseInfoJD", cmd::AxisInfo::TRAFO_MEMBER);

    const motion::core::IGeometryReadPtr* iGeoReadItfPtr {};  // (INPUT) geometry interface for only read access to all geometry data
    LOG_TEST_RESULT(IGeometryReadPtr::registerRead(m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinPoseHelper::runJobTest", iGeoReadItfPtr), L"registerReadMutable should return STS_OK.", job::JobResult::STS_OK);
    auto kinPoseInfo = iGeoReadItfPtr->get()->getKinPoseInfo();
    ::motion::core::cmd::KinPoseInfo expKinPoseInfo {{}, {}, {}, CoordSys::PCS}; //a empty kinPoseInfo with PCS CoordSystem is expected
    LOG_TEST_RESULT(std::memcmp(&kinPoseInfo, &expKinPoseInfo, sizeof(kinPoseInfo)), L"unexpected kinPoseInfo", 0);

    const motion::core::KinCapabilities* kinCapabilities {}; // (INPUT) resulting capabilities of the kinematics
    LOG_TEST_RESULT(KinCapabilities::registerRead(m_handler, &job::SectionNameList::g_getAbsEndPos, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinPoseHelper::runJobTest", kinCapabilities), L"registerReadMutable should return STS_OK.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(kinCapabilities->get().m_posCap, L"unexpected posCap in kinCapabilities", PosCap::POS_3D);
    LOG_TEST_RESULT(kinCapabilities->get().m_oriCap, L"unexpected oriCap in kinCapabilities", OriCap::ORI_3D);

  }

  {
    // write mutable output of job
    m_capabilities->getRef().m_capAll[0] = {PosCap::POS_XY, PosCap::POS_XY, OriCap::ORI_1A_Z, OriCap::ORI_1A_Z};
    m_capabilities->getRef().m_capAll[1] = {PosCap::POS_XY, PosCap::POS_XY, OriCap::ORI_1A_Z, OriCap::ORI_1A_Z};
    m_capabilities->getRef().m_capAll[2] = {PosCap::POS_XY, PosCap::POS_XY, OriCap::ORI_1A_Z, OriCap::ORI_1A_Z};

    m_list->resetJobListExecution();
    LOG_TEST_RESULT(m_list->runAllJobs(), L"unexpected return value", JobResult::STS_OK);

    const KinPoseInfoJD* cmdKinPoseInfo {}; ///< kinPoseInfo current command
    LOG_TEST_RESULT(motion::core::KinPoseInfoJD::registerRead(m_handler, &SectionNameList::g_getAbsEndPos, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinPoseHelper::runJobTest", cmdKinPoseInfo), L"Command should return STS_OK.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_posCap, L"unexpected PosCap in kinPoseInfoJD", PosCap::POS_XY);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_oriCap, L"unexpected OriCap in kinPoseInfoJD", OriCap::ORI_1A_Z);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_COS, L"unexpected COS in kinPoseInfoJD", CoordSys::PCS);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_axisInfo[0], L"unexpected axis in kinPoseInfoJD", cmd::AxisInfo::TRAFO_MEMBER);

    const motion::core::IGeometryReadPtr* iGeoReadItfPtr {}; // (INPUT) geometry interface for only read access to all geometry data
    LOG_TEST_RESULT(IGeometryReadPtr::registerRead(m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinPoseHelper::runJobTest", iGeoReadItfPtr), L"registerReadMutable should return STS_OK.", job::JobResult::STS_OK);
    auto kinPoseInfo = iGeoReadItfPtr->get()->getKinPoseInfo();
    ::motion::core::cmd::KinPoseInfo expKinPoseInfo {{}, {}, {}, CoordSys::PCS}; //a empty kinPoseInfo with PCS CoordSystem is expected
    LOG_TEST_RESULT(std::memcmp(&kinPoseInfo, &expKinPoseInfo, sizeof(kinPoseInfo)), L"unexpected kinPoseInfo", 0);

    const motion::core::KinCapabilities* kinCapabilities {}; // (INPUT) resulting capabilities of the kinematics
    LOG_TEST_RESULT(KinCapabilities::registerRead(m_handler, &job::SectionNameList::g_getAbsEndPos, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinPoseHelper::runJobTest", kinCapabilities), L"registerReadMutable should return STS_OK.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(kinCapabilities->get().m_posCap, L"unexpected posCap in kinCapabilities", PosCap::POS_XY);
    LOG_TEST_RESULT(kinCapabilities->get().m_oriCap, L"unexpected oriCap in kinCapabilities", OriCap::ORI_1A_Z);
  }

  {
    // write mutable output of job
    m_capabilities->getRef().m_capAll[0] = {PosCap::NO_POS, PosCap::NO_POS, OriCap::ORI_1A_Z, OriCap::ORI_1A_Z};
    m_capabilities->getRef().m_capAll[1] = {PosCap::NO_POS, PosCap::NO_POS, OriCap::ORI_1A_Z, OriCap::ORI_1A_Z};
    m_capabilities->getRef().m_capAll[2] = {PosCap::NO_POS, PosCap::NO_POS, OriCap::ORI_1A_Z, OriCap::ORI_1A_Z};

    m_list->resetJobListExecution();
    LOG_TEST_RESULT(m_list->runAllJobs(), L"unexpected return value", JobResult::ERR_FKT_NOT_SUPPORTED);

    const KinPoseInfoJD* cmdKinPoseInfo {}; ///< kinPoseInfo current command
    LOG_TEST_RESULT(motion::core::KinPoseInfoJD::registerRead(m_handler, &SectionNameList::g_getAbsEndPos, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinPoseHelper::runJobTest", cmdKinPoseInfo), L"Command should return STS_OK.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(cmdKinPoseInfo->get().m_posCap, L"unexpected PosCap in kinPoseInfo", PosCap::NO_POS);
  }

  {
    log(L"\nTest check resulting kinPoseCapACS ...");
    const KinPoseCapACSJD* kinPoseCapACS {};
    LOG_TEST_FAILED(KinPoseCapACSJD::registerRead(m_handler, &SectionNameList::g_initPrep, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinCommon::doGoodTest( )", kinPoseCapACS), L"\nCan't read input");
    LOG_TEST_RESULT(kinPoseCapACS->get().m_posCap, L"\nUnexpected position capability!", cmd::PosCap::NO_POS);
    LOG_TEST_RESULT(kinPoseCapACS->get().m_oriCap, L"\nUnexpected orientation capability!", cmd::OriCap::NO_ORI);
    cmd::AxisInfo axsCapExp[MAX_AXES_PER_KIN] {cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::LIN_AXIS, cmd::AxisInfo::NOT_ASSIGNED};
    for (size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
    {
      LOG_TEST_RESULT(kinPoseCapACS->get().m_axsCap[i], L"\nUnexpected axis capability", axsCapExp[i]);
    }
  }

  {
    job::JobListReentrant fwdTrafoJobList;
    job::JobListReentrant bwdTrafoJobList;
    RETURN_TEST_FAILED(kinPoseHelper.addJobsToJoblist(&fwdTrafoJobList, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"\n Can't add forward trafo jobs!");
    RETURN_TEST_FAILED(kinPoseHelper.addJobsToJoblist(&bwdTrafoJobList, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"\nCan't add backward trafo jobs!");

    // create context for forward and backward trafo
    cmd::KinPose pos = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0.0, 0.0, 0.0, 0.0, 180.0 - 1.0E14, -180.0 + 1.0E14, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    KinematicsPos input(pos);
    KinematicsPos work(pos);
    job::JobListContext context;
    context.m_input = &input;
    context.m_work = &work;

    log(L"\nRun forward trafo joblist...");
    LOG_TEST_RESULT(fwdTrafoJobList.runAllJobs(context), L"\nCan't run all jobs!", job::JobResult::STS_OK);

    pos = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0.0, 0.0, 0.0, 0.0, -1.0E14, -90.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    input.set(pos);
    work.set(pos);
    log(L"\nRun backward trafo joblist...");
    LOG_TEST_RESULT(bwdTrafoJobList.runAllJobs(context), L"\nCan't run all jobs!", job::JobResult::STS_OK);
  }
  return S_OK;
}
