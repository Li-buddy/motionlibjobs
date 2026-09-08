#include "stdafx.h"
#include "test_job_obj_tool_lengths.h"
#include <cmath>

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "tool/job_obj_tool_lengths.h"

#include "motion/kinematics/interface/euler_angle.h"
#include "motion/kinematics/interface/orientation.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/jobs/mockup/mock_tool_select.h"

REGISTER_TEST(TestJobObjToolLengths);
REGISTER_TEST_TO_GROUP(TestJobObjToolLengths, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjToolLengths, AutoTest);


using namespace motion::core;

const double testAngle = -45.0 * math::DEG_TO_RAD;
// rotation -45 degree around y-axis
const Eigen::Quaterniond testOri = Eigen::Quaterniond(Eigen::AngleAxisd(testAngle, Eigen::Vector3d::UnitY()));

const double testOffsetX = 1;
const double testOffsetY = 2;
const double testOffsetZ = 10;

const Eigen::Vector3d testOffset = Eigen::Vector3d(testOffsetX, testOffsetY, testOffsetZ);

// tool offset position must be taken with the minus sign
const double rotatedX =  testOffsetX * cos(testAngle) + testOffsetZ * sin(testAngle);
const double rotatedY =  testOffsetY;
const double rotatedZ = -testOffsetX * sin(testAngle) + testOffsetZ * cos(testAngle);

// 120 degree rotation around main diagonal
const Eigen::Quaterniond testOri120 = Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5);


const std::vector<TestJobObjToolLengths::TestData> TestJobObjToolLengths::s_fwdTrafoTestData {
  // name of testcase,      rotCap,                rotation,          offset,            posCap,                  oriCap,                inputPose,                                    expOutputPose
  //                                                                                                                                                                                                               
  { L"1. simple tool corr", cmd::OriCap::ORI_3D,   {1, 0, 0, 0},      {-1, -2, -3},      cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{{10, 20, 30}, {1, 0, 0, 0}}, {1, 2}},       {{{11, 22, 33}, {1, 0, 0, 0}}, {1, 2}}},
  { L"2. POS_Z",            cmd::OriCap::ORI_3D,   {1, 0, 0, 0},      {-1, -2, -3},      cmd::PosCap::POS_Z,      cmd::OriCap::ORI_3D,   {{{10, 20, 30}, {1, 0, 0, 0}}, {1, 2}},       {{{10, 20, 33}, {1, 0, 0, 0}}, {1, 2}}},
  { L"3. rotated pose",     cmd::OriCap::NO_ORI,   {1, 0, 0, 0},      testOffset,        cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{{0, 0, 0}, testOri}, {}},                   {{{-rotatedX, -rotatedY, -rotatedZ}, testOri}, {}}},
  { L"4. rotated flange",   cmd::OriCap::ORI_3D,   testOri,           testOffset,        cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{testOffset, testOri}, {}},                  {{{0, 0, 0}, {1, 0, 0, 0}}, {}}},
  { L"5. rotated in 3D",    cmd::OriCap::ORI_3D,   testOri120,        testOffset,        cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{{0, 0, 0}, {1, 0, 0, 0}}, {}},              {{{-testOffsetY, -testOffsetZ, -testOffsetX}, {-0.5, -0.5, -0.5, -0.5}}, {}}},
  { L"6. rotZ ORI_1A_Z",    cmd::OriCap::NO_ORI,   {1, 0, 0, 0},      {-1, -2, -3},      cmd::PosCap::POS_3D,     cmd::OriCap::ORI_1A_Z, {{{10, 20, 30}, {cos(testAngle), 0, 0, cos(testAngle)}}, {1, 2}}, {{{8, 21, 33}, {0.707107, 0, 0, 0.707107}}, {1, 2}}},
}; 

const std::vector<TestJobObjToolLengths::TestData> TestJobObjToolLengths::s_bwdTrafoTestData {
  // name of testcase,      rotCap,                rotation,          offset,            posCap,                  oriCap,                inputPose,                                    expOutputPose
  //                                                                                                                                                                                                                
  { L"1. simple tool corr", cmd::OriCap::ORI_3D,   {1, 0, 0, 0},      {-1, -2, -3},      cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{{10, 20, 30}, {1, 0, 0, 0}}, {2, 1}},       {{{9, 18, 27}, {1, 0, 0, 0}}, {2, 1}}},
  { L"2. POS_Z",            cmd::OriCap::ORI_3D,   {1, 0, 0, 0},      {-1, -2, -3},      cmd::PosCap::POS_Z,      cmd::OriCap::ORI_3D,   {{{10, 20, 30}, {1, 0, 0, 0}}, {}},           {{{10,20, 27}, {1, 0, 0, 0}}, {}}},
  { L"3. rotated pose",     cmd::OriCap::NO_ORI,   {1, 0, 0, 0},      testOffset,        cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{{0, 0, 0}, testOri},         {}},           {{{rotatedX, rotatedY, rotatedZ}, testOri}, {}}},
  { L"4. rotated flange",   cmd::OriCap::ORI_3D,   testOri,           testOffset,        cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{{0, 0, 0}, {1, 0, 0, 0}}, {}},              {{testOffset, testOri},        {}}},
  { L"5. rotated in 3D",    cmd::OriCap::ORI_3D,   testOri120,        testOffset,        cmd::PosCap::POS_3D,     cmd::OriCap::ORI_3D,   {{{0, 0, 0}, {1, 0, 0, 0}}, {}},              {{{testOffsetX, testOffsetY, testOffsetZ}, {0.5, 0.5, 0.5, 0.5}}, {}}},
  { L"6. rotZ ORI_1A_Z",    cmd::OriCap::NO_ORI,   {1, 0, 0, 0}, {-1, -2, -3},           cmd::PosCap::POS_3D,     cmd::OriCap::ORI_1A_Z, {{{10, 20, 30}, {cos(testAngle), 0, 0, cos(testAngle)}}, {1, 2}}, {{{12, 19, 27}, {0.707107, 0, 0, 0.707107}}, {1, 2}}},

};

HRESULT TestJobObjToolLengths::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjToolLengths Test -------</b></BLUE>");

  res |= testRegister( );
  res |= simpleTest( );
  res |= doFwdTrafoTests();
  res |= doBwdTrafoTests();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>");

  return res;
}

HRESULT TestJobObjToolLengths::testRegister( )
{
  HRESULT res = S_OK;

  job::JobObjToolLengths jobObj;
  motion::core::cmd::OptTLD  dataContainer;
  jobObj.setJobData(&dataContainer);
  test::MockJobList joblist;

  {
    log(L"\n<BLUE><b>------- Tool Lengths Test -------</b></BLUE>");

    log(L"\nTry run addJobsToJoblist() for joblist type geometry ...");
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"joblist should be added to geometry section.", job::JobResult::STS_OK);
    
    log(L"\nTry run addJobsToJoblist() for joblist type backward transformation ...");
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"joblist should be added to backward trafo section.", job::JobResult::STS_OK);

    log(L"\nTry run addJobsToJoblist() for joblist type geometry ...");
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"joblist should be added to forward trafo section.", job::JobResult::STS_OK);
  }

  log(L"\n------- Test some error handling ---------\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( jobObj.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT( jobObj.addJobsToJoblist(&joblist, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT( jobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT( jobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( jobObj.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( jobObj.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    job::JobDataHandler handler;
    
    

    log( L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)..." );
    LOG_TEST_RESULT( jobObj.registerInputs( &handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    motion::core::KinematicsPos kinPos;
    RETURN_TEST_FAILED( KinematicsPos::registerPublish( &handler, &job::SectionNameList::g_objData, "TestJobObjToolLengths (not really written)", &kinPos ), L"\nCan't register output KinematicsPos" );
    KinCapabilities capabilities;
    RETURN_TEST_FAILED( KinCapabilities::registerPublish( &handler, &job::SectionNameList::g_getAbsEndPos, "TestJobObjToolLengths", &capabilities), L"\nCan't register mutable output KinCapabilities");

    log(L"\nTry run registerInputs() without given tool name but with given toolDataIF (should return STS_OK)...");
    test::MockToolSelect mockToolSelect;
    IToolSelectPtr toolDataIF(&mockToolSelect);
    RETURN_TEST_FAILED(IToolSelectPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjToolLengths", &toolDataIF), L"\nCan't register tool data interface");
    LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

    log(L"\nTry run registerInputs() with given tool name (should return STS_OK)...");
    dataContainer.getRef().m_orgSetName = "Dummy";
    jobObj.setJobData(&dataContainer);
    LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  {
    // register outputs test cases
    job::JobDataHandler handler;

    log(L"\nTry run registerOutputs() with valid job data handler (should return STS_OK)...");
    LOG_TEST_RESULT(jobObj.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjToolLengths::simpleTest()
{
  log(L"\n\n<u>Simple test:</u>");

  job::JobObjToolLengths jobObj;

  log(L"\nTry run setJobData() with nullptr should always return ERR_INVALID_PARAMETER...");
  RETURN_TEST_RESULT( jobObj.setJobData(nullptr), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER );

  log( L"\nTry run createNew()..." );
  auto dummy = jobObj.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = jobObj.getID();
  if (strcmp(id, "motion::core::job::JobObjToolLengths") != 0)
  {
    error(L"getID() returned wrong ID for JobObjToolLengths, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = jobObj.getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(jobObj.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(jobObj.copyToInsertCmd(), L"Command should return true", true);

  motion::core::cmd::OptTLD  opt;
  opt.getRef().m_orgSetName = "SuperCool!";
  log(L"\nSet job data and read it back...");
  LOG_TEST_RESULT(jobObj.setJobData(&opt), L"Command should return STS_OK.", job::JobResult::STS_OK);
  auto container = jobObj.getJobData();
  auto jobData = motion::core::cmd::OptTLD::safeCast(container);
  LOG_TEST_RESULT_SET_PTR(jobData, L"Pointer must be valid!");
  LOG_TEST_RESULT_STRING(jobData->get().m_orgSetName, L"Commanded value should be \'SuperCool!\'", "SuperCool!");

  return S_OK;
}

HRESULT TestJobObjToolLengths::doFwdTrafoTests()
{
  log(L"\n\n<u>Forward transformation tests:</u>");
  HRESULT res = S_OK;

  for (const auto& test : s_fwdTrafoTestData)
  {
    res |= doSingleFwdTrafoTest(test);
  }

  return res;
}

HRESULT TestJobObjToolLengths::doBwdTrafoTests()
{
  log(L"\n\n<u>Backward transformation tests:</u>");
  HRESULT res = S_OK;

  for (const auto& test : s_bwdTrafoTestData)
  {
    res |= doSingleBwdTrafoTest(test);
  }

  return res;
}

HRESULT TestJobObjToolLengths::doSingleFwdTrafoTest(const TestData& test)
{
  HRESULT res = S_OK;

  log(L"\n\ntest case %ls...", test.m_name);

  job::JobObjToolLengths jobObj;
  job::JobList jobList;
  motion::core::cmd::OptTLD  dataContainer;
  motion::core::cmd::OptionTLDT* toolValues = &dataContainer.getRef();

  log(L"\nInit tool data..");
  toolValues->m_rotationCap = test.m_rotCap;
  toolValues->m_offset = test.m_offset;
  toolValues->m_rotation = test.m_rotation;
  toolValues->m_rotation.normalize();
  toolValues->m_orgSetName = "Dummy";
  jobObj.setJobData(&dataContainer);

  // define some necessary outputs in register them as inputs of the job object
  job::JobDataHandler handler;
  motion::core::KinematicsPos kinPos {};
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjToolLengths (not really written)", &kinPos), L"\nCan't register output KinematicsPos");
  KinCapabilities capabilities;
  RETURN_TEST_FAILED(KinCapabilities::registerPublish(&handler, &job::SectionNameList::g_getAbsEndPos, "TestJobObjToolLengths", &capabilities), L"\nCan't register mutable output KinCapabilities");
  LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  // write inputs
  capabilities.getRef().m_posCap = test.m_posCap;
  capabilities.getRef().m_oriCap = test.m_oriCap;

  // Normalize orientations of test data (quaternions)
  cmd::KinPose inpPose = test.m_inpPose;
  inpPose.m_pose.m_ori.normalize();
  cmd::KinPose expPose = test.m_expOutPose;
  expPose.m_pose.m_ori.normalize();

  // create context for forward and backward trafo
  KinematicsPos input(inpPose);
  KinematicsPos work(inpPose);
  AddDataForTrafoJobListJD addData(USE_ACTIVE_CAPABILITY); // use given active capability
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;
  context.m_addData = &addData;

  test::MockJobListReentrantRun fwdJoblist;
  jobObj.addJobsToJoblist(&fwdJoblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO);
  test::MockJobListReentrantRun bwdJoblist;
  jobObj.addJobsToJoblist(&bwdJoblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO);

  // do forward transformation and check result.
  log(L"\nCalculate forward trafo..");
  RETURN_TEST_RESULT(fwdJoblist.runAllJobs(context), L"Forward trafo failed!", job::JobResult::STS_OK);
  log(L"\nCompare expOutPose and forward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(work.getRef(), expPose, 1E-9), L"Wrong result of forward trafo!",S_OK);

  // do backward calculation with output of forward calculation and check result
  // should be identical with original input
  input = work;
  log(L"\nCalculate backward trafo with the output of the forward trafo..");
  RETURN_TEST_RESULT(bwdJoblist.runAllJobs(context), L"backward trafo failed!", job::JobResult::STS_OK);
  log(L"\nCompare inpPose and backward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(work.getRef(), inpPose, 1E-9), L"Wrong result of backward trafo!", S_OK);

  return res;
}

HRESULT TestJobObjToolLengths::doSingleBwdTrafoTest(const TestData& test)
{
  HRESULT res = S_OK;

  log(L"\n\ntest case %ls...", test.m_name);

  job::JobObjToolLengths jobObj;
  job::JobList jobList;
  motion::core::cmd::OptTLD  dataContainer;
  motion::core::cmd::OptionTLDT* toolValues = &dataContainer.getRef();

  log(L"\nInit tool data..");
  toolValues->m_rotationCap = test.m_rotCap;
  toolValues->m_offset = test.m_offset;
  toolValues->m_rotation = test.m_rotation;
  toolValues->m_rotation.normalize();
  toolValues->m_orgSetName = "Dummy";
  jobObj.setJobData(&dataContainer);

  // define some necessary outputs in register them as inputs of the job object
  job::JobDataHandler handler;
  motion::core::KinematicsPos kinPos {};
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjToolLengths (not really written)", &kinPos), L"\nCan't register output KinematicsPos");
  KinCapabilities capabilities;
  RETURN_TEST_FAILED(KinCapabilities::registerPublish(&handler, &job::SectionNameList::g_getAbsEndPos, "TestJobObjToolLengths", &capabilities), L"\nCan't register mutable output KinCapabilities");
  LOG_TEST_RESULT(jobObj.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  // write inputs
  capabilities.getRef().m_posCap = test.m_posCap;
  capabilities.getRef().m_oriCap = test.m_oriCap;

  // Normalize orientattions of test data (quaternions)
  cmd::KinPose inpPose = test.m_inpPose;
  inpPose.m_pose.m_ori.normalize();
  cmd::KinPose expPose = test.m_expOutPose;
  expPose.m_pose.m_ori.normalize();

  // create context for forward and backward trafo
  KinematicsPos input(inpPose);
  KinematicsPos work(inpPose);
  AddDataForTrafoJobListJD addData(USE_ACTIVE_CAPABILITY); // use given active capability
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;
  context.m_addData = &addData;

  test::MockJobListReentrantRun fwdJoblist;
  jobObj.addJobsToJoblist(&fwdJoblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO);
  test::MockJobListReentrantRun bwdJoblist;
  jobObj.addJobsToJoblist(&bwdJoblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO);

  // do backward transformation and check result.
  log(L"\nCalculate backward trafo..");
  RETURN_TEST_RESULT(bwdJoblist.runAllJobs(context), L"backward trafo failed!", job::JobResult::STS_OK);
  log(L"\nCompare expOutPose and backward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(work.getRef(), expPose, 1E-9), L"Wrong result of forward trafo!", S_OK);

  // do forward calculation with output of backward calculation and check result
  // should be identical with original input
  input = work;
  log(L"\nCalculate forward trafo with the output of the forward trafo..");
  RETURN_TEST_RESULT(fwdJoblist.runAllJobs(context), L"forward trafo failed!", job::JobResult::STS_OK);
  log(L"\nCompare inpPose and forward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(work.getRef(), inpPose, 1E-9), L"Wrong result of forward trafo!", S_OK);

  return res;
}

HRESULT TestJobObjToolLengths::compareKinPoses(const cmd::KinPose& kinPose1, const cmd::KinPose& kinPose2, double eps)
{
  HRESULT res = S_OK;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    double delta = fabs(kinPose1.m_axes[i] - kinPose2.m_axes[i]);
    if (delta > eps)
    {
      error(L"Not exptected value for m_axes at index %d. calcPos=%f expPos=%f", i, kinPose1.m_axes[i], kinPose2.m_axes[i]);
      res = E_FAIL;
      break;
    }
  }

  for (std::uint32_t i = 0; i < MAX_POS_CRDS; i++)
  {
    double delta = fabs(kinPose1.m_pose.m_pos[i] - kinPose2.m_pose.m_pos[i]);
    if (delta > eps)
    {
      error(L"Not exptected value for m_pos at index %d. calcPos=%f expPos=%f", i, kinPose1.m_pose.m_pos[i], kinPose2.m_pose.m_pos[i]);
      res = E_FAIL;
      break;
    }
  }

  for (std::uint32_t i = 0; i < MAX_ORI_CRDS; i++)
  {
    double delta = fabs(kinPose1.m_pose.m_ori.coeffs()[i] - kinPose2.m_pose.m_ori.coeffs()[i]);
    if (delta > eps)
    {
      error(L"Not exptected value for m_ori at index %d. calcPos=%f expPos=%f", i, kinPose1.m_pose.m_ori.coeffs()[i], kinPose2.m_pose.m_ori.coeffs()[i]);
      res = E_FAIL;
      break;
    }
  }

  return res;
}
