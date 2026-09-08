#include "stdafx.h"
#include "test_job_obj_cos_pos.h"
#include <cmath>

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_cos_pos.h"
#include "geometry/job_obj_blending.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/jobs/mockup/mock_cmd_kin.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/kinematics/defines/joint_trafo_defs_sdk_basic.h"

REGISTER_TEST(TestJobObjCosPos);
REGISTER_TEST_TO_GROUP(TestJobObjCosPos, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjCosPos, AutoTest);

# define NO_AXIS_ASSIGNED  \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED, \
         motion::core::joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED


using namespace motion::core::cmd;

const std::vector<TestJobObjCosPos::TestData> TestJobObjCosPos::s_testData{
// name                m_sectionPublished
  //                   v p  publish COS section position
  { L"Acs 1,2,3",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} } },
  // expected kin pos  mcs            wcs            pcs
                     { 1.0,2.0,3.0},{ 1.0,2.0,3.0},{ 1.0,2.0,3.0}, CoordSys::PCS, OriCap::NO_ORI, false, 0},
  
  { L"Mcs 4,5,6",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} }},
  // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 4.0,5.0,6.0},{ 4.0,5.0,6.0}, CoordSys::PCS, OriCap::NO_ORI, false, 0 },
  { L"Wcs 7,8,9",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} }},
  // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 7.0,8.0,9.0}, CoordSys::PCS, OriCap::NO_ORI, false, 0},
  { L"Pcs 3,2,1",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathPCS},{ 3.0,2.0,1.0} }},
  // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 3.0,2.0,1.0}, CoordSys::PCS, OriCap::NO_ORI, false, 0 },
  { L"Pcs 3,2,1 with blending",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
    { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
    { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} },
    { {&motion::core::job::SectionNameList::g_geometryPathPCS},{ 3.0,2.0,1.0} }},
  // expected kin pos  mcs            wcs            pcs
                       { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 3.0,2.0,1.0}, CoordSys::PCS, OriCap::NO_ORI, true, 0 },
  { L"Acs 1,2,3,DirAbs",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} } },
  // expected kin pos  mcs            wcs            pcs
                     { 1.0,2.0,3.0},{ 1.0,2.0,3.0},{ 1.0,2.0,3.0}, CoordSys::ACS, OriCap::NO_ORI, false, 0 },
  
  { L"Mcs 4,5,6,DirRel",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} }},
                       // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 4.0,5.0,6.0},{ 4.0,5.0,6.0}, CoordSys::ACS, OriCap::NO_ORI, false, 0 },
  { L"Wcs 7,8,9,DirAbs",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} }},
                       // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 7.0,8.0,9.0}, CoordSys::ACS, OriCap::NO_ORI, false, 0 },
  { L"Pcs 3,2,1,DirRel",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathPCS},{ 3.0,2.0,1.0} }},
                       // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 3.0,2.0,1.0}, CoordSys::ACS, OriCap::NO_ORI, false, 0 },


// pose test
  { L"Acs 1,2,3",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} } },
  // expected kin pos  mcs            wcs            pcs
                     { 1.0,2.0,3.0},{ 1.0,2.0,3.0},{ 1.0,2.0,3.0}, CoordSys::PCS, OriCap::ORI_3D, false, 1},
  
  { L"Mcs 4,5,6",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} }},
  // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 4.0,5.0,6.0},{ 4.0,5.0,6.0}, CoordSys::PCS, OriCap::ORI_3D, false, 1 },
  { L"Wcs 7,8,9",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} }},
  // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 7.0,8.0,9.0}, CoordSys::PCS, OriCap::ORI_3D, false, 1},
  { L"Pcs 3,2,1",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathPCS},{ 3.0,2.0,1.0} }},
  // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 3.0,2.0,1.0}, CoordSys::PCS, OriCap::ORI_3D, false, 1 },
  { L"Pcs 3,2,1 with blending",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
    { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
    { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} },
    { {&motion::core::job::SectionNameList::g_geometryPathPCS},{ 3.0,2.0,1.0} }},
  // expected kin pos  mcs            wcs            pcs
                       { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 3.0,2.0,1.0}, CoordSys::PCS, OriCap::ORI_3D, true, 1 },
  { L"Acs 1,2,3,DirAbs",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} } },
  // expected kin pos  mcs            wcs            pcs
                     { 1.0,2.0,3.0},{ 1.0,2.0,3.0},{ 1.0,2.0,3.0}, CoordSys::ACS, OriCap::ORI_3D, false, 1 },
  
  { L"Mcs 4,5,6,DirRel",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} }},
                       // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 4.0,5.0,6.0},{ 4.0,5.0,6.0}, CoordSys::ACS, OriCap::ORI_3D, false, 1 },
  { L"Wcs 7,8,9,DirAbs",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} }},
                       // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 7.0,8.0,9.0}, CoordSys::ACS, OriCap::ORI_3D, false, 1 },
  { L"Pcs 3,2,1,DirRel",    { { {&motion::core::job::SectionNameList::g_execGeometry},{ 1.0,2.0,3.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathMCS},{ 4.0,5.0,6.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathWCS},{ 7.0,8.0,9.0} },
                       { {&motion::core::job::SectionNameList::g_geometryPathPCS},{ 3.0,2.0,1.0} }},
                       // expected kin pos  mcs            wcs            pcs
                     { 4.0,5.0,6.0},{ 7.0,8.0,9.0},{ 3.0,2.0,1.0}, CoordSys::ACS, OriCap::ORI_3D, false, 1 }



};


using namespace motion::core;



HRESULT TestJobObjCosPos::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjCosPos Test -------</b></BLUE>");

  res |= testRegisterFails( );
  res |= simpleTest( );
  for (const auto& testCase : s_testData)
  {
    res |= updateKinDataTest (testCase);
  }
  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>");
  res |= testFwdTrafoDiagnosis();
  return res;
}

HRESULT TestJobObjCosPos::testRegisterFails( )
{
  HRESULT res = S_OK;

  job::JobObjCosPos cos;
  job::JobList jobList;
  test::MockJobList joblist;

  log (L"\n<BLUE><b>------- CosPos:  register Test -------</b></BLUE>");
  log (L"\nTry run addJobsToJoblist() to  execution section (should return STS_OK)...");
  LOG_TEST_RESULT (cos.addJobsToJoblist (&jobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"joblist should be added to execution section.", job::JobResult::STS_OK);


  log(L"\n------- Test some error handling ---------\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( cos.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT( cos.addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() to preparation (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT( cos.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::STS_OK);

  log (L"\nTry run addJobsToJoblist() to geometry (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT (cos.addJobsToJoblist (&joblist, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log (L"\nTry run addJobsToJoblist() to bwdtrafo (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT (cos.addJobsToJoblist (&joblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log (L"\nTry run addJobsToJoblist() to fwdtrafo (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT (cos.addJobsToJoblist (&joblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);


  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( cos.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( cos.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry to read the parameters of the JobObject (should return nullptr)...");
  LOG_TEST_RESULT_PTR( cos.getJobData(), L"Command should return nullptr", nullptr);

  {
    // register inputs test cases
    job::JobDataHandler handler;

    log( L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)..." );
    LOG_TEST_RESULT( cos.registerInputs( &handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    motion::core::ObjKinData kinData;
    RETURN_TEST_FAILED (ObjKinData::registerPublish (&handler, &job::SectionNameList::g_objData, "TestJobObjCosPos (not really written)", &kinData), L"\nCan't register output KinData");

    log (L"\nTry run registerInputs() without CmdPtr (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT (cos.registerInputs (&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    motion::core::ICmdPtr iCmdPtr;
    RETURN_TEST_FAILED (motion::core::ICmdPtr::registerPublish (&handler, &motion::core::job::SectionNameList::g_cmdData, "TestJobObjCosPos (not really written)", &iCmdPtr), L"\nCan't register output iCmd");
    
    log (L"\nTry run registerInputs() without ObjPtr (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT (cos.registerInputs (&handler), L"Command should return STS_OK.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    motion::core::IObjPtr iObjPtr;
    RETURN_TEST_FAILED(motion::core::IObjPtr::registerPublish(&handler, &motion::core::job::SectionNameList::g_objData, "TestJobObjCosPos (not really written)", &iObjPtr), L"\nCan't register output iObj");

    log(L"\nTry run registerInputs() with only KinData output defined (should return STS_OK)...");
    LOG_TEST_RESULT(cos.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

    motion::core::KinematicsPos kinPos;
    RETURN_TEST_FAILED( KinematicsPos::registerPublish( &handler, &job::SectionNameList::g_geometryACSReady, "TestJobObjCosPos (not really written)", &kinPos ), L"\nCan't register output KinematicsPos" );

    log(L"\nTry run registerInputs() with only some outputs defined (should return STS_OK)...");
    LOG_TEST_RESULT(cos.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjCosPos::simpleTest()
{
  log(L"\n\n<u>Simple test:</u>");

  job::JobObjCosPos cos;

  log(L"\nTry run setJobData() with nullptr is valid, no command data required...");
  RETURN_TEST_RESULT( cos.setJobData(nullptr), L"Command should always return STS_OK.", job::JobResult::STS_OK );

  log( L"\nTry run createNew()..." );
  auto dummy = cos.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = cos.getID();
  if (strcmp(id, "motion::core::job::JobObjCosPos") != 0)
  {
    error(L"getID() returned wrong ID for JobObjCosPos, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = cos.getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(cos.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(cos.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjCosPos::updateKinDataTest(const TestData& testCase)
{
  job::JobList jobList;
  job::JobObjCosPos cos;
  job::JobDataHandler handler{};
  std::uint32_t cosIdx = 0;

  log (L"\n<BLUE><b>------- Update test case:  %s -------</b></BLUE>",testCase.m_name);
  //simulate command
  TestCmdKin kinCmd{};
  kinCmd.setFwdTrafoOutput (motion::core::cmd::kin::CmdTargetCOS::MCS, testCase.m_mcsCompareData, sizeof(testCase.m_mcsCompareData));
  kinCmd.setFwdTrafoOutput (motion::core::cmd::kin::CmdTargetCOS::WCS, testCase.m_wcsCompareData, sizeof(testCase.m_wcsCompareData));
  kinCmd.setFwdTrafoOutput (motion::core::cmd::kin::CmdTargetCOS::PCS, testCase.m_pcsCompareData, sizeof(testCase.m_pcsCompareData));
  motion::core::ICmdPtr iCmdPtr;
  iCmdPtr.set (kinCmd.toICmd ());
  RETURN_TEST_FAILED (motion::core::ICmdPtr::registerPublish (&handler, &motion::core::job::SectionNameList::g_cmdData, "TestJobObjCosPos (not really written)", &iCmdPtr), L"\nCan't register output iCmd");

  KinPoseInfo kinPoseInfo {};
  kinPoseInfo.m_COS = testCase.m_coordSys;
  kinPoseInfo.m_oriCap = testCase.m_oriCap;
  kinPoseInfo.m_posCap = PosCap::POS_3D;
  m_pathGeo.setGeoKinPoseInfo(kinPoseInfo);
  m_iPathGeoPtr.set(&m_pathGeo);
  RETURN_TEST_FAILED(motion::core::IGeometryReadPtr::registerPublish(&handler, &motion::core::job::SectionNameList::g_cmdData, "JobObjCosPos::updateIpoKinData()", &m_iPathGeoPtr), L"\nCan't register iGeometryPtr");

  test::MockKinData kinData{};
  motion::core::ObjKinData objKinData;
  objKinData.set (&kinData);
  RETURN_TEST_FAILED (ObjKinData::registerPublish (&handler, &job::SectionNameList::g_objData, "TestJobObjCosPos (not really written)", &objKinData), L"\nCan't register output KinData");
  motion::core::KinematicsPos kinCosPos[4];
  auto const& testMCS = testCase.m_mcsCompareData;
  auto const& testWCS = testCase.m_wcsCompareData;
  auto const& testPCS = testCase.m_pcsCompareData;
  
  for (std::size_t secIdx = 0; secIdx < testCase.m_sectionPublished.size(); secIdx++)
  {
    const auto& sectionPublished = testCase.m_sectionPublished[secIdx];
    motion::core::KinematicsPos kinPosObj;
    auto const& sectionPos = sectionPublished.second;
    auto const& section = sectionPublished.first;
    cmd::KinPose kinPos;
    for (auto idx = 0; idx < 3; idx++)
    {
      kinPos.m_axes[idx] = sectionPos[idx];
    }
    kinPos.m_pose.m_pos.x() = sectionPos[0];
    kinPos.m_pose.m_pos.y() = sectionPos[1];
    kinPos.m_pose.m_pos.z() = sectionPos[2];

    if (secIdx == 0)
    {
      motion::core::IpoKinPos ipoKinPos;
      motion::core::IpoKinPos ipoKinPosObj;
      ipoKinPosObj.set(kinPos);
      ipoKinPos = ipoKinPosObj;
      RETURN_TEST_FAILED(IpoKinPos::registerPublish(&handler, section, "TestJobObjCosPos (not really written)", &ipoKinPos), L"\nCan't register output KinematicsPos");
      if (testCase.m_blendingActive)
      {
        motion::core::IpoKinPos ipoKinBlendPos;
        ipoKinBlendPos = ipoKinPosObj;
        RETURN_TEST_FAILED(IpoKinPos::registerPublish(&handler, &motion::core::job::SectionNameList::g_execBlending, "TestJobObjCosPos (not really written)", &ipoKinBlendPos), L"\nCan't register output KinematicsPos");
      }
    }
    else
    {
      kinPosObj.set(kinPos);
      kinCosPos[cosIdx] = kinPosObj;
      RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, section, "TestJobObjCosPos (not really written)", &kinCosPos[cosIdx]), L"\nCan't register output KinematicsPos");
    }
    cosIdx++;
  }

  motion::core::IObjPtr iObjPtr;
  RETURN_TEST_FAILED(motion::core::IObjPtr::registerPublish(&handler, &motion::core::job::SectionNameList::g_objData, "TestJobObjCosPos (not really written)", &iObjPtr), L"\nCan't register output iObj");

  log (L"\nTry run registerInputs() with only acs coordinate systemsome outputs defined (should return STS_OK)...");
  LOG_TEST_RESULT (cos.registerInputs (&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run addJobsToJoblist() to  execution section (should return STS_OK)...");
  LOG_TEST_RESULT(cos.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"joblist should be added to execution section.", job::JobResult::STS_OK);
  log(L"\nTry run addJobsToJoblist() preparation section (should return STS_OK)...");
  LOG_TEST_RESULT(cos.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"joblist should be added to preparation section.", job::JobResult::STS_OK);

  log (L"\nTry run joblist with only acs coordinate systemsome outputs defined (should return STS_OK)...");
  LOG_TEST_RESULT (jobList.runAllJobs(), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log (L"\nTest KinData ...");
  for ( auto idx = 0; idx < 3; idx++ )
  {
    std::string Err("Update should return ");
    auto logErr = Err + "Mcs[" + std::to_string (idx) + "] = " + std::to_string (testMCS[ idx ]);
    LOG_TEST_RESULT (( objKinData.get ()->getIpoMcsPos ()[ idx ] ), test::StringHelper::utf8ToWide (logErr.c_str ()).c_str (), testMCS[ idx ]);
    logErr = Err + "Wcs[" + std::to_string (idx) + "] = " + std::to_string (testWCS[ idx ]);
    LOG_TEST_RESULT (( objKinData.get ()->getIpoWcsPos ()[ idx ] ), test::StringHelper::utf8ToWide (logErr.c_str ()).c_str (), testWCS[ idx ]);
    logErr = Err + "Pcs[" + std::to_string (idx) + "] = " + std::to_string (testPCS[ idx ]);
    LOG_TEST_RESULT (( objKinData.get ()->getIpoPcsPos ()[ idx ] ), test::StringHelper::utf8ToWide (logErr.c_str ()).c_str (), testPCS[ idx ]);
  }

  return S_OK;
}

HRESULT TestJobObjCosPos::testFwdTrafoDiagnosis()
{
  job::JobList jobList;
  job::JobObjCosPos cos;
  job::JobDataHandler handler {};

  log(L"\n\n<u>Test the diagnoses for the forward trafo joblist</u>");

  //simulate command
  TestCmdKin kinCmd {};
  test::MockCmdFrame frame(&kinCmd);
  kinCmd.setCmdType(cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_ABS);

  motion::core::ICmdPtr iCmdPtr;
  iCmdPtr.set(kinCmd.toICmd());

  test::MockKinData kinData {};
  motion::core::ObjKinData objKinData;
  objKinData.set(&kinData);

  test::MockKinObject kinObj;
  IObjPtr iObjPtr(kinObj.toIObj());

  cmd::KinPose kinPos {};
  motion::core::IpoKinPos ipoKinPosObj;
  motion::core::KinematicsPos kinPosObj;
  kinPosObj.set(kinPos);
  ipoKinPosObj.set(kinPos);
  
  RETURN_TEST_FAILED(IpoKinPos::registerPublish(&handler, &motion::core::job::SectionNameList::g_execGeometry, "TestJobObjCosPos (not really written)", &ipoKinPosObj), L"\nCan't register output KinematicsPos");

  RETURN_TEST_FAILED(motion::core::ICmdPtr::registerPublish(&handler, &motion::core::job::SectionNameList::g_cmdData, "TestJobObjCosPos (not really written)", &iCmdPtr), L"\nCan't register output iCmd");
  RETURN_TEST_FAILED(ObjKinData::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjCosPos (not really written)", &objKinData), L"\nCan't register output KinData");
  RETURN_TEST_FAILED(motion::core::IObjPtr::registerPublish(&handler, &motion::core::job::SectionNameList::g_objData, "TestJobObjCosPos (not really written)", &iObjPtr), L"\nCan't register output iObj");
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryInput, "TestJobObjCosPos (not really written)", &kinPosObj), L"\nCan't register output KinematicsPos");
  log(L"\nRun registerInputs() to  execution section (should return STS_OK)...");
  LOG_TEST_RESULT(cos.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nRun addJobsToJoblist() to  execution section (should return STS_OK)...");
  LOG_TEST_RESULT(cos.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"joblist should be added to preparation section.", job::JobResult::STS_OK);
  log(L"\nTry run addJobsToJoblist() preparation section (should return STS_OK)...");
  LOG_TEST_RESULT(cos.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"joblist should be added to preparation section.", job::JobResult::STS_OK);

  auto dia = kinObj.getDiagnosis();
  for (std::uint32_t cnt = 0; cnt < 3; cnt++)
  {
    kinCmd.setResult(motion::core::job::JobResult::ERR_TRAFO_UNREACHABLE, cnt);
    log(L"\nRunAllJobs of execution joblist for should return ERR_TRAFO_UNREACHABLE (cnt = %d)...",cnt);
    LOG_TEST_RESULT(jobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_TRAFO_UNREACHABLE);
    LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
    LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);
  }
  for (std::uint32_t cnt = 0; cnt < 3; cnt++)
  {
    kinCmd.setResult(motion::core::job::JobResult::ERR_NOK, cnt);
    log(L"\nRunAllJobs of execution joblist should return ERR_NOK (cnt = %d)...", cnt);
    LOG_TEST_RESULT(jobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_NOK);
    LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
    LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_GENERAL_ERROR);
  }
  return S_OK;
}
