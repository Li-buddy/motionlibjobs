#include "stdafx.h"
#include "test_job_obj_feedgroup.h"

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "misc/job_obj_feedgroup.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "motion/common/mockup/mock_dia.h"
#include "motion/jobs/mockup/mock_job_obj_feedgroup.h"


REGISTER_TEST(TestJobObjFeedGroup);
REGISTER_TEST_TO_GROUP(TestJobObjFeedGroup, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjFeedGroup, AutoTest);


using namespace motion::core;
using namespace motion::core::job;
using namespace motion::core::cmd;




HRESULT TestJobObjFeedGroup::doInit()
{

  m_listPrepare = std::make_unique<JobList>();
  m_handler = std::make_unique<JobDataHandler>();
  return S_OK;
}


HRESULT TestJobObjFeedGroup::doEnd()
{
  m_jobFeedGroup.reset();
  m_handler.reset();
  m_listPrepare.reset();
  return S_OK;
}


HRESULT TestJobObjFeedGroup::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObjFeedGroup Test -------</b></BLUE>\n");

  res |= testErrorHandling();
  res |= simpleTest();
  res |= stripKinPoseTest();
  res |= checkPartOfFeedGroupTest();
  res |= feedGroupOverwriteTest();
  res |= feedGroupAddTest();
  res |= mergeFeedGroupToKinPoseInfoTest();
  res |= extendFeedGroupTest();

  // Instanciate the mockup once, to let the compiler check for not implemented virtual methods.
  test::MockJOFeedGroup mock;

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}


HRESULT TestJobObjFeedGroup::testErrorHandling()
{
  m_jobFeedGroup = std::make_unique<JobObjFeedGroup>();

  log(L"\n------- Test some error handling ---------\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return IPO_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobFeedGroup->addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return IPO_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(m_jobFeedGroup->addJobsToJoblist(m_listPrepare.get(), static_cast<JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", JobResult::ERR_JOB_NOT_FOUND );

  log(L"\nTry run addJobsToJoblist() with joblist JOB_JOBLISTTYPE_PREEXECUTION (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(m_jobFeedGroup->addJobsToJoblist(m_listPrepare.get(), JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERROR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobFeedGroup->registerOutputs(nullptr), L"Command should return ERROR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERROR_INVALID_POINTER)...");
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(nullptr), L"Command should return ERROR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() with a job data handler but without published data (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return ERR_DATA_NEVER_WRITTEN.", JobResult::ERR_DATA_NEVER_WRITTEN);

  log(L"\nTry run setJobData() with nullptr should always return ERR_INVALID_PARAMETER...");
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(nullptr), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTry run checkParameter with invalid data(nullptr) ...");
  test::MockDia dia;
  RETURN_TEST_RESULT(m_jobFeedGroup->checkParameter(nullptr, &dia), L"Command should return ERR_INVALID_PARAMETER.", JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTry run checkParameter with invalid data(invalid feedGroup) ...");
  cmd::OptFeedGroup jobData;
  jobData.getRef().m_feedgroup = cfg::FeedGroup::COUNT;
  RETURN_TEST_RESULT(m_jobFeedGroup->checkParameter(&jobData, &dia), L"Command should return ERR_INVALID_PARAMETER.", JobResult::ERR_INVALID_PARAMETER);

  log(L"\ndone!\n");
  return S_OK;
}


HRESULT TestJobObjFeedGroup::stripKinPoseTest()
{
  log(L"\n------- Test stripKinPose method---------\n");

  m_jobFeedGroup = std::make_unique<JobObjFeedGroup>();
  m_handler = std::make_unique<JobDataHandler>();
  KinPose kinPose {};
  KinPose expKinPose {};

  log(L"\nTry run stripKinPose() with feedGroup not set should return STS_OK because default feedGroup XYZ is active ...");
  LOG_TEST_RESULT(m_jobFeedGroup->stripKinPose(kinPose), L"\nJob should return STS_OK.", JobResult::STS_OK);

  test::MockKinObject kinObj;
  motion::core::IObjPtr iObjPtr {&kinObj};
  log(L"\nTry to publish iObjPtr...");
  LOG_TEST_FAILED(IObjPtr::registerPublish(m_handler.get(), &job::SectionNameList::g_objData, "TestJobObjFeedGroup::stripKinPoseTest()", &iObjPtr),
                  L"\nError while registering IObjPtr as output at job data handler!");
  log(L"\nTry to register inputs to get the iObjPtr...");
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run stripKinPose() with eternal option (get valid feedGroup from kinCfg) ...");
  cmd::OptFeedGroup jobData;
  jobData.getRef().m_isEternal = true;                  // activate the eternal mode
  jobData.getRef().m_feedgroup = cfg::FeedGroup::COUNT; // invalid feedGroup (get valid feedGroup from kinCfg)
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  // important: feedGroup is read from kinCfg during registerInputs, if eternal option is activated!
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(m_jobFeedGroup->stripKinPose(kinPose), L"\nJob should return STS_OK.", JobResult::STS_OK);

  log(L"\nTry run stripKinPose() with deactivated eternal option and invalid feedGroup...");
  jobData.getRef().m_isEternal = false;                  // deactivate the eternal mode
  jobData.getRef().m_feedgroup = static_cast<cfg::FeedGroup>(-1); // invalid feedGroup
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  LOG_TEST_RESULT(m_jobFeedGroup->stripKinPose(kinPose), L"\nJob should return JobResult::STS_OK.", JobResult::ERR_NOK);
  
  log(L"\nTests with feedGroup FG_XYZ...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  setKinPoseWithDefaultValues(kinPose);
  expKinPose = kinPose; //copy default values to expected kinPose
  expKinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0}; //change the orientation values to the expected values
  std::memset(expKinPose.m_axes, 0, sizeof(expKinPose.m_axes)); //change the axes values to the expected values
  TestAndCheckStripKinPose(kinPose, expKinPose);
  LOG_TEST_RESULT_STRING(m_jobFeedGroup->getJobString(), L"\nUnexpected JobString", "feedGroup(XYZ)");

  log(L"\nTests with feedGroup FG_XYZ_A...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_A;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  setKinPoseWithDefaultValues(kinPose);
  expKinPose = kinPose; //copy default values to expected kinPose
  expKinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0}; //change the orientation values to the expected values
  TestAndCheckStripKinPose(kinPose, expKinPose);
  LOG_TEST_RESULT_STRING(m_jobFeedGroup->getJobString(), L"\nUnexpected JobString", "feedGroup(XYZ_A)");

  log(L"\nTests with feedGroup FG_XYZ_O...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_O;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  setKinPoseWithDefaultValues(kinPose);
  expKinPose = kinPose; //copy default values to expected kinPose
  std::memset(expKinPose.m_axes, 0, sizeof(expKinPose.m_axes)); //change the axes values to the expected values
  TestAndCheckStripKinPose(kinPose, expKinPose);
  LOG_TEST_RESULT_STRING(m_jobFeedGroup->getJobString(), L"\nUnexpected JobString", "feedGroup(XYZ_O)");

  log(L"\nTests with feedGroup FG_XYZ_O_A...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_O_A;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  setKinPoseWithDefaultValues(kinPose);
  expKinPose = kinPose; //copy default values to expected kinPose
  TestAndCheckStripKinPose(kinPose, expKinPose);
  LOG_TEST_RESULT_STRING(m_jobFeedGroup->getJobString(), L"\nUnexpected JobString", "feedGroup(XYZ_O_A)");

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjFeedGroup::feedGroupOverwriteTest()
{
  log(L"\n------- Test feedgroup override---------\n");
  m_jobFeedGroup = std::make_unique<JobObjFeedGroup>();
  m_handler = std::make_unique<JobDataHandler>();

  test::MockKinObject kinObj;
  motion::core::IObjPtr iObjPtr {&kinObj};
  RETURN_TEST_RESULT_S(IObjPtr::registerPublish(m_handler.get(), &job::SectionNameList::g_objData, "TestJobObjFeedGroup::stripKinPoseTest()", &iObjPtr),
                  L"\nError while registering IObjPtr as output at job data handler!", JobResult::STS_OK);
  RETURN_TEST_RESULT_S(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run stripKinPose() with command option ...");
  cmd::OptFeedGroup jobData;
  jobData.getRef().m_isEternal = false;
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ;
  RETURN_TEST_RESULT_S(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);

  KinPose kinPose {poseFromVect({1, 2, 3}, {0.1, 0.2, 0.3, 0.4}), {7,8,9,10,11,12,13,14}};
  KinPose kinPoseExp {poseFromVect({1, 2, 3}, {0, 1, 0, 0})};
  TestAndCheckStripKinPose(kinPose, kinPoseExp);

  log(L"\nOverwrite the feedgroup ...");
  LOG_TEST_RESULT(m_jobFeedGroup->overwriteFeedGroup(cfg::FeedGroup::FG_XYZ_O_A), L"\nCan't overwrite the feedgroup!", JobResult::STS_OK);

  log(L"\nCheck JobStrings ...");
  LOG_TEST_RESULT_STRING(m_jobFeedGroup->getJobString(), L"\nUnexpected JobString!", "feedGroup(XYZ[XYZ_O_A])");

  log(L"\nTry run stripKinPose() with overwritten command option (expect no change) ...");
  TestAndCheckStripKinPose(kinPose, kinPose);

  return S_OK;
}

HRESULT TestJobObjFeedGroup::feedGroupAddTest()
{
  log(L"\n------- Test feedgroup override---------\n");

  /// @brief test cases for the feedgroup add test
  struct AddTestCases
  {
    cfg::FeedGroup m_initial {cfg::FeedGroup::FG_XYZ};    ///< initial setting
    KinPoseSubset m_add {KinPoseSubset::POSITION};        ///< additional set
    std::string m_expected {"FG_XYZ"};                    ///< expected JobString in the end (contains the new feedgroup)
  };
  const std::vector<AddTestCases> ADD_TEST_CASES {
    {cfg::FeedGroup::FG_XYZ,      KinPoseSubset::POSITION,     "feedGroup(XYZ)"},
    {cfg::FeedGroup::FG_XYZ,      KinPoseSubset::ORIENTATION,  "feedGroup(XYZ[XYZ_O])"},
    {cfg::FeedGroup::FG_XYZ,      KinPoseSubset::ADD_AXES,     "feedGroup(XYZ[XYZ_A])"},
    {cfg::FeedGroup::FG_XYZ_A,    KinPoseSubset::POSITION,     "feedGroup(XYZ_A)"},
    {cfg::FeedGroup::FG_XYZ_A,    KinPoseSubset::ORIENTATION,  "feedGroup(XYZ_A[XYZ_O_A])"},
    {cfg::FeedGroup::FG_XYZ_A,    KinPoseSubset::ADD_AXES,     "feedGroup(XYZ_A)"},
    {cfg::FeedGroup::FG_XYZ_O,    KinPoseSubset::POSITION,     "feedGroup(XYZ_O)"},
    {cfg::FeedGroup::FG_XYZ_O,    KinPoseSubset::ORIENTATION,  "feedGroup(XYZ_O)"},
    {cfg::FeedGroup::FG_XYZ_O,    KinPoseSubset::ADD_AXES,     "feedGroup(XYZ_O[XYZ_O_A])"},
    {cfg::FeedGroup::FG_XYZ_O_A,  KinPoseSubset::POSITION,     "feedGroup(XYZ_O_A)"},
    {cfg::FeedGroup::FG_XYZ_O_A,  KinPoseSubset::ORIENTATION,  "feedGroup(XYZ_O_A)"},
    {cfg::FeedGroup::FG_XYZ_O_A,  KinPoseSubset::ADD_AXES,     "feedGroup(XYZ_O_A)"},
  };

  for (const auto& testCase : ADD_TEST_CASES)
  {
    std::wstring subSet {L"Pos"};
    if (KinPoseSubset::ORIENTATION == testCase.m_add) subSet = L"Ori";
    if (KinPoseSubset::ADD_AXES == testCase.m_add) subSet = L"Add";

    log(L"\nRun testcase with initial %ls and add %ls; expect %ls...", test::StringHelper::utf8ToWide(feedGroupToStringShort(testCase.m_initial)).c_str(), subSet.c_str(),
        test::StringHelper::utf8ToWide(testCase.m_expected).c_str());

    m_jobFeedGroup = std::make_unique<JobObjFeedGroup>();
    m_handler = std::make_unique<JobDataHandler>();

    test::MockKinObject kinObj;
    motion::core::IObjPtr iObjPtr {&kinObj};
    RETURN_TEST_RESULT_S(IObjPtr::registerPublish(m_handler.get(), &job::SectionNameList::g_objData, "TestJobObjFeedGroup::stripKinPoseTest()", &iObjPtr),
                         L"\nError while registering IObjPtr as output at job data handler!", JobResult::STS_OK);
    RETURN_TEST_RESULT_S(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);

    cmd::OptFeedGroup jobData;
    jobData.getRef().m_isEternal = false;
    jobData.getRef().m_feedgroup = testCase.m_initial;
    RETURN_TEST_RESULT_S(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
    LOG_TEST_RESULT(m_jobFeedGroup->addToFeedGroup(testCase.m_add), L"\nExpected success!", JobResult::STS_OK);
    LOG_TEST_RESULT_STRING(m_jobFeedGroup->getJobString(), L"\nUnexpected JobString!", testCase.m_expected);
  }
  return S_OK;
}

void TestJobObjFeedGroup::TestAndCheckStripKinPose(const KinPose &kinPose, const KinPose& expKinPose)
{
  auto kinPoseStripped {kinPose};
  LOG_TEST_RESULT(m_jobFeedGroup->stripKinPose(kinPoseStripped), L"\nJob should return JobResult::STS_OK.", JobResult::STS_OK);

  LOG_TEST_RESULT(kinPoseStripped.m_pose.m_ori.isApprox(expKinPose.m_pose.m_ori, STD_EPS), L"\nunexpected values in kinPose.m_pose.m_ori.coeffs()", true);
  LOG_TEST_RESULT_FLT_ARRY(kinPoseStripped.m_axes, L"\nunexpected values in kinPose.m_axes", expKinPose.m_axes, MAX_AXES_PER_KIN, STD_EPS);
}

HRESULT TestJobObjFeedGroup::mergeFeedGroupToKinPoseInfoTest()
{
  log(L"\n------- Test mergeFeedGroupToKinPoseInfo method---------\n");

  // all special test are always done by checkPartOfFeedGroupTest() 

  m_jobFeedGroup = std::make_unique<JobObjFeedGroup>(); 
  cmd::OptFeedGroup jobData;
  jobData.getRef().m_isEternal = false;

  log(L"\nTests with feedGroup FG_XYZ_O_A, nothing should changed at kinPoseInfo... ");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_O_A;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  cmd::KinPoseInfo kinPoseInfo    {{AxisInfo::ROT_AXIS, AxisInfo::LIN_AXIS}, PosCap::POS_XY, OriCap::ORI_3D, CoordSys::PCS};
  cmd::KinPoseInfo kinPoseInfoExp {{AxisInfo::ROT_AXIS, AxisInfo::LIN_AXIS}, PosCap::POS_XY, OriCap::ORI_3D, CoordSys::PCS};
  TestAndCheckMergeFeedGroupToKinPoseInfo(kinPoseInfo, kinPoseInfoExp);

  log(L"\nTests with feedGroup FG_XYZ... ");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  kinPoseInfo    = {{AxisInfo::ROT_AXIS, AxisInfo::LIN_AXIS}, PosCap::POS_YZ, OriCap::ORI_3D, CoordSys::WCS};
  kinPoseInfoExp = {{AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED}, PosCap::POS_YZ, OriCap::NO_ORI, CoordSys::WCS};
  TestAndCheckMergeFeedGroupToKinPoseInfo(kinPoseInfo, kinPoseInfoExp);

  log(L"\nTests with feedGroup FG_XYZ_O... ");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_O;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  kinPoseInfo    = {{AxisInfo::ROT_AXIS, AxisInfo::TRAFO_MEMBER}, PosCap::POS_3D, OriCap::ORI_1D_Y, CoordSys::MCS};
  kinPoseInfoExp = {{AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED}, PosCap::POS_3D, OriCap::ORI_1D_Y, CoordSys::MCS};
  TestAndCheckMergeFeedGroupToKinPoseInfo(kinPoseInfo, kinPoseInfoExp);

  log(L"\nTests with feedGroup FG_XYZ_A... ");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_A;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  kinPoseInfo    = {{AxisInfo::ROT_AXIS, AxisInfo::NOT_ASSIGNED, AxisInfo::TRAFO_MEMBER}, PosCap::NO_POS, OriCap::ORI_2D, CoordSys::TCS};
  kinPoseInfoExp = {{AxisInfo::ROT_AXIS, AxisInfo::NOT_ASSIGNED, AxisInfo::TRAFO_MEMBER, AxisInfo::NOT_ASSIGNED}, PosCap::NO_POS, OriCap::NO_ORI, CoordSys::TCS};
  TestAndCheckMergeFeedGroupToKinPoseInfo(kinPoseInfo, kinPoseInfoExp);

  log(L"\ndone!\n");
  return S_OK;
}

void TestJobObjFeedGroup::TestAndCheckMergeFeedGroupToKinPoseInfo(const KinPoseInfo& kinPoseInfo, const KinPoseInfo& expKinPoseInfo)
{
  auto kinPoseInfoMerged {kinPoseInfo};
  LOG_TEST_RESULT(m_jobFeedGroup->mergeFeedGroupToKinPoseInfo(kinPoseInfoMerged), L"\nJob should return JobResult::STS_OK.", JobResult::STS_OK);
  LOG_TEST_RESULT(geo::compareKinPoseInfoEqual(kinPoseInfoMerged, expKinPoseInfo), L"\nKinPoseInfo from merge with FeedGroup is not the same like expected", true);
}

void TestJobObjFeedGroup::setKinPoseWithDefaultValues(KinPose& kinPose)
{
  kinPose.m_pose = poseFromVect({7.7, 8.8, 9.9}, {3.3, 4.4, 5.5, 6.6});
  for (size_t cnt = 0; cnt < MAX_AXES_PER_KIN; cnt++)
  {
    kinPose.m_axes[cnt] = 2.2;
  }
  
}

HRESULT TestJobObjFeedGroup::checkPartOfFeedGroupTest()
{
  log(L"\n------- Test checkPartOfFeedGroup method---------\n");

  m_jobFeedGroup = std::make_unique<JobObjFeedGroup>();
  m_handler = std::make_unique<JobDataHandler>();
  bool isPart;

  log(L"\nTry run checkPartOfFeedGroup() with feedGroup not set should return STS_OK because default feedGroup XYZ is active ...");
  LOG_TEST_RESULT(m_jobFeedGroup->checkPartOfFeedGroup(isPart, KinPoseSubset::ADD_AXES), L"\nJob should return STS_OK.", JobResult::STS_OK);
  
  test::MockKinObject kinObj;
  motion::core::IObjPtr iObjPtr {&kinObj};
  log(L"\nTry to publish iObjPtr...");
  LOG_TEST_FAILED(IObjPtr::registerPublish(m_handler.get(), &job::SectionNameList::g_objData, "TestJobObjFeedGroup::checkPartOfFeedGroupTest()", &iObjPtr),
                  L"\nError while registering IObjPtr as output at job data handler!");
  log(L"\nTry to register inputs to get the iObjPtr...");
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);

  cmd::OptFeedGroup jobData;
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);

  log(L"\nTry run checkPartOfFeedGroup() with a invalid subset...");
  LOG_TEST_RESULT(m_jobFeedGroup->checkPartOfFeedGroup(isPart, static_cast<KinPoseSubset>(-1)), L"\nJob should return ERR_INVALID_PARAMETER.", JobResult::ERR_INVALID_PARAMETER);

  log(L"\nTests with feedGroup FG_XYZ...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::POSITION, true);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ORIENTATION, false);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ADD_AXES, false);

  log(L"\nTests with feedGroup FG_XYZ_A...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_A;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::POSITION, true);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ORIENTATION, false);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ADD_AXES, true);

  log(L"\nTests with feedGroup FG_XYZ_O...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_O;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::POSITION, true);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ORIENTATION, true);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ADD_AXES, false);

  log(L"\nTests with feedGroup FG_XYZ_O_A...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_O_A;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK ...", job::JobResult::STS_OK);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::POSITION, true);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ORIENTATION, true);
  TestAndCheckCheckPartOfFeedGroup(KinPoseSubset::ADD_AXES, true);

  log(L"\ndone!\n");
  return S_OK;
}

void TestJobObjFeedGroup::TestAndCheckCheckPartOfFeedGroup(KinPoseSubset subset, bool expIsPart)
{
  log(L"\n\tTry run checkPartOfFeedGroup() with subset");
  switch (subset)
  {
    case KinPoseSubset::POSITION:
      log(L" POSITION...");
      break;
    case KinPoseSubset::ORIENTATION:
      log(L" ORIENTATION...");
      break;
    case KinPoseSubset::ADD_AXES:
      log(L" ADD_AXES...");
      break;
    default:
      log(L" unknown subset...");
  }
  bool isPart = !expIsPart;  //set an unexpected value
  LOG_TEST_RESULT(m_jobFeedGroup->checkPartOfFeedGroup(isPart, subset), L"\nJob should return JobResult::STS_OK.", JobResult::STS_OK);
  LOG_TEST_RESULT(isPart, L"\nunexpected isPart. Should be true.", expIsPart);
}

HRESULT TestJobObjFeedGroup::simpleTest()
{
  log(L"\n------- Test some simple test cases ---------\n");

  m_jobFeedGroup = std::make_unique<JobObjFeedGroup>();
  m_handler = std::make_unique<JobDataHandler>();

  log(L"\nTry run setJobData() with correct jobData should always return STS_OK...");
  cmd::OptFeedGroup jobData;
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_O;
  jobData.getRef().m_isEternal = false;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK.", JobResult::STS_OK);

  log(L"\nTry run getJobData() and compare output data with input...");
  auto container = m_jobFeedGroup->getJobData();
  auto outJobData = motion::core::cmd::OptFeedGroup::safeCast(container);
  LOG_TEST_RESULT_SET_PTR(outJobData, L"Pointer must be valid!");
  if (outJobData->get().m_feedgroup != jobData.getRef().m_feedgroup) {error(L"wrong job data received (feedGroup)!");}
  if (outJobData->get().m_isEternal != jobData.getRef().m_isEternal) {error(L"wrong job data received (eternalOpt)!");}

  log(L"\nActivate eternal option. feedGroup should be read from kinematics configuration ...");
  test::MockKinObject kinObj;
  motion::core::IObjPtr iObjPtr {&kinObj};
  const cfg::FeedGroup FEEDGROUP_KIN = cfg::FeedGroup::FG_XYZ_A;
  const cfg::FeedGroup FEEDGROUP_JOBDATA = cfg::FeedGroup::FG_XYZ_O;
  kinObj.getKinCfg()->setFeedGroup(FEEDGROUP_KIN);      // set feedGroup for kinematics
  LOG_TEST_FAILED(IObjPtr::registerPublish(m_handler.get(), &job::SectionNameList::g_objData, "TestJobObjFeedGroup::simpleTest()", &iObjPtr),
                  L"\nError while registering IObjPtr as output at job data handler!");
  jobData.getRef().m_feedgroup = FEEDGROUP_JOBDATA;
  jobData.getRef().m_isEternal = true;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK.", JobResult::STS_OK);
  // during registerInputs the feedGroup is read from the kinematics, if eternal option is set
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);
  container = m_jobFeedGroup->getJobData();
  outJobData = motion::core::cmd::OptFeedGroup::safeCast(container);
  if (outJobData->get().m_feedgroup != FEEDGROUP_KIN) { error(L"got wrong feedGroup!");}

  log(L"\nDeactivate eternal option. feedGroup should be read from Job Data ...");
  jobData.getRef().m_isEternal = false;
  RETURN_TEST_RESULT(m_jobFeedGroup->setJobData(&jobData), L"Command should return STS_OK.", JobResult::STS_OK);
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);
  container = m_jobFeedGroup->getJobData();
  outJobData = motion::core::cmd::OptFeedGroup::safeCast(container);
  if (outJobData->get().m_feedgroup != FEEDGROUP_JOBDATA) { error(L"got wrong feedGroup!");}

  log(L"\nTry run createNew()...");
  auto dummy = m_jobFeedGroup->createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = m_jobFeedGroup->getID();
  if (strcmp(id, "motion::core::job::JobObjFeedGroup") != 0)
  {
    error(L"getID() returned wrong ID for JobObjFeedGroup, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = m_jobFeedGroup->getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  test::MockDia dia;

  log(L"\nTry run checkParameter with valid data ...");
  jobData.getRef().m_feedgroup = cfg::FeedGroup::FG_XYZ_A;
  RETURN_TEST_RESULT(m_jobFeedGroup->checkParameter(&jobData, &dia), L"Command should return STS_OK.", JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() (should return false)...");
  RETURN_TEST_RESULT(m_jobFeedGroup->copyToInsertCmd(), L"Command should return true", true);

  log(L"\nTry preparation runAllJob (should return STS_OK)...");
  LOG_TEST_RESULT(m_jobFeedGroup->addJobsToJoblist(m_listPrepare.get(), job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(m_jobFeedGroup->registerInputs(m_handler.get()), L"Command should return STS_OK.", job::JobResult::STS_OK);
  LOG_TEST_RESULT(m_listPrepare->runAllJobs(), L"\nCommand should return STS_OK.", job::JobResult::STS_OK);

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjFeedGroup::extendFeedGroupTest()
{
  log(L"\n------- Test setter and getter of extend FeedGroup flag and factor---------\n");
  m_jobFeedGroup = std::make_unique<JobObjFeedGroup>();
  log(L"\nTests with extended feedGroup flag... ");
  LOG_TEST_RESULT(m_jobFeedGroup->getFlagExtendedFG(), L"Unexpected initial extended FG flag ...", false);
  m_jobFeedGroup->setFlagExtendedFG(true);
  LOG_TEST_RESULT(m_jobFeedGroup->getFlagExtendedFG(), L"Unexpected extended FG flag after set to true ...", true);
  m_jobFeedGroup->setFlagExtendedFG(false);
  LOG_TEST_RESULT(m_jobFeedGroup->getFlagExtendedFG(), L"Unexpected extended FG flag after set to false ...", false);

  log(L"\nTests with extended feedGroup factor... ");
  LOG_TEST_RESULT_FLT(m_jobFeedGroup->getFactorExtendedFG(), L"Unexpected initial extended FG factor ...", 1.0, math::DBL_EQL_EPS);
  m_jobFeedGroup->setFactorExtendedFG(0.435);
  LOG_TEST_RESULT_FLT(m_jobFeedGroup->getFactorExtendedFG(), L"Unexpected extended FG factor ...", 0.435, math::DBL_EQL_EPS);
  m_jobFeedGroup->setFactorExtendedFG(0.0); 
  LOG_TEST_RESULT_FLT(m_jobFeedGroup->getFactorExtendedFG(), L"Unexpected extended FG factor ...", 0.0, math::DBL_EQL_EPS);
  m_jobFeedGroup->setFactorExtendedFG(-1E12);
  LOG_TEST_RESULT_FLT(m_jobFeedGroup->getFactorExtendedFG(), L"Unexpected extended FG factor ...", -1E12, math::DBL_EQL_EPS);

  return S_OK;
}
