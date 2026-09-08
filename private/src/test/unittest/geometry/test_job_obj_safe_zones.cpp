#include "stdafx.h"
#include <cmath>

#include "test_job_obj_safe_zones.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/base/utility/fpu_helper.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

REGISTER_TEST(TestJobObjSafeZones);
REGISTER_TEST_TO_GROUP(TestJobObjSafeZones, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjSafeZones, AutoTest);


using namespace motion::core::job;
using namespace motion::core;

//                                                                         min       max      type                                     coordinate system             name
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_safeZone1 {    {0, 0},   {1, 1},   cmd::OptionSafeZoneType::SAFE_ZONE,      cmd::kin::CmdTargetCOS::PCS, "mySafeZone 1"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_safeZone2 {    {2, 1},   {3, 2},   cmd::OptionSafeZoneType::SAFE_ZONE,      cmd::kin::CmdTargetCOS::WCS, "mySafeZone 2"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_safeZone3 {    {1, 1.5}, {4, 4},   cmd::OptionSafeZoneType::SAFE_ZONE,      cmd::kin::CmdTargetCOS::MCS, "mySafeZone 3"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_exclWorkArea { {0, 0},   {40, 30}, cmd::OptionSafeZoneType::WORK_AREA_EXCL, cmd::kin::CmdTargetCOS::ACS, "myExclWorkArea"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_inclWorkArea1 {{0, 0},   {1, 1},   cmd::OptionSafeZoneType::WORK_AREA_INCL, cmd::kin::CmdTargetCOS::MCS, "myInclWorkArea1"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_inclWorkArea2 {{0.5, 1}, {2, 2},   cmd::OptionSafeZoneType::WORK_AREA_INCL, cmd::kin::CmdTargetCOS::MCS, "myInclWorkArea2"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_inclWorkArea3 {{1.5, 0}, {3, 2},   cmd::OptionSafeZoneType::WORK_AREA_INCL, cmd::kin::CmdTargetCOS::MCS, "myInclWorkArea3"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_errorZone {    {0, 0},   {1, 1},   static_cast<cmd::OptionSafeZoneType>(12345), cmd::kin::CmdTargetCOS::WCS, "error zone"};
const TestJobObjSafeZones::TestZone TestJobObjSafeZones::s_basicWorkArea {{0, 0},   {40, 30}, cmd::OptionSafeZoneType::BASIC_WORK_AREA,cmd::kin::CmdTargetCOS::MCS, "myBasicWorkArea"};


const std::vector<TestJobObjSafeZones::TestCase> TestJobObjSafeZones::s_testCases {
  //                                        ------ACS--------
  // name                                   start     end       zones                                                 exp. result         detail diag     safeZoneName          ignoreBasicWorkArea
  {L"1. No safe zones at all",              {10, 10}, {20, 20}, {},                                                   JobResult::STS_OK,  0, ""},
  {L"2a. Safe zone okay",                   {10, 10}, {20, 20}, {s_safeZone1, s_safeZone2},                           JobResult::STS_OK,  0, ""},
  {L"2b. Safe zone okay",                   {20, 0},  {0, 30},  {s_safeZone1, s_safeZone2},                           JobResult::STS_OK,  0, ""},
  {L"2c. Safe zone okay, single pt",        {20, 0},  {20, 0},  {s_safeZone1, s_safeZone2},                           JobResult::STS_OK,  0, ""},
  {L"3. Safe zone fail",                    {20, 0},  {0, 15},  {s_safeZone1},                                        JobResult::ERR_NOK, DETAILED_DIAG_SAFEZONE_SAFE_ZONE_VIOLATED, s_safeZone1.m_name},
  {L"4. excl. work area okay",              {30, 20}, {20, 0},  {s_safeZone1, s_exclWorkArea},                        JobResult::STS_OK,  0, ""},
  {L"5. excl. work area fail",              {30, 20}, {20, -10},{s_safeZone1, s_exclWorkArea},                        JobResult::ERR_NOK, DETAILED_DIAG_SAFEZONE_EXCL_WORKAREA_LEFT, s_exclWorkArea.m_name},
  {L"6a. incl. work areas okay",            { 0, 5},  {25, 20}, {s_inclWorkArea1, s_inclWorkArea2, s_inclWorkArea3},  JobResult::STS_OK,  0, ""},
  {L"6b. incl. work areas okay, single pt", { 0, 5},  {0, 5},   {s_inclWorkArea1, s_inclWorkArea2, s_inclWorkArea3},  JobResult::STS_OK,  0, ""},
  {L"7. incl. work areas fail",             { 0, 5},  {30, 5},  {s_inclWorkArea1, s_inclWorkArea2, s_inclWorkArea3},  JobResult::ERR_NOK, DETAILED_DIAG_SAFEZONE_UNCOVERED_BY_INCL_WORKAREA, ""},
  {L"8. invalid zone fail",                 {10, 10}, {20, 30}, {s_errorZone},                                        JobResult::ERR_INVALID_PARAMETER, DETAILED_DIAG_SAFEZONE_INVALID_ZONE_TYPE, ""},
  {L"9a. basic work area fail",             {30, 20}, {20, -10},{s_basicWorkArea},                                    JobResult::ERR_NOK, DETAILED_DIAG_SAFEZONE_BASIC_WORKAREA_LEFT, s_basicWorkArea.m_name},
  {L"9b. basic work area ignored",          {30, 20}, {20, -10},{s_basicWorkArea},                                    JobResult::STS_OK, 0, "",                                  true},
};


/// @brief Small helper to creating Eigen positions from values
/// @param[in] x   x coordinate
/// @param[in] y   y coordinate
/// @param[in] z   z coordinate (default: 0.0)
motion::core::cmd::PositionT createPos(double x, double y, double z = 0.0)
{
  motion::core::cmd::PositionT pos;
  pos[0] = x;
  pos[1] = y;
  pos[2] = z;
  return pos;
}

// Define the test cases with safe zones in different coordinate systems and overlapping zones
const std::vector<TestJobObjSafeZones::TestCaseWithSZ> TestJobObjSafeZones::s_testCasesWithSZ {
  //                                             start pos        end pos          zones                   exp. result             bwdFail  expRemainSize  checkParts  expRemainParts
  {L"1. No safe zones",                          {0.5, 0.5, 0.0}, {2.5, 2.5, 0.0}, {},                     JobResult::STS_OK,      false,   1,             true,       {{createPos(0.5, 0.5), createPos(2.5, 2.5)}}},
  
  // Tests with safe zones in different coordinate systems
  {L"2. Safe zone in PCS",                       {0.2, 0.2, 0.0}, {0.8, 0.8, 0.0}, {s_safeZone1},          JobResult::STS_CHECK_FAILED, false, 0,          false,      {}},
  {L"3. Safe zone in WCS",                       {2.2, 1.2, 0.0}, {2.8, 1.8, 0.0}, {s_safeZone2},          JobResult::STS_CHECK_FAILED, false, 0,          false,      {}},
  {L"4. Safe zone in MCS",                       {4.0, 4.0, 0.0}, {2.0, 2.0, 0.0}, {s_safeZone3},          JobResult::STS_CHECK_FAILED, false, 0,          false,      {}},
  
  // Multiple coordinate systems tests (remaining in the middle)
  {L"5. Safe zones in PCS and WCS",              {0.5, 0.5, 0.0}, {2.5, 1.5, 0.0}, {s_safeZone1, s_safeZone2}, JobResult::STS_CHECK_FAILED, false, 1,      true,
   {{createPos(1.0, 0.75), createPos(2.0, 1.25)}}},

  // remaining at begin and in the middle
  {L"6. Safe zones in PCS and MCS",              {5.0, 5.0, 0.0}, {0.5, 0.5, 0.0}, {s_safeZone1, s_safeZone3}, JobResult::STS_CHECK_FAILED, false, 2,      true,
   {{createPos(5.0, 5.0), createPos(4.0, 4.0)}, {createPos(1.5, 1.5), createPos(1.0, 1.0)}}},

  // remain at begin and end
  {L"7. Safe zones in WCS and MCS",              {2.5, 0.0, 0.0}, {2.5, 5.0, 0.0}, {s_safeZone2, s_safeZone3}, JobResult::STS_CHECK_FAILED, false, 2,      true,
   {{createPos(2.5, 0.0), createPos(2.5, 1.0)}, {createPos(2.5, 4.0), createPos(2.5, 5.0)}}},
  
   // remaining in the middle
  {L"8. Safe zones in PCS, WCS and MCS",         {0.5, 0.5, 0.0}, {3.5, 2.0, 0.0}, {s_safeZone1, s_safeZone2, s_safeZone3}, JobResult::STS_CHECK_FAILED, false, 1, true,
   {{createPos(1.0, 0.75), createPos(2.0, 1.25)}}},
        
  // Error case
  {L"E1. Transformation error",                  {0.5, 0.5, 0.0}, {2.5, 1.5, 0.0}, {s_safeZone2},          JobResult::ERR_MATH,    true,    0,             false,      {}}
};

const std::vector<TestJobObjSafeZones::TestCaseCheckMoveForBasicWorkArea> TestJobObjSafeZones::s_testCasesCheckMoveForBasicWorkArea
{
  //                                             start pos        end pos          zones              exp. result                                       bwdFail
  {L"1. No basic work area",                     {0.5, 0.5, 0.0}, {2.5, 2.5, 0.0}, {},                BasicWorkAreaCheck::OK_COMPLETELY_INSIDE,         false},
  {L"2. Fully inside",                           {0.5, 0.5, 0.0}, {2.5, 2.5, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_COMPLETELY_INSIDE,         false},
  {L"3. Trafo error",                            {0.5, 0.5, 0.0}, {2.5, 2.5, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::ERR_ERROR,                    true},
  {L"4a. Outside, but move inside",              { -1,   5, 0.0}, {  2,   5, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"4b. Outside, but move inside",              {  5,  -1, 0.0}, {  5,   5, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"4c. Outside, but move inside",              { 45,   5, 0.0}, { 35,   6, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"4d. Outside, but move inside",              {  5,  35, 0.0}, {  6,  25, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"5a. Outside, but move towards good area",   { -2,   5, 0.0}, { -1,   5, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"5b. Outside, but move towards good area",   {  5,  -2, 0.0}, {  5,  -1, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"5c. Outside, but move towards good area",   { 45,   5, 0.0}, { 44,   6, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"5d. Outside, but move towards good area",   {  5,  35, 0.0}, {  6,  34, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::OK_OUSIDE_BUT_MOVE_TO,        false},
  {L"6a. Inside, but move outside",              {  2,   5, 0.0}, { -1,   5, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
  {L"6b. Inside, but move outside",              {  5,   5, 0.0}, {  5,  -1, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
  {L"6c. Inside, but move outside",              { 35,   5, 0.0}, { 45,   6, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
  {L"6d. Inside, but move outside",              {  5,  25, 0.0}, {  6,  35, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
  {L"7a. Outside, and move more away",           { -1,   5, 0.0}, { -2,   5, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
  {L"7b. Outside, and move more away",           {  5,  -1, 0.0}, {  5,  -2, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
  {L"7c. Outside, and move more away",           { 44,   5, 0.0}, { 45,   6, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
  {L"7d. Outside, and move more away",           {  5,  34, 0.0}, {  6,  35, 0.0}, {s_basicWorkArea}, BasicWorkAreaCheck::NOT_OK_OUTSIDE_AND_MOVE_AWAY, false},
};

HRESULT TestJobObjSafeZones::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;
  HRESULT res = S_OK;

  res |= testFails();
  res |= testMisc();
  for (const auto& testCase : s_testCases)
  {
    res |= runSingleTestCase(testCase);
  }
  for (const auto& testCase : s_testCases)
  {
    res |= runSingleTestCaseIF(testCase);
  }
  res |= testCheckLinePCSWithSafeZones();
  res |= testCheckMoveForBasicWorkArea();

  return res;
}

HRESULT TestJobObjSafeZones::testFails()
{
  log(L"\n<BLUE><b>------- do test cases with register fails -------</b></BLUE>");

  JobObjSafeZones safeZone;
  test::MockJobList jobList;

  log(L"\ncall setJobData() with nullptr as parameter...");
  LOG_TEST_RESULT(safeZone.setJobData(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_PARAMETER);

  log(L"\ncall addJobsToJoblist() with nullptr as JobList...");
  LOG_TEST_RESULT(safeZone.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);
  log(L"\ncall addJobsToJoblist() with invalid JobList...");
  LOG_TEST_RESULT(safeZone.addJobsToJoblist(&jobList, static_cast<JobListTypes>(12345)), L"\nExpected error!", JobResult::ERR_JOB_NOT_FOUND);
  log(L"\ncall addJobsToJoblist() with JobList, that not get jobs from the JobObject...");
  LOG_TEST_RESULT(safeZone.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nExpected error!", JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\ncall registerOutputs() with nullptr as JobDataHandler...");
  LOG_TEST_RESULT(safeZone.registerOutputs(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);
  log(L"\ncall registerInputs() with nullptr as JobDataHandler...");
  LOG_TEST_RESULT(safeZone.registerInputs(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);

  {
    log(L"\ncall registerOutputs() twice, which lead to an error, because it tried to publish the data twice...");
    test::MockJobDataHandler jdh;
    LOG_TEST_RESULT(safeZone.registerOutputs(&jdh), L"\nExpected success at the first call!", JobResult::STS_OK);
    LOG_TEST_RESULT(safeZone.registerOutputs(&jdh), L"\nExpected error at the second call!", JobResult::ERR_DATA_DOUBLE_WRITE);
  }

  {
    log(L"\ncall registerInputs() without any data registered...");
    test::MockJobDataHandler jdh;
    LOG_TEST_RESULT(safeZone.registerInputs(&jdh), L"\nExpected success at the first call!", JobResult::ERR_DATA_NEVER_WRITTEN);
  }

  {
    log(L"\nrun a test where the backward trafo of the command fails...");
    TestCase testCase {L"Failing backward trafo", {1, 1}, {2, 2}, {s_safeZone2}, JobResult::STS_OK, 0};
    Testenv testEnv(this, testCase);
    testEnv.m_cmd.setBwdFail(true);
    LOG_TEST_RESULT(testEnv.m_jobList.runAllJobs(), L"\nUnexpected result!", JobResult::ERR_MATH);
    LOG_TEST_RESULT(testEnv.m_obj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected diagnosis!", DETAILED_DIAG_SAFEZONE_TRANSFORM_FAILED);
  }

  {
    log(L"\nrun a test where the backward trafo of the command fails (with a zone in ACS)...");
    TestCase testCase {L"Failing backward trafo", {1, 1}, {2, 2}, {s_exclWorkArea}, JobResult::STS_OK, 0};
    Testenv testEnv(this, testCase);
    testEnv.m_cmd.setBwdFail(true);
    LOG_TEST_RESULT(testEnv.m_jobList.runAllJobs(), L"\nUnexpected result!", JobResult::ERR_MATH);
    LOG_TEST_RESULT(testEnv.m_obj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected diagnosis!", DETAILED_DIAG_SAFEZONE_TRANSFORM_FAILED);
  }

  {
    log(L"\nrun a test where the forward trafo of the command fails (when determine the PCS start/end position of the command, which is interpolated in ACS)...");
    TestCase testCase {L"Failing forward trafo", {1, 1}, {2, 2}, {s_safeZone2}, JobResult::STS_OK, 0};
    Testenv testEnv(this, testCase);
    testEnv.m_cmd.setFwdFail(true);
    LOG_TEST_RESULT(testEnv.m_jobList.runAllJobs(), L"\nUnexpected result!", JobResult::ERR_MATH);
    LOG_TEST_RESULT(testEnv.m_obj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected diagnosis!", DETAILED_DIAG_SAFEZONE_TRANSFORM_FAILED);
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjSafeZones::testMisc()
{
  log(L"\n<BLUE><b>------- do test cases of miscellaneous functions -------</b></BLUE>");

  JobObjSafeZones safeZone;

  log(L"\ncall checkParameter (which will always be okay)...");
  LOG_TEST_RESULT(safeZone.checkParameter(nullptr, nullptr), L"\nGot unexpected result!", JobResult::STS_OK);

  log(L"\ntry to create a new instance...");
  auto newInstance = safeZone.createNew();
  LOG_TEST_RESULT_SET_PTR(newInstance, L"\nExpected valid pointer!");
  delete newInstance;

  log(L"\ntry to get the ID...");
  LOG_TEST_RESULT_STRING(safeZone.getID(), L"\nGot unexpected ID!", "motion::core::job::JobObjSafeZones");

  log(L"\ntry to get the JobString without any data...");
  LOG_TEST_RESULT_STRING(safeZone.getJobString(), L"\nGot unexpected JobString!", "safeZones()");

  log(L"\ntry to get the JobString with some data...");
  cmd::OptSafeZones data;
  cmd::OptionSingleSafeZoneT zone;
  zone.m_name = "Zone_1";
  data.getRef().m_safeZonesMCS.push_back(zone);
  zone.m_name = "New Work Area";
  data.getRef().m_safeZonesPCS.push_back(zone);
  LOG_TEST_RESULT(safeZone.setJobData(&data), L"\nCan't set JobData!", JobResult::STS_OK);
  LOG_TEST_RESULT_STRING(safeZone.getJobString(), L"\nGot unexpected JobString!", "safeZones(New Work Area,Zone_1)");

  log(L"\ntry to read the JobData...");
  auto jobData = safeZone.getJobData();
  LOG_TEST_RESULT_SET_PTR(jobData, L"\nExpected valid pointer!");
  auto jobDataTyped = cmd::OptSafeZones::safeCast(jobData);
  LOG_TEST_RESULT_SET_PTR(jobDataTyped, L"\nExpected valid pointer!");
  if (jobDataTyped)
  {
    LOG_TEST_RESULT_STRING(jobDataTyped->get().m_safeZonesMCS.front().m_name, L"\nUnexpected name of safe zone found!", "Zone_1");
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjSafeZones::runSingleTestCase(const TestCase& testCase)
{
  log(L"\n<BLUE><b>------- run test case \'%ls\' -------</b></BLUE>", testCase.m_name);
  Testenv testEnv(this, testCase);

  log(L"\ncall the jobs...");
  auto res = testEnv.m_jobList.runAllJobs();

  log(L"\ncheck for expected result...");
  LOG_TEST_RESULT(res, L"\nUnexpected result found!", testCase.m_expRes);

  if (res != JobResult::STS_OK)
  {
    log(L"\nand error was received, now check for the expected detail diagnosis...");
    LOG_TEST_RESULT(testEnv.m_obj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected result found!", testCase.m_expDetailDiag);
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjSafeZones::runSingleTestCaseIF(const TestCase& testCase)
{
  log(L"\n<BLUE><b>------- run test case \'%ls\' using the safe zone interface -------</b></BLUE>", testCase.m_name);
  Testenv testEnv(this, testCase);

  log(L"\nget the interface of the safe zones...");
  const ISafeZonesPtr* safeZonesIF {};
  RETURN_TEST_RESULT(ISafeZonesPtr::readWhenAvailable(&testEnv.m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, safeZonesIF), L"\nExpected to get the interface!", JobResult::STS_OK);
  RETURN_TEST_RESULT_SET_PTR(safeZonesIF, L"\nExpected to get the interface!");

  cmd::PositionT lineStart {testCase.m_lineStart[0] / 10.0, testCase.m_lineStart[1] / 10.0, 0.0};
  cmd::PositionT lineEnd {testCase.m_lineEnd[0] / 10.0, testCase.m_lineEnd[1] / 10.0, 0.0};
  std::uint32_t detailCode;
  std::string safeZoneName;
  safe_zones::Uncovered uncovered;
  auto res = safeZonesIF->get()->checkLinePCS(lineStart, lineEnd, detailCode, safeZoneName, uncovered);
  log(L"\ncheck for expected result (should be always okay, except parameters are invalid)...");
  auto expRes = (testCase.m_expRes == JobResult::ERR_INVALID_PARAMETER) ? JobResult::ERR_INVALID_PARAMETER :
    (testCase.m_expRes == JobResult::ERR_NOK) ? JobResult::STS_CHECK_FAILED : JobResult::STS_OK;
  LOG_TEST_RESULT(res, L"\nUnexpected result found!", expRes);

  if (res == JobResult::STS_CHECK_FAILED)
  {
    log(L"\nthe check failed, now check for the expected detail diagnosis...");
    LOG_TEST_RESULT(detailCode, L"\nUnexpected result found!", testCase.m_expDetailDiag);
    log(L"\nand check for the safe zone name...");
    LOG_TEST_RESULT_STRING(safeZoneName, L"\nUnexpected result found!", testCase.m_expSafeZoneName);
  }

  log(L"\ndone!\n");
  return S_OK;
}

TestJobObjSafeZones::Testenv::Testenv(TestJobObjSafeZones* test, const TestCase& testCase) : m_frame(&m_cmd)
{
  std::vector<JobResult> result;
  result.push_back(ICmdPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjSafeZones::Testenv::Testenv", &m_cmdPtr));
  result.push_back(IObjPtr::registerPublish(&m_jdh, &SectionNameList::g_objData, "TestJobObjSafeZones::Testenv::Testenv", &m_objPtr));
  result.push_back(IGeometryReadPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjSafeZones::Testenv::Testenv", &m_geoRead));
  result.push_back(KinAxsCfg::registerPublish(&m_jdh, &SectionNameList::g_objData, "TestJobObjSafeZones::Testenv::Testenv", &m_kinAxsCfg));

  // simulate ACS interpolation
  m_geoIf.m_startPose.m_axes[10] = testCase.m_lineStart[0];
  m_geoIf.m_startPose.m_axes[11] = testCase.m_lineStart[1];
  m_geoIf.m_endPose.m_axes[10] = testCase.m_lineEnd[0];
  m_geoIf.m_endPose.m_axes[11] = testCase.m_lineEnd[1];

  cmd::OptionSafeZonesT cmdData;
  for (const auto& zone : testCase.m_safeZones)
  {
    cmd::OptionSingleSafeZoneT zoneData;
    zoneData.m_geoType = cmd::OptionSafeZoneGeometricType::BOX;
    zoneData.m_name = zone.m_name;
    zoneData.m_type = zone.m_type;
    // limits for the ACS box are at the index 10 and 11
    int index1 = (zone.m_cos == cmd::kin::CmdTargetCOS::ACS) ? 10 : 0;
    zoneData.m_box[index1].m_active = true;
    zoneData.m_box[index1].m_min = zone.m_min[0];
    zoneData.m_box[index1].m_max = zone.m_max[0];
    zoneData.m_box[index1 + 1].m_active = true;
    zoneData.m_box[index1 + 1].m_min = zone.m_min[1];
    zoneData.m_box[index1 + 1].m_max = zone.m_max[1];

    switch (zone.m_cos)
    {
      case cmd::kin::CmdTargetCOS::PCS:
        cmdData.m_safeZonesPCS.push_back(zoneData);
        break;
      case cmd::kin::CmdTargetCOS::WCS:
        cmdData.m_safeZonesWCS.push_back(zoneData);
        break;
      case cmd::kin::CmdTargetCOS::MCS:
        cmdData.m_safeZonesMCS.push_back(zoneData);
        break;
      case cmd::kin::CmdTargetCOS::ACS:
        cmdData.m_safeZonesACS.push_back(zoneData);
        break;
      default:
        result.push_back(JobResult::ERR_INVALID_PARAMETER);
        break;
    }
  }

  cmd::OptSafeZones cmdDataPtr(cmdData);
  result.push_back(m_safeZones.setJobData(&cmdDataPtr));
  result.push_back(m_safeZones.addJobsToJoblist(&m_jobList, JobListTypes::JOB_JOBLISTTYPE_PREPARATION));
  result.push_back(m_safeZones.registerOutputs(&m_jdh));
  result.push_back(m_safeZones.registerInputs(&m_jdh));

  auto badRes = std::find_if(result.begin(), result.end(), [](JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    test->error(L"Error while setup the test environment! Error code: %x", *badRes);
  }

  if (testCase.m_ignoreBasicWorkAreaInCheck)
  {
    IgnoreBasicWorkAreaInCheck* ignoreBasicWorkAreaInCheck {};
    IgnoreBasicWorkAreaInCheck::registerReadMutable(&m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjSafeZones::Testenv::Testenv()", ignoreBasicWorkAreaInCheck);
    ignoreBasicWorkAreaInCheck->set(true);
  }

}

HRESULT TestJobObjSafeZones::testCheckLinePCSWithSafeZones()
{
  log(L"\n<BLUE><b>------- do test cases for checkLinePCSWithSafeZones() -------</b></BLUE>");

  for (const auto& testCase : s_testCasesWithSZ)
  {
    log(L"\n<BLUE>Test case: %ls</BLUE>", testCase.m_name);

    // Set up the test environment using the existing TestCase structure
    TestCase baseTestCase {
      testCase.m_name,                        // name
      {testCase.m_lineStart[0] * 10, testCase.m_lineStart[1] * 10},  // lineStart (scaled for ACS)
      {testCase.m_lineEnd[0] * 10, testCase.m_lineEnd[1] * 10},      // lineEnd (scaled for ACS)
      testCase.m_safeZones,                   // safeZones
      JobResult::STS_OK,                      // expRes - not relevant for this test
      0,                                      // expDetailDiag - not relevant for this test
      ""                                      // expSafeZoneName - not relevant for this test
    };

    Testenv testEnv(this, baseTestCase);

    if (testCase.m_bwdFail)
    {
      testEnv.m_cmd.setBwdFail(true);
    }

    // Get the safe zones interface
    const ISafeZonesPtr* safeZonesIF {};
    RETURN_TEST_RESULT(ISafeZonesPtr::readWhenAvailable(&testEnv.m_jdh, &SectionNameList::g_cmdData,
                                                        SectionMatchMode::MATCH_SECTION_EXACT, safeZonesIF),
                       L"\nExpected to get the interface!", JobResult::STS_OK);
    RETURN_TEST_RESULT_SET_PTR(safeZonesIF, L"\nExpected to get the interface!");

    // Create inputs for the method
    cmd::PositionT lineStart;
    cmd::PositionT lineEnd;
    lineStart[0] = testCase.m_lineStart[0];
    lineStart[1] = testCase.m_lineStart[1];
    lineStart[2] = testCase.m_lineStart[2];
    lineEnd[0] = testCase.m_lineEnd[0];
    lineEnd[1] = testCase.m_lineEnd[1];
    lineEnd[2] = testCase.m_lineEnd[2];

    // Vector to hold the remaining segments
    std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>> remain;

    // Call the method we're testing
    auto res = safeZonesIF->get()->checkLinePCSWithSafeZones(lineStart, lineEnd, remain);

    // Check the result
    LOG_TEST_RESULT(res, L"\nUnexpected result!", testCase.m_expRes);

    // Check the number of remaining segments
    LOG_TEST_RESULT(remain.size(), L"\nUnexpected number of remaining segments!", testCase.m_expRemainSize);

    // Log the coordinates of the remaining segments
    if (!remain.empty())
    {
      log(L"\nRemaining segments (%d):", (int)remain.size());
      for (size_t i = 0; i < remain.size(); ++i)
      {
        log(L"\n  Segment %d: (%.3f, %.3f, %.3f) - (%.3f, %.3f, %.3f)",
            (int)i,
            remain[i].first[0], remain[i].first[1], remain[i].first[2],
            remain[i].second[0], remain[i].second[1], remain[i].second[2]);
      }

      // Check the actual remain parts if expected
      if (testCase.m_checkRemainParts && !testCase.m_expRemainParts.empty())
      {
        const double epsilon = 0.05; // Allow some tolerance due to numerical issues and coordinate transformations

        for (size_t i = 0; i < remain.size() && i < testCase.m_expRemainParts.size(); ++i)
        {
          const auto& expStart = testCase.m_expRemainParts[i].first;
          const auto& expEnd = testCase.m_expRemainParts[i].second;
          const auto& actStart = remain[i].first;
          const auto& actEnd = remain[i].second;

          log(L"\n  Checking remain segment %d:", (int)i);
          log(L"\n    Expected: (%.3f, %.3f, %.3f) - (%.3f, %.3f, %.3f)",
              expStart[0], expStart[1], expStart[2],
              expEnd[0], expEnd[1], expEnd[2]);
          log(L"\n    Actual:   (%.3f, %.3f, %.3f) - (%.3f, %.3f, %.3f)",
              actStart[0], actStart[1], actStart[2],
              actEnd[0], actEnd[1], actEnd[2]);

          // Check start point coordinates
          LOG_TEST_RESULT(std::abs(actStart[0] - expStart[0]) < epsilon, L"\nStart point X coordinate differs too much from expected!", true);
          LOG_TEST_RESULT(std::abs(actStart[1] - expStart[1]) < epsilon, L"\nStart point Y coordinate differs too much from expected!", true);
          LOG_TEST_RESULT(std::abs(actStart[2] - expStart[2]) < epsilon, L"\nStart point Z coordinate differs too much from expected!", true);

          // Check end point coordinates
          LOG_TEST_RESULT(std::abs(actEnd[0] - expEnd[0]) < epsilon, L"\nEnd point X coordinate differs too much from expected!", true);
          LOG_TEST_RESULT(std::abs(actEnd[1] - expEnd[1]) < epsilon, L"\nEnd point Y coordinate differs too much from expected!", true);
          LOG_TEST_RESULT(std::abs(actEnd[2] - expEnd[2]) < epsilon, L"\nEnd point Z coordinate differs too much from expected!", true);
        }
      }
    }
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjSafeZones::testCheckMoveForBasicWorkArea()
{
  log(L"\n<BLUE><b>------- do test cases for checkMoveForBasicWorkArea() -------</b></BLUE>");

  for (const auto& testCase : s_testCasesCheckMoveForBasicWorkArea)
  {
    log(L"\n<BLUE>Test case: %ls</BLUE>", testCase.m_name);

    // Set up the test environment using the existing TestCase structure
    TestCase baseTestCase {
      testCase.m_name,                        // name
      {testCase.m_lineStart[0] * 10, testCase.m_lineStart[1] * 10},  // lineStart (scaled for ACS)
      {testCase.m_lineEnd[0] * 10, testCase.m_lineEnd[1] * 10},      // lineEnd (scaled for ACS)
      testCase.m_safeZones,                   // safeZones (either none or BasicWorkArea)
      JobResult::STS_OK,                      // expRes - not relevant for this test
      0,                                      // expDetailDiag - not relevant for this test
      ""                                      // expSafeZoneName - not relevant for this test
    };

    Testenv testEnv(this, baseTestCase);

    if (testCase.m_bwdFail)
    {
      testEnv.m_cmd.setBwdFail(true);
    }

    // Get the safe zones interface
    const ISafeZonesPtr* safeZonesIF {};
    RETURN_TEST_RESULT(ISafeZonesPtr::readWhenAvailable(&testEnv.m_jdh, &SectionNameList::g_cmdData,
                                                        SectionMatchMode::MATCH_SECTION_EXACT, safeZonesIF),
                       L"\nExpected to get the interface!", JobResult::STS_OK);
    RETURN_TEST_RESULT_SET_PTR(safeZonesIF, L"\nExpected to get the interface!");

    // Create inputs for the method
    cmd::PositionT lineStart;
    cmd::PositionT lineEnd;
    lineStart[0] = testCase.m_lineStart[0];
    lineStart[1] = testCase.m_lineStart[1];
    lineStart[2] = testCase.m_lineStart[2];
    lineEnd[0] = testCase.m_lineEnd[0];
    lineEnd[1] = testCase.m_lineEnd[1];
    lineEnd[2] = testCase.m_lineEnd[2];

    // Call the method we're testing
    auto res = safeZonesIF->get()->checkMoveForBasicWorkArea(lineStart, lineEnd);

    // Check the result
    LOG_TEST_RESULT(res, L"\nUnexpected result!", testCase.m_expRes);
  }

  return S_OK;
}
