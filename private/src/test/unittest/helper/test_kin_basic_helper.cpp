#include "stdafx.h"
#include <string>
#include <cmath>

#include "motion/jobs/interface/kin_basic_helper.h"
#include "test_kin_basic_helper.h"

#include "mockup_pool.h"
#include "motion/test/result_helper.h"

REGISTER_TEST(TestKinBasicHelper);
REGISTER_TEST_TO_GROUP(TestKinBasicHelper, CmdTest);
REGISTER_TEST_TO_GROUP(TestKinBasicHelper, AutoTest);

using namespace motion::core;

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


namespace test
{
  cmd::KinPose DEFAULT_POSE1 {cmd::poseFromVect({1, 2, 3}, {sqrt(0.75), 0, 0.5, 0}), {5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20}};    ///< default pose for test cases
  cmd::KinPose DEFAULT_POSE2 {cmd::poseFromVect({2, 1, 0}, {sqrt(0.75), 0.5, 0, 0}), {5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20}};    ///< default pose for test cases
}

const std::vector<TestKinBasicHelper::TestCasePose> TestKinBasicHelper::s_testCasesPose {
  // name                     KinPose              ACS?   PosCap               OriCap               EulerConvention                              expected result
  {L"1. ACS request",         test::DEFAULT_POSE1, true,  cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, orientation::EulerConvention::XYZ_extrinsic, {5, 6, 7,   8, 9, 10,   11, 12, 13, 14, 15, 16, 17, 18, 19, 20}},
  {L"2. full MCS request",    test::DEFAULT_POSE1, false, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, orientation::EulerConvention::XYZ_extrinsic, {1, 2, 3,   0, 60, 0,   11, 12, 13, 14, 15, 16, 17, 18, 19, 20}},
  {L"3. MCS ZX request",      test::DEFAULT_POSE1, false, cmd::PosCap::POS_ZX, cmd::OriCap::ORI_3D, orientation::EulerConvention::XYZ_extrinsic, {1, 0, 3,   0, 60, 0,   11, 12, 13, 14, 15, 16, 17, 18, 19, 20}},
  {L"4. MCS NO_ORI request",  test::DEFAULT_POSE1, false, cmd::PosCap::POS_3D, cmd::OriCap::NO_ORI, orientation::EulerConvention::XYZ_extrinsic, {1, 2, 3,   0,  0, 0,   11, 12, 13, 14, 15, 16, 17, 18, 19, 20}},
  {L"5. full MCS; ZYZ Euler", test::DEFAULT_POSE1, false, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, orientation::EulerConvention::ZYZ_intrinsic, {1, 2, 3,   -180, -60, -180,   11, 12, 13, 14, 15, 16, 17, 18, 19, 20}},
  {L"6. full MCS; ZYZ Euler", test::DEFAULT_POSE2, false, cmd::PosCap::POS_3D, cmd::OriCap::ORI_3D, orientation::EulerConvention::ZYZ_intrinsic, {2, 1, 0,  90,-60,-90,  11, 12, 13, 14, 15, 16, 17, 18, 19, 20}},
};

const std::vector<TestKinBasicHelper::TestCaseCOS> TestKinBasicHelper::s_testCasesCOS {
  // name                  externalCOS                    internal COS
  {L"1. ACS",              cmd::kin::CmdTargetCOS::ACS,   cmd::CoordSys::ACS},
  {L"2. MCS",              cmd::kin::CmdTargetCOS::MCS,   cmd::CoordSys::MCS},
  {L"3. WCS",              cmd::kin::CmdTargetCOS::WCS,   cmd::CoordSys::WCS},
  {L"4. PCS",              cmd::kin::CmdTargetCOS::PCS,   cmd::CoordSys::PCS},
  {L"5. CCS",              cmd::kin::CmdTargetCOS::CCS,   cmd::CoordSys::CCS},
  {L"6. TCS",              cmd::kin::CmdTargetCOS::TCS,   cmd::CoordSys::TCS},
  {L"7. COS is undefined", cmd::kin::CmdTargetCOS::UNDEF, cmd::CoordSys::UNDEF}
};


HRESULT TestKinBasicHelper::doTest()
{
  HRESULT res = S_OK;
  log(L"\nRun test cases for pose converion");
  for (const auto& testCase : s_testCasesPose)
  {
    res |= runTestCasePose(testCase);
  }
  log(L"\nRun test cases for external to internal COS converion");
  for (const auto& testCase : s_testCasesCOS)
  {
    res |= runTestCaseExtToIntCOS(testCase);
  }
  log(L"\nRun test cases for internal to external COS converion");
  for (const auto& testCase : s_testCasesCOS)
  {
    res |= runTestCaseIntToExtCOS(testCase);
  }

  res |= runTestForSafeZoneLinesForACSMotion();
  res |= runTestPosAndOriStrings();

  return res;
}

HRESULT TestKinBasicHelper::runTestCasePose(const TestCasePose& testCase)
{
  double output[MAX_AXES_PER_KIN] {};

  log(L"\nRun test case %ls...", testCase.m_name);
  job::KinBasicHelper::readFromKinPoseToDoubleArray(output, testCase.m_kinPose, testCase.m_isACS, testCase.m_posCap, testCase.m_oriCap, testCase.m_eulerConv);

  auto errCnt = getNumErrors();
  LOG_TEST_RESULT_FLT_ARRY(output, L"\nUnexpected result!", testCase.expected.data(), testCase.expected.size(), STD_EPS);
  if (errCnt != getNumErrors())
  {
    return E_FAIL;
  }

  // just for code coverage
  job::KinBasicHelper::patchPose(output, testCase.m_kinPose);

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestKinBasicHelper::runTestCaseExtToIntCOS(const TestCaseCOS& testCase)
{
  cmd::CoordSys intCoordSys {};

  log(L"\nRun test case %ls...", testCase.m_name);
  intCoordSys = job::cmdCoordSysToCoordSys(testCase.m_extCOS);
  RETURN_TEST_RESULT(intCoordSys, L"invalid result for internal COS!", testCase.m_intCOS);
  return S_OK;
}

HRESULT TestKinBasicHelper::runTestCaseIntToExtCOS(const TestCaseCOS& testCase)
{
  cmd::kin::CmdTargetCOS extCoordSys {};

  log(L"\nRun test case %ls...", testCase.m_name);
  extCoordSys = job::coordSysToCmdCoordSys(testCase.m_intCOS);
  RETURN_TEST_RESULT(extCoordSys, L"invalid result for external COS!", testCase.m_extCOS);
  return S_OK;
}

HRESULT TestKinBasicHelper::runTestForSafeZoneLinesForACSMotion()
{
  log(L"\n\nRun test for getSafeZoneLinesForACSMotion function...");


  // Initialize the test
  MockKinCmd mockKinCmd;
  std::vector<motion::core::cmd::SafeZoneLineT> lines;

  // Test case 1: Null pointer test
  {
    log(L"\nTest case 1: Null pointer test...");
    double startPosACS[MAX_AXES_PER_KIN] = { 0, 0, 0 };
    double endPosAcs[MAX_AXES_PER_KIN] = { 10, 10, 0 };

    auto res = job::KinBasicHelper::getSafeZoneLinesForACSMotion(startPosACS, endPosAcs, nullptr, lines);
    LOG_TEST_RESULT(res, L"Expected ERR_INVALID_POINTER for null kinCmd!", job::JobResult::ERR_INVALID_POINTER);
  }

  // Test case 2: Basic straight line (should result in multiple segments)
  {
    log(L"\nTest case 2: Straight line test...");
    double startPosACS[MAX_AXES_PER_KIN] = {};
    double endPosAcs[MAX_AXES_PER_KIN] = {};

    // Initialize start position
    startPosACS[0] = 0.0;  // X
    startPosACS[1] = 0.0;  // Y
    startPosACS[2] = 0.0;  // Z

    // Initialize end position
    endPosAcs[0] = 10.0;  // X
    endPosAcs[1] = 0.0;   // Y
    endPosAcs[2] = 0.0;   // Z

    // Clear lines vector
    lines.clear();

    mockKinCmd.m_straigthLine = true;
    mockKinCmd.m_straigthLineWithEdge = false;
    auto res = job::KinBasicHelper::getSafeZoneLinesForACSMotion(startPosACS, endPosAcs, &mockKinCmd, lines);
    LOG_TEST_RESULT(res, L"Expected STS_OK for straight line!", job::JobResult::STS_OK);

    // Verify the number of segments
    // For this straight line case, we should have at least 3 segments because of the initial splitting
    LOG_TEST_RESULT(lines.size(), L"Expected at least 3 segments for straight line with initial splits!", 3);
  }

  // Test case 3: Curved path (should result in more segments due to deviation)
  {
    log(L"\nTest case 3: Curved path test");
    double startPosACS[MAX_AXES_PER_KIN] = {};
    double endPosAcs[MAX_AXES_PER_KIN] = {};

    // Initialize start position
    startPosACS[0] = 0.0;  // X
    startPosACS[1] = 0.0;  // Y
    startPosACS[2] = 0.0;  // Z

    // Initialize end position - this will create a path with significant curvature
    endPosAcs[0] = 10.0;  // X
    endPosAcs[1] = 10.0;  // Y - with our mock transformation, this will create curvature
    endPosAcs[2] = 0.0;   // Z

    // Clear lines vector
    lines.clear();

    mockKinCmd.m_straigthLine = false;
    mockKinCmd.m_straigthLineWithEdge = false;
    auto res = job::KinBasicHelper::getSafeZoneLinesForACSMotion(startPosACS, endPosAcs, &mockKinCmd, lines);
    LOG_TEST_RESULT(res, L"Expected STS_OK for curved path!", job::JobResult::STS_OK);

    // Verify the number of segments - curved path should result in more splits
    // With our mock transformation and deviation thresholds, we should have more segments
    size_t expectedMinSegments = 5; // Expect at least 5 segments for curved path

    if (lines.size() < expectedMinSegments)
    {
      log(L"<RED><b>Expected at least %zu segments for curved path, but got %zu!</b></RED>",
        expectedMinSegments, lines.size());
      return E_FAIL;
    }

    // Check that start and end points match expected values
    const auto& firstSegment = lines.front();
    const auto& lastSegment = lines.back();

    // Check start point of first segment (should be close to transformed startPosACS)
    double expectedStartX = startPosACS[0];
    double expectedStartY = startPosACS[1] + 2.0 * (startPosACS[0] / 10.0) * (startPosACS[0] / 10.0); // Apply our mock transformation

    double actualStartX = firstSegment.m_start.m_pose.m_pos.x();
    double actualStartY = firstSegment.m_start.m_pose.m_pos.y();

    // Check with some tolerance
    const double EPSILON = 0.001;
    bool startPointCorrect =
      (std::abs(actualStartX - expectedStartX) < EPSILON) &&
      (std::abs(actualStartY - expectedStartY) < EPSILON);

    if (!startPointCorrect)
    {
      log(L"<RED><b>Start point doesn't match expected transformed position!</b></RED>");
      log(L"Expected: (%f, %f), Actual: (%f, %f)", expectedStartX, expectedStartY, actualStartX, actualStartY);
      return E_FAIL;
    }

    // Check end point of last segment (should be close to transformed endPosAcs)
    double expectedEndX = endPosAcs[0];
    double expectedEndY = endPosAcs[1] + 2.0 * (endPosAcs[0] / 10.0) * (endPosAcs[0] / 10.0); // Apply our mock transformation

    double actualEndX = lastSegment.m_end.m_pose.m_pos.x();
    double actualEndY = lastSegment.m_end.m_pose.m_pos.y();

    bool endPointCorrect =
      (std::abs(actualEndX - expectedEndX) < EPSILON) &&
      (std::abs(actualEndY - expectedEndY) < EPSILON);

    if (!endPointCorrect)
    {
      log(L"<RED><b>End point doesn't match expected transformed position!</b></RED>");
      log(L"Expected: (%f, %f), Actual: (%f, %f)", expectedEndX, expectedEndY, actualEndX, actualEndY);
      return E_FAIL;
    }
  }

  // Test case 4: Check continuity between segments
  {
    log(L"\nTest case 4: Segment continuity test");

    if (lines.size() < 2)
    {
      log(L"<YELLOW><b>Not enough segments to test continuity. Skipping test case 4.</b></YELLOW>");
    }
    else
    {
      bool continuityError = false;
      const double EPSILON = 0.001;

      // Check that end of each segment matches start of next segment
      for (size_t i = 0; i < lines.size() - 1; ++i)
      {
        const auto& currentSegment = lines[i];
        const auto& nextSegment = lines[i + 1];

        // Check XYZ coordinates
        for (int j = 0; j < 3; ++j)
        {
          if (std::abs(currentSegment.m_end.m_pose.m_pos[j] - nextSegment.m_start.m_pose.m_pos[j]) >= EPSILON)
          {
            log(L"<RED><b>Discontinuity found between segment %zu and %zu at coordinate %d!</b></RED>",
              i, i + 1, j);
            continuityError = true;
          }
        }
      }

      LOG_TEST_RESULT(continuityError, L"Found discontinuity between segments!", false);
    }
  }

  // Test case 5: Error on the first 3 segments
  {
    log(L"\nTest case 5: Error on the first 3 segments");
    double startPosACS[MAX_AXES_PER_KIN] = {};
    double endPosAcs[MAX_AXES_PER_KIN] = {};

    // Initialize start position
    startPosACS[0] = 0.0;  // X
    startPosACS[1] = 0.0;  // Y
    startPosACS[2] = 0.0;  // Z

    // Initialize end position - this will create a path with significant curvature
    endPosAcs[0] = 10.0;  // X
    endPosAcs[1] = 10.0;  // Y - with our mock transformation, this will create curvature
    endPosAcs[2] = 0.0;   // Z

    // Clear lines vector
    lines.clear();

    mockKinCmd.m_straigthLine = false;
    mockKinCmd.m_straigthLineWithEdge = false;
    mockKinCmd.m_trafoFailCnt = 1;
    auto res = job::KinBasicHelper::getSafeZoneLinesForACSMotion(startPosACS, endPosAcs, &mockKinCmd, lines);
    LOG_TEST_RESULT(res, L"Expected ERR_TRAFO_UNREACHABLE for curved path!", job::JobResult::ERR_TRAFO_UNREACHABLE);
  }

  // Test case 6: Error on the 10th segment
  {
    log(L"\nTest case 6: Error on the 10th segment");
    double startPosACS[MAX_AXES_PER_KIN] = {};
    double endPosAcs[MAX_AXES_PER_KIN] = {};

    // Initialize start position
    startPosACS[0] = 0.0;  // X
    startPosACS[1] = 0.0;  // Y
    startPosACS[2] = 0.0;  // Z

    // Initialize end position - this will create a path with significant curvature
    endPosAcs[0] = 10.0;  // X
    endPosAcs[1] = 10.0;  // Y - with our mock transformation, this will create curvature
    endPosAcs[2] = 0.0;   // Z

    // Clear lines vector
    lines.clear();

    mockKinCmd.m_straigthLine = false;
    mockKinCmd.m_straigthLineWithEdge = false;
    mockKinCmd.m_trafoFailCnt = 10;
    auto res = job::KinBasicHelper::getSafeZoneLinesForACSMotion(startPosACS, endPosAcs, &mockKinCmd, lines);
    LOG_TEST_RESULT(res, L"Expected ERR_TRAFO_UNREACHABLE for curved path!", job::JobResult::ERR_TRAFO_UNREACHABLE);
  }

  // Test case 7: Empty input (should return empty lines)
  {
    log(L"\nTest case 7: Empty input test");
    double startPosACS[MAX_AXES_PER_KIN] = {};
    double endPosAcs[MAX_AXES_PER_KIN] = {};
    // Clear lines vector
    lines.clear();
    mockKinCmd.m_straigthLine = true;
    auto res = job::KinBasicHelper::getSafeZoneLinesForACSMotion(startPosACS, endPosAcs, &mockKinCmd, lines);
    LOG_TEST_RESULT(res, L"Expected STS_OK for empty input!", job::JobResult::STS_OK);
    // Verify that no segments were created
    LOG_TEST_RESULT(lines.empty(), L"Expected no segments for empty input!", true);
  }

  // Test case 8: Straight line with edge in the middle (should result in 4 segments - 3 initial + 1 extra)
  {
    log(L"\nTest case 8: Straight line with edge in the middle...");
    double startPosACS[MAX_AXES_PER_KIN] = {};
    double endPosAcs[MAX_AXES_PER_KIN] = {};

    // Initialize start position
    startPosACS[0] = 0.0;  // X
    startPosACS[1] = 0.0;  // Y
    startPosACS[2] = 0.0;  // Z

    // Initialize end position
    endPosAcs[0] = 10.0;  // X
    endPosAcs[1] = 10.0;  // Y
    endPosAcs[2] = 0.0;   // Z

    // Clear lines vector
    lines.clear();

    mockKinCmd.m_straigthLineWithEdge = true;
    auto res = job::KinBasicHelper::getSafeZoneLinesForACSMotion(startPosACS, endPosAcs, &mockKinCmd, lines);
    LOG_TEST_RESULT(res, L"Expected STS_OK for straight line!", job::JobResult::STS_OK);

    // Verify the number of segments
    // For this straight line case, we should have at least 4 segments because of the initial splitting + 1 extra segment
    LOG_TEST_RESULT(lines.size(), L"Expected at least 3 segments for straight line with initial splits!", 4);
  }

  log(L"\n<DARK_GREEN><b>All tests for getSafeZoneLinesForACSMotion passed successfully.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestKinBasicHelper::runTestPosAndOriStrings()
{
  log(L"\n\nRun test for position and orientation strings...");

  test::MockKinObject kinObj;
  kinObj.getKinCfg()->getKinUnitCfg()->setPosUnit(0, Unit::MILLIMETER);
  kinObj.getKinCfg()->getKinUnitCfg()->setPosUnit(1, Unit::INCH);
  kinObj.getKinCfg()->getKinUnitCfg()->setPosUnit(2, Unit::CENTIMETER);

  cmd::KinPose pose;
  pose.m_pose.m_pos = {0.1, 0.31496, -0.752};

  orientation::EulerAngles eulerAngles;
  eulerAngles.initFromEulerAngles(orientation::EulerConvention::XYZ_extrinsic, 45.0, 30.0, 10.0);
  pose.m_pose.m_ori = eulerAngles.toOrientation().getQuaternion();

  log(L"\nCreate a position string...");
  LOG_TEST_RESULT_STRING(job::KinBasicHelper::getKinPosString(pose, kinObj), L"Invalid position string!", "Pos: 100mm, 12.4in, -75.2cm");
  log(L"\nCreate an orientation string...");
  LOG_TEST_RESULT_STRING(job::KinBasicHelper::getKinOriString(pose), L"Invalid orientation string!", "Ori: 45, 30, 10");
  log(L"\nCreate a string with position and orientation...");
  LOG_TEST_RESULT_STRING(job::KinBasicHelper::getKinPoseString(pose, kinObj), L"Invalid pose string!", "Pos: 100mm, 12.4in, -75.2cm; Ori: 45, 30, 10");


  test::MockObjMaster::MockSlaveData slaveData[MAX_AXES_PER_KIN] {};
  slaveData[7].m_inUse = true;
  slaveData[7].m_name = "R2";
  slaveData[11].m_inUse = true;
  slaveData[11].m_name = "Lin1";
  static_cast<test::MockObjMaster*>(kinObj.toIObj()->getMaster())->setSlaveData(slaveData);

  test::MockAxsCfg axsCfg1;
  axsCfg1.getUnitCfg()->setUnit(UnitValueType::POSITION, Unit::DEGREE);
  test::MockAxsCfg axsCfg2;
  axsCfg2.getUnitCfg()->setUnit(UnitValueType::POSITION, Unit::INCH);

  cmd::KinAxsCfgT kinAxsCfg {};
  kinAxsCfg.m_axsCfg[7] = &axsCfg1;   // R2
  kinAxsCfg.m_axsCfg[11] = &axsCfg2;  // Lin1

  pose.m_axes[7] = 123.456;      // R2 == 123.456deg
  pose.m_axes[11] = -0.04572;    // Lin1 == -1.8in

  log(L"\nCreate a string with additional axes...");
  LOG_TEST_RESULT_STRING(job::KinBasicHelper::getKinAddAxesString(pose, kinObj, kinAxsCfg), L"Invalid additional axes string!", "R2=123.456deg, Lin1=-1.8in");
  log(L"\nCreate a string with position, orientation and additional axes...");
  LOG_TEST_RESULT_STRING(job::KinBasicHelper::getKinPoseFullString(pose, kinObj, kinAxsCfg), L"Invalid full pose string!", "Pos: 100mm, 12.4in, -75.2cm; Ori: 45, 30, 10; R2=123.456deg, Lin1=-1.8in");


  slaveData[0].m_inUse = true;
  slaveData[0].m_name = "X";
  slaveData[1].m_inUse = true;
  slaveData[1].m_name = "Y";
  slaveData[2].m_inUse = true;
  slaveData[2].m_name = "Z";
  static_cast<test::MockObjMaster*>(kinObj.toIObj()->getMaster())->setSlaveData(slaveData);

  test::MockAxsCfg axsCfgX;
  axsCfgX.getUnitCfg()->setUnit(UnitValueType::POSITION, Unit::CENTIMETER);
  test::MockAxsCfg axsCfgY;
  axsCfgY.getUnitCfg()->setUnit(UnitValueType::POSITION, Unit::MILLIMETER);
  test::MockAxsCfg axsCfgZ;
  axsCfgZ.getUnitCfg()->setUnit(UnitValueType::POSITION, Unit::METER);
  kinAxsCfg.m_axsCfg[0] = &axsCfgX;
  kinAxsCfg.m_axsCfg[1] = &axsCfgY;
  kinAxsCfg.m_axsCfg[2] = &axsCfgZ;

  pose.m_axes[0] = 0.12;
  pose.m_axes[1] = -0.045;
  pose.m_axes[2] = 6.7;

  log(L"\nCreate a string with an ACS position...");
  LOG_TEST_RESULT_STRING(job::KinBasicHelper::getKinACSPositionString(pose, kinObj, kinAxsCfg), L"Invalid ACS position string!", "X=12cm, Y=-45mm, Z=6.7m, R2=123.456deg, Lin1=-1.8in");

  return S_OK;
}
