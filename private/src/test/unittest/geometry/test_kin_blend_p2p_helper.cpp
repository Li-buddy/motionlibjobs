/// @file
///
/// This file is part of the motion library and implements the unit test for KinBlendP2PHelper
///
/// @copyright (C) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "stdafx.h"
#include "test_kin_blend_p2p_helper.h"


REGISTER_TEST(TestKinBlendP2PHelper);
REGISTER_TEST_TO_GROUP(TestKinBlendP2PHelper, JobTest);
REGISTER_TEST_TO_GROUP(TestKinBlendP2PHelper, AutoTest);

using namespace motion::core::job;

// Define test cases
const std::vector<TestKinBlendP2PHelper::TestCase> TestKinBlendP2PHelper::s_testCases {
  // name                                         geoIpoLength  geoResult           kinCmdResult         kinCmdFailCnt  targetDist  useStart  expectedResult       expectedIpoLength  checkExact
  {L"1. Normal case - start pos, exact match",    10.0,         JobResult::STS_OK,  JobResult::STS_OK,   1000000,       13.416408,  true,     JobResult::STS_OK,   3.5856862068,      true},
  {L"2. Normal case - end pos, exact match",      10.0,         JobResult::STS_OK,  JobResult::STS_OK,   1000000,       13.416408,  false,    JobResult::STS_OK,   6.4143138,         true},
  {L"3. Small target distance from start",        10.0,         JobResult::STS_OK,  JobResult::STS_OK,   1000000,       0.05,       true,     JobResult::STS_OK,   0.0133633613,      true},
  {L"4. Large target distance - full length",     10.0,         JobResult::STS_OK,  JobResult::STS_OK,   1000000,       50.0,       true,     JobResult::STS_OK,   10.0,              true},
  {L"5. Zero interpolation length",               0.0,          JobResult::STS_OK,  JobResult::STS_OK,   1000000,       5.0,        true,     JobResult::STS_OK,   0.0,               true},
  {L"6. Very small interpolation length",         1e-12,        JobResult::STS_OK,  JobResult::STS_OK,   1000000,       5.0,        true,     JobResult::STS_OK,   0.0,               true},
  {L"7. Geometry error - getIpoLength fail",      10.0,         JobResult::ERR_MATH,JobResult::STS_OK,   1000000,       5.0,        true,     JobResult::ERR_MATH, 0.0,               false},
  {L"8a. KinCmd error",                           10.0,         JobResult::STS_OK,  JobResult::ERR_TRAFO_UNREACHABLE, 1,  5.0,      true,     JobResult::ERR_TRAFO_UNREACHABLE, 0.0,  false},
  {L"8b. KinCmd error - CoarseSearch fail",       10.0,         JobResult::STS_OK,  JobResult::ERR_TRAFO_UNREACHABLE, 3,  5.0,      true,     JobResult::ERR_TRAFO_UNREACHABLE, 0.0,  false},
  {L"8c. KinCmd error - binarySearch fail",       10.0,         JobResult::STS_OK,  JobResult::ERR_TRAFO_UNREACHABLE, 10, 5.0,      true,     JobResult::ERR_TRAFO_UNREACHABLE, 0.0,  false},
};

// ---------------------------------------------------------------------------
// Implementation
// ---------------------------------------------------------------------------

HRESULT TestKinBlendP2PHelper::doTest()
{
  log(L"\n<BLUE><b>------- KinBlendP2PHelper Test -------</b></BLUE>");

  HRESULT result = S_OK;

  result |= testBasic();

  // Run all defined test cases
  for (const auto& testCase : s_testCases)
  {
    result |= runSingleTestCase(testCase);
  }

  log(L"\n<BLUE><b>------- Test End -------</b></BLUE>");

  return result;
}

HRESULT TestKinBlendP2PHelper::testBasic()
{
  log(L"\n<BLUE><b>------- do basic tests for KinBlendP2PHelper -------</b></BLUE>");

  // Create a test environment with default values
  TestCase testCase {L"Basic Test", 10.0, JobResult::STS_OK, JobResult::STS_OK, 100000, 5.0, true, JobResult::STS_OK, 1.336306, true};
  Testenv testEnv(this, testCase);

  // Test calculateInterpolationLength with normal parameters
  {
    log(L"\nTesting calculateInterpolationLength with normal parameters...");

    double ipoLength = 0.0;
    auto result = KinBlendP2PHelper::calculateInterpolationLength(
      testEnv.m_geometry, testEnv.m_kinCmd, 5.0, true, ipoLength);

    LOG_TEST_RESULT(result, L"\nUnexpected result!", JobResult::STS_OK);
    LOG_TEST_RESULT(ipoLength >= 0.0 && ipoLength <= 10.0, L"\nInterpolation length should be in valid range!", true);

    // Test that we get a reasonable result
    bool reasonableResult = ipoLength > 0.0;
    LOG_TEST_RESULT(reasonableResult, L"\nShould get a positive interpolation length!", true);
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestKinBlendP2PHelper::runSingleTestCase(const TestCase& testCase)
{
  log(L"\n<BLUE><b>------- run test case \'%ls\' -------</b></BLUE>", testCase.m_name);
  Testenv testEnv(this, testCase);

  // Call the function we're testing
  double ipoLength = 0.0;

  log(L"\ncall calculateInterpolationLength...");
  auto result = KinBlendP2PHelper::calculateInterpolationLength(
    testEnv.m_geometry,
    testEnv.m_kinCmd,
    testCase.m_targetDistance,
    testCase.m_useStartPos,
    ipoLength
  );

  // Check results
  log(L"\ncheck for expected result...");
  LOG_TEST_RESULT(result, L"\nUnexpected result found!", testCase.m_expectedResult);

  // If we expect success and should check exact value
  if (result == JobResult::STS_OK && testCase.m_checkExactValue)
  {
    log(L"\ncheck for expected interpolation length (found %0.8g; expect %0.8g)...", ipoLength, testCase.m_expectedIpoLength);
    LOG_TEST_RESULT_FLT(ipoLength, L"\nUnexpected interpolation length!", testCase.m_expectedIpoLength, motion::core::STD_EPS);
  }

  // For zero or very small geometry lengths, always expect zero result
  if (testCase.m_geoIpoLength < motion::core::ipo::STD_IPO_EPS_WAY)
  {
    LOG_TEST_RESULT(ipoLength, L"\nExpected zero interpolation length for very small geometry length!", 0.0);
  }

  log(L"\ndone!\n");
  return S_OK;
}

TestKinBlendP2PHelper::Testenv::Testenv(TestKinBlendP2PHelper* /*test*/, const TestCase& testCase)
{
  // Configure mock geometry
  m_geometry.setIpoLength(testCase.m_geoIpoLength);
  m_geometry.setResult(testCase.m_geoResult);

  // Configure mock kinematic command
  m_kinCmd.setResult(testCase.m_kinCmdResult);

  // Set position factor to create predictable motion for testing
  m_kinCmd.setPositionFactor(1.0);

  m_kinCmd.setFailCounter(testCase.m_kinCmdFailCnt);
}
