// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "stdafx.h"
#include <cmath>
#include <string>

#include "test_kin_pose_cos_trafo.h"
#include "helper/kin_pose_cos_trafo.h"

#include "mockup_pool.h"
#include "motion/test/result_helper.h"
#include "motion/kinematics/helper/result_helper_kin.h"

REGISTER_TEST(TestKinPoseCosTrafo);
REGISTER_TEST_TO_GROUP(TestKinPoseCosTrafo, CmdTest);
REGISTER_TEST_TO_GROUP(TestKinPoseCosTrafo, AutoTest);

using namespace motion::core;


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test

namespace test
{
  const double SQRT_HALF = std::sqrt(0.5);                                    ///< sin/cos of 45 degrees

  const Eigen::Quaterniond ORI_IDENT {1.0, 0.0, 0.0, 0.0};                    ///< identity orientation
  const Eigen::Quaterniond ORI_ROT_Z_POS90 {SQRT_HALF, 0.0, 0.0, SQRT_HALF};  ///< rotation of +90 degrees around the z axis
  const Eigen::Quaterniond ORI_ROT_Z_NEG90 {SQRT_HALF, 0.0, 0.0, -SQRT_HALF}; ///< rotation of -90 degrees around the z axis
  const Eigen::Quaterniond DERIV_ROT_Z {0.0, 0.0, 0.0, 1.0};                  ///< angular derivative around the z axis (pure quaternion)

  /// @brief Creates a kinPose from position, orientation and the value of the first additional axis
  cmd::KinPose makeKinPose(const Eigen::Vector3d& pos, const Eigen::Quaterniond& ori, double axis0)
  {
    cmd::KinPose kinPose {};
    kinPose.m_pose.m_pos = pos;
    kinPose.m_pose.m_ori = ori;
    kinPose.m_axes[0] = axis0;
    return kinPose;
  }

  const cmd::KinPose FRAME_A_IN_MCS {makeKinPose({1.0, 2.0, 3.0}, ORI_IDENT, 1.0)};           ///< frame of the PCS of command A expressed in the MCS
  const cmd::KinPose FRAME_B_IN_MCS {makeKinPose({0.0, 0.0, 0.0}, ORI_ROT_Z_POS90, 0.5)};     ///< frame of the PCS of command B expressed in the MCS
  const cmd::KinPose FRAME_A_IN_B {makeKinPose({2.0, -1.0, 3.0}, ORI_ROT_Z_NEG90, 0.5)};      ///< frame of COS A in COS B (= inv(FRAME_B_IN_MCS) o FRAME_A_IN_MCS)
  const cmd::KinPose FRAME_B_IN_A {makeKinPose({-1.0, -2.0, -3.0}, ORI_ROT_Z_POS90, -0.5)};   ///< frame of COS B in COS A (= inverse of FRAME_A_IN_B)
}

const std::vector<TestKinPoseCosTrafo::TestCaseInit> TestKinPoseCosTrafo::s_testCasesInit {
  // name                                     initMode                       aInB                     frameAInMcs             frameBInMcs             cmdA?  cmdB?  bwdResultA                                     fwdResultA                                     fwdResultB                                     expected result                                expValid  expected aInB           expected bInA
  {L"1. from given transformation",           InitMode::FROM_TRAFO,          test::FRAME_A_IN_B,      {},                     {},                     true,  true,  job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        true,     test::FRAME_A_IN_B,     test::FRAME_B_IN_A},
  {L"2. from two commands",                   InitMode::FROM_CMDS,           {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   true,  true,  job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        true,     test::FRAME_A_IN_B,     test::FRAME_B_IN_A},
  {L"3. from base trafo and command",         InitMode::FROM_BASE_AND_CMD,   {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   true,  true,  job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        true,     test::FRAME_A_IN_B,     test::FRAME_B_IN_A},
  {L"4. command A is missing",                InitMode::FROM_CMDS,           {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   false, true,  job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::ERR_INVALID_PARAMETER,         false,    {},                     {}},
  {L"5. command B is missing",                InitMode::FROM_CMDS,           {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   true,  false, job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::ERR_INVALID_PARAMETER,         false,    {},                     {}},
  {L"6. command A is missing (base trafo)",   InitMode::FROM_BASE_AND_CMD,   {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   false, true,  job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::ERR_INVALID_PARAMETER,         false,    {},                     {}},
  {L"7. bwd trafo of command A fails",        InitMode::FROM_CMDS,           {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   true,  true,  job::JobResult::ERR_TRAFO_UNREACHABLE,         job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::ERR_TRAFO_UNREACHABLE,         false,    {},                     {}},
  {L"8. fwd trafo of command B fails",        InitMode::FROM_CMDS,           {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   true,  true,  job::JobResult::STS_OK,                        job::JobResult::STS_OK,                        job::JobResult::ERR_TRAFO_UNREACHABLE,         job::JobResult::ERR_TRAFO_UNREACHABLE,         false,    {},                     {}},
  {L"9. fwd trafo of the base COS fails",     InitMode::FROM_BASE_AND_CMD,   {},                      test::FRAME_A_IN_MCS,   test::FRAME_B_IN_MCS,   true,  true,  job::JobResult::STS_OK,                        job::JobResult::ERR_TRAFO_UNREACHABLE,         job::JobResult::STS_OK,                        job::JobResult::ERR_TRAFO_UNREACHABLE,         false,    {},                     {}},
};

const std::vector<TestKinPoseCosTrafo::TestCaseTransform> TestKinPoseCosTrafo::s_testCasesTransform {
  // name                            kinPose in COS A                                                       kinPose in COS B                                                                 kinPose derivative in COS A                                                       kinPose derivative in COS B
  {L"1. origin of COS A",            test::makeKinPose({0.0, 0.0, 0.0}, test::ORI_IDENT, 0.0),              test::makeKinPose({2.0, -1.0, 3.0}, test::ORI_ROT_Z_NEG90, 0.5),                 test::makeKinPose({1.0, 0.0, 0.0}, test::DERIV_ROT_Z, 3.0),                        test::makeKinPose({0.0, -1.0, 0.0}, test::DERIV_ROT_Z, 3.0)},
  {L"2. position on the x axis",     test::makeKinPose({1.0, 0.0, 0.0}, test::ORI_IDENT, 2.0),              test::makeKinPose({2.0, -2.0, 3.0}, test::ORI_ROT_Z_NEG90, 2.5),                 test::makeKinPose({0.0, 1.0, 0.0}, test::DERIV_ROT_Z, 7.0),                        test::makeKinPose({1.0, 0.0, 0.0}, test::DERIV_ROT_Z, 7.0)},
  {L"3. rotated kinPose",            test::makeKinPose({0.0, 2.0, -1.0}, test::ORI_ROT_Z_POS90, -1.0),      test::makeKinPose({4.0, -1.0, 2.0}, test::ORI_IDENT, -0.5),                      test::makeKinPose({0.0, 0.0, 1.0}, test::DERIV_ROT_Z, 0.0),                        test::makeKinPose({0.0, 0.0, 1.0}, test::DERIV_ROT_Z, 0.0)},
};


HRESULT TestKinPoseCosTrafo::doTest()
{
  HRESULT res = S_OK;

  // the class under test is always used via its interface
  job::KinPoseCosTrafo kinPoseCosTrafo {};
  job::IKinPoseCosTrafo& trafo = kinPoseCosTrafo;

  res |= runTestCreatable(trafo);

  log(L"\nRun test cases for the initialization");
  for (const auto& testCase : s_testCasesInit)
  {
    res |= runTestCaseInit(trafo, testCase);
  }

  log(L"\nRun test cases for the transformations of the uninitialized class (identity behavior)");
  trafo.reset();
  for (const auto& testCase : s_testCasesTransform)
  {
    res |= runTestCaseTransform(trafo, testCase, true);
  }

  log(L"\nRun test cases for the transformations between COS A and COS B");
  trafo.initFromTrafo(test::FRAME_A_IN_B);
  for (const auto& testCase : s_testCasesTransform)
  {
    res |= runTestCaseTransform(trafo, testCase, false);
  }

  return res;
}

HRESULT TestKinPoseCosTrafo::runTestCreatable(job::IKinPoseCosTrafo& trafo)
{
  log(L"\nRun test case for the IAmCreatable interface...");

  auto errCnt = getNumErrors();

  LOG_TEST_RESULT_STRING(std::string(trafo.getID()), L"\nUnexpected ID of the KinPoseCosTrafo!", std::string(job::KIN_POSE_COS_TRAFO_ID));

  IAmCreatable* newInstance = trafo.createNew();
  LOG_TEST_RESULT(newInstance != nullptr, L"\nNo new instance created!", true);
  delete newInstance;

  if (errCnt != getNumErrors())
  {
    return E_FAIL;
  }
  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestKinPoseCosTrafo::runTestCaseInit(job::IKinPoseCosTrafo& trafo, const TestCaseInit& testCase)
{
  log(L"\nRun test case %ls...", testCase.m_name);

  MockTrafoCmd cmdA {};
  MockTrafoCmd cmdB {};
  cmdA.m_frameInMcs = testCase.m_frameAInMcs;
  cmdA.m_bwdResult = testCase.m_bwdResultA;
  cmdA.m_fwdResult = testCase.m_fwdResultA;
  cmdB.m_frameInMcs = testCase.m_frameBInMcs;
  cmdB.m_fwdResult = testCase.m_fwdResultB;

  cmd::ICmd* iCmdA = testCase.m_cmdAAvailable ? cmdA.toICmd() : nullptr;
  cmd::ICmd* iCmdB = testCase.m_cmdBAvailable ? cmdB.toICmd() : nullptr;

  // make sure that a previous test case does not influence this one
  trafo.reset();

  auto errCnt = getNumErrors();

  job::JobResult res = job::JobResult::STS_OK;
  switch (testCase.m_initMode)
  {
    case InitMode::FROM_TRAFO:
      trafo.initFromTrafo(testCase.m_aInB);
      break;
    case InitMode::FROM_CMDS:
      res = trafo.initFromCmds(iCmdA, iCmdB);
      break;
    case InitMode::FROM_BASE_AND_CMD:
      res = trafo.initFromBaseTrafoAndCmd(testCase.m_frameBInMcs, cmd::CoordSys::MCS, iCmdA);
      break;
  }

  LOG_TEST_RESULT(res, L"\nUnexpected result of the initialization!", testCase.m_expectedResult);
  LOG_TEST_RESULT(trafo.isValid(), L"\nUnexpected state of the transformation after the initialization!", testCase.m_expectedValid);

  if (testCase.m_expectedValid)
  {
    LOG_TEST_RESULT_KINPOSE(trafo.getTrafoAInB(), std::wstring(L"\nUnexpected frame of COS A in COS B!"), testCase.m_expectedAInB, STD_EPS);
    LOG_TEST_RESULT_KINPOSE(trafo.getTrafoBInA(), std::wstring(L"\nUnexpected frame of COS B in COS A!"), testCase.m_expectedBInA, STD_EPS);
  }

  if (errCnt != getNumErrors())
  {
    return E_FAIL;
  }
  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestKinPoseCosTrafo::runTestCaseTransform(job::IKinPoseCosTrafo& trafo, const TestCaseTransform& testCase, bool expectIdentity)
{
  log(L"\nRun test case %ls...", testCase.m_name);

  // for the uninitialized class all transformations have to return their input unchanged
  const cmd::KinPose expectedKinPoseInB = expectIdentity ? testCase.m_kinPoseInA : testCase.m_kinPoseInB;
  const cmd::KinPose expectedKinPoseInA = expectIdentity ? testCase.m_kinPoseInB : testCase.m_kinPoseInA;
  const cmd::KinPose expectedDerivInB = expectIdentity ? testCase.m_kinPoseDerivInA : testCase.m_kinPoseDerivInB;
  const cmd::KinPose expectedDerivInA = expectIdentity ? testCase.m_kinPoseDerivInB : testCase.m_kinPoseDerivInA;

  auto errCnt = getNumErrors();

  // kinPose
  LOG_TEST_RESULT_KINPOSE(trafo.transformKinPoseAToB(testCase.m_kinPoseInA), std::wstring(L"\nUnexpected kinPose in COS B!"), expectedKinPoseInB, STD_EPS);
  LOG_TEST_RESULT_KINPOSE(trafo.transformKinPoseBToA(testCase.m_kinPoseInB), std::wstring(L"\nUnexpected kinPose in COS A!"), expectedKinPoseInA, STD_EPS);

  // kinPose derivative (only the rotational part of the frame is applied, the additional axes stay unchanged)
  LOG_TEST_RESULT_KINPOSE_DERIV(trafo.transformKinPoseDerivAToB(testCase.m_kinPoseDerivInA), std::wstring(L"\nUnexpected kinPose derivative in COS B!"), expectedDerivInB, STD_EPS);
  LOG_TEST_RESULT_KINPOSE_DERIV(trafo.transformKinPoseDerivBToA(testCase.m_kinPoseDerivInB), std::wstring(L"\nUnexpected kinPose derivative in COS A!"), expectedDerivInA, STD_EPS);

  // kinPose together with its derivatives (the third derivative is not available and must stay unavailable)
  cmd::KinPoseAndDerivs kinPoseAndDerivsInA {};
  kinPoseAndDerivsInA.m_kinPose = testCase.m_kinPoseInA;
  kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD1 = testCase.m_kinPoseDerivInA;
  kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD2 = testCase.m_kinPoseDerivInA;

  const cmd::KinPoseAndDerivs kinPoseAndDerivsInB = trafo.transformKinPoseAndDerivsAToB(kinPoseAndDerivsInA);
  LOG_TEST_RESULT_KINPOSE(kinPoseAndDerivsInB.m_kinPose, std::wstring(L"\nUnexpected kinPose in COS B!"), expectedKinPoseInB, STD_EPS);
  LOG_TEST_RESULT(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD1.has_value(), L"\nThe first derivative is missing!", true);
  LOG_TEST_RESULT(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD2.has_value(), L"\nThe second derivative is missing!", true);
  LOG_TEST_RESULT(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD3.has_value(), L"\nThe third derivative must not be available!", false);
  if (kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD1.has_value() && kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD2.has_value())
  {
    LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD1.value(), std::wstring(L"\nUnexpected first derivative in COS B!"), expectedDerivInB, STD_EPS);
    LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD2.value(), std::wstring(L"\nUnexpected second derivative in COS B!"), expectedDerivInB, STD_EPS);
  }

  // transform back and compare with the original values
  const cmd::KinPoseAndDerivs kinPoseAndDerivsBack = trafo.transformKinPoseAndDerivsBToA(kinPoseAndDerivsInB);
  LOG_TEST_RESULT_KINPOSE(kinPoseAndDerivsBack.m_kinPose, std::wstring(L"\nUnexpected kinPose after the transformation back into COS A!"), testCase.m_kinPoseInA, STD_EPS);
  if (kinPoseAndDerivsBack.m_kinPoseDerivs.m_kinPoseD1.has_value())
  {
    LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseAndDerivsBack.m_kinPoseDerivs.m_kinPoseD1.value(), std::wstring(L"\nUnexpected first derivative after the transformation back into COS A!"), testCase.m_kinPoseDerivInA, STD_EPS);
  }

  if (errCnt != getNumErrors())
  {
    return E_FAIL;
  }
  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}
