#include "stdafx.h"
#include "geometry/wcs_coord_sys.h"
#include <thread>
#include <functional>

#include "test_wcs_coord_sys.h"

#include "motion/test/result_helper.h"
#include "motion/kinematics/interface/euler_angle.h"
#include "mockup_pool.h"

REGISTER_TEST(TestWCSCoordSys);
REGISTER_TEST_TO_GROUP(TestWCSCoordSys, AutoTest);
REGISTER_TEST_TO_GROUP(TestWCSCoordSys, NoDepTest);
REGISTER_TEST_TO_GROUP(TestWCSCoordSys, CmdOptTest);

using namespace motion::core::job;

const std::vector<TestWCSCoordSys::TestCaseCheckCap> TestWCSCoordSys::s_testCasesCheckCap {
  {L"Test case 1.1: MCS 3D, WCS 3D (valid)", {motion::core::cmd::PosCap::POS_3D, motion::core::cmd::OriCap::ORI_3D}, {motion::core::cmd::PosCap::POS_3D, motion::core::cmd::OriCap::ORI_3D}, false},
  {L"Test case 1.2: MCS POS_XY, WCS POS_XY (valid)", {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::NO_ORI}, false},
  {L"Test case 1.3: MCS POS_XY, WCS POS_ZX (valid)", {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_ZX, motion::core::cmd::OriCap::NO_ORI}, false},
  {L"Test case 1.4: MCS POS_XY, WCS POS_3D (invalid position capability)", {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_3D, motion::core::cmd::OriCap::NO_ORI}, true},
  {L"Test case 1.5: MCS POS_X, WCS POS_X (valid)", {motion::core::cmd::PosCap::POS_X, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_X, motion::core::cmd::OriCap::NO_ORI}, false},
  {L"Test case 1.6: MCS POS_X, WCS POS_Y (valid)", {motion::core::cmd::PosCap::POS_X, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_Y, motion::core::cmd::OriCap::NO_ORI}, false},
  {L"Test case 1.7: MCS POS_X, WCS POS_XY (invalid position capability)", {motion::core::cmd::PosCap::POS_X, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::NO_ORI}, true},
  {L"Test case 1.8: MCS NO_POS, WCS NO_POS (valid)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI}, false},
  {L"Test case 1.9: MCS NO_POS, WCS POS_3D (invalid position capability)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_3D, motion::core::cmd::OriCap::NO_ORI}, true},
  {L"Test case 1.10: MCS 3D, WCS 2D (valid)", {motion::core::cmd::PosCap::POS_3D, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::NO_ORI}, false},

  {L"Test case 2.1: MCS ORI_1D_X, WCS ORI_1D_X (valid)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_1D_X}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_1D_X}, false},
  {L"Test case 2.2: MCS ORI_3D, WCS ORI_1D_X (valid)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_3D}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_1D_X}, false},
  {L"Test case 2.3: MCS ORI_2D, WCS ORI_1D_X (valid)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_2D}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_1D_X}, false},
  {L"Test case 2.4: MCS ORI_1A_X, WCS ORI_1D_X (valid)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_1A_X}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_1D_X}, false},
  {L"Test case 2.5: MCS ORI_1D_X, WCS ORI_3D (invalid orientation capability)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_1D_X}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_3D}, true},
  {L"Test case 2.6: MCS NO_ORI, WCS NO_ORI (valid)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI}, false},
  {L"Test case 2.7: MCS NO_ORI, WCS ORI_3D (invalid orientation capability)", {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI}, {motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::ORI_3D}, true},

  {L"Test case 3.1: Mixed valid capabilities (2D pos, 1D_A_Z ori)", {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::ORI_1A_Z}, {motion::core::cmd::PosCap::POS_XY, motion::core::cmd::OriCap::ORI_1A_Z}, false},
  {L"Test case 3.2: Mixed invalid capabilities (1D pos, 2D ori mismatch)", {motion::core::cmd::PosCap::POS_X, motion::core::cmd::OriCap::ORI_1D_Y}, {motion::core::cmd::PosCap::POS_X, motion::core::cmd::OriCap::ORI_3D}, true},
};

HRESULT TestWCSCoordSys::doTest()
{
  log(L"\n------- Test BeltSyncCoordSys ---------\n");
  HRESULT res = S_OK;

  res |= testBwdTrafoWCS();
  res |= testFwdTrafoWCS();
  res |= testCheckWCSCapability();
  return res;
}


HRESULT TestWCSCoordSys::testBwdTrafoWCS()
{
  log(L"\n------- Test WCS backward trafo ---------\n");

  WcsCoordSys wcsCoordSys;
  // initWcsCoordSys transformation
  motion::core::cmd::KinPose kinPose {};
  kinPose.m_pose.m_pos = {0.05, 0.04, 0.03};

  motion::core::orientation::EulerAngles eulerAngles;
  motion::core::orientation::Orientation orientation;
  eulerAngles.initFromEulerAngles(motion::core::orientation::EulerConvention::ZYZ_intrinsic, 0.0, 00, 0.0);
  orientation = eulerAngles.toOrientation();
  kinPose.m_pose.m_ori = orientation.getQuaternion();

  wcsCoordSys.initWCS(kinPose.m_pose.m_pos, kinPose.m_pose.m_ori);

  // create capabilities
  motion::core::cmd::KinCapabilitiesT capabilities{};
  capabilities.m_posCap = motion::core::cmd::PosCap::POS_3D;
  capabilities.m_oriCap = motion::core::cmd::OriCap::ORI_3D;

  // create in and out pose
  motion::core::cmd::KinPose inPose{{{0.01, 0.02, 0.03}, {1, 0, 0, 0}}, {}};      // input pose
  motion::core::cmd::KinPose expOutPose{{{-0.04, -0.02, 0.0}, {1, 0, 0, 0}}, {}};   // expected output pose
  motion::core::cmd::KinPose outPose{{{0, 0, 0}, {1, 0, 0, 0}}, {}};        // output pose

  // do backward transformation and check result.
  log(L"\nCalculate backward trafo..");
  if (wcsCoordSys.bwdTrafoWCS(inPose, outPose, capabilities) != motion::core::job::JobResult::STS_OK)
  {
    return E_FAIL;
  }
  log(L"\nCompare expOutPose and backward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(outPose, expOutPose, 1E-9), L"Wrong result of backward trafo!", S_OK);
  
  // do forward calculation with output of backward calculation and check result
  // should be identical with original input
  log(L"\nCalculate forward trafo with the output of the backward trafo..");
  if ( wcsCoordSys.fwdTrafoWCS(outPose, outPose, capabilities) != motion::core::job::JobResult::STS_OK)
  {
    return E_FAIL;
  }
  log(L"\nCompare inpPose and forward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(outPose, inPose, 1E-9), L"Wrong result of forward trafo!", S_OK);

  return S_OK;
}

HRESULT TestWCSCoordSys::testFwdTrafoWCS()
{
  log(L"\n------- Test WCS forward trafo ---------\n");

  WcsCoordSys wcsCoordSys;

  //init wcsCoordSys (trafo class)
  motion::core::cmd::KinPose kinPose{};
  kinPose.m_pose.m_pos = { 0.05, 0.04, 0.03 };

  motion::core::orientation::EulerAngles eulerAngles;
  motion::core::orientation::Orientation orientation;
  eulerAngles.initFromEulerAngles ( motion::core::orientation::EulerConvention::ZYZ_intrinsic, 0.0, 00, 0.0 );
  orientation = eulerAngles.toOrientation ();
  kinPose.m_pose.m_ori = orientation.getQuaternion ();

  wcsCoordSys.initWCS ( kinPose.m_pose.m_pos, kinPose.m_pose.m_ori);

  //create capabilities
  motion::core::cmd::KinCapabilitiesT capabilities{};
  capabilities.m_posCap = motion::core::cmd::PosCap::POS_3D;
  capabilities.m_oriCap = motion::core::cmd::OriCap::ORI_3D;

  // create in and out pose
  motion::core::cmd::KinPose inPose{ {{0.01, 0.02, 0.03}, {1, 0, 0, 0}}, {} };      // input pose
  motion::core::cmd::KinPose expOutPose{ {{0.06, 0.06, 0.06}, {1, 0, 0, 0}}, {} };   // expected output pose
  motion::core::cmd::KinPose outPose{ {{0, 0, 0}, {1, 0, 0, 0}}, {} };        // output pose

  // do backward transformation and check result.
  log(L"\nCalculate backward trafo..");
  if ( wcsCoordSys.fwdTrafoWCS(inPose, outPose, capabilities) != motion::core::job::JobResult::STS_OK)
  {
    return E_FAIL;
  }
  log(L"\nCompare expOutPose and backward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(outPose, expOutPose, 1E-9), L"Wrong result of backward trafo!", S_OK);

  // do forward calculation with output of backward calculation and check result
  // should be identical with original input
  log(L"\nCalculate forward trafo with the output of the backward trafo..");
  if ( wcsCoordSys.bwdTrafoWCS(outPose, outPose, capabilities) != motion::core::job::JobResult::STS_OK)
  {
    return E_FAIL;
  }
  log(L"\nCompare inpPose and forward trafo pos..");
  RETURN_TEST_RESULT(compareKinPoses(outPose, inPose, 1E-9), L"Wrong result of forward trafo!", S_OK);

  return S_OK;
}

HRESULT TestWCSCoordSys::testCheckWCSCapability()
{
  log(L"\n------- Test checkWCSCapability ---------\n");

  WcsCoordSys wcsCoordSys;
 
  for (const auto& testCase : s_testCasesCheckCap)
  {
    log(L"%s\n", testCase.m_name);
    RETURN_TEST_FAILED((wcsCoordSys.checkWCSCapability(testCase.m_capMCS, testCase.m_capWCS) == testCase.m_expRes), L"\nUnexpected result at testcase.");
  }

  return S_OK;
}

HRESULT TestWCSCoordSys::compareKinPoses ( const motion::core::cmd::KinPose& kinPose1, const motion::core::cmd::KinPose& kinPose2, double eps )
{
  HRESULT res = S_OK;
  for ( std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; i++ )
  {
    double delta = fabs ( kinPose1.m_axes[ i ] - kinPose2.m_axes[ i ] );
    if ( delta > eps )
    {
      error ( L"Not expected value for m_axes at index %d. calcPos=%f expPos=%f", i, kinPose1.m_axes[ i ], kinPose2.m_axes[ i ] );
      res = E_FAIL;
      break;
    }
  }

  for ( std::uint32_t i = 0; i < motion::core::MAX_POS_CRDS; i++ )
  {
    double delta = fabs ( kinPose1.m_pose.m_pos[ i ] - kinPose2.m_pose.m_pos[ i ] );
    if ( delta > eps )
    {
      error ( L"Not expected value for m_pos at index %d. calcPos=%f expPos=%f", i, kinPose1.m_pose.m_pos[ i ], kinPose2.m_pose.m_pos[ i ] );
      res = E_FAIL;
      break;
    }
  }
  return res;
}
