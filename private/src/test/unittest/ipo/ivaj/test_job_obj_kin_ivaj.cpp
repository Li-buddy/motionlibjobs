// ---------------------------------------------------------------------------
//
/// @file       test_job_obj_kin_ivaj.cpp
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2021
//
// ---------------------------------------------------------------------------
//
/// This header file is part of the motion library and implements the tests for 
/// the job object for the ipo IVAJ.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <string.h>
#define _USE_MATH_DEFINES
#include <cmath>
#include <cfenv>

#include "ipo/ivaj/job_obj_kin_ivaj.h"
#include "motion/base/defines/motionsystem_defs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/obj_register.h"
#include "motion/base/interface/i_obj_factory.h"
#include "test_job_obj_kin_ivaj.h"
#include "motion/base/defines/constants.h"

#include "mockup_pool.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

#include "motion/base/utility/fpu_helper.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/core/mockup/mock_cem_data.h"

REGISTER_TEST(TestJobObjKinIVAJ);
REGISTER_TEST_TO_GROUP(TestJobObjKinIVAJ, IpoIVAJ);
REGISTER_TEST_TO_GROUP(TestJobObjKinIVAJ, AutoTest);



using namespace motion::core::job;
using namespace motion::core::cmd;


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test

constexpr double EPS_TEST = 1E-6;

const std::function<bool(double way, double& posX, double& posY)> LINE_30_DEGREES {
  [](double way, double& posX, double& posY) -> bool
  {
    posX = way * 0.5 * sqrt(3.0);
    posY = way * 0.5;
    return true;
  }
};

const std::function<bool(double way, double& posX, double& posY)> CIRCLE_RAD_1 {
  [](double way, double& posX, double& posY) -> bool
  {
    const double RADIUS = 1.0;
    posX = cos(way / RADIUS) * RADIUS;
    posY = sin(way / RADIUS) * RADIUS;
    return true;
  }
};

const std::function<bool(double way, double& posX, double& posY)> ERROR_FCT {
  [](double way, double& posX, double& posY) -> bool
  {
    return (way < 0.5) ? LINE_30_DEGREES(way, posX, posY) : false;
  }
};


std::vector<TestJobObjKinIVAJ::TestCases> TestJobObjKinIVAJ::s_testCases {
  // name                                    dist   velStart  accStart  override cmdTransLimitVel  requStartVel  commanded path limits        exp path limits             path function        AxsCfgModeEnum              doPlot
  {L"1.1 Line, path limited",                0.8,     0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF,     false, },
  {L"1.2 Line, Y axis limited",              0.8,     0.0,       0.0,     1.0,      -1.0,          -1.0,         {0.6, 1.2, 1.5, 3.5, 4.0},   {0.5, 1.0, 1.2, 3.0, 3.4},  LINE_30_DEGREES,    AxsCfgModeEnum::CONF_RED_EQUAL,  false, },
  {L"2.1 quart Circle, path limited",        1.57,    0.0,       0.0,     1.0,      -1.0,          -1.0,         {0.15, 0.4, 0.5, 0.8, 1.4},  {0.15, 0.4, 0.5, 0.8, 1.4}, CIRCLE_RAD_1,       AxsCfgModeEnum::RED_AXS_EQUAL,   false, },
  {L"2.1 quart Circle, Y limited",           1.57,    0.0,       0.0,     1.0,      -1.0,          -1.0,         {0.6, 1.2, 1.5, 3.5, 4.0},   {0.1, 0.2, 0.25, 0.5, 0.75},CIRCLE_RAD_1,       AxsCfgModeEnum::RED_AXS_NO_EQUAL,false, },
  {L"3.1 full Circle, path limited",         6.28,    0.0,       0.0,     1.0,       0.1,          -1.0,         {0.25, 0.4, 0.5, 1.2, 1.4},  {0.25, 0.4, 0.5, 1.2, 1.4}, CIRCLE_RAD_1,       AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"3.2 full Circle, Y limited",            6.28,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.6, 1.2, 1.5, 3.5, 4.0},   {0.25, 0.5, 0.6, 1.5, 1.7}, CIRCLE_RAD_1,       AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"4.1 non buffered Line",                 0.8,     0.33,      1.3,     1.0,      -1.0,          0.4,          {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"4.2 non buffered Line + contMotion",    0.8,     0.33,      1.3,     1.0,       0.5,          0.4,          {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"4.3 non buffered Line + cM + slower",   0.8,     0.33,      1.3,     1.0,       0.5,          0.2,          {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.1 Line, very short; 0.1nm",           1E-10,   0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.2 Line, very short; 0.5nm",           5E-10,   0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.3 Line, very short; 1nm",             1E-9,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.4 Line, very short; 5nm",             5E-9,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.5 Line, very short; 10nm",            1E-8,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.6 Line, very short; 50nm",            5E-8,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.7 Line, very short; 100nm",           1E-7,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.8 Line, very short; 500nm",           5E-7,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.9 Line, very short; 1um",             1E-6,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.10 Line, very short; 5um",            5E-6,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.11 Line, very short; 10um",           1E-5,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
  {L"5.12 Line, very short; 50um",           5E-5,    0.0,       0.0,     1.0,       1.0,          -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,    AxsCfgModeEnum::NO_RED_CONF, false, },
};

std::vector<TestJobObjKinIVAJ::TestCasesLimWithOri> TestJobObjKinIVAJ::s_testCasesOriLim {
  // name                                                             dist  velStart  accStart  override cmdTransLimitVel  requStartVel  commanded path limits        expected path limits        path function        AxsCfgModeEnum               doPlot
  {L"10.0 check dyn. limit without orientation length factor",        0.8,  1.0,      0.0,      1.0,     1.0,              {},           {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,     AxsCfgModeEnum::NO_RED_CONF, {/*not implemented*/},
                                                                      // oriLenFactor  //rot2LinConvFactor  //maxOriVel  //expMaxVel
                                                                      0.0,             0.0,                 0.0,         0.4 },

  // name                                                             dist  velStart  accStart  override cmdTransLimitVel  requStartVel  commanded path limits        expected path limits        path function       AxsCfgModeEnum               doPlot
  {L"10.1 check dyn lim with a big maximum orientation velocity",     0.8,  1.0,      0.0,      1.0,     1.0,              {},           {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,   AxsCfgModeEnum::NO_RED_CONF, {/*not implemented*/},
                                                                      // oriLenfactor  //rot2LinConvFactor  //maxOriVel  //expMaxVel      
                                                                      0.5,             0.2,                 5.0,         0.4 },           
                                                                      
  // name                                                             dist  velStart  accStart  override cmdTransLimitVel  requStartVel  commanded path limits        expected path limits        path function        AxsCfgModeEnum               doPlot
  {L"10.2 check dyn lim with a low maximum orientation velocity",     0.8,  1.0,      0.0,      1.0,     1.0,              {},           {0.4, 0.5, 0.6, 1.2, 1.4},   {0.4, 0.5, 0.6, 1.2, 1.4},  LINE_30_DEGREES,     AxsCfgModeEnum::NO_RED_CONF, {/*not implemented*/},
                                                                      // oriLenfactor  //rot2LinConvFactor  //maxOriVel  //expMaxVel
                                                                      0.2,             0.6,                 0.1,         0.3 },
  };


const std::vector<TestJobObjKinIVAJ::TestCasesDriveSLS> TestJobObjKinIVAJ::s_testCasesDriveSLS {
  //name                                                        velSLS  opModeSLS                                                       velCmdMax   velActCmdExp
  {L"1. Lower SLS velocity set but SOM_NORMAL_MODE",            0.2,    ::motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE,           1.0,        1.0},
  {L"2. Lower SLS velocity set and SOM_SAFE_LIMITED_SPEED",     0.2,    ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,    1.0,        0.2},
  {L"3. Higher SLS velocity set and SOM_SAFE_LIMITED_SPEED",    3.0,    ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,    1.0,        1.0},
  {L"4. SLS velocity set and SOM_SAFE_HOLD",                    2.0,    ::motion::core::DriveSafetyOperationMode::SOM_SAFE_HOLD,             1.0,        0.0},
};


const std::vector<TestJobObjKinIVAJ::TestCaseSuppressRawIpo> TestJobObjKinIVAJ::s_testCasesSuppressRawIpo = {
  // name, setSuppressFlag, suppressFlagValue, targDist, pathLimits, expPathLimits, expZoneCount, checkZoneSpan, checkAxisLimitsIgnored, axsCfgMode
  {
    L"WITHOUT suppressRawIpo flag (normal multi-zone)",
    false,  // don't set flag
    false,
    0.8,
  {0.6, 1.2, 1.5, 3.5, 4.0},  // commanded limits (higher than axis)
  {0.25, 0.5, 0.6, 1.5, 1.7},  // expected limits (limited by axes)
  4,      // expect multiple zones (at least 2)
  false,  // don't check zone span for multi-zone
  false,  // axis limits ARE used
  AxsCfgModeEnum::CONF_RED_EQUAL
  },
  {
    L"WITH suppressRawIpo flag = true (single zone, kin/cmd limits only)",
    true,   // set flag
    true,   // flag value = true
    0.8,
  {0.6, 1.2, 1.5, 3.5, 4.0},  // commanded limits
  {0.6, 1.2, 1.5, 3.5, 4.0},  // expected limits (NOT limited by axes)
  1,      // expect exactly 1 zone
  true,   // check that zone spans entire distance
  true,   // axis limits are ignored
  AxsCfgModeEnum::CONF_RED_EQUAL
  },
  {
    L"WITH suppressRawIpo flag = false (behaves like no flag)",
    true,   // set flag
    false,  // flag value = false
    0.8,
  {0.6, 1.2, 1.5, 3.5, 4.0},  // commanded limits
  {0.25, 0.5, 0.6, 1.5, 1.7},  // expected limits (limited by axes)
  4,      // expect multiple zones
  false,  // don't check zone span
  false,  // axis limits ARE used
  AxsCfgModeEnum::CONF_RED_EQUAL
  },
  {
    L"WITH suppressRawIpo and very short distance (noMotion case)",
    true,   // set flag
    true,
    1E-10,  // very short distance
  {0.6, 1.2, 1.5, 3.5, 4.0},
  {0.6, 1.2, 1.5, 3.5, 4.0},
  0,      // no zones in noMotion case
  false,  // don't check zone span
  false,  // not applicable for noMotion
  AxsCfgModeEnum::NO_RED_CONF
  },
  {
    L"WITH suppressRawIpo flag = true and an active accRadial limit",
    true,   // set flag
    true,   // flag value = true
    0.8,
  {0.6, 1.2, 1.5, 3.5, 4.0},  // commanded limits
  {0.6, 1.2, 1.5, 3.5, 4.0},  // expected limits (NOT limited by axes; the mocked geometry has no curvature)
  1,      // expect exactly 1 zone (constant curvature of the mocked geometry)
  true,   // check that zone spans entire distance
  true,   // axis limits are ignored
  AxsCfgModeEnum::CONF_RED_EQUAL,
  2.0     // radial acceleration limit -> the raw ipo runs, but without the axis (ACS) part
  }
};

HRESULT TestJobObjKinIVAJ::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;

  log(L"\n\n----------------------------------------------------------------");
  log(L"\n  Test the job object for ipo IVAJ");
  log(L"\n----------------------------------------------------------------");

  HRESULT res = S_OK;

  res |= testFails();
  res |= testMisc();
  res |= testPrepareAbsAndExecuteAbs();
  res |= testPrepareLookAhead();
  res |= testExtendedFeedGroup();

  for (const auto& test : s_testCases)
  {
    res |= doSingleTest(test);
  }

  for (const auto& test : s_testCasesOriLim)
  {
    res |= doSingleDynLimTestWithOri(test);
  }

  res |= testSuppressRawIpo();
  res |= testSLS();
  res |= testSingleBlock();
  res |= testFeedrateScalingFactor();
  res |= testNoMotion();
  res |= testBeltSyncWaitForStartBlending();

  log(L"\n");
  return res;
}

HRESULT TestJobObjKinIVAJ::TestEnv::init(const TestCases& test, xTST_Test* base)
{
  m_kinObj.getData()->setIpoVel(test.m_velStart);
  m_kinObj.getData()->setIpoAcc(test.m_accStart);
  m_axs1Cfg.setLim({-2, 2, 0.5, 0.6, 1, 1.2, 3, 3.4});
  m_axs2Cfg.setLimVelPos(m_axs1Cfg.getLimVelPos() * 0.5);
  m_axs2Cfg.setLimVelNeg(m_axs1Cfg.getLimVelNeg() * 0.5);
  m_axs2Cfg.setLimAcc(m_axs1Cfg.getLimAcc() * 0.5);
  m_axs2Cfg.setLimDec(m_axs1Cfg.getLimDec() * 0.5);
  m_axs2Cfg.setLimJerkAcc(m_axs1Cfg.getLimJerkAcc() * 0.5);
  m_axs2Cfg.setLimJerkDec(m_axs1Cfg.getLimJerkDec() * 0.5);
  m_axs3Cfg.setLim({ -1, 1, 0.2, 0.2, 0.4, 0.5, 1, 1.5 });        // for reduced axes config
  m_axs4Cfg.setLimVelPos(m_axs3Cfg.getLimVelPos() * 0.5);         // for reduced axes config
  m_axs4Cfg.setLimVelNeg(m_axs3Cfg.getLimVelNeg() * 0.5);
  m_axs4Cfg.setLimAcc(m_axs3Cfg.getLimAcc() * 0.5);
  m_axs4Cfg.setLimDec(m_axs3Cfg.getLimDec() * 0.5);
  m_axs4Cfg.setLimJerkAcc(m_axs3Cfg.getLimJerkAcc() * 0.5);
  m_axs4Cfg.setLimJerkDec(m_axs3Cfg.getLimJerkDec() * 0.5);
  m_cmd.setFrame(&m_frame);
  m_cmd.init(test.m_path, m_geoPos.getRef());

  m_pathGeo.setMockIpoLength(test.m_targDist, PathReference::PATH_START);

  m_iPathGeoPtr.set(&m_pathGeo);

  m_dynLim.set(test.m_pathLimits);
  m_objPtr.set(&m_kinObj);
  m_kinData.set(m_kinObj.getData());
  m_kinCfg.set(m_kinObj.getKinCfg());
  m_kinObj.getData()->getVelOverrideData().setOverrideValueUser(test.m_override);
  m_cmdTransLim.set({-1.0, test.m_cmdTransLimit});
  m_reqStartVel.set(test.m_reqVelStart);
  m_kinAxsCfg.set({&m_axs1Cfg, &m_axs2Cfg});
  switch (test.m_axsCfgMode)
  {      
    case AxsCfgModeEnum::RED_AXS_EQUAL:
      m_kinAxsRedCfg.set({ &m_axs3Cfg, &m_axs3Cfg });
      break;
    case AxsCfgModeEnum::RED_AXS_NO_EQUAL:
      m_kinAxsRedCfg.set({ &m_axs3Cfg, &m_axs4Cfg });
      break;
    default:
      m_kinAxsRedCfg.set({ &m_axs1Cfg, &m_axs2Cfg });
      break;
  }
  m_cmdPtr.set(&m_cmd);
  RETURN_TEST_RESULT_BASE(base, motion::core::IGeometryReadPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &m_iPathGeoPtr), L"\nCan't register output for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::cmd::DynamicLimits::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &m_dynLim), L"\nCan't register output for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::IObjPtr::registerPublish(&m_jdh, &SectionNameList::g_objData, "TestJobObjKinIVAJ", &m_objPtr), L"\nCan't register output for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::ObjKinData::registerPublish(&m_jdh, &SectionNameList::g_objData, "TestJobObjKinIVAJ", &m_kinData), L"\nCan't register output for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::ObjKinCfg::registerPublish(&m_jdh, &SectionNameList::g_objData, "TestJobObjKinIVAJ", &m_kinCfg), L"\nCan't register output for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::KinAxsCfg::registerPublish(&m_jdh, &SectionNameList::g_initPrep, "TestJobObjKinIVAJ", &m_kinAxsCfg), L"\nCan't register output for test!", JobResult::STS_OK);
  if (test.m_axsCfgMode != AxsCfgModeEnum::NO_RED_CONF)
  {
    RETURN_TEST_RESULT_BASE(base, motion::core::KinAxsCfg::registerPublish(&m_jdh, &SectionNameList::g_modPrep, "TestJobObjKinIVAJ", &m_kinAxsRedCfg), L"\nCan't register output for test!", JobResult::STS_OK);
  }
  RETURN_TEST_RESULT_BASE(base, motion::core::ICmdPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &m_cmdPtr), L"\nCan't register output for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::KinematicsPos::registerPublish(&m_jdh, &SectionNameList::g_geometryPathACS, "TestJobObjKinIVAJ", &m_geoPos), L"\nCan't register output for test!", JobResult::STS_OK);

  if (m_cmdTransLim.get().m_velLimitEnd >= 0.0)
  {
    RETURN_TEST_RESULT_BASE(base, motion::core::CmdTransitionLimit::registerPublish(&m_jdh, &SectionNameList::g_prepDynLimits, "JobObjIpoKin::rawIpoJob()", &m_cmdTransLim), L"\nCan't register output for test!", JobResult::STS_OK);
  }

  if (m_reqStartVel.get() >= 0.0)
  {
    RETURN_TEST_RESULT_BASE(base, motion::core::RequestedPathVelStart::registerPublish(&m_jdh, &SectionNameList::g_prepDynLimits, "JobObjIpoKin::rawIpoJob()", &m_reqStartVel), L"\nCan't register output for test!", JobResult::STS_OK);
  }

  RETURN_TEST_RESULT_BASE(base, motion::core::IJobObjFeedGroupPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "JobObjIpoKin::rawIpoJob()", &m_iJOFeedGroupPtr), L"\nCan't register output for test!", JobResult::STS_OK);

  if (m_accRadialLim.get() > 0.0)
  {
    RETURN_TEST_RESULT_BASE(base, motion::core::cmd::OptRadialAccLimitData::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &m_accRadialLim), L"\nCan't register output for test!", JobResult::STS_OK);
  }

  RETURN_TEST_RESULT_BASE(base, motion::core::KinFeedrateScalingFactorJD::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &m_kinFeedrateScalingFactor), L"\nCan't register output for test!", JobResult::STS_OK);

  m_velDriveSLS.set(10.0);
  RETURN_TEST_RESULT_BASE(base, motion::core::VelDriveSLSKinJD::registerPublish(&m_jdh, &SectionNameList::g_initPrep, "TestJobObjKinIVAJ", &m_velDriveSLS), L"\nCan't register output for test!", JobResult::STS_OK);

  RETURN_TEST_RESULT_BASE(base, motion::core::InterpolatedLength::registerRead(&m_jdh, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinIVAJ", m_way), L"\nCan't register input for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::InterpolatedTime::registerRead(&m_jdh, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinIVAJ", m_time), L"\nCan't register input for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::IpoKinVel::registerRead(&m_jdh, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinIVAJ", m_vel), L"\nCan't register input for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::IpoKinAcc::registerRead(&m_jdh, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinIVAJ", m_acc), L"\nCan't register input for test!", JobResult::STS_OK);
  RETURN_TEST_RESULT_BASE(base, motion::core::IpoKinJrk::registerRead(&m_jdh, &SectionNameList::g_execGeometry, SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjKinIVAJ", m_jrk), L"\nCan't register input for test!", JobResult::STS_OK);

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::doSingleDynLimTestWithOri(const TestCasesLimWithOri& testData)
{
    
  log(L"\n\n<BLUE><b>Running test case with orientation %ls</b></BLUE>", testData.testCase.m_name);

  log(L"\nprepare all data...");
  TestEnv env;
  JobObjKinIVAJ jobObj;
  RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);                         // first register the outputs of the job object
  RETURN_TEST_RESULT_S(env.init(testData.testCase, this), L"\nError while init the test environment!", S_OK);           // second register in- and outputs of the test
  RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK); // finally register the inputs of the job object

  log(L"\nJobObject string: %ls", test::StringHelper::utf8ToWide(jobObj.getJobString()).c_str());

  // let the job object register it's jobs
  std::unique_ptr<IJobList> prepList(createJobList());   // make these as unique pointer, so we don't have to take care for cleanup
  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);

  //Prepare the Mockups
  env.m_kinObj.getKinCfg()->setRot2LinConversionFactor(testData.rot2LinConversionFactor);
  env.m_kinObj.getKinCfg()->setOriLimVel(testData.maxOriVel);
  env.m_pathGeo.setOriLengthFactor(testData.oriLengthFactor);

  log(L"\nRun preparation...");
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);

  log(L"\nGet the dynamic limits ...");

  const motion::core::IZoneMgr* zoneMgr {};
  RETURN_TEST_RESULT(motion::core::IZoneMgr::registerRead(&env.m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinIVAJ::checkDynLimWithOrientation()", zoneMgr), L"\nCan't read zone manager!", JobResult::STS_OK);
  const motion::core::ipo::Zone* firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  RETURN_TEST_RESULT_ANY(firstZone != nullptr, L"\nNo zone found!");

  log(L"\nCheck the dynamic velocity limit ...");
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax, L"\nUnexpected dynamic limit velocity found", testData.expMaxVel, motion::core::STD_EPS);

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::doSingleTest(const TestCases& test)
{
  log(L"\n\n<BLUE><b>Running test case %ls</b></BLUE>", test.m_name);

  log(L"\nprepare all data...");
  TestEnv env;
  JobObjKinIVAJ jobObj;
  RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);                            // first register the outputs of the job object
  RETURN_TEST_RESULT_S(env.init(test, this), L"\nError while init the test environment!", S_OK);                        // second register in- and outputs of the test
  RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);    // finally register the inputs of the job object

  log(L"\nJobObject string: %ls", test::StringHelper::utf8ToWide(jobObj.getJobString()).c_str());

  // let the job object register it's jobs
  std::unique_ptr<IJobList> prepList(createJobList());   // make these as unique pointer, so we don't have to take care for cleanup
  std::unique_ptr<IJobList> execList(createJobList());

  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);
  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(execList.get(), JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nExpected success!", JobResult::STS_OK);

  log(L"\nRun preparation...");
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);

  log(L"\nRun execution (interpolate)...");
  std::vector<double> pos(1, 0.0);
  std::vector<double> vel(2, test.m_reqVelStart >= 0.0 ? test.m_reqVelStart : 0.0);
  std::vector<double> acc(2, 0.0);
  std::vector<double> jrk(2, 0.0);

  std::size_t timeOut = 33000;        // determined by test in test case "3.1 full Circle, path limited"
  while (timeOut > 0)
  {
    env.m_kinObj.setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
    execList->resetJobListExecution();
    JobResult res = execList->runAllJobs();
    pos.push_back(env.m_way->get());
    vel.push_back(env.m_vel->get());
    acc.push_back(env.m_acc->get());
    jrk.push_back(env.m_jrk->get());
    if (res != JobResult::STS_OK)
    {
      LOG_TEST_RESULT_S(res, L"\nUnexpected result in the execution!", JobResult::STS_CMD_FINISHED);
      break;
    }
    --timeOut;
  }

  if (timeOut == 0)
  {
    error(L"\nRun into timeout!");
  }
  
  return analyzeResults(test, pos, vel, acc, jrk, env);
}

HRESULT TestJobObjKinIVAJ::analyzeResults(const TestCases& test, const std::vector<double>& pos, const std::vector<double>& vel, const std::vector<double>& acc, const std::vector<double>& jrk, TestEnv& testEnv)
{
  log(L"\nAnalyze results...");

  test::DynamicsHelper helper(this);

  log(L"\n  Check dynamics...");
  double maxAcc = std::max(test.m_pathLimits.m_acc, test.m_pathLimits.m_dec);
  double maxJrk = std::max(test.m_pathLimits.m_jrkAcc, test.m_pathLimits.m_jrkDec);
  helper.setCheckData(test.m_name, motion::core::STD_CYCLE_TIME, -test.m_expPathLimits.m_vel, test.m_pathLimits.m_vel, -maxAcc, maxAcc, -maxJrk, maxJrk);
  LOG_TEST_RESULT(helper.checkDynamics(pos, vel, acc, jrk), L"\nPath dynamics violation!", S_OK);
  log(L"\n    path limits: vel=%0.3f   acc=%0.3f   dec=%0.3f   jrkAcc=%0.3f   jrkDec=%0.3f", test.m_pathLimits.m_vel, test.m_pathLimits.m_acc, test.m_pathLimits.m_dec, test.m_pathLimits.m_jrkAcc, test.m_pathLimits.m_jrkDec);

  const motion::core::IZoneMgr* zoneMgr {};
  RETURN_TEST_RESULT(motion::core::IZoneMgr::registerRead(&testEnv.m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinIVAJ::analyzeResults()", zoneMgr), L"\nCan't read zone manager!", JobResult::STS_OK);
  const motion::core::ipo::Zone* firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  if (firstZone == nullptr)
  {
    if (test.m_targDist >= motion::core::geo::STD_GEO_MIN_CMD_IPO_WAY)
    {
      error(L"\n  No zone found (but target distance is not very short) - something went wrong!");
    }
    else
    {
      // for a very short (or zero) target distance no zone is created; skip the dynamic limit checks in this case
      log(L"\n  No zone found (very short target distance) - skipping dynamic limit checks.");
    }
  }
  else
  {
    LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax, L"\nUnexpected velocity limit found!", test.m_expPathLimits.m_vel, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_accMax, L"\nUnexpected acceleration limit found!", test.m_expPathLimits.m_acc, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_decMax, L"\nUnexpected deceleration limit found!", test.m_expPathLimits.m_dec, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkAccMax, L"\nUnexpected jerk acceleration limit found!", test.m_expPathLimits.m_jrkAcc, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkDecMax, L"\nUnexpected jerk deceleration limit found!", test.m_expPathLimits.m_jrkDec, motion::core::STD_EPS);
  }

  double expStartVel = test.m_reqVelStart >= 0.0 ? test.m_reqVelStart : 0.0;
  log(L"\n  Check start and end velocity (must be %f and 0)...", expStartVel);
  LOG_TEST_RESULT_FLT(vel.front(), L"\nUnexpected start velocity!", expStartVel, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(vel.back(), L"\nUnexpected end velocity!", 0.0, motion::core::STD_EPS);

  log(L"\n  Check start and end acceleration (must be 0)...");
  LOG_TEST_RESULT_FLT(acc.front(), L"\nUnexpected start acceleration!", 0.0, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(acc.back(), L"\nUnexpected end acceleration!", 0.0, motion::core::STD_EPS);

  if (test.m_doPlot)
  {
    log(L"\n");
    helper.plotTrajectory(pos, vel, acc, jrk, motion::core::STD_CYCLE_TIME);
    log(L"\n");
  }

  return checkAxisDynamics(test, pos, helper, testEnv);
}

HRESULT TestJobObjKinIVAJ::checkAxisDynamics(const TestCases& test, const std::vector<double>& pos, test::DynamicsHelper& helper, const TestEnv& testEnv)
{
  log(L"\n  Check axis dynamics...");

  if ((pos.size() < 4) && !pos.empty() && (pos.back()-pos.front() <= 1E-7))
  {
    log(L"\nCannot determine path dynamics, because not enough data loged; but way is very short and therefore ignored...");
    return S_OK;
  }

  /// @brief hold all data of a single axis
  struct SingleAxisData
  {
    std::vector<double> m_pos;    ///< position
    std::vector<double> m_vel;    ///< velocity
    std::vector<double> m_acc;    ///< acceleration
    std::vector<double> m_jrk;    ///< jerk
  };

  log(L"\n    use geometry function to get the axis positions based on the path positions...");
  SingleAxisData axsPos[2];
  axsPos[0].m_pos.resize(pos.size(), 0.0);
  axsPos[1].m_pos.resize(pos.size(), 0.0);
  std::size_t j = 0;
  for (auto way : pos)
  {
    RETURN_TEST_RESULT_S(test.m_path(way, axsPos[0].m_pos[j], axsPos[1].m_pos[j]), L"\nGeoFunc failed!", true);
    ++j;
  }

  for (std::size_t i = 0; i < 2; ++i)
  {
    RETURN_TEST_RESULT_S(helper.differentiate(axsPos[i].m_pos, axsPos[i].m_vel, axsPos[i].m_acc, axsPos[i].m_jrk, motion::core::STD_CYCLE_TIME), L"\nCant differntiate!", S_OK);
    log(L"\n    Check dynamics...");
    const auto& lim = testEnv.m_kinAxsCfg.get().m_axsCfg[i]->getLim();
    double maxAcc = std::max(lim.m_acc, lim.m_dec);
    double maxJrk = std::max(lim.m_jerkAcc, lim.m_jerkDec);
    helper.setCheckData(test.m_name, motion::core::STD_CYCLE_TIME, -lim.m_velNeg, lim.m_velPos, -maxAcc, maxAcc, -maxJrk, maxJrk);
    LOG_TEST_RESULT(helper.checkDynamics(axsPos[i].m_pos, axsPos[i].m_vel, axsPos[i].m_acc, axsPos[i].m_jrk), L"\nPath dynamics violation!", S_OK);
    log(L"\n    axis %u limits: velNeg=%0.3f   velPos=%0.3f   acc=%0.3f   dec=%0.3f   jrkAcc=%0.3f   jrkDec=%0.3f", i, lim.m_velNeg, lim.m_velPos, lim.m_acc, lim.m_dec, lim.m_jerkAcc, lim.m_jerkDec);

    if (test.m_doPlot)
    {
      log(L"\n");
      helper.plotTrajectory(axsPos[i].m_pos, axsPos[i].m_vel, axsPos[i].m_acc, axsPos[i].m_jrk, motion::core::STD_CYCLE_TIME);
      log(L"\n");
    }
  }

  return S_OK;
}

IJobList* TestJobObjKinIVAJ::createJobList()
{
  std::unique_ptr<motion::core::IObjFactory> factory;
  factory.reset(motion::core::getObjFactory());
  motion::jobs::ObjRegister::registerAllObj(factory.get());

  motion::core::IAmCreatable* newObj;
  factory->createObj("motion::core::JobList", motion::core::ObjFactoryType::JOB_LIST, newObj);
  factory.reset();
  return static_cast<motion::core::job::IJobList*>(newObj);
}

HRESULT TestJobObjKinIVAJ::testFails()
{
  log(L"\n\n<BLUE><b>Running test of failing functions</b></BLUE>");
  JobObjKinIVAJ jobObj;

  log(L"\nRun addJobsToJoblist() without job list...");
  LOG_TEST_RESULT(jobObj.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);
  log(L"\nRun registerOutputs() without job data handler...");
  LOG_TEST_RESULT(jobObj.registerOutputs(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);
  log(L"\nRun registerInputs() without job data handler...");
  LOG_TEST_RESULT(jobObj.registerInputs(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);

  {
    test::MockJobList jobList;
    log(L"\nRun addJobsToJoblist() with unknown job list...");
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&jobList, static_cast<JobListTypes>(12345)), L"\nExpected error!", JobResult::ERR_JOB_NOT_FOUND);
    log(L"\nRun addJobsToJoblist() with job list, that is not required...");
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"\nExpected error!", JobResult::ERR_JOBLIST_IS_EMPTY);
  }

  {
    test::MockJobDataHandler jdh;
    log(L"\nRun registerInputs() with any outputs defined...");
    LOG_TEST_RESULT(jobObj.registerInputs(&jdh), L"\nExpected error!", JobResult::ERR_DATA_NEVER_WRITTEN);

    log(L"\nRun registerOutputs() twice...");
    LOG_TEST_RESULT(jobObj.registerOutputs(&jdh), L"\nExpected success!", JobResult::STS_OK);
    LOG_TEST_RESULT(jobObj.registerOutputs(&jdh), L"\nExpected error!", JobResult::ERR_DATA_DOUBLE_WRITE);
  }

  {
    log(L"\nprepare all data for error test cases with runAllJobs()...");
    //                                          // name                  dist   velStart  accStart  override cmdTransLimitVel  requStartVel  path limits                                          path function    AxsCfgModeEnum               doPlot
    TestJobObjKinIVAJ::TestCases testCase = {L"err testcase runAllJobs", 0.8,   0.0,      0.0,      1.0,     1.0,              -1.0,         {0.4, 0.5, 0.6, 1.2, 1.4}, {0.4, 0.5, 0.6, 1.2, 1.4}, LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF, false};
    TestEnv env;
    RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);                            // first register the outputs of the job object
    RETURN_TEST_RESULT_S(env.init(testCase, this), L"\nError while init the test environment!", S_OK);                       // second register in- and outputs of the test
    RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);    // finally register the inputs of the job object

    // let the job object register it's jobs
    std::unique_ptr<IJobList> prepList(createJobList());   // make these as unique pointer, so we don't have to take care for cleanup
    std::unique_ptr<IJobList> execList(createJobList());

    RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);
    RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(execList.get(), JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nExpected success!", JobResult::STS_OK);

    {
      log(L"\nRun error test case in IVAJ preparation. Function prepare() should returns error...");
      // init mockups to set the return value of the ipoIVAJ
      std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
      auto ipoIVAJ = std::make_unique<TestIpoIVAJ>();
      static_cast<TestIIpo*>(mockIIpo.get())->setIpoIVAJ(ipoIVAJ);
      static_cast<TestIIpo*>(mockIIpo.get())->setReturn(motion::core::ipo::IpoResult::ERR_NOK);
      jobObj.setIpoForTesting(mockIIpo);

      RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nUnexpected return value! ERR_NOK expected", JobResult::ERR_NOK);
      env.m_kinObj.getDiagnosis()->getMainDiagCode();
      LOG_TEST_RESULT(env.m_kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", motion::core::MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ);
      LOG_TEST_RESULT(env.m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", motion::core::DETAILED_DIAG_IPO_PREPARATION_ERR);
    }

    {
      log(L"\nRun error test case in IVAJ preparation. Function calcPhaseEndCond() should returns error...");
      // init mockups to set the return value of the ipoIVAJ
      std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
      auto ipoIVAJ = std::make_unique<TestIpoIVAJ>();
      ipoIVAJ->setReturn(motion::core::ipo::IpoResult::ERR_NOK);
      static_cast<TestIIpo*>(mockIIpo.get())->setIpoIVAJ(ipoIVAJ);
      jobObj.setIpoForTesting(mockIIpo);
      RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nUnexpected return value! ERR_NOK expected", JobResult::ERR_NOK);
      LOG_TEST_RESULT(env.m_kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", motion::core::MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ);
      LOG_TEST_RESULT(env.m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", motion::core::DETAILED_DIAG_IPO_PREPARATION_ERR);

      log(L"\nRun error test case in IVAJ execution. Function executeIncr() should returns error...");
      RETURN_TEST_RESULT(execList->runAllJobs(), L"\nUnexpected return value! ERR_NOK expected", JobResult::ERR_NOK);
      LOG_TEST_RESULT(env.m_kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", motion::core::MAIN_DIAG_MOTION_CORE_F2_CMDKIN_IVAJ);
      LOG_TEST_RESULT(env.m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", motion::core::DETAILED_DIAG_IPO_EXECUTION_ERR);
    }
  }
  return S_OK;
}

HRESULT TestJobObjKinIVAJ::testMisc()
{
  log(L"\n\n<BLUE><b>Running test of misc functions</b></BLUE>");
  JobObjKinIVAJ jobObj;

  {
    log(L"\nRun createNew()...");
    auto newJobObj = jobObj.createNew();
    LOG_TEST_RESULT_SET_PTR(newJobObj, L"\nExpected set pointer!");
    delete newJobObj;
  }

  log(L"\nRun getID()...");
  LOG_TEST_RESULT_STRING(jobObj.getID(), L"\nUnexpected ID returned!", "motion::core::ipo::JobObjKinIVAJ");

  log(L"\nRun setJobData()...");
  LOG_TEST_RESULT(jobObj.setJobData(nullptr), L"\nExpected success!", JobResult::STS_OK);

  log(L"\nRun checkParameter()...");
  LOG_TEST_RESULT(jobObj.checkParameter(nullptr, nullptr), L"\nExpected success!", JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(jobObj.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}


HRESULT TestJobObjKinIVAJ::testPrepareAbsAndExecuteAbs()
{
  log(L"\n\n<BLUE><b>Running test of PrepareAbs() and ExecuteAbs() functions</b></BLUE>");
  double targetDist = 9.9;
  motion::core::cmd::DynamicLimits dynamicLimits;
  dynamicLimits.set({ 0.5, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0 });
  TestMockPathGeometry pathGeo;
  pathGeo.setMockIpoLength(targetDist, PathReference::PATH_START);
  motion::core::IGeometryReadPtr iPathGeoPtr;
  iPathGeoPtr.set(&pathGeo);

  test::MockJobDataHandler m_jdh;
  motion::core::cmd::DynamicLimits::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &dynamicLimits);
  motion::core::IGeometryReadPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &iPathGeoPtr);

  JobObjKinIVAJ ipoJO;

  ipoJO.registerInputs(&m_jdh);
  motion::core::ipo::IIpo* ipoIVAJ = ipoJO.getIpoCopy();

  RETURN_TEST_RESULT_SET_PTR(ipoIVAJ, L"\nExpected set pointer!");

  ipoIVAJ->setActCmdVelocity(3.3);
  ipoIVAJ->setCmdMaxVelocity(10.0);
  ipoIVAJ->setCmdMaxAcceleration(100.0);
  ipoIVAJ->setCmdMaxDeceleration(100.0);
  ipoIVAJ->setCmdMaxJerkAcc(1000.0);
  ipoIVAJ->setCmdMaxJerkDec(1000.0);
  ipoIVAJ->setStartVelocity(0.0);
  ipoIVAJ->setStartAcceleration(0.0);
  ipoIVAJ->setEndVelocity(0.0);
  ipoIVAJ->setEndAcceleration(0.0);
  ipoIVAJ->setTargetIpoDistance(targetDist);

  //run preparation before execution can work.
  log(L"\nRun prepareAbs()...");
  LOG_TEST_RESULT(ipoJO.prepareAbs(ipoIVAJ), L"\nExpected success!", JobResult::STS_OK);

  double totalTime = ipoIVAJ->getTotalTime();
  double pos, vel, acc, jrk;

  //At Time 0.0 the position should be 0.0
  log(L"\nRun executeAbs() at time 0.0 ...");
  LOG_TEST_RESULT(ipoJO.executeAbs(ipoIVAJ, 0.0, pos, vel, acc, jrk), L"\nExpected success!", motion::core::ipo::IpoResult::STS_OK);
  LOG_TEST_RESULT_FLT(pos, L"\nposition is not expected value", 0.0, motion::core::ipo::STD_IPO_IN_POS);

  //At totalTime the position should be targetDist
  log(L"\nRun executeAbs() at totalTime %0.5f ...", totalTime);
  LOG_TEST_RESULT(ipoJO.executeAbs(ipoIVAJ, totalTime, pos, vel, acc, jrk), L"\nExpected success!", motion::core::ipo::IpoResult::STS_DONE);
  LOG_TEST_RESULT_FLT(pos, L"\nposition is not expected value", targetDist, motion::core::ipo::STD_IPO_IN_POS)

  delete ipoIVAJ;
  ipoIVAJ = nullptr;

  return S_OK;
}


HRESULT TestJobObjKinIVAJ::testPrepareLookAhead()
{
  log(L"\n\n<BLUE><b>Running simple preparation look ahead test case </b></BLUE>");

  log(L"\nprepare all data...");
  TestEnv env;
  JobObjKinIVAJ jobObj;
  RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);                            // first register the outputs of the job object
  // init with some dummy values
  RETURN_TEST_RESULT_S(env.init({L"", 0.8, 0.0, 0.0, 1.0, 1.0, -1.0, {0.4, 0.5, 0.6, 1.2, 1.4}, {0.4, 0.5, 0.6, 1.2, 1.4}, LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF, false, }, this), L"\nError while init the test environment!", S_OK);                        // second register in- and outputs of the test
  RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);    // finally register the inputs of the job object

  log(L"\nJobObject string: %ls", test::StringHelper::utf8ToWide(jobObj.getJobString()).c_str());

  // let the job object register it's jobs
  std::unique_ptr<IJobList> prepList(createJobList());   // make these as unique pointer, so we don't have to take care for cleanup
  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);

  // init mockups to set the return value of the ipoIVAJ
  std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
  auto ipoIVAJ = std::make_unique<TestIpoIVAJ>();
  ipoIVAJ->setReturn(motion::core::ipo::IpoResult::STS_OK);
  static_cast<TestIIpo*>(mockIIpo.get())->setIpoIVAJ(ipoIVAJ);
  jobObj.setIpoForTesting(mockIIpo);

  log(L"\nRun preparation with different look ahead results...");
  TestObj obj; // test object with look ahead
  motion::core::IObjPtr origObj = env.m_objPtr;
  env.m_objPtr = static_cast<motion::core::IObjPtr> (&obj);       // cppcheck-suppress unreadVariable ; False positive: the variable is used in the JobLists
  static_cast<test::MockLookAhead*>(obj.getLookAhead())->setReturnValue(JobResult::STS_OK);
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);

  prepList->resetJobListExecution(); // reset the job list so that it can be executed again
  static_cast<test::MockLookAhead*>(obj.getLookAhead())->setReturnValue(JobResult::STS_LOOKAHEAD_REQUIRED);
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_LOOKAHEAD_REQUIRED);

  prepList->resetJobListExecution();
  static_cast<test::MockLookAhead*>(obj.getLookAhead())->setReturnValue(JobResult::ERR_DATA_NOT_EXIST);
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);

  prepList->resetJobListExecution();
  static_cast<test::MockLookAhead*>(obj.getLookAhead())->setReturnValue(JobResult::ERR_FPU_UNKNOWN);
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::ERR_FPU_UNKNOWN);

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::testExtendedFeedGroup()
{
  log(L"\n\n<BLUE><b>Running test to check if dynamics are increased in case of extended FeedGroup.</b></BLUE>");

  log(L"\nprepare all data...");
  TestEnv env;
  // todo set axis limits at env init to infinity
  JobObjKinIVAJ jobObj;
  RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);                            // first register the outputs of the job object
  RETURN_TEST_RESULT_S(env.init({L"", 1.0, 0.0, 0.0, 1.0, -1.0, -1.0, {1.0, 5.0, 6.0, 42.0, 53.0}, {1.0, 5.0, 6.0, 42.0, 53.0}, LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF, false, }, this), L"\nError while init the test environment!", S_OK);                        // second register in- and outputs of the test
  RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);    // finally register the inputs of the job object
  env.m_axs1Cfg.setLim({-2, 2, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});
  env.m_axs2Cfg.setLim({-2, 2, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});
  env.m_axs3Cfg.setLim({-1, 1, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});
  env.m_axs4Cfg.setLim({-2, 2, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});

  log(L"\nJobObject string: %ls", test::StringHelper::utf8ToWide(jobObj.getJobString()).c_str());

  // let the job object register it's jobs
  std::unique_ptr<IJobList> prepList(createJobList());   // make these as unique pointer, so we don't have to take care for cleanup

  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);

  const motion::core::IZoneMgr* zoneMgr {};
  RETURN_TEST_RESULT_S(motion::core::IZoneMgr::registerRead(&env.m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinIVAJ::testExtendedFeedGroup()", zoneMgr), L"\nCan't read zone manager!", JobResult::STS_OK);

  log(L"\nCheck resulting path dynamics in case of NO extended FeedGroup...");
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);
  const motion::core::ipo::Zone* firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  RETURN_TEST_RESULT_ANY(firstZone != nullptr, L"\nNo zone found!");
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax, L"\nNot the expected max path vel at resulted dynamic limits!", 1.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_accMax, L"\nNot the expected max path acc at resulted dynamic limits!", 5.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_decMax, L"\nNot the expected max path dec at resulted dynamic limits!", 6.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkAccMax, L"\nNot the expected max path jrkAcc at resulted dynamic limits!", 42.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkDecMax, L"\nNot the expected max path jrkDec at resulted dynamic limits!", 53.0, ::motion::core::math::DBL_EQL_EPS);

  log(L"\nCheck resulting path dynamics in case of an extended FeedGroup...");
  env.m_mockJOFeedGroup.setFlagExtendedFG(true);
  env.m_mockJOFeedGroup.setFactorExtendedFG(0.5);
  prepList->resetJobListExecution(); // reset the job list so that it can be executed again
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);
  firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  RETURN_TEST_RESULT_ANY(firstZone != nullptr, L"\nNo zone found!");
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax, L"\nNot the expected max path vel at resulted dynamic limits!", 2.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_accMax, L"\nNot the expected max path acc at resulted dynamic limits!", 10.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_decMax, L"\nNot the expected max path dec at resulted dynamic limits!", 12.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkAccMax, L"\nNot the expected max path jrkAcc at resulted dynamic limits!", 84.0, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkDecMax, L"\nNot the expected max path jrkDec at resulted dynamic limits!", 106.0, ::motion::core::math::DBL_EQL_EPS);

  log(L"\nCheck resulting path dynamics in case of an extended FeedGroup, zero factor...");
  env.m_mockJOFeedGroup.setFactorExtendedFG(0.0);
  prepList->resetJobListExecution(); // reset the job list so that it can be executed again
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);
  firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  RETURN_TEST_RESULT_ANY(firstZone != nullptr, L"\nNo zone found!");
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax, L"\nNot the expected max path vel at resulted dynamic limits!", ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_accMax, L"\nNot the expected max path acc at resulted dynamic limits!", ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_decMax, L"\nNot the expected max path dec at resulted dynamic limits!", ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkAccMax, L"\nNot the expected max path jrkAcc at resulted dynamic limits!", ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkDecMax, L"\nNot the expected max path jrkDec at resulted dynamic limits!", ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::math::DBL_EQL_EPS);

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::testSLS()
{
  log(L"\n\n<BLUE><b>Running test to check drive SLS functionality.</b></BLUE>");
  log(L"\nprepare all data...");
  TestEnv env;
  JobObjKinIVAJ jobObj;
  double velCmdMaxInitial = 1.0;
  RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);                         // first register the outputs of the job object
  RETURN_TEST_RESULT_S(env.init({L"Simple TC", 0.8, 0.0, 0.0, 1.0, 1.0, -1.0, {velCmdMaxInitial, 0.5, 0.6, 1.2, 1.4}, {velCmdMaxInitial, 0.5, 0.6, 1.2, 1.4}, LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF}, this), L"\nError while init the test environment!", S_OK);           // second register in- and outputs of the test
  RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK); // finally register the inputs of the job object

  log(L"\nJobObject string: %ls", test::StringHelper::utf8ToWide(jobObj.getJobString()).c_str());

  // let the job object register it's jobs
  std::unique_ptr<IJobList> prepList(createJobList());   // make these as unique pointer, so we don't have to take care for cleanup
  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);
  LOG_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation jobList!", JobResult::STS_OK);
  std::unique_ptr<IJobList> execList(createJobList());   // make these as unique pointer, so we don't have to take care for cleanup
  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(execList.get(), JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nExpected success!", JobResult::STS_OK);

  // init ipo mockups to get getActCmdVelocity()
  std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
  auto ipoIVAJ = std::make_unique<TestIpoIVAJ>();
  ipoIVAJ->setReturn(motion::core::ipo::IpoResult::STS_OK);
  static_cast<TestIIpo*>(mockIIpo.get())->setIpoIVAJ(ipoIVAJ);
  jobObj.setIpoForTesting(mockIIpo);
  jobObj.getIpoForTesting()->setCmdMaxVelocity(velCmdMaxInitial);

  log(L"\nRun test cases...");
  for (const auto& test : s_testCasesDriveSLS)
  {
    log(L"\n\tRunning test case: %ls ...", test.m_name);
    jobObj.getIpoForTesting()->setCmdMaxVelocity(test.m_velCmdMax);
    env.m_velDriveSLS.set(test.m_velDriveSLS);
    env.m_kinObj.getData()->setDriveSLSOperationMode(test.m_opModeDriveSLS);
    execList->resetJobListExecution();
    LOG_TEST_RESULT(execList->runAllJobs(), L"\nError within execution jobList!", JobResult::STS_OK);
    LOG_TEST_RESULT_FLT(jobObj.getIpoForTesting()->getActCmdVelocity(), L"Not the expected command velocity from ipo!", test.velActCmdExp, ::motion::core::STD_EPS);
  }
  return S_OK;
}


HRESULT TestJobObjKinIVAJ::testNoMotion()
{
  log(L"\n\n<BLUE><b>Running test for no motion (suspended / zero way command)</b></BLUE>");

  const std::vector<std::pair<const wchar_t*, motion::core::cmd::kin::CmdFlag>> flags {
    {L"SUSPENDED", motion::core::cmd::kin::CmdFlag::SUSPENDED},
    {L"ZERO_WAY",  motion::core::cmd::kin::CmdFlag::ZERO_WAY},
  };

  for (const auto& [flagName, flag] : flags)
  {
    log(L"\n\n<BLUE>Testcase: command flag %ls</BLUE>", flagName);
    const double dist = 0.8;
    TestCases test {L"no motion", dist, 0.0, 0.0, 1.0, -1.0, -1.0, {0.4, 0.5, 0.6, 1.2, 1.4}, {0.4, 0.5, 0.6, 1.2, 1.4}, LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF, false};

    TestEnv env;
    JobObjKinIVAJ jobObj;
    RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);
    RETURN_TEST_RESULT_S(env.init(test, this), L"\nError while init the test environment!", S_OK);
    RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);
    env.m_cmd.setCmdFlag(flag, true);

    std::unique_ptr<IJobList> prepList(createJobList());
    std::unique_ptr<IJobList> execList(createJobList());
    RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);
    RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(execList.get(), JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nExpected success!", JobResult::STS_OK);

    RETURN_TEST_RESULT(prepList->runJobsBySecSeq(SectionNameList::g_prepDynLimits.getID()), L"\nError within preparation!", JobResult::STS_OK);

    env.m_kinObj.setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
    RETURN_TEST_RESULT(execList->runAllJobs(), L"\nExpected command finished in the first cycle!", JobResult::STS_CMD_FINISHED);
    if (fabs(env.m_way->get() - dist) > EPS_TEST || fabs(env.m_vel->get()) > EPS_TEST || fabs(env.m_acc->get()) > EPS_TEST || fabs(env.m_jrk->get()) > EPS_TEST)
    {
      error(L"\nUnexpected ipo data: way=%g (exp. %g), vel=%g, acc=%g, jrk=%g", env.m_way->get(), dist, env.m_vel->get(), env.m_acc->get(), env.m_jrk->get());
      return E_FAIL;
    }
    if (fabs(env.m_kinObj.getRemainingCycleTime()) > EPS_TEST)
    {
      error(L"\nRemaining cycle time must be consumed, but is %g", env.m_kinObj.getRemainingCycleTime());
      return E_FAIL;
    }
    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }
  return S_OK;
}

HRESULT TestJobObjKinIVAJ::testSuppressRawIpo()
{
  log(L"\n\n<BLUE><b>Running test for suppressRawIpo functionality</b></BLUE>");

  HRESULT result = S_OK;
  for (const auto& testCase : s_testCasesSuppressRawIpo)
  {
    log(L"\n\n<BLUE>Testcase: %ls</BLUE>", testCase.m_name);
    result |= runSuppressRawIpoTestCase(testCase);
  }

  return result;
}

HRESULT TestJobObjKinIVAJ::runSuppressRawIpoTestCase(const TestCaseSuppressRawIpo& testCase)
{
  log(L"\nprepare all data...");
  TestEnv env;
  JobObjKinIVAJ jobObj;

  // Setup test case
  TestCases baseTestCase = {
    testCase.m_name,
    testCase.m_targDist,
    0.0,    // velStart
    0.0,    // accStart
    1.0,    // override
    -1.0,   // cmdTransLimit
    -1.0,   // requStartVel
    testCase.m_pathLimits,
    testCase.m_expPathLimits,
    CIRCLE_RAD_1,
    testCase.m_axsCfgMode,
    false   // doPlot
  };

  RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);
  env.m_accRadialLim.set(testCase.m_accRadialLim);
  RETURN_TEST_RESULT_S(env.init(baseTestCase, this), L"\nError while init the test environment!", S_OK);
  RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);

  // Set suppress flag if required
  if (testCase.m_setSuppressFlag)
  {
    motion::core::SuppressRawIpoAxisPartJD* suppressFlag;
    RETURN_TEST_FAILED(motion::core::SuppressRawIpoAxisPartJD::registerReadMutable(&env.m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinIVAJ::testSuppressRawIpo()", suppressFlag), L"\nCan't register suppress flag!");
    suppressFlag->set(testCase.m_suppressFlagValue);
  }

  std::unique_ptr<IJobList> prepList(createJobList());
  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);

  log(L"\nRun preparation...");
  
  RETURN_TEST_RESULT(prepList->runJobsBySecSeq(SectionNameList::g_prepDynLimits.getID()), L"\nError within preparation!", JobResult::STS_OK);

  // Special handling for noMotion case (very short distance)
  if (testCase.m_targDist < motion::core::geo::STD_GEO_MIN_CMD_IPO_WAY)
  {
    log(L"\n\tVerifying noMotion case (very short distance)");
    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
    return S_OK;
  }

  // Read zone manager
  const motion::core::IZoneMgr* zoneMgr {};
  RETURN_TEST_RESULT(motion::core::IZoneMgr::registerRead(&env.m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinIVAJ::testSuppressRawIpo()", zoneMgr), L"\nCan't read zone manager!", JobResult::STS_OK);

  // Verify zones
  HRESULT res = verifySuppressRawIpoZones(testCase, zoneMgr);
  if (FAILED(res))
  {
    return res;
  }

  // Verify dynamic limits
  res = verifySuppressRawIpoDynLimits(testCase, zoneMgr);
  if (FAILED(res))
  {
    return res;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinIVAJ::verifySuppressRawIpoZones(const TestCaseSuppressRawIpo& testCase, const motion::core::IZoneMgr* zoneMgr)
{
  // Count zones
  size_t zoneCount = 0;
  const motion::core::ipo::Zone* firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  for (const motion::core::ipo::Zone* zone = firstZone; zone != nullptr; zone = zoneMgr->get()->getNextZone(zone))
  {
    ++zoneCount;
  }

  log(L"\n\tFound %zu zone(s) (expected ", zoneCount);
  if (testCase.m_expZoneCount == 1)
  {
    log(L"exactly 1 zone)");
    LOG_TEST_RESULT(zoneCount, L"Expected exactly ONE zone", static_cast<size_t>(1));
  }
  else
  {
    log(L"at least %zu zones)", testCase.m_expZoneCount);
    LOG_TEST_RESULT_ANY(zoneCount >= testCase.m_expZoneCount, L"Expected multiple zones");
  }

  // Verify single zone spans entire distance
  if (testCase.m_checkZoneSpan && firstZone)
  {
    LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_wayStart, L"\nZone should start at 0.0!",
                        0.0, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_dWay, L"\nZone should span entire distance!",
                        testCase.m_targDist, motion::core::STD_EPS);
  }

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::verifySuppressRawIpoDynLimits(const TestCaseSuppressRawIpo& testCase, const motion::core::IZoneMgr* zoneMgr)
{
  const wchar_t* limitContext = testCase.m_checkAxisLimitsIgnored ?
    L" (should match commanded limit, NOT axis limit)" :
    L" (should be limited by axis)";

  log(L"\n\tVerifying dynamic limits%ls", limitContext);

  const motion::core::ipo::Zone* firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  RETURN_TEST_RESULT_ANY(firstZone != nullptr, L"\nNo zone found!");

  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax,
                      L"\nVelocity limit mismatch",
                      testCase.m_expPathLimits.m_vel, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_accMax,
                      L"\nAcceleration limit mismatch",
                      testCase.m_expPathLimits.m_acc, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_decMax,
                      L"\nDeceleration limit mismatch",
                      testCase.m_expPathLimits.m_dec, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkAccMax,
                      L"\nJerk acceleration limit mismatch",
                      testCase.m_expPathLimits.m_jrkAcc, motion::core::STD_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_jrkDecMax,
                      L"\nJerk deceleration limit mismatch",
                      testCase.m_expPathLimits.m_jrkDec, motion::core::STD_EPS);

  log(L"\n\tVerifying maximum dynamic limits over all zones");
  double maxVel = firstZone->m_effectiveLimits.m_velMax;
  double maxAcc = firstZone->m_effectiveLimits.m_accMax;
  double maxDec = firstZone->m_effectiveLimits.m_decMax;
  double maxJrkAcc = firstZone->m_effectiveLimits.m_jrkAccMax;
  double maxJrkDec = firstZone->m_effectiveLimits.m_jrkDecMax;
  for (const motion::core::ipo::Zone* zone = zoneMgr->get()->getNextZone(firstZone); zone != nullptr; zone = zoneMgr->get()->getNextZone(zone))
  {
    maxVel = (zone->m_effectiveLimits.m_velMax > maxVel) ? zone->m_effectiveLimits.m_velMax : maxVel;
    maxAcc = (zone->m_effectiveLimits.m_accMax > maxAcc) ? zone->m_effectiveLimits.m_accMax : maxAcc;
    maxDec = (zone->m_effectiveLimits.m_decMax > maxDec) ? zone->m_effectiveLimits.m_decMax : maxDec;
    maxJrkAcc = (zone->m_effectiveLimits.m_jrkAccMax > maxJrkAcc) ? zone->m_effectiveLimits.m_jrkAccMax : maxJrkAcc;
    maxJrkDec = (zone->m_effectiveLimits.m_jrkDecMax > maxJrkDec) ? zone->m_effectiveLimits.m_jrkDecMax : maxJrkDec;
  }

  if (testCase.m_expZoneCount == 1)
  {
    // with only one zone the minimum and the maximum limits must be identical
    LOG_TEST_RESULT_FLT(maxVel, L"\nMaximum velocity limit mismatch", firstZone->m_effectiveLimits.m_velMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(maxAcc, L"\nMaximum acceleration limit mismatch", firstZone->m_effectiveLimits.m_accMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(maxDec, L"\nMaximum deceleration limit mismatch", firstZone->m_effectiveLimits.m_decMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(maxJrkAcc, L"\nMaximum jerk acceleration limit mismatch", firstZone->m_effectiveLimits.m_jrkAccMax, motion::core::STD_EPS);
    LOG_TEST_RESULT_FLT(maxJrkDec, L"\nMaximum jerk deceleration limit mismatch", firstZone->m_effectiveLimits.m_jrkDecMax, motion::core::STD_EPS);
  }
  else
  {
    // with multiple zones the maximum limits must never be smaller than the first ones
    LOG_TEST_RESULT_ANY(maxVel >= firstZone->m_effectiveLimits.m_velMax, L"\nMaximum velocity limit is smaller than the first one!");
    LOG_TEST_RESULT_ANY(maxAcc >= firstZone->m_effectiveLimits.m_accMax, L"\nMaximum acceleration limit is smaller than the first one!");
    LOG_TEST_RESULT_ANY(maxDec >= firstZone->m_effectiveLimits.m_decMax, L"\nMaximum deceleration limit is smaller than the first one!");
    LOG_TEST_RESULT_ANY(maxJrkAcc >= firstZone->m_effectiveLimits.m_jrkAccMax, L"\nMaximum jerk acceleration limit is smaller than the first one!");
    LOG_TEST_RESULT_ANY(maxJrkDec >= firstZone->m_effectiveLimits.m_jrkDecMax, L"\nMaximum jerk deceleration limit is smaller than the first one!");
    // the maximum limits must not exceed the commanded ones
    LOG_TEST_RESULT_ANY(maxVel <= testCase.m_pathLimits.m_vel + motion::core::STD_EPS, L"\nMaximum velocity limit exceeds the commanded one!");
  }

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::testSingleBlock()
{
  log(L"\n\n<BLUE><b>Running test for SingleBlock (CEM_SINGLE) mode</b></BLUE>");

  // Shared test case: simple line motion with known limits
  TestCases baseTC = {L"SingleBlock TC", 0.8, 0.0, 0.0, 1.0, -1.0, -1.0,    // m_targDist vel,accStart, override, translimit, requestedstartvel
                      {0.4, 0.5, 0.6, 1.2, 1.4}, {0.4, 0.5, 0.6, 1.2, 1.4}, // path limits, path limits expected
                      LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF, false};

  // Half-circle (π m) with Y-axis-limited dynamics → forces multiple speed zones
  // on the circle because the tangent rotates and the Y-component of path velocity varies.
  TestCases halfCircleTC = {L"SingleBlock TC4 Half-Circle",
                            M_PI, 0.0, 0.0, 1.0, -1.0, -1.0,
                            {0.6, 1.2, 1.5, 3.5, 4.0},     // commanded limits (exceed axis limits)
                            {0.25, 0.5, 0.6, 1.5, 1.7},    // expected limits (Y-axis constrained)
                            CIRCLE_RAD_1, AxsCfgModeEnum::NO_RED_CONF, false};

  // --- Helpers ---

  // Access MockCEMData from the test environment
  auto getCEMData = [](TestEnv& env) -> test::MockCEMData&
  {
    return static_cast<test::MockCEMData&>(env.m_kinObj.getObjData().getCEMData());
  };

  // Setup job object, environment and job lists; runs preparation. Returns exec list ready to use.
  // IMPORTANT: uses RETURN_TEST_RESULT_S so must be called from a function returning HRESULT.
  struct SBEnv
  {
    TestEnv env;
    JobObjKinIVAJ jobObj;
    std::unique_ptr<IJobList> execList;
  };
  auto setupAndPrepare = [&](SBEnv& sb, const TestCases& tc) -> HRESULT
  {
    RETURN_TEST_RESULT_S(sb.jobObj.registerOutputs(&sb.env.m_jdh), L"\nGot error!", JobResult::STS_OK);
    RETURN_TEST_RESULT_S(sb.env.init(tc, this), L"\nError while init!", S_OK);
    RETURN_TEST_RESULT_S(sb.jobObj.registerInputs(&sb.env.m_jdh), L"\nGot error!", JobResult::STS_OK);

    std::unique_ptr<IJobList> prepList(createJobList());
    sb.execList.reset(createJobList());
    RETURN_TEST_RESULT_S(sb.jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);
    RETURN_TEST_RESULT_S(sb.jobObj.addJobsToJoblist(sb.execList.get(), JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nExpected success!", JobResult::STS_OK);
    RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nPreparation error!", JobResult::STS_OK);
    return S_OK;
  };

  // Run execution cycles until the job finishes or MAX_CYCLES is reached.
  // Returns the final JobResult and writes the cycle count to outCycles.
  constexpr std::size_t MAX_CYCLES = 10000;
  auto runUntilDone = [&](SBEnv& sb, std::size_t& outCycles) -> JobResult
  {
    outCycles = 0;
    JobResult res = JobResult::STS_OK;
    while (outCycles < MAX_CYCLES)
    {
      sb.env.m_kinObj.setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
      sb.execList->resetJobListExecution();
      res = sb.execList->runAllJobs();
      if (res != JobResult::STS_OK)
        break;
      ++outCycles;
    }
    return res;
  };

  // Apply override=0 and run until velocity reaches standstill.
  // Returns the number of braking cycles used.
  auto brakeToStandstill = [&](SBEnv& sb) -> std::size_t
  {
    sb.env.m_kinObj.getData()->getVelOverrideData().setOverrideValueUser(0.0);
    std::size_t n = 0;
    constexpr std::size_t MAX_BRAKE = 5000;
    while (n < MAX_BRAKE && fabs(sb.env.m_vel->get()) > motion::core::STD_EPS)
    {
      sb.env.m_kinObj.setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
      sb.execList->resetJobListExecution();
      sb.execList->runAllJobs();
      ++n;
    }
    return n;
  };

  // Helper: run a mid-motion CEM-state-switch test.
  //   Phase 1 - run PRE_CYCLES in statePhase1  (interpolated by ipoPhase1Name);
  //   Phase 2 - override=0, brake to standstill (still in statePhase1);
  //   Phase 3 - switch to statePhase2          (interpolated by ipoPhase2Name), finish remaining way.
  // ipoPhase1Name / ipoPhase2Name are display labels (e.g. "IVAJ(AUTO)" / "VAJ(SINGLE)").
  constexpr std::size_t PRE_CYCLES = 500;
  auto runTransitionTest = [&](const wchar_t* title,
                               const TestCases& tc,
                               motion::core::data::CEMState statePhase1,
                               motion::core::data::CEMState statePhase2,
                               const wchar_t* ipoPhase1Name,
                               const wchar_t* ipoPhase2Name) -> HRESULT
  {
    log(L"\n\n  <b>%ls</b>", title);
    SBEnv sb;
    RETURN_TEST_RESULT_S(setupAndPrepare(sb, tc), L"\nSetup failed!", S_OK);
    auto& cemData = getCEMData(sb.env);
    cemData.m_stateMachine.m_state = statePhase1;

    // Phase 1: build up velocity in the initial mode (ipoPhase1Name)
    for (std::size_t i = 0; i < PRE_CYCLES; ++i)
    {
      sb.env.m_kinObj.setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
      sb.execList->resetJobListExecution();
      LOG_TEST_RESULT_S(sb.execList->runAllJobs(), L"\nPre-cycle should be OK!", JobResult::STS_OK);
    }
    log(L"\n    [%ls] After %zu pre-cycles: vel=%0.4f m/s, way=%0.6f m",
        ipoPhase1Name, PRE_CYCLES, sb.env.m_vel->get(), sb.env.m_way->get());
    LOG_TEST_RESULT_ANY(sb.env.m_vel->get() > 0.0, L"\nMust be moving before override=0 brake!");
    LOG_TEST_RESULT_ANY(sb.env.m_way->get() > 0.0, L"\nMust have advanced before brake!");

    // Phase 2: brake to standstill via override=0  (still ipoPhase1Name)
    std::size_t brakeCycles = brakeToStandstill(sb);
    LOG_TEST_RESULT_FLT(sb.env.m_vel->get(), L"\nVelocity must be 0 after brake!", 0.0, motion::core::STD_EPS);
    log(L"\n    [%ls] Braked to standstill in %zu cycles (override=0 → replan each cycle)",
        ipoPhase1Name, brakeCycles);

    const double posAtSwitch  = sb.env.m_way->get();
    const double remainingWay = tc.m_targDist - posAtSwitch;
    LOG_TEST_RESULT_ANY(posAtSwitch > 0.0, L"\nMust have advanced before mode switch!");
    LOG_TEST_RESULT_ANY(posAtSwitch < tc.m_targDist, L"\nMust still have remaining way after braking!");
    log(L"\n    Position at mode-switch: %0.6f m  |  remaining way = %.6f - %.6f = %0.6f m",
        posAtSwitch, tc.m_targDist, posAtSwitch, remainingWay);

    // Phase 3: switch to statePhase2 (ipoPhase2Name) and finish remaining way
    cemData.m_stateMachine.m_state = statePhase2; // sollte auch schon ehr absetzbar sein.
    sb.env.m_kinObj.getData()->getVelOverrideData().setOverrideValueUser(1.0);

    std::size_t finishCycles {};
    LOG_TEST_RESULT_S(runUntilDone(sb, finishCycles), L"\nShould finish remaining way!", JobResult::STS_CMD_FINISHED);
    LOG_TEST_RESULT_FLT(sb.env.m_vel->get(), L"\nEnd velocity must be 0!", 0.0, motion::core::STD_EPS);
    LOG_TEST_RESULT_ANY(sb.env.m_way->get() > posAtSwitch, L"\nPosition must have advanced after mode switch!");
    log(L"\n    [%ls] Finished remaining %0.6f m in %zu cycles, final way=%0.6f m",
        ipoPhase2Name, remainingWay, finishCycles, sb.env.m_way->get());
    log(L"\n    Total cycles: %zu pre + %zu brake + %zu finish = %zu  (~%.2f s)",
        PRE_CYCLES, brakeCycles, finishCycles, PRE_CYCLES + brakeCycles + finishCycles,
        (PRE_CYCLES + brakeCycles + finishCycles) * motion::core::STD_CYCLE_TIME);
    return S_OK;
  };

  // ---- Test 1: CEM_SINGLE from start: VAJ runs immediately and finishes ----
  {
    log(L"\n\n  <b>Test 1: CEM_SINGLE from start - VAJ runs immediately and finishes</b>");
    SBEnv sb;
    RETURN_TEST_RESULT_S(setupAndPrepare(sb, baseTC), L"\nSetup failed!", S_OK);

    auto& cemData = getCEMData(sb.env);
    cemData.m_stateMachine.m_state = motion::core::data::CEMState::CEM_SINGLE;

    std::size_t cycles {};
    LOG_TEST_RESULT_S(runUntilDone(sb, cycles), L"\nCEM_SINGLE should finish!", JobResult::STS_CMD_FINISHED);
    LOG_TEST_RESULT_FLT(sb.env.m_vel->get(), L"\nEnd velocity must be 0!", 0.0, motion::core::STD_EPS);
    LOG_TEST_RESULT_ANY(sb.env.m_way->get() > 0.0, L"\nPosition must have advanced!");
    log(L"\n    CEM_SINGLE finished in %zu cycles, way=%0.6f", cycles, sb.env.m_way->get());
  }

  // ---- Test 2: AUTO -> SINGLE transition at rest: VAJ takes over remaining way ----
  // Phase 1: IVAJ (AUTO mode) runs 500 cycles then brakes via override=0.
  // Phase 3: VAJ (SINGLE mode) resumes from rest and covers the remaining way.
  RETURN_TEST_RESULT_S(runTransitionTest(
    L"Test 2: AUTO -> CEM_SINGLE transition at rest: VAJ takes remaining way",
    baseTC,
    motion::core::data::CEMState::CEM_AUTOMATIC,
    motion::core::data::CEMState::CEM_SINGLE,
    L"IVAJ(AUTO)", L"VAJ(SINGLE)"), L"\nTest 2 failed!", S_OK);

  // ---- Test 3: SINGLE -> AUTO transition at rest: IVAJ takes remaining way (single zone) ----
  // Phase 1: VAJ (SINGLE mode) runs 500 cycles then brakes via override=0.
  //          ivajExecutionJobSingleStep replans the VAJ profile each cycle the override
  //          changes (hot-start from live vel/acc → deceleration to zero).
  // Phase 3: IVAJ (AUTO mode) resumes from rest and covers the remaining way.
  RETURN_TEST_RESULT_S(runTransitionTest(
    L"Test 3: SINGLE -> AUTO transition at rest: IVAJ takes remaining way",
    baseTC,
    motion::core::data::CEMState::CEM_SINGLE,
    motion::core::data::CEMState::CEM_AUTOMATIC,
    L"VAJ(SINGLE)", L"IVAJ(AUTO)"), L"\nTest 3 failed!", S_OK);

  // ---- Test 4: SINGLE -> AUTO on a half-circle path (multiple zones) ----
  // A half-circle creates multiple speed zones because the allowed path velocity
  // varies as the tangent direction rotates. Verifies that IVAJ correctly finds
  // the right zone when resuming mid-command after a SingleStep->Automatic switch.
  RETURN_TEST_RESULT_S(runTransitionTest(
    L"Test 4: SINGLE -> AUTO transition on half-circle (multi-zone)",
    halfCircleTC,
    motion::core::data::CEMState::CEM_SINGLE,
    motion::core::data::CEMState::CEM_AUTOMATIC,
    L"VAJ(SINGLE)", L"IVAJ(AUTO)"), L"\nTest 4 failed!", S_OK);

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::testFeedrateScalingFactor()
{
  log(L"\n\n<BLUE><b>Running test to check the scaling of the path velocity by the feedrate scaling factor (2D CutComp).</b></BLUE>");

  log(L"\nprepare all data...");
  TestEnv env;
  JobObjKinIVAJ jobObj;

  constexpr double VEL_CMD = 1.0;           // commanded path velocity
  constexpr double SCALING_FACTOR = 0.5;    // feedrate scaling factor

  env.m_kinFeedrateScalingFactor.set(SCALING_FACTOR);   // must be set before the job object registers its inputs
  RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);
  RETURN_TEST_RESULT_S(env.init({L"", 1.0, 0.0, 0.0, 1.0, -1.0, -1.0, {VEL_CMD, 5.0, 6.0, 42.0, 53.0}, {VEL_CMD, 5.0, 6.0, 42.0, 53.0}, LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF, false, }, this), L"\nError while init the test environment!", S_OK);
  RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);

  // the axis limits must not limit the path dynamics for this test
  env.m_axs1Cfg.setLim({-2, 2, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});
  env.m_axs2Cfg.setLim({-2, 2, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_VELOCITY_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL, ::motion::core::ipo::STD_MAX_JERK_VAL});

  std::unique_ptr<IJobList> prepList(createJobList());
  RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);

  const motion::core::IZoneMgr* zoneMgr {};
  RETURN_TEST_RESULT_S(motion::core::IZoneMgr::registerRead(&env.m_jdh, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinIVAJ::testFeedrateScalingFactor()", zoneMgr), L"\nCan't read zone manager!", JobResult::STS_OK);

  log(L"\nCheck path velocity with feedrate scaling factor %0.3f...", SCALING_FACTOR);
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);
  const motion::core::ipo::Zone* firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  RETURN_TEST_RESULT_ANY(firstZone != nullptr, L"\nNo zone found!");
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax, L"\nPath velocity must be scaled by the feedrate scaling factor!", VEL_CMD * SCALING_FACTOR, ::motion::core::math::DBL_EQL_EPS);
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_accMax, L"\nPath acceleration must not be scaled!", 5.0, ::motion::core::math::DBL_EQL_EPS);

  log(L"\nCheck path velocity with a feedrate scaling factor of zero (no scaling)...");
  env.m_kinFeedrateScalingFactor.set(0.0);
  prepList->resetJobListExecution();
  RETURN_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation!", JobResult::STS_OK);
  firstZone = zoneMgr->get()->getFirstZoneOfCmd();
  RETURN_TEST_RESULT_ANY(firstZone != nullptr, L"\nNo zone found!");
  LOG_TEST_RESULT_FLT(firstZone->m_effectiveLimits.m_velMax, L"\nPath velocity must not be scaled with a factor of zero!", VEL_CMD, ::motion::core::math::DBL_EQL_EPS);

  return S_OK;
}

HRESULT TestJobObjKinIVAJ::testBeltSyncWaitForStartBlending()
{
  log(L"\n\n<BLUE><b>Running test to check the velocity override with belt sync stop condition while blending.</b></BLUE>");

  struct TestCase
  {
    const wchar_t* m_name {};     ///< name of the test case
    bool m_publishPreCmd {};      ///< publish BlendingPreCmdJD?
    bool m_isPreCmd {};           ///< value of BlendingPreCmdJD
    bool m_recursiveCall {};      ///< is the command called recursively?
    bool m_stopCondition {};      ///< is BELT_SYNC_WAIT_FOR_START set?
    double m_expVelFactor {};     ///< expected velocity override factor
  };

  const std::vector<TestCase> testCases {
    // name                                                 publishPreCmd isPreCmd recursive stopCond expVelFactor
    {L"1 no stop condition",                                false,        false,   false,    false,   0.8},
    {L"2 stop condition, no blending",                      false,        false,   false,    true,    0.0},
    {L"3 stop condition, no blending, recursive",           false,        false,   true,     true,    0.0},
    {L"4 stop condition, pre cmd, not recursive",           true,         true,    false,    true,    0.0},
    {L"5 stop condition, pre cmd flag false, recursive",    true,         false,   true,     true,    0.0},
    {L"6 stop condition, pre cmd, recursive",               true,         true,    true,     true,    0.8},
    {L"7 no stop condition, pre cmd, recursive",            true,         true,    true,     false,   0.8},
  };

  constexpr double VEL_CMD_MAX = 1.0;
  constexpr double OVERRIDE = 0.8;
  constexpr auto BELT_SYNC_COND = motion::core::data::KinVelStopCondition::BELT_SYNC_WAIT_FOR_START;

  for (const auto& test : testCases)
  {
    log(L"\n\tRunning test case: %ls ...", test.m_name);
    TestEnv env;
    JobObjKinIVAJ jobObj;
    motion::core::BlendingPreCmdJD isBlendingPreCmd {test.m_isPreCmd};

    RETURN_TEST_RESULT_S(jobObj.registerOutputs(&env.m_jdh), L"\nGot error!", JobResult::STS_OK);
    RETURN_TEST_RESULT_S(env.init({L"", 0.8, 0.0, 0.0, OVERRIDE, 1.0, -1.0, {VEL_CMD_MAX, 0.5, 0.6, 1.2, 1.4}, {VEL_CMD_MAX, 0.5, 0.6, 1.2, 1.4}, LINE_30_DEGREES, AxsCfgModeEnum::NO_RED_CONF}, this), L"\nError while init the test environment!", S_OK);
    if (test.m_publishPreCmd)
    {
      RETURN_TEST_RESULT_S(motion::core::BlendingPreCmdJD::registerPublish(&env.m_jdh, &SectionNameList::g_cmdData, "TestJobObjKinIVAJ", &isBlendingPreCmd), L"\nCan't register output for test!", JobResult::STS_OK);
    }
    RETURN_TEST_RESULT_S(jobObj.registerInputs(&env.m_jdh), L"\nGot error while registering inputs!", JobResult::STS_OK);

    std::unique_ptr<IJobList> prepList(createJobList());
    RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(prepList.get(), JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nExpected success!", JobResult::STS_OK);
    LOG_TEST_RESULT(prepList->runAllJobs(), L"\nError within preparation jobList!", JobResult::STS_OK);
    std::unique_ptr<IJobList> execList(createJobList());
    RETURN_TEST_RESULT_S(jobObj.addJobsToJoblist(execList.get(), JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nExpected success!", JobResult::STS_OK);

    // init ipo mockups to get getActCmdVelocity()
    std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
    auto ipoIVAJ = std::make_unique<TestIpoIVAJ>();
    ipoIVAJ->setReturn(motion::core::ipo::IpoResult::STS_OK);
    static_cast<TestIIpo*>(mockIIpo.get())->setIpoIVAJ(ipoIVAJ);
    jobObj.setIpoForTesting(mockIIpo);
    jobObj.getIpoForTesting()->setCmdMaxVelocity(VEL_CMD_MAX);

    if (test.m_recursiveCall)
    {
      env.m_cmd.setRecursiveCall();
    }
    auto& velOvr = env.m_kinObj.getData()->getVelOverrideData();
    velOvr.setInternalStopCondition(BELT_SYNC_COND, test.m_stopCondition);

    LOG_TEST_RESULT(execList->runAllJobs(), L"\nError within execution jobList!", JobResult::STS_OK);
    LOG_TEST_RESULT_FLT(jobObj.getIpoForTesting()->getActCmdVelocity(), L"\nNot the expected command velocity from ipo!", test.m_expVelFactor * VEL_CMD_MAX, ::motion::core::STD_EPS);
    LOG_TEST_RESULT(velOvr.getInternalStopCondition(BELT_SYNC_COND), L"\nStop condition must not be changed by the job object!", test.m_stopCondition);
  }

  return S_OK;
}

