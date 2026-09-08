/// @file
///
/// This file is part of the motion library and implements the unit test for a job object for
/// detection and handling of singularities caused by the kinematics MCS transformation.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/T8Mvsw">https://inside-docupedia.bosch.com/confluence/x/T8Mvsw</a>
///
/// @copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include "stdafx.h"

#include "geometry/job_obj_kin_singularity.h"
#include "test_job_obj_kin_singularity.h"
#include "motion/jobs/ext_dep_mgr.h"

#include "motion/jobs/helper/jobdata_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/result_helper.h"
#include "motion/kinematics/interface/euler_angle.h"

#include "common/geo_joblist_helper.h"


REGISTER_TEST(TestJobObjKinSingularity);
REGISTER_TEST_TO_GROUP(TestJobObjKinSingularity, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinSingularity, AutoTest);

using namespace motion::core;


#define RETURN_FAILED(exp,comment) \
  {\
    std::uint32_t status = static_cast<std::uint32_t>(exp);\
    if (test::statusFailed(status))\
    {\
      const std::wstring wComment(comment);\
      test->error(L"\n%ls:%d %ls (result = %#010x).",LITERALWIDECHAR(__FILE__),__LINE__, wComment.c_str(), status);\
      return;\
    }\
  }

const std::vector<TestJobObjKinSingularity::SyntheticTestData> TestJobObjKinSingularity::s_testData {
  //name                        exp.Singularity  exp.MinIpoPos   exp.MaxIpoPos    plot?
  {L"Detect any singularity", true, 0.0, 1.0, false,
    {std::numeric_limits<double>::min(), std::numeric_limits<double>::min(), std::numeric_limits<double>::min()}, // expected pos range
    {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()},
    0, motion::core::MAX_AXES_PER_KIN - 1, // expected most dominant axis range
  },
  {L"Detect first singularity", true, 0.199, 0.201, false,
    {0.199, 2 * 0.199, 3 * 0.199}, {0.201, 2 * 0.201, 3 * 0.201}, // expected pos range, values derived from TestGeometryReadWrite::getGeoKinPoseFromIpoParam()
    2, 2 // expected most dominant axis range, values derived from TestJobObjKinSingularity::TestCmd::runGeometryJobList(ipoLength = 0.199)
  },
  {L"Detect first singularity - no modulo axis", true, 0.199, 0.201, false,
    {0.199, 2 * 0.199, 3 * 0.199}, {0.201, 2 * 0.201, 3 * 0.201}, // expected pos range, values derived from TestGeometryReadWrite::getGeoKinPoseFromIpoParam()
    2, 2, // expected most dominant axis range, values derived from TestJobObjKinSingularity::TestCmd::runGeometryJobList(ipoLength = 0.199)
    0,    // detail error code
    KinAxsCfgCases::NO_MODULO_AXIS
  },
  {L"Detect first singularity - modulo axis (100)", true, 0.199, 0.201, false,
    {0.199, 2 * 0.199, 3 * 0.199}, {0.201, 2 * 0.201, 3 * 0.201}, // expected pos range, values derived from TestGeometryReadWrite::getGeoKinPoseFromIpoParam()
    2, 2, // expected most dominant axis range, values derived from TestJobObjKinSingularity::TestCmd::runGeometryJobList(ipoLength = 0.199)
    0,    // detail error code
    KinAxsCfgCases::MODULO_AXIS_100
  },
  {L"Detect first singularity - modulo axis (x)", true, 0.25, 0.251, false,
    {0.25, 2 * 0.25, 3 * 0.25}, {0.251, 2 * 0.251, 3 * 0.251}, // expected pos range, values derived from TestGeometryReadWrite::getGeoKinPoseFromIpoParam()
    3, 3, // expected most dominant axis range, values derived from TestJobObjKinSingularity::TestCmd::runGeometryJobList(ipoLength = 0.250)
    0,    // detail error code
    KinAxsCfgCases::MODULO_AXIS_X
  },
};

HRESULT TestJobObjKinSingularity::doTest()
{
  HRESULT res = S_OK;

  res |= testErrors();
  res |= testMisc();
  res |= testSingularityDetection();
  res |= testSingularityDetectionNoDetectionForEpsZero();
  res |= testSingularityDetection_GetGeoIpoLength_failure();
  res |= testHandleSingularity();
  res |= testSuppressSingularityDetection();

  log(L"\n");
  return res;
}

HRESULT TestJobObjKinSingularity::testErrors()
{
  log(L"\n\n<BLUE><b>------- Test some failing calls -------</b></BLUE>");

  job::JobObjKinSingularity jo;

  {
    auto helper = std::make_unique<test::JobDataHelper>();
    std::vector<test::JobListTestData> testCases {
      {job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION, job::JobResult::ERR_JOBLIST_IS_EMPTY},
      {job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION, job::JobResult::ERR_JOBLIST_IS_EMPTY},
      {job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION, job::JobResult::STS_OK},
      {job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY, job::JobResult::ERR_JOBLIST_IS_EMPTY},
      {job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT, job::JobResult::ERR_JOBLIST_IS_EMPTY},
      {job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO, job::JobResult::ERR_JOBLIST_IS_EMPTY},
      {job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO, job::JobResult::ERR_JOBLIST_IS_EMPTY},
      {job::JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT, job::JobResult::ERR_JOBLIST_IS_EMPTY},
    };
    LOG_TEST_RESULT(helper->testAddJobsToJoblist(this, jo, testCases), L"\nError in test of addJobsToJoblist()!", S_OK);
  }


  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jo.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.",
                  job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jo.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.",
                  job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    test::MockJobDataHandler handler;

    log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(jo.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.",
                    job::JobResult::ERR_DATA_NEVER_WRITTEN);
  }

  // register outputs test cases
  {
    test::MockJobDataHandler handler;
    log(L"\nTry run registerOutputs() for the first time (should return STS_OK)...");
    LOG_TEST_RESULT(jo.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

    log(L"\nTry run registerOutputs() for the first time (should return ERR_DATA_DOUBLE_WRITE)...");
    LOG_TEST_RESULT(jo.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.",
                    job::JobResult::ERR_DATA_DOUBLE_WRITE);
  }

  return S_OK;
}

HRESULT TestJobObjKinSingularity::testMisc()
{
  log(L"\n\n<BLUE><b>------- Test some misc method calls -------</b></BLUE>");

  job::JobObjKinSingularity jo;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  LOG_TEST_RESULT(jo.setJobData(nullptr), L"JobObject should return STS_OK.", job::JobResult::STS_OK);
  log(L"\nTry run getJobData() should always return nullptr...");
  LOG_TEST_RESULT_PTR(jo.getJobData(), L"JobObject should return nullptr.", nullptr);

  log(L"\nTry run checkParameter() with nullptr should always return STS_OK...");
  LOG_TEST_RESULT(jo.checkParameter(nullptr, nullptr), L"JobObject should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run createNew()...");
  auto dummy = jo.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  LOG_TEST_RESULT_STRING(jo.getID(), L"getID() returned wrong ID for JobObjKinSingularity",
                         "motion::core::job::JobObjKinSingularity");

  log(L"\nTry run getJobString()...");
  auto jobStr = jo.getJobString();
  log(L"received: \'%ls' ...", test::StringHelper::utf8ToWide(jobStr).c_str());
  LOG_TEST_RESULT_STRING(jobStr, L"getJobString() should return an empty string for JobObjKinSingularity", "");

  log(L"\nTry run copyToInsertCmd()...");
  LOG_TEST_RESULT(jo.copyToInsertCmd(), L"copyToInsertCmd() should return FALSE for JobObjKinSingularity", false);

  return S_OK;
}

HRESULT TestJobObjKinSingularity::testSingularityDetection()
{
  log(L"\n\n<BLUE><b>------- Test singularity detection -------</b></BLUE>");

  for (const auto& s_test_data : s_testData)
  {
    auto env = std::make_unique<TestEnv<false>>(this);
    test::MockAxsCfg axsCfg;
    if (s_test_data.m_kinAxsCfgCase != KinAxsCfgCases::NULL_PTR)
    {
      env->m_axsCfg.getRef().m_axsCfg[2] = &axsCfg;
      switch (s_test_data.m_kinAxsCfgCase)
      {
        case KinAxsCfgCases::NO_MODULO_AXIS: [[fallthrough]];
        default:
          axsCfg.setAxisModulo(false);
          break;

        case KinAxsCfgCases::MODULO_AXIS_100:
          axsCfg.setAxisModulo(true);
          axsCfg.setAxisModuloValue(100.0);
          break;

        case KinAxsCfgCases::MODULO_AXIS_X:
          axsCfg.setAxisModulo(true);
          axsCfg.setAxisModuloValue(159.761237 - 19.936546);   // set the modulo value exactly to the difference of the positions before and after the modulo gap
          break;
      }
    }

    log(L"\n\nRunning testcase <BLUE>%s</BLUE> ...", s_test_data.m_name);

    job::JobResult jobresult = env->m_prepJobList.runJobsBySecSeq(job::SectionNameList::g_singularityDetect.getID());
    LOG_TEST_RESULT(jobresult, L"\nExpect no error when running all jobs", job::JobResult::STS_OK);
    const FirstKinSingularity* first_kin_singularity {};
    FirstKinSingularity::readWhenAvailable(&env->m_handler, &job::SectionNameList::g_singularityDetect,
                                           job::SectionMatchMode::MATCH_SECTION_EXACT, first_kin_singularity);
    cmd::FirstKinSingularityT singularityData = first_kin_singularity->get();
    LOG_TEST_RESULT_ANY(singularityData.m_valid == s_test_data.expectedSingularity, L"Expected result of singularity detection to match testdefinition");
    LOG_TEST_RESULT_ANY(singularityData.m_ipoLength >= s_test_data.m_expectedMinIpoPos, L"Detected Singularity is left of MinIpo");
    LOG_TEST_RESULT_ANY(singularityData.m_ipoLength <= s_test_data.m_expectedMaxIpoPos, L"Detected Singularity is right of MaxIpo");
    log(L"\n\tstatistics: did %d calls to runGeometryJobList()", env->m_cmd.m_numGeometryJoblistCalls);
    if (singularityData.m_valid)
    {
      log(L"\n Detected singularity at ipo %f (+/- %f); ipo length of whole path is %f", singularityData.m_ipoLength,
          singularityData.m_ipoPrecision, env->m_cmd.getIpoLength());

      // Check kinematics pose at singularity
      LOG_TEST_RESULT_ANY(
        singularityData.m_kinPose.m_pose.m_pos.cwiseGreaterOrEqual(cmd::PositionT(s_test_data.m_expectedMinPos.data())).all()
        && singularityData.m_kinPose.m_pose.m_pos.cwiseLessOrEqual(cmd::PositionT(s_test_data.m_expectedMaxPos.data())).all(),
        L"KinPose at singularity does not match expected position");

      env->m_cmd.runGeometryJobList(singularityData.m_ipoLength);
      const double* singularityAxes = env->m_geoPos.get().m_axes;
      log(L"\n\t Singularity is at: ");
      for (int i = 0; i < 6; i++)
      {
        log(L" %f,", singularityAxes[i]);
      }

      env->m_cmd.runGeometryJobList(singularityData.m_ipoLength - singularityData.m_ipoPrecision);
      log(L"\n\t Singularity before: ");
      for (int i = 0; i < 6; i++)
      {
        log(L" %f,", singularityAxes[i]);
      }

      env->m_cmd.runGeometryJobList(singularityData.m_ipoLength + singularityData.m_ipoPrecision);
      log(L"\n\t Singularity after: ");
      for (int i = 0; i < 6; i++)
      {
        log(L" %f,", singularityAxes[i]);
      }

      // Check most dominant axis
      LOG_TEST_RESULT_ANY(singularityData.m_mostDominantAxis >= s_test_data.expectedMinMostDominantAxis
                          && singularityData.m_mostDominantAxis <= s_test_data.expectedMaxMostDominantAxis,
                          L"Calculated most dominant axis does not match the one stored in singularity data");
    }
    else
    {
      log(L"\nNo singularity detected; checked ipo-length of %f in segments of length %f ", env->m_cmd.getIpoLength(),
          singularityData.m_ipoPrecision);
    }


    if (s_test_data.m_plot
        || s_test_data.expectedSingularity != singularityData.m_valid)
    {
      log(L"\n");
      test::DynamicsHelper helper(this);
      double ipoResolution = 0.0005;
      auto acsPositions = env->m_cmd.calculateAcsPositionsForMovement(ipoResolution);
      for (int i = 0; i < 6; ++i)
      {
        std::wstringstream ws;
        ws << "Ipo - Axis " << i << "; ipo-resolution: " << ipoResolution;
        helper.plotArrayXY(acsPositions.ipoValues.data, acsPositions.acsValues[i].data, ws.str().c_str());

        //// Use extended plot if wanted: Plot trajectory for each axis
        //std::vector<double> vel;
        //std::vector<double> acc;
        //std::vector<double> jrk;
        //helper.differentiate(acsPositions.acsValues[i].data, vel, acc, jrk, ipoResolution);
        //log(L"\n");
        //log(ws.str().c_str());
        //helper.plotTrajectory(acsPositions.acsValues[i].data, vel, acc, jrk, ipoResolution);
      }
    }

    env.reset();
  }
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testSingularityDetectionNoDetectionForEpsZero()
{
  auto env = std::make_unique<TestEnv<false>>(this);
  log(L"\n\n<BLUE><b>------- Test for no singularity detection if EPS is configured to 0 -------</b></BLUE>");
  log(L"\n\n<BLUE>Testcase: Existing singularity does not get reported...</BLUE>");
  env.get()->m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, 0.0);
  auto testCaseWithSingularity = s_testData[0];
  LOG_TEST_RESULT_ANY(testCaseWithSingularity.expectedSingularity == true, L"This Test must be run with a testcase where a singularity is expected!");
  job::JobResult jobresult = env->m_prepJobList.runJobsBySecSeq(job::SectionNameList::g_singularityDetect.getID());
  LOG_TEST_RESULT(jobresult, L"\nExpect no error when running detection jobs", job::JobResult::STS_OK);
  const FirstKinSingularity* first_kin_singularity {};
  FirstKinSingularity::readWhenAvailable(&env->m_handler, &job::SectionNameList::g_singularityDetect,
                                         job::SectionMatchMode::MATCH_SECTION_EXACT, first_kin_singularity);
  cmd::FirstKinSingularityT singularityData = first_kin_singularity->get();
  LOG_TEST_RESULT_ANY(singularityData.m_valid == false, L"Expect to detect no singularity (because SINGULARITY_EPS is configured to zero)");

  env.reset();
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity()
{
  log(L"\n\n<BLUE><b>------- Test singularity handling -------</b></BLUE>");

  HRESULT result = S_OK;
  result |= testHandleSingularity_SingularityHandlingDisabled();
  result |= testHandleSingularity_NoSingularity();
  result |= testHandleSingularity_DoNotHandle();
  result |= testHandleSingularity_IpoPrecision_failure();
  result |= testHandleSingularity_GetGeoIpoLength_failure();
  result |= testHandleSingularity_findMaxDeviation_runGeometryJobList_failure1();
  result |= testHandleSingularity_findMaxDeviation_runGeometryJobList_failure2();
  result |= testHandleSingularity_findMaxDeviation_getGeoKinPoseFromIpoParam_failure();
  result |= testHandleSingularity_findMaxDeviation_runFwdTrafoJobList_GENERAL_ERROR();
  result |= testHandleSingularity_findMaxDeviation_runFwdTrafoJobList_POS_LIMIT_EXCEEDED();
  result |= testHandleSingularity_getGeoKinPoseFromIpoParam_failure();
  result |= testHandleSingularity_getAcsPosAtIpo_failure();
  result |= testHandleSingularity_splitKinCmd_failure();
  result |= testHandleSingularity_setGeoKinPoseEnd_failure();
  result |= testHandleSingularity_insertNewKinCmd_failure();
  result |= testHandleSingularity_maxDeviation_failure();
  result |= testHandleSingularity_maxDeviation_success();
  result |= testHandleSingularity_endWithMoveLin();
  result |= testHandleSingularity_endWithMoveDirect();
  result |= testGeoJobListHelperCallGeoJobList();

  return result;
}

HRESULT TestJobObjKinSingularity::testSuppressSingularityDetection()
{
  log(L"\n\n<BLUE><b>------- Test suppressSingularityDetection functionality -------</b></BLUE>");

  log(L"\n\n<BLUE>Testcase: Suppress singularity detection WITH flag (should NOT detect singularity)...</BLUE>");
  {
    auto env = std::make_unique<TestEnv<false>>(this);

    // Now register the suppress flag
    SuppressSingularityDetectionJD* suppressFlag;
    RETURN_TEST_FAILED(SuppressSingularityDetectionJD::registerReadMutable(&env->m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testSuppressSingularityDetection()", suppressFlag), L"\nCan't register suppress flag!");
    suppressFlag->set(true);

    job::JobResult jobresult = env->m_prepJobList.runJobsBySecSeq(job::SectionNameList::g_singularityDetect.getID());
    LOG_TEST_RESULT(jobresult, L"\nExpect no error when running detection jobs with suppression", job::JobResult::STS_OK);

    const FirstKinSingularity* firstKinSingularity {};
    FirstKinSingularity::readWhenAvailable(&env->m_handler, &job::SectionNameList::g_singularityDetect, job::SectionMatchMode::MATCH_SECTION_EXACT, firstKinSingularity);
    cmd::FirstKinSingularityT singularityData = firstKinSingularity->get();
    LOG_TEST_RESULT_ANY(singularityData.m_valid == false, L"Expected NO singularity detection when suppression flag is set");

    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }

  log(L"\n\n<BLUE>Testcase: WITHOUT suppress flag (should detect singularity normally)...</BLUE>");
  {
    auto env = std::make_unique<TestEnv<false>>(this);

    job::JobResult jobresult = env->m_prepJobList.runJobsBySecSeq(job::SectionNameList::g_singularityDetect.getID());
    LOG_TEST_RESULT(jobresult, L"\nExpect no error when running detection jobs", job::JobResult::STS_OK);

    const FirstKinSingularity* firstKinSingularity {};
    FirstKinSingularity::readWhenAvailable(&env->m_handler, &job::SectionNameList::g_singularityDetect, job::SectionMatchMode::MATCH_SECTION_EXACT, firstKinSingularity);
    cmd::FirstKinSingularityT singularityData = firstKinSingularity->get();
    LOG_TEST_RESULT_ANY(singularityData.m_valid == true, L"Expected singularity detection to match test definition when no suppression");

    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }

  log(L"\n\n<BLUE>Testcase: Suppress flag set to FALSE (should detect singularity)...</BLUE>");
  {
    auto env = std::make_unique<TestEnv<false>>(this);

    // Register suppress flag with false value
    SuppressSingularityDetectionJD* suppressFlag;
    RETURN_TEST_FAILED(SuppressSingularityDetectionJD::registerReadMutable(&env->m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testSuppressSingularityDetection()", suppressFlag), L"\nCan't register suppress flag!");
    suppressFlag->set(false);

    job::JobResult jobresult = env->m_prepJobList.runJobsBySecSeq(job::SectionNameList::g_singularityDetect.getID());
    LOG_TEST_RESULT(jobresult, L"\nExpect no error when running detection jobs", job::JobResult::STS_OK);

    const FirstKinSingularity* firstKinSingularity {};
    FirstKinSingularity::readWhenAvailable(&env->m_handler, &job::SectionNameList::g_singularityDetect, job::SectionMatchMode::MATCH_SECTION_EXACT, firstKinSingularity);
    cmd::FirstKinSingularityT singularityData = firstKinSingularity->get();
    LOG_TEST_RESULT_ANY(singularityData.m_valid == true, L"Expected singularity detection when suppress flag is explicitly false");

    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }

  log(L"\n\n<BLUE>Testcase: Suppress flag with SINGULARITY_EPS = 0 (should NOT detect)...</BLUE>");
  {
    auto env = std::make_unique<TestEnv<false>>(this);

    // Set SINGULARITY_EPS to 0 (another way to disable detection)
    env->m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, 0.0);

    // Also set suppress flag to true
    SuppressSingularityDetectionJD* suppressFlag;
    RETURN_TEST_FAILED(SuppressSingularityDetectionJD::registerReadMutable(&env->m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testSuppressSingularityDetection()", suppressFlag), L"\nCan't register suppress flag!");
    suppressFlag->set(true);

    job::JobResult jobresult = env->m_prepJobList.runJobsBySecSeq(job::SectionNameList::g_singularityDetect.getID());
    LOG_TEST_RESULT(jobresult, L"\nExpect no error when running detection jobs", job::JobResult::STS_OK);

    const FirstKinSingularity* firstKinSingularity {};
    FirstKinSingularity::readWhenAvailable(&env->m_handler, &job::SectionNameList::g_singularityDetect, job::SectionMatchMode::MATCH_SECTION_EXACT, firstKinSingularity);
    cmd::FirstKinSingularityT singularityData = firstKinSingularity->get();
    LOG_TEST_RESULT_ANY(singularityData.m_valid == false, L"Expected NO singularity detection with both SINGULARITY_EPS=0 and suppress flag");

    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }

  return S_OK;
}

template<bool ValueBased>
TestJobObjKinSingularity::TestEnv<ValueBased>::TestEnv(TestJobObjKinSingularity* test)
{
  m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, 0.01);
  RETURN_FAILED(IObjPtr::registerPublish(&m_handler, &motion::core::job::SectionNameList::g_objData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_iObjPtr), L"\nCan't register output");
  RETURN_FAILED(IGeometryReadWritePtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_iGeoIfPtr), L"\nCan't register output");
  RETURN_FAILED(KinematicsPos::registerPublish(&m_handler, &job::SectionNameList::g_getCmdStartPos, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_geoPos), L"\nCan't register output");
  RETURN_FAILED(ICmdPtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_iCmd), L"\nCan't register output");
  RETURN_FAILED(IInsertCmdHelperPtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_insCmdHlpPtr), L"\nCan't register output");
  RETURN_FAILED(ISplitCmdHelperPtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_splitCmdHlpPtr), L"\nCan't register output");
  RETURN_FAILED(KinAxsCfg::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_axsCfg), L"\nCan't register output");
  RETURN_FAILED(ObjKinCfg::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_kinCfg), L"\nCan't register output");

  RETURN_FAILED(m_jobObjKinSing.addJobsToJoblist(&m_prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");
  RETURN_FAILED(m_jobObjKinSing.registerOutputs(&m_handler), L"\nCan't register outputs!");
  RETURN_FAILED(m_jobObjKinSing.registerInputs(&m_handler), L"\nCan't register inputs!");

  m_dia = static_cast<test::MockDia*>(m_kinObj.toIObj()->getDiagnosis());
  m_cmd.setFrame(&m_cmdFrame);

  if constexpr (!ValueBased)
  {
    m_cmd.m_geoPos = &m_geoPos;

    m_cmd.initialize();
    m_geoRW.setIpoLength(m_cmd.getIpoLength());

    //set actual start position using Mock::runGeometryJobList
    m_cmd.runGeometryJobList(0.0);
    m_cmd.m_numGeometryJoblistCalls = 0;
  }
  else
  {
    m_cmd.m_geoPos = &m_geoPos;
    m_insCmdHlp.m_geoRWPtr.set(&m_moveDirectGeoRW);
  }
}

template<bool ValueBased>
TestJobObjKinSingularity::TestEnv<ValueBased>::~TestEnv()
{
  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(nullptr);
}


motion::core::job::JobResult TestJobObjKinSingularity::TestCmd::runGeometryJobList(double curIpolength)
{
  using motion::core::joint_trafo::JntTrafoResult;
  using motion::core::job::JobResult;
  m_numGeometryJoblistCalls++;

  auto scaledSigmoid = [] (double x, double xOffset, double smoothening)
  {
    double expArg = std::min(100.0, -((x - xOffset) * smoothening));
    return 180.0 / (1.0 + std::exp(expArg));
  };

  auto axsRef = m_geoPos->getRef().m_axes;
  axsRef[0] = scaledSigmoid(curIpolength, 0.100, 500.0);
  axsRef[1] = scaledSigmoid(curIpolength, 0.150, 1000.0);
  axsRef[2] = scaledSigmoid(curIpolength, 0.200, 10000.0);
  axsRef[3] = scaledSigmoid(curIpolength, 0.250, 15000.0);
  axsRef[4] = scaledSigmoid(curIpolength, 0.350, 20000.0);
  axsRef[5] = scaledSigmoid(curIpolength, 0.400, 25000.0);

  return m_geometryJLResult;
}

motion::core::job::JobResult TestJobObjKinSingularity::TestCmd::runFwdTrafoJobList(const motion::core::cmd::KinPose& /*inputPos*/, motion::core::cmd::KinPose& /*outputPos*/, motion::core::cmd::CoordSys /*inCOS*/, motion::core::cmd::CoordSys /*outCOS*/)
{
  return job::JobResult::STS_OK;
}


void TestJobObjKinSingularity::TestCmd::initialize()
{
  m_ipoLength = 0.5;
}

TestJobObjKinSingularity::TestCmd::PlotData TestJobObjKinSingularity::TestCmd::calculateAcsPositionsForMovement(double ipoDelta)
{
  PlotData returnvalues;

  for (double curIpo = 0.0; curIpo < m_ipoLength; curIpo += ipoDelta)
  {
    returnvalues.ipoValues.data.emplace_back(curIpo);

    this->runGeometryJobList(curIpo);
    double* curAcs = m_geoPos->getRef().m_axes;
    for (size_t acsIndex = 0; acsIndex < motion::core::MAX_AXES_PER_KIN; acsIndex++)
    {
      returnvalues.acsValues[acsIndex].data.emplace_back(curAcs[acsIndex]);
    }
  }
  return returnvalues;
}

motion::core::job::JobResult test::JobObjKinSingularity::mockups::value_based::ValueBasedGeoRW::getGeoKinPoseFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& kinPose, ::motion::core::job::PathReference)
{
  m_getGeoKinPoseFromIpoParamMock.addInputValue(ipoParam);
  kinPose = m_getGeoKinPoseFromIpoParamMock.nextOutput();
  return m_getGeoKinPoseFromIpoParamMock.nextResult();
}

::motion::core::job::JobResult test::JobObjKinSingularity::mockups::value_based::ValueBasedGeoRW::setGeoKinPoseStart(const ::motion::core::cmd::KinPose& newKinPose)
{
  m_setGeoKinPoseStartMock.addInputValue(newKinPose);
  return m_setGeoKinPoseStartMock.nextResult();
}

::motion::core::job::JobResult test::JobObjKinSingularity::mockups::value_based::ValueBasedGeoRW::setGeoKinPoseEnd(const::motion::core::cmd::KinPose& newKinPose)
{
  m_setGeoKinPoseEndMock.addInputValue(newKinPose);
  return m_setGeoKinPoseEndMock.nextResult();
}

::motion::core::job::JobResult test::JobObjKinSingularity::mockups::value_based::ValueBasedGeoRW::getGeoIpoLength(double& ipoLength)
{
  ipoLength = m_getGeoIpoLengthMock.nextOutput();
  return m_getGeoIpoLengthMock.nextResult();
}

motion::core::cmd::CmdResult test::JobObjKinSingularity::mockups::value_based::TestInsertCmdHelper::insertNewKinCmd(const motion::core::cmd::ICmd* /*parentCmd*/, motion::core::cmd::kin::KinCmdType cmdType, const motion::core::IContainer& cmdDataContainer, const motion::core::cmd::kin::IKinCmd** /*kinCmd*/, const motion::core::IGeometryReadWritePtr** pathGeometryInterface, const motion::core::job::SectionID /*sectId*/, bool /*setOtherParentID*/)
{
  motion::core::cmd::kin::KinCmdType tmp = cmdType;
  auto moveData = std::make_shared<motion::core::cmd::kin::KinCmdMoveDataEx>(static_cast<const motion::core::cmd::kin::KinCmdMoveDataEx&>(cmdDataContainer));
  *pathGeometryInterface = &m_geoRWPtr;
  m_insertNewKinCmdMock.addInputValue(std::make_pair(std::move(tmp), std::move(moveData)));
  return m_insertNewKinCmdMock.nextResult();
}

  ::motion::core::cmd::CmdResult test::JobObjKinSingularity::mockups::value_based::TestSplitCmdHelper::splitKinCmd(::motion::core::cmd::kin::IKinCmd& /*parentCmd*/, double ipoLengthSplitPos, ::motion::core::cmd::kin::IKinCmd** childCmd, const::motion::core::IGeometryReadWritePtr** /*childGeometryInterface*/, const::motion::core::job::SectionID /*sectId*/, bool /*setOtherParentID*/)
{
  m_splitKinCmdMock.addInputValue(ipoLengthSplitPos);
  if (childCmd)
  {
    *childCmd = &m_childCmd;
  }
  return m_splitKinCmdMock.nextResult();
}

motion::core::job::JobResult test::JobObjKinSingularity::mockups::value_based::ValueBasedTestCmd::runGeometryJobList(double curIpolength)
{
  m_runGeometryJobListMock.addInputValue(curIpolength);
  auto axisValues = m_runGeometryJobListMock.nextOutput();
  std::copy(axisValues.begin(), axisValues.end(), std::begin(m_geoPos->getRef().m_axes));
  return m_runGeometryJobListMock.nextResult();
}

motion::core::job::JobResult test::JobObjKinSingularity::mockups::value_based::ValueBasedTestCmd::runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/, motion::core::cmd::CoordSys /*outCOS*/)

{
  m_runFwdTrafoJobListMock.addInputValue(inputPos);
  outputPos = m_runFwdTrafoJobListMock.nextOutput();
  return m_runFwdTrafoJobListMock.nextResult();
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_SingularityHandlingDisabled()
{
  using motion::core::job::JobResult;

  TestEnv<false> env(this);
  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_HANDLING_ENABLED, false);
  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, 0.01);
  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_ipoLength = 0.2;
  firstKinSingularityRef.m_kinPose.m_pose.m_pos = motion::core::cmd::PositionT(0.19, 0.38, 0.57);
  firstKinSingularityRef.m_mostDominantAxis = 2;
  env.m_geoRW.setIpoLength(1);
  env.m_kinObj.setKinAxsNames({"AX0", "AX1", "AX2", "AX3", "AX4", "AX5"});
  env.m_kinObj.setKinAxsMeanings({motion::core::KinAxsMeaning::MAIN_AXIS_X,
                                 motion::core::KinAxsMeaning::MAIN_AXIS_Y,
                                 motion::core::KinAxsMeaning::MAIN_AXIS_Z,
                                 motion::core::KinAxsMeaning::MAIN_AXIS_A,
                                 motion::core::KinAxsMeaning::MAIN_AXIS_B,
                                 motion::core::KinAxsMeaning::MAIN_AXIS_C});

  JobResult expectedResult = JobResult::ERR_SINGULARITY;
  constexpr int expectedMainDia = MAIN_DIAG_MOTION_CORE_F2_SINGULARITY_HANDLING;
  constexpr int expectedDetailedDia = DETAILED_DIAG_SINGULARITY_DISABLED_BY_CFG;
  std::string expectedDominantAxisName = "AX2";
  std::string expectedSingularityPosition = "Pos: 0.19m, 0.38m, 0.57m";

  log(L"\n\n<BLUE>Testcase: SingularityHandlingDisabled... </BLUE>");

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  LOG_TEST_RESULT_ANY(env.m_dia->getMainDiagCode() == expectedMainDia, L"the main diagnosis was wrong");
  LOG_TEST_RESULT_ANY(env.m_dia->getDetailedDiagCode() == expectedDetailedDia, L"the detailed diagnosis was wrong");
  LOG_TEST_RESULT_ANY(env.m_dia->getDescription().find(expectedDominantAxisName) != std::string::npos, L"the description does not contain the correct dominant axis");
  LOG_TEST_RESULT_ANY(env.m_dia->getDescription().find(expectedSingularityPosition) != std::string::npos, L"the description does not contain the correct singularity position");

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_NoSingularity()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = false;

  JobResult expectedResult = JobResult::STS_OK;

  log(L"\n\n<BLUE>Testcase: NoSingularity... </BLUE>");

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_DoNotHandle()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doHandle = false;

  JobResult expectedResult = JobResult::STS_OK;

  log(L"\n\n<BLUE>Testcase: DoNotHandle... </BLUE>");

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_IpoPrecision_failure()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);

  constexpr double singularityEpsilon = 0.1;

  constexpr int expectedMainDia = MAIN_DIAG_MOTION_CORE_F2_CMDKIN_MOVE;
  constexpr int expectedDetailedDia = DETAILED_DIAG_SINGULARITY_TOO_LARGE;

  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_ipoPrecision = 0.2;

  JobResult expectedResult = JobResult::ERR_SINGULARITY;

  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, singularityEpsilon);

  log(L"\n\n<BLUE>Testcase: Ipo Precision error... </BLUE>");

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  LOG_TEST_RESULT_ANY(env.m_dia->getMainDiagCode() == expectedMainDia, L"the main diagnosis was wrong");
  LOG_TEST_RESULT_ANY(env.m_dia->getDetailedDiagCode() == expectedDetailedDia, L"the detailed diagnosis was wrong");

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_GetGeoIpoLength_failure()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);

  constexpr int expectedMainDia = MAIN_DIAG_MOTION_CORE_F2_CMDKIN_GENERAL;
  constexpr int expectedDetailedDia = DETAILED_DIAG_GENERAL_ERROR;

  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_DATA_NOT_EXIST;

  log(L"\n\n<BLUE>Testcase: getGeoIpoLength error... </BLUE>");

  env.m_geoRW.m_getGeoIpoLengthMock.addResultValue(JobResult::ERR_DATA_NOT_EXIST);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  LOG_TEST_RESULT_ANY(env.m_dia->getMainDiagCode() == expectedMainDia, L"the main diagnosis was wrong");
  LOG_TEST_RESULT_ANY(env.m_dia->getDetailedDiagCode() == expectedDetailedDia, L"the detailed diagnosis was wrong");

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_findMaxDeviation_runGeometryJobList_failure1()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  log(L"\n\n<BLUE>Testcase: findMaxDeviation: runGeometryJobList failure for start ipo... </BLUE>");
  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  env.m_cmd.m_runGeometryJobListMock.addResultValue(JobResult::ERR_DATA_DOUBLE_WRITE);
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());
  LOG_TEST_RESULT(jobResult, L"\nThe jobresult was wrong.", JobResult::ERR_DATA_DOUBLE_WRITE);
  LOG_TEST_RESULT(env.m_dia->getMainDiagCode(), L"\nUnexpected main diagnosis code found!", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(env.m_dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code found!", DETAILED_DIAG_MATH_ERROR);
  LOG_TEST_RESULT_STRING(env.m_dia->getDescription(), L"\nUnexpected diagnosis description found!", "Geometry JobList returned error 0xf0000009");

  log(L"\n\n<BLUE>Testcase: findMaxDeviation: runGeometryJobList failure for start ipo (error ERR_TRAFO_UNREACHABLE)... </BLUE>");
  env.m_cmd.m_runGeometryJobListMock.addResultValue(JobResult::ERR_TRAFO_UNREACHABLE);
  jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());
  LOG_TEST_RESULT(jobResult, L"\nThe jobresult was wrong.", JobResult::ERR_TRAFO_UNREACHABLE);
  LOG_TEST_RESULT(env.m_dia->getMainDiagCode(), L"\nUnexpected main diagnosis code found!", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(env.m_dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code found!", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);
  LOG_TEST_RESULT_STRING(env.m_dia->getDescription(), L"\nUnexpected diagnosis description found!", "");

  log(L"\n\n<BLUE>Testcase: findMaxDeviation: runGeometryJobList failure for start ipo (error ERR_TRAFO_UNREACHABLE, MCS pos available)... </BLUE>");
  env.m_cmd.m_runGeometryJobListMock.addResultValue(JobResult::ERR_TRAFO_UNREACHABLE);
  KinematicsPos mcsPos;
  mcsPos.getRef().m_pose.m_pos = {1.0, 2.0, 3.0};
  mcsPos.getRef().m_pose.m_ori = {4.0, 5.0, 6.0, 7.0};
  KinematicsPos::registerPublish(env.m_cmd.getJobDataHandler(), &job::SectionNameList::g_geometryPathMCS, "TestJobObjKinSingularity::testHandleSingularity_findMaxDeviation_runGeometryJobList_failure1()", &mcsPos);
  jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());
  LOG_TEST_RESULT(jobResult, L"\nThe jobresult was wrong.", JobResult::ERR_TRAFO_UNREACHABLE);
  LOG_TEST_RESULT(env.m_dia->getMainDiagCode(), L"\nUnexpected main diagnosis code found!", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(env.m_dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code found!", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);
  LOG_TEST_RESULT_STRING(env.m_dia->getDescription(), L"\nUnexpected diagnosis description found!", "MCS Pos (1, 2, 3); Ori (5, 6, 7, 4)");

  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_findMaxDeviation_runGeometryJobList_failure2()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_DATA_NOT_EXIST;

  log(L"\n\n<BLUE>Testcase: findMaxDeviation: runGeometryJobList failure for end ipo... </BLUE>");

  env.m_cmd.m_runGeometryJobListMock.addResultValue(JobResult::STS_OK);
  env.m_cmd.m_runGeometryJobListMock.addResultValue(JobResult::ERR_DATA_NOT_EXIST);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_findMaxDeviation_getGeoKinPoseFromIpoParam_failure()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_INVALID_POINTER;

  log(L"\n\n<BLUE>Testcase: findMaxDeviation: getGeoKinPoseFromIpoParam failure during movement sampling... </BLUE>");

  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addResultValue(JobResult::STS_OK);
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addResultValue(JobResult::ERR_INVALID_POINTER);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_findMaxDeviation_runFwdTrafoJobList_POS_LIMIT_EXCEEDED()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_TRAFO_UNREACHABLE;

  log(L"\n\n<BLUE>Testcase: findMaxDeviation: runFwdTrafoJobList failure ERR_TRAFO_UNREACHABLE during movement sampling... </BLUE>");

  env.m_cmd.m_runFwdTrafoJobListMock.addResultValue(JobResult::STS_OK);
  env.m_cmd.m_runFwdTrafoJobListMock.addResultValue(JobResult::STS_OK);
  env.m_cmd.m_runFwdTrafoJobListMock.addResultValue(JobResult::ERR_TRAFO_UNREACHABLE);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());
  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }
  auto dia = env.m_iObjPtr.get()->getDiagnosis();
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_findMaxDeviation_runFwdTrafoJobList_GENERAL_ERROR()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_JOB_NOT_FOUND;

  log(L"\n\n<BLUE>Testcase: findMaxDeviation: runFwdTrafoJobList failure ERR_JOB_NOT_FOUND during movement sampling... </BLUE>");

  env.m_cmd.m_runFwdTrafoJobListMock.addResultValue(JobResult::STS_OK);
  env.m_cmd.m_runFwdTrafoJobListMock.addResultValue(JobResult::STS_OK);
  env.m_cmd.m_runFwdTrafoJobListMock.addResultValue(JobResult::ERR_JOB_NOT_FOUND);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());
  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }
  auto dia = env.m_iObjPtr.get()->getDiagnosis();
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_GENERAL_ERROR);

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_getGeoKinPoseFromIpoParam_failure()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_FPU_DIV_BY_ZERO;

  log(L"\n\n<BLUE>Testcase: getGeoKinPoseFromIpoParam error... </BLUE>");

  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addResultValue(JobResult::ERR_FPU_DIV_BY_ZERO);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_getAcsPosAtIpo_failure()
{
  using motion::core::job::JobResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_PATH_LENGTH_ZERO;

  log(L"\n\n<BLUE>Testcase: getAcsPosAtIpo error... </BLUE>");

  env.m_cmd.m_runGeometryJobListMock.addResultValue(JobResult::ERR_PATH_LENGTH_ZERO);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_splitKinCmd_failure()
{
  using motion::core::job::JobResult;
  using motion::core::cmd::CmdResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 5.0;

  JobResult expectedResult = JobResult::ERR_NOK;

  log(L"\n\n<BLUE>Testcase: splitKinCmd error... </BLUE>");

  env.m_splitCmdHlp.m_splitKinCmdMock.addResultValue(CmdResult::ERR_DEVICE_PROFILE);
  env.m_geoRW.m_getGeoIpoLengthMock.addOutputValue(10.0);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_setGeoKinPoseEnd_failure()
{
  using motion::core::job::JobResult;
  using motion::core::cmd::CmdResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_TIMEOUT;

  log(L"\n\n<BLUE>Testcase: setGeoKinPoseEnd error... </BLUE>");

  env.m_geoRW.m_setGeoKinPoseEndMock.addResultValue(JobResult::ERR_TIMEOUT);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_insertNewKinCmd_failure()
{
  using motion::core::job::JobResult;
  using motion::core::cmd::CmdResult;

  TestEnv<true> env(this);


  FirstKinSingularity* firstKinSingularity = nullptr;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = 0.0;

  JobResult expectedResult = JobResult::ERR_NOK;

  log(L"\n\n<BLUE>Testcase: insertNewKinCmd error... </BLUE>");

  env.m_insCmdHlp.m_insertNewKinCmdMock.addResultValue(CmdResult::ERR_INVALID_AXS_STATE);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_maxDeviation_failure()
{
  using motion::core::job::JobResult;
  using motion::core::cmd::CmdResult;

  TestEnv<true> env(this);

  constexpr double ipoLength = 0.07;
  constexpr double singularityEpsilon = 0.005;

  constexpr double expectedStartIpo = ipoLength - singularityEpsilon;
  constexpr double expectedEndIpo = ipoLength + singularityEpsilon;

  constexpr int expectedMainDia = MAIN_DIAG_MOTION_CORE_F2_CMDKIN_MOVE;
  constexpr int expectedDetailedDia = DETAILED_DIAG_SINGULARITY_MOVE_DEVIATION;


  FirstKinSingularity* firstKinSingularity;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = ipoLength;

  JobResult expectedResult = JobResult::ERR_SINGULARITY;

  log(L"\n\n<BLUE>Testcase: max deviation threshold failure... </BLUE>");


  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, singularityEpsilon);

  // setup
  constexpr std::array<double, motion::core::MAX_AXES_PER_KIN> startAcsValues {10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10};
  constexpr std::array<double, motion::core::MAX_AXES_PER_KIN> endAcsValues {20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20};
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(startAcsValues); // left boundary; used up in the calculation of acsValuesStartMoveDirect
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(endAcsValues); // right boundary; used up in the calculation of acsValuesEndMoveDirect
  // the default ipo length
  env.m_geoRW.m_getGeoIpoLengthMock.setDefaultOutput(0.1);

  motion::core::cmd::KinPoseInfo kinPoseInfo {};
  kinPoseInfo.m_posCap = motion::core::cmd::PosCap::POS_3D;
  kinPoseInfo.m_oriCap = motion::core::cmd::OriCap::NO_ORI;
  env.m_geoRW.setGeoKinPoseInfo(kinPoseInfo);

  // result values for the calls in check deviation
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue({{{0, 0, 0}}});
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue({{{0.0025, 0.0025, 0.0025}}});
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue({{{0, 0, 0}}});
  env.m_cmd.m_runFwdTrafoJobListMock.addOutputValue({{{0, 0, 0}}});
  env.m_cmd.m_runFwdTrafoJobListMock.addOutputValue({{{0, 0, 0}}});
  env.m_cmd.m_runFwdTrafoJobListMock.addOutputValue({{{0.0032, 0.0032, 0.0032}}});

  // run the job list
  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());


  // check results
  LOG_TEST_RESULT(expectedResult, L"The jobresult was wrong.", jobResult);

  // check if runGeometryJobList was called the expected ipo values for the start and end of the move direct command
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"the left ipo bundary was wrong", expectedStartIpo, std::numeric_limits<double>::epsilon());
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"the right ipo bundary was wrong", expectedEndIpo, std::numeric_limits<double>::epsilon());
  LOG_TEST_RESULT_ANY(env.m_dia->getMainDiagCode() == expectedMainDia, L"the main diagnosis was wrong");
  LOG_TEST_RESULT_ANY(env.m_dia->getDetailedDiagCode() == expectedDetailedDia, L"the detailed diagnosis was wrong");

  // remove the first recorded input of getGeoKinPoseFromIpo,
  // because it is generated by the calculation of kinPoseStartMoveDirect and not by the deviation check
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.nextInput();
  // check if the interpolated axis positions were calculated correctly
  // check if the correct sampling ipo values were used inside the getGeoKinPoseFromIpoParam call
  const int sampleCount = 7;
  for (std::uint8_t i = 1; i <= sampleCount; i++)
  {
    double interpolationValue = static_cast<double>(i) / static_cast<double>(sampleCount + 1);
    double expectedIpo = expectedStartIpo + interpolationValue * (expectedEndIpo - expectedStartIpo);
    std::array<double, motion::core::MAX_AXES_PER_KIN> expectedAxis {};
    for (std::size_t j = 0; j < motion::core::MAX_AXES_PER_KIN; j++)
    {
      expectedAxis[j] = startAcsValues[j] + interpolationValue * (endAcsValues[j] - startAcsValues[j]);
    }
    auto resultPose = env.m_cmd.m_runFwdTrafoJobListMock.nextInput();
    LOG_TEST_RESULT_FLT_ARRY(resultPose.m_axes, L"got wrong axis input values", expectedAxis, motion::core::MAX_AXES_PER_KIN, std::numeric_limits<double>::epsilon());
    LOG_TEST_RESULT_FLT(env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.nextInput(), L"wrong ipo for getGeoKinPoseFromIpo", expectedIpo, std::numeric_limits<double>::epsilon());
  }


  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_maxDeviation_success()
{
  using motion::core::job::JobResult;
  using motion::core::cmd::CmdResult;

  TestEnv<true> env(this);

  constexpr double ipoLength = 0.07;
  constexpr double singularityEpsilon = 0.005;

  constexpr double expectedStartIpo = ipoLength - singularityEpsilon;
  constexpr double expectedEndIpo = ipoLength + singularityEpsilon;

  constexpr int expectedMainDia = 0;
  constexpr int expectedDetailedDia = 0;


  FirstKinSingularity* firstKinSingularity;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = true;
  firstKinSingularityRef.m_ipoLength = ipoLength;

  JobResult expectedResult = JobResult::STS_INSERT_CMD;

  log(L"\n\n<BLUE>Testcase: max deviation threshold success... </BLUE>");


  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, singularityEpsilon);

  // setup
  constexpr std::array<double, motion::core::MAX_AXES_PER_KIN> startAcsValues {10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10};
  constexpr std::array<double, motion::core::MAX_AXES_PER_KIN> endAcsValues {20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20};
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(startAcsValues); // left boundary; used up in the calculation of acsValuesStartMoveDirect
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(endAcsValues); // right boundary; used up in the calculation of acsValuesEndMoveDirect
  // the default ipo length
  env.m_geoRW.m_getGeoIpoLengthMock.setDefaultOutput(0.1);

  // result values for the calls in check deviation
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue({{{0, 0, 0}}});
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue({{{0.0025, 0.0025, 0.0025}}});
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue({{{0, 0, 0}}});
  env.m_cmd.m_runFwdTrafoJobListMock.addOutputValue({{{0, 0, 0}}});
  env.m_cmd.m_runFwdTrafoJobListMock.addOutputValue({{{0, 0, 0}}});
  env.m_cmd.m_runFwdTrafoJobListMock.addOutputValue({{{0.0031, 0.0031, 0.0031}}});

  // run the job list
  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());


  // check results
  LOG_TEST_RESULT(expectedResult, L"The jobresult was wrong.", jobResult);

  // check if runGeometryJobList was called the expected ipo values for the start and end of the move direct command
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"the left ipo bundary was wrong", expectedStartIpo, std::numeric_limits<double>::epsilon());
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"the right ipo bundary was wrong", expectedEndIpo, std::numeric_limits<double>::epsilon());
  LOG_TEST_RESULT_ANY(env.m_dia->getMainDiagCode() == expectedMainDia, L"the main diagnosis was wrong");
  LOG_TEST_RESULT_ANY(env.m_dia->getDetailedDiagCode() == expectedDetailedDia, L"the detailed diagnosis was wrong");

  // remove the first recorded input of getGeoKinPoseFromIpo,
  // because it is generated by the calculation of kinPoseStartMoveDirect and not by the deviation check
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.nextInput();
  // check if the interpolated axis positions were calculated correctly
  // check if the correct sampling ipo values were used inside the getGeoKinPoseFromIpoParam call
  const int sampleCount = 7;
  for (std::uint8_t i = 1; i <= sampleCount; i++)
  {
    double interpolationValue = static_cast<double>(i) / static_cast<double>(sampleCount + 1);
    double expectedIpo = expectedStartIpo + interpolationValue * (expectedEndIpo - expectedStartIpo);
    std::array<double, motion::core::MAX_AXES_PER_KIN> expectedAxis {};
    for (std::size_t j = 0; j < motion::core::MAX_AXES_PER_KIN; j++)
    {
      expectedAxis[j] = startAcsValues[j] + interpolationValue * (endAcsValues[j] - startAcsValues[j]);
    }
    auto resultPose = env.m_cmd.m_runFwdTrafoJobListMock.nextInput();
    LOG_TEST_RESULT_FLT_ARRY(resultPose.m_axes, L"got wrong axis input values", expectedAxis, motion::core::MAX_AXES_PER_KIN, std::numeric_limits<double>::epsilon());
    LOG_TEST_RESULT_FLT(env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.nextInput(), L"wrong ipo for getGeoKinPoseFromIpo", expectedIpo, std::numeric_limits<double>::epsilon());
  }


  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_endWithMoveLin()
{
  using motion::core::job::JobResult;
  using motion::core::cmd::CmdResult;

  TestEnv<true> env(this);
  constexpr double TOTAL_IPO_LENGTH = 0.2;
  constexpr double DETECTION_IPO = 0.1;
  constexpr double SINGULARITY_EPS = 0.005;
  constexpr double START_IPO = DETECTION_IPO - SINGULARITY_EPS;
  constexpr double END_IPO = DETECTION_IPO + SINGULARITY_EPS;


  FirstKinSingularity* firstKinSingularity;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = false;
  firstKinSingularityRef.m_ipoLength = DETECTION_IPO;


  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, SINGULARITY_EPS);
  JobResult expectedResult = JobResult::STS_INSERT_CMD;

  log(L"\n\n<BLUE>Testcase: endWithMoveLin... </BLUE>");

  env.m_geoRW.m_getGeoIpoLengthMock.setDefaultOutput(TOTAL_IPO_LENGTH);

  // getGeoKinPoseFromIpoParam
  motion::core::orientation::EulerAngles euler;
  euler.initFromEulerAngles(motion::core::orientation::EulerConvention::XYZ_extrinsic, 4, 5, 6);
  motion::core::cmd::KinPose startMoveDirectPose;
  startMoveDirectPose.m_pose.m_pos = {1, 2, 3};
  startMoveDirectPose.m_pose.m_ori = euler.toOrientation().getQuaternion();
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue(startMoveDirectPose);

  std::array<double, motion::core::MAX_AXES_PER_KIN> startMoveDirectAcs {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
  std::array<double, motion::core::MAX_AXES_PER_KIN> endMoveDirectAcs {11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26};

  // getAcsPosAtIpo start
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(startMoveDirectAcs);

  // getAcsPosAtIpo end
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(endMoveDirectAcs);

  // run the job list
  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  RETURN_TEST_RESULT(expectedResult, L"The jobresult was wrong.", jobResult);

  // getGeoKinPoseFromIpoParam
  LOG_TEST_RESULT_FLT(env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.nextInput(), L"got wrong start ipo value", START_IPO, std::numeric_limits<double>::epsilon());
  // getAcsPosAtIpo
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"got wrong start ipo value for getAcsPosAtIpo", START_IPO, std::numeric_limits<double>::epsilon());
  // getAcsPosAtIpo
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"got wrong end ipo value for getAcsPosAtIpo", END_IPO, std::numeric_limits<double>::epsilon());
  // splitKinCmd
  LOG_TEST_RESULT_FLT(env.m_splitCmdHlp.m_splitKinCmdMock.nextInput(), L"got wrong ipo value for splitKinCmd", END_IPO, std::numeric_limits<double>::epsilon());
  // insertNewKinCmd
  auto [kinCmdType, kincmdMoveDirectData] = env.m_insCmdHlp.m_insertNewKinCmdMock.nextInput();
  LOG_TEST_RESULT_ANY(kinCmdType == motion::core::cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_EX, L"the KinCmdType for the insertNewKinCmd was wrong");
  LOG_TEST_RESULT_ANY(kincmdMoveDirectData->get().m_cmdCOS == motion::core::cmd::kin::CmdTargetCOS::ACS, L"the command target cos for the moveDircet command must be ACS");
  LOG_TEST_RESULT(kincmdMoveDirectData->get().m_cmdPos.m_size, L"the number of position components for the insertNewKinCmd was wrong", motion::core::MAX_AXES_PER_KIN);
  for(size_t idx=0; idx < motion::core::MAX_AXES_PER_KIN; idx++)
  {
    LOG_TEST_RESULT_FLT(kincmdMoveDirectData->get().m_cmdPos.m_data[idx].m_value, L"the commanded moveDirect ACS position was wrong", endMoveDirectAcs[idx], std::numeric_limits<double>::epsilon());
    LOG_TEST_RESULT_ANY(static_cast<int>(kincmdMoveDirectData->get().m_cmdPos.m_data[idx].m_extMeaning.m_meaning) == static_cast<int>(motion::core::cmd::Meaning::AX1) + idx, L"the commanded moveDirect position meaning was wrong");
  }

  // setGeoKinPoseEnd moveLin
  auto moveLinKinPoseEnd = env.m_geoRW.m_setGeoKinPoseEndMock.nextInput();
  LOG_TEST_RESULT_ANY(moveLinKinPoseEnd.m_pose.m_pos.isApprox(startMoveDirectPose.m_pose.m_pos, std::numeric_limits<double>::epsilon()), L"the end kin pose of the first moveLin command was wrong");
  LOG_TEST_RESULT_FLT_ARRY(moveLinKinPoseEnd.m_axes, L"the end kin pose of the first moveLin command was wrong", startMoveDirectAcs, motion::core::MAX_AXES_PER_KIN, std::numeric_limits<double>::epsilon());

  // setGeoKinPoseStart moveDirect
  auto moveDirectKinPoseStart = env.m_moveDirectGeoRW.m_setGeoKinPoseStartMock.nextInput();
  LOG_TEST_RESULT_ANY(moveDirectKinPoseStart.m_pose.m_pos.isApprox(startMoveDirectPose.m_pose.m_pos, std::numeric_limits<double>::epsilon()), L"the start kin pose of the moveDirect command was wrong");
  LOG_TEST_RESULT_FLT_ARRY(moveDirectKinPoseStart.m_axes, L"the start kin pose of the moveDirect command was wrong", startMoveDirectAcs, motion::core::MAX_AXES_PER_KIN, std::numeric_limits<double>::epsilon());

  return S_OK;
}

HRESULT TestJobObjKinSingularity::testHandleSingularity_endWithMoveDirect()
{
  using motion::core::job::JobResult;
  using motion::core::cmd::CmdResult;

  TestEnv<true> env(this);
  constexpr double TOTAL_IPO_LENGTH = 0.101;
  constexpr double DETECTION_IPO = 0.1;
  constexpr double SINGULARITY_EPS = 0.005;
  constexpr double START_IPO = DETECTION_IPO - SINGULARITY_EPS;


  FirstKinSingularity* firstKinSingularity;
  FirstKinSingularity::registerReadMutable(&env.m_handler, &motion::core::job::SectionNameList::g_singularityDetect, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjKinSingularity::testHandleSingularity()", firstKinSingularity);
  auto& firstKinSingularityRef = firstKinSingularity->getRef();
  firstKinSingularityRef.m_valid = true;
  firstKinSingularityRef.m_doCheck = false;
  firstKinSingularityRef.m_ipoLength = DETECTION_IPO;


  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, SINGULARITY_EPS);
  JobResult expectedResult = JobResult::STS_INSERT_CMD;

  log(L"\n\n<BLUE>Testcase: endWithMoveDirect... </BLUE>");

  env.m_geoRW.m_getGeoIpoLengthMock.setDefaultOutput(TOTAL_IPO_LENGTH);

  // getGeoKinPoseFromIpoParam
  motion::core::orientation::EulerAngles euler;
  euler.initFromEulerAngles(motion::core::orientation::EulerConvention::XYZ_extrinsic, 4, 5, 6);
  motion::core::cmd::KinPose startMoveDirectPose;
  startMoveDirectPose.m_pose.m_pos = {1, 2, 3};
  startMoveDirectPose.m_pose.m_ori = euler.toOrientation().getQuaternion();
  env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.addOutputValue(startMoveDirectPose);

  std::array<double, motion::core::MAX_AXES_PER_KIN> startMoveDirectAcs {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
  std::array<double, motion::core::MAX_AXES_PER_KIN> endMoveDirectAcs {11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26};

  // getAcsPosAtIpo start
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(startMoveDirectAcs);

  // getAcsPosAtIpo end
  env.m_cmd.m_runGeometryJobListMock.addOutputValue(endMoveDirectAcs);

  // run the job list
  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityHandle.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityHandle.getID());

  RETURN_TEST_RESULT(expectedResult, L"The jobresult was wrong.", jobResult);

  // getGeoKinPoseFromIpoParam
  LOG_TEST_RESULT_FLT(env.m_geoRW.m_getGeoKinPoseFromIpoParamMock.nextInput(), L"got wrong start ipo value", START_IPO, std::numeric_limits<double>::epsilon());
  // getAcsPosAtIpo
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"got wrong start ipo value for getAcsPosAtIpo", START_IPO, std::numeric_limits<double>::epsilon());
  // getAcsPosAtIpo
  LOG_TEST_RESULT_FLT(env.m_cmd.m_runGeometryJobListMock.nextInput(), L"got wrong end ipo value for getAcsPosAtIpo", TOTAL_IPO_LENGTH, std::numeric_limits<double>::epsilon());
  // splitKinCmd
  LOG_TEST_RESULT_ANY(!env.m_splitCmdHlp.m_splitKinCmdMock.wasCalledAtLeastOnce(), L"the splitKinCmdMove shouldn't be have been called");
  // insertNewKinCmd
  auto [kinCmdType, kincmdMoveDirectData] = env.m_insCmdHlp.m_insertNewKinCmdMock.nextInput();
  LOG_TEST_RESULT_ANY(kinCmdType == motion::core::cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_EX, L"the KinCmdType for the insertNewKinCmd was wrong");
  LOG_TEST_RESULT_ANY(kincmdMoveDirectData->get().m_cmdCOS == motion::core::cmd::kin::CmdTargetCOS::ACS, L"the command target cos for the moveDircet command must be ACS");
  LOG_TEST_RESULT(kincmdMoveDirectData->get().m_cmdPos.m_size, L"the number of position components for the insertNewKinCmd was wrong", motion::core::MAX_AXES_PER_KIN);
  for(size_t idx=0; idx < motion::core::MAX_AXES_PER_KIN; idx++)
  {
    LOG_TEST_RESULT_FLT(kincmdMoveDirectData->get().m_cmdPos.m_data[idx].m_value, L"the commanded moveDirect ACS position was wrong", endMoveDirectAcs[idx], std::numeric_limits<double>::epsilon());
    LOG_TEST_RESULT_ANY(static_cast<int>(kincmdMoveDirectData->get().m_cmdPos.m_data[idx].m_extMeaning.m_meaning) == static_cast<int>(motion::core::cmd::Meaning::AX1) + idx, L"the commanded moveDirect position meaning was wrong");
  }

  // setGeoKinPoseEnd moveLin
  auto moveLinKinPoseEnd = env.m_geoRW.m_setGeoKinPoseEndMock.nextInput();
  LOG_TEST_RESULT_ANY(moveLinKinPoseEnd.m_pose.m_pos.isApprox(startMoveDirectPose.m_pose.m_pos, std::numeric_limits<double>::epsilon()), L"the end kin pose of the first moveLin command was wrong");
  LOG_TEST_RESULT_FLT_ARRY(moveLinKinPoseEnd.m_axes, L"the end kin pose of the first moveLin command was wrong", startMoveDirectAcs, motion::core::MAX_AXES_PER_KIN, std::numeric_limits<double>::epsilon());

  // setGeoKinPoseStart moveDirect
  auto moveDirectKinPoseStart = env.m_moveDirectGeoRW.m_setGeoKinPoseStartMock.nextInput();
  LOG_TEST_RESULT_ANY(moveDirectKinPoseStart.m_pose.m_pos.isApprox(startMoveDirectPose.m_pose.m_pos, std::numeric_limits<double>::epsilon()), L"the start kin pose of the moveDirect command was wrong");
  LOG_TEST_RESULT_FLT_ARRY(moveDirectKinPoseStart.m_axes, L"the start kin pose of the moveDirect command was wrong", startMoveDirectAcs, motion::core::MAX_AXES_PER_KIN, std::numeric_limits<double>::epsilon());

  return S_OK;
}

HRESULT TestJobObjKinSingularity::testGeoJobListHelperCallGeoJobList()
{
  TestCmd cmd;
  std::optional<motion::core::cmd::PoseT> poseMCS {};
  KinematicsPos geoPos;
  cmd.m_geoPos = &geoPos;
  log(L"\nTest GeoJobListHelper::callGeoJobList() with way less than 0.0...");
  LOG_TEST_RESULT(job::GeoJobListHelper::callGeoJobList(-0.3, 1.0, &cmd, poseMCS), L"\nUnexpected result!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(poseMCS.has_value(), L"\nposeMCS should not have a value!", false);

  log(L"\nTest GeoJobListHelper::callGeoJobList() with too large way...");
  LOG_TEST_RESULT(job::GeoJobListHelper::callGeoJobList(1.3, 1.0, &cmd, poseMCS), L"\nUnexpected result!", job::JobResult::ERR_INVALID_PARAMETER);
  LOG_TEST_RESULT(poseMCS.has_value(), L"\nposeMCS should not have a value!", false);

  log(L"\nTest GeoJobListHelper::callGeoJobList() with everything ok...");
  LOG_TEST_RESULT(job::GeoJobListHelper::callGeoJobList(0.3, 1.0, &cmd, poseMCS), L"\nUnexpected result!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(poseMCS.has_value(), L"\nposeMCS should not have a value!", false);

  log(L"\nTest GeoJobListHelper::callGeoJobList() with runGeometryJobList() fails with math error...");
  cmd.m_geometryJLResult = job::JobResult::ERR_MATH;
  LOG_TEST_RESULT(job::GeoJobListHelper::callGeoJobList(0.3, 1.0, &cmd, poseMCS), L"\nUnexpected result!", job::JobResult::ERR_MATH);
  LOG_TEST_RESULT(poseMCS.has_value(), L"\nposeMCS should not have a value!", false);

  log(L"\nTest GeoJobListHelper::callGeoJobList() with runGeometryJobList() fails with TRAFO_UNREACHABLE error (and no MCS position available)...");
  cmd.m_geometryJLResult = job::JobResult::ERR_TRAFO_UNREACHABLE;
  LOG_TEST_RESULT(job::GeoJobListHelper::callGeoJobList(0.3, 1.0, &cmd, poseMCS), L"\nUnexpected result!", job::JobResult::ERR_TRAFO_UNREACHABLE);
  LOG_TEST_RESULT(poseMCS.has_value(), L"\nposeMCS should not have a value!", false);

  log(L"\nTest GeoJobListHelper::callGeoJobList() with runGeometryJobList() fails with TRAFO_UNREACHABLE error (and MCS position available)...");
  KinematicsPos mcsPos;
  mcsPos.getRef().m_pose.m_pos = {1.0, 2.0, 3.0};
  mcsPos.getRef().m_pose.m_ori = {4.0, 5.0, 6.0, 7.0};
  KinematicsPos::registerPublish(cmd.getJobDataHandler(), &job::SectionNameList::g_geometryPathMCS, "TestJobObjKinSingularity::testMisc()", &mcsPos);
  cmd.m_geometryJLResult = job::JobResult::ERR_TRAFO_UNREACHABLE;
  LOG_TEST_RESULT(job::GeoJobListHelper::callGeoJobList(0.3, 1.0, &cmd, poseMCS), L"\nUnexpected result!", job::JobResult::ERR_TRAFO_UNREACHABLE);
  LOG_TEST_RESULT(poseMCS.has_value(), L"\nposeMCS should not have a value!", true);
  if (poseMCS)
  {
    LOG_TEST_RESULT_FLT(poseMCS->m_pos.x(), L"\nposeMCS pos x value wrong!", 1.0, STD_EPS);
    LOG_TEST_RESULT_FLT(poseMCS->m_pos.y(), L"\nposeMCS pos y value wrong!", 2.0, STD_EPS);
    LOG_TEST_RESULT_FLT(poseMCS->m_pos.z(), L"\nposeMCS pos z value wrong!", 3.0, STD_EPS);
    LOG_TEST_RESULT_FLT(poseMCS->m_ori.w(), L"\nposeMCS ori w value wrong!", 4.0, STD_EPS);
    LOG_TEST_RESULT_FLT(poseMCS->m_ori.x(), L"\nposeMCS ori x value wrong!", 5.0, STD_EPS);
    LOG_TEST_RESULT_FLT(poseMCS->m_ori.y(), L"\nposeMCS ori y value wrong!", 6.0, STD_EPS);
    LOG_TEST_RESULT_FLT(poseMCS->m_ori.z(), L"\nposeMCS ori z value wrong!", 7.0, STD_EPS);
  }

  return S_OK;
}

HRESULT TestJobObjKinSingularity::testSingularityDetection_GetGeoIpoLength_failure()
{
  using motion::core::job::JobResult;

  log(L"\n\n<BLUE><b>------- Test singularity detection error handling -------</b></BLUE>");

  TestEnv<true> env(this);

  constexpr int expectedMainDia = MAIN_DIAG_MOTION_CORE_F2_CMDKIN_GENERAL;
  constexpr int expectedDetailedDia = DETAILED_DIAG_GENERAL_ERROR;
  JobResult expectedResult = JobResult::ERR_DATA_NOT_EXIST;

  log(L"\n\n<BLUE>Testcase: getGeoIpoLength error in detectSingularityJob... </BLUE>");

  env.m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, 0.01);
  env.m_geoRW.m_getGeoIpoLengthMock.addResultValue(JobResult::ERR_DATA_NOT_EXIST);

  env.m_prepJobList.setStartSection(motion::core::job::SectionNameList::g_singularityDetect.getID());
  JobResult jobResult = env.m_prepJobList.runJobsBySecSeq(motion::core::job::SectionNameList::g_singularityDetect.getID());

  if (jobResult != expectedResult)
  {
    error(L"The jobresult was wrong. Expected: %i Actual: %i", expectedResult, jobResult);
    return E_FAIL;
  }

  LOG_TEST_RESULT_ANY(env.m_dia->getMainDiagCode() == expectedMainDia, L"the main diagnosis was wrong");
  LOG_TEST_RESULT_ANY(env.m_dia->getDetailedDiagCode() == expectedDetailedDia, L"the detailed diagnosis was wrong");

  log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  return S_OK;
}
