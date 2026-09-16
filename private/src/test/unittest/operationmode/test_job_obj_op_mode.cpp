/// @file
///
/// This file is part of the motion library and defines the test for
/// the operation mode handling of the axis 
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 

#include "stdafx.h"
#include <cmath>
#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "job/job_list_reentrant.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "test_job_obj_op_mode.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

#include "motion/core/mockup/mock_axs_object.h"


REGISTER_TEST(TestJobObjOpMode);
REGISTER_TEST_TO_GROUP(TestJobObjOpMode, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjOpMode, AutoTest);

using namespace motion::core;

const std::vector<TestJobObjOpMode::TestCase> TestJobObjOpMode::s_testCases = {
  // name                                     startOpMode                                        endOpMode
  {L"1. switch from POSITIONING to VELOCITY", motion::core::MotionAxsOperationMode::POSITIONING, motion::core::MotionAxsOperationMode::VELOCITY},
  {L"2. switch from POSITIONING to TORQUE",   motion::core::MotionAxsOperationMode::POSITIONING, motion::core::MotionAxsOperationMode::TORQUE},
  {L"3. switch from VELOCITY to POSITIONING", motion::core::MotionAxsOperationMode::VELOCITY,    motion::core::MotionAxsOperationMode::POSITIONING},
  {L"4. switch from VELOCITY to TORQUE",      motion::core::MotionAxsOperationMode::VELOCITY,    motion::core::MotionAxsOperationMode::TORQUE},
  {L"5. switch from TORQUE to POSITIONING",   motion::core::MotionAxsOperationMode::TORQUE,      motion::core::MotionAxsOperationMode::POSITIONING},
  {L"6. switch from TORQUE to VELOCITY",      motion::core::MotionAxsOperationMode::TORQUE,      motion::core::MotionAxsOperationMode::VELOCITY},
};

const std::vector<TestJobObjOpMode::TestCase> TestJobObjOpMode::s_testCasesNonCyclic = {
  // name                                     startOpMode                                        endOpMode
  {L"7. switch from UNDEFINED to POSITION", motion::core::MotionAxsOperationMode::UNDEFINED, motion::core::MotionAxsOperationMode::POSITIONING},
  {L"8. switch from UNDEFINED to VELOCITY", motion::core::MotionAxsOperationMode::UNDEFINED, motion::core::MotionAxsOperationMode::VELOCITY},
  //{L"9. switch from UNDEFINED to TORQUE", motion::core::MotionAxsOperationMode::UNDEFINED, motion::core::MotionAxsOperationMode::TORQUE},
  {L"10. switch from PENDING to POSITION", motion::core::MotionAxsOperationMode::PENDING, motion::core::MotionAxsOperationMode::POSITIONING},
  {L"11. switch from PENDING to VELOCITY", motion::core::MotionAxsOperationMode::PENDING, motion::core::MotionAxsOperationMode::VELOCITY},
  //{L"12. switch from PENDING to TORQUE", motion::core::MotionAxsOperationMode::PENDING, motion::core::MotionAxsOperationMode::TORQUE},
};

HRESULT TestJobObjOpMode::doTest( )
{
  log( L"\n\n----------------------------------------------------------------" );
  log( L"\n  Test for job object obj_op_mode" );
  log( L"\n----------------------------------------------------------------" );

  HRESULT res = S_OK;

  res |= doErrorTests( );
  res |= doOpModeSwitchTests( );
  res |= doSimpleTest();

  log( L"\n\n" );

  return res;
}

HRESULT TestJobObjOpMode::doErrorTests( )
{
  log(L"\n------- Test some error handling ---------\n");
  opmode::JobObjOpMode opModeObj;
  job::JobList jList;

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(opModeObj.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(opModeObj.addJobsToJoblist(&jList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(opModeObj.addJobsToJoblist(&jList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(opModeObj.addJobsToJoblist(&jList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(opModeObj.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(opModeObj.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    job::JobDataHandler handler;

    log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(opModeObj.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    IObjPtr iObjPtr;
    RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjOpMode (not really written)", &iObjPtr), L"\nCan't register output IObjPtr");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(opModeObj.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  }

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjOpMode::doSimpleTest()
{
  log(L"\n\n<u>Simple tests</u>");
  opmode::JobObjOpMode opModeObj;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(opModeObj.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run createNew()...");
  auto dummy = opModeObj.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = opModeObj.getID();
  if (strcmp(id, "motion::core::opmode::JobObjOpMode") != 0)
  {
    error(L"getID() returned wrong ID for JobObjOpMode, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(opModeObj.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry to read the job string ...");
  RETURN_TEST_RESULT_ANY((opModeObj.getJobString() == "operationModeSwitch"), L"Command should return STS_OK.");


  log(L"\nTest read/write sysCfg in external dependency manager (not really the job object, but this is required for the opModeSwitchHelper, that is used in the job object) ...");
  LOG_TEST_RESULT_PTR(motion::jobs::ExtDepMgr::getInstance()->getSysCfg(), L"\nExpected empty pointer!", nullptr);
  motion::jobs::ExtDepMgr::getInstance()->setSysCfg(reinterpret_cast<motion::core::cfg::SysFlatConfig*>(1234));
  LOG_TEST_RESULT_PTR(motion::jobs::ExtDepMgr::getInstance()->getSysCfg(), L"\nExpected set pointer!", reinterpret_cast<motion::core::cfg::SysFlatConfig*>(1234));
  motion::jobs::ExtDepMgr::getInstance()->setSysCfg(nullptr);

  return S_OK;
}

HRESULT TestJobObjOpMode::doOpModeSwitchTests()
{
  log(L"\n\nTry to do a operation mode switch ...");

  log(L"\nCheck that IPO extrapolation initializes on its first usable mode, independently of when the switch started...");
  {
    TestAxisObject handoverAxsObject;
    TestAxisprofileAdapter handoverAdapter;
    handoverAxsObject.setAxisProfileAdapter(&handoverAdapter);
    handoverAxsObject.getData()->setIpoVel(0.0);
    handoverAdapter.m_returnOpMode = MotionAxsOperationMode::UNDEFINED;

    opmode::OpModeSwitchHelper::Context handoverContext;
    auto result = opmode::OpModeSwitchHelper::opModeSwitch(
      &handoverAxsObject, MotionAxsOperationMode::POSITIONING, handoverContext,
      cmd::axs::AxsCmdType::AXS_CMD_POWER, 10);
    LOG_TEST_RESULT(result, L"Unknown-mode handover should remain pending.", job::JobResult::STS_PENDING);
    LOG_TEST_RESULT(handoverAxsObject.getExtrapolationInitCallCount(),
                    L"Extrapolation should wait until an operation mode is known.", static_cast<std::size_t>(0));

    handoverAdapter.m_returnOpMode = MotionAxsOperationMode::VELOCITY;
    result = opmode::OpModeSwitchHelper::opModeSwitch(
      &handoverAxsObject, MotionAxsOperationMode::POSITIONING, handoverContext,
      cmd::axs::AxsCmdType::AXS_CMD_POWER, 10);
    LOG_TEST_RESULT(result, L"Known-mode handover should remain pending.", job::JobResult::STS_PENDING);
    LOG_TEST_RESULT(handoverAxsObject.getExtrapolationInitCallCount(),
                    L"First usable mode should initialize extrapolation.", static_cast<std::size_t>(1));
    LOG_TEST_RESULT(handoverAxsObject.getLastExtrapolationInitValue(),
                    L"First usable mode should initialize extrapolation.", true);

    result = opmode::OpModeSwitchHelper::opModeSwitch(
      &handoverAxsObject, MotionAxsOperationMode::POSITIONING, handoverContext,
      cmd::axs::AxsCmdType::AXS_CMD_POWER, 10);
    LOG_TEST_RESULT(result, L"Ongoing handover should remain pending.", job::JobResult::STS_PENDING);
    LOG_TEST_RESULT(handoverAxsObject.getExtrapolationInitCallCount(),
                    L"Ongoing handover should continue extrapolation.", static_cast<std::size_t>(2));
    LOG_TEST_RESULT(handoverAxsObject.getLastExtrapolationInitValue(),
                    L"Extrapolation should not reinitialize on later cycles.", false);

    handoverAdapter.m_returnOpMode = MotionAxsOperationMode::PENDING;
    result = opmode::OpModeSwitchHelper::opModeSwitch(
      &handoverAxsObject, MotionAxsOperationMode::POSITIONING, handoverContext,
      cmd::axs::AxsCmdType::AXS_CMD_POWER, 10);
    LOG_TEST_RESULT(result, L"Pending mode should keep the switch pending.", job::JobResult::STS_PENDING);
    LOG_TEST_RESULT(handoverContext.m_ipoExtrapolationInitialized,
                    L"Unknown mode should reset the extrapolation sequence.", false);

    handoverAdapter.m_returnOpMode = MotionAxsOperationMode::VELOCITY;
    result = opmode::OpModeSwitchHelper::opModeSwitch(
      &handoverAxsObject, MotionAxsOperationMode::POSITIONING, handoverContext,
      cmd::axs::AxsCmdType::AXS_CMD_POWER, 10);
    LOG_TEST_RESULT(result, L"Known mode after pending should remain in progress.", job::JobResult::STS_PENDING);
    LOG_TEST_RESULT(handoverAxsObject.getExtrapolationInitCallCount(),
                    L"Returning to a known mode should initialize extrapolation again.", static_cast<std::size_t>(3));
    LOG_TEST_RESULT(handoverAxsObject.getLastExtrapolationInitValue(),
                    L"Returning to a known mode should initialize extrapolation again.", true);

    handoverAdapter.m_returnOpMode = MotionAxsOperationMode::POSITIONING;
    result = opmode::OpModeSwitchHelper::opModeSwitch(
      &handoverAxsObject, MotionAxsOperationMode::POSITIONING, handoverContext,
      cmd::axs::AxsCmdType::AXS_CMD_POWER, 10);
    LOG_TEST_RESULT(result, L"Confirmed target mode should finish the handover.", job::JobResult::STS_OK);
    LOG_TEST_RESULT(handoverContext.m_ipoExtrapolationInitialized,
                    L"Completed handover should reset extrapolation state.", false);
  }

  TestAxisObject axsObject;
  TestAxisprofileAdapter axisprofileAdapter;
  axsObject.setAxisProfileAdapter(&axisprofileAdapter);
  auto dia = axsObject.toIObj()->getDiagnosis();

  TestCmdAxs dummyCmd(cmd::axs::AxsCmdType::AXS_CMD_POS_ABS);
  test::MockCmdFrame frame(&dummyCmd);      // frame is required for source info in case of an error
  axsObject.registerObjInterfacesForTest(&dummyCmd, "TestJobObjOpMode::testOperationModeSwitching()");
  job::IJobDataHandler* handler = dummyCmd.getJobDataHandler();

  TargetAxisOperationMode targetOpMode;
  RETURN_TEST_FAILED(TargetAxisOperationMode::registerPublish(handler, &job::SectionNameList::g_preExecOpMode, "TestJobObjOpMode", &targetOpMode), L"\nCan't register output IObjPtr");

  CmdMainDiagnosis cmdMainDiag;
  RETURN_TEST_FAILED(motion::core::CmdMainDiagnosis::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjOpMode", &cmdMainDiag), L"\nCan't register output cmdMainDiag");

  opmode::JobObjOpMode objOpMode;
  RETURN_TEST_FAILED(objOpMode.registerInputs(handler), L"\nRegister inputs failed");
  RETURN_TEST_FAILED(objOpMode.registerOutputs(handler), L"\nRegister outputs failed");

  job::JobList preExecJobList;
  RETURN_TEST_FAILED(objOpMode.addJobsToJoblist(&preExecJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"\nCan't add preexecution jobs!");

  log(L"\nExecute the joblist with target operation mode position and initial mode velocity ...");
  axisprofileAdapter.m_returnOpMode = motion::core::MotionAxsOperationMode::VELOCITY;
  targetOpMode.getRef() = motion::core::MotionAxsOperationMode::POSITIONING;

  log(L"\nRun execution joblist with an error");
  axisprofileAdapter.m_returnValue = ObjectResult::ERR_NOK;
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but Error expected!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code!", 0);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", DETAILED_DIAG_SWITCH_OPMODE_FAILED);
  LOG_TEST_RESULT_STRING(dia->getDescription(), L"\nUnexpected diagnosis description!", "Requested opMode: POSITIONING; Result f0000004");
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be false since switch had an error!", false);

  log(L"\nRun preexecution joblist with an extrapolation error");
  axisprofileAdapter.m_returnValue = ObjectResult::STS_OK;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  axsObject.setObjectResult(ObjectResult::ERR_NOK);
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nUnexpected error code!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be false since switch had an error!", false);
  axsObject.setObjectResult(ObjectResult::STS_OK);

  log(L"\nRun preexecution joblist ... ");
  axisprofileAdapter.m_returnValue = ObjectResult::STS_OK;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but pending expected!", job::JobResult::STS_PENDING);
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be true since switch did not finish!", true);
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but pending expected!", job::JobResult::STS_PENDING);

  axisprofileAdapter.m_returnOpMode = motion::core::MotionAxsOperationMode::POSITIONING;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nSwitch did not finish!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(axisprofileAdapter.m_commandedOpMode, L"\nCommanded operation mode not as expected", targetOpMode.getRef());

  log(L"\nRun the joblist with switch to undefined op-mode");
  targetOpMode.getRef() = motion::core::MotionAxsOperationMode::UNDEFINED;
  preExecJobList.resetJobListExecution();
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nUnexpected error code!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be false since switch had an error!", false);

  for (const auto& testCase : s_testCases)
  {
    log(L"\n\n<BLUE><b>------- Do test \"%ls\" ---------</b></BLUE>\n", testCase.m_name);
    doOpModeSwitchTest(testCase.m_startOpMode, testCase.m_endOpMode, axisprofileAdapter, targetOpMode, preExecJobList, axsObject, dia);
  }

  log(L"\n\n<BLUE><b>------- Do capability tests ---------</b></BLUE>\n");
  log(L"\n\nRun the joblist with switch but the capability is missing ...");
  const std::uint32_t CAPA_ERR_DETAIL = 9832;
  TestMockCapabilityMgr* capMgr = axsObject.getCapabilityMgr();
  capMgr->setResultAxsFunction(::motion::core::AxsCapability::POSITION_MODE, 1, "", 1);
  capMgr->setResultAxsFunction(::motion::core::AxsCapability::VELOCITY_MODE, CAPA_ERR_DETAIL, "", 0);

  preExecJobList.resetJobListExecution();
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nUnexpected error code!", job::JobResult::ERR_FKT_NOT_SUPPORTED);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", CAPA_ERR_DETAIL);

  const std::uint32_t CAPA_ERR_CYCLIC = 4711;
  capMgr->setResultAxsFunction(::motion::core::AxsCapability::POSITION_MODE, 0, "", 1);
  capMgr->setResultAxsFunction(::motion::core::AxsCapability::VELOCITY_MODE, 0, "", 1);
  capMgr->setResultAxsFunction(::motion::core::AxsCapability::FUNC_OPERATION_MODE_CYCLIC, CAPA_ERR_CYCLIC, "", 0);
  log(L"\nRun the joblist with switch while moving, but the capability is missing ...");
  axsObject.getData()->setIpoVel(100.0);
  preExecJobList.resetJobListExecution();
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nUnexpected error code!", job::JobResult::ERR_FKT_NOT_SUPPORTED);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", CAPA_ERR_CYCLIC);

  log(L"\n\n<BLUE><b>------- Do non-cyclic opmode tests ---------</b></BLUE>\n");
  capMgr->clearCapabilities();

  log(L"\nRun the joblist with switch while getOpMode returns 'UNDEFINED' for pos-abs command with non-cyclic request ...");
  axsObject.getData()->setIpoVel(0.0);
  axisprofileAdapter.m_returnOpMode = motion::core::MotionAxsOperationMode::UNDEFINED;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  preExecJobList.resetJobListExecution();
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nUnexpected error code!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", DETAILED_DIAG_SWITCH_OPMODE_FAILED);

  log(L"\nRun the joblist with switch while getOpMode returns 'UNDEFINED' for power command and vel>0 with non-cyclic request ...");
  dummyCmd.setType(::motion::core::cmd::axs::AxsCmdType::AXS_CMD_POWER);
  axsObject.getData()->setIpoVel(1.0);
  axisprofileAdapter.m_returnOpMode = motion::core::MotionAxsOperationMode::UNDEFINED;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  preExecJobList.resetJobListExecution();
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nUnexpected error code!", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", DETAILED_DIAG_SWITCH_OPMODE_FAILED);

  axsObject.getData()->setIpoVel(0.0);
  for (const auto& testCase : s_testCasesNonCyclic)
  {
    log(L"\n\n<BLUE><b>------- Do non cyclic tests \"%ls\" ---------</b></BLUE>\n", testCase.m_name);
    doOpModeSwitchTest(testCase.m_startOpMode, testCase.m_endOpMode, axisprofileAdapter, targetOpMode, preExecJobList, axsObject, dia);
  }
  return S_OK;
}

void TestJobObjOpMode::doOpModeSwitchTest(motion::core::MotionAxsOperationMode startOpMode, motion::core::MotionAxsOperationMode endOpMode, TestJobObjOpMode::TestAxisprofileAdapter& axisprofileAdapter, motion::core::TargetAxisOperationMode& targetOpMode, motion::core::job::JobList& preExecJobList, TestJobObjOpMode::TestAxisObject& axsObject, motion::core::dia::IDia* dia)
{
  log(L"\nExecute the joblist with timeout ...");
  axisprofileAdapter.m_returnOpMode = startOpMode;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  targetOpMode.getRef() = endOpMode;
  preExecJobList.resetJobListExecution();
  axisprofileAdapter.m_returnValue = ObjectResult::STS_OK;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  std::wstring endOpModeStr = test::StringHelper::utf8ToWide(motionAxsOperationModeToString(endOpMode));
  std::string expDesc = "Requested opMode: " + test::StringHelper::wideToUtf8(endOpModeStr);

  for (std::uint32_t timeout = 0; timeout <= 500; ++timeout)
  {
    if (preExecJobList.runAllJobs() != job::JobResult::STS_PENDING)
    {
      error(L"\nAll jobs finished but pending expected!");
      break;
    }
    // simulate asynch CoE request
    if (axisprofileAdapter.m_returnOpMode == motion::core::MotionAxsOperationMode::UNDEFINED)
    {
      axisprofileAdapter.m_returnOpMode = motion::core::MotionAxsOperationMode::PENDING;
    }
  }

  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but error expected!", job::JobResult::ERR_TIMEOUT);
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be false since switch had an error!", false);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", DETAILED_DIAG_SWITCH_OPMODE_TIMEOUT);
  LOG_TEST_RESULT_STRING(dia->getDescription(), L"\nUnexpected diagnosis description!", expDesc);

  log(L"\nRun the joblist with switch ...");
  axisprofileAdapter.m_returnOpMode = startOpMode;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  targetOpMode.getRef() = endOpMode;
  preExecJobList.resetJobListExecution();
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but pending expected!", job::JobResult::STS_PENDING);
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but pending expected!", job::JobResult::STS_PENDING);
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be true since switch did not finish!", true);

  axisprofileAdapter.m_returnOpMode = endOpMode;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nSwitch did not finish!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be false since switch did finish!", false);

  log(L"\nRun the joblist with switch but switch to other op-mode is active...");
  axisprofileAdapter.m_returnOpMode = startOpMode;       // cppcheck-suppress redundantAssignment ; False positive: the value is used in the jobList
  targetOpMode.getRef() = endOpMode;
  preExecJobList.resetJobListExecution();
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but pending expected!", job::JobResult::STS_PENDING);
  axisprofileAdapter.m_lastCmdOperationMode = startOpMode;
  LOG_TEST_RESULT(preExecJobList.runAllJobs(), L"\nAll jobs finished but pending expected!", job::JobResult::ERR_BUSY);
  LOG_TEST_RESULT(axsObject.getData()->getOpModeSwitchOngoing(), L"\nExpected opModeSwitchOngoing bit to be false since switch had an error!", false);
}
