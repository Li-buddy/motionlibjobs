// ---------------------------------------------------------------------------
//
//! @file       test_job_obj_blending.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and implements the tests for 
//! the blending job object.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <cmath>
#include <cfenv>

#include "test_job_obj_blending.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "motion/common/dia.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/core/mockup/mock_cem_data.h"


REGISTER_TEST(TestJobObjBlending);
REGISTER_TEST_TO_GROUP(TestJobObjBlending, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjBlending, AutoTest);

using namespace motion::core;



HRESULT TestJobObjBlending::doInit()
{
  for ( auto &cmdData : m_work )
  {
    delete cmdData;
    cmdData = new CmdData( &m_obj );
  }

  static_cast<TestLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::STS_OK);
  static_cast<TestLookAhead*>(m_obj.getLookAhead())->setLHCmd(nullptr);

  std::feclearexcept( FE_ALL_EXCEPT );   //Clear all FPU exceptions

  return S_OK;
}

HRESULT TestJobObjBlending::doEnd()
{
  for ( auto &cmdData : m_work )
  {
    delete cmdData;
    cmdData = nullptr;
  }

  return S_OK;
}

HRESULT TestJobObjBlending::doTest( )
{
  log( L"\n\n----------------------------------------------------------------" );
  log( L"\n  Test for job object blending" );
  log( L"\n----------------------------------------------------------------" );

  HRESULT res = S_OK;

  res |= testErrorHandling( );
  res |= testSingleBlend( );
  res |= testDoubleBlend( );
  res |= testMaxBlend( );
  res |= testJobResultsWithMultipleBlending();
  res |= testSafeZoneLineDoubleBlend();
  res |= testCmdTransitionBlend();
  res |= testFwdTrafoDiagnosis();
  res |= testSingleBlockSuppressesBlending();
  log( L"\n\n" );

  return res;
}


HRESULT TestJobObjBlending::testJobResultsWithMultipleBlending()
{
  // make everything new
  doInit();

  log(L"\n------- Test job results with multiple blending objects ---------\n");

  RETURN_STATUS_FAILED(registerAllInputs(m_work[0]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[1]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[2]));
  
  test::MockCmdFrame frameFirst(&m_work[0]->m_cmd);
  test::MockCmdFrame frameSecond(&m_work[1]->m_cmd, &frameFirst);
  test::MockCmdFrame frameThird(&m_work[2]->m_cmd, &frameSecond);

  log(L"\nSet some useful values to the IpoJobObjs length must be 0.0 and dec lim must different to 0.0");
  m_work[0]->m_ipoJO.setParam(0.0, {1.0, 1.0, 1.0});
  m_work[1]->m_ipoJO.setParam(0.0, {1.0, 1.0, 1.0});
  m_work[2]->m_ipoJO.setParam(0.0, {1.0, 1.0, 1.0});

  log(L"\nSet meta info to the BlendingJobObjs. Meta info needs to be other than first to be able to blend to it.");
  m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  m_work[2]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  RETURN_TEST_RESULT_ANY(m_work[1]->m_blending.getCmdOptMetaInfo() == job::OptMetaInfo::OPT_PERM_AVERAGE, L"\nWritten meta info is not the same as read one");
  
  log(L"\nRun preparation of first command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[0]->m_prepList.runAllJobs(), L"\nRun preparation of first command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\nRun preparation of second command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\nRun execution of first command (should return STS_SWITCH_CMD)...");
  LOG_TEST_RESULT(m_work[0]->m_execList.runAllJobs(), L"\nRun execution of first command (should return STS_SWITCH_CMD)", job::JobResult::STS_SWITCH_CMD);
  m_work[0]->m_cmd.setExecRecCmdResult(cmd::CmdResult::STS_SWITCH_CMD);

  log(L"\nRun execution of second command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[1]->m_execList.runAllJobs(), L"\nRun execution of second command (should return STS_OK)", job::JobResult::STS_OK);

  //simulate adding a new command   
  log(L"\nRun preparation of third command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[2]->m_prepList.runAllJobs(), L"\nRun preparation of third command (should return STS_OK)", job::JobResult::STS_OK);

  //run execution again with a command which is ready to get active.
  m_work[1]->m_execList.resetJobListExecution();
  log(L"\nRun execution of second command (should return STS_SWITCH_CMD)...");
  LOG_TEST_RESULT(m_work[1]->m_execList.runAllJobs(), L"\nRun execution of second command (should return STS_SWITCH_CMD)", job::JobResult::STS_SWITCH_CMD);
  m_work[1]->m_cmd.setExecRecCmdResult(cmd::CmdResult::STS_SWITCH_CMD);

  //run the command execution. no command is ready to get active but already 3 commands are blending.  
  log(L"\nRun execution of third command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[2]->m_execList.runAllJobs(), L"\nRun execution of third command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjBlending::testMaxBlend()
{
  // make everything new
  doInit();

  log(L"\n------- Test cases with max blending objects ---------\n");

  RETURN_STATUS_FAILED(registerAllInputs(m_work[0]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[1]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[2]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[3]));

  test::MockCmdFrame frameFirst(&m_work[0]->m_cmd);
  test::MockCmdFrame frameSecond(&m_work[1]->m_cmd, &frameFirst);
  test::MockCmdFrame frameThird(&m_work[2]->m_cmd, &frameSecond);
  test::MockCmdFrame frameFourth(&m_work[3]->m_cmd, &frameThird); //This command is needed that one more command exist to switch 

  log(L"\nSet some useful values to the IpoJobObjs. Length must be 0.0 and dec lim must different to 0.0");
  m_work[0]->m_ipoJO.setParam(0.0, {1.0, 1.0, 1.0});
  m_work[1]->m_ipoJO.setParam(0.0, {1.0, 1.0, 1.0});
  m_work[2]->m_ipoJO.setParam(0.0, {1.0, 1.0, 1.0});
  m_work[3]->m_ipoJO.setParam(0.0, {1.0, 1.0, 1.0});

  log(L"\nSet meta info to the BlendingJobObjs. Meta info needs to be other than first to be able to blend to it.");
  m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  m_work[2]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  m_work[3]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);

  // run preparation of all 4 commands
  log(L"\nRun preparation of first command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[0]->m_prepList.runAllJobs(), L"\nRun preparation of first command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\nRun preparation of second command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\nRun preparation of third command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[2]->m_prepList.runAllJobs(), L"\nRun preparation of third command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\nRun preparation of fourth command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[3]->m_prepList.runAllJobs(), L"\nRun preparation of fourth command (should return STS_OK)", job::JobResult::STS_OK);

  // run execution for 3 commands. The third command have to return STS_DONT_SWITCH_DONT_FINISH (max blendings are active).
  log(L"\nRun execution of first command (should return STS_SWITCH_CMD)...");
  LOG_TEST_RESULT(m_work[0]->m_execList.runAllJobs(), L"\nRun execution of first command (should return STS_SWITCH_CMD)", job::JobResult::STS_SWITCH_CMD);
  m_work[0]->m_cmd.setExecRecCmdResult(cmd::CmdResult::STS_SWITCH_CMD);

  log(L"\nRun execution of second command (should return STS_SWITCH_CMD)...");
  LOG_TEST_RESULT(m_work[1]->m_execList.runAllJobs(), L"\nRun execution of second command (should return STS_SWITCH_CMD)", job::JobResult::STS_SWITCH_CMD);
  m_work[1]->m_cmd.setExecRecCmdResult(cmd::CmdResult::STS_SWITCH_CMD);

  log(L"\nRun execution of third command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[2]->m_execList.runAllJobs(), L"\nRun execution of third command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\ndone!\n");

  return S_OK;
}


HRESULT TestJobObjBlending::testFwdTrafoDiagnosis()
{
  // make everything new
  doInit();

  log(L"\n------- Test cases for FWD trafo diagnoses ---------\n");

  m_work[0]->m_param.getRef().m_d1 = 5;
  m_work[0]->m_param.getRef().m_d2 = 10;
  m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  RETURN_STATUS_FAILED(registerAllInputs(m_work[0]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[1]));

  test::MockCmdFrame frameFirst(&m_work[0]->m_cmd);
  test::MockCmdFrame frameSecond(&m_work[1]->m_cmd, &frameFirst);

  log(L"\nRun preparation of first command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[0]->m_prepList.runAllJobs(), L"\nRun preparation of first command (should return STS_OK)", job::JobResult::STS_OK);
  TestJobObjBlending::TestCmdKin* mockCmdKin = static_cast<TestJobObjBlending::TestCmdKin*>(m_work[1]->m_cmd.toIKinCmd());

  log(L"\nTest diagnosis in forward transformation joblist: position limit exceeded ...");
  auto dia = m_obj.getDiagnosis();
  mockCmdKin->setResult(job::JobResult::ERR_TRAFO_UNREACHABLE);
  log(L"\nRun preparation of second command (should return ERR_TRAFO_UNREACHABLE)...");
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return ERR_TRAFO_UNREACHABLE)", job::JobResult::ERR_TRAFO_UNREACHABLE);
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED);

  log(L"\nTest diagnosis in forward transformation joblist: General error...");
  mockCmdKin->setResult(job::JobResult::ERR_NOK);
  log(L"\nRun preparation of second command (should return ERR_NOK)...");
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return ERR_NOK)", job::JobResult::ERR_NOK);
  LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST);
  LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_GENERAL_ERROR);

  log(L"\ndone!\n");

  return S_OK;
}


HRESULT TestJobObjBlending::testDoubleBlend( )
{
  // make everything new
  doInit( );

  log( L"\n------- Test cases with two blending objects ---------\n" );

  m_work[0]->m_param.getRef( ).m_d1 = 5;
  m_work[0]->m_param.getRef( ).m_d2 = 10;
  m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  RETURN_STATUS_FAILED( registerAllInputs( m_work[0] ) );
  RETURN_STATUS_FAILED( registerAllInputs( m_work[1] ) );

  test::MockCmdFrame frameFirst( &m_work[0]->m_cmd );
  test::MockCmdFrame frameSecond( &m_work[1]->m_cmd, &frameFirst );
  static_cast<TestCmdKin*>(m_work[0]->m_cmd.toIKinCmd())->setGeometryJobListStart(30);    // simulate, that we have a P2P motion, that does not provide PCS coordinates

  log( L"\nRun preparation of first command (should return STS_OK)..." );
  LOG_TEST_RESULT( m_work[0]->m_prepList.runAllJobs( ), L"\nRun preparation of first command (should return STS_OK)", job::JobResult::STS_OK );

  log( L"\nRun execution of first command (should return STS_OK)..." );
  cmd::KinPose pos {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}};
  m_work[0]->m_ipoKinPos.set( pos );
  m_work[0]->m_ipoJOPtr.set( nullptr );
  LOG_TEST_RESULT( m_work[0]->m_execList.runAllJobs( ), L"\nRun execution of first command (should return STS_OK)", job::JobResult::STS_OK );
  log( L"\nCheck if the resulting position is without blending..." );
  checkPosition( pos, m_work[0]->m_blendedPos );
  m_work[0]->m_ipoJOPtr.set(&m_work[0]->m_ipoJO);    // restore the value

  log( L"\nSet some useful values to the IpoJobObj of the first command" );
  m_work[0]->m_ipoJO.setParam(100.0, {50.0,60.0,60.0});

  log( L"\nSet some useful values to the IpoJobObj of the second command" );
  m_work[1]->m_ipoJO.setParam(80.0, {40.0,40.0,40.0});

  cmd::KinPose targetPos1 {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}};
  cmd::KinPose targetPos2 {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1}};

  m_work[0]->m_pathGeo.setIpoLength(6.123456789);
  m_work[0]->m_targetPos.set( targetPos1 );
  m_work[1]->m_pathGeo.setIpoLength(10.123456789);
  m_work[1]->m_targetPos.set( targetPos2 );

  log(L"\nTest noBlendingToPrevCmd...");
  m_work[1]->m_prepList.resetJobListExecution();
  m_work[1]->m_noBlendingToPrevCmd->set(true);
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);

  m_work[1]->m_prepList.resetJobListExecution();
  m_work[0]->m_noBlendingToPrevCmd->set(true);
  m_work[1]->m_noBlendingToPrevCmd->set(false);
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\nRun preparation of second command (should return STS_OK)...");
  m_work[1]->m_prepList.resetJobListExecution();
  m_work[0]->m_noBlendingToPrevCmd->set(false);
  m_work[1]->m_noBlendingToPrevCmd->set(false);
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);

  log( L"\n\nNow, everything is set up for execution" );

  log( L"\nRun execution of first command with a low ipo time (should return STS_OK)..." );
  m_work[0]->m_execList.resetJobListExecution( );
  m_work[0]->m_ipoLength.set( 0.0 );
  LOG_TEST_RESULT( m_work[0]->m_execList.runAllJobs( ), L"\nRun preparation of first command with a low ipo time (should return STS_OK)", job::JobResult::STS_OK );
  checkPosition( pos, m_work[0]->m_blendedPos );

  log( L"\nRun execution of first command with a high ipo time (should return STS_SWITCH_CMD)..." );
  m_work[0]->m_execList.resetJobListExecution( );
  m_work[0]->m_ipoLength.set( 100.0 );
  LOG_TEST_RESULT( m_work[0]->m_execList.runAllJobs( ), L"\nRun preparation of first command with a high ipo time (should return STS_SWITCH_CMD)", job::JobResult::STS_SWITCH_CMD );
  checkPosition( pos, m_work[0]->m_blendedPos );

  log( L"\nNow, let's switch the commands and run execution of second command with ipo time = 0 (should return STS_OK)..." );
  m_work[1]->m_execList.resetJobListExecution( );
  m_work[1]->m_ipoLength.set( 0.0 );
  m_work[0]->m_cmd.setState( cmd::CmdState::CMD_STATE_ACTIVE );
  m_work[0]->m_ipoKinPos.set( pos );
  cmd::KinPose pos2 {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {2, 4, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  m_work[1]->m_ipoKinPos.set( pos2 );
  LOG_TEST_RESULT( m_work[1]->m_execList.runAllJobs( ), L"\nRun execution of second command with ipo time = 0 (should return STS_OK)", job::JobResult::STS_OK );
  log( L"\n\tbecause targetPos1 == current pos of old command, we should get exactly the current pos of the second command..." );
  checkPosition( pos2, m_work[1]->m_blendedPos );

  log( L"\nNow, set some other current pos of first command (should return STS_OK)..." );
  m_work[1]->m_execList.resetJobListExecution( );
  cmd::KinPose pos3 {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {8, 8, 8, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  m_work[0]->m_ipoKinPos.set( pos3 );
  LOG_TEST_RESULT( m_work[1]->m_execList.runAllJobs( ), L"\nSet some other current pos of first command (should return STS_OK)", job::JobResult::STS_OK );
  log( L"\n\tbecause targetPos1 != current pos of old command, we should get a blended pos..." );
  checkPosition( pos2, m_work[1]->m_blendedPos, false );

  log( L"\nSet the old command to state DONE (should return STS_OK)..." );
  m_work[1]->m_execList.resetJobListExecution( );
  m_work[1]->m_ipoLength.set( 0.0 );
  m_work[0]->m_cmd.setState( cmd::CmdState::CMD_STATE_DONE );
  m_work[0]->m_ipoKinPos.set( pos );
  m_work[1]->m_ipoKinPos.set( pos2 );
  LOG_TEST_RESULT( m_work[1]->m_execList.runAllJobs( ), L"\nSet the old command to state DONE (should return STS_OK)", job::JobResult::STS_OK );
  log( L"\n\tbecause blending is finished, we should get exactly the current pos of the second command..." );
  checkPosition( pos2, m_work[1]->m_blendedPos );

  log( L"\nTry to create a new instance (should return a valid pointer)..." );
  IAmCreatable *tmp = m_work[0]->m_blending.createNew( );
  LOG_TEST_RESULT_ANY( tmp, L"\nNo valid pointer get!" );
  delete tmp;

  log( L"\ndone!\n" );

  return S_OK;
}

HRESULT TestJobObjBlending::testSingleBlockSuppressesBlending()
{
  // Test that isSingleBlockActive() causes execBlendingJob() to return early (STS_OK).
  // For the early return to be reached, m_currentIpoJobObject must be non-null (otherwise
  // execBlendingJob returns early for a different reason). registerAllInputs() plus a
  // MockCmdFrame is sufficient - no preparation pipeline or switchLength required.

  doInit();

  log(L"\n------- Test: SingleBlock suppresses blending ---------\n");

  RETURN_STATUS_FAILED(registerAllInputs(m_work[0]));
  test::MockCmdFrame frame(&m_work[0]->m_cmd);

  auto setCEMState = [this](motion::core::data::CEMState state)
  {
    static_cast<test::MockCEMData&>(m_obj.getObjData().getCEMData()).m_stateMachine.m_state = state;
  };

  log(L"\nCEM_SINGLE: execBlendingJob must return STS_OK (blending suppressed)...");
  setCEMState(motion::core::data::CEMState::CEM_SINGLE);
  LOG_TEST_RESULT(m_work[0]->m_execList.runAllJobs(), L"\nCEM_SINGLE: expect STS_OK", job::JobResult::STS_OK);

  log(L"\nCEM_SINGLE_PRESELECTED: execBlendingJob must return STS_OK (blending suppressed)...");
  setCEMState(motion::core::data::CEMState::CEM_SINGLE_PRESELECTED);
  m_work[0]->m_execList.resetJobListExecution();
  LOG_TEST_RESULT(m_work[0]->m_execList.runAllJobs(), L"\nCEM_SINGLE_PRESELECTED: expect STS_OK", job::JobResult::STS_OK);

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjBlending::testSingleBlend( )
{
  // make everything new
  doInit( );

  log( L"\n------- Test cases with a single blending object ---------\n" );

  m_work[0]->m_param.getRef( ).m_d1 = 1;
  m_work[0]->m_param.getRef( ).m_d2 = 2;
  m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  RETURN_STATUS_FAILED( registerAllInputs( m_work[0] ) );
  RETURN_STATUS_FAILED( registerAllInputs( m_work[1] ) );

  log( L"\nHave no frame and run preparation (should return STS_OK)..." );
  LOG_TEST_RESULT( m_work[0]->m_prepList.runAllJobs( ), L"\nHave no frame and run preparation (should return STS_OK)", job::JobResult::STS_OK );
  test::MockCmdFrame frame( &m_work[0]->m_cmd );

  log( L"\nTest with frame and run preparation (should return STS_OK)..." );
  m_work[0]->m_prepList.resetJobListExecution( );
  LOG_TEST_RESULT( m_work[0]->m_prepList.runAllJobs( ), L"\nTest with frame and run preparation (should return STS_OK)", job::JobResult::STS_OK );

  test::MockCmdFrame frame2( &m_work[1]->m_cmd, &frame );
  m_work[0]->m_cmd.clearBlend( );
  log( L"\nTest with frame, two commands and run preparation (should return STS_OK)..." );
  LOG_TEST_RESULT( m_work[1]->m_prepList.runAllJobs( ), L"\nTest with frame, two commands and run preparation (should return STS_OK)", job::JobResult::STS_OK );

  log( L"\nJobObjectString: \"%ls\"", test::StringHelper::utf8ToWide( m_work[0]->m_blending.getJobString( ).c_str( ) ).c_str( ) );

  log( L"\ndone!\n" );

  return S_OK;
}

HRESULT TestJobObjBlending::testSafeZoneLineDoubleBlend()
{
  // make everything new
  doInit();

  log(L"\n------- Check calculation of additional safe zone line with two blending objects ---------\n");

  // Only check the mechanism, the values do not matter

  m_work[0]->m_param.getRef().m_d1 = 5.0;
  m_work[0]->m_param.getRef().m_d2 = 10.0;
  m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);
  log(L"\nInit safe zone line for first and second command with one dummy line.");
  cmd::SafeZoneLineT addDummyLine{};
  m_work[0]->m_curSafeZoneLines.getRef().m_lines.push_back(addDummyLine);
  m_work[1]->m_curSafeZoneLines.getRef().m_lines.push_back(addDummyLine);
  auto sizeCmd1SafeZoneLines = m_work[0]->m_curSafeZoneLines.getRef().m_lines.size();
  auto sizeCmd2SafeZoneLines = m_work[1]->m_curSafeZoneLines.getRef().m_lines.size();

  RETURN_STATUS_FAILED(registerAllInputs(m_work[0]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[1]));

  m_work[0]->m_pathGeo.setIpoLength(2.0);
  static_cast<TestCmdKin*>(m_work[0]->m_cmd.toIKinCmd())->setGeoData({0.5, 0.5}, {1.0, 0.0});

  test::MockCmdFrame frameFirst(&m_work[0]->m_cmd);
  test::MockCmdFrame frameSecond(&m_work[1]->m_cmd, &frameFirst);

  log(L"\nRun preparation of first command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[0]->m_prepList.runAllJobs(), L"\nRun preparation of first command (should return STS_OK)", job::JobResult::STS_OK);
  
  log(L"\nSet some useful values to the IpoJobObj of the first command");
  m_work[0]->m_ipoJO.setParam(100.0, { 50.0,60.0,60.0 });

  log(L"\nSet some useful values to the IpoJobObj of the second command");
  m_work[1]->m_ipoJO.setParam(80.0, { 40.0,40.0,40.0 });

  m_work[1]->m_pathGeo.setIpoLength(3.0);
  static_cast<TestCmdKin*>(m_work[1]->m_cmd.toIKinCmd())->setGeoData({2.5, 0.5}, {0.0, 1.0});

  log(L"\nRun preparation of second command (should return STS_OK)...");
  LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);

  log(L"\nFor first command expect only the dummy safe zone line and no additional line...");
  LOG_TEST_RESULT_ANY((m_work[0]->m_newSafeZoneLines->get().m_lines.size() == sizeCmd1SafeZoneLines), L"\nNo additional line expected");
  log(L"\nFor second command expect the dummy safe zone line and an additional line...");
  RETURN_TEST_RESULT_ANY((m_work[1]->m_newSafeZoneLines->get().m_lines.size() == (sizeCmd2SafeZoneLines + 1)), L"\nAdditional line expected");

  log(L"\nCheck start point of additional safe zone line...");
  const double ADD_LINE_START[2] {0.5, 0.5};    // same as the start position of the first line, because blending distance is larger than path length
  const double ADD_LINE_END[2] {2.5, 3.5};      // same as the end position of the second line, because blending distance is larger than path length

  cmd::SafeZoneLineT addLine = m_work[1]->m_newSafeZoneLines->get().m_lines.at(1);
  LOG_TEST_RESULT_FLT(addLine.m_start.m_axes[0], L"\nWrong start position axis[0]", ADD_LINE_START[0], STD_EPS);
  LOG_TEST_RESULT_FLT(addLine.m_start.m_axes[1], L"\nWrong start position axis[1]", ADD_LINE_START[1], STD_EPS);
  log(L"\nCheck end point of additional safe zone line...");
  LOG_TEST_RESULT_FLT(addLine.m_end.m_axes[0], L"\nWrong end position axis[0]", ADD_LINE_END[0], STD_EPS);
  LOG_TEST_RESULT_FLT(addLine.m_end.m_axes[1], L"\nWrong end position axis[1]", ADD_LINE_END[1], STD_EPS);

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjBlending::testCmdTransitionBlend()
{
  // make everything new
  doInit();

  log(L"\n------- Test enforcement of full stop at the end of the command ---------\n");

  // Only check the mechanism, the values do not matter

  m_work[0]->m_param.getRef().m_d1 = 5.0;
  m_work[0]->m_param.getRef().m_d2 = 10.0;
  m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);

  // return the second command, when a look ahead is done
  static_cast<TestLookAhead*>(m_obj.getLookAhead())->setLHCmd(&m_work[1]->m_cmd);

  RETURN_STATUS_FAILED(registerAllInputs(m_work[0]));
  RETURN_STATUS_FAILED(registerAllInputs(m_work[1]));

  const StopAtCmdEnd* stopCmdAtEnd{};
  RETURN_TEST_RESULT(StopAtCmdEnd::registerRead(&m_work[0]->m_handler, &job::SectionNameList::g_initCmdTransitionLim, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjBlending::testCmdTransitionBlend()", stopCmdAtEnd),
                     L"\nCan't register intput!", job::JobResult::STS_OK);

  m_work[0]->m_pathGeo.setIpoLength(0.123456789);

  test::MockCmdFrame frameFirst(&m_work[0]->m_cmd);
  test::MockCmdFrame frameSecond(&m_work[1]->m_cmd, &frameFirst);

  {
    log(L"\nRun preparation of first command (should return STS_OK)...");
    LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);  // simulate look-ahead
    LOG_TEST_RESULT(m_work[0]->m_prepList.runAllJobs(), L"\nRun preparation of first command (should return STS_OK)", job::JobResult::STS_OK);
    log(L"\nCheck if the command should stop at the end (expect TRUE, because blending is active)...");
    LOG_TEST_RESULT(stopCmdAtEnd->get(), L"\nExpected to stop at the end of the command!", true);
  }

  {
    static_cast<TestLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::ERR_DATA_NOT_EXIST);
    m_work[0]->m_prepList.resetJobListExecution();
    log(L"\nRun preparation of first command, but look ahead tells, that there is no second command (should return STS_OK)...");
    LOG_TEST_RESULT(m_work[0]->m_prepList.runAllJobs(), L"\nRun preparation of first command (should return STS_OK)", job::JobResult::STS_OK);
    log(L"\nCheck if the command should stop at the end (expect FALSE, because although blending is active, there is no following command)...");
    LOG_TEST_RESULT(stopCmdAtEnd->get(), L"\nExpected not to stop at the end of the command!", false);
  }

  {
    static_cast<TestLookAhead*>(m_obj.getLookAhead())->setReturnValue(job::JobResult::ERR_JOBLIST_NOT_FOUND);
    m_work[0]->m_prepList.resetJobListExecution();
    log(L"\nRun preparation of first command, but look ahead returns an error (should return ERR_JOBLIST_NOT_FOUND)...");
    LOG_TEST_RESULT(m_work[0]->m_prepList.runAllJobs(), L"\nRun preparation of first command (should return ERR_JOBLIST_NOT_FOUND)", job::JobResult::ERR_JOBLIST_NOT_FOUND);
  }


  {
    log(L"\n\n------- Test pre corner command is still running, but post corner command has completed its entire way and has a transition end velocity > 0.0. Expect Error ---------");
    // make everything new
    doInit();
   
    RETURN_STATUS_FAILED(registerAllInputs(m_work[0]));
    RETURN_STATUS_FAILED(registerAllInputs(m_work[1]));

    // Only check the mechanism, the values do not matter
    double ipoLength = 1.23;
    m_work[1]->m_ipoLength.getRef() = 1.23;
    m_work[1]->m_pathGeo.setIpoLength(ipoLength);
    m_work[1]->m_cmdTransLim.getRef().m_velLimitEnd = 2.1;
    m_work[1]->m_blending.setCmdOptMetaInfo(job::OptMetaInfo::OPT_PERM_AVERAGE);

    //pre corner command should return STS_SWITCH_CMD
    m_work[0]->m_cmd.setExecRecCmdResult(cmd::CmdResult::STS_SWITCH_CMD);
    test::MockCmdFrame framePreCorner(&m_work[0]->m_cmd);
    test::MockCmdFrame framePostCorner(&m_work[1]->m_cmd, &framePreCorner);

    log(L"\nRun preparation of second command (should return STS_OK)...");
    LOG_TEST_RESULT(m_work[1]->m_prepList.runAllJobs(), L"\nRun preparation of second command (should return STS_OK)", job::JobResult::STS_OK);
    log(L"\nRun execution of second command with transition end velocity > 0.0 and ipoLength == geoIpoLenght (should return ERR_NOK)...");
    LOG_TEST_RESULT(m_work[1]->m_execList.runAllJobs(), L"\nRun execution of second command (should return ERR_NOK)", job::JobResult::ERR_NOK);

    log(L"\nCheck diagnosis.  ...");
    auto dia = m_obj.getDiagnosis();
    LOG_TEST_RESULT(dia->getMainDiagCode(), L"\nUnexpected main diagnosis code", MAIN_DIAG_MOTION_CORE_F2_CMDOPT_BLENDING);
    LOG_TEST_RESULT(dia->getDetailedDiagCode(), L"\nUnexpected detailed diagnosis code", DETAILED_DIAG_BLEND_SWITCH_CMD_BLOCKED_END_VEL_EXIST);
  }
  log(L"\ndone!\n");

  return S_OK;
}


HRESULT TestJobObjBlending::testErrorHandling( )
{
  HRESULT res = S_OK;

  // make everything new
  doInit( );

  log( L"\n------- Test some error handling ---------\n" );
  job::JobObjBlending *blend = &m_work[0]->m_blending;
  job::JobList *prep = &m_work[0]->m_prepList;
  job::JobDataHandler *handler = &m_work[0]->m_handler;

  log( L"\nTry run addJobsToJoblist() without a joblist (should return ERR_JOB_NOT_FOUND)..." );
  LOG_TEST_RESULT( blend->addJobsToJoblist( nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION ), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_INVALID_POINTER );

  log( L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)..." );
  LOG_TEST_RESULT( blend->addJobsToJoblist( prep, static_cast<job::JobListTypes>( -1 ) ), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND );

  log(L"\nTry run addJobsToJoblist() with an valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(blend->addJobsToJoblist( prep, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log( L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)..." );
  LOG_TEST_RESULT( blend->registerOutputs( nullptr ), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER );

  log( L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)..." );
  LOG_TEST_RESULT( blend->registerInputs( nullptr ), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER );

  log( L"\nTry run registerInputs() without any outputs defined (should return STS_OK)..." );
  LOG_TEST_RESULT( blend->registerInputs( handler ), L"Command should return STS_OK.", job::JobResult::STS_OK);

  IJobObjIpoKinPtr ipoptr;
  RETURN_TEST_FAILED(IJobObjIpoKinPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjBlending::testErrorHandling() (not really written)", &ipoptr), L"\nCan't register output IIpoJobKin");
  log(L"\nTry run registerInputs() with only one output defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(blend->registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  SafeZoneLines lines;
  RETURN_TEST_FAILED(SafeZoneLines::registerPublishMutable(handler, &job::SectionNameList::g_safeZoneInit, "TestJobObjBlending::testErrorHandling() (not really written)", lines), L"\nCan't register output SafeZoneLines");
  log(L"\nTry run registerInputs() with only one output defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(blend->registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  motion::core::ICmdPtr icmdptr;
  motion::core::IObjPtr iobjptr;
  IpoKinPos ipoKinPos;
  IpoKinVel ipoKinVel;
  InterpolatedLength ipoLength;
  KinematicsPos kinPos;
  test::MockGeometryReadWrite pathGeo;
  IGeometryReadWritePtr iPathGeo {&pathGeo};
  motion::core::cmd::OptBlending opt;
  opt.getRef().m_d1 = -1;
  opt.getRef().m_d2 = 3;
  test::MockKinObject kinMock {};
  iobjptr.getRef() = kinMock.toIObj();
  RETURN_TEST_FAILED( ICmdPtr::registerPublish( handler, &job::SectionNameList::g_cmdData, "TestJobObjBlending::testErrorHandling() (not really written)", &icmdptr ), L"\nCan't register output ICmdPtr" );
  RETURN_TEST_FAILED( IObjPtr::registerPublish( handler, &job::SectionNameList::g_objData, "TestJobObjBlending::testErrorHandling() (not really written)", &iobjptr ), L"\nCan't register output IObjPtr" );
  RETURN_TEST_FAILED( IpoKinPos::registerPublish( handler, &job::SectionNameList::g_execGeometry, "TestJobObjBlending::testErrorHandling() (not really written)", &ipoKinPos ), L"\nCan't register output IpoKinPos" );
  RETURN_TEST_FAILED( IpoKinVel::registerPublish( handler, &job::SectionNameList::g_execGeometry, "TestJobObjBlending::testErrorHandling() (not really written)", &ipoKinVel ), L"\nCan't register output IpoKinVel" );
  RETURN_TEST_FAILED( InterpolatedLength::registerPublish( handler, &job::SectionNameList::g_cmdData, "TestJobObjBlending::testErrorHandling() (not really written)", &ipoLength ), L"\nCan't register output InterpolatedLength" );
  RETURN_TEST_FAILED( KinematicsPos::registerPublish(handler, &job::SectionNameList::g_geometryPathPCS, "TestJobObjBlending::testErrorHandling() (not really written)", &kinPos), L"\nCan't register output InterpolatedLength");
  RETURN_TEST_FAILED( IGeometryReadWritePtr::registerPublish( handler, &job::SectionNameList::g_cmdData, "TestJobObjPolyTrans::testCalculateTransitionJob()", &iPathGeo), L"\nCan't register output!");

  log( L"\nTry run registerInputs() with all outputs defined (should return STS_OK)..." );
  LOG_TEST_RESULT( blend->registerInputs( handler ), L"Command should return STS_OK.", job::JobResult::STS_OK );

  log( L"\nTry run registerOutputs() with all outputs defined (should return STS_OK)..." );
  LOG_TEST_RESULT( blend->registerOutputs( handler ), L"Command should return STS_OK.", job::JobResult::STS_OK );

  log( L"\nTry run registerOutputs() again (should return ERR_DATA_DOUBLE_WRITE)..." );
  LOG_TEST_RESULT( blend->registerOutputs( handler ), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE );


  log( L"\nSet job data with nullptr (should return ERR_INVALID_PARAMETER)..." );
  LOG_TEST_RESULT( blend->setJobData( nullptr ), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER );

  log( L"\nCheck parameter with nullptr (should return ERR_INVALID_PARAMETER)..." );
  dia::Dia diag;
  LOG_TEST_RESULT( blend->checkParameter( nullptr, &diag ), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER );

  log( L"\nCheck parameter with negative values (should return ERR_NOK)..." );
  LOG_TEST_RESULT( blend->checkParameter( &opt, &diag ), L"Command should return ERR_NOK.", job::JobResult::ERR_NOK );

  log(L"\nCheck parameter with positive values (should return STS_OK)...");
  opt.getRef().m_d1 = 1;
  LOG_TEST_RESULT(blend->checkParameter(&opt, &diag), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nSet job data and read it back...");
  LOG_TEST_RESULT(blend->setJobData(&opt), L"Command should return STS_OK.", job::JobResult::STS_OK);
  auto container = blend->getJobData();
  auto jobData = motion::core::cmd::OptBlending::safeCast(container);
  LOG_TEST_RESULT_SET_PTR(jobData, L"Pointer must be valid!");
  LOG_TEST_RESULT_FLT(jobData->get().m_d1, L"Commanded value should be 1.0", 1.0, STD_EPS);

  log( L"\ndone!\n" );

  return res;
}



HRESULT TestJobObjBlending::registerAllInputs( CmdData *data )
{
  RETURN_STATUS_FAILED( data->m_blending.setJobData( &data->m_param ) );

  RETURN_TEST_FAILED( ICmdPtr::registerPublish( &data->m_handler, &job::SectionNameList::g_cmdData, "TestJobObjBlending::registerAllInputs()", &data->m_iCmdPtr ), L"\nCan't register output ICmdPtr" );
  RETURN_TEST_FAILED( IObjPtr::registerPublish( &data->m_handler, &job::SectionNameList::g_objData, "TestJobObjBlending::registerAllInputs()", &data->m_iObjPtr ), L"\nCan't register output IObjPtr" );
  RETURN_TEST_FAILED( IJobObjIpoKinPtr::registerPublish( &data->m_handler, &job::SectionNameList::g_cmdData, "TestJobObjBlending::registerAllInputs()", &data->m_ipoJOPtr ), L"\nCan't register output IJobObjIpoKinPtr" );
  RETURN_TEST_FAILED( IpoKinPos::registerPublish( &data->m_handler, &job::SectionNameList::g_execGeometry, "TestJobObjBlending::registerAllInputs()", &data->m_ipoKinPos ), L"\nCan't register output IpoKinPos" );
  RETURN_TEST_FAILED( IpoKinVel::registerPublish( &data->m_handler, &job::SectionNameList::g_execGeometry, "TestJobObjBlending::registerAllInputs()", &data->m_ipoKinVel ), L"\nCan't register output IpoKinVel" );
  RETURN_TEST_FAILED( InterpolatedLength::registerPublish( &data->m_handler, &job::SectionNameList::g_cmdData, "TestJobObjBlending::registerAllInputs()", &data->m_ipoLength ), L"\nCan't register output InterpolatedLength" );
  RETURN_TEST_FAILED( cmd::CmdKinPosition::registerPublish( &data->m_handler, &job::SectionNameList::g_cmdData, "TestJobObjBlending::registerAllInputs()", &data->m_targetPos ), L"\nCan't register output CmdKinPosition" );
  data->m_pathGeo.setIpoLength(0.5);
  RETURN_TEST_FAILED( IGeometryReadPtr::registerPublish(&data->m_handler, &job::SectionNameList::g_cmdData, "TestJobObjIpoKin ", &data->m_iGeoPtr), L"\nCan't register output IGeometryReadPtr");
  RETURN_TEST_FAILED( SafeZoneLines::registerPublishMutable( &data->m_handler, &job::SectionNameList::g_safeZoneInit, "TestJobObjBlending::registerAllInputs()", data->m_curSafeZoneLines), L"\nCan't register output SafeZoneLines" );
  RETURN_TEST_FAILED( CmdTransitionLimit::registerPublish(&data->m_handler, &job::SectionNameList::g_initCmdTransitionLim, "TestJobObjBlending::registerAllInputs()", &data->m_cmdTransLim), L"\nCan't register output CmdTransitionLimit");
  RETURN_TEST_FAILED( data->m_blending.registerInputs( &data->m_handler ), L"Command should return STS_OK." );
  RETURN_TEST_FAILED( data->m_blending.registerOutputs( &data->m_handler ), L"Command should return STS_OK." );

  RETURN_TEST_FAILED( IpoKinPos::registerRead( &data->m_handler, &job::SectionNameList::g_execFinal, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjBlending", data->m_blendedPos ), L"\nCan't register input BlendedPos" );
  RETURN_TEST_FAILED( SafeZoneLines::registerRead( &data->m_handler, &job::SectionNameList::g_safeZoneCheck, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobObjBlending", data->m_newSafeZoneLines), L"\nCan't register input SafeZoneLines" );
  RETURN_TEST_FAILED( NoBlendingToPrevCmd::registerReadMutable(&data->m_handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjBlending", data->m_noBlendingToPrevCmd), L"\nCan't register input NoBlendingToPrevCmd");

  RETURN_TEST_FAILED( data->m_blending.addJobsToJoblist( &data->m_prepList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION ), L"Cant register jobs!" );
  RETURN_TEST_FAILED( data->m_blending.addJobsToJoblist( &data->m_execList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION ), L"Cant register jobs!" );

  return S_OK;
}

HRESULT TestJobObjBlending::checkPosition( const motion::core::cmd::KinPose &expect, const motion::core::IpoKinPos *blendedPos, bool expectEqual )
{
  RETURN_TEST_RESULT_SET_PTR( blendedPos, L"\nBlendPos is not set!" );

  bool same = true;
  for ( std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i )
  {
    same = same && ( fabs( blendedPos->get( ).m_axes[i] - expect.m_axes[i] ) < ipo::STD_IPO_IN_POS );
  }
  if ( same == expectEqual )
  {
    log( L"<DARK_GREEN><b>success.</b></DARK_GREEN>" );
    return S_OK;
  }
  error( L"\nPosition differ!" );
  log( L"\n\texpected: " );
  for ( std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i )
  {
    log( L"  %0.3f", expect.m_axes[i] );
  }
  log( L"\n\tfound:    " );
  for ( std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i )
  {
    log( L"  %0.3f", blendedPos->get( ).m_axes[i] );
  }
  return E_FAIL;
}

TestJobObjBlending::CmdData::CmdData( IObj *obj ) : m_cmd( &m_blending, &m_handler, &m_execList )
{
  m_iCmdPtr.set( &m_cmd );
  m_iObjPtr.set( obj );
  m_ipoJOPtr.set( &m_ipoJO );
}
