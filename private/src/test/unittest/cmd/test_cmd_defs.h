#pragma once

// ---------------------------------------------------------------------------
//
//! @file       test_cmd_defs.h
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
//! This header file is part of the motion library and defines the tests for 
//! the command class.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include <functional>
#include <map>

#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/cmd_statusdefs.h"
#include "motion/jobs/defines/kin_basic_defs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
//! @class TestCmdDefs
//! Test class for methods of the command defs header.
class TestCmdDefs : public xTST_Test2
{
public:
  //! Constructor
  TestCmdDefs( ) = default;
  //! Destructor
  virtual ~TestCmdDefs() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Cmd.Defs");
  TEST_DECLARE_DESCRIPTION("Test of methods of the command defs header");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_MW);
      

  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest() final;


private:  // types


private:  // methods

  //! @brief   test all stringifier and unstringifier
  //! @return  S_OK, when tests were successful
  HRESULT testAllStringifier( );

  //! @brief Test misc functions
  //! @return S_OK, when test was successful
  HRESULT testMisc();


private:  // data

  static const std::map<motion::core::cmd::CmdState, std::string> s_testDataCmdState;                     //!< test data for CmdState
  static const std::map<motion::core::cmd::CmdOptType, std::string> s_testDataCmdOptType;                 //!< test data for CmdOptType
  static const std::map<motion::core::cmd::CmdOptPermType, std::string> s_testDataCmdOptPermType;         //!< test data for CmdOptPermType
  static const std::map<motion::core::cmd::CmdJogDir, std::string> s_testDataCmdJogDir;                   //!< test data for CmdJogDir
  static const std::map<motion::core::cmd::axs::AxsCmdType, std::string> s_testDataAxsCmdType;            //!< test data for AxsCmdType
  static const std::map<motion::core::cmd::kin::KinCmdType, std::string> s_testDataKinCmdType;            //!< test data for KinCmdType
  static const std::map<motion::core::cmd::kin::KinCmdOptType, std::string> s_testDataKinCmdOptType;      //!< test data for KinCmdOptType
  static const std::map<motion::core::cmd::kin::CmdTargetCOS, std::string> s_testDataTargetCOS;           //!< test data for CmdTargetCOS
  static const std::map<motion::core::cmd::kin::CmdTargetCOS, std::string> s_testDataLowerCaseTargetCOS;  //!< test data for cmdCOStoLowerString
  static const std::map<motion::core::cmd::CmdHomingDir, std::string> s_testDataCmdHomingDir;             //!< test data for CmdHomingDir
  static const std::map<motion::core::cfg::FeedGroup, std::string> s_testDataFeedGroup;                   //!< test data for FeedGroup;
  static const std::map<motion::core::cmd::CmdResult, std::string> s_testDataCmdResult;                   //!< test data for CmdResult
  static const std::map<motion::core::cmd::ReEntryApproach, std::string> s_testDataReEntryApproach;       //!< test data for ReEntryApproach
  static const std::map<motion::core::cmd::ReEntryMode, std::string> s_testDataReEntryMode;               //!< test data for ReEntryMode
  static const std::map<motion::core::cmd::KinCmdRetraceMoveDir, std::string> s_testDataRetraceMoveDir;   //!< test data for KinCmdRetraceMoveDir
  static const std::map<motion::core::cmd::KinCmdRetraceStep, std::string> s_testDataRetraceStep;         //!< test data for KinCmdRetraceStep


  static const std::map<std::string, motion::core::cmd::CmdOptPermType> s_testDataCmdOptPermTypeRev;  //!< test data for unstringifier of CmdOptPermType
  static const std::map<std::string, motion::core::cmd::CmdJogDir> s_testDataCmdJogDirRev;            //!< test data for unstringifier of CmdJogDir
  static const std::map<std::string, motion::core::cmd::kin::CmdTargetCOS> s_testDataTargetCOSRev;    //!< test data for unstringifier of CmdTargetCOS
  static const std::map<std::string, motion::core::cmd::CmdHomingDir> s_testDataCmdHomingDirRev;      //!< test data for unstringifier of CmdHomingDir
  static const std::map<std::string, motion::core::cfg::FeedGroup> s_testDataFeedGroupRev;            //!< test data for unstringifier of FeedGroup;
  static const std::map< std::string, motion::core::cmd::ReEntryApproach> s_testDataReEntryApproachRev;  //!< test data for unstringifier of ReEntryApproach
};
