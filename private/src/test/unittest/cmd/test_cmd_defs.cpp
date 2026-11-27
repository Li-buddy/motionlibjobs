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
//! This header file is part of the motion library and implements the tests for 
//! the command class.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"

#include "test_cmd_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"


#include "motion/test/result_helper.h"
#include "motion/test/test_helper.h"


#include "mockup_pool.h"

using namespace motion::core;

REGISTER_TEST(TestCmdDefs);
REGISTER_TEST_TO_GROUP(TestCmdDefs, AutoTest);
REGISTER_TEST_TO_GROUP(TestCmdDefs, NoDepTest);
REGISTER_TEST_TO_GROUP(TestCmdDefs, MiscTest);


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


const std::map<cmd::CmdState, std::string> TestCmdDefs::s_testDataCmdState{
  { cmd::CmdState::CMD_STATE_CREATED ,    "CREATED" },
  { cmd::CmdState::CMD_STATE_IN_BUFFER ,  "INBUFFER" },
  { cmd::CmdState::CMD_STATE_PREPARED ,   "PREPARED" },
  { cmd::CmdState::CMD_STATE_ACTIVE ,     "ACTIVE" },
  { cmd::CmdState::CMD_STATE_DONE ,       "DONE" },
  { cmd::CmdState::CMD_STATE_ABORTED ,    "ABORTED" },
  { cmd::CmdState::CMD_STATE_OUTDATED ,   "OUTDATED" },
  { static_cast<cmd::CmdState>(12345) ,   "" },
};

const std::map<cmd::CmdOptType, std::string> TestCmdDefs::s_testDataCmdOptType{
  { cmd::CmdOptType::CMD_OPT_BLEND ,          "Blend" },
  { cmd::CmdOptType::CMD_OPT_PCS ,            "PCS" },
  { cmd::CmdOptType::CMD_OPT_PCS_TOOL ,       "PCSTool" },
  { cmd::CmdOptType::CMD_OPT_MCS_BASE ,       "MCSBase" },
  { cmd::CmdOptType::CMD_OPT_MCS_ORI ,        "MCSOri" },
  { cmd::CmdOptType::CMD_OPT_MCS_ADD ,        "MCSAdd" },
  { cmd::CmdOptType::CMD_OPT_SAFE_ZONES ,     "SafeZones" },
  { cmd::CmdOptType::CMD_OPT_CONT_MOTION ,    "ContMotion" },
  { cmd::CmdOptType::CMD_OPT_KIN_AXS_DYN_LIM, "KinAxsDynLim" },
  { cmd::CmdOptType::CMD_OPT_POLY_TRANS,       "PolyTrans" },
  { cmd::CmdOptType::CMD_OPT_FEED_GROUP,       "FeedGroup" },
  { cmd::CmdOptType::CMD_OPT_ACTIVE_PLANE,     "ActivePlane" },
  { cmd::CmdOptType::CMD_OPT_TOOL_LENGTHS,     "ToolLengths" },
  { cmd::CmdOptType::CMD_OPT_TOOL_SELECT,      "ToolSelect" },
  { cmd::CmdOptType::CMD_OPT_RADIAL_ACC_LIMIT, "RadialAccLimit" },
  { cmd::CmdOptType::CMD_OPT_RETRACE,          "Retrace" },
  { cmd::CmdOptType::CMD_OPT_RETRACE_GENERATED,"RetraceGenerated" },

  { cmd::CmdOptType::CMD_OPT_UNDEF ,          "undef" },
  { static_cast<cmd::CmdOptType>( 12345 ),    "" },
};

const std::map<cmd::CmdOptPermType, std::string> TestCmdDefs::s_testDataCmdOptPermType{
  { cmd::CmdOptPermType::ONCE ,                "Once" },
  { cmd::CmdOptPermType::PERMANENT_ON ,        "PermOn" },
  { cmd::CmdOptPermType::PERMANENT_OFF ,       "PermOff" },
  { static_cast<cmd::CmdOptPermType>( 12345 ), "" },
};

const std::map<cmd::CmdJogDir, std::string> TestCmdDefs::s_testDataCmdJogDir{
  { cmd::CmdJogDir::NEGATIVE ,            "-" },
  { cmd::CmdJogDir::POSITIVE ,            "+" },
  { static_cast<cmd::CmdJogDir>( 12345 ), "" },
};

const std::map<cmd::CmdHomingDir, std::string> TestCmdDefs::s_testDataCmdHomingDir{
  { cmd::CmdHomingDir::NEGATIVE ,            "-" },
  { cmd::CmdHomingDir::POSITIVE ,            "+" },
  { static_cast<cmd::CmdHomingDir>( 12345 ), "" },
};

const std::map<cmd::axs::AxsCmdType, std::string> TestCmdDefs::s_testDataAxsCmdType{
  { cmd::axs::AxsCmdType::AXS_CMD_UNDEF,         "undef" },
  { cmd::axs::AxsCmdType::AXS_CMD_POS_ABS,       "PosAbs" },
  { cmd::axs::AxsCmdType::AXS_CMD_POS_ADD,       "PosAdd" },
  { cmd::axs::AxsCmdType::AXS_CMD_POS_REL,       "PosRel" },
  { cmd::axs::AxsCmdType::AXS_CMD_POWER,         "Power" },
  { cmd::axs::AxsCmdType::AXS_CMD_RESET,         "Reset" },
  { cmd::axs::AxsCmdType::AXS_CMD_ADDTOKIN,      "AddToKin" },
  { cmd::axs::AxsCmdType::AXS_CMD_REMOVEFROMKIN, "RemoveFromKin" },
  { cmd::axs::AxsCmdType::AXS_CMD_ADDTOGANTRY,      "AddToGantry" },
  { cmd::axs::AxsCmdType::AXS_CMD_REMOVEFROMGANTRY, "RemoveFromGantry" },
  { cmd::axs::AxsCmdType::AXS_CMD_ABORT,         "Abort" },
  { cmd::axs::AxsCmdType::AXS_CMD_ESTOP,         "EStop" },
  { cmd::axs::AxsCmdType::AXS_CMD_JOG_ABS,       "JogAbs" },
  { cmd::axs::AxsCmdType::AXS_CMD_JOG_REL,       "JogRel" },
  { cmd::axs::AxsCmdType::AXS_CMD_VELOCITY,      "Velocity" },
  { cmd::axs::AxsCmdType::AXS_CMD_PROBE,         "Probe" },
  { cmd::axs::AxsCmdType::AXS_CMD_PROBEABORT,    "ProbeAbort" },
  { cmd::axs::AxsCmdType::AXS_CMD_STANDSTILL,    "StandStill" },
  { cmd::axs::AxsCmdType::AXS_CMD_SLAVE,         "Slave" },
  { cmd::axs::AxsCmdType::AXS_CMD_GANTRYSLAVE,   "GantrySlave" },
  { cmd::axs::AxsCmdType::AXS_CMD_SYNCSLAVE,     "SyncSlave" },
  { cmd::axs::AxsCmdType::AXS_CMD_DUMMY,         "Dummy" },
  { cmd::axs::AxsCmdType::AXS_CMD_INTERRUPT,     "Interrupt" },
  { cmd::axs::AxsCmdType::AXS_CMD_CONTINUE,      "Continue" },
  { cmd::axs::AxsCmdType::AXS_CMD_GENERIC_PROXY, "AxsCmdGenericProxy" },
  { cmd::axs::AxsCmdType::AXS_CMD_HOMING,        "Homing" },
  { cmd::axs::AxsCmdType::AXS_CMD_STOP,          "Stop" },
  { cmd::axs::AxsCmdType::AXS_CMD_TORQUE,        "Torque" },
  { cmd::axs::AxsCmdType::AXS_CMD_WAIT_EXEC,     "WaitExec"},
  { static_cast<cmd::axs::AxsCmdType>( 12345 ),  "" },
};

const std::map<cmd::kin::KinCmdType, std::string> TestCmdDefs::s_testDataKinCmdType{
  { cmd::kin::KinCmdType::KIN_CMD_UNDEF,                 "undef" },
  { cmd::kin::KinCmdType::KIN_CMD_DUMMY,                 "Dummy" },
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_ABS,              "MoveAbs" },
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_REL,              "MoveRel" },
  { cmd::kin::KinCmdType::KIN_CMD_GROUP_ENA,             "GroupEna" },
  { cmd::kin::KinCmdType::KIN_CMD_GROUP_DIS,             "GroupDis" },
  { cmd::kin::KinCmdType::KIN_CMD_RESET,                 "Reset" },
  { cmd::kin::KinCmdType::KIN_CMD_ABORT,                 "Abort" },
  { cmd::kin::KinCmdType::KIN_CMD_JOG_ABS,               "JogAbs" },
  { cmd::kin::KinCmdType::KIN_CMD_JOG_REL,               "JogRel" },
  { cmd::kin::KinCmdType::KIN_CMD_INTERRUPT,             "Interrupt" },
  { cmd::kin::KinCmdType::KIN_CMD_CONTINUE,              "Continue" },
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_ABS,       "MoveDirectAbs" },
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_REL,       "MoveDirectRel" },
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_ABS, "MoveDirectAsyncAbs"},
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_REL, "MoveDirectAsyncRel"},
  { cmd::kin::KinCmdType::KIN_CMD_GENERIC_PROXY,         "KinCmdGenericProxy"},
  { cmd::kin::KinCmdType::KIN_CMD_INSERT_POLY,           "KinCmdInsertPoly"},
  { cmd::kin::KinCmdType::KIN_CMD_STANDBY,               "KinCmdStandby"},
  { cmd::kin::KinCmdType::KIN_CMD_CONTOUR,               "KinCmdContour"},
  { cmd::kin::KinCmdType::KIN_CMD_CIR_3D,                "KinCmdCircle3D"},
  { cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CW,             "KinCmdCircle2D_CW"},
  { cmd::kin::KinCmdType::KIN_CMD_CIR_2D_CCW,            "KinCmdCircle2D_CCW"},
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_EX,               "KinCmdMoveEx"},
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_EX,        "KinCmdMoveDirectEx"},
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_EX,  "KinCmdMoveDirectAsyncEx"},
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_JUMP,             "KinCmdMoveJump"},
  { cmd::kin::KinCmdType::KIN_CMD_PATH_SMOOTH,           "KinCmdPathSmooth"},
  { cmd::kin::KinCmdType::KIN_CMD_WAIT_EXEC,             "KinCmdWaitExec"},
  { cmd::kin::KinCmdType::KIN_CMD_MOVE_HALF_JUMP,        "KinCmdMoveHalfJump"},
  { cmd::kin::KinCmdType::KIN_CMD_START_ASUB,            "KinCmdStartASUB" },
  { cmd::kin::KinCmdType::KIN_CMD_REENTRY,               "KinCmdReEntry" },
  { cmd::kin::KinCmdType::KIN_CMD_RETRACE_START,         "KinCmdRetraceStart" },
  { cmd::kin::KinCmdType::KIN_CMD_RETRACE_MOVE,          "KinCmdRetraceMove" },
  { cmd::kin::KinCmdType::KIN_CMD_RETRACE_MOVE_ABORT,    "KinCmdRetraceMoveAbort" },
  { cmd::kin::KinCmdType::KIN_CMD_RETRACE_CONTROL,       "KinCmdRetraceControl" },


  { static_cast<cmd::kin::KinCmdType>( 12345 ), "" },
};

const std::map<cmd::kin::KinCmdOptType, std::string> TestCmdDefs::s_testDataKinCmdOptType{
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_UNDEF,           "undef" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_BLEND,           "Blend" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_PCS,             "PCS" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_PCS_TOOL,        "PCSTool" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_MCS_BASE,        "MCSBase" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_MCS_ORI,         "MCSOri" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_MCS_ADD,         "MCSAdd" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_SAFE_ZONES,      "SafeZones" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_CONT_MOTION,     "ContMotion" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_KIN_AXS_DYN_LIM, "KinAxsDynLim" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_POLY_TRANS,      "PolyTrans" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_FEED_GROUP,      "FeedGroup" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_ACTIVE_PLANE,    "ActivePlane" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_TOOL_LENGTHS,    "ToolLengths" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_TOOL_SELECT,     "ToolSelect" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_RADIAL_ACC_LIMIT, "RadialAccLimit" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_RETRACE,         "Retrace" },
  { cmd::kin::KinCmdOptType::KIN_CMD_OPT_RETRACE_GENERATED, "RetraceGenerated" },

  { static_cast<cmd::kin::KinCmdOptType>( 12345 ), "" },
};

const std::map<cfg::FeedGroup, std::string> TestCmdDefs::s_testDataFeedGroup {
  { cfg::FeedGroup::FG_XYZ,       "FeedGroup XYZ"    },
  { cfg::FeedGroup::FG_XYZ_O_A,   "FeedGroup XYZ_O_A"},
  { cfg::FeedGroup::FG_XYZ_O,     "FeedGroup XYZ_O"  },
  { cfg::FeedGroup::FG_XYZ_A,     "FeedGroup XYZ_A"  },
  { cfg::FeedGroup::COUNT,        "FeedGroup undef"  },
  { static_cast<cfg::FeedGroup>(12345), "FeedGroup undef"},
};

const std::map<std::string, cmd::CmdOptPermType> TestCmdDefs::s_testDataCmdOptPermTypeRev{
  { "Once",       cmd::CmdOptPermType::ONCE },
  { "",           cmd::CmdOptPermType::ONCE },
  { "PermOn",     cmd::CmdOptPermType::PERMANENT_ON },
  { "PermOff",    cmd::CmdOptPermType::PERMANENT_OFF },
  { "Invalid",    cmd::CmdOptPermType::PERMANENT_OFF },
};

const std::map<std::string, cmd::CmdJogDir> TestCmdDefs::s_testDataCmdJogDirRev{
  { "+",       cmd::CmdJogDir::POSITIVE },
  { "-",       cmd::CmdJogDir::NEGATIVE },
  { "",        cmd::CmdJogDir::DIR_NOT_DEFINED },
  { "/",       cmd::CmdJogDir::DIR_NOT_DEFINED },
  { "Invalid", cmd::CmdJogDir::DIR_NOT_DEFINED },
};

const std::map<cmd::kin::CmdTargetCOS, std::string> TestCmdDefs::s_testDataTargetCOS {
  {cmd::kin::CmdTargetCOS::ACS, "ACS"},
  {cmd::kin::CmdTargetCOS::MCS, "MCS"},
  {cmd::kin::CmdTargetCOS::WCS, "WCS"},
  {cmd::kin::CmdTargetCOS::PCS, "PCS"},
  {cmd::kin::CmdTargetCOS::CCS, "CCS"},
  {cmd::kin::CmdTargetCOS::TCS, "TCS"},

  {cmd::kin::CmdTargetCOS::UNDEF, "UNDEF"},
  {static_cast<cmd::kin::CmdTargetCOS>(12345), "UNDEF"},
};

const std::map<cmd::kin::CmdTargetCOS, std::string> TestCmdDefs::s_testDataLowerCaseTargetCOS {
  {cmd::kin::CmdTargetCOS::ACS, "acs"},
  {cmd::kin::CmdTargetCOS::MCS, "mcs"},
  {cmd::kin::CmdTargetCOS::WCS, "wcs"},
  {cmd::kin::CmdTargetCOS::PCS, "pcs"},
  {cmd::kin::CmdTargetCOS::CCS, "ccs"},
  {cmd::kin::CmdTargetCOS::TCS, "tcs"},
  {cmd::kin::CmdTargetCOS::UNDEF, "Unknown coordinate system"},
  {static_cast<cmd::kin::CmdTargetCOS>(12345), "Unknown coordinate system"},
};
const std::map<std::string, cmd::kin::CmdTargetCOS> TestCmdDefs::s_testDataTargetCOSRev{
  { "ACS",   cmd::kin::CmdTargetCOS::ACS   },
  { "MCS",   cmd::kin::CmdTargetCOS::MCS   },
  { "WCS",   cmd::kin::CmdTargetCOS::WCS   },
  { "PCS",   cmd::kin::CmdTargetCOS::PCS   },
  { "CCS",   cmd::kin::CmdTargetCOS::CCS   },
  { "TCS",   cmd::kin::CmdTargetCOS::TCS   },
  { "UNDEF", cmd::kin::CmdTargetCOS::UNDEF },
  { "blub",  cmd::kin::CmdTargetCOS::UNDEF },
};

const std::map<std::string, cmd::CmdHomingDir> TestCmdDefs::s_testDataCmdHomingDirRev{
  { "+",       cmd::CmdHomingDir::POSITIVE },
  { "-",       cmd::CmdHomingDir::NEGATIVE },
  { "",        cmd::CmdHomingDir::DIR_NOT_DEFINED },
  { "/",       cmd::CmdHomingDir::DIR_NOT_DEFINED },
  { "Invalid", cmd::CmdHomingDir::DIR_NOT_DEFINED },
};


const std::map<motion::core::cmd::CmdResult, std::string> TestCmdDefs::s_testDataCmdResult {
  {cmd::CmdResult::STS_OK                       ,"STS_OK"},
  {cmd::CmdResult::STS_IN_WORK                  ,"STS_IN_WORK"},
  {cmd::CmdResult::STS_LOOKAHEAD_REQUIRED       ,"STS_LOOKAHEAD_REQUIRED"},
  {cmd::CmdResult::STS_SWITCH_CMD               ,"STS_SWITCH_CMD"},
  {cmd::CmdResult::STS_PENDING                  ,"STS_PENDING"},
  {cmd::CmdResult::STS_PRE_WAIT_ACTIVE          ,"STS_PRE_WAIT_ACTIVE"},
  {cmd::CmdResult::STS_ADD_CMD_FINISHED         ,"STS_ADD_CMD_FINISHED"},
  {cmd::CmdResult::STS_INSERT_CMD               ,"STS_INSERT_CMD"},
  {cmd::CmdResult::STS_MORE_CMDS_REQUIRED       ,"STS_MORE_CMDS_REQUIRED"},
  {cmd::CmdResult::ERR_NOK                      ,"ERR_NOK"},
  {cmd::CmdResult::ERR_NOT_IMPLEMENTED          ,"ERR_NOT_IMPLEMENTED"},
  {cmd::CmdResult::ERR_UNKNOWNTYPE              ,"ERR_UNKNOWNTYPE"},
  {cmd::CmdResult::ERR_JOB_REGISTER             ,"ERR_JOB_REGISTER"},
  {cmd::CmdResult::ERR_JOB_ADD                  ,"ERR_JOB_ADD"},
  {cmd::CmdResult::ERR_JOB_PREP_FAILED          ,"ERR_JOB_PREP_FAILED"},
  {cmd::CmdResult::ERR_JOB_EXEC_FAILED          ,"ERR_JOB_EXEC_FAILED"},
  {cmd::CmdResult::ERR_INVALID_CMD_STATE        ,"ERR_INVALID_CMD_STATE"},
  {cmd::CmdResult::ERR_INVALID_AXS_STATE        ,"ERR_INVALID_AXS_STATE"},
  {cmd::CmdResult::ERR_INVALID_KIN_STATE        ,"ERR_INVALID_KIN_STATE"},
  {cmd::CmdResult::ERR_WRONG_DATA_ID            ,"ERR_WRONG_DATA_ID"},
  {cmd::CmdResult::ERR_PARAM_ERR_ID             ,"ERR_PARAM_ERR_ID"},
  {cmd::CmdResult::ERR_OUT_OF_MEMORY            ,"ERR_OUT_OF_MEMORY"},
  {cmd::CmdResult::ERR_INVALID_POINTER          ,"ERR_INVALID_POINTER"},
  {cmd::CmdResult::ERR_INVALID_MASTER           ,"ERR_INVALID_MASTER"},
  {cmd::CmdResult::ERR_OBJ_MOVING               ,"ERR_OBJ_MOVING"},
  {cmd::CmdResult::ERR_DEVICE_PROFILE           ,"ERR_DEVICE_PROFILE"},
  {cmd::CmdResult::ERR_OBJECT                   ,"ERR_OBJECT"},
  {cmd::CmdResult::ERR_CREATE_COMMAND           ,"ERR_CREATE_COMMAND"},
  {cmd::CmdResult::ERR_CMD_IN_DISABLED          ,"ERR_CMD_IN_DISABLED"},
  {cmd::CmdResult::ERR_ANOTHER_CMD_ACTIVE       ,"ERR_ANOTHER_CMD_ACTIVE"},
  {cmd::CmdResult::ERR_IPO                      ,"ERR_IPO"},
  {cmd::CmdResult::ERR_OPTION                   ,"ERR_OPTION"},
  {cmd::CmdResult::ERR_OBJ_FACTORY              ,"ERR_OBJ_FACTORY"},
  {cmd::CmdResult::ERR_INVALID_AXS_TYPE         ,"ERR_INVALID_AXS_TYPE"},
  {cmd::CmdResult::ERR_INVALID_PARAMS           ,"ERR_INVALID_PARAMS"},
  {cmd::CmdResult::ERR_START_SEC_AFTER_LAST_JOB ,"ERR_START_SEC_AFTER_LAST_JOB"},
  {cmd::CmdResult::ERR_OPTION_NOT_ACTIVE        ,"ERR_OPTION_NOT_ACTIVE"},
  {cmd::CmdResult::ERR_TIMEOUT                  ,"ERR_TIMEOUT"},
  {cmd::CmdResult::ERR_LICENSE_MISSING          ,"ERR_LICENSE_MISSING"},
  {static_cast<cmd::CmdResult>(1000)            ,"Unknown command status"},
};

const std::map<cmd::ReEntryApproach, std::string> TestCmdDefs::s_testDataReEntryApproach {
  {cmd::ReEntryApproach::START_POINT       ,"START_POINT"       },
  {cmd::ReEntryApproach::INTERRUPTED_POINT ,"INTERRUPTED_POINT" },
  {cmd::ReEntryApproach::END_POINT         ,"END_POINT"         },
  {static_cast<cmd::ReEntryApproach>(1000) , "UNDEF"            }
};

const std::map<cmd::ReEntryMode, std::string> TestCmdDefs::s_testDataReEntryMode {
  {cmd::ReEntryMode::ASUB,      "ASUB"},
  {cmd::ReEntryMode::RETRACE,   "RETRACE"},
  {cmd::ReEntryMode::PRERUN,    "PRERUN"},
  {static_cast<cmd::ReEntryMode>(1000), ""}
};

const std::map<cmd::KinCmdRetraceMoveDir, std::string> TestCmdDefs::s_testDataRetraceMoveDir {
  {cmd::KinCmdRetraceMoveDir::FORWARD,            "FORWARD"},
  {cmd::KinCmdRetraceMoveDir::BACKWARD,           "BACKWARD"},
  {static_cast<cmd::KinCmdRetraceMoveDir>(1000),  ""}
};

const std::map<cmd::KinCmdRetraceStep, std::string> TestCmdDefs::s_testDataRetraceStep {
  {cmd::KinCmdRetraceStep::DEACTIVATE_RETRACE,  "DEACTIVATE_RETRACE"},
  {cmd::KinCmdRetraceStep::DO_REENTRY,          "DO_REENTRY"},
  {cmd::KinCmdRetraceStep::CONTINUE_MAIN,       "CONTINUE_MAIN"},
  {static_cast<cmd::KinCmdRetraceStep>(1000),   ""}
};

const std::map<std::string, cmd::ReEntryApproach> TestCmdDefs::s_testDataReEntryApproachRev {
  {"START_POINT"       , cmd::ReEntryApproach::START_POINT       },
  {"INTERRUPTED_POINT" , cmd::ReEntryApproach::INTERRUPTED_POINT },
  {"END_POINT"         , cmd::ReEntryApproach::END_POINT         }
};

HRESULT TestCmdDefs::doTest()
{
  log(L"\n\n----------------------------------------------------------------");
  log(L"\n  Test the methods of the command defs header");
  log(L"\n----------------------------------------------------------------");

  HRESULT res = S_OK;

  res |= testAllStringifier( );
  res |= testMisc();


  // try to allocate some mockups to validate, that the can be created
  test::MockCmdFrame frame;
  test::MockInsertCmdHelper insHlp;
  test::MockSplitCmdHelper splitHlp;
  // use the mockups, that cppcheck is happy
  frame.getOtherParentCmdId();
  insHlp.insertNewKinCmd(nullptr, cmd::kin::KinCmdType::KIN_CMD_ABORT, cmd::kin::KinCmdMoveData());
  splitHlp.setResultValues(cmd::CmdResult::STS_OK);

  log( L"\n" );

  return res;
}

HRESULT TestCmdDefs::testAllStringifier( )
{
  HRESULT res = S_OK;
  log( L"\n\n<BLUE><b>Test all command stringifier</b></BLUE>" );

  auto helper = std::make_unique<test::TestHelper>(this);
  res |= helper->testStringifier<cmd::CmdState>( L"cmdStateToString(CmdState)", cmd::cmdStateToString, s_testDataCmdState );
  res |= helper->testStringifier<cmd::CmdOptType>( L"cmdOptTypeTostring(CmdOptType)", cmd::cmdOptTypeTostring, s_testDataCmdOptType );
  res |= helper->testStringifier<cmd::CmdOptPermType>( L"cmdOptPermTypeToString(CmdOptPermType)", cmd::cmdOptPermTypeToString, s_testDataCmdOptPermType );
  res |= helper->testStringifier<cmd::CmdJogDir>( L"directionToString(CmdJogDir)", cmd::directionToString, s_testDataCmdJogDir );
  res |= helper->testStringifier<cmd::axs::AxsCmdType>( L"axsCmdTypeTostring(axs::AxsCmdType)", cmd::axs::axsCmdTypeTostring, s_testDataAxsCmdType );
  res |= helper->testStringifier<cmd::kin::KinCmdType>( L"kinCmdTypeTostring(kin::KinCmdType)", cmd::kin::kinCmdTypeTostring, s_testDataKinCmdType );
  res |= helper->testStringifier<cmd::kin::KinCmdOptType>(L"kinCmdOptTypeTostring(kin::KinCmdOptType)", cmd::kin::kinCmdOptTypeTostring, s_testDataKinCmdOptType);
  res |= helper->testStringifier<cmd::kin::CmdTargetCOS>(L"cmdTargetCOStoString(CoordSys)", cmd::kin::cmdTargetCOStoString, s_testDataTargetCOS);
  res |= helper->testStringifier<cmd::kin::CmdTargetCOS>(L"cmdCOStoLowerString(CoordSys)", cmd::kin::cmdCOStoLowerString, s_testDataLowerCaseTargetCOS);
  res |= helper->testStringifier<cmd::CmdHomingDir>( L"homingDirectionToString(CmdHomingDir)", cmd::homingDirectionToString, s_testDataCmdHomingDir );
  res |= helper->testStringifier<cfg::FeedGroup>( L"feedGroupToString(FeedGroup)", cfg::feedGroupToString, s_testDataFeedGroup );
  res |= helper->testStringifier<cmd::CmdResult>(L"cmdResultToString(CmdResult)", cmd::cmdResultToString, s_testDataCmdResult);
  res |= helper->testStringifier<cmd::ReEntryApproach>(L"reEntryAproachToString(ReEntryApproach)", cmd::reEntryApproachToString, s_testDataReEntryApproach);
  res |= helper->testStringifier<cmd::ReEntryMode>(L"reentryModeToString(ReEntryMode)", cmd::reentryModeToString, s_testDataReEntryMode);
  res |= helper->testStringifier<cmd::KinCmdRetraceMoveDir>(L"retraceMoveDirToString(KinCmdRetraceMoveDir)", cmd::retraceMoveDirToString, s_testDataRetraceMoveDir);
  res |= helper->testStringifier<cmd::KinCmdRetraceStep>(L"retraceStepToString(KinCmdRetraceStep)", cmd::retraceStepToString, s_testDataRetraceStep);

  res |= helper->testUnstringifier<cmd::CmdOptPermType>( L"stringToCmdOptPermType()", cmd::stringToCmdOptPermType, s_testDataCmdOptPermTypeRev );
  res |= helper->testUnstringifier<cmd::CmdJogDir>( L"stringToDirection()", cmd::stringToDirection, s_testDataCmdJogDirRev );
  res |= helper->testUnstringifier<cmd::kin::CmdTargetCOS>(L"stringToCmdTargetCOS()", cmd::kin::stringToCmdTargetCOS, s_testDataTargetCOSRev);
  res |= helper->testUnstringifier<cmd::CmdHomingDir>( L"stringToHomingDirection()", cmd::stringToHomingDirection, s_testDataCmdHomingDirRev );
  log( L"\n" );
  return res;
}

HRESULT TestCmdDefs::testMisc()
{
  log( L"\n\n<BLUE><b>Test misc methods</b></BLUE>" );

  log(L"\nTest cmdStatusFailed() with positive and negative result...");
  LOG_TEST_RESULT(cmd::cmdStatusFailed(cmd::CmdResult::STS_OK), L"\nUnexpected result!", false);
  LOG_TEST_RESULT(cmd::cmdStatusFailed(cmd::CmdResult::ERR_INVALID_AXS_STATE), L"\nUnexpected result!", true);

  log(L"\nTest cmdStatusSucceeded() with positive and negative result...");
  LOG_TEST_RESULT(cmd::cmdStatusSucceeded(cmd::CmdResult::STS_OK), L"\nUnexpected result!", true);
  LOG_TEST_RESULT(cmd::cmdStatusSucceeded(cmd::CmdResult::ERR_INVALID_AXS_STATE), L"\nUnexpected result!", false);

  log(L"\nCreate and delete a command to test virtual destructor of interface...");
  {
    test::MockCmd cmd;
    LOG_TEST_RESULT(cmd.execute(), L"\nUnexpected result!", cmd::CmdResult::STS_OK);
  }

  log(L"\nCreate and delete an axis command to test virtual destructor of interface...");
  {
    test::MockCmdAxs cmd(cmd::axs::AxsCmdType::AXS_CMD_DUMMY);
    LOG_TEST_RESULT(cmd.execute(), L"\nUnexpected result!", cmd::CmdResult::STS_OK);
  }

  log(L"\nCreate and delete a kinematics command to test virtual destructor of interface...");
  {
    test::MockCmdKin cmd;
    LOG_TEST_RESULT(cmd.execute(), L"\nUnexpected result!", cmd::CmdResult::STS_OK);
  }

  log(L"\nCreate and delete a DynamicLimitsT structure to test virtual destructor...");
  {
    cmd::DynamicLimitsT lim;
    lim.m_acc = 1.0;
    LOG_TEST_RESULT_FLT(lim.m_acc, L"\nUnexpected result!", 1.0, STD_EPS);
  }

  log(L"\nCreate and delete a DynamicBreakLimitsT structure to test virtual destructor...");
  {
    cmd::DynamicBreakLimitsT lim;
    lim.m_dec = 1.0;
    LOG_TEST_RESULT_FLT(lim.m_dec, L"\nUnexpected result!", 1.0, STD_EPS);
  }

  log( L"\n" );
  return S_OK;
}

