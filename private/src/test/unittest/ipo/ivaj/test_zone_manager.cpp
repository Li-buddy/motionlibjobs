// ---------------------------------------------------------------------------
//
//! @file       test_zone_manager.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and implements the tests for 
//! the zone manager.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <string.h>
#include <cmath>

#include "ipo/ivaj/zone_manager.h"
#include "motion/base/defines/motionsystem_defs.h"

#include "test_zone_manager.h"

#include "mockup_pool.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"



REGISTER_TEST(TestZoneManager);
REGISTER_TEST_TO_GROUP(TestZoneManager, IpoIVAJ);
REGISTER_TEST_TO_GROUP(TestZoneManager, AutoTest);


using namespace motion::core::job;

namespace
{
  //! @brief bundles a kinematic command, its command frame and its zone manager
  //! Note: a kinematic command (and not a plain MockCmd) is needed here, because the look ahead of
  //!       getNextZone() evaluates the command flags (MOVEMENT, SUSPENDED, ZERO_WAY) of the
  //!       following commands; MockCmd::toIKinCmd() returns nullptr and stops the look ahead.
  struct Data
  {
    test::MockCmdKin m_cmd;
    test::MockCmdFrame m_cmdFrame;
    ZoneManager m_zoneMgr;
    motion::core::IZoneMgr m_container;
    Data() : m_cmdFrame(m_cmd.toICmd()), m_container(&m_zoneMgr)
    {
      motion::core::IZoneMgr::registerPublish(m_cmd.getJobDataHandler(), &SectionNameList::g_cmdData, "dummy", &m_container);
      // by default all test commands are movement commands, that are neither suspended nor stop before commands
      m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, true);
    }
  };
}

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test



HRESULT TestZoneManager::doTest()
{
  log(L"\n\n----------------------------------------------------------------");
  log(L"\n  Test the zone manager");
  log(L"\n----------------------------------------------------------------");

  HRESULT res = S_OK;

  res |= usageTest();
  res |= lookAheadTest();
  res |= lookBackTest();
  res |= doFailTest();

  return res;
}

HRESULT TestZoneManager::usageTest()
{
  log(L"\n<BLUE><b>Usage test</b></BLUE>");

  // create some data to work on (3 commands with command frames and zone managers each)
  Data data[3];
  // connect the command frames (0 ist oldest command, 2 is newest command)
  test::MockCmdFrame::connect(&data[1].m_cmdFrame, &data[0].m_cmdFrame);
  test::MockCmdFrame::connect(&data[2].m_cmdFrame, &data[1].m_cmdFrame);
  data[0].m_cmdFrame.setCmdID(1);
  data[1].m_cmdFrame.setCmdID(2);

  // add some dummy zones (1m, 2m and 3m way, save in the velMax the number of the zone + 0.1)
  motion::core::ipo::Zone newZone;
  for (std::size_t i = 0; i < 3; ++i)
  {
    newZone.m_effectiveLimits = motion::core::ipo::ZoneEffLimits({static_cast<double>(i+1) + 0.1}, 0.0, static_cast<double>(i+1));
    newZone.m_phaseEndCond.m_addData.m_cmdTransitionVelMax = 47.11;
    data[i].m_zoneMgr.init(&data[i].m_cmdFrame,newZone);
  }

  // we always work with this instance of the zone manager
  // the methods of the ipo IVAJ will always work on their local zone manager
  motion::core::ipo::IZoneManager* zoneMgr = &data[0].m_zoneMgr;

  log(L"\nnow split the zone of the second command once...");
  RETURN_TEST_RESULT_S(splitTest(zoneMgr, 1.0, &data[1].m_zoneMgr, 2.2), L"Split did not work!", S_OK);

  log(L"\nnow split the zone of the third command twice...");
  RETURN_TEST_RESULT_S(splitTest(zoneMgr, 2.0, &data[2].m_zoneMgr, 3.3), L"Split did not work!", S_OK);
  RETURN_TEST_RESULT_S(splitTest(zoneMgr, 1.0, &data[2].m_zoneMgr, 3.2), L"Split did not work!", S_OK);

  RETURN_TEST_RESULT_S(iterateZones(zoneMgr, data[0].m_zoneMgr.getFirstZoneOfCmd(), data[2].m_zoneMgr.getLastZoneOfCmd()), L"\nIterating failed!", S_OK);

  log(L"\nnow split the zone of the third command again...");
  RETURN_TEST_RESULT_S(splitTest(zoneMgr, 0.5, &data[2].m_zoneMgr, 3.1), L"Split did not work!", S_OK);
  log(L"\n..and merge it again...");
  RETURN_TEST_RESULT_SET_PTR(zoneMgr->mergeZones(data[2].m_zoneMgr.getFirstZoneOfCmd()), L"Merge did not work!");

  // add additional commands, that have no zone manager, at begin and end;
  // these are plain (non kinematic) commands, so the look ahead/look back has to stop at them
  test::MockCmd dummyCmd1;
  test::MockCmdFrame dummyFrame1(&dummyCmd1);
  test::MockCmdFrame::connect(&dummyFrame1, &data[2].m_cmdFrame);
  test::MockCmd dummyCmd2;
  test::MockCmdFrame dummyFrame2(&dummyCmd2);
  test::MockCmdFrame::connect(&data[0].m_cmdFrame, &dummyFrame2);

  RETURN_TEST_RESULT_S(iterateZones(zoneMgr, data[0].m_zoneMgr.getFirstZoneOfCmd(), data[2].m_zoneMgr.getLastZoneOfCmd()), L"\nIterating failed!", S_OK);

  log(L"\ncheck getCmdFrame() method...");
  LOG_TEST_RESULT_PTR(zoneMgr->getCmdFrame(), L"\nExpected to return the command frame of the first command!", &data[0].m_cmdFrame);
  LOG_TEST_RESULT_PTR(data[1].m_zoneMgr.getCmdFrame(), L"\nExpected to return the command frame of the second command!", &data[1].m_cmdFrame);

  log(L"\ncheck getCmdId() method...");
  LOG_TEST_RESULT(zoneMgr->getCmdId(), L"\nExpected to return the command id of the first command!", 1);
  LOG_TEST_RESULT(data[1].m_zoneMgr.getCmdId(), L"\nExpected to return the command id of the second command!", 2);

  log(L"\nResize the zone vector of the first command to 1...");
  zoneMgr->resizeZoneVector(1);
  log(L"\ncheck that only the first zone is kept (first and last command are the same)...");
  LOG_TEST_RESULT_PTR(zoneMgr->getFirstZoneOfCmd(), L"\nExpected to be the first zone in the command!", zoneMgr->getLastZoneOfCmd());

  log(L"\nNow call resize again with 1, which should do nothing...");
  zoneMgr->resizeZoneVector(1);
  log(L"\ncheck that only the first zone is kept (first and last command are the same)...");
  LOG_TEST_RESULT_PTR(zoneMgr->getFirstZoneOfCmd(), L"\nExpected to be the first zone in the command!", zoneMgr->getLastZoneOfCmd());

  log(L"\n\nclear zones of the first command...");
  zoneMgr->clearZoneVector();
  log(L"\nempty zone manager returns nullptr when zones are requested...");
  LOG_TEST_RESULT_PTR(zoneMgr->getFirstZoneOfCmd(), L"\nExpected nullptr!", nullptr);
  LOG_TEST_RESULT_PTR(zoneMgr->getLastZoneOfCmd(), L"\nExpected nullptr!", nullptr);
  LOG_TEST_RESULT_PTR(zoneMgr->getZoneOfCmd(0), L"\nExpected nullptr!", nullptr);

  log( L"\n" );

  return S_OK;
}

HRESULT TestZoneManager::lookAheadTest()
{
  log(L"\n<BLUE><b>Look ahead test</b></BLUE>");

  // create 4 commands (0 is the oldest command, 3 is the newest command), each with exactly one zone
  Data data[4];
  test::MockCmdFrame::connect(&data[1].m_cmdFrame, &data[0].m_cmdFrame);
  test::MockCmdFrame::connect(&data[2].m_cmdFrame, &data[1].m_cmdFrame);
  test::MockCmdFrame::connect(&data[3].m_cmdFrame, &data[2].m_cmdFrame);

  motion::core::ipo::Zone newZone;
  for (std::size_t i = 0; i < 4; ++i)
  {
    newZone.m_effectiveLimits = motion::core::ipo::ZoneEffLimits({static_cast<double>(i) + 0.1}, 0.0, 1.0);
    data[i].m_zoneMgr.init(&data[i].m_cmdFrame, newZone);
  }

  // the look ahead always starts at the last (here: the only) zone of the first command
  auto* startZone = data[0].m_zoneMgr.getFirstZoneOfCmd();
  RETURN_TEST_RESULT_SET_PTR(startZone, L"\nNo zone in the first command!");

  log(L"\nall commands are movement commands --> expect the zone of the second command...");
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected the first zone of the second command!", data[1].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nnow suspend the second command --> the look ahead has to skip it and return the zone of the third command...");
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, true);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected the first zone of the third command!", data[2].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nnow the third command has zero way --> the look ahead has to skip it as well...");
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::ZERO_WAY, true);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected the first zone of the fourth command!", data[3].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nnow suspend the fourth command too --> no command is left to look at, expect nullptr...");
  data[3].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, true);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected nullptr!", nullptr);

  log(L"\nreset all command flags...");
  for (auto& entry : data)
  {
    entry.m_cmd.m_cmdFlags = {};
    entry.m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, true);
  }
  log(L"\ncheck that the look ahead works again...");
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected the first zone of the second command!", data[1].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nthe second command is no movement command --> it always starts at standstill, expect nullptr...");
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, false);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected nullptr!", nullptr);

  log(L"\nthe missing movement flag is also evaluated for commands behind skipped ones:");
  log(L"\n  suspend the second command and remove the movement flag of the third one --> expect nullptr...");
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, true);
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, true);
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, false);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected nullptr!", nullptr);

  log(L"\nreset all command flags again...");
  for (auto& entry : data)
  {
    entry.m_cmd.m_cmdFlags = {};
    entry.m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, true);
  }

  // a command with a way below STD_GEO_MIN_CMD_IPO_WAY is marked as SUSPENDED/ZERO_WAY by the geometry handler;
  // the ipo IVAJ then skips the zone creation (m_noMotion), so its zone manager stays empty
  log(L"\nthe second command has zero way (no zones) and is marked as suspended --> expect the zone of the third command...");
  data[1].m_zoneMgr.clearZoneVector();
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, true);
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::ZERO_WAY, true);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected the first zone of the third command!", data[2].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nsuspended and zero way are evaluated independently: only zero way --> still skipped...");
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, false);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected the first zone of the third command!", data[2].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nthe same command without both flags --> it is not skipped and has no zones, expect nullptr...");
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::ZERO_WAY, false);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(startZone), L"\nExpected nullptr!", nullptr);

  log(L"\nthere is no newer command after the newest one --> expect nullptr...");
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getNextZone(data[3].m_zoneMgr.getFirstZoneOfCmd()), L"\nExpected nullptr!", nullptr);

  log(L"\nthe request is forwarded to the zone manager that owns the given zone...");
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getNextZone(data[2].m_zoneMgr.getFirstZoneOfCmd()), L"\nExpected the first zone of the fourth command!", data[3].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\n");

  return S_OK;
}

HRESULT TestZoneManager::lookBackTest()
{
  log(L"\n<BLUE><b>Look back test</b></BLUE>");

  // create 4 commands (0 is the oldest command, 3 is the newest command), each with exactly one zone
  Data data[4];
  test::MockCmdFrame::connect(&data[1].m_cmdFrame, &data[0].m_cmdFrame);
  test::MockCmdFrame::connect(&data[2].m_cmdFrame, &data[1].m_cmdFrame);
  test::MockCmdFrame::connect(&data[3].m_cmdFrame, &data[2].m_cmdFrame);

  motion::core::ipo::Zone newZone;
  for (std::size_t i = 0; i < 4; ++i)
  {
    newZone.m_effectiveLimits = motion::core::ipo::ZoneEffLimits({static_cast<double>(i) + 0.1}, 0.0, 1.0);
    data[i].m_zoneMgr.init(&data[i].m_cmdFrame, newZone);
  }

  // the look back starts at the first (here: the only) zone of the newest command
  auto* startZone = data[3].m_zoneMgr.getFirstZoneOfCmd();
  RETURN_TEST_RESULT_SET_PTR(startZone, L"\nNo zone in the newest command!");

  log(L"\nall commands are movement commands --> expect the zone of the third command...");
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected the zone of the third command!", data[2].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nnow suspend the third command --> the look back has to skip it and return the zone of the second command...");
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, true);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected the zone of the second command!", data[1].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nnow the second command has zero way --> the look back has to skip it as well...");
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::ZERO_WAY, true);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected the zone of the first command!", data[0].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nnow suspend the first command too --> no command is left to look at, expect nullptr...");
  data[0].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, true);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected nullptr!", nullptr);

  log(L"\nreset all command flags...");
  for (auto& entry : data)
  {
    entry.m_cmd.m_cmdFlags = {};
    entry.m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, true);
  }

  // a command with zero way gets no zones (m_noMotion) and is marked as SUSPENDED/ZERO_WAY by the geometry handler;
  // before the fix getPrevZone() returned nullptr here, because getLastZoneOfCmd() of an empty zone manager is nullptr
  log(L"\nthe third command has zero way (no zones) and is marked as zero way --> expect the zone of the second command...");
  data[2].m_zoneMgr.clearZoneVector();
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::ZERO_WAY, true);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected the zone of the second command!", data[1].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nthe same command without the flag --> it is not skipped and has no zones, expect nullptr...");
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::ZERO_WAY, false);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected nullptr!", nullptr);

  log(L"\nthe request is forwarded to the zone manager that owns the given zone...");
  data[2].m_zoneMgr.init(&data[2].m_cmdFrame, newZone);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getPrevZone(data[2].m_zoneMgr.getFirstZoneOfCmd()), L"\nExpected the zone of the second command!", data[1].m_zoneMgr.getFirstZoneOfCmd());

  log(L"\nthere is no older command before the oldest one --> expect nullptr...");
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getPrevZone(data[0].m_zoneMgr.getFirstZoneOfCmd()), L"\nExpected nullptr!", nullptr);

  log(L"\nthe third command is no movement command --> expect nullptr...");
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, false);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected nullptr!", nullptr);

  log(L"\nthe missing movement flag is also evaluated for commands behind skipped ones:");
  log(L"\n  suspend the third command and remove the movement flag of the second one --> expect nullptr...");
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, true);
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, true);
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, false);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected nullptr!", nullptr);
  data[1].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::MOVEMENT_CMD, true);

  log(L"\nthe second command is already active (execution) --> the look back must stop there, expect nullptr...");
  data[1].m_cmdFrame.setCmdState(motion::core::cmd::CmdState::CMD_STATE_ACTIVE);
  LOG_TEST_RESULT_PTR(data[3].m_zoneMgr.getPrevZone(startZone), L"\nExpected nullptr!", nullptr);
  data[1].m_cmdFrame.setCmdState(motion::core::cmd::CmdState::CMD_STATE_PREPARED);
  data[2].m_cmd.setCmdFlag(motion::core::cmd::kin::CmdFlag::SUSPENDED, false);

  log(L"\nan older plain (non kinematic) command stops the look back --> expect nullptr...");
  test::MockCmd dummyCmd;
  test::MockCmdFrame dummyFrame(&dummyCmd);
  test::MockCmdFrame::connect(&data[0].m_cmdFrame, &dummyFrame);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getPrevZone(data[0].m_zoneMgr.getFirstZoneOfCmd()), L"\nExpected nullptr!", nullptr);

  log(L"\na zone manager without command frame returns nullptr at the command borders...");
  ZoneManager noCmdZoneMgr;
  noCmdZoneMgr.init(nullptr, newZone);
  LOG_TEST_RESULT_PTR(noCmdZoneMgr.getPrevZone(noCmdZoneMgr.getFirstZoneOfCmd()), L"\nExpected nullptr!", nullptr);
  LOG_TEST_RESULT_PTR(noCmdZoneMgr.getNextZone(noCmdZoneMgr.getFirstZoneOfCmd()), L"\nExpected nullptr!", nullptr);

  log(L"\nzones created by resizeZoneVector() are owned by the zone manager...");
  noCmdZoneMgr.resizeZoneVector(2);
  LOG_TEST_RESULT_PTR(noCmdZoneMgr.getZoneOfCmd(1)->m_zoneID.m_mgrPtr, L"\nExpected the zone manager as owner!", &noCmdZoneMgr);
  LOG_TEST_RESULT_PTR(data[0].m_zoneMgr.getPrevZone(noCmdZoneMgr.getZoneOfCmd(1)), L"\nExpected the first zone of the zone manager!", noCmdZoneMgr.getFirstZoneOfCmd());

  log(L"\n");

  return S_OK;
}

HRESULT TestZoneManager::splitTest(motion::core::ipo::IZoneManager* zoneMgr, double way, motion::core::ipo::IZoneManager* checkZoneMgr, double nextVel)
{
  auto splitZone = zoneMgr->splitZone(way, checkZoneMgr->getFirstZoneOfCmd());
  RETURN_TEST_RESULT_SET_PTR(splitZone, L"\nSplit failed!");
  log(L"\nthe returned zone should be the first zone in the command...");
  LOG_TEST_RESULT_PTR(splitZone, L"\nExpected to be the first zone in the command!", checkZoneMgr->getFirstZoneOfCmd());
  log(L"\nset the velocity of the second zone of the command to %0.1f...", nextVel);
  zoneMgr->getNextZone(splitZone)->m_effectiveLimits.m_velMax = nextVel;
  return S_OK;
}

HRESULT TestZoneManager::iterateZones(motion::core::ipo::IZoneManager* zoneMgr, motion::core::ipo::Zone* zoneFirst, motion::core::ipo::Zone* zoneLast)
{
  log(L"\n\nnow iterate from the first (oldest command) to the last (newest command)...");
  const std::vector<double> EXPECT {1.1, 2.1, 2.2, 3.1, 3.2, 3.3};
  motion::core::ipo::Zone* zone = zoneFirst;
  auto itFwd = EXPECT.begin();
  while (zone && (itFwd != EXPECT.end()))
  {
    log(L"\n  expect %0.1f, found %0.1f ...", *itFwd, zone->m_effectiveLimits.m_velMax);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_velMax, L"\nUnexpected value found!", *itFwd, motion::core::STD_EPS);
    bool isLastOfCmd = fabs((zone->m_effectiveLimits.m_velMax / 1.1) - round(zone->m_effectiveLimits.m_velMax / 1.1)) < motion::core::STD_EPS;
    log(L"\n    this is %lslast zone of command -- expect %0.1f as cmdTransitionVelLimit...", isLastOfCmd ? L"" : L"not the ", isLastOfCmd ? CMD_TRANSITION_VEL : -1.0);
    LOG_TEST_RESULT_FLT(zone->m_phaseEndCond.m_addData.m_cmdTransitionVelMax, L"\nUnexpected value found!", isLastOfCmd ? CMD_TRANSITION_VEL : -1.0, motion::core::STD_EPS);
    zone = zoneMgr->getNextZone(zone);
    ++itFwd;
  }
  log(L"\n  check number of entries...");
  LOG_TEST_RESULT_ANY(!zone && (itFwd == EXPECT.end()), L"\nUnexpected number of zones!");

  log(L"\nnow iterate from the last (newest command) to the first (oldest command)...");
  zone = zoneLast;
  auto itBwd = EXPECT.rbegin();
  while (zone && (itBwd != EXPECT.rend()))
  {
    log(L"\n  expect %0.1f, found %0.1f ...", *itBwd, zone->m_effectiveLimits.m_velMax);
    LOG_TEST_RESULT_FLT(zone->m_effectiveLimits.m_velMax, L"\nUnexpected value found!", *itBwd, motion::core::STD_EPS);
    zone = zoneMgr->getPrevZone(zone);
    ++itBwd;
  }
  log(L"\n  check number of entries...");
  LOG_TEST_RESULT_ANY(!zone && (itBwd == EXPECT.rend()), L"\nUnexpected number of zones!");

  return S_OK;
}

HRESULT TestZoneManager::doFailTest()
{
  log(L"\n<BLUE><b>Fail function tests</b></BLUE>");

  ZoneManager zoneMgr;

  log(L"\nempty zone manager returns nullptr when zones are requested...");
  LOG_TEST_RESULT_PTR(zoneMgr.getFirstZoneOfCmd(), L"\nExpected nullptr!", nullptr);
  LOG_TEST_RESULT_PTR(zoneMgr.getLastZoneOfCmd(), L"\nExpected nullptr!", nullptr);
  LOG_TEST_RESULT_PTR(zoneMgr.getZoneOfCmd(0), L"\nExpected nullptr!", nullptr);

  log(L"\ntry to get the next zone with nullptr zone...");
  LOG_TEST_RESULT_PTR(zoneMgr.getNextZone(nullptr), L"\nExpected nullptr!", nullptr);
  log(L"\ntry to get the prev zone with nullptr zone...");
  LOG_TEST_RESULT_PTR(zoneMgr.getPrevZone(nullptr), L"\nExpected nullptr!", nullptr);
  log(L"\ntry to split a zone with nullptr zone...");
  LOG_TEST_RESULT_PTR(zoneMgr.splitZone(0.5, nullptr), L"\nExpected nullptr!", nullptr);
  log(L"\ntry to merge a zone with nullptr zone...");
  LOG_TEST_RESULT_PTR(zoneMgr.mergeZones(nullptr), L"\nExpected nullptr!", nullptr);

  test::MockCmdFrame m_cmdFrame;
  motion::core::ipo::Zone newZone;
  newZone.m_effectiveLimits = motion::core::ipo::ZoneEffLimits({}, 0.0, 1.0);
  zoneMgr.init(&m_cmdFrame, newZone);

  log(L"\ntry to get the recently added zone (expect success)...");
  LOG_TEST_RESULT_SET_PTR(zoneMgr.getZoneOfCmd(0), L"\nExpected success!");

  log(L"\ntry to get the zone with invalid index (expect nullptr)...");
  LOG_TEST_RESULT_PTR(zoneMgr.getZoneOfCmd(1), L"\nExpected nullptr!", nullptr);

  log(L"\ntry to split with negative way...");
  LOG_TEST_RESULT_PTR(zoneMgr.splitZone(-1.0, zoneMgr.getFirstZoneOfCmd()), L"\nExpected error!", nullptr);

  log(L"\ntry to split with way > zoneWay...");
  LOG_TEST_RESULT_PTR(zoneMgr.splitZone(12345.0, zoneMgr.getFirstZoneOfCmd()), L"\nExpected error!", nullptr);

  log(L"\ntry to merge with the last zone of the command...");
  LOG_TEST_RESULT_PTR(zoneMgr.mergeZones(zoneMgr.getLastZoneOfCmd()), L"\nExpected error!", nullptr);

  log(L"\nconnect a newer command frame, that carries no command, and try to look ahead...");
  test::MockCmdFrame emptyFrame;
  test::MockCmdFrame::connect(&emptyFrame, &m_cmdFrame);
  LOG_TEST_RESULT_PTR(zoneMgr.getNextZone(zoneMgr.getLastZoneOfCmd()), L"\nExpected nullptr!", nullptr);

  return S_OK;
}

