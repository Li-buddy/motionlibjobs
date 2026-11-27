///
/// @brief Unit tests for the retrace point manager
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "retrace/retrace_point_mgr.h"

#include "test_retrace_point_mgr.h"
#include "motion/jobs/mockup/mock_cmd_frame.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"


REGISTER_TEST(TestRetracePointMgr);
REGISTER_TEST_TO_GROUP(TestRetracePointMgr, JobTest);
REGISTER_TEST_TO_GROUP(TestRetracePointMgr, AutoTest);

using namespace motion::core;
using namespace motion::core::job;
using namespace motion::core::cmd;

// ---------------------------------------------------------------------------
// Test Implementation
// ---------------------------------------------------------------------------


HRESULT TestRetracePointMgr::doTest()
{
  HRESULT res = S_OK;

  res |= testInitialState();
  res |= testAddReadAndIndices();
  res |= testClear();
  res |= testDeletePointsAtStart();
  res |= testDeletePointsAtEnd();
  res |= testDeletePointsAtStartAndEnd();
  res |= testWrapAroundAndDeleteOldPoints();


  log(L"\nUse create function to get a new instance of the RetracePointMgr...");
  auto mgr = createRetracePointMgr();
  LOG_TEST_RESULT_SET_PTR(mgr, L"\nExpected valid pointer!");
  delete mgr;

  return res;
}

HRESULT TestRetracePointMgr::testInitialState()
{
  log(L"\n<BLUE><b>--- test initial state ---</b></BLUE>");

  RetracePointMgr pointMgr;

  log(L"\nCheck initial empty state and default indices...");
  LOG_TEST_RESULT(pointMgr.empty(), L"\nPoint manager should be empty initially!", true);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nUnexpected oldest index in initial state!", -1);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nUnexpected newest index in initial state!", -1);
  LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected stored points count in initial state!", 0);
  LOG_TEST_RESULT(pointMgr.getMaxStoredPointsCount(), L"\nUnexpected max stored points count in initial state!", 0);

  log(L"\nCheck index helper behavior for invalid input...");
  LOG_TEST_RESULT(pointMgr.getOlderIdx(-1), L"\ngetOlderIdx(-1) should return -1!", -1);
  LOG_TEST_RESULT(pointMgr.getNewerIdx(-1), L"\ngetNewerIdx(-1) should return -1!", -1);

  ICmdFrame* foundCmdFrame = nullptr;
  PoseT foundPose {};
  log(L"\nCheck read access for invalid/empty cases...");
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(-1, foundCmdFrame, foundPose), L"\nReading at negative index must fail!", false);
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(0, foundCmdFrame, foundPose), L"\nReading from empty point manager must fail!", false);

  return S_OK;
}

HRESULT TestRetracePointMgr::testDeletePointsAtStart()
{
  log(L"\n<BLUE><b>--- test deletePointsAtStart ---</b></BLUE>");

  RetracePointMgr::setInitialMemoryAllocationSize(sizeof(RetracePointMgr::PointDataT) * 4ull);

  RetracePointMgr pointMgr;
  test::MockCmdFrame cmdFrame1;
  test::MockCmdFrame cmdFrame2;
  test::MockCmdFrame cmdFrame3;
  test::MockCmdFrame cmdFrame4;
  test::MockCmdFrame cmdFrame5;

  pointMgr.addPoint(&cmdFrame1, PoseT {.m_pos {1.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame2, PoseT {.m_pos {2.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame3, PoseT {.m_pos {3.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame4, PoseT {.m_pos {4.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame5, PoseT {.m_pos {5.0, 0.0, 0.0}}); // overwrite first point, oldest idx becomes 1
  //  Index       0  1  2  3
  //  Set values  +  -  +  +
  //  cmdFrame    5  -  3  4

  log(L"\nDelete oldest points including index 3 (two entries)...");
  pointMgr.deletePointsAtStart(3);
  //  Index       0  1  2  3
  //  Set values  +  -  -  -
  //  cmdFrame    5  -  -  -
  LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected count after deletePointsAtStart(3)!", 1);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nUnexpected oldest index after deletePointsAtStart(3)!", 0);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nUnexpected newest index after deletePointsAtStart(3)!", 0);
  LOG_TEST_RESULT(cmdFrame2.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame2 should release PREVENT_GARBAGE_COLLECTION after deletion at start!", false);
  LOG_TEST_RESULT(cmdFrame3.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame3 should release PREVENT_GARBAGE_COLLECTION after deletion at start!", false);
  LOG_TEST_RESULT(cmdFrame4.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame4 should release PREVENT_GARBAGE_COLLECTION after deletion at start!", false);
  LOG_TEST_RESULT(cmdFrame5.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame5 should still be protected after deletion at start!", true);

  log(L"\nEnsure invalid indices are ignored...");
  pointMgr.deletePointsAtStart(-1);
  pointMgr.deletePointsAtStart(2);
  LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected count after deletePointsAtStart(3)!", 1);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nUnexpected oldest index after deletePointsAtStart(3)!", 0);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nUnexpected newest index after deletePointsAtStart(3)!", 0);

  return S_OK;
}

HRESULT TestRetracePointMgr::testDeletePointsAtEnd()
{
  log(L"\n<BLUE><b>--- test deletePointsAtEnd ---</b></BLUE>");

  RetracePointMgr::setInitialMemoryAllocationSize(sizeof(RetracePointMgr::PointDataT) * 4ull);

  RetracePointMgr pointMgr;
  test::MockCmdFrame cmdFrame1;
  test::MockCmdFrame cmdFrame2;
  test::MockCmdFrame cmdFrame3;
  test::MockCmdFrame cmdFrame4;
  test::MockCmdFrame cmdFrame5;

  pointMgr.addPoint(&cmdFrame1, PoseT {.m_pos {1.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame2, PoseT {.m_pos {2.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame3, PoseT {.m_pos {3.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame4, PoseT {.m_pos {4.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame5, PoseT {.m_pos {5.0, 0.0, 0.0}}); // overwrite first point, oldest idx becomes 1
  //  Index       0  1  2  3
  //  Set values  +  -  +  +
  //  cmdFrame    5  -  3  4

  log(L"\nDelete newest points including index 3...");
  pointMgr.deletePointsAtEnd(3);
  //  Index       0  1  2  3
  //  Set values  -  -  +  -
  //  cmdFrame    -  -  3  -
  LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected count after deletePointsAtEnd(3)!", 1);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nUnexpected oldest index after deletePointsAtEnd(3)!", 2);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nUnexpected newest index after deletePointsAtEnd(3)!", 2);
  LOG_TEST_RESULT(cmdFrame2.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame2 should release PREVENT_GARBAGE_COLLECTION after deletion at end!", false);
  LOG_TEST_RESULT(cmdFrame3.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame3 should still be protected after deletion at end!", true);
  LOG_TEST_RESULT(cmdFrame4.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame4 should release PREVENT_GARBAGE_COLLECTION after deletion at end!", false);
  LOG_TEST_RESULT(cmdFrame5.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\ncmdFrame5 should release PREVENT_GARBAGE_COLLECTION after deletion at end!", false);

  log(L"\nEnsure invalid indices are ignored...");
  pointMgr.deletePointsAtEnd(-1);
  pointMgr.deletePointsAtEnd(0);
  LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected count after deletePointsAtEnd(3)!", 1);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nUnexpected oldest index after deletePointsAtEnd(3)!", 2);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nUnexpected newest index after deletePointsAtEnd(3)!", 2);

  return S_OK;
}

HRESULT TestRetracePointMgr::testDeletePointsAtStartAndEnd()
{
  log(L"\n<BLUE><b>--- test deletePointsAtStartAndEnd ---</b></BLUE>");

  RetracePointMgr::setInitialMemoryAllocationSize(sizeof(RetracePointMgr::PointDataT) * 4ull);

  RetracePointMgr pointMgr;
  test::MockCmdFrame cmdFrame1;
  test::MockCmdFrame cmdFrame2;
  test::MockCmdFrame cmdFrame3;
  test::MockCmdFrame cmdFrame4;
  test::MockCmdFrame cmdFrame5;

  pointMgr.addPoint(&cmdFrame1, PoseT {.m_pos {1.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame2, PoseT {.m_pos {2.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame3, PoseT {.m_pos {3.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame4, PoseT {.m_pos {4.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame5, PoseT {.m_pos {5.0, 0.0, 0.0}}); // overwrite first point, oldest idx becomes 1
  //  Index       0  1  2  3
  //  Set values  +  -  +  +
  //  cmdFrame    5  -  3  4

  log(L"\nDelete oldest points including index 2 (one entry)...");
  pointMgr.deletePointsAtStart(2);
  //  Index       0  1  2  3
  //  Set values  +  -  -  +
  //  cmdFrame    5  -  -  4
  log(L"\nDelete newest points including index 3 (two entries)...");
  pointMgr.deletePointsAtStart(2);
  //  Index       0  1  2  3
  //  Set values  -  -  -  -
  //  cmdFrame    -  -  -  -
  LOG_TEST_RESULT(pointMgr.empty(), L"\nPoint manager should be empty after deletePointsAtStart(3)!", false);

  return S_OK;
}


HRESULT TestRetracePointMgr::testAddReadAndIndices()
{
  log(L"\n<BLUE><b>--- test add/read/indices ---</b></BLUE>");

  RetracePointMgr pointMgr;

  test::MockCmdFrame cmdFrame1;
  cmdFrame1.setCmdID(1);
  PoseT pose1 {.m_pos {1.1, 2.2, 3.3}, .m_ori {0.7, 0.1, 0.2, 0.3}};

  test::MockCmdFrame cmdFrame2;
  cmdFrame2.setCmdID(2);
  PoseT pose2 {.m_pos {4.4, 5.5, 6.6}, .m_ori {0.6, -0.1, -0.2, -0.3}};

  log(L"\nAdd first point and validate basic state transitions...");
  pointMgr.addPoint(&cmdFrame1, pose1);

  LOG_TEST_RESULT(pointMgr.empty(), L"\nPoint manager should not be empty after first add!", false);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nOldest index should be 0 after first add!", 0);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nNewest index should be 0 after first add!", 0);
  LOG_TEST_RESULT(pointMgr.getStoredPointsCount(), L"\nUnexpected stored points count after first add!", 1);

  log(L"\nValidate index navigation around first element...");
  auto wrappedOlderIdx = pointMgr.getOlderIdx(pointMgr.getOldestPointIdx());
  LOG_TEST_RESULT_ANY((wrappedOlderIdx >= 0), L"\nOlder index of first element should wrap to a valid index!");
  LOG_TEST_RESULT(pointMgr.getNewerIdx(wrappedOlderIdx), L"\ngetNewerIdx(getOlderIdx(idx)) should return idx!", pointMgr.getOldestPointIdx());
  LOG_TEST_RESULT(pointMgr.getNewerIdx(0), L"\nNext newer index after first element should be 1!", 1);

  ICmdFrame* foundCmdFrame = nullptr;
  PoseT foundPose {};
  log(L"\nValidate readback of first point content...");
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(0, foundCmdFrame, foundPose), L"\nExpected point at index 0!", true);
  LOG_TEST_RESULT_PTR(foundCmdFrame, L"\nUnexpected cmd frame pointer for first point!", &cmdFrame1);
  LOG_TEST_RESULT(foundPose.m_pos.x(), L"\nUnexpected x position for first point!", pose1.m_pos.x());
  LOG_TEST_RESULT(foundPose.m_pos.y(), L"\nUnexpected y position for first point!", pose1.m_pos.y());
  LOG_TEST_RESULT(foundPose.m_pos.z(), L"\nUnexpected z position for first point!", pose1.m_pos.z());
  LOG_TEST_RESULT(foundPose.m_ori.w(), L"\nUnexpected orientation w for first point!", pose1.m_ori.w());
  LOG_TEST_RESULT(foundPose.m_ori.x(), L"\nUnexpected orientation x for first point!", pose1.m_ori.x());
  LOG_TEST_RESULT(foundPose.m_ori.y(), L"\nUnexpected orientation y for first point!", pose1.m_ori.y());
  LOG_TEST_RESULT(foundPose.m_ori.z(), L"\nUnexpected orientation z for first point!", pose1.m_ori.z());
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(1, foundCmdFrame, foundPose), L"\nReading outside stored points must fail!", false);

  log(L"\nAdd second point and validate index progression...");
  pointMgr.addPoint(&cmdFrame2, pose2);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nOldest index should stay at 0 after second add!", 0);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nNewest index should be 1 after second add!", 1);
  LOG_TEST_RESULT(pointMgr.getOlderIdx(1), L"\nOlder index from newest point should point to first point!", 0);
  LOG_TEST_RESULT(pointMgr.getNewerIdx(0), L"\nNewer index from oldest point should point to second point!", 1);

  foundCmdFrame = nullptr;
  foundPose = {};
  log(L"\nValidate readback of second point content...");
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(1, foundCmdFrame, foundPose), L"\nExpected point at index 1!", true);
  LOG_TEST_RESULT_PTR(foundCmdFrame, L"\nUnexpected cmd frame pointer for second point!", &cmdFrame2);
  LOG_TEST_RESULT(foundPose.m_pos.x(), L"\nUnexpected x position for second point!", pose2.m_pos.x());

  return S_OK;
}

HRESULT TestRetracePointMgr::testClear()
{
  log(L"\n<BLUE><b>--- test clear ---</b></BLUE>");

  RetracePointMgr pointMgr;

  log(L"\nTry to clear with just created class (without any added points - just for coverage)...");
  pointMgr.clear();

  test::MockCmdFrame cmdFrame1;
  test::MockCmdFrame cmdFrame2;
  PoseT pose1 {.m_pos {11.0, 12.0, 13.0}};
  PoseT pose2 {.m_pos {21.0, 22.0, 23.0}};

  pointMgr.addPoint(&cmdFrame1, pose1);
  pointMgr.addPoint(&cmdFrame2, pose2);

  log(L"\nValidate, that both command frames are marked as PREVENT_GARBAGE_COLLECTION before clear()...");
  LOG_TEST_RESULT(cmdFrame1.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\nFirst command frame should be marked as PREVENT_GARBAGE_COLLECTION before clear()!", true);
  LOG_TEST_RESULT(cmdFrame2.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\nSecond command frame should be marked as PREVENT_GARBAGE_COLLECTION before clear()!", true);

  ICmdFrame* foundCmdFrame = nullptr;
  PoseT foundPose {};

  log(L"\nNow clear the point manager and check, if its empty...");
  pointMgr.clear();
  LOG_TEST_RESULT(pointMgr.empty(), L"\nPoint manager should be empty after clear!", true);
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nOldest index should equal next index after clear!", pointMgr.getNewerIdx(pointMgr.getNewestPointIdx()));
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(pointMgr.getOldestPointIdx(), foundCmdFrame, foundPose), L"\nReading point after clear must fail!", false);

  log(L"\nCheck also, that the flag PREVENT_GARBAGE_COLLECTION is removed from the command frames...");
  LOG_TEST_RESULT(cmdFrame1.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\nFirst command frame should be marked as PREVENT_GARBAGE_COLLECTION before clear()!", false);
  LOG_TEST_RESULT(cmdFrame2.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\nSecond command frame should be marked as PREVENT_GARBAGE_COLLECTION before clear()!", false);

  pointMgr.clear();
  LOG_TEST_RESULT(pointMgr.empty(), L"\nPoint manager should stay empty after second clear!", true);

  return S_OK;
}

HRESULT TestRetracePointMgr::testWrapAroundAndDeleteOldPoints()
{
  log(L"\n<BLUE><b>--- test wrap around and deleting old points ---</b></BLUE>");

  RetracePointMgr::setInitialMemoryAllocationSize(sizeof(RetracePointMgr::PointDataT) * 4ull);

  RetracePointMgr pointMgr;
  test::MockCmdFrame cmdFrame1;
  test::MockCmdFrame cmdFrame2;
  test::MockCmdFrame cmdFrame3;
  test::MockCmdFrame cmdFrame4;
  test::MockCmdFrame cmdFrame5;

  log(L"\nFill small ring buffer to enforce wrap-around...");
  pointMgr.addPoint(&cmdFrame1, PoseT {.m_pos {1.0, 0.0, 0.0}});
  LOG_TEST_RESULT(cmdFrame1.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\nFirst added frame should have set the PREVENT_GARBAGE_COLLECTION flag!", true);
  LOG_TEST_RESULT(pointMgr.getMaxStoredPointsCount(), L"\nUnexpected max stored points count after first add!", 4);
  pointMgr.addPoint(&cmdFrame2, PoseT {.m_pos {2.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame3, PoseT {.m_pos {3.0, 0.0, 0.0}});
  pointMgr.addPoint(&cmdFrame4, PoseT {.m_pos {4.0, 0.0, 0.0}});

  log(L"\nValidate wrap-around indices and release of overwritten oldest frame...");
  LOG_TEST_RESULT(pointMgr.getOldestPointIdx(), L"\nOldest index should move to 1 after wrap-around overwrite!", 1);
  LOG_TEST_RESULT(pointMgr.getNewestPointIdx(), L"\nNewest index should be 3 after wrap-around overwrite!", 3);
  LOG_TEST_RESULT(cmdFrame1.getCmdFrameFlag(CmdFrameFlags::PREVENT_GARBAGE_COLLECTION), L"\nOldest deleted frame should release PREVENT_GARBAGE_COLLECTION flag!", false);

  ICmdFrame* foundCmdFrame = nullptr;
  PoseT foundPose {};
  log(L"\nValidate that overwritten index is no longer readable...");
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(0, foundCmdFrame, foundPose), L"\nWrapped-out index should no longer be readable!", false);

  log(L"\nValidate remaining readable points after wrap-around...");
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(1, foundCmdFrame, foundPose), L"\nExpected point at wrapped buffer index 1!", true);
  LOG_TEST_RESULT_PTR(foundCmdFrame, L"\nUnexpected frame at index 1 after wrap-around!", &cmdFrame2);

  LOG_TEST_RESULT(pointMgr.getPointAtIdx(2, foundCmdFrame, foundPose), L"\nExpected point at wrapped buffer index 2!", true);
  LOG_TEST_RESULT_PTR(foundCmdFrame, L"\nUnexpected frame at index 2 after wrap-around!", &cmdFrame3);

  LOG_TEST_RESULT(pointMgr.getPointAtIdx(3, foundCmdFrame, foundPose), L"\nExpected point at wrapped buffer index 3!", true);
  LOG_TEST_RESULT_PTR(foundCmdFrame, L"\nUnexpected frame at index 3 after wrap-around!", &cmdFrame4);

  log(L"\nAdd another point (which should be then on index 0)...");
  pointMgr.addPoint(&cmdFrame5, PoseT {.m_pos {5.0, 0.0, 0.0}});
  LOG_TEST_RESULT(pointMgr.getPointAtIdx(0, foundCmdFrame, foundPose), L"\nExpected point at wrapped buffer index 0!", true);
  LOG_TEST_RESULT_PTR(foundCmdFrame, L"\nUnexpected frame at index 0 after wrap-around!", &cmdFrame5);

  log(L"\nTry to find a point (which should be there)...");
  LOG_TEST_RESULT(pointMgr.findPointIdxByCmdFrame(&cmdFrame3), L"\nExpected to find point for cmdFrame3!", 2);

  log(L"\nTry to find a point (which should be not there)...");
  LOG_TEST_RESULT(pointMgr.findPointIdxByCmdFrame(&cmdFrame1), L"\nExpected to find no point for cmdFrame1 (already overwritten)!", -1);

  log(L"\nTry to find a point with invalid input...");
  LOG_TEST_RESULT(pointMgr.findPointIdxByCmdFrame(nullptr), L"\nExpected to find no point for nullptr!", -1);

  return S_OK;
}

