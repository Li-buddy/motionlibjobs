/// @file
///
/// @brief This header file is part of the motion library and implements the point manager of the retrace functionality.
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "retrace_point_mgr.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
{

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

void RetracePointMgr::addPoint(motion::core::cmd::ICmdFrame* cmdFrame, const motion::core::cmd::PoseT& pose)
{
  if (m_maxPoints == 0)
  {
    m_maxPoints = s_initialMemoryAllocationSize / sizeof(PointDataT);   // set the maximum number of points to 10 MB, this is a tradeoff between memory usage and performance
    m_points.resize(m_maxPoints);                          // allocate initially 10 MB for points, so that we don't have to do any memory allocations later
    m_idxNextPoint = 0;
    m_idxOldestPoint = 0;
  }

  m_points[m_idxNextPoint] = {cmdFrame, pose};             // store the new point at the next index
  m_idxNextPoint = getNewerIdx(m_idxNextPoint);            // increment the index of the next point, wrap around if necessary
  cmdFrame->setCmdFrameFlag(cmd::CmdFrameFlags::PREVENT_GARBAGE_COLLECTION, true);  // prevent the command from being deleted by the garbage collection, because it is still needed for retrace

  if (m_idxNextPoint == m_idxOldestPoint)                  // if the next index is equal to the oldest index, it means we have reached the maximum number of points
  {
    deleteOldestPoint();
  }

  // todo: add here a check for remaining free memory (because we might consume too much with the commands).
  // if it gets too low, then just delete the oldest 10% of the points
  //if (getAvailableMemory() < 1024ull * 1024ull * 100ull)
  //{
  //  deleteOldestPoints(m_maxPoints / 10);
  //}
}

std::int64_t RetracePointMgr::getNewerIdx(std::int64_t idx) const
{
  if (idx < 0)
  {
    return -1;
  }
  ++idx;
  return (idx >= m_maxPoints) ? idx - m_maxPoints : idx;
}

bool RetracePointMgr::isValidIdx(std::int64_t idx) const
{
  if ((idx < 0) || empty())
  {
    return false;
  }
  auto tmpNewestIdx = m_idxOldestPoint + getStoredPointsCount() - 1;         // get the index of the newest point without any wrapping
  auto tmpReadIdx = (idx >= m_idxOldestPoint) ? idx : idx + m_maxPoints;     // get the read index without any wrapping
  return !(tmpReadIdx > tmpNewestIdx);
}

bool RetracePointMgr::getPointAtIdx(std::int64_t idx, motion::core::cmd::ICmdFrame*& cmdFrame, motion::core::cmd::PoseT& pose) const
{
  if (!isValidIdx(idx))
  {
    return false;
  }

  // the given index is valid - return the values
  cmdFrame = m_points[idx].m_cmdFrame;
  pose = m_points[idx].m_pose;

  return true;
}

std::int64_t RetracePointMgr::getOlderIdx(std::int64_t idx) const
{
  if (idx < 0)
  {
    return -1;
  }
  --idx;
  return (idx < 0) ? idx + m_maxPoints : idx;
}

void RetracePointMgr::deleteOldestPoint()
{
  auto newOldestPoint = getNewerIdx(m_idxOldestPoint);   // increment the index of the oldest point, wrap around if necessary AKA "delete the original oldest point at m_idxOldestPoint"

  // when the command frames of the original oldest point and the new oldest point are different, then we have to remove the PREVENT_GARBAGE_COLLECTION flag from the original oldest point,
  // because it is no longer needed and it can be deleted by the garbage collection
  if ((m_points[newOldestPoint].m_cmdFrame != m_points[m_idxOldestPoint].m_cmdFrame) && m_points[m_idxOldestPoint].m_cmdFrame)
  {
    m_points[m_idxOldestPoint].m_cmdFrame->setCmdFrameFlag(cmd::CmdFrameFlags::PREVENT_GARBAGE_COLLECTION, false);  // command may be deleted now
  }

  m_idxOldestPoint = newOldestPoint;                    // update the index of the oldest point
}

void RetracePointMgr::deleteNewestPoint()
{
  // m_idxNextPoint is the index AFTER the newest point, so we have to decrement it to get the index of the newest point
  auto newestPoint = getOlderIdx(m_idxNextPoint);       // point to the newest point (the one to be deleted)
  auto beforeNewestPoint = getOlderIdx(newestPoint);    // point to the point before the newest point (the one that will become the new newest point after deletion)

  // when the command frames of the newest point and the point before the newest point are different, then we have to remove the PREVENT_GARBAGE_COLLECTION flag from the newest point,
  // because it is no longer needed and it can be deleted by the garbage collection
  if ((m_points[beforeNewestPoint].m_cmdFrame != m_points[newestPoint].m_cmdFrame) && m_points[newestPoint].m_cmdFrame)
  {
    m_points[newestPoint].m_cmdFrame->setCmdFrameFlag(cmd::CmdFrameFlags::PREVENT_GARBAGE_COLLECTION, false);  // command may be deleted now
  }

  m_idxNextPoint = newestPoint;                    // update the index of the index after the newest point AKA "delete the original newest point"
}

void RetracePointMgr::deleteOldestPoints(std::int64_t count)
{
  count = std::min(count, getStoredPointsCount());
  for (std::int64_t i = 0; i < count; ++i)
  {
    deleteOldestPoint();
  }
}

std::int64_t RetracePointMgr::getStoredPointsCount() const
{
  auto count = m_idxNextPoint - m_idxOldestPoint;
  return count < 0 ? count + m_maxPoints : count;
}

bool RetracePointMgr::empty() const
{
  return (m_idxNextPoint == m_idxOldestPoint);
}

void RetracePointMgr::clear()
{
  auto idx = m_idxOldestPoint;
  if (idx < 0)
  {
    // not initialized --> just return
    return;
  }

  deleteOldestPoints(getStoredPointsCount());
}

std::int64_t RetracePointMgr::getOldestPointIdx() const
{
  return m_idxOldestPoint;
}

std::int64_t RetracePointMgr::getNewestPointIdx() const
{
  return getOlderIdx(m_idxNextPoint);
}

std::int64_t RetracePointMgr::getMaxStoredPointsCount() const
{
  return m_maxPoints;
}

std::int64_t RetracePointMgr::findPointIdxByCmdFrame(motion::core::cmd::ICmdFrame* cmdFrame) const
{
  if (!cmdFrame)
  {
    return -1;
  }

  // todo: improve this:
  //   use the command ID to find the point, because the command ID is monotonous increasing and we can use a binary search to find the point faster
  //   when one cmdFrame with the same command ID was found, iterate over the points with the same command ID or subID and check for the exact pointer of the cmdFrame
  auto idx = m_idxOldestPoint;
  auto cnt = getStoredPointsCount();
  for (std::int64_t i = 0; i < cnt; ++i)
  {
    if (m_points[idx].m_cmdFrame == cmdFrame)
    {
      return idx;
    }
    idx = getNewerIdx(idx);
  }
  return -1; // not found
}

void RetracePointMgr::deletePointsAtStart(std::int64_t finalIdx)
{
  if (!isValidIdx(finalIdx))
  {
    return;
  }

  while (m_idxOldestPoint != finalIdx)
  {
    deleteOldestPoint();
  }
  deleteOldestPoint();   // delete the point at finalIdx too
}

void RetracePointMgr::deletePointsAtEnd(std::int64_t finalIdx)
{
  if (!isValidIdx(finalIdx))
  {
    return;
  }

  while (m_idxNextPoint != finalIdx)
  {
    deleteNewestPoint();
  }
}


void RetracePointMgr::setInitialMemoryAllocationSize(std::uint64_t size)
{
  s_initialMemoryAllocationSize = size;
}


} // namespace motion::core::job





extern "C" motion::core::job::IRetracePointMgr* createRetracePointMgr()
{
  return new motion::core::job::RetracePointMgr();
}
