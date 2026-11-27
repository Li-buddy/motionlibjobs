#pragma once

/// @file
///
/// @brief This header file is part of the motion library and declarates the mockup of the retrace point manager class
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "motion/jobs/interface/i_retrace_point_mgr.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace test
{

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of classes and structures
// ---------------------------------------------------------------------------

/// @brief This is the mockup of the point manager class for the retrace functionality.
class MockRetracePointMgr : public motion::core::job::IRetracePointMgr
{
public: // methods

  /// @brief Destructor
  virtual ~MockRetracePointMgr() noexcept = default;

  virtual void addPoint(motion::core::cmd::ICmdFrame* cmdFrame, const motion::core::cmd::PoseT& pose) override
  {
    m_points.emplace_back(cmdFrame, pose);
  }
  virtual bool empty() const override { return m_points.empty(); }
  virtual void clear() override { m_points.clear(); }
  virtual std::int64_t getOldestPointIdx() const override { return m_points.empty() ? -1 : 0; }
  virtual std::int64_t getNewestPointIdx() const override { return m_points.empty() ? -1 : static_cast<std::int64_t>(m_points.size() - 1); }
  virtual std::int64_t getOlderIdx(std::int64_t idx) const override { return (idx > 0 && idx < static_cast<std::int64_t>(m_points.size())) ? idx - 1 : -1; }
  virtual std::int64_t getNewerIdx(std::int64_t idx) const override { return (idx >= 0 && idx < static_cast<std::int64_t>(m_points.size()) - 1) ? idx + 1 : -1; }
  virtual bool getPointAtIdx(std::int64_t idx, motion::core::cmd::ICmdFrame*& cmdFrame, motion::core::cmd::PoseT& pose) const override
  {
    if (idx >= 0 && idx < static_cast<std::int64_t>(m_points.size()))
    {
      cmdFrame = m_points[idx].first;
      pose = m_points[idx].second;
      return true;
    }
    return false;
  }
  std::int64_t getStoredPointsCount() const override { return static_cast<std::int64_t>(m_points.size()); }
  std::int64_t getMaxStoredPointsCount() const override { return 2000; }
  std::int64_t findPointIdxByCmdFrame(motion::core::cmd::ICmdFrame* cmdFrame) const override
  {
    for (std::int64_t i = 0; i < static_cast<std::int64_t>(m_points.size()); ++i)
    {
      if (m_points[i].first == cmdFrame)
      {
        return i;
      }
    }
    return -1;
  }
  void deletePointsAtStart(std::int64_t finalIdx) override
  {
    if ((finalIdx < 0) || (finalIdx >= static_cast<std::int64_t>(m_points.size())))
    {
      return;
    }

    m_points.erase(m_points.begin(), m_points.begin() + finalIdx + 1);
  }
  void deletePointsAtEnd(std::int64_t finalIdx) override
  {
    if ((finalIdx < 0) || (finalIdx >= static_cast<std::int64_t>(m_points.size())))
    {
      return;
    }

    m_points.erase(m_points.begin() + finalIdx, m_points.end());
  }
  bool isValidIdx(std::int64_t idx) const override
  {
    return (idx >= 0) && (idx < static_cast<std::int64_t>(m_points.size()));
  }

  std::vector<std::pair<motion::core::cmd::ICmdFrame*, motion::core::cmd::PoseT>> m_points;  ///< Vector of points (command frame and pose)
};

} // namespace motion::core::job
