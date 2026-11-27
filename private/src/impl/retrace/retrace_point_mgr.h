#pragma once

/// @file
///
/// @brief This header file is part of the motion library and declarates the retrace point manager class
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <vector>
#include "motion/jobs/interface/i_retrace_point_mgr.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

class TestRetracePointMgr;

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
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

/// @brief This is the point manager class for the retrace functionality.
class RetracePointMgr : public IRetracePointMgr
{

  friend class ::TestRetracePointMgr;

public: // methods

  /// @brief Destructor
  virtual ~RetracePointMgr() noexcept = default;


  void addPoint(motion::core::cmd::ICmdFrame* cmdFrame, const motion::core::cmd::PoseT& pose) final;
  bool empty() const final;
  void clear() final;
  std::int64_t getOldestPointIdx() const final;
  std::int64_t getNewestPointIdx() const final;
  std::int64_t getOlderIdx(std::int64_t idx) const  final;
  std::int64_t getNewerIdx(std::int64_t idx) const final;
  bool getPointAtIdx(std::int64_t idx, motion::core::cmd::ICmdFrame*& cmdFrame, motion::core::cmd::PoseT& pose) const final;
  std::int64_t getStoredPointsCount() const final;
  std::int64_t getMaxStoredPointsCount() const final;
  std::int64_t findPointIdxByCmdFrame(motion::core::cmd::ICmdFrame* cmdFrame) const final;
  void deletePointsAtStart(std::int64_t finalIdx) final;
  void deletePointsAtEnd(std::int64_t finalIdx) final;
  bool isValidIdx(std::int64_t idx) const final;

private: // types

  /// @brief Data structure for a single point in the retrace point manager
  struct PointDataT
  {
    motion::core::cmd::ICmdFrame* m_cmdFrame {};      ///< Pointer to the command frame
    motion::core::cmd::PoseT m_pose {};               ///< The pose of the point
  };

private: // methods

  /// @brief Delete the oldest point in the vector (may also remove the PREVENT_GARBAGE_COLLECTION flag from related command frames)
  void deleteOldestPoint();

  /// @brief Delete the newest point in the vector (may also remove the PREVENT_GARBAGE_COLLECTION flag from related command frames)
  void deleteNewestPoint();

  /// @brief Delete the oldest points
  /// @param[in] count      Number of oldest points to be deleted
  void deleteOldestPoints(std::int64_t count);


  /// @brief Just for unit test: Set the initial memory allocation size for the vector of points (default is 10MB)
  /// @param[in] size           initial memory allocation size for the vector of points
  static void setInitialMemoryAllocationSize(std::uint64_t size);

private: // data

  std::vector<PointDataT> m_points {};                ///< Vector of points in the retrace point manager
  std::int64_t m_maxPoints {0};                       ///< Maximum number of points in the retrace point manager
  std::int64_t m_idxOldestPoint {-1};                 ///< Index of the oldest point in the retrace point manager (-1 means no point is available)
  std::int64_t m_idxNextPoint {-1};                   ///< Index of the new point in the retrace point manager (-1 means not initialized yet)

  inline static std::uint64_t s_initialMemoryAllocationSize {1024ull * 1024ull * 10ull}; ///< size of the initial memory block for m_points == 10MB (can be changed by unit test to have a smaller vector)

};


} // namespace motion::core::job
