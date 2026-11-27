#pragma once

/// @file
///
/// @brief This header file is part of the motion library and declarates the interface of the retrace point manager class
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <cstdint>
#include "motion/kinematics/defines/kin_basic_types_sdk_basic.h"
#include "motion/jobs/interface/i_cmd_frame.h"


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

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

/// @brief This is the interface of the point manager class for the retrace functionality.
class IRetracePointMgr
{
public: // methods

  /// @brief Destructor
  virtual ~IRetracePointMgr() noexcept = default;

  /// @brief Adds a point to the retrace point manager
  /// @param[in] cmdFrame Pointer to the command frame
  /// @param[in] pose The pose to be added
  virtual void addPoint(motion::core::cmd::ICmdFrame* cmdFrame, const motion::core::cmd::PoseT& pose) = 0;

  /// @brief Returns, if the retrace point manager is empty
  /// @return True, if the retrace point manager is empty, false otherwise
  virtual bool empty() const = 0;

  /// @brief Clears the retrace point manager
  virtual void clear() = 0;

  /// @brief Returns the index of the oldest point 
  /// @return the index of the oldest point (or -1, when there is no point stored)
  virtual std::int64_t getOldestPointIdx() const = 0;

  /// @brief Returns the index of the newest point 
  /// @return the index of the newest point (or -1, when there is no point stored)
  virtual std::int64_t getNewestPointIdx() const = 0;

  /// @brief Returns the index of the next older point
  /// @param[in] idx       index of the current point
  /// @return the index of the next older point (or -1, when there is no point stored or idx was negative)
  virtual std::int64_t getOlderIdx(std::int64_t idx) const = 0;

  /// @brief Returns the index of the next newer point
  /// @param[in] idx       index of the current point
  /// @return the index of the next newer point (or -1, when there is no point stored or idx was negative)
  virtual std::int64_t getNewerIdx(std::int64_t idx) const = 0;

  /// @brief Returns the stored data at the given index
  /// @param[in]  idx       index of the point to be read
  /// @param[out] cmdFrame  command frame of the stored point
  /// @param[out] pose      pose of the returned point
  /// @return true, when the index was valid (the returned values are only valid then)
  virtual bool getPointAtIdx(std::int64_t idx, motion::core::cmd::ICmdFrame*& cmdFrame, motion::core::cmd::PoseT& pose) const = 0;

  /// @brief Returns the number of stored points
  /// @return the number of stored points
  virtual std::int64_t getStoredPointsCount() const = 0;

  /// @brief Returns the maximum number of stored points (depending on the reserved memory)
  ///
  /// This might be initially 0, because the memory is reserved, when the first point is added. The maximum number of stored
  /// points might be increased, when new memory is allocated.
  /// 
  /// @return the maximum number of stored points
  virtual std::int64_t getMaxStoredPointsCount() const = 0;

  /// @brief Returns the index of the point with the given command frame
  ///
  /// Please note, that the command frame must be valid, because the function uses the command ID to find the point.
  /// 
  /// @param[in] cmdFrame   command frame of the point to be searched
  /// @return the index of the point with the given command frame (or -1, when there is no point stored with the given command frame)
  virtual std::int64_t findPointIdxByCmdFrame(motion::core::cmd::ICmdFrame* cmdFrame) const = 0;

  /// @brief Delete points at the start (oldest recoded points) until the given index.
  ///
  /// The point at the given index is deleted too. Please note, that the commands, that are referenced from the deleted 
  /// points may also be deleted. (or at least given to the garbage collection)
  ///
  /// @param[in] finalIdx   newest point to delete
  virtual void deletePointsAtStart(std::int64_t finalIdx) = 0;

  /// @brief Delete points at the end (newest recoded points) until the given index.
  ///
  /// The point at the given index is deleted too.
  ///
  /// @param[in] finalIdx   oldest point to delete
  virtual void deletePointsAtEnd(std::int64_t finalIdx) = 0;

  /// @brief Check, if the given index is valid (i.e. points to a stored point)
  /// @param[in] idx        Index to be checked
  /// @return true, when the index is valid (the returned values are only valid then
  virtual bool isValidIdx(std::int64_t idx) const = 0;
};

} // namespace motion::core::job



#ifdef __linux__
#define MOTION_LIB_JOBS_API
#else
#pragma warning(push)
#ifdef motion_lib_jobs_EXPORTS
#pragma warning(disable: 4910 )
#define MOTION_LIB_JOBS_API __declspec(dllexport)
#else
#define MOTION_LIB_JOBS_API __declspec(dllimport)
#endif
#endif


/// @brief get an instance of the retrace point manager
/// @return an instance of the retrace point manager
extern "C" MOTION_LIB_JOBS_API motion::core::job::IRetracePointMgr* createRetracePointMgr();

#undef MOTION_LIB_JOBS_API

#ifdef WIN32
#pragma warning(pop)
#endif
