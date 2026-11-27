#pragma once

/// @file
///
/// @brief This header file is part of the motion library and declarates the retrace job object
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_retrace_point_mgr.h"
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/jobs/interface/i_cmd.h"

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

/// @brief This is the job object class for the retrace functionality.
class JobObjRetrace : public JobObjectBase
{

public: // methods

  /// @brief Constructor
  explicit JobObjRetrace() = default;
  /// @brief Destructor
  virtual ~JobObjRetrace() noexcept = default;


  JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
  JobResult registerInputs(IJobDataHandler* handler) final;
  IAmCreatable* createNew() const final;
  IDType getID() const final;
  std::string getJobString() const final;

private: // methods

  /// @brief Job, that logs the positions for retrace and marks the commands, not to be deleted by the garbage collector.
  /// @return true if the retrace job was successfully prepared, false otherwise
  JobResult logRetracePositionsAndPreventGarbageCollection();


  /// @brief Store the start pose of the command in the retrace point manager.
  /// @param[in] pointMgr        Point manager for the retrace functionality
  /// @param[in] cmd             Own command (to get the command frame for the retrace point)
  /// @param[in] geoIf           Geometry interface to get the start pose of the command
  /// @return S_OK eor an error code, when the start pose could not be stored
  JobResult storeStartPosition(IRetracePointMgr& pointMgr, cmd::ICmd& cmd, IGeometryRead& geoIf);


  JobResult storeEndPosition(IRetracePointMgr& pointMgr, cmd::ICmd& cmd, IGeometryRead& geoIf);

private: // data

  // **************** Preparation data **************************
  const ICmdPtr* m_cmd {};                           ///< (INPUT) cmd in which this job runs (required to mark the cmdFrame for the garbage collection).
  const IGeometryReadPtr* m_iGeoIf {};               ///< (INPUT) this is the geometry interface for start and end position
  const ObjKinData* m_kinData {};                    ///< (INPUT) kinematics data for updating interpolated coordinate system positions
};


} // namespace motion::core::job
