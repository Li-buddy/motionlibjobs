#pragma once

/// @file
///
/// @brief This header file is part of the motion library and declarates the retrace generated job object
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "motion/common/interface/i_dia.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/jobs/interface/job_object_base.h"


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

/// @brief This is the job object class for the retrace generated functionality.
class JobObjRetraceGenerated : public JobObjectBase
{

public: // methods

  /// @brief Constructor
  explicit JobObjRetraceGenerated() = default;
  /// @brief Destructor
  virtual ~JobObjRetraceGenerated() noexcept = default;


  JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
  JobResult registerInputs(IJobDataHandler* handler) final;
  JobResult registerOutputs(IJobDataHandler* handler) final;
  IAmCreatable* createNew() const final;
  IDType getID() const final;
  JobResult setJobData(const IContainer* jobData) final;
  const IContainer* getJobData() const final;
  std::string getJobString() const final;

private: // methods

  /// @brief checks if the interpolation of the retrace command is done
  /// @return     STATUS_OK, when okay.
  JobResult checkInterpolationDone();

private: // data

  cmd::OptRetraceGeneratedData m_cmdOptParam;     ///< parameters of the retrace generated job object
  RetracePointIdx m_retracePointIdx;              ///< (OUTPUT) retrace point index of the retrace generated job object
  bool m_msgGenerated {false};                    ///< true, when a message has been generated, that we reached the end of the path
  bool m_firstExecution {true};                   ///< true, when this is the first execution of the job object (used to update active command only once)

  const IGeometryReadPtr* m_iGeoIf {};            ///< (INPUT) this is the geometry interface for start and end position
  const ICmdPtr* m_cmd {};                        ///< (INPUT) cmd in which this job runs.
  data::IKinData* m_kinData {};                   ///< (INPUT) kinematic data interface
  dia::IDia* m_diag {};                           ///< (INPUT) diagnosis object to create messages

  // **************** Execution data **************************
  const InterpolatedLength* m_ipoLengthExec {};   ///< (INPUT) interpolated length from the ipo

};


} // namespace motion::core::job
