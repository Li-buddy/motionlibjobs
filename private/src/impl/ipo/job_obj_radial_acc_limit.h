#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines a job object for
/// the radial acceleration limit for kinematics
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"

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

/// @brief Implements the radial acceleration limit for kinematics motion
class JobObjRadialAccLimit : public job::JobObjectBase
{
public: // methods

  /// @brief Constructor.
  JobObjRadialAccLimit() = default;

  /// @brief Destructor.
  virtual ~JobObjRadialAccLimit() noexcept = default;

  /// delete unwanted Copy Constructor.
  JobObjRadialAccLimit(const JobObjRadialAccLimit&) = delete;
  /// delete unwanted assignment Constructor.
  JobObjRadialAccLimit& operator=(JobObjRadialAccLimit const&) = delete;


  IAmCreatable *createNew() const final;
  IDType getID() const final;
  std::string getJobString( ) const final;


  JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
  JobResult registerOutputs(IJobDataHandler* handler) final;
  JobResult setJobData(const IContainer* optValues) final;
  const IContainer* getJobData() const final;


private: // data

  cmd::OptRadialAccLimitData m_radialAccLimit {};                       ///< radial acceleration limit parameter of the cmd option.

};

} // namespace motion::core::job
