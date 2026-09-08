#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the job object for the kinematics non buffered commands (start position as well as chasing ipo).
/// 
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/SIGaYw">https://inside-docupedia.bosch.com/confluence/x/SIGaYw</a>
///
/// SPDX-FileCopyrightText: Copyright (c) 2021-2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "job_obj_kin_chasing.h"
#include "job_obj_kin_nonbuffered_basic.h"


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
  // Forward references
  // ---------------------------------------------------------------------------
      
      
  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief This is the job object class for the kinematics non buffered start position.
  class JobObjKinNonbuffered : public motion::core::job::JobObjectBase
  {
  public: // methods

    /// @brief Constructor.
    explicit JobObjKinNonbuffered() = default;
    /// @brief Destructor.
    virtual ~JobObjKinNonbuffered() noexcept = default;
        
    /// delete unwanted Copy Constructor.
    JobObjKinNonbuffered(const JobObjKinNonbuffered&) = delete;
    /// delete unwanted assignment Constructor.
    JobObjKinNonbuffered& operator=(JobObjKinNonbuffered const&) = delete;
        
    job::JobResult addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType) final;
    job::JobResult registerOutputs(job::IJobDataHandler *handler) final;
    job::JobResult registerInputs(job::IJobDataHandler *handler) final;
    std::string getJobString( ) const final;

    IAmCreatable *createNew() const final;
    IDType getID() const final;
    bool copyToInsertCmd() const final { return false;}

  private:
    JobObjKinNonbufferedBasic m_startPosJobObj;             ///< Job object sub part for the start position of the non buffered command
    motion::core::ipo::JobObjKinChasing m_chasingJobObj;    ///< Job object sub part for the chasing interpolator of the non buffered command
  };

} // namespace motion::core::job
