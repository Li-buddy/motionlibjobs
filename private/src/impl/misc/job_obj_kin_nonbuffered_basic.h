#pragma once

/// @file
///
/// @brief This file is part of the motion library and define the start position logic for the job object for the kinematics non buffered commands.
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
#include "motion/jobs/defines/job_data_defs.h"

#include "motion/jobs/interface/i_kin_cmd.h"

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

  /// @class JobObjKinNonbuffered
  /// This is the job object class for the kinematics non buffered start position.
  class JobObjKinNonbufferedBasic
  {
  public: // methods

    /// @brief Constructor.
    explicit JobObjKinNonbufferedBasic() = default;
    /// @brief Destructor.
    virtual ~JobObjKinNonbufferedBasic() noexcept = default;
        
    /// delete unwanted Copy Constructor.
    JobObjKinNonbufferedBasic(const JobObjKinNonbufferedBasic&) = delete;
    /// delete unwanted assignment Constructor.
    JobObjKinNonbufferedBasic& operator=(JobObjKinNonbufferedBasic const&) = delete;
        
    job::JobResult addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType);

    job::JobResult registerOutputs(job::IJobDataHandler *handler);

    job::JobResult registerInputs(job::IJobDataHandler *handler);

  private: // methods

    // ---------------------------- Jobs -----------------------------------

    /// @brief Read interpolator position and set it as start position of the command
    /// @return                     Return value indicating success or error.
    job::JobResult changeStartPosJob();

    /// @brief increase the start velocity of the command
    /// @return                     Return value indicating success or error.
    job::JobResult changeStartVelJob();

    /// @brief check the start velocity of the command with the limit trajectory start velocity
    /// @return                     Return value indicating success or error.
    job::JobResult checkStartVelJob();

    // ---------------------------- internal methods ------------------------

    /// @brief helper to determine the axis index of the most dominant axis
    /// @param[in]  axsVal        values of the axes
    /// @return the axis index of the most dominant axis
    static std::uint32_t getMostDominantAxisIdx(const double* axsVal);

    /// @brief calculate the start direction vector of the own command (in ACS)
    /// @param[out] startDir      output: start direction
    /// @param[in]  incPos        incremented position of the geometry job list (with path length of START_DIR_PROBE_LENGTH)
    void getStartDir(double* startDir, const double* incPos);

  private: // data

    const double START_DIR_PROBE_LENGTH = 1E-5;           ///< length for calling the geometry job list to determine the start direction (10µm)


    // inputs of job object
    const ObjKinData* m_kinData {};                       ///< (INPUT) Interface of kinematics objects data
    const KinematicsPos* m_geoIpoPos {};                  ///< (INPUT) axis positions (is output of the geometry job list)
    IObj* m_iObj {};                                      ///< (INPUT) Interface of the motion object
    motion::core::cmd::kin::IKinCmd* m_iKinCmd {};        ///< (INPUT) Interface of the command
    const IZoneMgr* m_iZoneMgr {};                        ///< (INPUT) Interface of the zone manager

    // outputs of job object
    KinStartPos m_immediateStartPosACS {};                ///< (OUTPUT) start position of the command (Ipo position at the moment the nonbuffered cmd got commanded) in ACS
    RequestedPathVelStart m_pathStartVel {};              ///< (OUTPUT) the start path velocity for the command
  };

} // namespace motion::core::job
