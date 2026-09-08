#pragma once

/// @file
///
/// @brief This file is part of the motion library and define the chasing ipo logic for the job object for the kinematics non buffered commands.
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
#include "motion/math/interface/i_chasing_ipo.h"

#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"

#include "motion/core/extension/i_axs_data.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::ipo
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

/// @brief This is the job object class for the kinematics chasing interpolator.
class JobObjKinChasing
{
public: // methods

  /// @brief Constructor.
  explicit JobObjKinChasing() = default;
  /// @brief Destructor.
  virtual ~JobObjKinChasing() noexcept = default;
        
  /// delete unwanted Copy Constructor.
  JobObjKinChasing(const JobObjKinChasing&) = delete;
  /// delete unwanted assignment Constructor.
  JobObjKinChasing& operator=(JobObjKinChasing const&) = delete;
        
  job::JobResult addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType);
  job::JobResult registerOutputs(job::IJobDataHandler *handler);
  job::JobResult registerInputs(job::IJobDataHandler *handler);

  /// @brief are all axis chasing interpolators sync'd?
  /// @return true, when all axis chasing interpolators are sync'd
  bool allSyncd() const;

  /// @brief Change the internal ipo. Only for testing!
  /// @param[in]   ipo      new ipo to be set   
  void setIpoForTesting(std::vector<std::unique_ptr<IChasingIpo>> &ipos)
  {
    for (size_t i = 0; i < std::min(ipos.size(), m_allIpo.size()); ++i)
    {
      m_allIpo[i].m_ipo = std::move(ipos[i]);
    }
  };

  /// @brief Get the internal ipo. Only for testing!
  /// @param index 
  /// @return pointer to ipo
  ipo::IIpo* getIpoForTesting(size_t index)
  {
    return m_allIpo[index].m_ipo.get();
  };

private: // types

  /// @brief all data of a single axis
  struct SingleAxis
  {
    std::unique_ptr<IChasingIpo> m_ipo;           ///< chasing interpolator
    const motion::core::data::IAxsData* m_data {};///< state of the axis
    std::size_t m_idx {};                         ///< index of the axis
    double m_lastPos {};                          ///< old position of the axis
    double m_lastVel {};                          ///< old velocity of the axis
    double m_lastAcc {};                          ///< old acceleration of the axis
    double m_velMax {};                           ///< velocity limit of the axis for override 100%
    double m_accMax {};                           ///< acceleration limit of the axis for override 100%
  };

private: // methods

  // ---------------------------- Jobs -----------------------------------

  /// @brief Get pointers to the data objects of all kinematics axes in the preparation
  /// @return                     Return value indicating success or error.
  job::JobResult initKinAxsDataJob();

  /// @brief Get the state of all kinematics axes
  /// @return                     Return value indicating success or error.
  job::JobResult getKinAxesStateJob();

  /// @brief Execution job (calculate the new set points for all kinematics axes)
  ///
  /// @return     STATUS_OK, when okay.
  job::JobResult calculateChasingStateJob();

  /// @brief Prepare job (calculate additional lines for safe zone check)
  /// @return     STATUS_OK, when okay.
  job::JobResult calcAdditionalSafeZoneLinesJob();


  // ---------------------------- internal methods ------------------------

  /// @brief get the braking position (all axes brake with current axis limits) in ACS
  /// @param[out]  brakePos    the calculated braking position
  /// @param[in]   distFactor  some factor, that is applied to the braking distance
  void getBrakePos(cmd::KinPose& brakePos, double distFactor);

  /// @brief determines the effective axis velocity taking safety state into account
  /// @param velActCmd          act cmd vel for axis (velMax * poti)
  /// @param velAxsDriveSLS     configured safe velocity for the focused axis
  /// @param flagAxsDriveSLS    configured safety state for the focused axis
  /// @return determined effective velocity
  double getVelAxsIpoEff(double velActCmd, double velAxsDriveSLS, bool flagAxsDriveSLS) const;


private: // data

  std::vector<SingleAxis> m_allIpo;                           ///< all single axis data

  bool m_init {false};                                        ///< are the internal structure initialized?
  double m_cycleTime {};                                      ///< motion cycle time
  double m_timeStamp {};                                      ///< time stamp, for debugging
  bool m_allFinished {false};                                 ///< have all axis sync'd with the master?
  std::array<double, MAX_AXES_PER_KIN> m_velAxsDriveSLS {};   ///< configured safe axis velocity for every axis
  std::array<bool, MAX_AXES_PER_KIN> m_flagDriveSLS {};       ///< configured safe enable state for every axis

  // inputs of job object
  const IpoKinPos* m_ipoPos {};                               ///< (INPUT) ACS position of the kinematics
  IObj* m_iObj {};                                            ///< (INPUT) Interface of the motion object
  cmd::ICmd* m_iCmd {};                                       ///< (INPUT) cmd in which this job object runs.
  data::IKinData* m_iKinData {};                              ///< (INPUT) kinematics object data
  const KinAxsCfg* m_kinAxsCfg {};                            ///< (INPUT) pointers to the axis configurations
  const cmd::CmdKinPosition* m_cmdEndPosACS {};               ///< (INPUT) absolute ACS target position of the cmd
  SafeZoneLines* m_safeZoneLines {};                          ///< (INPUT/OUTPUT) current safe zone lines AND added safe zone lines based on the commanded motion
  const data::IOverrideData* m_velOvr {};                     ///< velocity override
  const data::IOverrideData* m_accOvr {};                     ///< acceleration override

  // outputs of job object
  IpoKinPos m_outIpoPos;                                      ///< (OUTPUT) the interpolated kinematics position in ACS (execution)
};

} // namespace motion::core::ipo
