#pragma once

/// @file
///
/// This file is part of motion core and defines the Cartesian fallback for joint transformation.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <memory>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_job_obj_mcs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/common/interface/i_dia.h"

#include "motion/kinematics/defines/joint_trafo_defs.h"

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
namespace motion::core
{
  class IContainer;
  class IObjMaster;

  namespace joint_trafo
  {
    class IJointTrafo;
  }
}


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace motion::core::job
{

  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// Parts of the Job object MCS transformations, that implement the Cartesian fallback for joint transformation.
  class JobObjMCSFallbackCartesian
  {
  public: // methods

    /// @brief Destructor
    virtual ~JobObjMCSFallbackCartesian() noexcept = default;

    JobResult addJobsToJoblist(IJobList& jobList, JobListTypes jobListType);
    JobResult registerInputs(IJobDataHandler& handler);

  protected: // methods

    /// @brief Job for init the cartesian simple transformation
    /// @return     STATUS_OK, when okay.
    JobResult initCartesianSimpleTrafo();

  private: // methods

    /// @brief Job for cartesian simple backward transformation
    /// @param[in,out]  context     trafo context
    /// @return     STATUS_OK, when okay.
    JobResult cartesianBwdSimpleTrafo(const JobListContext& context);

    /// @brief Job for cartesian simple backward transformation in geometry JobList
    /// @param[in]  mcsPos     MCS Position
    /// @param[out] acsPos     calculated ACS position
    /// @return     STATUS_OK, when okay.
    JobResult cartesianBwdSimpleTrafo(const cmd::KinPose& mcsPos, cmd::KinPose& acsPos);

    /// @brief Job for cartesian simple forward transformation
    /// @param[in,out]  context     trafo context
    /// @return     STATUS_OK, when okay.
    JobResult cartesianFwdSimpleTrafo(const JobListContext& context);

    /// @brief Internal function to determine the mcs position
    /// @param[in]  acsPos     ACS Position
    /// @param[out] mcsPos     calculated MCS position
    /// @return     STATUS_OK, when okay.
    JobResult calcCartFwdSimpleTrafo(const cmd::KinPose& acsPos, cmd::KinPose& mcsPos);


  protected: // data

    int m_powIdx{};                                       ///< POW index of the joint transformation

    const KinematicsPos* m_mcsPosExec{};                  ///< (INPUT)  position referring to MCS (backward transformation in execution joblist)
    KinematicsPos m_acsPosExec;                           ///< (OUTPUT) position referring to ACS (backward transformation in execution joblist)

    const IObjPtr* m_iObjPtr {};                          ///< (INPUT)  interface of the motion object (needed for axis direction)
    const ObjKinData* m_kinData{};                        ///< (INPUT) kinematics data (required to get the shared pointer of the joint transformation)
    dia::IDia* m_dia {};                           ///< pointer to the diagnosis interface

    std::array<double, MAX_AXES_PER_KIN> m_dirFactor {};  ///< direction factor (for simple cartesian trafo AND real joint transformation)

    JointTrafoCapabilities* m_capaJobData {};             ///< (INPUT/OUTPUT) joint trafo capabilities (provided by GeoBase and filled here)
    JointTrafoCapabilities m_capaJobDataOwn {};           ///< joint trafo capabilities (when no GeoBase is there, then this job object provides the joint trafo capabilities - for the Cartesian fallback)
    motion::core::KinPoseCapMCSJD m_kinPoseCapMCS {motion::core::cmd::KinPoseCapabilitiesT(motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI, {})};       ///< (OUTPUT) capabilities of the kinematics pose in MCS for POW==BASE
    motion::core::KinPoseCapMCSJD* m_kinPoseCapMCSPtr {};       ///< (INPUT) capabilities of the kinematics pose in MCS
    motion::core::KinPoseCapWCSJD m_kinPoseCapWCS {motion::core::cmd::KinPoseCapabilitiesT(motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI, {})};       ///< (OUTPUT) capabilities of the kinematics pose in WCS for POW==BASE
    motion::core::KinPoseCapWCSJD* m_kinPoseCapWCSPtr {};       ///< (INPUT) capabilities of the kinematics pose in WCS
    const motion::core::KinPoseCapACSJD* m_kinPoseCapACS {};      ///< (INPUT) capabilities of the kinematics pose in ACS

  private: // data

    const std::array<std::uint8_t, MAX_POS_CRDS> M_POS_FLAGS {{cmd::POS_CAP_X, cmd::POS_CAP_Y, cmd::POS_CAP_Z}};    ///< position flags to create the capability for simple cartesian trafo

  };

} // namespace motion::core::job
