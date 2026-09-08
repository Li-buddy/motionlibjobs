#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the JobObject for the command KinCyclicSetPointPCS
///
/// SPDX-FileCopyrightText: Copyright (C) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 
//

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/common/interface/i_dia.h"

#include "motion/math/interface/i_brake_ramp_svaj.h"
#include "motion/math/interface/i_polynomial_D5.h"
#include "motion/kinematics/defines/eigen3.h"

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
namespace motion
{
  namespace core
  { 
    class IContainer;
  }
}

namespace motion
{
  namespace core
  {
    namespace job
    {
      class IJobObjFeedGroup;
    }
  }
}

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace motion
{
  namespace core
  {
    namespace job
    {

      // ---------------------------------------------------------------------------
     // Declaration of classes and structures
     // ---------------------------------------------------------------------------

      /// @brief This is the JobObject for the cyclicSetPointPCS.
      class JobObjGeoCyclicSetPointPCS : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoCyclicSetPointPCS() = default;
        /// @brief Destructor
        virtual ~JobObjGeoCyclicSetPointPCS() noexcept = default;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        std::string getJobString( ) const final;

        JobResult checkParameter(const IContainer* /*optValues*/, dia::IDia* /*diagnosis*/) const final { return JobResult::STS_OK; }
        bool copyToInsertCmd() const final { return false;}

      private: // methods

        /// @brief prepare job for cyclicSetPointPCS 
        /// @return   Status = STS_OK, when everything is okay.
        JobResult prepCyclicSetPoint();

        /// @brief read extern cyclicSetPoint and write to extKinPos
        /// @return   Status = STS_OK, when everything is okay.
        JobResult geoCyclicSetPoint();

        /// @brief Write the end position in ACS to jobData
        /// @return   Status = STS_OK, when everything is okay.
        JobResult setCmdEndPosACS();

      private: // data
        IpoKinPos m_ipoKinPos{};                                                    ///< (OUTPUT) actual interpolated values from ipo and geometry object
        IpoKinVel m_ipoKinVel{};                                                    ///< (OUTPUT) interpolated velocity
        IpoKinAcc m_ipoKinAcc{};                                                    ///< (OUTPUT) interpolated acceleration
        IpoKinJrk m_ipoKinJrk{};                                                    ///< (OUTPUT) interpolated jerk
        KinematicsPos m_extKinPos{};                                                ///< (OUTPUT) the external kinematics position (KinPose = old)
        cmd::CmdKinPosition m_cmdEndPosACS;                                         ///< (OUTPUT) absolute ACS target position of the cmd

        const KinStartPos* m_cmdStartPosACS{};                                      ///< (INPUT) pointer to the command start postion in ACS
        const motion::core::cmd::kin::KinCmdCyclicSetPointPCSData* m_cmdData {};    ///< (INPUT) Command data (virtual function access required)
        const motion::core::IObjPtr* m_iObjPtr {};                                  ///< (INPUT) interface of motion object
        const motion::core::ICmdPtr* m_cmd {};                                      ///< (INPUT) cmd in which this job object runs
        IJobObjFeedGroup* m_iFeedGroup {};                                          ///< (INPUT) interface to the feedGroup
        const KinematicsPos* m_currentPosACS {};                                    ///< (INPUT) pointer to the current command postion ACS
        const KinPoseInfoJD* m_cmdKinPoseInfo {};                                   ///< (INPUT) kinPoseInfo current command

        cmd::KinPose m_extKinPosPrev {};                                            ///< the previous external kinematics position (KinPose = old)
        dia::IDia* m_diagnosis {};                                                  ///< diagnosis object of the related motion object
        motion::core::data::IKinData* m_kinData {};                                 ///< pointer to the kinematic data
        motion::core::cfg::IKinCfg* m_kinCfg {};                                    ///< pointer to the kinematic config
        double m_cycTime {};                                                        ///< cycle time from kinematics

        // data for brake ramp
        bool m_flagActiveBR {};                                           ///< true if brake ramp is active
        double m_dTimeBR {};                                              ///< dTime of the brake ramp (given as parameter or calculated out of dynamic kinematics limits)
        double m_timeStartBR {};                                          ///< start time of the brake ramp
        double m_curTimeBR {0.0};                                         ///< current time for brake ramp; brake ramp starts with time=0
        std::unique_ptr<ipo::IBrakeRampSVAJ> m_breakRamp1DTrajectory;     ///< brake ramp 1D trajectory to determine brake ramp dTime
        std::unique_ptr<spline::IPolynomialD5> m_breakRampPolyFactor;     ///< polynomial curve from one to zero for factor of brake ramp
        motion::core::cmd::PositionT m_posDirBR {0.0, 0.0, 0.0};          ///< position direction of the brake ramp
        Eigen::AngleAxisd m_oriDirBR {};                                  ///< orientation direction of the brake ramp
        double m_axsDirBR[motion::core::MAX_ADD_CRDS] {};                 ///< axes direction of the brake 

      };
    }
  }
}
