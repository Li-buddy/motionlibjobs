#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines a job object for
/// the axis torque interpolator (torque operation mode is required) when torque cmd is active
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"

#include "motion/math/interface/i_ipo.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/common/interface/i_dia.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IObj;
    namespace data
    {
      class IAxsData;
      class IOverrideData;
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
    namespace ipo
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

      /// @brief Implements the axis interpolator when moving in torque command
      ///
      /// 
      class JobObjIpoAxsTrq : public job::JobObjectBase
      {
      public: // methods

        /// @brief Constructor.
        JobObjIpoAxsTrq() = default;

        /// @brief Destructor.
        virtual ~JobObjIpoAxsTrq() noexcept;

        /// delete unwanted Copy Constructor.
        JobObjIpoAxsTrq(const JobObjIpoAxsTrq&) = delete;
        /// delete unwanted assignment Constructor.
        JobObjIpoAxsTrq& operator=(JobObjIpoAxsTrq const&) = delete;

        job::JobResult addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType) final;
        job::JobResult registerOutputs(job::IJobDataHandler* handler) final;
        job::JobResult registerInputs(job::IJobDataHandler* handler) final;
        IAmCreatable *createNew() const final;
        IDType getID() const final;
        std::string getJobString( ) const final;
        bool copyToInsertCmd() const final { return false;}

        /// @brief Change the internal ipo. Only for testing!
        /// @param[in]   ipo      new ipo to be set   
        void setIpoForTesting(std::unique_ptr<ipo::IIpo>& ipo)
        {
          m_ipo = std::move(ipo);
        };

        /// @brief Get the internal ipo. Only for testing!
        /// @param[in]   pointer to ipo
        ipo::IIpo* getIpoForTesting()
        {
          return m_ipo.get();
        };

      private: // methods
        /// @brief Copies the commanded motion values into the interpolator. Happens in the preexecute job.
        void copyDataToIpo();

        /// @brief This method calls the execute method of the interpolator.
        ///
        /// The result of the interpolator is used set the ipo values
        /// in the axis data object after each execution step.
        /// Also the ipoTime is incremented here, depending on the ipoStepTime.
        ///
        /// @return                     Return value indicating success or error.
        job::JobResult execute();

        /// @brief This method is called in the preexecution.
        /// @return                     Return value indicating success or error.
        job::JobResult preexecute();
        
        /// @brief Calculates the actual command torque including override and limits
        /// @return                     Return actual command torque for axis
        double getActCommandTorque();

        /// @brief Calculates the actual velocity limit (with override?) and save limits
        /// @return                     Return actual velocity limit for axis
        double getMaxVelocity();

        /// @brief Recalculate, when ipo parameters (e.g. via Override) have been changed
        /// @return                     Return value indicating success or error.
        job::JobResult recalculate();

      private: // data

        std::unique_ptr<IIpo> m_ipo {motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VA)};         ///< ipo math object
        double m_totalTime {};               ///< total interpolation time 
        double m_currentTime{};              ///< Elapsed interpolation time during interpolation phase.
        double m_currentTrq{};               ///< Elapsed interpolation trq (absolute) during interpolation phase.

        double m_absDeltaTrq{};              ///< absolute torque delta
        double m_startTrq{};                 ///< start torque of the current ipo run

        double m_deltaCmdTrq {};             ///< Actual command torque delta 
        double m_currentTargetTrq{};         ///< target torque (in the current instance of the command)
        double m_currentTargetTrqSign {};    ///< direction of the target torque

        bool   m_torqueRampActive {};        ///< is torque interpolation active

        // input
        // these inputs /outputs are with respect to MC_TorqueControl
        const TargetIpoTorque* m_targetIpoTorque{};         ///< (INPUT) Target ipo torque.
        const TorqueRampLimit* m_torqueRampLimit{};         ///< (INPUT) Torque ramp limit.
        const cmd::DynamicLimits* m_cmdDynamicLimits {};    ///< (INPUT) Commanded motion values.
        data::IAxsData*     m_axsData {};                   ///< (INPUT) Interface of state data
        cfg::IAxsCfg const* m_axsCfg {};                    ///< (INPUT) Interface of axis config
        IObj* m_objPtr {};                                  ///< (INPUT) Interface of the motion object
        cmd::ICmd* m_cmd {};                                ///< (INPUT) cmd in which this job runs.
        const data::IOverrideData* m_velOvr {};             ///< the relevant velocity override

        // output
        InterpolatedTime m_ipoTime;          ///< (OUTPUT) the interpolated time
        IpoAxsTrq m_ipoAxsTrq;               ///< (OUTPUT) interpolated torque
        TorqueVelLimit m_torqueVelLimit;     ///< (OUTPUT) torque velocity limit
      };
    }
  }
}
