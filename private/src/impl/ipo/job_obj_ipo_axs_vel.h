#pragma once

/// @file
///
/// This file is part of the motion library and defines a job object for
/// the axis interpolator when moving in velocity command (could be velocity mode
/// or position mode in drive).
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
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

      /// @brief Implements the axis interpolator when moving in velocity command
      ///
      /// 
      class JobObjIpoAxsVel : public job::JobObjectBase
      {
      public: // methods

        /// @brief Constructor.
        JobObjIpoAxsVel() = default;

        /// @brief Destructor.
        virtual ~JobObjIpoAxsVel() noexcept;

        /// delete unwanted Copy Constructor.
        JobObjIpoAxsVel(const JobObjIpoAxsVel&) = delete;
        /// delete unwanted assignment Constructor.
        JobObjIpoAxsVel& operator=(JobObjIpoAxsVel const&) = delete;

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
        
        /// @brief Calculates the actual command velocty including override and limits
        /// @return                     Return actual command velocity for axis
        double getActCommandVelocity();

        /// @brief Calculates the actual command acceleration including acceleration override and limits
        /// @return                     Return actual command acceleration for axis
        double getActCommandAcceleration();

        /// @brief Recalculate, when ipo parameters (e.g. via Override) have been changed
        /// @return                     Return value indicating success or error.
        job::JobResult recalculate();

        /// @brief Check, if we should recalculate because of modulo
        /// @return true, when we should recalculate because of modulo
        bool checkForRecalculateBecauseOfModulo();

      private: // data

        std::unique_ptr<IIpo> m_ipo {motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_AJ)};         ///< ipo math object

        double m_currentTime{};              ///< Elapsed interpolation time during interpolation phase.
        double m_coveredTime{};              ///< Already covered interpolation time from the command start. Needed when interpolation is interrupted e.g. by override change.
        double m_currentPos{};               ///< Elapsed interpolation way (absolute) during interpolation phase.
        double m_coveredDistance{};          ///< covered distance until the most recent ipo run

        double m_prvCmdVel{};                ///< Actual command velocity factor of the last execution cycle
        double m_prvCmdAcc{};                ///< Actual command acceleration factor of the last execution cycle
        double m_thisRunStartPos{};          ///< Start position of the current ipo run

        double m_currentTargetVel{};         ///< target velocity (in the current instance of the command)
        double m_currentTargetVelSign {};    ///< direction of the target velocity
        cmd::DynamicLimitsT m_dynLim;        ///< dynamic limits (in the current instance of the command)

        std::uint64_t m_cyclesAfterTheLastRecalculate {};    ///< number of cycles after the last recalculate
        bool m_isModulo {false};                        ///< are we working on a modulo axis?
        double m_moduloRange {360.0};                   ///< modulo range
        bool m_leftModuloRange {false};                 ///< did we left the modulo range in the last cycle?
          
        // input
        const TargetIpoVelocity* m_targetIpoVelocity{};    ///< (INPUT) Target ipo velocity.
        const cmd::DynamicLimits* m_cmdDynamicLimits {};   ///< (INPUT) Commanded motion values.
        data::IAxsData* m_axsData {};                      ///< (INPUT) Interface of state data
        cfg::IAxsCfg const* m_axsCfg {};                   ///< (INPUT) Interface of axis config
        IObj* m_objPtr {};                                 ///< (INPUT) Interface of the motion object
        cmd::ICmd* m_cmd {};                               ///< (INPUT) cmd in which this job runs.
        const data::IOverrideData* m_velOvr {};            ///< the relevant velocity override
        const data::IOverrideData* m_accOvr{};             ///< the relevant acceleration override

        // output
        InterpolatedTime m_ipoTime;     ///< (OUTPUT) the interpolated time
        IpoAxsPos m_ipoAxsPos;          ///< (OUTPUT) interpolated position
        IpoAxsVel m_ipoAxsVel;          ///< (OUTPUT) interpolated velocity
        IpoAxsAcc m_ipoAxsAcc;          ///< (OUTPUT) interpolated acceleration
        IpoAxsJrk m_ipoAxsJrk;          ///< (OUTPUT) interpolated jerk

        static inline const std::uint64_t MIN_CYCLES_TO_RECALCULATE_BECAUSE_MODULO = 13;       ///< minimum number of cycles to do a recalculation after a modulo gap
      };
    }
  }
}
