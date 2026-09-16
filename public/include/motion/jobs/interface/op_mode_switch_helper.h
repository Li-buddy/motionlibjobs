#pragma once

/// @file
///
/// This file is part of the motion library and defines a helper for switching the drive operation mode.
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/common/defines/dia_defs.h"
#include "motion/jobs/defines/cmd_defs_celix.h"

#ifdef __linux__
#define MOTION_LIB_JOBS_API
#else
#pragma warning(push)
#ifdef motion_lib_jobs_EXPORTS
#pragma warning(disable: 4910 )
#define MOTION_LIB_JOBS_API __declspec(dllexport)
#else
#define MOTION_LIB_JOBS_API __declspec(dllimport)
#endif
#endif

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IObjAxs;
    enum class MotionAxsOperationMode;
    namespace data
    {
      class IAxsData;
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
    namespace opmode
    {
      // ---------------------------------------------------------------------------
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------
      const std::uint32_t SWITCH_TIMEOUT = 500;    ///< timeout for the operation mode switch

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This class provides the needed logic to switch the operation mode of an axis.
      class OpModeSwitchHelper
      {
      public: // types

        /// @brief persistent state for switch progress and IPO handover
        /// 
        /// To keep this class state-less (although the operation mode switch is not), we require some context,
        /// that is provided by the caller and consistent for all calls of the opModeSwitch() function.
        struct Context
        {
          bool          m_switchTriggered {false};        ///< stores the information if the operation mode switch is already triggered
          std::uint32_t m_switchTimeout {0};              ///< timeout for the switch operation in cycles
          bool          m_ipoExtrapolationInitialized {false}; ///< extrapolation state for the current known-mode sequence
        };

      public: // methods

        /// @brief Destructor.
        virtual ~OpModeSwitchHelper() = default;

        /// @brief does the operation mode switch
        ///
        /// Its assumend, that this method is called in the execution of a command.
        /// Because the operation mode switch takes several cycles, the method has to be called
        /// multiple times (in consecutive cycles) until the returned result is not STS_PENDING.
        /// When the result is not STS_PENDING, you got either an error result or STS_OK (switch was successful).
        /// It should be checked before the first call of the opModeSwitch() function, if the axis has the
        /// capability for the target opMode.
        /// 
        /// @param[in] obj            pointer to the axis object (should be always the same for all calls)
        /// @param[in] targetMode     target operation mode (should be always the same for all calls)
        /// @param[in] ctx            context of the operation mode switch (should be always the same for all calls)
        /// @param[in] timeout        timeout for the switch operation in cycles
        /// @return   STS_OK (switch was successful); STS_PENDING (switch is ongoing); error code (ERR_TIMEOUT, ERR_BUSY, ERR_NOK)
        static MOTION_LIB_JOBS_API job::JobResult opModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx, std::uint32_t timeout = SWITCH_TIMEOUT);

        /// @brief does the operation mode switch, but checks before, if the axis supports this opMode (with axis capabilities)
        ///
        /// Its assumend, that this method is called in the execution of a command.
        /// Because the operation mode switch takes several cycles, the method has to be called
        /// multiple times (in consecutive cycles) until the returned result is not STS_PENDING.
        /// When the result is not STS_PENDING, you got either an error result or STS_OK (switch was successful).
        /// It should be checked before the first call of the opModeSwitch() function, if the axis has the
        /// capability for the target opMode.
        /// 
        /// @param[in] obj                pointer to the axis object (should be always the same for all calls)
        /// @param[in] targetMode         target operation mode (should be always the same for all calls)
        /// @param[in] ctx                context of the operation mode switch (should be always the same for all calls)
        /// @param[in] mainDiagnosisCode  main diagnosis code for the command (that requests the operation mode change)
        /// @param[in] sourceInfo         source information of the command (that requests the operation mode change; use "iCmdPtr->getFrame()->getSourceInfo()")
        /// @param[in] timeout            timeout for the switch operation in cycles
        /// @return   STS_OK (switch was successful); STS_PENDING (switch is ongoing); error code (ERR_TIMEOUT, ERR_BUSY, ERR_NOK)
        static MOTION_LIB_JOBS_API job::JobResult opModeSwitchWithCheck(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                                        std::uint32_t mainDiagnosisCode, const motion::core::dia::CmdSourceInfoInternal& sourceInfo, std::uint32_t timeout = SWITCH_TIMEOUT);

        /// @brief Get the default switch timeout in cycles (based on the system configuration and the given cycle time)
        /// @param[in] cycleTimeInS       cycle time of the motion object
        /// @return the default switch timeout in cycles
        static MOTION_LIB_JOBS_API std::uint32_t getDefaultSwitchTimeoutInCycles(double cycleTimeInS);

        /// @brief Get the default switch timeout in cycles (based on the system configuration and the given cycle time)
        /// @param[in] cycleTimeInS       cycle time of the motion object
        /// @return the default switch timeout in cycles
        static MOTION_LIB_JOBS_API std::uint32_t getDefaultSwitchTimeoutInCycles(const IObjPtr* iObjPtr);

        /// @brief does the operation mode switch
        ///
        /// Its assumend, that this method is called in the execution of a command.
        /// Because the operation mode switch takes several cycles, the method has to be called
        /// multiple times (in consecutive cycles) until the returned result is not STS_PENDING.
        /// When the result is not STS_PENDING, you got either an error result or STS_OK (switch was successful).
        /// It should be checked before the first call of the opModeSwitch() function, if the axis has the
        /// capability for the target opMode.
        /// 
        /// @param[in] obj            pointer to the axis object (should be always the same for all calls)
        /// @param[in] targetMode     target operation mode (should be always the same for all calls)
        /// @param[in] ctx            context of the operation mode switch (should be always the same for all calls)
        /// @param[in] timeout        timeout for the switch operation in cycles
        /// @param[in] axsCmdType     type of the axis command for cmd specific opmode handling
        /// @return   STS_OK (switch was successful); STS_PENDING (switch is ongoing); error code (ERR_TIMEOUT, ERR_BUSY, ERR_NOK)
        static MOTION_LIB_JOBS_API job::JobResult opModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx, motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout = SWITCH_TIMEOUT);

        /// @brief does the operation mode switch, but checks before, if the axis supports this opMode (with axis capabilities)
        ///
        /// Its assumend, that this method is called in the execution of a command.
        /// Because the operation mode switch takes several cycles, the method has to be called
        /// multiple times (in consecutive cycles) until the returned result is not STS_PENDING.
        /// When the result is not STS_PENDING, you got either an error result or STS_OK (switch was successful).
        /// It should be checked before the first call of the opModeSwitch() function, if the axis has the
        /// capability for the target opMode.
        /// 
        /// @param[in] obj                pointer to the axis object (should be always the same for all calls)
        /// @param[in] targetMode         target operation mode (should be always the same for all calls)
        /// @param[in] ctx                context of the operation mode switch (should be always the same for all calls)
        /// @param[in] mainDiagnosisCode  main diagnosis code for the command (that requests the operation mode change)
        /// @param[in] sourceInfo         source information of the command (that requests the operation mode change; use "iCmdPtr->getFrame()->getSourceInfo()")
        /// @param[in] timeout            timeout for the switch operation in cycles
        /// @param[in] axsCmdType         type of the axis command for cmd specific opmode handling
        /// @return   STS_OK (switch was successful); STS_PENDING (switch is ongoing); error code (ERR_TIMEOUT, ERR_BUSY, ERR_NOK)
        static MOTION_LIB_JOBS_API job::JobResult opModeSwitchWithCheck(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                                        std::uint32_t mainDiagnosisCode, const motion::core::dia::CmdSourceInfoInternal& sourceInfo, motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout = SWITCH_TIMEOUT);

      private:
        /// @brief Advance switch arbitration, command execution and timeout handling.
        /// @return STS_OK if the requested mode was already active; STS_PENDING if the caller must perform IPO synchronization; error otherwise.
        static job::JobResult advanceOperationModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                         std::uint32_t timeout, MotionAxsOperationMode& actualOperationMode);

        /// @brief Keep IPO state continuous while the operation mode switch is in progress.
        static job::JobResult synchronizeIpoDuringOperationModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode,
                                                                      MotionAxsOperationMode actualOperationMode, Context& ctx,
                                                                      motion::core::cmd::axs::AxsCmdType axsCmdType);

        /// @brief Clear the switch and IPO handover state.
        static void resetOperationModeSwitch(IObjAxs* obj, Context& ctx);

        /// @brief Run the mode-switch state machine and IPO handover.
        static job::JobResult opModeSwitchImpl(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                               motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout);

        /// @brief Run capability checks and the mode-switch state machine.
        static job::JobResult opModeSwitchWithCheckImpl(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                        std::uint32_t mainDiagnosisCode, const motion::core::dia::CmdSourceInfoInternal& sourceInfo,
                                                        motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout,
                                                        const char* diagnosisFunction);

        /// @brief get standstill info from the last commanded velocity
        /// @param opMode   current operation mode
        /// @param axsData  axis data
        /// @return 
        static bool isStandstill(MotionAxsOperationMode opMode, motion::core::data::IAxsData* axsData);
      };
    }
  }
}

#undef MOTION_LIB_JOBS_API

#ifdef WIN32
#pragma warning(pop)
#endif
