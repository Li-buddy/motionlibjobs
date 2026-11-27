#pragma once

///
/// @brief This header file is part of the motion library and defines the specialized
/// command data types for all kinematic commands.
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "motion/base/defines/ipo_defs.h"
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/kinematics/defines/cmd_kin_basic_types.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace cmd
    {
      namespace kin
      {
        // ---------------------------------------------------------------------------
        // Declaration of data types
        // ---------------------------------------------------------------------------

        /// @brief Command data for KinCmdMoveLin
        struct KinCmdMoveDataT
        {
          KinPose m_cmdPos;                           ///< Commanded target positions for all axes
          CmdTargetCOS m_cmdCOS{CmdTargetCOS::PCS};   ///< Coordinate system of commanded target position (m_cmdPos)
          DynamicLimitsT m_cmdDynamicLimits;          ///< Commanded dynamic limits
        };

        /// @brief Command data for KinCmdMoveDirect
        struct KinCmdMoveDirectDataT
        {
          KinPose m_cmdPos;                           ///< Commanded target positions for all axes
          CmdTargetCOS m_cmdCOS{CmdTargetCOS::PCS};   ///< Coordinate system of commanded target position (m_cmdPos)
        };

        /// @brief Command data for KinCmdMoveDirectAsync
        struct KinCmdMoveDirectAsyncDataT
        {
          KinPose m_cmdPos;                           ///< Commanded target positions for all axes
          CmdTargetCOS m_cmdCOS {CmdTargetCOS::PCS};  ///< Coordinate system of commanded target position (m_cmdPos)
          DynamicLimitsT m_cmdDynamicLimFactors;      ///< Commanded dynamic limit factors
        };

        /// @brief Command data for KinCmdJog
        struct KinCmdJogDataT
        {
          KinPose m_cmdDir;                           ///< Commanded direction vector for all axes
          CmdTargetCOS m_cmdCOS{CmdTargetCOS::PCS};   ///< Coordinate system of commanded direction (m_cmdDir)
          double m_increment{0.0};                    ///< Increment for jogging
          DynamicLimitsT m_cmdDynamicLimits;          ///< Commanded dynamic limits
        };

        /// @brief Command data for KinCmdContour
        struct KinCmdContourDataT
        {
          std::uint32_t m_cmdsToPrepare {0};          ///< commands to be prepared
        };

        /// @brief Command data for KinCmdAbort
        struct KinCmdAbortDataT
        {
          ipo::IVAJBrakeLimit m_brakeLim {ipo::IVAJBrakeLimit::BRAKE_WITH_COMMANDED_LIMITS};    ///< type of brake limits
        };

        /// @brief Command data for KinCmdInterrupt
        struct KinCmdInterruptDataT
        {
          ipo::IVAJBrakeLimit m_brakeLim {ipo::IVAJBrakeLimit::BRAKE_WITH_COMMANDED_LIMITS};    ///< type of brake limits
        };

        /// @brief Command data for KinCmdStartAsub
        struct KinCmdStartAsubDataT
        {
          ipo::IVAJBrakeLimit m_brakeLim {ipo::IVAJBrakeLimit::BRAKE_WITH_COMMANDED_LIMITS};    ///< type of brake limits
        };

        /// @brief Command data for KinCmdMoveCircle
        struct KinCmdMoveCircleDataT
        {
          CmdCircleData m_circleData;                 ///< Commanded circle data
          CmdKinPose m_cmdKinPose;                    ///< Commanded target positions
          CmdTargetCOS m_cmdCOS {CmdTargetCOS::PCS};  ///< Coordinate system of commanded target position (m_cmdPos)
          DynamicLimitsT m_cmdDynamicLimits;          ///< Commanded dynamic limits
          bool m_cmdAllowInvMeaning {};               ///< Allows commanding of invalid meanings
        };
        /// @brief Command data for KinCmdMoveEx
        struct KinCmdMoveDataExT
        {
          CmdKinPose m_cmdPos;                        ///< Commanded target positions for all axes
          CmdTargetCOS m_cmdCOS {CmdTargetCOS::PCS};  ///< Coordinate system of commanded target position (m_cmdPos)
          DynamicLimitsT m_cmdDynamicLimits;          ///< Commanded dynamic limits
        };

        /// @brief Command data for KinCmdMoveDirectEx
        struct KinCmdMoveDirectDataExT
        {
          CmdKinPose m_cmdPos;                        ///< Commanded target positions for all axes
          CmdTargetCOS m_cmdCOS {CmdTargetCOS::PCS};  ///< Coordinate system of commanded target position (m_cmdPos)
          DynamicLimitsT m_cmdDynamicLimFactors;      ///< Commanded dynamic limit factors
        };

        /// @brief Command data for KinCmdMoveDirectAsyncEx
        struct KinCmdMoveDirectAsyncDataExT
        {
          CmdKinPose m_cmdPos;                        ///< Commanded target positions for all axes
          CmdTargetCOS m_cmdCOS {CmdTargetCOS::PCS};  ///< Coordinate system of commanded target position (m_cmdPos)
          DynamicLimitsT m_cmdDynamicLimFactors;      ///< Commanded dynamic limit factors
        };


        /// @brief Command data for KinCmdCyclicSetPointData
        struct KinCmdCyclicSetPointPCSDataT
        {
          double m_dTimeSyncIn;   ///< Time interval at the beginning of the CyclicSetPointPCS trajectory.
                                  ///< Synchronisation with the CyclicSetPointPCS trajectory or if blending is activated, blending with the predecessor command.
          double m_dTimeSyncOut;  ///< Optional time interval at the end of the CyclicSetPointPCS trajectory
                                  ///< If an end of the command is detected, this time specifies the length of the braking process
                                  ///< If this time interval is specified as 0, it is calculated internally using the kinematic dynamic limits
                                  ///< If blending is activated, this time is used for the blending to the following command. 
        };

        /// @brief Command data for KinCmdReentryData
        struct KinCmdReentryDataT
        {
          ReEntryApproach m_approachPointSelection;  ///< approach point selection (start, break or end)
          std::uint32_t m_cmdsToPrepare {0};         ///< commands to be prepared
          ReEntryMode m_mode;                        ///< re-entry mode (ASUB, RETRACE, PRERUN, ...)
        };


        /// @brief Command data for KinCmdStartRetrace
        struct KinCmdStartRetraceDataT
        {
          ipo::IVAJBrakeLimit m_brakeLim {ipo::IVAJBrakeLimit::BRAKE_WITH_COMMANDED_LIMITS};    ///< type of brake limits
        };

        /// @brief Command data for KinCmdRetraceMove
        struct KinCmdRetraceMoveDataT
        {
          KinCmdRetraceMoveDir m_cmdDir;              ///< Commanded direction (forward/backward)
          double m_increment{0.0};                    ///< Increment for motion (set to 0.0 for continous motion)
          DynamicLimitsT m_cmdDynamicLimits;          ///< Commanded dynamic limits
        };

        /// @brief Command data for KinCmdRetraceMoveAbort
        struct KinCmdRetraceMoveAbortDataT
        {
          ipo::IVAJBrakeLimit m_brakeLim {ipo::IVAJBrakeLimit::BRAKE_WITH_COMMANDED_LIMITS};    ///< type of brake limits
        };

        /// @brief Command data for KinCmdRetraceControl
        struct KinCmdRetraceControlDataT
        {
          KinCmdRetraceStep m_step {KinCmdRetraceStep::DEACTIVATE_RETRACE};   ///< retrace control step (deactivate, re-entry, continue main)
          ReEntryApproach m_approachPointSelection;                           ///< approach point selection (start, break or end)
          std::uint32_t m_cmdsToPrepare {0};                                  ///< commands to be prepared
        };


        DECLARE_JOB_DATA_TYPE(KinCmdMoveData, KinCmdMoveDataT);                            ///< Command data for KinCmdMoveLin
        DECLARE_JOB_DATA_TYPE(KinCmdMoveDirectData, KinCmdMoveDirectDataT);                ///< Command data for KinCmdMoveDirect
        DECLARE_JOB_DATA_TYPE(KinCmdMoveDirectAsyncData, KinCmdMoveDirectAsyncDataT);      ///< Command data for KinCmdMoveDirectAsync
        DECLARE_JOB_DATA_TYPE(KinCmdJogData, KinCmdJogDataT);                              ///< Command data for KinCmdJog
        DECLARE_JOB_DATA_TYPE(KinCmdContourData, KinCmdContourDataT);                      ///< Command data for KinCmdContour
        DECLARE_JOB_DATA_TYPE(KinCmdAbortData, KinCmdAbortDataT);                          ///< Command data for KinCmdAbort
        DECLARE_JOB_DATA_TYPE(KinCmdInterruptData, KinCmdInterruptDataT);                  ///< Command data for KinCmdInterrupt
        DECLARE_JOB_DATA_TYPE(KinCmdStartAsubData, KinCmdStartAsubDataT);                  ///< Command data for KinCmdStartAsub
        DECLARE_JOB_DATA_TYPE(KinCmdMoveCircleData, KinCmdMoveCircleDataT);                ///< Command data for KinCmdMoveCircle
        DECLARE_JOB_DATA_TYPE(KinCmdMoveDataEx, KinCmdMoveDataExT);                        ///< Command data for KinCmdMoveEx
        DECLARE_JOB_DATA_TYPE(KinCmdMoveDirectDataEx, KinCmdMoveDirectDataExT);            ///< Command data for KinCmdMoveDirectEx
        DECLARE_JOB_DATA_TYPE(KinCmdMoveDirectAsyncDataEx, KinCmdMoveDirectAsyncDataExT);  ///< Command data for KinCmdMoveDirectAsyncEx
        DECLARE_JOB_DATA_TYPE(KinCmdCyclicSetPointPCSData, KinCmdCyclicSetPointPCSDataT);  ///< Command data for KinCmdCyclicSetPointPCSData
        DECLARE_JOB_DATA_TYPE(KinCmdReentryData, KinCmdReentryDataT);                      ///< Command data for KinCmdReentry
        DECLARE_JOB_DATA_TYPE(KinCmdRetraceStartData, KinCmdStartRetraceDataT);            ///< Command data for KinCmdRetraceStart
        DECLARE_JOB_DATA_TYPE(KinCmdRetraceMoveData, KinCmdRetraceMoveDataT);              ///< Command data for KinCmdRetraceMove
        DECLARE_JOB_DATA_TYPE(KinCmdRetraceMoveAbortData, KinCmdRetraceMoveAbortDataT);    ///< Command data for KinCmdRetraceMoveAbort
        DECLARE_JOB_DATA_TYPE(KinCmdRetraceControlData, KinCmdRetraceControlDataT);        ///< Command data for KinCmdRetraceControl

      }
    }
  }
}
