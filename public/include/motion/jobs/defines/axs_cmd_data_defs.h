#pragma once

// ---------------------------------------------------------------------------
//
//! @file       axs_cmd_data_defs.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2018
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and defines the specialized
//! command data types for all axis commands.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/cmd_probe_defs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IObj;
    class IObjKin;
  }
}


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace cmd
    {
      namespace axs
      {
        // ---------------------------------------------------------------------------
        // Declaration of data types
        // ---------------------------------------------------------------------------


        //! Command data for AxsCmdPosition
        struct AxsCmdPosDataT
        {
          double m_cmdPos;                                         //!< Commanded target position
          motion::core::cmd::DynamicLimitsT m_cmdDynamicLimits;    //!< Commanded dynamic limits
          CmdPosAbsDir m_dir {CmdPosAbsDir::SHORTEST_WAY};         //!< Commanded direction
        };

        //! Command data for AxsCmdVelocity
        struct AxsCmdVelDataT
        {
          double m_cmdVel;                                         //!< Commanded target velocity
          bool m_driveVelMode;                                     //!< Use the drive in velocity mode? (or position mode?)
          motion::core::cmd::DynamicLimitsT m_cmdDynamicLimits;    //!< Commanded dynamic limits
        };

        //! Command data for AxsCmdJog
        struct AxsCmdJogDataT
        {
          double m_cmdJogDist;                                     //!< Commanded jog distance
          double m_cmdJogDir;                                      //!< Commanded jog direction (+1.0 := positive, -1.0 := negative)
          motion::core::cmd::DynamicLimitsT m_cmdDynamicLimits;    //!< Commanded dynamic limits
        };

        //! Command data for AxsCmdPower
        struct AxsCmdPowerDataT
        {
          bool   m_powerState;  //!< desired power state of the power command. True means power on.
        };

        //! Command data for AxsCmdGantrySlave
        struct AxsCmdSyncSlaveDataT
        {
          IObj *m_master{};     //!< master object
        };

        /// Command data for AxsCmdSlave
        struct AxsCmdKinSlaveDataT
        {
          IObjKin* m_kinObj {};     //!< related kinematics object
        };

        /// Command data for AxsCmdProbeData
        struct AxsCmdProbeDataT
        {
          char m_triggerSrcName[MAX_OBJ_NAME_LENGTH];             ///< external trigger source name, can be nullptr or empty string to use the axis self probe as trigger source
          motion::core::cmd::probe::ProbeIndex m_probeIndex;      ///< select of probe index
          motion::core::cmd::ProbeDataT m_probeData;              ///< data container for probe parameter
        };

        //! Command data for AxsCmdStop
        struct AxsCmdStopDataT
        {
          bool   m_stopState;                                      //!< stop state of the stop command. True means execute a stop. False = do an unstop
          DynamicBreakLimitsT m_cmdDynamicBreakLimits;                  //!< Commanded dynamic limits
        };

        //! Command data for AxsCmdTorque
        struct AxsCmdTorqueDataT
        {
          double m_cmdTrq;                                         //!< Commanded target torque
          double m_cmdTrqRamp;                                     //!< Commanded torque ramp
          motion::core::cmd::DynamicLimitsT m_cmdDynamicLimits;    //!< Commanded dynamic limits
        };

        DECLARE_JOB_DATA_TYPE(AxsCmdPosData, AxsCmdPosDataT);              //!< Command data for AxsCmdPosition
        DECLARE_JOB_DATA_TYPE(AxsCmdVelData, AxsCmdVelDataT);              //!< Command data for AxsCmdVelocity
        DECLARE_JOB_DATA_TYPE(AxsCmdJogData, AxsCmdJogDataT);              //!< Command data for AxsCmdJog
        DECLARE_JOB_DATA_TYPE(AxsCmdPowerData, AxsCmdPowerDataT);          //!< Command data for AxsCmdPower
        DECLARE_JOB_DATA_TYPE(AxsCmdAddToKinData, MotionObjNameT);         //!< Command data for AxsCmdAddToKin
        DECLARE_JOB_DATA_TYPE(AxsCmdAbortData, DynamicBreakLimitsT);       //!< Command data for AxsCmdAbort
        DECLARE_JOB_DATA_TYPE(AxsCmdAddToGantryData, MotionObjNameT);      //!< Command data for AxsCmdAddToGantry
        DECLARE_JOB_DATA_TYPE(AxsCmdSyncSlaveData, AxsCmdSyncSlaveDataT);  //!< Command data for AxsCmdGantrySlave
        DECLARE_JOB_DATA_TYPE(AxsCmdProbeData, AxsCmdProbeDataT);          //!< Command data for AxsCmdProbeData
        DECLARE_JOB_DATA_TYPE(AxsCmdStopData, AxsCmdStopDataT);            //!< Command data for AxsCmdStopData
        DECLARE_JOB_DATA_TYPE(AxsCmdTorqueData, AxsCmdTorqueDataT);        //!< Command data for AxsCmdTorque
        DECLARE_JOB_DATA_TYPE(AxsCmdKinSlaveData, AxsCmdKinSlaveDataT);    //!< Command data for AxsCmdSlave
      }
    }
  }
}
