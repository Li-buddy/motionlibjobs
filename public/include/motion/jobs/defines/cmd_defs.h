#pragma once

///
/// @brief This header file contains defines relevant for all command types.
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <cstring>
#include "motion/core/defines/obj_defs.h"
#include "motion/common/defines/obj_type_celix.h"
#include "motion/jobs/defines/cmd_defs_celix.h"
#include "motion/jobs/defines/cmd_defs_sdk_full.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace cmd
    {
      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------
      constexpr std::uint64_t NUMBER_OF_CMDS_FOR_BLENDING = 3;                 ///< max. number of commands for blending (aka. max. number of commands that can be active at the same time without the additional commands)

      constexpr std::uint64_t MAX_NUMBER_OF_ADDITIONAL_EXECUTIONS = 5;         ///< the max. number of addition execution slots (for axes as well as for kinematics)
      constexpr std::uint32_t ADD_CMD_SLOT_INTERRUPT_CONTINUE = 0;             ///< AXES + KINEMATICS: additional commands slot id for interrupt and continue
      constexpr std::uint32_t ADD_CMD_SLOT_PROBE1 = 1;                         ///< AXES:              additional commands slot id for probe 1
      constexpr std::uint32_t ADD_CMD_SLOT_START_ASUB = 1;                     ///< KINEMATICS:        additional commands slot id for start ASUB command
      constexpr std::uint32_t ADD_CMD_SLOT_PROBE2 = 2;                         ///< AXES:              additional commands slot id for probe 2
      constexpr std::uint32_t ADD_CMD_SLOT_SDK = 3;                            ///< AXES + KINEMATICS: additional commands slot MExA SDK
      constexpr std::uint32_t ADD_CMD_SLOT_INVALID = static_cast<std::uint32_t>(-1);///< invalid slot id

      constexpr std::uint32_t MAX_NMB_OF_SUPPRESS_CYCLES = 2;                  ///< number of execution cycle to suppress the axis dynamics check (initial value, will be decreased in every execution cycle)
      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      /// @brief create a string from the command state
      /// @param[in]   state   the command state
      /// @return a string from the command state
      inline const char* cmdStateToString(CmdState state)
      {
        switch (state)
        {
          case CmdState::CMD_STATE_CREATED:     return "CREATED";
          case CmdState::CMD_STATE_IN_BUFFER:   return "INBUFFER";
          case CmdState::CMD_STATE_PREPARED:    return "PREPARED";
          case CmdState::CMD_STATE_ACTIVE:      return "ACTIVE";
          case CmdState::CMD_STATE_DONE:        return "DONE";
          case CmdState::CMD_STATE_ABORTED:     return "ABORTED";
          case CmdState::CMD_STATE_OUTDATED:    return "OUTDATED";
        }
        return "";
      }

      //! Command frame flags
      enum class CmdFrameFlags
      {
        WAIT_ACTIVE = 0,  ///< bit field selector for pre wait active state
        END_OF_CONTOUR,   ///< indicate the end of a contour
        POST_WAIT_ACTIVE, ///< bit field selector for post wait active state
        MOTION_CMD,       ///< indicates that this command contains an actual motion (motion distance > 0)
        PREVENT_GARBAGE_COLLECTION, ///< indicates that this command should not be removed from the command buffer by garbage collection
        COUNT             ///< number of flags
      };

      /// @brief Class Enum that represents the generic type of an command option
      enum class CmdOptType
      {
        CMD_OPT_UNDEF = 0,
        CMD_OPT_BLEND,
        CMD_OPT_PCS,
        CMD_OPT_PCS_TOOL,
        CMD_OPT_MCS_BASE,
        CMD_OPT_MCS_ORI,
        CMD_OPT_MCS_ADD,
        CMD_OPT_SAFE_ZONES,
        CMD_OPT_CONT_MOTION,
        CMD_OPT_KIN_AXS_DYN_LIM,
        CMD_OPT_POLY_TRANS,
        CMD_OPT_FEED_GROUP,
        CMD_OPT_ACTIVE_PLANE,
        CMD_OPT_TOOL_LENGTHS,
        CMD_OPT_TOOL_SELECT,
        CMD_OPT_RADIAL_ACC_LIMIT,
        CMD_OPT_RETRACE,
        CMD_OPT_RETRACE_GENERATED,
      };

      /// @brief Get the reference type as string
      /// @param[in]    type    the referenced type
      /// @return               the referenced type as string
      inline const char* cmdRefTypeToString(ReferenceType type)
      {
        switch (type)
        {
          case ReferenceType::STOPPED_POS:     return "STOPPED_POS";
          case ReferenceType::MARKER_POS:      return "MARKER_POS";
          case ReferenceType::TYPE_UNDEF:      return "TYPE_UNDEF";

        }
        return "";
      }

      /// @brief Get the reference switch selection as string
      /// @param[in]    type    the reference switch selection type
      /// @return               the reference switch selection as string
      inline const char* cmdRefSwitchSelectionToString(ReferenceSwitchSel type)
      {
        switch (type)
        {
          case ReferenceSwitchSel::MASTER_SWITCH:     return "MASTER_SWITCH";
          case ReferenceSwitchSel::SELF_SWITCH:       return "SELF_SWITCH";
          case ReferenceSwitchSel::TYPE_UNDEF:        return "TYPE_UNDEF";
        }
        return "";
      }

      /// @brief Get the (generic) command option type as string
      /// @param[in]    type    the command option type
      /// @return               the command option type as string
      inline const char* cmdOptTypeTostring(CmdOptType type)
      {
        switch (type)
        {
          case CmdOptType::CMD_OPT_BLEND:             return "Blend";
          case CmdOptType::CMD_OPT_PCS:               return "PCS";
          case CmdOptType::CMD_OPT_PCS_TOOL:          return "PCSTool";
          case CmdOptType::CMD_OPT_MCS_BASE:          return "MCSBase";
          case CmdOptType::CMD_OPT_MCS_ORI:           return "MCSOri";
          case CmdOptType::CMD_OPT_MCS_ADD:           return "MCSAdd";
          case CmdOptType::CMD_OPT_SAFE_ZONES:        return "SafeZones";
          case CmdOptType::CMD_OPT_CONT_MOTION:       return "ContMotion";
          case CmdOptType::CMD_OPT_KIN_AXS_DYN_LIM:   return "KinAxsDynLim";
          case CmdOptType::CMD_OPT_POLY_TRANS:        return "PolyTrans";
          case CmdOptType::CMD_OPT_FEED_GROUP:        return "FeedGroup";
          case CmdOptType::CMD_OPT_ACTIVE_PLANE:      return "ActivePlane";
          case CmdOptType::CMD_OPT_TOOL_LENGTHS:      return "ToolLengths";
          case CmdOptType::CMD_OPT_TOOL_SELECT:       return "ToolSelect";
          case CmdOptType::CMD_OPT_RADIAL_ACC_LIMIT:  return "RadialAccLimit";
          case CmdOptType::CMD_OPT_RETRACE:           return "Retrace";
          case CmdOptType::CMD_OPT_RETRACE_GENERATED: return "RetraceGenerated";
          case CmdOptType::CMD_OPT_UNDEF:             return "undef";
        }
        return "";
      }

      /// @brief Get the permanent type of a command option as string
      /// @param[in]    type    the permanent type of a command option
      /// @return               the permanent type of a command option as string
      inline const char* cmdOptPermTypeToString(CmdOptPermType type)
      {
        switch (type)
        {
          case CmdOptPermType::ONCE:              return "Once";
          case CmdOptPermType::PERMANENT_ON:      return "PermOn";
          case CmdOptPermType::PERMANENT_OFF:     return "PermOff";
        }
        return "";
      }

      /// @brief Get the permanent type of a command option from a string
      /// @param[in]    cmdOptPermTypeStr   the permanent type of a command option as string
      /// @return                           the permanent type of a command option
      inline CmdOptPermType stringToCmdOptPermType(const char* cmdOptPermTypeStr)
      {
        if ((cmdOptPermTypeStr[0] == '\0') || (!strcmp(cmdOptPermTypeStr, "Once")))
        {
          return CmdOptPermType::ONCE;
        }

        if (!strcmp(cmdOptPermTypeStr, "PermOn"))
        {
          return CmdOptPermType::PERMANENT_ON;
        }

        return CmdOptPermType::PERMANENT_OFF;
      }

      /// @brief Get the jog direction from a string
      /// @param[in]    directionStr  direction of the axis as string
      /// @return                     the direction
      inline CmdJogDir stringToDirection(const char* directionStr)
      {
        if ((directionStr[0] == '\0') || (directionStr[1] != '\0'))
        {
          return CmdJogDir::DIR_NOT_DEFINED;
        }
        switch (directionStr[0])
        {
          case '+': return CmdJogDir::POSITIVE;
          case '-': return CmdJogDir::NEGATIVE;
          default:  return CmdJogDir::DIR_NOT_DEFINED;
        }
      }

      /// @brief Get the direction as string
      /// @param[in]    direction     direction of the axis
      /// @return                     the direction as string (+/-)
      inline const char* directionToString(CmdJogDir direction)
      {
        switch (direction)
        {
          case CmdJogDir::NEGATIVE: return "-";
          case CmdJogDir::POSITIVE: return "+";
          default: return "";
        }
      }

      /// @brief Get the homing direction from a string
      /// @param[in]    directionStr  homing direction of the axis as string
      /// @return                     the homing direction
      inline CmdHomingDir stringToHomingDirection(const char* directionStr)
      {
        if ((directionStr[0] == '\0') || (directionStr[1] != '\0'))
        {
          return CmdHomingDir::DIR_NOT_DEFINED;
        }
        switch (directionStr[0])
        {
          case '+': return CmdHomingDir::POSITIVE;
          case '-': return CmdHomingDir::NEGATIVE;
          default:  return CmdHomingDir::DIR_NOT_DEFINED;
        }
      }

      /// @brief Get the homing direction as string
      /// @param[in]    direction     homing direction of the axis
      /// @return                     the homing direction as string (+/-)
      inline const char* homingDirectionToString(CmdHomingDir direction)
      {
        switch (direction)
        {
          case CmdHomingDir::NEGATIVE: return "-";
          case CmdHomingDir::POSITIVE: return "+";
          default: return "";
        }
      }

      /// @brief Get the set new position method as string
      /// @param[in]    type    set new position method type
      /// @return               the set new position method as string
      inline const char* setNewPosMethodToString(SetNewPosMethod type)
      {
        switch (type)
        {
          case SetNewPosMethod::SET_POS_DEVICE:     return "SetNewPositionToDevice";
          case SetNewPosMethod::SET_POS_PROFILE:    return "SetNewPositionToProfile";
          case SetNewPosMethod::SET_NONE:           return "NoAction";
          case SetNewPosMethod::UNDEF_METHOD:       return "UndefinedSetNewPositionMethod";
        }
        return "";
      }

      /// @brief Get the homing behavior as string
      /// @param[in]    type    type of homing behavior
      /// @return               homing behavior as string
      inline const char* homingBehaviorToString(HomingBehavior type)
      {
        switch (type)
        {
          case HomingBehavior::CURRENT_POSITION:       return "CurrentPosition";
          case HomingBehavior::HOME_SWITCH:            return "HomeSwitch";
        }
        return "";
      }




      namespace axs
      {
        //! Helper to iterate over all non buffered axis commands
        const AxsCmdType NON_BUFFERED_CMDS[] =
        {
          AxsCmdType::AXS_CMD_POS_ABS,
          AxsCmdType::AXS_CMD_POS_ADD,
          AxsCmdType::AXS_CMD_POS_REL,
          AxsCmdType::AXS_CMD_POWER,
          AxsCmdType::AXS_CMD_RESET,
          AxsCmdType::AXS_CMD_ADDTOKIN,
          AxsCmdType::AXS_CMD_REMOVEFROMKIN,
          AxsCmdType::AXS_CMD_ADDTOGANTRY,
          AxsCmdType::AXS_CMD_REMOVEFROMGANTRY,
          AxsCmdType::AXS_CMD_ABORT,
          AxsCmdType::AXS_CMD_ESTOP,
          AxsCmdType::AXS_CMD_JOG_ABS,
          AxsCmdType::AXS_CMD_JOG_REL,
          AxsCmdType::AXS_CMD_VELOCITY,
          AxsCmdType::AXS_CMD_SLAVE,
          AxsCmdType::AXS_CMD_GANTRYSLAVE,
          AxsCmdType::AXS_CMD_STOP,
          AxsCmdType::AXS_CMD_TORQUE
        };

        /// @brief Get the axis command type as string
        /// @param[in]    type    the axis command type
        /// @return               the axis command type as string
        inline const char* axsCmdTypeTostring(AxsCmdType type)
        {
          switch (type)
          {
            case AxsCmdType::AXS_CMD_POS_ABS:       return "PosAbs";
            case AxsCmdType::AXS_CMD_POS_ADD:       return "PosAdd";
            case AxsCmdType::AXS_CMD_POS_REL:       return "PosRel";
            case AxsCmdType::AXS_CMD_POWER:         return "Power";
            case AxsCmdType::AXS_CMD_RESET:         return "Reset";
            case AxsCmdType::AXS_CMD_ADDTOKIN:      return "AddToKin";
            case AxsCmdType::AXS_CMD_REMOVEFROMKIN: return "RemoveFromKin";
            case AxsCmdType::AXS_CMD_ADDTOGANTRY:      return "AddToGantry";
            case AxsCmdType::AXS_CMD_REMOVEFROMGANTRY: return "RemoveFromGantry";
            case AxsCmdType::AXS_CMD_ABORT:         return "Abort";
            case AxsCmdType::AXS_CMD_ESTOP:         return "EStop";
            case AxsCmdType::AXS_CMD_JOG_ABS:       return "JogAbs";
            case AxsCmdType::AXS_CMD_JOG_REL:       return "JogRel";
            case AxsCmdType::AXS_CMD_VELOCITY:      return "Velocity";
            case AxsCmdType::AXS_CMD_PROBE:         return "Probe";
            case AxsCmdType::AXS_CMD_PROBEABORT:    return "ProbeAbort";
            case AxsCmdType::AXS_CMD_STANDSTILL:    return "StandStill";
            case AxsCmdType::AXS_CMD_SLAVE:         return "Slave";
            case AxsCmdType::AXS_CMD_GANTRYSLAVE:   return "GantrySlave";
            case AxsCmdType::AXS_CMD_SYNCSLAVE:     return "SyncSlave";
            case AxsCmdType::AXS_CMD_DUMMY:         return "Dummy";
            case AxsCmdType::AXS_CMD_INTERRUPT:     return "Interrupt";
            case AxsCmdType::AXS_CMD_CONTINUE:      return "Continue";
            case AxsCmdType::AXS_CMD_GENERIC_PROXY: return "AxsCmdGenericProxy";
            case AxsCmdType::AXS_CMD_HOMING:        return "Homing";
            case AxsCmdType::AXS_CMD_STOP:          return "Stop";
            case AxsCmdType::AXS_CMD_TORQUE:        return "Torque";
            case AxsCmdType::AXS_CMD_WAIT_EXEC:     return "WaitExec";
            case AxsCmdType::AXS_CMD_RESERVED_3:
            case AxsCmdType::AXS_CMD_RESERVED_4:
            case AxsCmdType::AXS_CMD_RESERVED_5:
            case AxsCmdType::AXS_CMD_RESERVED_6:
            case AxsCmdType::AXS_CMD_RESERVED_7:
            case AxsCmdType::AXS_CMD_RESERVED_8:
            case AxsCmdType::AXS_CMD_RESERVED_9:
            case AxsCmdType::AXS_CMD_RESERVED_10:
            case AxsCmdType::AXS_CMD_UNDEF:
            case AxsCmdType::MAX_VAL:
              return "undef";
          }
          return "";
        }
      }

      namespace kin
      {
        /// @brief Class Enum that represents the type of an kinematic command option
        ///        Only for mapping of generic command options!
        enum class KinCmdOptType
        {
          KIN_CMD_OPT_UNDEF               = static_cast<int>(CmdOptType::CMD_OPT_UNDEF),            /// undefined command option type
          KIN_CMD_OPT_BLEND               = static_cast<int>(CmdOptType::CMD_OPT_BLEND),            /// blending option
          KIN_CMD_OPT_PCS                 = static_cast<int>(CmdOptType::CMD_OPT_PCS),              /// product coordinate system option
          KIN_CMD_OPT_PCS_TOOL            = static_cast<int>(CmdOptType::CMD_OPT_PCS_TOOL),         /// product coordinate system tool option
          KIN_CMD_OPT_MCS_BASE            = static_cast<int>(CmdOptType::CMD_OPT_MCS_BASE),         /// machine coordinate system option for point of work base
          KIN_CMD_OPT_MCS_ORI             = static_cast<int>(CmdOptType::CMD_OPT_MCS_ORI),          /// machine coordinate system option for point of work ori
          KIN_CMD_OPT_MCS_ADD             = static_cast<int>(CmdOptType::CMD_OPT_MCS_ADD),          /// machine coordinate system option for point of work additional
          KIN_CMD_OPT_SAFE_ZONES          = static_cast<int>(CmdOptType::CMD_OPT_SAFE_ZONES),       /// safe zones and work areas option
          KIN_CMD_OPT_CONT_MOTION         = static_cast<int>(CmdOptType::CMD_OPT_CONT_MOTION),      /// continuous motion option
          KIN_CMD_OPT_KIN_AXS_DYN_LIM     = static_cast<int>(CmdOptType::CMD_OPT_KIN_AXS_DYN_LIM),  /// reducing dynamic limits of kinematics axes option
          KIN_CMD_OPT_POLY_TRANS          = static_cast<int>(CmdOptType::CMD_OPT_POLY_TRANS),       /// transition with polynomial
          KIN_CMD_OPT_FEED_GROUP          = static_cast<int>(CmdOptType::CMD_OPT_FEED_GROUP),       /// feedGroup command option
          KIN_CMD_OPT_ACTIVE_PLANE        = static_cast<int>(CmdOptType::CMD_OPT_ACTIVE_PLANE),     /// active plane command option
          KIN_CMD_OPT_TOOL_LENGTHS        = static_cast<int>(CmdOptType::CMD_OPT_TOOL_LENGTHS),     /// tool lengths command option
          KIN_CMD_OPT_TOOL_SELECT         = static_cast<int>(CmdOptType::CMD_OPT_TOOL_SELECT),      /// tool select command option0
          KIN_CMD_OPT_RADIAL_ACC_LIMIT    = static_cast<int>(CmdOptType::CMD_OPT_RADIAL_ACC_LIMIT), /// radial acceleration limit command option
          KIN_CMD_OPT_RETRACE             = static_cast<int>(CmdOptType::CMD_OPT_RETRACE),          /// retrace (logging points during normal preparation)
          KIN_CMD_OPT_RETRACE_GENERATED   = static_cast<int>(CmdOptType::CMD_OPT_RETRACE_GENERATED),/// retrace generated (added to the generated commands to provide info to the retrace functions)

          MAX_VAL                          ///< Helper for loop iterators (add new values above!)
        };

        /// @brief Structure with counters of changes of the coordinate systems
        /// Keep it as simple structure, to keep the overhead of creating copies low. The structure is always accessed as a whole (as const ref).
        struct COSChangeCounter
        {
          std::uint64_t m_cosVersion {};         ///< counter for any change of any coordinate system
          std::uint64_t m_pcsVersion {};         ///< counter for any change of the PCS
          std::uint64_t m_mcsVersion {};         ///< counter for any change of the MCS
          std::uint64_t m_toolVersion {};        ///< counter for any change of the active tool or tool length
          std::uint64_t m_planeVersion {};       ///< counter for any change of the active plane
        };

        /// @brief Get the kinematics command type as string
        /// @param[in]    type    the kinematics command type
        /// @return               the kinematics command type as string
        inline const char* kinCmdTypeTostring(KinCmdType type)
        {
          switch (type)
          {
            case KinCmdType::KIN_CMD_DUMMY:                 return "Dummy";
            case KinCmdType::KIN_CMD_MOVE_ABS:              return "MoveAbs";
            case KinCmdType::KIN_CMD_MOVE_REL:              return "MoveRel";
            case KinCmdType::KIN_CMD_GROUP_ENA:             return "GroupEna";
            case KinCmdType::KIN_CMD_GROUP_DIS:             return "GroupDis";
            case KinCmdType::KIN_CMD_RESET:                 return "Reset";
            case KinCmdType::KIN_CMD_ABORT:                 return "Abort";
            case KinCmdType::KIN_CMD_JOG_ABS:               return "JogAbs";
            case KinCmdType::KIN_CMD_JOG_REL:               return "JogRel";
            case KinCmdType::KIN_CMD_INTERRUPT:             return "Interrupt";
            case KinCmdType::KIN_CMD_CONTINUE:              return "Continue";
            case KinCmdType::KIN_CMD_MOVE_DIRECT_ABS:       return "MoveDirectAbs";
            case KinCmdType::KIN_CMD_MOVE_DIRECT_REL:       return "MoveDirectRel";
            case KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_ABS: return "MoveDirectAsyncAbs";
            case KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_REL: return "MoveDirectAsyncRel";
            case KinCmdType::KIN_CMD_GENERIC_PROXY:         return "KinCmdGenericProxy";
            case KinCmdType::KIN_CMD_INSERT_POLY:           return "KinCmdInsertPoly";
            case KinCmdType::KIN_CMD_STANDBY:               return "KinCmdStandby";
            case KinCmdType::KIN_CMD_CONTOUR:               return "KinCmdContour";
            case KinCmdType::KIN_CMD_CIR_3D:                return "KinCmdCircle3D";
            case KinCmdType::KIN_CMD_CIR_2D_CW:             return "KinCmdCircle2D_CW";
            case KinCmdType::KIN_CMD_CIR_2D_CCW:            return "KinCmdCircle2D_CCW";
            case KinCmdType::KIN_CMD_MOVE_EX:               return "KinCmdMoveEx";
            case KinCmdType::KIN_CMD_MOVE_DIRECT_EX:        return "KinCmdMoveDirectEx";
            case KinCmdType::KIN_CMD_MOVE_DIRECT_ASYNC_EX:  return "KinCmdMoveDirectAsyncEx";
            case KinCmdType::KIN_CMD_MOVE_JUMP:             return "KinCmdMoveJump";
            case KinCmdType::KIN_CMD_PATH_SMOOTH:           return "KinCmdPathSmooth";
            case KinCmdType::KIN_CMD_WAIT_EXEC:             return "KinCmdWaitExec";
            case KinCmdType::KIN_CMD_CYCLIC_SET_POINT_PCS:  return "KinCmdCyclicSetPointPCS";
            case KinCmdType::KIN_CMD_MOVE_HALF_JUMP:        return "KinCmdMoveHalfJump";
            case KinCmdType::KIN_CMD_START_ASUB:            return "KinCmdStartASUB";
            case KinCmdType::KIN_CMD_REENTRY:               return "KinCmdReEntry";
            case KinCmdType::KIN_CMD_RETRACE_START:         return "KinCmdRetraceStart";
            case KinCmdType::KIN_CMD_RETRACE_MOVE:          return "KinCmdRetraceMove";
            case KinCmdType::KIN_CMD_RETRACE_MOVE_ABORT:    return "KinCmdRetraceMoveAbort";
            case KinCmdType::KIN_CMD_RETRACE_CONTROL:       return "KinCmdRetraceControl";


            case KinCmdType::KIN_CMD_UNDEF:
            case KinCmdType::MAX_VAL:
              return "undef";
          }
          return "";
        }

        /// @brief  Get the kinematics command option type as string.
        ///
        /// @param[in]  type    The kinematics command option type.
        /// @return             The kinematics command option type as string
        inline const char* kinCmdOptTypeTostring(KinCmdOptType type)
        {
          switch (type)
          {
            case KinCmdOptType::KIN_CMD_OPT_BLEND: return "Blend";
            case KinCmdOptType::KIN_CMD_OPT_PCS:   return "PCS";
            case KinCmdOptType::KIN_CMD_OPT_PCS_TOOL:   return "PCSTool";
            case KinCmdOptType::KIN_CMD_OPT_MCS_BASE:   return "MCSBase";
            case KinCmdOptType::KIN_CMD_OPT_MCS_ORI:   return "MCSOri";
            case KinCmdOptType::KIN_CMD_OPT_MCS_ADD:   return "MCSAdd";
            case KinCmdOptType::KIN_CMD_OPT_SAFE_ZONES:   return "SafeZones";
            case KinCmdOptType::KIN_CMD_OPT_CONT_MOTION:  return "ContMotion";
            case KinCmdOptType::KIN_CMD_OPT_KIN_AXS_DYN_LIM:  return "KinAxsDynLim";
            case KinCmdOptType::KIN_CMD_OPT_POLY_TRANS:   return "PolyTrans";
            case KinCmdOptType::KIN_CMD_OPT_FEED_GROUP:   return "FeedGroup";
            case KinCmdOptType::KIN_CMD_OPT_ACTIVE_PLANE: return "ActivePlane";
            case KinCmdOptType::KIN_CMD_OPT_TOOL_LENGTHS: return "ToolLengths";
            case KinCmdOptType::KIN_CMD_OPT_TOOL_SELECT: return "ToolSelect";
            case KinCmdOptType::KIN_CMD_OPT_RADIAL_ACC_LIMIT: return "RadialAccLimit";
            case KinCmdOptType::KIN_CMD_OPT_RETRACE: return "Retrace";
            case KinCmdOptType::KIN_CMD_OPT_RETRACE_GENERATED: return "RetraceGenerated";

            case KinCmdOptType::KIN_CMD_OPT_UNDEF:
            case KinCmdOptType::MAX_VAL:
              return "undef";
          }
          return "";
        }

        /// @brief Get the target coordinate system of a command or command option as string
        /// @param[in]    targetCOS    the target coordinate system of a command or command option
        /// @return       the target coordinate system of a command or command option as string
        inline const char* cmdTargetCOStoString(CmdTargetCOS targetCOS)
        {
          switch (targetCOS)
          {
            case CmdTargetCOS::UNDEF:   return "UNDEF";
            case CmdTargetCOS::PCS:     return "PCS";
            case CmdTargetCOS::WCS:     return "WCS";
            case CmdTargetCOS::MCS:     return "MCS";
            case CmdTargetCOS::ACS:     return "ACS";
            case CmdTargetCOS::CCS:     return "CCS";
            case CmdTargetCOS::TCS:     return "TCS";
            case CmdTargetCOS::MCS_TCP: return "MCS_TCP";

          }
          return "UNDEF";
        }

        /// @brief Get the target coordinate system of a command or command option as string with lower case letters
        /// @param[in]    targetCOS    the target coordinate system of a command or command option
        /// @return       the target coordinate system of a command or command option as string with lower case letters
        inline const char* cmdCOStoLowerString(CmdTargetCOS targetCOS)
        {
          switch (targetCOS)
          {
            case CmdTargetCOS::UNDEF:   return "Unknown coordinate system";
            case CmdTargetCOS::PCS:     return "pcs";
            case CmdTargetCOS::WCS:     return "wcs";
            case CmdTargetCOS::MCS:     return "mcs";
            case CmdTargetCOS::ACS:     return "acs";
            case CmdTargetCOS::CCS:     return "ccs";
            case CmdTargetCOS::TCS:     return "tcs";
            case CmdTargetCOS::MCS_TCP: return "mcs_tcp";


          }
          return "Unknown coordinate system";
        }

        /// @brief Get the target coordinate system of a command or command option from a string (default is PCS)
        /// @param[in]    targetCOSStr   the target coordinate system of a command or command option as string
        /// @return                      the target coordinate system of a command or command option
        inline CmdTargetCOS stringToCmdTargetCOS(const char* targetCOSStr)
        {
          if (!strcmp(targetCOSStr, "ACS"))
          {
            return CmdTargetCOS::ACS;
          }
          if (!strcmp(targetCOSStr, "MCS"))
          {
            return CmdTargetCOS::MCS;
          }
          if (!strcmp(targetCOSStr, "WCS"))
          {
            return CmdTargetCOS::WCS;
          }
          if (!strcmp(targetCOSStr, "PCS"))
          {
            return CmdTargetCOS::PCS;
          }
          if (!strcmp(targetCOSStr, "CCS"))
          {
            return CmdTargetCOS::CCS;
          }
          if (!strcmp(targetCOSStr, "TCS"))
          {
            return CmdTargetCOS::TCS;
          }

          return CmdTargetCOS::UNDEF;
        }

        /// @brief Selector of command flags for a kinematics command
        enum class CmdFlag
        {
          EXECUTE_AFTER_DONE = 0,  ///< flag that selects, if the commands execution should be called after the command state was set to DONE; (implemented in cmd::CmdHelper::executeKinMotionCmd())
          SUSPENDED = 1,           ///< flag that selects if the command is suspended (influences e.g. JobObjIVAJ)
          ZERO_WAY = 2,            ///< flag that selects if the command has zero way
          MOVEMENT_CMD = 3,            ///< flag that selects if the command is a movement command (has JobObjIVAJ)
          IPO_IN_ACS = 4,          ///< flag that selects if the command is interpolated in ACS (has JobObjGeoBaseACS, e.g. MoveDirect); otherwise it is interpolated in PCS
        };
        constexpr std::size_t NUMBER_OF_CMD_FLAGS = static_cast<std::size_t>(CmdFlag::IPO_IN_ACS) + 1;  ///< number of command flags

      } // namespace kin

      /// @brief enum to differ between single or group parametrization of geometry (pos, ori, add)  e.g. at geometry handler
      enum class GroupParamGeometry
      {
        SINGLE_PARAMETRIZATION = 0,   ///< single parametrization each geometry part (pos, ori, add) has its own parameter
        GROUP_PARAMETRIZATION         ///< group parametrization each geometry part (pos, ori, add) has the same parameter
      };

      /// @brief Construct a CmdTypeID from a AxsCmdType enumeration value.
      /// @param[in] axsCmdType  The axis command.
      /// @return                command type ID, used to define command types and command option types.
      inline CmdTypeID buildCmdType(axs::AxsCmdType axsCmdType)
      {
        return CmdTypeID {ObjectType::AXIS, axsCmdTypeTostring(axsCmdType)};
      }

      /// @brief Construct a CmdTypeID from a KinCmdType enumeration value.
      /// @param[in] kinCmdType  The kinematic command.
      /// @return                command type ID, used to define command types and command option types.
      inline CmdTypeID buildCmdType(kin::KinCmdType kinCmdType)
      {
        return CmdTypeID {ObjectType::KINEMATIC, kinCmdTypeTostring(kinCmdType)};
      }

      /// @brief Construct a CmdTypeID from a KinCmdOptType enumeration value.
      /// @param[in] kinCmdOptType  The kinematic command option.
      /// @return                command type ID, used to define command types and command option types.
      inline CmdTypeID buildCmdType(kin::KinCmdOptType kinCmdOptType)
      {
        return CmdTypeID {ObjectType::KINEMATIC, kinCmdOptTypeTostring(kinCmdOptType)};
      }

      /// @brief Converts an approach point selection to string
      /// @param[in]  approachPointSelection    approach point selection to be converted to a string
      /// @return String representation of the given approach point selection
      inline const char* reEntryApproachToString(ReEntryApproach approachPointSelection)
      {
        switch (approachPointSelection)
        {
          case ReEntryApproach::USE_CONFIGURATION_VALUE: return "USE_CONFIGURATION_VALUE";
          case ReEntryApproach::START_POINT:             return "START_POINT";
          case ReEntryApproach::INTERRUPTED_POINT:       return "INTERRUPTED_POINT";
          case ReEntryApproach::END_POINT:               return "END_POINT";
          default:
            break;
        }
        return "UNDEF";
      }

      /// @brief create a string from the retrace move direction
      /// @param[in]   dir   the retrace move direction
      /// @return a string from the retrace move direction
      inline const char* retraceMoveDirToString(KinCmdRetraceMoveDir dir)
      {
        switch (dir)
        {
          case KinCmdRetraceMoveDir::FORWARD:     return "FORWARD";
          case KinCmdRetraceMoveDir::BACKWARD:    return "BACKWARD";
        }
        return "";
      }
      
      /// @brief create a string from the retrace step
      /// @param[in]   step   the retrace step
      /// @return a string from the retrace step
      inline const char* retraceStepToString(KinCmdRetraceStep step)
      {
        switch (step)
        {
          case KinCmdRetraceStep::DEACTIVATE_RETRACE:     return "DEACTIVATE_RETRACE";
          case KinCmdRetraceStep::DO_REENTRY:             return "DO_REENTRY";
          case KinCmdRetraceStep::CONTINUE_MAIN:          return "CONTINUE_MAIN";
        }
        return "";
      }

      /// @brief Modes for re-entry command (depending on the context in which the re-entry command is used)
      enum class ReEntryMode
      {
        ASUB = 0,        ///< (DEFAULT) re-entry command is used in the context of an ASUB command
        RETRACE,         ///< re-entry command is used in the context of retrace mode (re-entry after retrace)
        PRERUN           ///< re-entry command is used in the context of prerun mode (re-entry after prerun)
      };

      /// @brief create a string from the re-entry mode
      /// @param[in]   mode   the re-entry mode
      /// @return a string from the re-entry mode
      inline const char* reentryModeToString(ReEntryMode step)
      {
        switch (step)
        {
          case ReEntryMode::ASUB:     return "ASUB";
          case ReEntryMode::RETRACE:  return "RETRACE";
          case ReEntryMode::PRERUN:   return "PRERUN";
        }
        return "";
      }

    }
  }
}
