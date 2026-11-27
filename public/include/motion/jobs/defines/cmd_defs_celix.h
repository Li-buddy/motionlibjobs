#pragma once
/// @file
///
/// @brief Declaration of command related definitions for celix interface
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include <cstdint>

namespace motion
{
namespace core
{
namespace cmd
{
/// @brief State of a command
enum class CmdState
{
  CMD_STATE_CREATED = 0,   ///< command is created
  CMD_STATE_IN_BUFFER,     ///< command is in the command-buffer
  CMD_STATE_PREPARED,      ///< command is prepared
  CMD_STATE_ACTIVE,        ///< command is currently active
  CMD_STATE_DONE,          ///< command is done
  CMD_STATE_ABORTED,       ///< command is aborted
  CMD_STATE_OUTDATED,      ///< there is no information about this command in the system anymore
};

/// @brief Class Enum that represents the direction of an jog command
enum class CmdJogDir
{
  POSITIVE,
  NEGATIVE,
  DIR_NOT_DEFINED
};

/// @brief Class Enum that represents the direction of an PosAbs command
enum class CmdPosAbsDir
{
  SHORTEST_WAY,
  POSITIVE,
  NEGATIVE,
  CURRENT
};

/// @brief Class Enum that represents the direction of Homing
enum class CmdHomingDir
{
  POSITIVE,       ///< homing with positive direction from stat position
  NEGATIVE,       ///< homing with negative direction from stat position
  DIR_NOT_DEFINED ///< undefined direction
};

/// @brief Class Enum that set type of point as the new reference position for Homing command
enum class ReferenceType
{
  TYPE_UNDEF = -1,  ///< reference type undefined
  STOPPED_POS,      ///< set stop point as new reference position
  MARKER_POS        ///< set reference switch point as new reference position
};

/// @brief Class Enum that select which reference switch to homing
enum class ReferenceSwitchSel
{
  TYPE_UNDEF = -1,  ///< reference switch selection undefined
  MASTER_SWITCH,    ///< select the master reference switch for homing
  SELF_SWITCH       ///< select the self reference switch for homing
};

/// @brief Class enumeration that indicates to use which method to set the new position for homing.
enum class SetNewPosMethod
{
  UNDEF_METHOD = -1,  ///< undefined set position method
  SET_POS_DEVICE,     ///< set new position to device
  SET_POS_PROFILE,    ///< set new position to profile
  SET_NONE,           ///< do not set new position, axes are only moved to reference mark,
                      ///< user needs to set new position via his own method.
};

/// @brief Class enumeration that indicates the homing behavior, this is different as SetNewPosMethod, SetNewPosMethod
///        means set the position into which device(control, drive or none), this enumeration means the reference
///        behavior e.g. set the reference position to current position, set the reference position at home switch etc..
enum class HomingBehavior : std::uint8_t
{
  CURRENT_POSITION,     ///< homing without any movement, set new ref at current position
  HOME_SWITCH,          ///< homing on home switch
};

/// @brief Class Enum that represents the permanent type of an command option
enum class CmdOptPermType
{
  ONCE = 0,           ///< do this command option only once
  PERMANENT_ON,       ///< do this command option from now on (permanent)
  PERMANENT_OFF       ///< shut off this permanent command option
};

namespace axs
{
/// @brief Class Enum that represents the type of an axis motion command
enum class AxsCmdType
{
  // IMPORTANT NOTE: When you edit this enum, also adapt the corresponding
  //                 map in command factory test (see doInit() in
  //                 motion.lib.commands/private/src/test/unittest/cmd/axs/test_cmd_axs_factory.cpp) +
  //                 the NON_BUFFERED_CMDS array below if necessary!

  AXS_CMD_UNDEF = 0,              ///< undefined command type
  AXS_CMD_POS_ABS,                ///< absolute position command
  AXS_CMD_POS_ADD,                ///< additive position command
  AXS_CMD_POS_REL,                ///< relative position command
  AXS_CMD_POWER,                  ///< power command
  AXS_CMD_RESET,                  ///< reset command
  AXS_CMD_ADDTOKIN,               ///< add to kinematics command
  AXS_CMD_REMOVEFROMKIN,          ///< remove from kinematics command
  AXS_CMD_ADDTOGANTRY,            ///< add to gantry command
  AXS_CMD_REMOVEFROMGANTRY,       ///< remove from gantry command
  AXS_CMD_ABORT,                  ///< abort command
  AXS_CMD_JOG_ABS,                ///< continuous axis jog
  AXS_CMD_JOG_REL,                ///< incremental axis jog
  AXS_CMD_INTERRUPT,              ///< interrupt movement
  AXS_CMD_CONTINUE,               ///< continue movement
  AXS_CMD_VELOCITY,               ///< velocity command
  AXS_CMD_PROBE,                  ///< probe command
  AXS_CMD_PROBEABORT,             ///< abort probe command
  AXS_CMD_HOMING,                 ///< homing related axis command
  AXS_CMD_STOP,                   ///< Command to enter the PLC Open state STOPPING and STOPPED and back to STANDSTILL
  AXS_CMD_TORQUE,                 ///< torque command
  AXS_CMD_WAIT_EXEC,              ///< wait in execution command
  AXS_CMD_RESERVED_3,             ///< reserved command if you have a new command add it here -> prohibits incompatible changes
  AXS_CMD_RESERVED_4,             ///< reserved command for additional commands
  AXS_CMD_RESERVED_5,             ///< reserved command for additional commands
  AXS_CMD_RESERVED_6,             ///< reserved command for additional commands
  AXS_CMD_RESERVED_7,             ///< reserved command for additional commands
  AXS_CMD_RESERVED_8,             ///< reserved command for additional commands
  AXS_CMD_RESERVED_9,             ///< reserved command for additional commands
  AXS_CMD_RESERVED_10,             ///< reserved command for additional commands

  // Internal Commands (should be placed at the end of the enum)
  AXS_CMD_DUMMY,                  ///< dummy command when no other command is active
  AXS_CMD_ESTOP,                  ///< emergency stop command
  AXS_CMD_SLAVE,                  ///< slave command for axes of a kinematic
  AXS_CMD_GANTRYSLAVE,            ///< slave command for gantry motion objects
  AXS_CMD_SYNCSLAVE,              ///< slave command for synchronized motion
  AXS_CMD_GENERIC_PROXY,          ///< proxy command to support generic extension commands
  AXS_CMD_STANDSTILL,             ///< axis standstill related command
  MAX_VAL                         ///< Helper for loop iterators (add new values above!)
};
}  // namespace axs

namespace kin
{
/// @brief Class Enum that represents the type of an kinematic motion command
enum class KinCmdType
{
  // IMPORTANT NOTE: When you edit this enum, also adapt the corresponding
  //                 map in command factory test (see doInit() in test)!

  KIN_CMD_UNDEF = 0,               ///< undefined command type
  KIN_CMD_DUMMY,                   ///< dummy command when no other command is active
  KIN_CMD_MOVE_ABS,                ///< absolute move linear command
  KIN_CMD_MOVE_REL,                ///< relative move linear command
  KIN_CMD_GROUP_ENA,               ///< enable group command
  KIN_CMD_GROUP_DIS,               ///< disable group command
  KIN_CMD_RESET,                   ///< reset command
  KIN_CMD_ABORT,                   ///< abort command
  KIN_CMD_JOG_ABS,                 ///< jog abs command
  KIN_CMD_JOG_REL,                 ///< jog rel command
  KIN_CMD_INTERRUPT,               ///< interrupt movement
  KIN_CMD_CONTINUE,                ///< continue movement
  KIN_CMD_MOVE_DIRECT_ABS,         ///< absolute p2p sync command
  KIN_CMD_MOVE_DIRECT_REL,         ///< relative p2p sync command
  KIN_CMD_GENERIC_PROXY,           ///< proxy command for implementing extension commands
  KIN_CMD_MOVE_DIRECT_ASYNC_ABS,   ///< absolute p2p async command
  KIN_CMD_MOVE_DIRECT_ASYNC_REL,   ///< relative p2p async command
  KIN_CMD_INSERT_POLY,             ///< inserted polynom command (used for polynomial transitions)
  KIN_CMD_STANDBY,                 ///< standby command
  KIN_CMD_CONTOUR,                 ///< contour (start) command
  KIN_CMD_CIR_3D,                  ///< 3D circle command
  KIN_CMD_CIR_2D_CW,               ///< rotation direction clockwise for 2D circle command
  KIN_CMD_CIR_2D_CCW,              ///< rotation direction counter clockwise for 2D circle command
  KIN_CMD_MOVE_EX,                 ///< extended move linear command
  KIN_CMD_MOVE_DIRECT_EX,          ///< extended p2p sync command
  KIN_CMD_MOVE_DIRECT_ASYNC_EX,    ///< extended p2p async command
  KIN_CMD_MOVE_JUMP,               ///< move jump command
  KIN_CMD_PATH_SMOOTH,             ///< path smooth command
  KIN_CMD_WAIT_EXEC,               ///< wait in execution command
  KIN_CMD_CYCLIC_SET_POINT_PCS,    ///< cyclic set point PCS command
  KIN_CMD_MOVE_HALF_JUMP,          ///< move half jump command
  KIN_CMD_START_ASUB,              ///< start ASUB command
  KIN_CMD_REENTRY,                 ///< re-entry command
  KIN_CMD_RETRACE_START,           ///< retrace start command
  KIN_CMD_RETRACE_MOVE,            ///< retrace move command
  KIN_CMD_RETRACE_MOVE_ABORT,      ///< retrace move abort command
  KIN_CMD_RETRACE_CONTROL,         ///< retrace control command


  MAX_VAL                          ///< Helper for loop iterators (add new values above!)
};

/// @brief Class Enum that represents the target coordinate system of a command or command option
enum class CmdTargetCOS : std::uint32_t
{
  UNDEF = 0,    ///< error or undefined
  PCS,          ///< Target coordinate system is PCS (product coordinate system)
  WCS,          ///< Target coordinate system is WCS (world coordinate system)
  MCS_TCP,      ///< FOR INTERNAL USE ONLY: Target coordinate system is MCS (machine coordinate system), position of the TCP (tool tip) 
  MCS,          ///< Target coordinate system is MCS (machine coordinate system), position of tool origin (flange)
  ACS,          ///< Target coordinate system is ACS (axis coordinate system)
  CCS,          ///< Target coordinate system is CCS (product coordinate system of a sensor system e.g. a camera)
  TCS,          ///< Target COS is TCS
};

/// @brief Class Enum that represents the rounding type of an kinematics path smooth transition between movement commands
enum class RoundingType : std::uint32_t
{
  POLY_TRANS = 0,                   ///< command option type for rounding
};

}  // namespace kin

/// @brief Approach point selection for a kinematics re-entry command.
enum class ReEntryApproach : std::uint32_t
{
  USE_CONFIGURATION_VALUE = 0,  ///< use the approach point from the configuration
  START_POINT,                  ///< use the start point of the interrupted command as approach point
  INTERRUPTED_POINT,            ///< use the interrupted point of the interrupted command as approach point
  END_POINT                     ///< use the end point of the interrupted command as approach point
};

/// @brief data container for dynamic limits
struct DynamicLimitsT
{
  double m_vel = 0.0;         ///< velocity limit
  double m_acc = 0.0;         ///< acceleration limit
  double m_dec = 0.0;         ///< deceleration limit
  double m_jrkAcc = 0.0;      ///< jerk limit while accelerating
  double m_jrkDec = 0.0;      ///< jerk limit while decelerating
  double m_jrkAcc2 = 0.0;     ///< second jerk limit while accelerating (not used)
  double m_jrkDec2 = 0.0;     ///< second jerk limit while decelerating (not used)
};

/// @brief data container for dynamic break limits
struct DynamicBreakLimitsT
{
  double m_dec = 0.0;         ///< deceleration limit
  double m_jrkDec = 0.0;      ///< jerk limit while decelerating
  double m_jrkDec2 = 0.0;     ///< second jerk limit while decelerating (not used)
};

/// @brief data container for homing slave axis data
struct HomingSlaveParam
{
  std::uint16_t m_slaveId = 0;                                             ///< the id of slave axis
  double m_newRefPos = 0;                                             ///< new reference position
  ReferenceSwitchSel m_markerSel = ReferenceSwitchSel::MASTER_SWITCH; ///< use which reference switch for homing
};

/// @brief Struct to indicates the necessary homing parameters
struct HomingParam
{
  double m_newRefPos = 0.0;                                       ///< new reference position
  double m_travelDisLim = 0.0;                                    ///< farthest travel distance to find the reference switch
  CmdHomingDir m_homingDir = CmdHomingDir::POSITIVE;              ///< homing direction
  ReferenceType m_refType = ReferenceType::STOPPED_POS;           ///< indicates set which point as the new reference position
  DynamicLimitsT m_dynForward;                                    ///< fast velocity to find the reference mark
  DynamicLimitsT m_dynBackward;                                   ///< slow velocity to stop the axis
  SetNewPosMethod m_setNewPos = SetNewPosMethod::SET_POS_DEVICE;  ///< use which method to set new position
  HomingBehavior m_homingBehavior = HomingBehavior::HOME_SWITCH;  ///< behavior of establish the reference position
};


/// @brief Class Enum that represents the direction of a kinCmdRetraceMove command
enum class KinCmdRetraceMoveDir
{
  FORWARD,            ///< Move in the same direction as the original command sequence in retrace mode
  BACKWARD,           ///< Move in reversed direction as the original command sequence in retrace mode
};

/// @brief Class Enum that defined which step should be done in the retrace mode sequence (see user manual for details)
enum class KinCmdRetraceStep
{
  DEACTIVATE_RETRACE,            ///< End retrace mode (no more retrace move commands comming)
  DO_REENTRY,                    ///< Start re-entry (move back to contour of main command sequence)
  CONTINUE_MAIN,                 ///< Continue to execute main command sequence after re-entry
};


}  // namespace cmd
}  // namespace core
}  // namespace motion
