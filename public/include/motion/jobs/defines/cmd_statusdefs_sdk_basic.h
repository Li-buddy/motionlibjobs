#pragma once
/// @file
///
/// @brief Declaration of command status definitions
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include "motion/base/defines/facility_defs_celix.h"

namespace motion
{
namespace core
{
namespace cmd
{
///@brief return type for command related functions
enum class CmdResult : std::uint32_t
{
  STS_OK                          = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0000 ) ),   ///< this means 'everything is fine'
  STS_IN_WORK                     = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0001 ) ),   ///< this means 'part of the command is done but e.g. a certain state is not yet reached'
  STS_LOOKAHEAD_REQUIRED          = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0002 ) ),   ///< this means 'we need lookahead'
  STS_SWITCH_CMD                  = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0003 ) ),   ///< this means 'you may switch the next command'
  STS_PENDING                     = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0004 ) ),   ///< this means 'that a job inside the command has to be called again next cycle and execution of the job list is preliminarily stopped for the current cycle'
  STS_PRE_WAIT_ACTIVE             = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0005 ) ),   ///< this means 'you should stop your preparation because pre-wait job object is found in the command'
  STS_ADD_CMD_FINISHED            = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0006 ) ),   ///< this means 'command can be set to DONE, only for MExA's additional command'
  STS_INSERT_CMD                  = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0007 ) ),   ///< this means 'command inserted'
  STS_MORE_CMDS_REQUIRED          = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0008 ) ),   ///< this means 'we have to wait for more commands in the buffer'
  STS_POST_WAIT_ACTIVE            = ( MOTIONSYSTEM_STATUS_MAKE_SUCCESS( CMD_FACILITY, 0x0009 ) ),   ///< this means 'you should stop your preparation because post-wait flag is set in the command flags'

  ERR_NOK                         = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0004 ) ),     ///< this means 'a unspecified error occurred'
  ERR_NOT_IMPLEMENTED             = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0005 ) ),     ///< the command reached an unimplemented case
  ERR_UNKNOWNTYPE                 = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0006 ) ),     ///< todo: remove this, when it's not used
  ERR_JOB_REGISTER                = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0007 ) ),     ///< the registration of a job input/output at the job data handler failed
  ERR_JOB_ADD                     = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0008 ) ),     ///< adding a job to a joblist failed
  ERR_JOB_PREP_FAILED             = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0009 ) ),     ///< the preparation of a job failed
  ERR_JOB_EXEC_FAILED             = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x000A ) ),     ///< the execution of a job failed
  ERR_INVALID_CMD_STATE           = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x000B ) ),     ///< the command is not in the right state
  ERR_INVALID_AXS_STATE           = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x000C ) ),     ///< the axis is not in the right (plcOpen) state
  ERR_INVALID_KIN_STATE           = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x000D ) ),     ///< the kinematic is not in the right (plcOpen) state
  ERR_WRONG_DATA_ID               = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x000E ) ),     ///< this wrong data type was passed to command init()
  ERR_PARAM_ERR_ID                = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x000F ) ),     ///< the parameters of the command are invalid
  ERR_OUT_OF_MEMORY               = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0010 ) ),     ///< out-of-memory
  ERR_INVALID_POINTER             = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0011 ) ),     ///< a nullptr was detected
  ERR_INVALID_MASTER              = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0012 ) ),     ///< this axis may not be added to this master
  ERR_OBJ_MOVING                  = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0013 ) ),     ///< a motion object, that should be stand still is moving
  ERR_DEVICE_PROFILE              = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0014 ) ),     ///< a deviceprofile request failed
  ERR_OBJECT                      = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0015 ) ),     ///< the corresponding motion object of the command returned an error
  ERR_CREATE_COMMAND              = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0016 ) ),     ///< failed to create a new command
  ERR_CMD_IN_DISABLED             = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0017 ) ),     ///< command execution was triggered while in plcOpen state 'Disabled'
  ERR_ANOTHER_CMD_ACTIVE          = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0018 ) ),     ///< a command could not be executed because another command is currently active
  ERR_IPO                         = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0019 ) ),     ///< an interpolator error occurred
  ERR_OPTION                      = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x001A ) ),     ///< general command option error
  ERR_OBJ_FACTORY                 = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x001B ) ),     ///< failed to create objects via object factory
  ERR_INVALID_AXS_TYPE            = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x001C ) ),     ///< the axis type is invalid
  ERR_INVALID_PARAMS              = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x001D ) ),     ///< The parameters for the command or a job of it are invalid
  ERR_START_SEC_AFTER_LAST_JOB    = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x001E ) ),     ///< the given start section is located after the last job
  ERR_OPTION_NOT_ACTIVE           = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x001F ) ),     ///< command option is currently not active in option handler
  ERR_TIMEOUT                     = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0020 ) ),     ///< there was a timeout in a command
  ERR_LICENSE_MISSING             = ( MOTIONSYSTEM_STATUS_MAKE_ERROR( CMD_FACILITY, 0x0021 ) ),     ///< the license, that allows the command, is missing
};
}  // namespace cmd
}  // namespace core
}  // namespace motion
