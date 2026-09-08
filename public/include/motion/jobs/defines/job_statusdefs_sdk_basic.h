#pragma once
/// @file
///
/// @brief Job status definitions, that are part of the MExA basic SDK.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include <cstdint>

#include "motion/base/defines/facility_defs_celix.h"

namespace motion
{
namespace core
{
namespace job
{
constexpr std::uint32_t ABORT_JOBLIST        = 0x0100;       ///< when a job returns a JobResult containing this bit, the JobList execution is aborted (next call starts with the last section)
constexpr std::uint32_t SWITCH_CMD           = 0x0200;       ///< when the (execution-) JobList returns a JobResult containing this bit, the command should be switched to the next command
constexpr std::uint32_t PREVENT_SWITCH_CMD   = 0x0400;       ///< when a job returns a JobResult containing this bit, the JobList result will never contain the SWITCH_CMD flag
constexpr std::uint32_t FINISH_CMD           = 0x0800;       ///< when the (execution-) JobList returns a JobResult containing this bit, the command should be set to DONE (typically comes with the SWITCH_CMD flag)
constexpr std::uint32_t PREVENT_FINISH_CMD   = 0x1000;       ///< when a job returns a JobResult containing this bit, the JobList result will never contain the FINISH_CMD flag

///@brief return type for job related functions
enum class JobResult : std::uint32_t
{
  STS_OK                  = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0000))),                                             ///< this means 'everything is fine'
  STS_CHECK_FAILED        = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0001))),                                             ///< some check function did not get an error, but the check itself failed
  STS_LOOKAHEAD_REQUIRED  = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0002 + ABORT_JOBLIST))),                             ///< the job says 'lookahead is required'
  STS_PENDING             = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0003 + ABORT_JOBLIST))),                             ///< the job says 'that it has to be called again next cycle and execution of the job list is preliminarily stopped for the current cycle'
  STS_PRE_WAIT_ACTIVE     = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0004 + ABORT_JOBLIST))),                             ///< the job says 'we should stop preparation and waiting for "DONE" state of previous command'
  STS_SWITCH_CMD          = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0005 + SWITCH_CMD))),                                ///< the job says 'we should switch the command'
  STS_CMD_FINISHED        = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0006 + SWITCH_CMD + FINISH_CMD))),                   ///< the job says 'the command is finished and should be set to DONE'
  STS_DO_SWITCH_DONT_FINISH   = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY, (0x0007 + SWITCH_CMD + PREVENT_FINISH_CMD))),           ///< the job says 'we should switch the command, but we may not set the command state to done (blending)'
  STS_DONT_SWITCH_DONT_FINISH = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY, (0x0008 + PREVENT_SWITCH_CMD + PREVENT_FINISH_CMD))),   ///< the job says 'we should not switch the command AND we should not set the command state to done (blending)'
  STS_DONT_FINISH         = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x0009 + PREVENT_FINISH_CMD))),                        ///< the job says 'we may switch the command, but we should not set the command state to done (non-buffered)'
  STS_INSERT_CMD          = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x000A + ABORT_JOBLIST))),                             ///< the job says 'we modify the command buffer (insert a new command)'
  STS_MORE_CMDS_REQUIRED  = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x000B + ABORT_JOBLIST))),                             ///< the job says 'we did a look ahead call, but there are not enough commands in the buffer' AND cmdStreaming is active
  STS_POST_WAIT_ACTIVE    = (MOTIONSYSTEM_STATUS_MAKE_SUCCESS(JOB_FACILITY,     (0x000C + ABORT_JOBLIST))),                             ///< the job says 'we should stop preparation and waiting for reset POST_WAIT FLag in command'

  ERR_NOK                 =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0004)),        ///< the job says 'there has been some error, that is not more specified'
  ERR_SECTION_NOT_FOUND   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0005)),        ///< the section ID is not known
  ERR_SECTION_NOT_LISTED  =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0006)),        ///< the section with this ID is not in the section sequence list
  ERR_JOB_NOT_FOUND       =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0007)),        ///< this means 'the given job ID is not known'
  ERR_INVALID_POINTER     =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0008)),        ///< this means 'you give me a null pointer, which is complete rubbish'
  ERR_DATA_DOUBLE_WRITE   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0009)),        ///< data was incorrectly written a second time
  ERR_DATA_NEVER_WRITTEN  =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x000A)),        ///< data was never written
  ERR_DATA_READ_TOO_EARLY =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x000B)),        ///< data was not yet published, so the read was too early
  ERR_DATA_NOT_EXIST      =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x000C)),        ///< data does not exist
  ERR_MATH                =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x000D)),        ///< there was an error in the calculation
  ERR_JOBLIST_NOT_FOUND   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x000E)),        ///< this means 'the given joblist is not implemented'
  ERR_JOBLIST_IS_EMPTY    =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x000F)),        ///< this means 'the given joblist is empty'
  ERR_FPU_DIV_BY_ZERO     =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0010)),        ///< FPU error 'division by zero'
  ERR_FPU_INVALID         =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0011)),        ///< FPU error 'invalid number'
  ERR_FPU_OVERFLOW        =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0012)),        ///< FPU error 'overflow'
  ERR_FPU_UNKNOWN         =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0013)),        ///< unknown FPU error
  ERR_OUT_OF_MEMORY       =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0014)),        ///< out-of-memory error
  ERR_BUSY                =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0015)),        ///< this means 'ipo is busy and cant switch to another type'
  ERR_INVALID_PARAMETER   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0016)),        ///< given parameter container was of wrong type
  ERR_INVALID_JOBLIST     =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0017)),        ///< you try to add a reentrant job to a non-reentrant JobList or vice versa
  ERR_READ_ONLY_JOBDATA   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0018)),        ///< you try to get a mutable JobData, but there is only a read-only JobData published
  ERR_PATH_LENGTH_ZERO    =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0019)),        ///< you requested a path data, but the path has length 0.0, therefore some values (e.g. direction vector) are undefined
  ERR_TIMEOUT             =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x001A)),        ///< there was a timeout
  ERR_SINGULARITY         =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x001B)),        ///< there was an error during singularity detection or handling
  ERR_FKT_NOT_SUPPORTED   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x001C)),        ///< this function is not supported
  ERR_TRAFO_UNREACHABLE   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x001D)),        ///< trafo returns JntTrafoResult::ERR_UNREACHABLE. This means the given position is unreachable
  ERR_FROM_DEVICE         =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x001E)),        ///< this means the 'Error happens in device or axisprofile'

  ERR_EXPORT_RESTR_AXES   =   (MOTIONSYSTEM_STATUS_MAKE_ERROR(JOB_FACILITY, 0x0100)),        ///< the job says 'can't run this because this is the non-export-limited version and you try to move more than 4 axes in coordinated motion'
};

/// @brief Return whether status code is an error status code
/// @param[in]  status     Status code
/// @return true if status code is an error status code
inline bool jobStatusFailed(JobResult status)
{
  return (std::uint32_t(status) & (1u << 31u));
}

/// @brief Return whether status code is a successful status code
/// @param[in]  status     Status code
/// @return true if status code is a successful status code
inline bool jobStatusSucceeded(JobResult status)
{
  return !jobStatusFailed(status);
}

} // namespace job
} // namespace core
} // namespace motion
