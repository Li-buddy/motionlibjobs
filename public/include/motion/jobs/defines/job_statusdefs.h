#pragma once

/// @file
///
/// This file is part of the motion library and defines all job errors.
///
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <vector>
#include <algorithm>

#include "motion/jobs/defines/job_statusdefs_sdk_basic.h"

#include "job_defs.h"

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
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      /// @brief Return whether status code is a "return from the job for more look ahead" (either look ahead required or more commands required)
      ///
      /// This is a success return code. The look ahead did not find enough commands, that are prepared to the required level. Either more commands
      /// have to be prepared or there are additional commands required in the command buffer (when streaming is active).
      /// @param[in]  status     Status code
      /// @return true if status code is a "return from the job for more look ahead"
      inline bool jobStatusIsReturnAfterSucessfulLookAhead(JobResult status)
      {
        return (status == JobResult::STS_LOOKAHEAD_REQUIRED) || (status == JobResult::STS_MORE_CMDS_REQUIRED);
      }

      /// @brief Return whether the status code indicates that a WAIT is active (either pre or post wait)
      /// @param[in]  status     Status code
      /// @return true if status code indicates that a WAIT is active
      inline bool jobStatusWaitActive(JobResult status)
      {
        return (status == JobResult::STS_PRE_WAIT_ACTIVE) || (status == JobResult::STS_POST_WAIT_ACTIVE);;
      }

      /// @brief Return whether status code is a "look ahead call failed" (either not enough commands in buffer or WAIT found)
      ///
      /// This is an error code of the look ahead. Either there are not enough commands in the buffer (and not streaming is not active)
      /// or a WAIT command was found (and prevents further look ahead).
      /// @param[in]  status     Status code
      /// @return true if status code is a "look ahead call failed"
      inline bool jobStatusIsLookAheadFailed(JobResult status)
      {
        return (status == JobResult::ERR_DATA_NOT_EXIST) || jobStatusWaitActive(status);
      }

      /// @brief Return whether status code is a "we have to return after a look ahead call" (either successful or failed)
      ///
      /// This is an return code of the look ahead. No data look ahead command data is availble. This could either be non-success (when
      /// there are not enough commands in the command buffer or a WAIT command blocks the look ahead) or a success (when the look ahead
      /// was successful, but not enough commands are prepared to the required level).
      /// In both cases, that caller cannot use data of the requested commands and have to react on this.
      /// @param[in]  status     Status code
      /// @return true if status code is a "look ahead call failed"
      inline bool jobStatusIsReturnAfterAnyLookAhead(JobResult status)
      {
        return jobStatusIsReturnAfterSucessfulLookAhead(status) || jobStatusIsLookAheadFailed(status);
      }

      /// @brief Return whether a given flag is set in the status code
      /// @param[in]  status     Status code
      /// @param[in]  flag       flag to check
      /// @return true if the given flag is set in the status code
      inline bool jobStatusFlag(JobResult status, std::uint32_t flag)
      {
        return static_cast<std::uint32_t>(status) & flag;
      }

      /// @brief Checks if an error occurred and returns it.
      ///        The first found error, otherwise STS_OK, will be returned.
      /// @param resultVec    vector with the JobResults, that need to be checked
      /// @return the JobResult as error or STS_OK
      inline JobResult getJobResult(const std::vector<JobResult>& resultVec)
      {
        auto badRes = std::find_if(resultVec.begin(), resultVec.end(), [](JobResult res) { return jobStatusFailed(res); });
        return (badRes != resultVec.end()) ? *badRes : JobResult::STS_OK;
      }

      /// @brief get some string description from a FPU error
      /// @param[in] status  job return value
      /// @return some string description from a FPU error
      inline const char* getFPUErrorString(JobResult status)
      {
        switch (status)
        {
          case JobResult::ERR_FPU_DIV_BY_ZERO: return "FPU_DIV_BY_ZERO";
          case JobResult::ERR_FPU_OVERFLOW: return "FPU_OVERFLOW";
          case JobResult::ERR_FPU_INVALID: return "FPU_INVALID";
          case JobResult::ERR_FPU_UNKNOWN: return "FPU_UNKNOWN";
          default: return "UNKNOWN ERROR";
        }
      }

      /// @brief get some string description from a job return value
      /// @param[in] status  job return value
      /// @return some string description from a job return value
      inline const char* jobStatusToString(JobResult status)
      {
        switch (status)
        {
          case JobResult::STS_OK                      : return "STS_OK";
          case JobResult::STS_CHECK_FAILED            : return "STS_CHECK_FAILED";
          case JobResult::STS_LOOKAHEAD_REQUIRED      : return "STS_LOOKAHEAD_REQUIRED";
          case JobResult::STS_PENDING                 : return "STS_PENDING";
          case JobResult::STS_PRE_WAIT_ACTIVE         : return "STS_PRE_WAIT_ACTIVE";
          case JobResult::STS_SWITCH_CMD              : return "STS_SWITCH_CMD";
          case JobResult::STS_CMD_FINISHED            : return "STS_CMD_FINISHED";
          case JobResult::STS_DO_SWITCH_DONT_FINISH   : return "STS_DO_SWITCH_DONT_FINISH";
          case JobResult::STS_DONT_SWITCH_DONT_FINISH : return "STS_DONT_SWITCH_DONT_FINISH";
          case JobResult::STS_DONT_FINISH             : return "STS_DONT_FINISH";
          case JobResult::STS_INSERT_CMD              : return "STS_INSERT_CMD";
          case JobResult::STS_MORE_CMDS_REQUIRED      : return "STS_MORE_CMDS_REQUIRED";
          case JobResult::ERR_NOK                     : return "ERR_NOK";
          case JobResult::ERR_SECTION_NOT_FOUND       : return "ERR_SECTION_NOT_FOUND";
          case JobResult::ERR_SECTION_NOT_LISTED      : return "ERR_SECTION_NOT_LISTED";
          case JobResult::ERR_JOB_NOT_FOUND           : return "ERR_JOB_NOT_FOUND";
          case JobResult::ERR_INVALID_POINTER         : return "ERR_INVALID_POINTER";
          case JobResult::ERR_DATA_DOUBLE_WRITE       : return "ERR_DATA_DOUBLE_WRITE";
          case JobResult::ERR_DATA_NEVER_WRITTEN      : return "ERR_DATA_NEVER_WRITTEN";
          case JobResult::ERR_DATA_READ_TOO_EARLY     : return "ERR_DATA_READ_TOO_EARLY";
          case JobResult::ERR_DATA_NOT_EXIST          : return "ERR_DATA_NOT_EXIST";
          case JobResult::ERR_MATH                    : return "ERR_MATH";
          case JobResult::ERR_JOBLIST_NOT_FOUND       : return "ERR_JOBLIST_NOT_FOUND";
          case JobResult::ERR_JOBLIST_IS_EMPTY        : return "ERR_JOBLIST_IS_EMPTY";
          case JobResult::ERR_FPU_DIV_BY_ZERO         : return "ERR_FPU_DIV_BY_ZERO";
          case JobResult::ERR_FPU_INVALID             : return "ERR_FPU_INVALID";
          case JobResult::ERR_FPU_OVERFLOW            : return "ERR_FPU_OVERFLOW";
          case JobResult::ERR_FPU_UNKNOWN             : return "ERR_FPU_UNKNOWN";
          case JobResult::ERR_OUT_OF_MEMORY           : return "ERR_OUT_OF_MEMORY";
          case JobResult::ERR_BUSY                    : return "ERR_BUSY";
          case JobResult::ERR_INVALID_PARAMETER       : return "ERR_INVALID_PARAMETER";
          case JobResult::ERR_INVALID_JOBLIST         : return "ERR_INVALID_JOBLIST";
          case JobResult::ERR_READ_ONLY_JOBDATA       : return "ERR_READ_ONLY_JOBDATA";
          case JobResult::ERR_PATH_LENGTH_ZERO        : return "ERR_PATH_LENGTH_ZERO";
          case JobResult::ERR_TIMEOUT                 : return "ERR_TIMEOUT";
          case JobResult::ERR_SINGULARITY             : return "ERR_SINGULARITY";
          case JobResult::ERR_FKT_NOT_SUPPORTED       : return "ERR_FKT_NOT_SUPPORTED";
          case JobResult::ERR_TRAFO_UNREACHABLE       : return "ERR_TRAFO_UNREACHABLE";
          case JobResult::ERR_EXPORT_RESTR_AXES       : return "ERR_EXPORT_RESTR_AXES";
          default                                     : return "UNKNOWN ERROR";
        }
      }

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

    }
  }
}
