#pragma once

// ---------------------------------------------------------------------------
//
//! @file       cmd_statusdefs.h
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
//! This header file is part of the motion library and contains error defines
//! relevant for all command types.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/defines/facility_defs.h"
#include "motion/jobs/defines/cmd_statusdefs_sdk_basic.h"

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
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      //! Return whether status code is an error status code
      //! @param[in]  status     Status code
      //! @return true if status code is an error status code
      inline bool cmdStatusFailed(CmdResult status)
      {
        return (std::uint32_t(status) & (1U << 31));
      }

      //! Return whether status code is a successful status code
      //! @param[in]  status     Status code
      //! @return true if status code is a successful status code
      inline bool cmdStatusSucceeded(CmdResult status)
      {
        return !cmdStatusFailed(status);
      }


      /// @brief Return a string representation of the given command status
      /// @param[in]  status     Status code
      /// @return a string representation of the given command status
      inline const char* cmdResultToString(CmdResult status)
      {
        switch (status)
        {
          case CmdResult::STS_OK                       : return "STS_OK";
          case CmdResult::STS_IN_WORK                  : return "STS_IN_WORK";
          case CmdResult::STS_LOOKAHEAD_REQUIRED       : return "STS_LOOKAHEAD_REQUIRED";
          case CmdResult::STS_SWITCH_CMD               : return "STS_SWITCH_CMD";
          case CmdResult::STS_PENDING                  : return "STS_PENDING";
          case CmdResult::STS_PRE_WAIT_ACTIVE          : return "STS_PRE_WAIT_ACTIVE";
          case CmdResult::STS_ADD_CMD_FINISHED         : return "STS_ADD_CMD_FINISHED";
          case CmdResult::STS_INSERT_CMD               : return "STS_INSERT_CMD";
          case CmdResult::STS_MORE_CMDS_REQUIRED       : return "STS_MORE_CMDS_REQUIRED";
          case CmdResult::ERR_NOK                      : return "ERR_NOK";
          case CmdResult::ERR_NOT_IMPLEMENTED          : return "ERR_NOT_IMPLEMENTED";
          case CmdResult::ERR_UNKNOWNTYPE              : return "ERR_UNKNOWNTYPE";
          case CmdResult::ERR_JOB_REGISTER             : return "ERR_JOB_REGISTER";
          case CmdResult::ERR_JOB_ADD                  : return "ERR_JOB_ADD";
          case CmdResult::ERR_JOB_PREP_FAILED          : return "ERR_JOB_PREP_FAILED";
          case CmdResult::ERR_JOB_EXEC_FAILED          : return "ERR_JOB_EXEC_FAILED";
          case CmdResult::ERR_INVALID_CMD_STATE        : return "ERR_INVALID_CMD_STATE";
          case CmdResult::ERR_INVALID_AXS_STATE        : return "ERR_INVALID_AXS_STATE";
          case CmdResult::ERR_INVALID_KIN_STATE        : return "ERR_INVALID_KIN_STATE";
          case CmdResult::ERR_WRONG_DATA_ID            : return "ERR_WRONG_DATA_ID";
          case CmdResult::ERR_PARAM_ERR_ID             : return "ERR_PARAM_ERR_ID";
          case CmdResult::ERR_OUT_OF_MEMORY            : return "ERR_OUT_OF_MEMORY";
          case CmdResult::ERR_INVALID_POINTER          : return "ERR_INVALID_POINTER";
          case CmdResult::ERR_INVALID_MASTER           : return "ERR_INVALID_MASTER";
          case CmdResult::ERR_OBJ_MOVING               : return "ERR_OBJ_MOVING";
          case CmdResult::ERR_DEVICE_PROFILE           : return "ERR_DEVICE_PROFILE";
          case CmdResult::ERR_OBJECT                   : return "ERR_OBJECT";
          case CmdResult::ERR_CREATE_COMMAND           : return "ERR_CREATE_COMMAND";
          case CmdResult::ERR_CMD_IN_DISABLED          : return "ERR_CMD_IN_DISABLED";
          case CmdResult::ERR_ANOTHER_CMD_ACTIVE       : return "ERR_ANOTHER_CMD_ACTIVE";
          case CmdResult::ERR_IPO                      : return "ERR_IPO";
          case CmdResult::ERR_OPTION                   : return "ERR_OPTION";
          case CmdResult::ERR_OBJ_FACTORY              : return "ERR_OBJ_FACTORY";
          case CmdResult::ERR_INVALID_AXS_TYPE         : return "ERR_INVALID_AXS_TYPE";
          case CmdResult::ERR_INVALID_PARAMS           : return "ERR_INVALID_PARAMS";
          case CmdResult::ERR_START_SEC_AFTER_LAST_JOB : return "ERR_START_SEC_AFTER_LAST_JOB";
          case CmdResult::ERR_OPTION_NOT_ACTIVE        : return "ERR_OPTION_NOT_ACTIVE";
          case CmdResult::ERR_TIMEOUT                  : return "ERR_TIMEOUT";
          case CmdResult::ERR_LICENSE_MISSING          : return "ERR_LICENSE_MISSING";
          default                                      : return "Unknown command status";
        }
      }

    }
  }
}
