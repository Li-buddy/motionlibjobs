#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_look_ahead.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines the interface for look ahead functions.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <vector>
#include "motion/jobs/defines/job_statusdefs.h"
#include "i_job_datahandler.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace cmd
    {
      class ICmd;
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

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class ILookAhead
      //! This is the interface for look ahead functions (that are implemented in Obj).
      class ILookAhead
      {
      public: // methods

        virtual ~ILookAhead() noexcept = default;

        //! @brief Initialize the look ahead object for following requests
        //! 
        //! @param[in]     myCmd           pointer to the own command (required to determine the preparation level and other stuff)
        virtual void init(cmd::ICmd* myCmd) = 0;

        //! @brief Add commands to the toPrepareList of the motion object. Resets the results of getPrepCnt() and getNewestCmd() on every call.
        //! 
        //! @param[in]     cnt             number of commands (including prepCmd) to be prepared (to the same preparation level as myCmd)
        //! @param[in]     startCmd        pointer to a command, that is the start point for the look ahead; when not set, it starts with myCmd (from init())
        //! @return STS_OK, STS_LOOKAHEAD_REQUIRED, STS_MORE_CMDS_REQUIRED or error code
        virtual JobResult requireCmds(std::size_t cnt = 1, cmd::ICmd* startCmd = nullptr) = 0;

        //! @brief Get data access to the following command
        //!
        //! @param[out]    jdh             when returning STS_OK, you get the pointer to the commands JobDataHandler here
        //! @param[in]     startCmd        pointer to a command, that is the start point for the look ahead; when not set, it starts with myCmd (from init())
        //! @return STS_OK or error code
        virtual JobResult getNextData(IJobDataHandler*& jdh, cmd::ICmd* startCmd = nullptr) = 0;

        //! @brief Get data access to the following commands
        //!
        //! @param[out]    jdh             you get the pointers to the command JobDataHandlers here (could be empty or shorter than cnt on error)
        //! @param[in]     cnt             number of commands to get
        //! @param[in]     startCmd        pointer to a command, that is the start point for the look ahead; when not set, it starts with myCmd (from init())
        //! @return STS_OK or error code
        virtual JobResult getData(std::vector<IJobDataHandler*>& jdh, std::size_t cnt, cmd::ICmd* startCmd = nullptr) = 0;

        //! @brief Get data access to the following command after requiring it (contains requireCmds() and getData())
        //!
        //! @param[out]    jdh             when returning STS_OK, you get the pointer to the commands JobDataHandler here
        //! @param[in]     startCmd        pointer to a command, that is the start point for the look ahead; when not set, it starts with myCmd (from init())
        //! @return STS_OK, STS_LOOKAHEAD_REQUIRED, STS_MORE_CMDS_REQUIRED or error code
        virtual JobResult requireAndGetNextData(IJobDataHandler*& jdh, cmd::ICmd* startCmd = nullptr) = 0;

        //! @brief Get data access to the following command after requiring it (contains requireCmds() and getData())
        //!
        //! @param[out]    jdh             you get the pointers to the command JobDataHandlers here (could be empty or shorter than cnt on error)
        //! @param[in]     cnt             number of commands to get
        //! @param[in]     startCmd        pointer to a command, that is the start point for the look ahead; when not set, it starts with myCmd (from init())
        //! @return STS_OK, STS_LOOKAHEAD_REQUIRED, STS_MORE_CMDS_REQUIRED or error code
        virtual JobResult requireAndGetData(std::vector<IJobDataHandler*>& jdh, std::size_t cnt, cmd::ICmd* startCmd = nullptr) = 0;

        //! @brief get the number of successful prepared commands after a requireCmds call (especially useful when ERR_DATA_NOT_EXIST was returned)
        //! @return the number of successful prepared commands after a requireCmds call
        virtual std::size_t getPrepCnt() const = 0;

        //! @brief get the pointer to the newest command, that was already prepared enough by the last requireCmds() call
        //!
        //! The result refers to the last call of requireCmds() / requireAndGetNextData() / requireAndGetData() and is
        //! reset by every one of them (and by init()). Only the consecutive commands directly following startCmd, that
        //! are all prepared far enough, are counted (counting ends at the first command that is not yet prepared far enough),
        //! so getNewestCmd() is the getPrepCnt()-th command behind startCmd.
        //!
        //! @note   After requireAndGetNextData() returned STS_OK, this is exactly the command that owns the returned
        //!         JobDataHandler. It is therefore safe to use both together, and it is guaranteed to be exactly one
        //!         command behind startCmd (which makes it usable as the startCmd of a following look ahead step).
        //! @return the pointer to the newest prepared command, or nullptr when no command was prepared
        virtual cmd::ICmd* getNewestCmd() const = 0;

        //! @brief Set the pointer to the streaming configuration
        //! 
        //! @param[in]     streaming       pointer to the streaming configuration (when not set, streaming is always off)
        virtual void setStreaming(const bool* streaming) = 0;
      };
    }
  }
}
