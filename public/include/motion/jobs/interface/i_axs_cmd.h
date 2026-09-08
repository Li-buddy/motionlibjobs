#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_axs_cmd.h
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
//! This header file is part of the motion library and implements the interface
//! of all axis commands.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/cmd_statusdefs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion { namespace core { namespace cmd { class ICmd; } } }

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
        
        //! @class IAxsCmd
        //! This is the interface for all axis commands.
        class IAxsCmd
        {
        public: // methods
          virtual ~IAxsCmd() noexcept = default;

          //! @brief This method resets the command state to created (for non buffered commands).
          //!
          //! This is used to reset an already executed (in done state) command back to created, to allow continuous execution.
          //!
          //! @return        Return value         Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
          virtual CmdResult resetCmdState() = 0;

          //! @brief This method gets the command type.
          //! @return     Returns the command type
          virtual AxsCmdType getCmdType() const = 0;

          //! @brief cast this command to an ICmd
          //! @return The command interface.
          virtual ICmd *toICmd() = 0;

          //! @brief cast this command to an const ICmd
          //! @return The command interface.
          virtual const ICmd *toICmd() const = 0;

          /// @brief returns the information if it has to be checked in determine state that the device follows the commanded values.
          /// @return   true: it is checked if the device follows the commanded values
          virtual bool deviceHasToFollow() const = 0;

        };
      }
    }
  }
}
