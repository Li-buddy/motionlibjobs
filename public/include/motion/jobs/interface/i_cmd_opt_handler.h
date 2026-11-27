#pragma once

// ---------------------------------------------------------------------------
//
//! @file
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This interface defines the command option handler. The handler manages command
//! options which get added to commands.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <memory>
#include <string>

#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_option.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IContainer;
    namespace cmd
    {
      class IGenericCmdOptionFactory;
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

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      //! @class ICmdOptHandler
      //! The interface of the command option handler manages all command options for a motion object.
      class ICmdOptHandler
      {
      public: // methods
        //! @brief Destructor
        virtual ~ICmdOptHandler() noexcept = default;

        //! @brief  Activate a command option.
        //!
        //! @param[in]     optName       Name of the command option to identify it in the command option handler.
        //! @param[in]     cmdOption     Command option to activate. Note: Ownership of cmdOption is taken by this ICmdOptHandler instance.
        //!                              If the function succeeds, this unique_ptr will be cleared.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult insertOption(const std::string& optName, std::unique_ptr<ICmdOption>& cmdOption) = 0;

        //! @brief Remove an active command option.
        //!
        //! @param[in]     optName       Name of the command option. This must be the name specified when the command option was inserted.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult removeOption(const std::string& optName) = 0;

        //! @brief  Add all active command options to the given command.
        //!
        //! This method is called when a new command is added to the motion object.
        //!
        //! @param[in]  cmd              The command to which the command options should be added.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult addToCommand(ICmd *cmd) = 0;

        //! @brief This method deletes all active command options in case of reset of object.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult resetAllCmdOptions() = 0;

        //! @brief  Get the active data of a specific command option.
        //!
        //! @param[in]     optName       Name of the command option. This must be the name specified command when the option was inserted.
        //! @param[out]    optData       Pointer to the data of the command option.
        //!
        //! @return        Return value indicating success (>=0) or error (<0).
        //! @retval        ERR_OPTION             Data is inaccessible.
        //! @retval        ERR_OPTION_NOT_ACTIVE  Requested command option is not active.
        virtual CmdResult getDataOfOption(const std::string& optName, const IContainer*& optData) const = 0;

        //! @brief  Get the active data of a specific command option related to the specified permType.
        //!
        //! @param[in]     optName       Name of the command option. This must be the name specified when the command option was inserted.
        //! @param[out]    optData       Pointer to the data of the command option.
        //! @param[in]     permType      Duration of the command option.
        //!
        //! @return        Return value indicating success (>=0) or error (<0).
        //! @retval        ERR_OPTION             Data is inaccessible.
        //! @retval        ERR_OPTION_NOT_ACTIVE  Requested command option is not active.
        virtual CmdResult getDataOfOption(const std::string& optName, const IContainer*& optData,
                                          motion::core::cmd::CmdOptPermType permType) const = 0;

        //! @brief  Get the string of all active (pre-selected) command options.
        //!
        //! @return                      Get the string of all active (pre-selected) command options.
        virtual const std::string& getCmdOptString() const = 0;

        /// @brief Increase the version of the given coordinate system
        /// @param[in]  cos    coordinate system, that has been changed (UNDEF means "all")
        virtual void increaseCOSVersion(const GeoVersionScope& cos) = 0;

        /// @brief  Initialize the command option handler.
        ///
        /// This method collects the eternal options with its parameters and activates them.
        ///
        /// @param[in]  cmdOptFactory       The generic command option factory to create the command options.
        /// @param[in]  objAddedTo          Pointer to the motion object the command option handler got added to
        ///
        /// @return                         Return value indicating success (>=0) or error (<0).
        virtual CmdResult init(IGenericCmdOptionFactory* cmdOptFactory, IObj* objAddedTo) = 0;

        /// @brief  Clears the garbage collection of the command option handler.
        ///
        /// This method frees the memory of command options that get pushed into the garbage collection during reset.
        ///
        /// @return                         Return value indicating success (>=0) or error (<0).
        virtual CmdResult gcTrigger() = 0;

        /// @brief Prepare all eternal command options just before setting the system to RUNNING.
        ///
        /// This is called after all validation checks have been done and the system is about to be set to RUNNING.
        /// @return                         Return value indicating success (>=0) or error (<0).
        virtual CmdResult prepareAllEternalCmdOptBeforeRunning() = 0;

        ///@brief Remove an active command option and ignore the exit strategy.
        ///
        ///@param[in]     optName       Name of the command option. This must be the name specified when the command option was inserted.
        ///@return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult removeOptionWithoutExit(const std::string& optName) = 0;

      public: // types
        /// @brief Opaque token representing the active command option handler state.
        /// Contains a virtual destructor so std::shared_ptr can clean it up safely.
        /// This datatype is only public to allow use in the ActiveCmdOptStateHandle type alias.
        /// It is not intended to be used directly or inherit from it, since type safety is not guaranteed.
        struct IActiveCmdOptStateToken
        {
          virtual ~IActiveCmdOptStateToken() noexcept = default;
        };

        /// @brief Owning handle for an active command option handler state.
        using ActiveCmdOptStateHandle = std::shared_ptr<IActiveCmdOptStateToken>;

      public: // methods
        /// @brief Export a deep copy of the current active command option handler state.
        /// @return Opaque owning handle containing the exported state.
        /// The caller is responsible for managing the lifetime of the handle.
        [[nodiscard]] virtual ActiveCmdOptStateHandle exportActiveCmdOptState() const = 0;

        /// @brief Restore a previously exported active command option handler state.
        /// @param[in] state    State to restore. Null handles are ignored.
        ///                     The caller is responsible to parse a compatible handle, e.g. one that was exported from the same command option handler instance.
        /// @return             Return value indicating success (>=0) or error (<0).
        virtual CmdResult restoreActiveCmdOptState(ActiveCmdOptStateHandle state) = 0;

      };

      /// @brief  Create a command option handler.
      ///
      /// @return The created command option handler.
      ICmdOptHandler* createCmdOptHandler();
    }
  }
}
