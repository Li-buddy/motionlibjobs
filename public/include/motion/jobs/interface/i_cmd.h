#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_cmd.h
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
//! of all commands.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <vector>

// Interfaces
#include "motion/base/interface/i_am_creatable.h"

// Defines
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/cmd_statusdefs.h"



// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IContainer;
    class IObj;

    namespace cmd
    {
      class ICmdFrame;

      namespace axs
      {
        class IAxsCmd;
      }
      namespace kin
      {
        class IKinCmd;
      }
    }
    namespace dia
    {
      struct CmdSourceInfo;
    }
    namespace job
    {
      class IJobDataHandler;
      class IJobObject;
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

      //! @class ICmd
      //! This is the interface for all commands.
      class ICmd
      {
      public: // methods
        virtual ~ICmd() noexcept = default;

        //! @brief This method initializes the command.
        //!
        //! This method initializes the input parameters of a command.
        //!
        //! @param[in]     srcInfo       Source info for diagnosis messages
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult init(const dia::CmdSourceInfo &srcInfo) = 0;
        //! @brief This method prepares the command.
        //!
        //! This method prepares the command in non real time.
        //!
        //! @param[in]  requestedPrepLevel    preparation to this section is requested
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult prepare(job::SectionSeq requestedPrepLevel) = 0;

        //! @brief This method executes the command.
        //!
        //! This method executes the command in real time context.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult execute() = 0;

        //! @brief This method runs execute of the command in a recursive call (from the execution of an other command, e.g. for blending).
        //!
        //! This method executes the command in real time context.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult executeRecursive() = 0;

        //! @brief This method is called in the determine state function.
        //!
        //! This method is called in real time context.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult checkObjectState() = 0;

        //! @brief This method gets the command state.
        //!
        //! This method gets the current state of the command.
        //!
        //! @return                      Current command state.
        virtual CmdState getState() = 0;

        //! @brief This method sets the command state to inBuffer (ready for preparation).
        //!
        //! This method checks if switching the command state to inBuffer is allowed and
        //! switches the state accordingly.
        //!
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult setCmdStateInBuffer() = 0;

        //! @brief This method sets the command state to done.
        //!
        //! @return        Return value         Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
        virtual CmdResult setCmdStateDone() = 0;

        //! @brief This method sets the command state to aborted.
        //!
        //! @return        Return value         Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
        virtual CmdResult setCmdStateAborted( ) = 0;

        //! @brief Returns if the command may be deleted.
        //!
        //! @return   Return value indicating that the command may be deleted (CMD_OK) or not (CMD_NOK).
        virtual CmdResult mayBeDeleted() const = 0;

        //! @brief This method returns the pointer to the ICmdFrame that contains this command.
        //!
        //! This method returns the pointer to the ICmdFrame in which the ICmd is a member.
        //!
        //! @return   Returns the pointer to the frame.
        virtual ICmdFrame* getFrame() const = 0;

        //! @brief This method sets the pointer to the ICmdFrame that should contain this command.
        //!
        //! This method initializes the input parameters of a command.
        //!
        //! @param[in]     newFrame         Pointer to the frame.
        virtual void setFrame(ICmdFrame* newFrame) = 0;

        //! @brief This method gets if the command is in buffered mode.
        //! @return             true, if buffered command
        virtual bool isBuffered() const = 0;

        //! @brief Return, if the command may be commanded now (only for non-buffered commands)
        //! @return     Returns the command type
        virtual CmdResult isAllowed( ) = 0;

        //! @brief This method sets the command motion values.
        //!
        //! The motion values need to be set before calling activateCmd().
        //!
        //! @param[in]     cmdValues     Pointer to input data
        //! @param[in]     srcInfo       Source info for diagnosis messages
        //! @param[in]     obj           Motion object, that gets the command
        //! @param[in]     buffered      is this a buffered command?
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult setCmdValues(const IContainer* cmdValues, const dia::CmdSourceInfo& srcInfo, ::motion::core::IObj* obj, bool buffered) = 0;

        //! @brief get access to the job data handler of this command
        //!
        //! when added to an object, e.g. config data, state data, .. of its object is accessible here.
        //! also cmd data is readable if setCmdValues was called.
        //!
        //! @return access to the job data handler of this command (is never nullptr)
        virtual job::IJobDataHandler *getJobDataHandler() const = 0;

        //! @brief Register object interfaces at the job data handler.
        //!
        //! This method is called after the cmd was added to an object and registers the objects
        //! state, config and statemachine interfaces as inputs at the job data handler of the command.
        //!
        //! @return   Return value indicating that the interfaces are registered successfully (CMD_OK) or not (CMD_NOK).
        virtual CmdResult registerObjInterfaces( ) = 0;

        //! @brief This method adds a job object to this command.
        //!
        //! The external job needs to be added before initializing the command, thus the the job get registered.
        //!
        //! @param[in]     newJob        Pointer to new job
        //! @return                      Return value indicating success (>=0) or error (<0).
        virtual CmdResult addJob(job::IJobObject* newJob) = 0;

        //! @brief Returns, if this command is a reset command
        //! @return   Returns, if this command is a reset command
        virtual bool isResetCmd() const = 0;

        //! @brief Returns, if this command is an abort command
        //! @return   Returns, if this command is an abort command
        virtual bool isAbortCmd() const = 0;

        //! @brief Set the information that the command execution is called recursive (blending: older command)
        virtual void setRecursiveCall() = 0;

        //! @brief Returns the information that the command execution is called recursive (blending: older command)
        //! @retval true  The command execution is called recursively.
        //! @retval false The command execution is not called recursively.
        virtual bool isRecursiveCall() const = 0;

        //! @brief Returns a vector of job object strings, that can be shown in a user front end
        //! @return a vector of job object strings, that can be shown in a user front end
        virtual std::vector<std::string> getJobObjectStrings( ) const = 0;

        //! @brief Get access to a job object, that is in the command
        //! @param[in]   jobObjectId     ID of the job object
        //! @return access to a job object, that is in the command or nullptr
        virtual job::IJobObject *getJobObject( IAmCreatable::IDType jobObjectId ) const = 0;

        //! @brief Get the preparation level of this command (this is the last Section, that was successful prepared or nullptr when none was prepared so far)
        //! @return the name of the last Section, that was successful prepared or nullptr or "LAST_SECTION_FINISHED" when all sections are prepared
        virtual const char* getPreparationLevel() const = 0;

        //! @brief Get the preparation level of this command (this is the last Section, that was successful prepared or NO_SECTION_FINISHED, when not started to prepare anything; or LAST_SECTION_FINISHED when whole preparation is done)
        //! @return the preparation level of this command
        virtual job::SectionSeq getPrepLevel() const = 0;

        //! @brief cast this command to an IAxsCmd
        //! @return The axis command interface.
        virtual axs::IAxsCmd *toIAxsCmd() = 0;

        //! @brief cast this command to an const IAxsCmd
        //! @return The axis command interface.
        virtual const axs::IAxsCmd *toIAxsCmd() const = 0;

        //! @brief cast this command to an IKinCmd.
        //! @return The kinematics command interface.
        virtual kin::IKinCmd *toIKinCmd() = 0;

        //! @brief cast this command to an const IKinCmd
        //! @return The kinematics command interface.
        virtual const kin::IKinCmd *toIKinCmd() const = 0;

        //! @brief reset the additional command specific settings
        //! This is just relevant for additional commands e.g. interrupt/continue
        //! @return   Returns the result of the operation (ok or notOk)
        virtual CmdResult onCmdExit() = 0;

        //! @brief set the additional command specific settings before running
        //! This is just relevant for additional commands e.g. interrupt/continue
        //! @return   Returns the result of the operation (ok or notOk)
        virtual CmdResult onCmdActivate() = 0;

        //! @brief returns the information that the command is an additional one
        //! @return   true: command is additional
        virtual bool isAdditional() const = 0;

        //! @brief Additional execution for special commands which run in additional execution.
        //!
        //! @return     Result of additional execution.
        virtual CmdResult additionalExecute() = 0;

        //! @brief get the name of the command (for diagnosis messages)
        //! @return the name of the command (for diagnosis messages)
        virtual const char *getCmdName() const = 0;

        //! @brief returns a unique id which defines the command class type.
        //!
        //! @return     A unique number which represents the command type.
        virtual  size_t getUniqueTypeId() const = 0;

        //! @brief returns the string with all command options, that were active when this command was added
        //!
        //! @return     the string with all command options, that were active when this command was added
        virtual const std::string& getCmdOptString() const = 0;

        //! @brief sets the string with all command options, that were active when this command was added
        //!
        //! @param[in]  cmdOptStr   the string with all command options, that were active when this command was added
        virtual void setCmdOptString(const std::string& cmdOptStr) = 0;

        /// @brief Get access to the vector with job objects, that is in the command
        /// @return const reference to the vector with job objects, that is in the command
        virtual const std::vector<job::IJobObject*>& getJobObjectVec() const = 0;

        /// @brief Callback to receive command state changes.
        /// 
        /// A command execution uses a command frame object to keep the command state and an identifier that
        /// identifies this execution (a call to the command). Because non-buffered commands use one single
        /// instance of its command object, each call to the command will create a command frame, but will not
        /// have a new instance of the command. The single instance of the command object will select this new
        /// frame, which can be retrieved by getFrame(). However, the previous frame might still send state changes.
        /// This is especially relevant for handling state changes to CMD_STATE_ABORTED and
        /// CMD_STATE_DONE for non-buffered commands.
        /// 
        /// @param cmdFrame The command frame that changed its command state. The new state can be retrieved
        ///                 by cmdFrame.getCmdState(). Note that for non-buffered commands this might be a different
        ///                 frame than getFrame() returns. The implementation should use cmdFrame in order to
        ///                 determine which command execution actually made the state change.
        ///                 
        /// @param oldState The previous command state of cmdFrame.
        virtual void onCmdStateChanged(const ICmdFrame& cmdFrame, CmdState oldState) = 0;

        /// @brief Set the preparation level of this command
        /// @param[in]   prepLevel     Preparation level
        /// @param[in]   sectIdOffset  section ID offset respect to the section ID of the preparation level. Positive value set the section ID behind and negative value before the preparation level.  
        /// @return                    Return value         Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
        virtual CmdResult setPrepLevel(job::SectionSeq prepLevel, std::int32_t sectIdOffset) = 0;

        /// @brief Get the slot id of additional command
        /// @return                    Slot id of additional command, otherwise return motion::core::cmd::ADD_CMD_SLOT_INVALID
        virtual std::uint32_t getCmdSlotID() const = 0;

        /// @brief Get access to a specific job object, that is in the command, if we have different job objects with the same ID.
        /// @param[in]   jobObjectId     ID of the job object
        /// @param[in]   index           Index of the job object
        /// @return access to a job object, that is in the command or nullptr
        virtual job::IJobObject* getJobObjectWithIndex(IAmCreatable::IDType jobObjectId, std::uint32_t index) const = 0;

        /// @brief Clone the parameter container of the command
        /// @return A unique pointer to the cloned parameter container. Ownership of the cloned container is transferred to the caller. The caller is responsible for managing the lifetime of the cloned container.
        virtual std::unique_ptr<IContainer> cloneParameterContainer() const = 0;
      };
    }
  }
}
