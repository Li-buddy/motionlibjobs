#pragma once

// ---------------------------------------------------------------------------
//
/// @file       i_cmd_option.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2019
//
// ---------------------------------------------------------------------------
//
/// This interface defines the command option.
/// A command option generates job objects that get attached to a command.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <optional>

#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/defines/cmd_defs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IContainer;
    class IObj;
    enum class MotionResult : std::uint32_t;

    namespace cmd
    {
      class ICmdOptHandler;
    }
    namespace dia
    {
      class IDia;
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
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @class ICmdOption
      /// The interface of the command option parametrizes the option.
      class ICmdOption
      {
      public: // methods

        /// @brief Destructor
        virtual ~ICmdOption() noexcept = default;

        /// @brief  Set the duration for the command option.
        ///
        /// The implementation must be such, that getDuration must return a CmdOptDuration value
        /// for the given CmdOptPermType value if the function succeeds. Note that for CmdOptPermType::ONCE
        /// different values of CmdOptDuration can be returned.
        ///
        /// @param[in]  duration    Duration of the command option.
        ///
        /// @return Success or failure status code.
        virtual CmdResult setDuration(CmdOptPermType duration) = 0;

        /// @brief  Retrieve the actual duration of this command option.
        ///
        ///
        /// The implementation should use the specified CmdOptPermType value by the call to setDuration, and
        /// return its applicable converted CmdOptDuration value.
        ///
        /// @return The command option duration.
        virtual CmdOptDuration getDuration() const = 0;

        /// @brief  Check if this command option is relevant for the given command.
        ///
        /// @param[in]  uniqueCmdId   The command.
        ///
        /// @retval     true          This command option can be used in combination with the given command.
        /// @retval     false         This command option can not be used in combination with the given command.
        virtual bool isRelevant(size_t uniqueCmdId) const = 0;

        /// @brief  Add this command option to the given command.
        ///
        /// @param[in]  cmd           The command to add this command option to.
        /// @param[in]  optMetaInfo   Context of this command option.
        ///
        /// @return     Success or error.
        virtual CmdResult addToCommand(ICmd& cmd, job::OptMetaInfo optMetaInfo) const = 0;

        /// @brief  Set the command option data.
        ///
        /// @param[in] cmdOptValues  Parameters to be used.
        /// @param[in] motionObj     The motion object on which this command option will be applied.
        /// @param[in] diagnosis     Diagnosis structure to be filled on error.
        ///
        /// @return    Success or error.
        virtual CmdResult setParameter(const IContainer* cmdOptValues, const IObj& motionObj, dia::IDia& diagnosis) = 0;

        /// @brief  Get the command option data. Only implemented by necessary command options.
        ///
        /// @param[out] cmdOptValues  pointer to the parameters of the command option.
        ///
        /// @return    Success or error.
        /// @retval    ERR_OPTION     The function is not implemented.
        virtual CmdResult getParameter(const IContainer*& cmdOptValues) = 0;

        /// @brief Create the command option activation string.
        virtual void createActivationString() = 0;

        /// @brief Get the command option activation string.
        ///
        /// @return The command option string and parameters.
        virtual const std::string& getActivationString() const = 0;

        /// @brief Get the command option identifier.
        ///
        /// @return The type id of this command option.
        virtual const CmdTypeID& getTypeId() const = 0;

        /// @brief  Check if this command option should run eternally with the given parameters.
        /// 
        /// Only implemented by necessary command options. This is called just befor the system is set to RUNNING.
        /// All initialization and validation checks have been done here.
        ///
        /// @param[in] motionObj  The motion object on which this command option will be applied.
        /// @return Pointer to the parameters of the eternal command option.
        virtual const IContainer* getEternalContainer([[maybe_unused]] motion::core::IObj& motionObj) = 0;

        /// @brief Interface for stackable command options to modify the parameter container.
        ///
        /// @param[in]     motionObj      The motion object on which this command option will be applied.
        /// @param[in]     cmdOptHandler  Command option handler; can be used to get the active command options (including their parameters).
        /// @param[in,out] cmdOptValues   The parameter container of the new commanded command option (content of the container can be modified).
        /// @param[in,out] permType       Duration of the command option; can be modified by the command option.
        /// @param[in]     srcInfo        Diagnostics source information.
        ///
        /// @retval STS_OK on success.
        /// @retval ERR_*  an error occurred, the (de)activation call from the command interface for motion.core will be aborted and fail.
        virtual CmdResult prepareStackableCmdOption(motion::core::IObj& motionObj, const ICmdOptHandler& cmdOptHandler,
                                                    IContainer* cmdOptValues, CmdOptPermType& permType,
                                                    const motion::core::dia::CmdSourceInfo& srcInfo) const = 0;

        /// @brief gets the exit strategy of the command option
        /// @return the exit strategy of the command option
        virtual CmdOptExitStrategy getCmdOptExitStrategy() = 0;

        /// @brief Get the description of the COS version increase when this command option is deactivated.
        ///
        /// Only implemented by necessary command options.
        /// Note: COSVersionIncreaseTiming::BEFORE_EXIT is only evaluated for permanent command options,
        /// since ONCE command options do not have an exit strategy.
        ///
        /// @return The affected coordinate system and the point in time, or std::nullopt if no version increase is required.
        virtual std::optional<COSVersionIncreaseOnExit> getCOSVersionIncreaseOnExit() const = 0;

        /// @brief Clone the parameter container of the command option
        /// @return A unique pointer to the cloned parameter container. Ownership of the cloned container is transferred to the caller. The caller is responsible for managing the lifetime of the cloned container.
        virtual std::unique_ptr<IContainer> cloneParameterContainer() const = 0;
      };
    }
  }
}
