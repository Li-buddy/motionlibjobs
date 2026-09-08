#pragma once

// ---------------------------------------------------------------------------
//
/// @file
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2021
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements a mockup for a command option.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <memory>
#include <optional>

#include "motion/base/types/i_container.h"
#include "motion/jobs/interface/i_cmd_option.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace test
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

  /// @brief This class implements a mockup for a motion command option.
  class MockCmdOption : public motion::core::cmd::ICmdOption
  {
  public:
    /// @brief Construct a MockCmdOption object.
    /// @param[in] typeId  command option type ID.
    explicit MockCmdOption(const motion::core::cmd::CmdTypeID& typeId=motion::core::cmd::CmdTypeID(motion::core::ObjectType::UNDEFINED, "MockCmdOption")) : m_typeId(typeId)
    {}

    /// @brief Destructor.
    virtual ~MockCmdOption() noexcept = default;

    motion::core::cmd::CmdResult setDuration(motion::core::cmd::CmdOptPermType duration) override
    {
      m_duration =
        (duration == motion::core::cmd::CmdOptPermType::ONCE) ? motion::core::cmd::CmdOptDuration::NEXT_CMD :
        (duration == motion::core::cmd::CmdOptPermType::PERMANENT_ON) ? motion::core::cmd::CmdOptDuration::PERM_CMD :
        motion::core::cmd::CmdOptDuration::NO_CMD;

      return motion::core::cmd::CmdResult::STS_OK;
    }

    motion::core::cmd::CmdOptDuration getDuration() const override
    {
      return m_duration;
    }

    bool isRelevant(size_t /*uniqueCmdId*/) const override
    {
      return true;
    }

    motion::core::cmd::CmdResult addToCommand(motion::core::cmd::ICmd& /*cmd*/, motion::core::job::OptMetaInfo /*optMetaInfo*/) const override
    {
      return motion::core::cmd::CmdResult::STS_OK;
    }

    motion::core::cmd::CmdResult setParameter(const motion::core::IContainer* /*cmdOptValues*/, const motion::core::IObj& /*motionObj*/, motion::core::dia::IDia& /*diagnosis*/) override
    {
      return motion::core::cmd::CmdResult::STS_OK;
    }

    const motion::core::cmd::CmdTypeID& getTypeId() const override
    {
      return m_typeId;
    }

    motion::core::cmd::CmdResult getParameter(const motion::core::IContainer*& /*cmdOptValues*/) override
    {
      return motion::core::cmd::CmdResult::STS_OK;
    }
    const std::string& getActivationString() const override
    {
      return m_activationString;
    }
    void createActivationString() override
    {}

    const motion::core::IContainer* getEternalContainer([[maybe_unused]] motion::core::IObj& motionObj) override
    {
      return m_eternalContainer.get();
    }

    motion::core::cmd::CmdResult prepareStackableCmdOption([[maybe_unused]] motion::core::IObj& motionObj,
                                                           [[maybe_unused]] const motion::core::cmd::ICmdOptHandler& cmdOptHandler,
                                                           [[maybe_unused]] motion::core::IContainer* cmdOptValues,
                                                           [[maybe_unused]] motion::core::cmd::CmdOptPermType& permType,
                                                           [[maybe_unused]] const motion::core::dia::CmdSourceInfo& srcInfo) const override
    {
      return motion::core::cmd::CmdResult::STS_OK;
    }

    motion::core::cmd::CmdOptExitStrategy getCmdOptExitStrategy() override
    {
      return m_cmdOptExitStrategy;
    }

    std::optional<motion::core::cmd::COSVersionIncreaseOnExit> getCOSVersionIncreaseOnExit() const override
    {
      return m_cosVersionIncreaseOnExit;
    }

    /// @brief Define the return value of getDuration.
    /// @param[in] duration  Value which getDuration must return.
    void overrideGetDurationValue(motion::core::cmd::CmdOptDuration duration)
    {
      m_duration = duration;
    }

    /// @brief Define if this command option is eternal with the given parameters of the container.
    /// @param[in] container    Parameters of the eternal command option. Set back to nullptr for a none eternal option.
    void setEternalContainer(std::unique_ptr<motion::core::IContainer>& container)
    {
      m_eternalContainer = std::move(container);
    }

    /// @brief sets the exit strategy for the command option.
    /// @param[in] strategy  exit strategy for the command option.
    void setCmdOptExitStrategy(motion::core::cmd::CmdOptExitStrategy strategy)
    {
      m_cmdOptExitStrategy = strategy;
    }

    /// @brief sets the activation string for the command option.
    /// @param[in] activationString activation string for the command option 
    void setActivationString(const std::string& activationString)
    {
      m_activationString = activationString;
    }

    /// @brief sets the COS version increase which is applied when the command option is deactivated.
    /// @param[in] cosVersionIncrease  affected coordinate system and timing; std::nullopt for no version increase.
    void setCOSVersionIncreaseOnExit(std::optional<motion::core::cmd::COSVersionIncreaseOnExit> cosVersionIncrease)
    {
      m_cosVersionIncreaseOnExit = cosVersionIncrease;
    }

    /// @brief Clone the parameter container of the command option
    /// @return A unique pointer to the cloned parameter container. Ownership of the cloned container is transferred to the caller. The caller is responsible for managing the lifetime of the cloned container.
    std::unique_ptr<motion::core::IContainer> cloneParameterContainer() const override
    {
      return nullptr;
    }

  private:
    motion::core::cmd::CmdOptDuration m_duration {motion::core::cmd::CmdOptDuration::NO_CMD}; ///< Duration setting for this command option.
    const motion::core::cmd::CmdTypeID m_typeId {};                                           ///< command option type ID
    std::string m_activationString {};                                                        ///< activation string for the command option
    std::unique_ptr<motion::core::IContainer> m_eternalContainer {};                          ///< parameter container for a possible eternal option
    motion::core::cmd::CmdOptExitStrategy m_cmdOptExitStrategy {motion::core::cmd::CmdOptExitStrategy::DEFAULT};   ///< exit strategy for command options
    std::optional<motion::core::cmd::COSVersionIncreaseOnExit> m_cosVersionIncreaseOnExit {};                      ///< COS version increase applied on deactivation
  };
}
