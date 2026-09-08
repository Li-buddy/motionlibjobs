#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_cmd.h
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
//! This file is part of the motion library and implements a mockup for a command.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <functional>
#include <string>

#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_axs_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/jobs/mockup/mock_job_datahandler.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace test {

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

  //! @class MockCmd
  //! @brief This class implements a mockup for a motion command.
  class MockCmd : public motion::core::cmd::ICmd
  {
  public:
    //! @brief Constructor
    //! @param[in] id          Command identifier.
    //! @param[in] isBuffered  Whether or not this command is buffered.
    explicit MockCmd(std::uint32_t id=0, bool isBuffered=true): m_id(id), m_isBuffered(isBuffered) {}
    //! @brief Destructor
    virtual ~MockCmd() noexcept = default;

    //! @brief returns ID of command
    //!
    //! @return   command id
    std::uint32_t getID() const { return m_id; }
    motion::core::cmd::CmdResult init(const motion::core::dia::CmdSourceInfo& /*srcInfo*/) override { return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult prepare( motion::core::job::SectionSeq /*requestedPrepLevel*/) override {
      if (m_frame) { m_frame->setCmdState(motion::core::cmd::CmdState::CMD_STATE_PREPARED); }
      m_state = motion::core::cmd::CmdState::CMD_STATE_PREPARED; return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult execute() override {
      if (m_frame) { m_frame->setCmdState(motion::core::cmd::CmdState::CMD_STATE_DONE); }
      m_state = motion::core::cmd::CmdState::CMD_STATE_DONE; return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult executeRecursive() override { return motion::core::cmd::CmdResult::ERR_NOT_IMPLEMENTED; }
    motion::core::cmd::CmdResult checkObjectState( ) override { return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdState getState() override { return m_state; }
    motion::core::cmd::CmdResult setCmdStateInBuffer() override {
      if (m_frame) { m_frame->setCmdState(motion::core::cmd::CmdState::CMD_STATE_IN_BUFFER); }
      m_state = motion::core::cmd::CmdState::CMD_STATE_IN_BUFFER; return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult setCmdStateDone( ) override {
      if (m_frame) { m_frame->setCmdState(motion::core::cmd::CmdState::CMD_STATE_DONE); }
      m_state = motion::core::cmd::CmdState::CMD_STATE_DONE; return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult setCmdStateAborted() override {
      if (m_frame) { m_frame->setCmdState(motion::core::cmd::CmdState::CMD_STATE_ABORTED); }
      m_state = motion::core::cmd::CmdState::CMD_STATE_ABORTED; return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult registerObjInterfaces() override { return motion::core::cmd::CmdResult::ERR_NOK; }
    bool isResetCmd( ) const override { return false; }
    bool isAbortCmd( ) const override { return false; }
    motion::core::job::IJobObject *getJobObject( motion::core::IAmCreatable::IDType /*jobObjectId*/) const override { return nullptr; }
    const char *getPreparationLevel(void) const override { return nullptr; }
    motion::core::job::SectionSeq getPrepLevel() const override { return 1000; }
    motion::core::cmd::CmdResult setPrepLevel(motion::core::job::SectionSeq /*prepLevel*/, std::int32_t /*sectIdOffset*/) override { return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult mayBeDeleted() const override { return m_isBuffered ? motion::core::cmd::CmdResult::STS_OK : motion::core::cmd::CmdResult::ERR_NOK; }
    motion::core::cmd::ICmdFrame* getFrame() const override { return m_frame; }
    void setFrame( motion::core::cmd::ICmdFrame * newFrame ) override { m_frame = newFrame; }
    bool isBuffered() const override { return m_isBuffered; }
    motion::core::cmd::CmdResult setCmdValues( const motion::core::IContainer* /*cmdValues*/, const motion::core::dia::CmdSourceInfo& /*srcInfo*/, ::motion::core::IObj* /*obj*/, bool /*buffered*/) override { return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::job::IJobDataHandler *getJobDataHandler() const override { return const_cast<test::MockJobDataHandler *>(&m_dataHandler); };
    motion::core::cmd::CmdResult addJob(motion::core::job::IJobObject* /*newJob*/) override { return motion::core::cmd::CmdResult::STS_OK; };
    motion::core::cmd::CmdResult isAllowed( ) override { return motion::core::cmd::CmdResult::STS_OK; };
    std::vector<std::string> getJobObjectStrings( ) const override { return {}; }
    const std::vector<motion::core::job::IJobObject*> &getJobObjectVec() const override { return m_jobObj; }
    motion::core::cmd::axs::IAxsCmd *toIAxsCmd() override { return nullptr; }
    const motion::core::cmd::axs::IAxsCmd *toIAxsCmd() const override { return nullptr; }
    motion::core::cmd::kin::IKinCmd *toIKinCmd() override { return nullptr; }
    const motion::core::cmd::kin::IKinCmd *toIKinCmd() const override { return nullptr; }
    virtual motion::core::cmd::CmdResult onCmdExit() override { return motion::core::cmd::CmdResult::STS_OK; }
    virtual motion::core::cmd::CmdResult onCmdActivate() override { return motion::core::cmd::CmdResult::STS_OK; }
    bool isAdditional() const override { return m_additionalCmd; }
    motion::core::cmd::CmdResult additionalExecute() override {
      if (m_frame) { m_frame->setCmdState(motion::core::cmd::CmdState::CMD_STATE_DONE); }
      m_state = motion::core::cmd::CmdState::CMD_STATE_DONE; return motion::core::cmd::CmdResult::STS_OK; }
    const char *getCmdName() const override { return "MockCmd"; }
    size_t getUniqueTypeId() const final {return std::hash<std::string>{}(getCmdName());}
    void setRecursiveCall() override { m_recursiveCall = true; };
    bool isRecursiveCall() const override { return m_recursiveCall; };
    const std::string& getCmdOptString() const override { return m_cmdOptString; }
    void setCmdOptString(const std::string& cmdOptStr) override { m_cmdOptString = cmdOptStr; }
    void onCmdStateChanged(const motion::core::cmd::ICmdFrame& /*cmdFrame*/, motion::core::cmd::CmdState /*oldState*/) override {};
    std::uint32_t getCmdSlotID() const override { return motion::core::cmd::ADD_CMD_SLOT_INVALID; }
    motion::core::job::IJobObject *getJobObjectWithIndex( motion::core::IAmCreatable::IDType /*jobObjectId*/, std::uint32_t /*index*/ ) const override { return nullptr; }
    std::unique_ptr<motion::core::IContainer> cloneParameterContainer() const override { return nullptr; }

    // ----------------------------- Test methods ---------------------------------

    //! @brief Mock function to test states of command
    //! @param[in]  newState    new state to be set.
    //! @return     Command OK.
    motion::core::cmd::CmdResult setState(motion::core::cmd::CmdState newState) { m_state = newState; return motion::core::cmd::CmdResult::STS_OK; }

    //! @brief Mock function to return state name as wstring.
    //! @return     state name in wstring format.
    std::wstring getStateName()
    {
      switch ( m_state )
      {
        case motion::core::cmd::CmdState::CMD_STATE_CREATED: return L"created";
        case motion::core::cmd::CmdState::CMD_STATE_IN_BUFFER: return L"inBuffer";
        case motion::core::cmd::CmdState::CMD_STATE_PREPARED: return L"prepared";
        case motion::core::cmd::CmdState::CMD_STATE_ACTIVE: return L"active";
        case motion::core::cmd::CmdState::CMD_STATE_DONE: return L"done";
        case motion::core::cmd::CmdState::CMD_STATE_ABORTED:
        case motion::core::cmd::CmdState::CMD_STATE_OUTDATED:
        default:
          return L"error";
      }
    }

  protected:
    std::uint32_t m_id{0};                                                                        ///< ID of the command
    bool m_isBuffered{ true };                                                               ///< is command in buffered mode?
    bool m_additionalCmd{ false };                                                           ///< is this an additional command?
    bool m_recursiveCall{ false };                                                           ///< command is called recursive (blending)
    std::string m_cmdOptString{};                                                            ///< string with all command options, that were active when this command was added
    motion::core::cmd::CmdState m_state{ motion::core::cmd::CmdState::CMD_STATE_CREATED };   ///< state of command
    motion::core::cmd::ICmdFrame *m_frame{};                                                 ///< Pointer to the frame that contains this command
    test::MockJobList m_preparationJoblist;                                                  ///< Preparation job list (mockup)
    test::MockJobDataHandler m_dataHandler;                                                  ///< Job data handler (mockup)
    std::vector<motion::core::job::IJobObject*> m_jobObj{};                                  ///< Job object vector (mockup)
  };
}
