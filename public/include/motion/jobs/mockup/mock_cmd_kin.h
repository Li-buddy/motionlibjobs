#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_cmd_kin.h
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
//! This file is part of the motion library and implements a mockup for a kinematics command.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <string>

#include "mock_cmd.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/mockup/mock_pre_corner.h"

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

  //! @brief This class implements a mockup for a motion command.
  class MockCmdKin : public motion::core::cmd::kin::IKinCmd, public MockCmd
  {
  public:
    //! @brief Constructor
    //! @param[in] type  Type of kinematic command.
    explicit MockCmdKin( motion::core::cmd::kin::KinCmdType type = motion::core::cmd::kin::KinCmdType::KIN_CMD_MOVE_ABS ) : m_cmdType( type ), m_preCorner( this ) {}
    //! @brief Destructor
    virtual ~MockCmdKin() noexcept = default;

    bool isBuffered() const override { return true; };
    motion::core::cmd::CmdResult registerObjInterfaces() override { return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::kin::KinCmdType getCmdType() const override { return m_cmdType; }
    bool isResetCmd( ) const override { return ::motion::core::cmd::kin::KinCmdType::KIN_CMD_RESET == m_cmdType; }
    motion::core::job::JobResult runGeometryJobList(double /*length*/) override { return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult runBwdTrafoJobList(const motion::core::cmd::KinPose &inputPos, motion::core::cmd::KinPose &outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override { outputPos = inputPos; return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult runBwdTrafoJobListWithAddData(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, const motion::core::job::AdditionalDataForTrafoJobList& /*addData*/, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override { outputPos = inputPos; return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult runBwdTrafoJobListFullCap(const motion::core::cmd::KinPose &inputPos, motion::core::cmd::KinPose &outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::PCS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override { outputPos = inputPos; return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose &inputPos, motion::core::cmd::KinPose &outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override { outputPos = inputPos; return motion::core::job::JobResult::STS_OK; }
    motion::core::job::JobResult runFwdTrafoJobListFullCap(const motion::core::cmd::KinPose &inputPos, motion::core::cmd::KinPose &outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override { outputPos = inputPos; return motion::core::job::JobResult::STS_OK; }
    motion::core::cmd::CmdResult additionalExecute( ) override { return motion::core::cmd::CmdResult::STS_OK; };
    motion::core::cmd::ICmd *toICmd() override { return static_cast<MockCmd*>(this); }
    const motion::core::cmd::ICmd *toICmd() const override { return static_cast<const MockCmd*>(this); }
    motion::core::cmd::kin::IKinCmd *toIKinCmd() override { return static_cast<MockCmdKin*>(this); }
    const motion::core::cmd::kin::IKinCmd *toIKinCmd() const override { return static_cast<const MockCmdKin*>(this); }
    const char *getCmdName() const override { return kinCmdTypeTostring(m_cmdType); }
    motion::core::job::SectionID getGeometryJobListStart() const override { return motion::core::job::SectionID(); }
    motion::core::job::JobResult runGeometryJobListReentrant(double /*length*/, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::ACS) override { outputPos = motion::core::cmd::KinPose(); return motion::core::job::JobResult::STS_OK;}
    const motion::core::cmd::kin::COSChangeCounter& getCOSChangeCounter() const override { return m_cosCounter; }
    void setCOSChangeCounter(const motion::core::cmd::kin::COSChangeCounter& cosCounter) override { m_cosCounter = cosCounter; }
    motion::core::job::JobResult runInsertCmdInitJobList() override { return motion::core::job::JobResult::STS_OK; }
    motion::core::cmd::CmdResult createCopyWithCmdData(motion::core::cmd::kin::IKinCmd*& newCmd) const override { newCmd = nullptr; return motion::core::cmd::CmdResult::ERR_NOT_IMPLEMENTED; };
    void setCmdFlag(::motion::core::cmd::kin::CmdFlag flag, bool value) override { m_cmdFlags[static_cast<std::size_t>(flag)] = value; }
    bool getCmdFlag(::motion::core::cmd::kin::CmdFlag flag) const override { return m_cmdFlags[static_cast<std::size_t>(flag)]; }
    void setInterpreterData(const char* data) override { m_interpreterData = data ? data : ""; }
    const std::string& getInterpreterData() const override { return m_interpreterData; }
    motion::core::cmd::CmdResult addCmdOptForASUB(const motion::core::cmd::kin::ReCommandCmdOptFct& /*reCommandCmdOptFct*/) override {return motion::core::cmd::CmdResult::STS_OK;}
    motion::core::cmd::CmdResult reCommandCmdOptsForASUB(const std::string& /*kinName*/) override {return motion::core::cmd::CmdResult::STS_OK;}
    motion::core::cmd::CmdResult copyCmdOptsForASUB(const motion::core::cmd::kin::IKinCmd& /*origCmd*/) override {return motion::core::cmd::CmdResult::STS_OK;}
    motion::core::cmd::CmdResult insertCmdOptBackupRef(motion::core::cmd::ICmdOptHandler* /*optHandler*/) override { return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::CmdResult getCmdOptBackupRef(motion::core::cmd::ICmdOptHandler::ActiveCmdOptStateHandle& /*cmdOptBackup*/) const override { return motion::core::cmd::CmdResult::STS_OK; }
    motion::core::cmd::kin::IPreCorner& getPreCorner() override { return m_preCorner; }
    const motion::core::cmd::kin::IPreCorner& getPreCorner() const override { return m_preCorner; }

    std::array<bool, ::motion::core::cmd::kin::NUMBER_OF_CMD_FLAGS> m_cmdFlags{false}; ///< Flags for the command

  protected: // data

    motion::core::cmd::kin::KinCmdType m_cmdType = motion::core::cmd::kin::KinCmdType::KIN_CMD_UNDEF;     //!< Type of the command
    motion::core::cmd::kin::COSChangeCounter m_cosCounter {};                                             //!< coordinate system change counters
    std::string m_interpreterData;                                                                        //!< interpreter data for the command
    MockPreCorner m_preCorner;                                                                            ///< mock for the pre-corner interface
  };
}
