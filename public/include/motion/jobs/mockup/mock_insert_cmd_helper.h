#pragma once

/// @file
///
/// This file is part of the motion library and implements the mockup for
/// the insert commands helper.
///
/// @copyright (C) 2021 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

// Interfaces
#include "motion/jobs/interface/i_insert_cmd_helper.h"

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

  /// @brief This class implements a mockup for the insert command helper.
  class MockInsertCmdHelper : public motion::core::cmd::IInsertCmdHelper
  {

  public: // methods
    /// @brief  Constructor
    MockInsertCmdHelper() = default;

    /// @brief  Destructor
    virtual ~MockInsertCmdHelper() noexcept = default;

    motion::core::cmd::CmdResult insertNewKinCmd(const motion::core::cmd::ICmd* /*parentCmd*/, motion::core::cmd::kin::KinCmdType /*cmdType*/,
                                                 const motion::core::IContainer& /*cmdDataContainer*/, const motion::core::cmd::kin::IKinCmd** /*kinCmd*/ = nullptr,
                                                 const motion::core::IGeometryReadWritePtr** /*pathGeometryInterface*/ = nullptr,
                                                 const motion::core::job::SectionID /*sectId*/ = motion::core::cmd::SECTION_ID_UNUSED,
                                                 bool /*setOtherParentID*/ = false) override
    {
      return motion::core::cmd::CmdResult::STS_OK;
    }

    motion::core::cmd::CmdResult insertNewAxsCmd(const motion::core::cmd::ICmd* /*parentCmd*/, motion::core::cmd::axs::AxsCmdType /*cmdType*/,
                                                 const motion::core::IContainer& /*cmdDataContainer*/, const motion::core::cmd::axs::IAxsCmd** /*axsCmd*/ = nullptr,
                                                 const motion::core::IGeometryReadWritePtr** /*pathGeometryInterface*/ = nullptr,
                                                 const motion::core::job::SectionID /*sectId*/ = motion::core::cmd::SECTION_ID_UNUSED,
                                                 bool /*setOtherParentID*/ = false) override
    {
      return motion::core::cmd::CmdResult::STS_OK;
    }

    void enablePreCornerMarking(bool /*enable*/) override { }

    bool isPreCornerMarkingEnabled() const override {return false;}

  };
}
