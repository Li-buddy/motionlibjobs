#pragma once

/// @file
///
/// @brief This file is part of the motion library and implements a mockup for a ASUB command buffer.
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include "motion/jobs/interface/i_asub_cmd_buffer.h"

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
      
  //! @class MockAsubCmdBuffer
  //! This is the mockup for the ASUB command buffer.
  class MockAsubCmdBuffer : public motion::core::cmd::IAsubCmdBuffer
  {
  public: // methods
    /// @brief Destructor
    virtual ~MockAsubCmdBuffer() noexcept = default;

    virtual motion::core::cmd::ICmdFrame* getOldestCmd(motion::core::cmd::CmdBufferInstance /*instance*/) const override { return m_oldestCmd; }
    virtual motion::core::cmd::ICmdFrame* getNewestCmd(motion::core::cmd::CmdBufferInstance /*instance*/) const override { return m_newestCmd; }
    virtual void moveFromStandardToStorage() override {}
    virtual void addCommandToPreparationInWorkBuffer(motion::core::cmd::ICmdFrame& /*cmdFrame*/) override {}
    virtual void pushFromWorkToGarbage(motion::core::cmd::ICmdFrame& /*firstCmdToBeRemoved*/) override {}
    virtual void moveFromWorkToFrontOfStandard() override {}
    virtual void clearWorkAndStorageToGarbage() override {}
    virtual motion::core::cmd::CmdResult addCommandToPreparation(motion::core::cmd::ICmd* /*command*/, motion::core::cmd::CmdBufferMode /*mode*/) override { return m_returnResult; }

    motion::core::cmd::ICmdFrame* m_oldestCmd{nullptr};    ///< oldest cmd frame
    motion::core::cmd::ICmdFrame* m_newestCmd{nullptr};    ///< newest cmd frame
    private:
      motion::core::cmd::CmdResult m_returnResult {motion::core::cmd::CmdResult::STS_OK};   ///< return value for the methods
  };
}
