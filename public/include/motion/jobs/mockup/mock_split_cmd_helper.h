#pragma once
/// @file
///
/// This header file is part of the motion library and implements a mockup for the helper
/// class for splitting a command on a given position (in detail: create a copy of the parent command
/// and insert it + set intermediate point to split position).
///
/// @copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_split_cmd_helper.h"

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

  /// @brief This is the mockup of the helper class for splitting commands.
  class MockSplitCmdHelper : public ::motion::core::cmd::ISplitCmdHelper
  {

  public: // methods
    /// @brief  Destructor
    virtual ~MockSplitCmdHelper() noexcept = default;

    ::motion::core::cmd::CmdResult splitKinCmd(::motion::core::cmd::kin::IKinCmd& /*parentCmd*/, double /*ipoLengthSplitPos*/,
                                               ::motion::core::cmd::kin::IKinCmd** childCmd = nullptr,
                                               const ::motion::core::IGeometryReadWritePtr** childGeometryInterface = nullptr,
                                               const ::motion::core::job::SectionID /*sectId*/ = ::motion::core::cmd::SECTION_ID_UNUSED, bool /*setOtherParentID*/ = false)
    {
      if (childCmd) { *childCmd = m_childCmd; }
      if (childGeometryInterface) { *childGeometryInterface = m_childGeometryInterface; }
      return m_result;
    }

    /// @brief Set a new result for splitKinCmd() method
    /// @param[in] result                   new result for splitKinCmd() method
    /// @param[in] childCmd                 pointer, that is returned by splitKinCmd() method for the child command (when requested)
    /// @param[in] childGeometryInterface   pointer, that is returned by splitKinCmd() method for the child command geometry interface (when requested)
    void setResultValues(::motion::core::cmd::CmdResult result, ::motion::core::cmd::kin::IKinCmd* childCmd = nullptr,
                         const ::motion::core::IGeometryReadWritePtr* childGeometryInterface = nullptr)
    {
      m_result = result;
      m_childCmd = childCmd;
      m_childGeometryInterface = childGeometryInterface;
    }

  private: // members

    ::motion::core::cmd::CmdResult m_result {::motion::core::cmd::CmdResult::STS_OK};   ///< returned command result
    ::motion::core::cmd::kin::IKinCmd* m_childCmd {};                                   ///< returned child command
    const ::motion::core::IGeometryReadWritePtr* m_childGeometryInterface {};           ///< returned child geometry interface

  };
}
