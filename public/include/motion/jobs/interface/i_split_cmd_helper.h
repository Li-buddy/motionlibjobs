#pragma once
/// @file
///
/// This header file is part of the motion library and defines the interface for the helper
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

#include "motion/jobs/interface/i_insert_cmd_helper.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/defines/cmd_statusdefs.h"
#include "motion/jobs/defines/job_data_defs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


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

      /// @brief This is the interface of the helper class for splitting commands.
      class ISplitCmdHelper
      {

      public: // methods
        /// @brief  Destructor
        virtual ~ISplitCmdHelper() noexcept = default;

        /// @brief Split the parent command into two parts at the given ipoLength
        ///
        /// In detail: create a copy of the parent command and insert it + set intermediate point to split position
        ///
        /// It's assumed, that this method is called by a job in the preparation of the parent command.
        /// The method might return "ERR_NOT_IMPLEMENTED". This means, that the parent command does not support splitting (copy method is not implemented).
        ///
        /// @param[in]  parentCmd                 pointer the the parent command
        /// @param[in]  ipoLengthSplitPos         interpolation length, where to split
        /// @param[out] childCmd                  (OPTIONAL) you can get here a pointer to the newly created child command (second half of the original command)
        /// @param[out] childGeometryInterface    (OPTIONAL) you can get here a pointer to the geometry interface of newly created child command (second half of the original command)
        /// @param[in]  sectId                    (OPTIONAL) sectionID as start section for the child command
        /// @param[in]  setOtherParentID          (OPTIONAL) set the command ID of the other parent command in the inserted command?
        /// @return  cmd result
        virtual CmdResult splitKinCmd(kin::IKinCmd& parentCmd, double ipoLengthSplitPos,
                                      kin::IKinCmd** childCmd=nullptr, const IGeometryReadWritePtr** childGeometryInterface = nullptr,
                                      const job::SectionID sectId = SECTION_ID_UNUSED, bool setOtherParentID = false) = 0;

      };
    }
  }
}


