#pragma once

/// @file
///
/// This file is part of the motion library and implements the interface for
/// the insert commands helper class.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/display/IAX/Decision+Motion+55+-+create+inserted+commands">https://inside-docupedia.bosch.com/confluence/display/IAX/Decision+Motion+55+-+create+inserted+commands</a>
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
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_axs_cmd.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"

// Defines
#include "motion/jobs/defines/cmd_statusdefs.h"
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/job_defs.h"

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
      constexpr job::SectionID SECTION_ID_UNUSED = static_cast<job::SectionID>(-1);     ///< signals that the section ID is determined internally
      constexpr std::uint32_t MAX_SUB_CMD_ID = 0x80000000;                              ///< maximum cmd sub id 
      constexpr std::uint32_t SUB_CMD_ID_OF_BASE_PARENT_CMD = MAX_SUB_CMD_ID >> 2;      ///< sub cmd id of the orignal programmed command 
      constexpr std::uint64_t NO_SET = 0;                                               ///< sub cmd ids for commands that are neither parent commands nor inserted 
      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------

      /// @brief Checks if the command is an inserted command
      /// @param subCmdId    sub cmd ID of the command
      /// @return true -> inserted command, else original commanded command
      inline bool isInsertCmd(std::uint64_t subCmdId)
      {
        return (subCmdId != cmd::NO_SET) && (subCmdId != SUB_CMD_ID_OF_BASE_PARENT_CMD);
      };


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This is the interface for the insert commands helper class.
      class IInsertCmdHelper
      {

      public: // methods
        /// @brief  Constructor
        IInsertCmdHelper() = default;

        /// @brief  Destructor
        virtual ~IInsertCmdHelper() noexcept = default;

        /// @brief create an insert kinematics command
        /// @param[in] parentCmd   pointer of the parent command
        /// @param[in] cmdType     type of kinematics command for the insert command
        /// @param[in] cmdDataContainer   container with kin cmd values
        /// @param[out] kinCmd     (optional)pointer to a pointer of a kinematics command,
        ///                        the caller don't get the ownership of the new command, it's not allwed to delete the command
        /// @param[out] pathGeometryInterface (optional) pointer to a pointer of the path geometry interface
        /// @param[in]  sectId     (optional) sectionID as start section for the insert command
        /// @param[in]  setOtherParentID  (optional) set the command ID of the other parent command in the inserted command?
        /// @return  cmd result
        virtual CmdResult insertNewKinCmd(const cmd::ICmd* parentCmd, cmd::kin::KinCmdType cmdType, const motion::core::IContainer& cmdDataContainer,
                                          const cmd::kin::IKinCmd** kinCmd = nullptr, const IGeometryReadWritePtr** pathGeometryInterface = nullptr, const job::SectionID sectId = SECTION_ID_UNUSED,
                                          bool setOtherParentID = false) = 0;

        /// @brief create an insert axis command
        /// @param[in] parentCmd   pointer of the parent command
        /// @param[in] cmdType     type of axis command for the insert command
        /// @param[in] cmdDataContainer   container with axs cmd values
        /// @param[out] axsCmd     (optional)pointer to a pointer of an axis command
        ///                        the caller don't get the ownership of the new command, it's not allwed to delete the command
        /// @param[out] pathGeometryInterface (optional)pointer to a pointer of the path geometry interface
        /// @param[in]  sectId     (optional) sectionID as start section for the insert command
        /// @param[in]  setOtherParentID  (optional) set the command ID of the other parent command in the inserted command?
        /// @return  cmd result
        virtual CmdResult insertNewAxsCmd(const cmd::ICmd* parentCmd, cmd::axs::AxsCmdType cmdType, const motion::core::IContainer& cmdDataContainer,
                                          const cmd::axs::IAxsCmd** axsCmd = nullptr, const IGeometryReadWritePtr** pathGeometryInterface = nullptr, const job::SectionID sectId = SECTION_ID_UNUSED,
                                          bool setOtherParentID = false) = 0;


        /// @brief Enable/disable marking pre-corner data from the parent command to the insert command
        /// @param[in] enable   true, pre-corner data should be set for the insert command.
        virtual void enablePreCornerMarking(bool enable) = 0;

        /// @brief Returns if the pre-corner data marking from the parent command to insert command is enabled or disabled.
        /// @return true, the marking of pre-corner data is enabled, else false.
        virtual bool isPreCornerMarkingEnabled() const = 0;

      };
    }
  }
}
