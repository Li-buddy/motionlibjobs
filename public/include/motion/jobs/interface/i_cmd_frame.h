#pragma once

/// @file
///
/// This file is part of the motion library and implements the interface for 
/// command frames. These frames are used in the double linked lists of the
/// command buffer.
/// 
/// SPDX-FileCopyrightText: Copyright  (c) 2018-2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include "motion/jobs/defines/cmd_defs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion::core
{
  namespace cmd
  {
    class ICmd;
  }
  namespace dia
  {
    enum class CmdSourceType;
    struct CmdSourceInfoInternal;
  }
}


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::cmd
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

/// @brief This class represents a frame for the command buffer lists.
class ICmdFrame
{
  friend class InsertCmdHelper;               ///< allow access to set the sub ID of a command

public: // methods

  /// @brief Default destructor.
  virtual ~ICmdFrame() noexcept = default;


  /// @brief This method returns the pointer to the command.
  /// @return                      Pointer to the command.
  virtual inline ICmd* getCommand() const = 0;


  /// @brief This method returns Id of the command.
  /// @return                      Id of the command.
  virtual inline std::uint64_t getId() const = 0;

  /// @brief This method returns subId of the command.
  /// @return                    SubId of the command.
  virtual inline std::uint64_t getSubId() const = 0;

  /// @brief This method returns command ID of the other parent command.
  /// @return                    command ID of the other parent command.
  virtual inline std::uint64_t getOtherParentCmdId() const = 0;


  /// @brief Get the older command in the buffer (which was earlier commanded).
  /// @return                    the older command in the buffer or nullptr when there is none.
  virtual inline ICmdFrame *getOlder() const = 0;

  /// @brief Get the newer command in the buffer (which was later commanded).
  /// @return                    the newer command in the buffer or nullptr when there is none.
  virtual inline ICmdFrame *getNewer() const = 0;


  /// @brief Set the source of the command
  /// @param[in]  sourceType    Source type (PLC, Script, DataLayer, Bundle)
  /// @param[in]  sourceName    Detail name of source (e.g. PLC App name)
  /// @param[in]  sourceLine    Detail line of source (e.g. line in script)
  virtual void setSourceInfo(dia::CmdSourceType sourceType, const char* sourceName = nullptr, std::uint32_t sourceLine = 0) = 0;

  /// @brief get the source of this command
  /// @return the source of this command
  virtual inline const dia::CmdSourceInfoInternal &getSourceInfo( ) const =0;


  /// @brief get the state of this command
  /// @return the state of this command
  virtual inline cmd::CmdState getCmdState() const = 0;

  /// @brief set the state of this command
  /// @param[in]  newState   the new state of this command
  virtual void setCmdState(cmd::CmdState newState) = 0;


  /// @brief get command frame flag
  /// 
  /// @param[in]  selector   bit field selector
  /// @return    return the flag value which is selected by selector
  virtual inline bool getCmdFrameFlag(CmdFrameFlags selector) const = 0;

  /// @brief set command frame flag
  ///
  /// @param[in]  selector   bit field selector
  /// @param[in]  newValue   new value of the flag which is selected by selector
  virtual void setCmdFrameFlag(CmdFrameFlags selector, bool newValue) = 0;

private: // methods

  /// @brief This method sets the subId of the command.
  ///
  /// @param[in]  subId    new SubId of this command.
  virtual void setSubId(std::uint64_t subId) = 0;

  /// @brief This method sets the command ID of the other parent command.
  ///
  /// @param[in]  otherCmdId    new command ID of the other parent command.
  virtual void setOtherParentCmdId(std::uint64_t otherCmdId) = 0;
};

} // namespace motion::core::cmd
