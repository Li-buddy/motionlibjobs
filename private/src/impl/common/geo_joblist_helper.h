#pragma once

/// @file
///
/// This header file is part of the motion library and implements a helper to callers of the geometry JobList.
///
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <optional>

#include "motion/kinematics/defines/cmd_kin_basic_types.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/interface/i_kin_cmd.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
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
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of classes and structures
// ---------------------------------------------------------------------------

/// @brief This is a helper for callers of the geometry JobList.
class GeoJobListHelper
{
public: // methods
  /// @brief Destructor
  virtual ~GeoJobListHelper() noexcept = default;

  /// @brief Call the geometry JobList of the given command. You can read the result (ACS position) from the JobDataHandler of the command.
  /// @param[in]  way                 interpolation parameter as input for the geometry JobList
  /// @param[in]  totalWay            max. interpolation parameter for checks
  /// @param[in]  cmd                 kinematics command for access to geometry JobList and JobDataHandler
  /// @param[out] poseMCS             optional ouput: when there is an error in the joint trafo (e.g. ERR_TRAFO_UNREACHABLE), the related MCS position is returned here
  /// @return STS_OK if successful, otherwise an error code
  static JobResult callGeoJobList(double way, double totalWay, motion::core::cmd::kin::IKinCmd* cmd, std::optional<motion::core::cmd::PoseT>& poseMCS);
};



} // namespace motion::core::job
