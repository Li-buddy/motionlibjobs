#pragma once
/// @file
///
/// @brief This file is part of MExA SDK and defines SDK interfaces to access MotionCore Job Section functionality.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include "motion/jobs/defines/job_defs_sdk_full.h"

namespace motion::core::job
{
  class IJobSection;
}


namespace motion::sdk
{
namespace v1
{
  /// @brief MExA SDK interface for accessing MotionCore Job Section functionality.
  class ICoreJobSectionIf
  {
  public:
    /// @brief Destructor
    virtual ~ICoreJobSectionIf() noexcept = default;

    /// @brief  Get the MotionCore section object from a SDK JobSection enumeration.
    /// @param[in]  section  The SDK enumeration for which to get MotionCore's section object.
    /// @return   The MotionCore's IJobSection object for the requested section enumeration. 
    virtual const motion::core::job::IJobSection* getJobSection(motion::sdk::JobSection section) const = 0;

    /// @brief get the id of a MotionCore job section.
    /// @param[in]  section     The MotionCore job section object.
    /// @return                 The ID for the specified section.
    virtual motion::core::job::SectionID getId(const motion::core::job::IJobSection& section) const = 0;
  };
}

/// @copydoc motion::sdk::v1::ICoreJobSectionIf
/// This type alias can be used to use the current (latest) defined version of ICoreJobSectionIf.
using ICoreJobSectionIf = v1::ICoreJobSectionIf;

}
