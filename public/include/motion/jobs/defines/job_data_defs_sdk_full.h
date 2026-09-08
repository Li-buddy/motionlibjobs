#pragma once

/// @file
///
/// @brief This file is part of the MExA Full SDK and defines Named Types that are published as Job Data by motion core.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


#include "motion/base/types/named_type_sdk_basic.h"

namespace motion::core::job
{
  class IGeometryRead;
}

namespace motion::sdk::containers
{
// This section defines containers that are used for job data in motion core.

/// @brief Container type of a pointer to motion::core::job::IGeometryRead
using IGeometryReadPtr = motion::core::NamedType<motion::core::job::IGeometryRead*, struct sdk_jobdata>;

}

