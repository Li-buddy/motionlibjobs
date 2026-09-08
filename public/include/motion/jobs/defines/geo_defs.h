#pragma once

/// @file
///
/// This file is part of the motion library and contains defines  relevant to geometry data
///
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/geo_defs_sdk_basic.h"
#include "motion/jobs/defines/geo_defs_sdk_full.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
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

      /// @brief geometry type (can be used to cast the interface to more specific interfaces)
      enum class PathType
      {
        POINT,        ///< point geometry (a command without any motion)
        LINEAR,       ///< line geometry
        CIRCULAR,     ///< circle geometry
        SPLINE,       ///< spline geometry
        P2P,          ///< point to point
        ASYNC,        ///< asynchronous movement of kinematics' axes
      };

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
    }
  }
}
