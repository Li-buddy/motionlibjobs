#pragma once

/// @file
///
/// This file is part of the motion library and defines some methods for the kinematics move async job object and ipo. 
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

namespace motion::core::cmd
{
  struct DynamicLimitsT;
}


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace ipo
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

      /// @brief This class provides some methods for the kinematics move async job object and ipo.
      class IpoKinAsyncHelper
      {
      public: // methods
        /// @brief Destructor.
        virtual ~IpoKinAsyncHelper() = default;

        /// @brief prepare the dynamic factor structure (copying values in the structure to make is valid)
        /// @param[in,out]   dynFact    work on this structure
        static void prepareDynamicFactors(motion::core::cmd::DynamicLimitsT& dynFact);

      };
    }
  }
}
