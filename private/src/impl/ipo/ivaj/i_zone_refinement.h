#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_zone_refinement.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines the interface of the zone refinement for the raw ipo for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "raw_ipo_ivaj_defs.h"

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

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class IZoneRefinement
      //! This is the interface for the zone refinement for the raw ipo of the ipo IVAJ.
      class IZoneRefinement
      {
      public: // methods

        //! @brief Constructor
        explicit IZoneRefinement() = default;
        //! @brief Destructor
        virtual ~IZoneRefinement() noexcept = default;


        //! @brief initializes the zone refinement
        //! @param[in]   axisConfig  axis configuration pointers
        //! @param[in]   suppressRawIpoACS  flag to suppress axis parts at raw ipo
        virtual void init(const::motion::core::cmd::KinAxsCfgT& axisConfig, bool suppressRawIpoACS) = 0;

        //! @brief initializes the (optional) zone refinement by the radial acceleration limit
        //! @param[in]   accRadialLim  radial acceleration limit (<= 0: inactive)
        //! @param[in]   pathVelMax    commanded maximum path velocity
        virtual void initRadialAcc(double /*accRadialLim*/, double /*pathVelMax*/) {}

        //! @brief compare path constraints and geometry data at start and end of the zone
        //!        and determines if and where the given zone should be splitted
        //! @param[in]   wayStart     way start of the zone (relative to the command start)
        //! @param[in]   wayEnd       way end of the zone (relative to the command start)
        //! @param[in]   zone         zone to be checked
        //! @param[out]  waySplit     way where the zone should be splitted (set to 0.0 if not split is required)
        //! @return  result of the operation
        virtual FindWaySplitResult findWaySplit(double wayStart, double wayEnd, const ZoneData& zone, double &waySplit) = 0;

      };
    }
  }
}
