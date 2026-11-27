#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_path_constrains.h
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
//! This file is part of the motion library and defines the interface for the path constrains for the raw ipo for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "raw_ipo_ivaj_defs.h"
#include "i_trajectory_helper.h"

#include "motion/common/interface/i_dia.h"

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

      class IGeometryRead;

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class IPathConstrains
      //! This is the interface for the path constrains for the raw ipo of the ipo IVAJ.
      class IPathConstrains
      {
      public: // methods

        //! @brief Constructor
        explicit IPathConstrains() = default;
        //! @brief Destructor
        virtual ~IPathConstrains() noexcept = default;


        //! @brief initializes the path constrains
        //! @param[in]   geoFunct    Function for calling the geometry JobList of the command
        //! @param[in]   axisConfig  axis configuration pointers
        //! @param[in]   axisDynFact axis dynamics limitations (relative, optional)
        //! @param[in]   pathLimits  commanded path dynamic limits
        //! @param[in]   accRadialLim radial acceleration limit (optional, 0.0 means no limit)
        //! @param[in]   suppressRawIpoACS  true: suppress the raw ipo ACS (no zone splitting from axis derivatives); false: use the complete raw ipo
        //! @param[in]   trjHelper   trajectory helper for calculating a velocity based on a simple VA profile
        //! @param[in]   geoRead     pointer to the geometry read interface
        //! @param[in]   mainDiag    main diagnosis code (in case of an error)
        //! @param[in]   diagnosis   pointer to the diagnosis object (will be filled - but not sent - in case of an error); caller must still set the source information and send the diagnosis
        //! @return  true on success
        virtual bool init(const GeoFunct& geoFunct, const ::motion::core::cmd::KinAxsCfgT& axisConfig, const cmd::DynamicLimitsT* axisDynFact, 
		                  ::motion::core::ipo::ZoneLimits &pathLimits, double accRadialLim, bool suppressRawIpoACS, ITrajectoryHelper* trjHelper, IGeometryRead* geoRead,
                          std::uint32_t mainDiag, dia::IDia* diagnosis) = 0;

        //! @brief check the dynamics data and determines if and where the given zone should be splitted
        //! @param[in]   way       way where to determine the axis geometry data
        //! @param[out]  data      all data/constrains at the given way
        //! @return  true on success
        virtual bool calculate(double way, SinglePointData& data) = 0;

        //! @brief set axis configuration
        //! @param[in]   axisConfig       axis configuration pointer
        virtual void setAxisConfig(const ::motion::core::cmd::KinAxsCfgT& axisConfig) = 0;

      };
    }
  }
}
