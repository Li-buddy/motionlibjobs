#pragma once

// ---------------------------------------------------------------------------
//
//! @file       raw_ipo_ivaj_defs.h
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
//! This file is part of the motion library and defines some types for the raw ipo for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <optional>
#include "motion/math/interface/i_zone_manager.h"
#include "motion/base/defines/motionsystem_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"

#include "motion/base/defines/math_defs.h"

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

      constexpr double EPS_AXS_DER[3] = { motion::core::math::DBL_EQL_EPS, 1E-5, 1E-1 }; //!< first, second and third axis derivative: Absolute values smaller than this epsilon are interpreted as zero

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------
      
      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      //! @brief function for calling the geometry JobList of the command
      //! @param[in]  way          path parameter at which the geometry should be calculated
      //! @param[out] kinPos       axis positions at the path parameter (use the m_axes array of the KinPose)
      //! @param[out] poseMCS      optional: when error ERR_TRAFO_UNREACHABLE is returned, the pose in MCS at the way is provided here (if available)
      //! @return  STS_OK on success; error on error (special ERR_TRAFO_UNREACHABLE, when position is not reachable)
      typedef std::function<JobResult(double way, ::motion::core::cmd::KinPose& kinPos, std::optional<::motion::core::cmd::PoseT>& poseMCS)> GeoFunct;

      //! @brief axis geometry data for a single axis point on the path
      struct OneAxsGeoData
      {
        double axisPos;         //!< axis position at a path position
        double axisDer[3];      //!< first three derivatives according to path parameter way
      };

      //! @brief axis geometry data for a single point on the path
      struct AxsGeoData
      {
        OneAxsGeoData m_data[::motion::core::MAX_AXES_PER_KIN];   //!< geometry data per axis
      };

      //! @brief cartesian path geometry data for a single point on the path (only filled when the radial acceleration limit is active)
      struct PathGeoData
      {
        ::motion::core::cmd::PositionT m_tangent {};   //!< first derivative of the cartesian position according to path parameter way
        double m_curvature {};                         //!< curvature (norm of the second derivative, arc length parametrization)
        bool m_valid {false};                          //!< true: data is valid
      };

      //! @brief all data/constrains for a single point on the path
      struct SinglePointData
      {
        ::motion::core::ipo::ZoneLimits m_pathConstrains {};   //!< path constrains at this point
        AxsGeoData m_axisGeoData {};                           //!< geometry data per axis at this point
        double m_maxVel {};                                    //!< maximum path velocity (based on a simple VA profile)
        PathGeoData m_pathGeoData {};                          //!< cartesian path geometry data (only for the radial acceleration limit)
      };

      //! @brief structure to hold the data of a single zone start/end (some kind of cache to avoid double calculation)
      struct ZoneData
      {
        std::size_t m_zoneIdx {};     //!< zone index within the command
        SinglePointData m_start {};   //!< data/constrains at the start of the zone
        SinglePointData m_end {};     //!< data/constrains at the start of the zone
      };

      //! @brief Return codes of the check if a zone split is required
      enum class FindWaySplitResult
      {
        NO_SPLIT_REQUIRED,    //!< there is no split of the checked zone required
        SPLIT_REQUIRED,       //!< there is a split of the checked zone required, details are in the output parameters
        ERR_ERROR,            //!< an error occurred while checking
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
