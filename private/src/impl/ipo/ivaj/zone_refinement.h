#pragma once

// ---------------------------------------------------------------------------
//
//! @file       zone_refinement.h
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
//! This file is part of the motion library and implements the zone refinement for the raw ipo for
//! the ipo IVAJ.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/iFoIXg">https://inside-docupedia.bosch.com/confluence/x/iFoIXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "i_zone_refinement.h"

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
      //! @class ZoneRefinement
      //! This is the interface for the zone refinement for the raw ipo of the ipo IVAJ.
      class ZoneRefinement : public IZoneRefinement
      {
      public: // methods

        //! @brief Constructor
        explicit ZoneRefinement() = default;
        //! @brief Destructor
        virtual ~ZoneRefinement() noexcept override = default;


        void init(const::motion::core::cmd::KinAxsCfgT& axisConfig, bool suppressRawIpoACS) final;

        void initRadialAcc(double accRadialLim, double pathVelMax) final;

        FindWaySplitResult findWaySplit(double wayStart, double wayEnd, const ZoneData& zone, double &waySplit) final;

      private: // methods
        //! @brief Check axes derivatives for zero crossings to find extreme values
        //! @param[in]   wayStart     way start of the zone (relative to the command start)
        //! @param[in]   wayEnd       way end of the zone (relative to the command start)
        //! @param[in]   zone         zone to be checked
        //! @param[out]  waySplit     way where the zone should be splitted (set to 0.0 if not split is required)
        //! @return  result of the operation
        FindWaySplitResult checkZeroCrossing(double wayStart, double wayEnd, const ZoneData& zone, double& waySplit);


        //! @brief Check if each of the two control points can be represented by the other and its derivatives
        //! @param[in]   wayStart     way start of the zone (relative to the command start)
        //! @param[in]   wayEnd       way end of the zone (relative to the command start)
        //! @param[in]   zone         zone to be checked
        //! @param[out]  waySplit     way where the zone should be splitted (set to 0.0 if not split is required)
        //! @return  result of the operation
        FindWaySplitResult checkByTaylorExpansion(double wayStart, double wayEnd, const ZoneData& zone, double& waySplit);

        //! @brief Check if the difference between startVal and endVal < eps
        //! @param[in]   startVal     start value
        //! @param[in]   endVal       end value
        //! @param[in]   eps          Difference in percent
        //! @return  result of the operation
        static bool checkDifferenceByEps(double startVal, double endVal, double eps);

        //! @brief Check if the curvature inside the zone may exceed the curvature at the zone boundaries
        //!        in a way that the radial acceleration limit reduces the velocity (e.g. rounding elements with zero curvature at their ends)
        //! @param[in]   wayStart     way start of the zone (relative to the command start)
        //! @param[in]   wayEnd       way end of the zone (relative to the command start)
        //! @param[in]   zone         zone to be checked
        //! @param[out]  waySplit     way where the zone should be splitted
        //! @return  result of the operation
        FindWaySplitResult checkRadialAcc(double wayStart, double wayEnd, const ZoneData& zone, double& waySplit) const;

      private: // types


      private: // data

        const double MIN_ZONE_DWAY = 1E-3;        //!< minimum length of a zone == 1mm
        const double EPS_MIN_ZONE_DWAY = 1E-6;    //!< epsilon for minimum length of a zone
        const double EPS_DERIVATE = 1E-5;         //!< minimum absolute value of derivatives (smaller values are interpreted as zero)
        const double DIFFER_POS_DERIVATE = 0.15;  //!< factor between an axis position and its approximated one.

        const double DIFFER_VEL_START_END = 0.15; //!< factor between start velocity and end velocity
        const double DIFFER_ACC_START_END = 0.30; //!< factor between start acceleration and end acceleration
        const double DIFFER_JRK_START_END = 0.70; //!< factor between start jerk and end jerk

        std::vector<std::size_t> m_axsToCheck{};  //!< a helper, that holds the indices of all real axes (might be empty!)
        bool m_suppressRawIpoACS {false};         //!< true: suppress the raw ipo ACS (no zone splitting from axis derivatives); false: use the complete raw ipo

        const double EPS_TANGENT_ANGLE = 1E-6;    //!< tangent angles [rad] below are interpreted as straight path
        const double EPS_CURVATURE_REL = 1E-3;    //!< relative tolerance between average curvature and boundary curvature
        const double CURVATURE_PEAK_FACTOR = 2.0; //!< safety factor maximum/average curvature (polynomial 5th order ~1.9)

        bool m_accRadialActive {false};           //!< true: radial acceleration limit is active
        double m_accRadialLim {0.0};              //!< radial acceleration limit
        double m_pathVelMax {0.0};                //!< commanded maximum path velocity

      };
    }
  }
}
