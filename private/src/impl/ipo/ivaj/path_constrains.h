#pragma once

// ---------------------------------------------------------------------------
//
//! @file       path_constrains.h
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
//! This file is part of the motion library and implements the path constrains for the raw ipo for
//! the ipo IVAJ.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/iFoIXg">https://inside-docupedia.bosch.com/confluence/x/iFoIXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "i_path_constrains.h"
#include "motion/kinematics/interface/i_kinPose_deriv_num.h"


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
      constexpr std::size_t NR_EPS_POSITIONS = 7;         //!< Number of epsilon positions at one position of a axis to calculate the numerical derivatives
      const double EPS_NUM_DWAY = 1E-4;                   //!< Epsilon for delta way to calculate derivatives numerically
      const double EPS_WAY_OUTSIDE_CMD = 1E-5;            //!< Epsilon range for permitted ways outside the command definition area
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
      //! @class PathConstrains
      //! This is the interface for the path constrains for the raw ipo of the ipo IVAJ.
      class PathConstrains : public IPathConstrains
      {
      public: // methods

        //! @brief Destructor
        virtual ~PathConstrains() noexcept override = default;


        bool init(const GeoFunct& geoFunct, const ::motion::core::cmd::KinAxsCfgT& axisConfig, const cmd::DynamicLimitsT* axisDynFact, 
		          ::motion::core::ipo::ZoneLimits &pathLimits, double accRadialLim, bool suppressRawIpoACS, ITrajectoryHelper* trjHelper, IGeometryRead* geoRead,
                  std::uint32_t mainDiag, dia::IDia* diagnosis) final;
        bool init(const GeoFunct& geoFunct, const ::motion::core::cmd::KinAxsCfgT& axisConfig, double totalWay,
                  std::uint32_t mainDiag, dia::IDia* diagnosis);
        bool calculate(double way, SinglePointData& data) final;
        void setAxisConfig(const ::motion::core::cmd::KinAxsCfgT& axisConfig) final;

        //! @brief Calculates the position of all in geometry involved axes and its first three derivatives at a desired path parameter.
        //!        The member geometry function should also be defined at this path parameter.
        //! @param[in]   way        Path parameter at which the calculations should be made
        //! @param[out]  axesData   Position and first three derivatives of all in geometry involved axes at "way"
        //! @return  true on success
        bool calcAllAxesPositionsAndDerivatives(double way, AxsGeoData& axesData);

      private: // methods

        //! @brief Calculates the velocity path constraints out of axes derivatives and commanded path constraints
        //! @param[in,out]   data       Position and first three derivatives of all in geometry involved axes at "way" and calculated path constraints
        //! @return  no return value
        void calcVelPathConstraints(SinglePointData& data);

        //! @brief Calculates the acceleration and deceleration path constraints out of axes derivatives and commanded path constraints
        //! @param[in,out]   data       Position and first three derivatives of all in geometry involved axes at "way" and calculated path constraints
        //! @return  no return value
        void calcAccPathConstraints(SinglePointData& data);

        //! @brief Calculates the jerk(acc) and jerk(dec) path constraints out of axes derivatives and commanded path constraints
        //! @param[in,out]   data       Position and first three derivatives of all in geometry involved axes at "way" and calculated path constraints
        //! @return  no return value
        void calcJrkPathConstraints(SinglePointData& data);

        /// @brief Calculates the maximum velocity from radial acceleration.
        /// @param[in] wayIpo The input parameter for the calculation (possibly interpolated way/path value).
        /// @param[out] pathGeoData cartesian tangent and curvature at wayIpo (only valid when the radial acceleration limit is active)
        /// @return The maximum velocity value.
        double getVelMaxFromAccRadial(double wayIpo, PathGeoData& pathGeoData);

      private: // types


      private: // data
        const ::motion::core::cmd::KinAxsCfgT* m_axisConfig {};   //!< pointer to the axis configurations
        ITrajectoryHelper* m_trjHelper {};                        //!< trajectory helper to calculate a velocity based on a simple VA profile
        std::vector<std::size_t> m_axsToCheck {};                 //!< a helper, that holds the indices of all real axes (might be empty!)
        const ::motion::core::ipo::ZoneLimits* m_pathLimits {};   //!< commanded path limits
        double m_totalWay {};                                     //!< total way of current command
        double m_accRadialLim {};                                 //!< radial acceleration limit (optional, 0.0 means no limit)
        IGeometryRead* m_geoRead {nullptr};                //!< pointer to the geometry read interface
        std::unique_ptr<geo::IKinPoseDerivNum> m_kinPoseDeriv {geo::getKinPoseDerivNumObject()};      ///< object to calculate derivatives
        bool m_suppressRawIpoACS {false};                        //!< true: suppress the raw ipo ACS (no zone splitting from axis derivatives); false: use the complete raw ipo

        double m_velFactor {1};                                   //!< relative reduction of axis velocity
        double m_accFactor {1};                                   //!< relative reduction of axis acceleration
        double m_decFactor {1};                                   //!< relative reduction of axis deceleration
        double m_jrkAccFactor {1};                                //!< relative reduction of axis acceleration jerk
        double m_jrkDecFactor {1};                                //!< relative reduction of axis deceleration jerk

        std::uint32_t m_mainDiag {};                              //!< main diagnosis code (in case of an error)
        dia::IDia* m_diagnosis {};                                //!< pointer to the diagnosis object (will be filled - but not sent - in case of an error)
      };
    }
  }
}
