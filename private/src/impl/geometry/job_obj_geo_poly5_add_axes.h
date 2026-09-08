#pragma once

/// @file
///
/// This header file is part of the motion library and implements the job object
/// geo_poly5_add_axes using a 5 dimensional polynomial defining the additional axes geometry.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
/// 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <atomic>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_geo_add_axes.h"
#include "motion/jobs/interface/i_geo_poly5_add_axes.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/math/interface/polynomial_D5.h"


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
      constexpr double STD_POLY5_ADD_AXES_COEFF_EPS = 1E2 * ::motion::core::geo::STD_GEO_EPS; // heuristic value, can be adjusted in case of errors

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
      
      /// Supports a 5 dimensional polynomial geometry interface for path and setpoint calculation of additional axes
      /// https://inside-docupedia.bosch.com/confluence/x/rhidjQ
      class JobObjGeoPoly5AddAxes : public JobObjectBase, public IGeoPoly5AddAxes
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoPoly5AddAxes() = default;
        /// @brief Destructor
        virtual ~JobObjGeoPoly5AddAxes() = default;

        // Implementation of IAmCreatable interface
        // *****************************************

        IAmCreatable* createNew() const override;
        IDType getID() const override;

        // Implementation of IJobObject interface
        // *****************************************

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) final;
        JobResult registerInputs(motion::core::job::IJobDataHandler* handler) final;
        std::string getJobString( ) const final;
        bool copyToInsertCmd() const final { return false;}

        // Implementation of IGeoPoly5AddAxes interface
        // *****************************************
        JobResult setGeoStartDeriv(const ::motion::core::math::DerivOrder order, const double* startDeriv) final;
        JobResult setGeoEndDeriv(const ::motion::core::math::DerivOrder order, const double* startDeriv) final;


        // Implementation of IGeoAddAxes interface
        // *****************************************
        JobResult getGeoParamMax(double& curveParam) final;
        JobResult getGeoAddAxes(double curvePar, double* addAxesPos, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoAddAxesStart(double* addAxesPos) const final;
        JobResult getGeoAddAxesEnd(double* addAxesPos) const final;
        JobResult getGeoAddAxesDeriv(double curvePar, double* deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) final;
        GeoAddAxesPathType getGeoAddAxesPathType() const override;
        const ::motion::core::cmd::AxisInfo* getAddAxesTypeInfo() const final;
        JobResult getFlagAddAxesMove(bool& flagAddAxesMove) final;

        JobResult setGeoParamMax(const double curveParam) final;
        JobResult getGeoAddAxesPathLength(double& wayAddMax) final;
        JobResult setGeoAddAxesStart(const double* newAddAxesPos) final;
        JobResult setGeoAddAxesEnd(const double* newAddAxesPos) final;
        void setAddAxesTypeInfo(const ::motion::core::cmd::AxisInfo* addAxesType) final;
        std::uint32_t getConsistencyCounter() const final;
        void setDirty() final;

      private: // methods

        // Helper methods
        // *****************************************

        /// @brief Calculates the internal interpolation data of the polynom dependent from given curve param
        ///        and boundary conditions
        /// @return     STATUS_OK, when okay.
        JobResult calcPoly();

        /// @brief Calculates the boundary condition for polynomial calculation
        /// @param[out] polyBound   calculated boundary conditions
        /// @param[in]  idx         index of the axis
        void getBoundCond(std::array<double, motion::core::spline::POLY5_SIZE>& polyBound, size_t idx) const;

        /// @brief Check if geometry data is consistent. If not, a prepare geometry will be called to calculate valid geometry data.
        /// @return  STS_OK, when ok
        ///          ERROR, preparation of geometry got an error
        JobResult checkValidGeoData();

        /// @brief Set a new additional axes position for the geometry to destination reference (internal values are updated).
        /// Dependent on axesInfo, axes with AxisInfo::NOT_ASSIGNED are not considered.
        /// 
        /// @param[in]  newAddAxes      new additional axes position
        /// @param[out] destPos     destination for the new additional axes positions [MAX_AXES_PER_KIN]
        void setGeoAddAxes(const double* newAddAxes, double* destAddAxes);

        /// @brief Check if the current polynomial has some additional axes movement, additional axes change. Set member variable m_flagAddAxesMove.
        void determineFlagAddAxesMove();

      private: // data

        // **************** Geometry data **************************
        ::motion::core::IGeoAddAxesPtr m_iGeoAddAxesPtr{this};                          ///< (OUTPUT) interface for the additional axes part of the geometry

        bool m_dirtyFlag {true};                                                        ///< the dirty flag signals, that the geometry is invalid and needs to be recalculated
        std::atomic_uint32_t m_consistencyCounter {1};                                  ///< counter for the consistency check
        std::array<double, MAX_AXES_PER_KIN> m_startPos {{}};                             ///< used for interpolating start position (moveLinear:PCS)
        std::array<double, MAX_AXES_PER_KIN> m_endPos {{}};                               ///< used for end pos in path calculation (moveLinear:PCS)
        std::array<double, MAX_AXES_PER_KIN> m_normedDeriv{{}};                           ///< unit vector from SP to EP
        const GeoAddAxesPathType m_geoAddAxesPathType{ GeoAddAxesPathType::SPLINE };    ///< path type of spline movement
        ::motion::core::cmd::AxisInfo m_addAxesTypeInfo[MAX_AXES_PER_KIN] {};           ///< position type information
        std::vector<std::uint32_t> m_iterAxes {};                                            ///< indexes of additional axes
        bool m_flagAddAxesMove {false};                                                 ///< flag if the additional axes has some movement at this polynomial, at the current command


        double m_curveParamMax {};                                             ///< maximum curve parameter
        std::array<double, MAX_AXES_PER_KIN> m_geoStartDeriv1 {{}};              ///< derivation of polynom at start position
        std::array<double, MAX_AXES_PER_KIN> m_geoStartDeriv2 {{}};              ///< scnd. derivation of polynom at start position
        std::array<double, MAX_AXES_PER_KIN> m_geoEndDeriv1 {{}};                ///< derivation of polynom at end position
        std::array<double, MAX_AXES_PER_KIN> m_geoEndDeriv2 {{}};                ///< scnd. derivation of polynom at end position

        std::array<spline::PolynomialD5, MAX_AXES_PER_KIN> m_polyD5;
      };
    }
  }
}
