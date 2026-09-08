#pragma once

/// @file
///
/// This header file is part of the motion library and defines the job object
/// for bspline polytrans orientation geometry.
///
/// @copyright (C) 2023 Bosch Rexroth AG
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
#include "motion/jobs/interface/i_geo_bspline_polytrans_ori.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/kinematics/interface/i_orientation_curve.h"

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
      /// @brief This is the class that defines the orientation geometry BSPLINE.
      class JobObjGeoBSplinePolytransOri : public JobObjectBase, public IGeoBSplinePolytransOri
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoBSplinePolytransOri() = default;

        /// @brief Destructor
        virtual ~JobObjGeoBSplinePolytransOri() noexcept = default;

        // Implementation of IAmCreatable interface
        // *****************************************

        IAmCreatable* createNew() const final;
        IDType getID() const final;

        // Implementation of IJobObject interface
        // *****************************************

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerInputs(::motion::core::job::IJobDataHandler* handler) final;
        JobResult registerOutputs(::motion::core::job::IJobDataHandler* handler) final;
        std::string getJobString( ) const final;
        bool copyToInsertCmd() const final { return false;}

        // Implementation of IGeoOri interface
        // *****************************************

        JobResult getGeoOri(double curveParam, ::motion::core::cmd::OrientationT& ori, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoOriStart(::motion::core::cmd::OrientationT& ori) const final;
        JobResult getGeoOriEnd(::motion::core::cmd::OrientationT& ori) const final;
        JobResult getGeoOriDeriv(double curveParam, ::motion::core::cmd::OrientationT& deriv, ::motion::core::math::DerivOrder order = ::motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) final;
        GeoOriPathType getGeoOriPathType() const final;
        ::motion::core::cmd::OriCap getOriCapInfo() const final;
        std::uint32_t getConsistencyCounter() const final;
        JobResult getGeoParamMax(double& curveParam) final;
        JobResult getGeoOriPathLength(double& wayOriMax) final;
        JobResult getFlagOriMove(bool& flagOriMove) final;

        JobResult setGeoOriStart(const ::motion::core::cmd::OrientationT& newOri) final;
        JobResult setGeoOriEnd(const ::motion::core::cmd::OrientationT& newOri) final;
        JobResult setGeoParamMax(const double curveParam) final;
        void setOriCapInfo(const ::motion::core::cmd::OriCap oriCap) final;
        void setDirty() final {}              

        // Implementation of IGeoBSplineOri interface
        // *****************************************
        JobResult setGeoStartDeriv(const ::motion::core::math::DerivOrder order, const ::motion::core::cmd::OrientationT& startDeriv) final;
        JobResult setGeoEndDeriv(const ::motion::core::math::DerivOrder order, const ::motion::core::cmd::OrientationT& startDeriv) final;
        JobResult getGeoOriDerivAll(double curveParam, motion::core::cmd::OriAndOriDerivs& oriAndOriderivs, PathReference ref = PathReference::PATH_START) final;

        /// @brief set the spline interpolator. This function is only for the unit test!
        /// @param[in] ipoSpline         spline interpolator
        void setIpoSpline(orientation::IOrientationCurve* ipoSpline);

      private: // methods
        /// @brief Calculates the internal interpolation data of the polynomial dependent from given curve parameter
        ///        and boundary conditions
        /// @return     STATUS_OK, when okay.
        JobResult prepareSplineIpo();

        /// @brief Calculates the boundary condition for spline calculation
        /// @param[out] curveBoundCond   calculated boundary conditions
        void parameterizeCurveBoundCond(std::vector<orientation::OrientationCurveBoundCond>& curveBoundCond);

        /// @brief Check if geometry data is consistent. If not, a prepare geometry will be called to calculate valid geometry data.
        /// @return  STS_OK, when ok
        ///          ERROR, preparation of geometry got an error
        JobResult checkValidGeoData();

        /// @brief Check if job object has some orientation change
        /// @return  true, when ori has some movement at current command
        ///          false, ori is constant at current command
        bool checkOriMove();

      private: // data

        // **************** Geometry data **************************
        ::motion::core::IGeoOriPtr m_iGeoOriPtr{this};                                  ///< (INPUT / OUTPUT) interface for orientation part of the geometry
        double m_curveParamMax {};                                                      ///< maximum curve parameter
        std::array<::motion::core::cmd::OrientationT, 3> m_startOriDeriv {{{1, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}}};            ///< start point and 1st & 2nd derivatives 
        std::array<::motion::core::cmd::OrientationT, 3> m_endOriDeriv {{{1, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}}};              ///< end point and 1st & 2nd derivatives

        bool m_dirtyFlag {true};                                                        ///< the dirty flag signals, that the geometry is invalid and needs to be recalculated
        std::atomic_uint32_t m_consistencyCounter {1};                                  ///< counter for the consistency check
        const GeoOriPathType m_geoOriPathType {GeoOriPathType::SPLINE};                 ///< path type of spline movement
        ::motion::core::cmd::OriCap m_oriCap {::motion::core::cmd::OriCap::NO_ORI};     ///< orientation type information
        bool m_flagOriMove {false};                                                     ///< flag if there is some ori movement at command

        std::unique_ptr<orientation::IOrientationCurve> m_splineIpo {orientation::getCumulativeBSplineOrientationInterpolationObject()};   ///< interface to spline interpolation
      };
    }
  }
}
