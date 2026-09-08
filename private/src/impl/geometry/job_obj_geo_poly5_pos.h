#pragma once

/// @file
///
/// This header file is part of the motion library and implements the job object
/// geo_poly5_pos using a 5 dimensional polynomial defining the position geometry.
///
/// @SPDX-FileCopyrightText: @copyright (C) 2022-25 Bosch Rexroth AG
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
#include "motion/jobs/interface/i_geo_pos.h"
#include "motion/jobs/interface/i_geo_poly5_pos.h"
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
      constexpr double STD_POLY5_POS_COEFF_EPS = 1E2 * ::motion::core::geo::STD_GEO_EPS;  // heuristic value, can be adjusted in case of errors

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
      
      /// Supports a 5 dimensional polynomial geometry interface for path and setpoint calculation of position
      /// https://inside-docupedia.bosch.com/confluence/x/rhidjQ
      class JobObjGeoPoly5Pos : public JobObjectBase, public IGeoPoly5Pos
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoPoly5Pos() = default;
        /// @brief Destructor
        virtual ~JobObjGeoPoly5Pos() = default;

        // Implementation of IAmCreatable interface
        // *****************************************

        IAmCreatable* createNew() const final;
        IDType getID() const final;

        // Implementation of IJobObject interface
        // *****************************************

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(::motion::core::job::IJobDataHandler* handler) final;
        JobResult registerInputs(::motion::core::job::IJobDataHandler* handler) final;
        std::string getJobString( ) const final;
        bool copyToInsertCmd() const final { return false;}

        // Implementation of IGeoPoly5Pos interface
        // *****************************************
        JobResult setGeoStartDeriv(const ::motion::core::math::DerivOrder order, const ::motion::core::cmd::PositionT& startDeriv) final;
        JobResult setGeoEndDeriv(const ::motion::core::math::DerivOrder order, const ::motion::core::cmd::PositionT& startDeriv) final;

        // Implementation of IGeoPos interface
        // *****************************************
        JobResult getGeoParamMax(double& curveParam) final;
        JobResult getGeoPosPathLength(double& wayPosMax) final;
        JobResult getGeoPos(double curvePar, ::motion::core::cmd::PositionT& pos, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoPosStart(::motion::core::cmd::PositionT& pos) const final;
        JobResult getGeoPosEnd(::motion::core::cmd::PositionT& pos) const final;
        JobResult getGeoCornerPos(::motion::core::cmd::PositionT& pos) const final;
        JobResult getGeoPosDeriv(double curvePar, ::motion::core::cmd::PositionT& deriv, ::motion::core::math::DerivOrder order = ::motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) final;
        GeoPosPathType getGeoPosPathType() const final;
        ::motion::core::cmd::PosCap getPosCapInfo() const final;
        std::uint32_t getConsistencyCounter() const final;
        JobResult getFlagPosMove(bool& flagPosMove) final;


        JobResult setGeoParamMax(const double curveParam) final;
        JobResult setGeoPosStart(const ::motion::core::cmd::PositionT& newPos) final;
        JobResult setGeoPosEnd(const ::motion::core::cmd::PositionT& newPos) final;
        JobResult setGeoCornerPos(const ::motion::core::cmd::PositionT& newPos) final;
        void setPosCapInfo(const ::motion::core::cmd::PosCap posCap) final;
        void setDirty() final;

      private: // methods

        // Job methods
        // *****************************************

        /// @brief Sets the position interface in the geometry handler.
        void setPosItf();

        // Helper methods
        // *****************************************

        /// @brief Set a new position for the geometry to destination reference (internal values are invalidated/updated).
        /// Dependent on m_posCap unused position coordinate are reset to default unused value.
        /// 
        /// @param[in]  newPos      new position
        /// @param[out] destPos     destination for the new position
        void setGeoPos(const ::motion::core::cmd::PositionT& newPos, ::motion::core::cmd::PositionT& destPos);

        /// @brief Calculates the internal interpolation data of the polynomial dependent from given curve parameter
        ///        and boundary conditions
        /// @return     STATUS_OK, when okay.
        JobResult calcPoly( );

        /// @brief Calculates the boundary condition for polynom calculation
        /// @param[out] polyBound   calculated boundary conditions
        /// @param[in]  index of the coordinate
        void getBoundCond(std::array<double, motion::core::spline::POLY5_SIZE>& polyBound, size_t idx) const;


        /// @brief Check if geometry data is consistent. If not, a prepare geometry will be called to calculate valid geometry data.
        /// @return  STS_OK, when ok
        ///          ERROR, preparation of geometry got an error
        JobResult checkValidGeoData();

        /// @brief Check if the current polynomial has some position movement, position change. Set member variable m_flagPosMove.
        void determineFlagPosMove();

        /// @brief Calculates secant lines of poly trans position movement.
        /// Three lines are created.
        /// 1. Line: start pos of poly --> end pos of poly
        /// 2. Line: start pos of poly --> original corner pos
        /// 3. Line: original corner pos --> end pos of poly
        /// @return   STS_OK, when okay.
        job::JobResult calcLinesForSafeZones();


      private: // data

        // **************** Geometry data **************************
        ::motion::core::IGeoPosPtr m_iGeoPosPtr {this};  ///< (OUTPUT) interface for position part of the geometry
        const ::motion::core::cmd::GroupParamGeometry m_groupParGeometry {cmd::GroupParamGeometry::GROUP_PARAMETRIZATION}; ///< (OUTPUT) group geometry parametrization of the geometry handler
        bool m_dirtyFlag {true};                         ///< the dirty flag signals, that the geometry is invalid and needs to be recalculated
        std::atomic_uint32_t m_consistencyCounter {1};   ///< counter for the consistency check
        cmd::PositionT m_startPos {0.0, 0.0, 0.0};       ///< used for interpolating start position (moveSpline:PCS) 
        cmd::PositionT m_endPos {0.0, 0.0, 0.0};         ///< used for end pos in path calculation (moveSpline:PCS)
        cmd::PositionT m_cornerPos {0.0, 0.0, 0.0};      ///< used for calculation of save zone lines
 
        const GeoPosPathType m_geoPosPathType {GeoPosPathType::SPLINE};   ///< path type of linear movement
        ::motion::core::cmd::PosCap m_posCap {::motion::core::cmd::PosCap::NO_POS};  ///< position type information
        bool m_flagPosMove {false};                      ///< flag if the position has some movement at this polynomial, at the current command

        double m_curveParamMax{};                        ///< maximum curve parameter
        cmd::PositionT m_geoStartDeriv1 {0.0, 0.0, 0.0}; ///< derivation of polynom at start position (dr/dw)
        cmd::PositionT m_geoStartDeriv2 {0.0, 0.0, 0.0}; ///< scnd. derivation of polynom at start position (d²r/dw²) 
        cmd::PositionT m_geoEndDeriv1 {0.0, 0.0, 0.0};   ///< derivation of polynom at end position (dr/dw)
        cmd::PositionT m_geoEndDeriv2 {0.0, 0.0, 0.0};   ///< scnd. derivation of polynom at end position (d²r/dw²)

        SafeZoneLines* m_safeZoneLines {};               ///< (MUTABLE INPUT) current safe zone lines AND safe zone lines for additional poly trans secant lines

        // **************** Execution data **************************
        KinematicsPos m_ipoPos;                               ///< (OUTPUT) the calculated kinematics position

        std::array<spline::PolynomialD5, MAX_POS_CRDS> m_polyD5 {{}};     ///< 5 dimensional polynomial. One for each coordinate
      };
    }
  }
}
