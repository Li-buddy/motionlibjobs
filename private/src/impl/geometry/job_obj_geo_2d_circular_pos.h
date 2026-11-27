#pragma once

/// @file
///
/// @brief This header file is part of the motion library and implements the job object
/// for 2d circular position geometry with additional linear z coordinate (helical movement).
///
/// SPDX-FileCopyrightText: Copyright (c) 2023-2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <atomic>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_geo_circular_pos.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"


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
      constexpr double ALLOWED_CIRCLE_GAP = 1E-6;     // allowed gap between start and end radius
      constexpr double MAX_RADIUS_DEVIATION = 1E-4;   // maximum possible radius deviation for center point correction

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------
      
      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------
      /// @brief Meaning for commanded Circle
      enum class CircleType : std::uint16_t
      {
        UNDEF = 0,    ///< error or undefined
        RADIUS,       ///< circle radius
        CENTER_POINT, ///< center point of the circle X-coordinate
      };

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This is the interface for all jobs.
      class JobObjGeo2dCircularPos : public JobObjectBase, public IGeoPosCircular
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeo2dCircularPos() = default;
        /// @brief Destructor
        virtual ~JobObjGeo2dCircularPos() noexcept = default;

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

        // Implementation of IGeoPos interface
        // *****************************************

        JobResult getGeoPos(double pathWay, ::motion::core::cmd::PositionT& pos, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoPosStart(::motion::core::cmd::PositionT& pos) const final;
        JobResult getGeoPosEnd(::motion::core::cmd::PositionT& pos) const final;
        JobResult getGeoPosDeriv(double pathWay, ::motion::core::cmd::PositionT& deriv, ::motion::core::math::DerivOrder order = ::motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) final;
        GeoPosPathType getGeoPosPathType() const final;
        ::motion::core::cmd::PosCap getPosCapInfo() const final;
        std::uint32_t getConsistencyCounter() const final;
        JobResult setGeoPosStart(const ::motion::core::cmd::PositionT& newPos) final;
        JobResult setGeoPosEnd(const ::motion::core::cmd::PositionT& newPos) final;
        void setPosCapInfo(const ::motion::core::cmd::PosCap posCap) final;
        void setDirty() final;
        JobResult getGeoParamMax(double& pathWayPos) final;
        JobResult getGeoPosPathLength(double& wayPosMax) final;
        JobResult getFlagPosMove(bool& flagPosMove) final;

        // Implementation of IGeoPosCircular interface
        // *****************************************

        JobResult getRotationDir(motion::core::cmd::RotationDirection& rotDir) final;
        JobResult getCenterPoint(::motion::core::cmd::PositionT& centerPoint) const final;
        JobResult getRadius(double& radius) const final;
        JobResult getStartAngle(double& startAngle) final;
        JobResult getEndAngle(double& endAngle) final;
        JobResult getRotationAxis(Eigen::Vector3d& rotAxis) final;
        bool isFullCircle() const final;
        JobResult setCenterPoint(const ::motion::core::cmd::PositionT& newCenterPoint) final;
        JobResult setRadius(const double& newRadius) final;
        void deleteFullCircle() final;
        JobResult setRotationDirection(const motion::core::cmd::RotationDirection& rotationDirection) final;
        JobResult setGeoPosIntermediate(const ::motion::core::cmd::PositionT& newPos) final;

      private: // methods

        // Job methods
        // *****************************************

        /// @brief Checks the programmed circle data for consistance
        /// @return   STS_OK, when okay.
        JobResult initHelicalData();

        /// @brief Calculates secant lines of circle for safe zones check
        /// @return   STS_OK, when okay.
        JobResult calcLinesForSafeZones();

        // Helper methods
        // *****************************************

        /// @brief Calculates the geometry data (e.g. pathLength, ...)
        void calcGeoData();

        /// @brief Check consistence of geo data.
        void checkValidGeoData();

        /// @brief Check if the programmed parameters are contradictory
        /// @return  STS_OK, when ok
        ///          ERROR, parameters are contradictory
        JobResult checkInvalidCircleParameters();

        /// @brief Check consistence of given circle data.
        /// @param[out]  correction of center point needed
        /// @return  STS_OK, when ok
        ///          ERROR, circle tolerances are violated
        JobResult checkCircleData(bool& correctCP);

        /// @brief Check consistence of given radius.
        /// @return  STS_OK, when ok
        ///          ERROR, circle tolerances are violated
        JobResult checkRadius();

        /// @brief Check consistence of given center point.
        /// @param[out]  correction of center point needed
        /// @return  STS_OK, when ok
        ///          ERROR, circle tolerances are violated
        JobResult checkCenterPoint(bool& correctCP);

        /// @brief Calculates a consistent center point.
        /// @return  STS_OK, when ok
        ///          ERROR, when calculated modification is invalid
        JobResult modifyCenterPoint();

        /// @brief Calculates rotation axis and radius or center point
        /// @return  STS_OK, when ok
        ///          ERROR, when circle data can't be calculated
        JobResult completeCircleData();

        /// @brief Calculates for a given ´radius the corresponding center point
        void  calculateCircleCenterPoint();

        /// @brief calculates the helical position for a given interpolation length
        /// @param[in]    pathWay  interpolated path length of the geometry
        /// @paraam[out]  posPCS   interpolated position
        void interpolateHelicalPos(double pathWay, cmd::PositionT &posPCS);

        /// @brief Get a derivation at a certain pathWay
        /// @param[in]  pathWay     way at which the deriv is requested, refers to the start!
        /// @param[out] deriv       destination for the deriv
        /// @param[in]  derivOrder  first or second deriv
        void getGeoDeriv(double pathWay, cmd::PositionT& deriv, motion::core::math::DerivOrder derivOrder);

      private: // data

        // **************** Geometry data **************************
        const motion::core::cmd::CmdCircleDataJD* m_cmdCircleData {};                 ///< (INPUT) circle data of the cmd
        const motion::core::ICmdPtr* m_cmd {};                                        ///< (INPUT) cmd in which this job object runs
        const motion::core::IObjPtr* m_iObjPtr {};                                    ///< (INPUT) interface of motion object
        const IActivePlanePtr* m_actPlane {};                                         ///< (INPUT) interface for active plane handling
        SafeZoneLines* m_safeZoneLines {};                                            ///< (MUTABLE INPUT) current safe zone lines AND safe zone lines for additional circle secant lines

        ::motion::core::IGeoPosPtr m_iGeoPosPtr{this};                                ///< (OUTPUT) interface for position part of the geometry
        ::motion::core::cmd::GroupParamGeometry m_groupGeometry {cmd::GroupParamGeometry::SINGLE_PARAMETRIZATION}; ///< (OUTPUT) single geometry parametrization of the geometry handler
        
        bool m_dirtyFlag {true};                                                      ///< the dirty flag signals, that the geometry is invalid and needs to be recalculated
        std::atomic_uint32_t m_consistencyCounter {0};                                ///< counter for the consistency check
        ::motion::core::cmd::PosCap m_posCap {::motion::core::cmd::PosCap::NO_POS};   ///< position type information
        ::motion::core::cmd::PositionT m_startPosPlane {0.0, 0.0, 0.0};               ///< start position in active plane
        ::motion::core::cmd::PositionT m_endPosPlane {0.0, 0.0, 0.0};                 ///< end position in active plane
        double m_pathLength {};                                                       ///< path length of the geometry
        const GeoPosPathType m_geoPosPathType {GeoPosPathType::CIRCULAR};             ///< path type of linear movement

        CircleType m_circleType {CircleType::UNDEF};                                  ///< radius or center point programming
        bool m_helical {true};                                                        ///< indicates that perpendicular coordinate exists -> helical movement;
        bool m_progCP[MAX_POS_CRDS] {};                                               ///< bool flags for programmed center point coordinates
        motion::core::cmd::RotationDirection m_rotDir {};                             ///< direction of the rotation
        ::motion::core::cmd::PositionT m_centerPointPlane {0.0, 0.0, 0.0};            ///< circle center point in active plane
        double m_radius {};                                                           ///< circle radius
        double m_rev {};                                                              ///< given revolutions
        bool m_fullCircle {};                                                         ///< indicates that a full circle is programmed
        Eigen::Vector3d m_rotAxis {0.0, 0.0, 0.0};                                    ///< rotation axis for the coordinate transformation
        double m_startAngle {};                                                       ///< starting angle of the circle path
        double m_endAngle {};                                                         ///< ending angle of the circle path
        double m_pathCir {};                                                          ///< length of circular part
        double m_pathLin {};                                                          ///< length of linear part
        double m_cirPart {};                                                          ///< circular part of geometry
        double m_linPart {};                                                          ///< linear part of the movement
        std::array<std::uint8_t, MAX_POS_CRDS> m_planeCrdIdx {{}};                         ///< indicees of the pos coordinates, UNSET_IDX if coordinate does not exist
        bool m_flagPosMove {false};                                                   ///< flag if there is some pos movement at command

        dia::IDia* m_diagnosis {};                                                    ///< diagnosis object of the related motion object
      };
    }
  }
}
