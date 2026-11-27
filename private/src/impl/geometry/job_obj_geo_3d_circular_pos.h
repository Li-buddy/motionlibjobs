#pragma once

/// @file
///
/// @brief This header file is part of the motion library and implements the job object
/// for 3d circular position change geometry.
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

      /// This is the interface for the 3d circular jobs.
      class JobObjGeo3dCircularPos : public JobObjectBase, public IGeoPosCircular
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeo3dCircularPos() = default;
        /// @brief Destructor
        virtual ~JobObjGeo3dCircularPos() noexcept = default;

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
        JobResult getGeoParamMax(double& pathLength) final;
        JobResult getGeoPosPathLength(double& wayPosMax) final;
        GeoPosPathType getGeoPosPathType() const final;
        ::motion::core::cmd::PosCap getPosCapInfo() const final;
        std::uint32_t getConsistencyCounter() const final;
        JobResult getFlagPosMove(bool& flagPosMove) final;
        JobResult setGeoPosStart(const ::motion::core::cmd::PositionT& newPos) final;
        JobResult setGeoPosEnd(const ::motion::core::cmd::PositionT& newPos) final;
        void setPosCapInfo(const ::motion::core::cmd::PosCap posCap) final;
        void setDirty() final;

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

        /// @brief Gets the intermediate point coordinates from the circle data
        /// @return   Status = STS_OK, when everything is okay.
        JobResult getIntermediatePoint();

        /// @brief Calculates secant lines of circle for safe zones check
        /// @return   STS_OK, when okay.
        JobResult calcLinesForSafeZones();

        // Helper methods
        // *****************************************

        /// @brief Selects the position capability matching the given target coordinate system
        /// @param[in]  targetCOS   target coordinate system of the cmd
        /// @param[out] posCap      position capability belonging to the target COS
        /// @return  STS_OK when the target COS is supported
        ///          ERR_INVALID_PARAMETER for an unsupported target COS
        JobResult selectPosCap(cmd::kin::CmdTargetCOS targetCOS, cmd::PosCap& posCap);

        /// @brief Handles the case that no circle parameters are given
        /// @return  STS_OK when start and end position are equal (no real circle)
        ///          ERR_INVALID_PARAMETER when circle parameters are missing
        JobResult handleEmptyCircleData();

        /// @brief Transforms a position from the given source COS into PCS (fwd trafo)
        /// @param[in]  posInSourceCOS  position in the source coordinate system
        /// @param[out] posInPCS        position in PCS
        /// @param[in]  sourceCOS       source coordinate system
        /// @return  STS_OK when the transformation succeeded
        JobResult transformToPCS(const cmd::PositionT& posInSourceCOS, cmd::PositionT& posInPCS, cmd::kin::CmdTargetCOS sourceCOS);

        /// @brief Transforms a position from PCS into the given target COS (bwd trafo)
        /// @param[in]  posInPCS        position in PCS
        /// @param[out] posInTargetCOS  position in the target coordinate system
        /// @param[in]  targetCOS       target coordinate system
        /// @return  STS_OK when the transformation succeeded
        JobResult transformFromPCS(const cmd::PositionT& posInPCS, cmd::PositionT& posInTargetCOS, cmd::kin::CmdTargetCOS targetCOS);

        /// @brief Checks if the circle data contains at least one incremental intermediate point coordinate
        /// @param[in]  circleData  circle data of the cmd
        /// @return  true, if at least one of IP_X/IP_Y/IP_Z is commanded as incremental value
        static bool hasIncrementalIpCoordinate(const ::motion::core::cmd::CmdCircleData& circleData);

        /// @brief Extracts the intermediate point coordinates from the circle data
        /// @param[in]  startPosInTargetCOS start position in the target coordinate system (base for incremental values)
        /// @param[out] imdPointTargetCOS   intermediate point in the target coordinate system
        /// @param[out] checkImdPoint       Array with count of each intermediate point parameter
        /// @return  STS_OK when all circle data entries could be evaluated
        ///          ERR_NOK for an unsupported intermediate point coordinate
        JobResult extractIntermediatePoint(const cmd::PositionT& startPosInTargetCOS, cmd::PositionT& imdPointTargetCOS, std::uint8_t (&checkImdPoint)[3]);

        /// @brief Validates intermediate point parameters based on position capability
        /// @param[in]  checkImdPoint       Array with count of each intermediate point parameter
        /// @param[in]  posCap              Position capability
        /// @param[in,out] imdPointTargetCOS Intermediate point in target coordinate system (unused axis set to 0)
        /// @return  STS_OK when parameters are valid
        ///          ERR_DATA_NEVER_WRITTEN when required parameters are missing
        ///          ERR_DATA_DOUBLE_WRITE when parameters are specified multiple times
        ///          ERR_NOK for unsupported position capability
        JobResult validateIntermediatePointParameters(const std::uint8_t checkImdPoint[3], cmd::PosCap posCap, cmd::PositionT& imdPointTargetCOS);

        /// @brief Calculates the circle center point in circle plane
        /// @param[in]  startPoint    start point in circle plane
        /// @param[in]  imdPoint      intermediate point in circle plane
        /// @param[in]  endPoint      end point in circle plane
        void calcCircleCenterPoint(Eigen::Vector3d startPoint, Eigen::Vector3d imdPoint, Eigen::Vector3d endPoint);

        /// @brief Handles three points lying on a straight line
        /// @param[in]  dominantAxis  name of the axis the straight line was detected with ("X", "Y" or "Z"), used for the diagnosis
        /// @return  ERR_NOK, when the geometry is prepared the first time (diagnosis is set)
        ///          STS_OK, when the geometry is recalculated -> the command degrades to a non circular movement
        JobResult handlePointsOnStraightLine(const char* dominantAxis);

        /// @brief Checks, if the three given points are the same or on a straight line
        /// @param[in]  startPoint    start point in circle plane
        /// @param[in]  imdPoint      intermediate point in circle plane
        /// @param[in]  endPoint      end point in circle plane
        /// @return  STS_OK, when ok and not on straight line
        ///          ERROR, when on straight line
        JobResult checkPointsForCircIpo(Eigen::Vector3d startPoint, Eigen::Vector3d imdPoint, Eigen::Vector3d endPoint);

        /// @brief Calculates the geometry data (e.g. pathLength, ...)
        /// @return   STS_OK, when okay.
        JobResult calcGeoData();

        /// @brief Check if geometry data is consistent. If not, a prepare geometry will be called to calculate valid geometry data.
        /// @return  STS_OK, when ok
        ///          ERROR, preparation of geometry got an error
        JobResult checkValidGeoData();

        /// @brief calculates the interpolation points in 3D
        /// @param[in]    pathLength      path length of the geometry
        /// @param[out]   pointTargetPCS  next interpolation point
        void interpolate3D(double pathLength, cmd::PositionT &pointTargetPCS);

        /// @brief Get a derivation at a certain pathWay
        /// @param[in]  pathLength  way at which the deriv is requested, refers to the start!
        /// @param[out] deriv       destination for the deriv
        /// @param[in]  derivOrder  first, second or third deriv
        /// @return   STS_OK, when ok
        JobResult getGeoDeriv(double pathLength, cmd::PositionT& deriv, motion::core::math::DerivOrder derivOrder);

      private: // data

        // **************** Geometry data **************************
        ::motion::core::IGeoPosPtr m_iGeoPosPtr{this};                                ///< (OUTPUT) interface for position part of the geometry
        const motion::core::KinCmdTargetCOS* m_cmdTargetCOS {};                       ///< (INPUT) target coordinate system of the cmd
        const motion::core::cmd::CmdCircleDataJD* m_cmd3dCircleData {};               ///< (INPUT) circle data of the cmd
        const motion::core::ICmdPtr* m_cmd {};                                        ///< (INPUT) cmd in which this job runs.
        cmd::CoordSys m_cmdTargetCOSInternal {};                                      ///< enum variable for internal target COS representation
        const motion::core::IObjPtr* m_iObjPtr {};                                    ///< (INPUT) pointer to the associated motion object
        SafeZoneLines* m_safeZoneLines {};                                            ///< (MUTABLE INPUT) current safe zone lines AND safe zone lines for additional circle secant lines
        const motion::core::KinPoseCapMCSJD* m_kinPoseCapMCSPtr {};                   ///< (INPUT) pointer to the kinPose capability in MCS
        const motion::core::KinPoseCapWCSJD* m_kinPoseCapWCSPtr {};                   ///< (INPUT) pointer to the kinPose capability in WCS

        bool m_dirtyFlag {true};                                                      ///< the dirty flag signals, that the geometry is invalid and needs to be recalculated
        std::atomic_uint32_t m_consistencyCounter {0};                                ///< counter for the consistency check
        ::motion::core::cmd::PositionT m_startPos3D {0.0, 0.0, 0.0};                  ///< used for interpolating start position (moveLinear:PCS) 
        ::motion::core::cmd::PositionT m_endPos3D {0.0, 0.0, 0.0};                    ///< used for end pos in path calculation (moveLinear:PCS)
        ::motion::core::cmd::PositionT m_normedDeriv {0.0, 0.0, 0.0};                 ///< unit vector from SP to EP
        double m_pathLength {};                                                       ///< path length of the geometry
        const GeoPosPathType m_geoPosPathType {GeoPosPathType::CIRCULAR};             ///< path type of linear movement
        ::motion::core::cmd::PosCap m_posCap {::motion::core::cmd::PosCap::NO_POS};   ///< position type information

        motion::core::cmd::RotationDirection m_rotDir {};                             ///< direction of the rotation
        ::motion::core::cmd::PositionT m_centerPoint3D {0.0, 0.0, 0.0};               ///< circle center point in PCS
        double m_radius {};                                                           ///< circle radius
        double m_startAngle {};                                                       ///< starting angle of the circle path
        double m_endAngle {};                                                         ///< ending angle of the circle path
        Eigen::Vector3d m_rotAxis3D {0.0, 0.0, 0.0};                                  ///< rotation axis for the coordinate transformation
        Eigen::Quaternion<double> m_rotQ {};                                          ///< Quaternion used for swiveling the circle plane
        ::motion::core::cmd::PositionT m_imdPoint3D {0.0, 0.0, 0.0};                  ///< intermediate point of the circle
        ::motion::core::cmd::PositionT m_centerPoint2D {0.0, 0.0, 0.0};               ///< center point of the circle in circle plane
        double m_zValue2D {};                                                         ///< z value of the circle data in circle plane
        bool m_isRealCircle {true};                                                   ///< true if real circle, false if degenerated circle (radius <= 0.0)
        bool m_flagPosMove {false};                                                   ///< flag if there is some pos movement at command
        bool m_flagInitDone {false};                                                  ///< flag if the initial calculations were done

        dia::IDia* m_diagnosis {};                                                    ///< diagnosis object of the related motion object
      };
    }
  }
}
