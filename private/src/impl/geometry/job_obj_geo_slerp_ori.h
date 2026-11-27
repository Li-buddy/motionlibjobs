#pragma once

/// @file
///
/// This header file is part of the motion library and defines the job object
/// for slerp (spherical linear interpolation) orientation geometry.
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
#include "motion/jobs/interface/i_geo_ori.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/kinematics/interface/i_orientation_interpolation.h"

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
      /// @brief This is the class that defines the orientation geometry SLERP.
      class JobObjGeoSlerpOri : public JobObjectBase, public IGeoOri
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoSlerpOri() = default;

        /// @brief Destructor
        virtual ~JobObjGeoSlerpOri() noexcept = default;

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

        JobResult getGeoOri(double pathWay, ::motion::core::cmd::OrientationT& ori, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoOriStart(::motion::core::cmd::OrientationT& ori) const final;
        JobResult getGeoOriEnd(::motion::core::cmd::OrientationT& ori) const final;
        JobResult getGeoOriDeriv(double pathWay, ::motion::core::cmd::OrientationT& deriv, ::motion::core::math::DerivOrder order = ::motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoParamMax(double& pathWayOri) final;
        JobResult getGeoOriPathLength(double& wayOriMax) final;
        GeoOriPathType getGeoOriPathType() const final;
        ::motion::core::cmd::OriCap getOriCapInfo() const final;
        std::uint32_t getConsistencyCounter() const final;
        JobResult getFlagOriMove(bool& flagOriMove) final;

        JobResult setGeoOriStart(const ::motion::core::cmd::OrientationT& newOri) final;
        JobResult setGeoOriEnd(const ::motion::core::cmd::OrientationT& newOri) final;
        void setOriCapInfo(const ::motion::core::cmd::OriCap oriCap) final;
        void setDirty() final {}

      private: // methods
        // Job methods

        /// @brief Determines and sets the direction for 1D orientation interpolation.
        /// If a direction is specified by the command, that direction is used.
        /// Otherwise the shortest direction which respects axis limits is used.
        /// @return JobResult::STS_OK, actual violations of axis limits will be checked in a later job
        JobResult determineOriMode();

        /// @brief Calculates the end position using the currently set orientation axis direction and evaluates whether it adheres to axis limits.
        /// @return Whether the respective end position complies with axis limits
        bool doesCurrentOriModeRespectAxisLimits() const;

        /// @brief Sets the orientation interpolation mode.
        ///
        /// The selected mode is applied to the SLERP interpolator and published
        /// through the `OriMode1DJD` job data. Changing the mode also increments
        /// the consistency counter so consumers can detect that the geometry
        /// data has changed.
        ///
        /// @param[in] newOriMode The orientation interpolation mode to apply
        /// @return JobResult::STS_OK
        void setOriMode(const ::motion::core::cmd::OriMode newOriMode);

        /// @brief checks if the given hints imply a jump at the start of the path
        /// @param[in]  hints       Trafo hints to check
        /// @return true if the hints imply a jump or any error occured during the check, false otherwise
        bool doHintsImplyJump(const TrafoHints& hints) const;

      private: // data

        // **************** Geometry data **************************
        ::motion::core::IGeoOriPtr m_iGeoOriPtr{this};                                  ///< interface for orientation part of the geometry
        const IObjPtr* m_iObjPtr {};                                                    ///< (INPUT) pointer to the associated motion object
        const motion::core::ICmdPtr* m_cmd {};                                          ///< (INPUT) cmd in which this job runs.
        const IGeometryReadPtr* m_geoIF {};                                             ///< (INPUT) read-only geometry interface to determine start and end position of the command
        const KinAxsCfg* m_kinAxsCfg {};                                                ///< (INPUT) Array for kinematics axes configuration access
        const ::motion::core::OriDir1D* m_oriDir1D {};                                  ///< (INPUT) optional direction for 1D orientation movement
        const ::motion::core::KinStartPos* m_startPosACS {};                            ///< (INPUT) start position in ACS
        ::motion::core::OriMode1DJD m_oriMode1D {};                                     ///< (OUTPUT) orientation mode for 1D orientation movement
        std::atomic_uint32_t m_consistencyCounter {1};                                  ///< counter for the consistency check
        const GeoOriPathType m_geoOriPathType {GeoOriPathType::SLERP};                  ///< path type of slerp movement
        ::motion::core::cmd::OriCap m_oriCap {::motion::core::cmd::OriCap::NO_ORI};     ///< orientation type information
        double m_rotToLinFactor {1.0};                                                  ///< factor to convert a rotational way into a translatorical way
        bool m_flagOriMove {false};                                                     ///< flag if there is some ori movement at command

        std::unique_ptr<orientation::IOrientationInterpolation> m_slerpIpo {orientation::getSlerpInterpolationObject()};   ///< interface to slerp interpolation
      };
    }
  }
}
