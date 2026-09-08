#pragma once

/// @file
///
/// @brief This header file is part of the motion library and implements the job object
/// for linear position change geometry.
///
/// SPDX-FileCopyrightText: Copyright (c) 2022-2025 Bosch Rexroth AG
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
#include "motion/jobs/interface/i_geo_pos.h"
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

      /// This is the interface for all jobs.
      class JobObjGeoLinearPos : public JobObjectBase, public IGeoPos
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoLinearPos() = default;
        /// @brief Destructor
        virtual ~JobObjGeoLinearPos() noexcept = default;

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
        JobResult getGeoParamMax(double& pathWayPos) final;
        JobResult getGeoPosPathLength(double& wayPosMax) final;
        JobResult getFlagPosMove(bool& flagPosMove) final;

        JobResult setGeoPosStart(const ::motion::core::cmd::PositionT& newPos) final;
        JobResult setGeoPosEnd(const ::motion::core::cmd::PositionT& newPos) final;
        void setPosCapInfo(const ::motion::core::cmd::PosCap posCap) final;
        void setDirty() final;

      private: // methods

        // Helper methods
        // *****************************************

        /// @brief Set a new position for the geometry to destination reference (internal values are invalidated/updated).
        /// Dependend on m_posCap unused position coordinate are reset to default unused value.
        /// 
        /// @param[in]  newPos      new position
        /// @param[out] destPos     destination for the new position
        void setGeoPos(const ::motion::core::cmd::PositionT& newPos, ::motion::core::cmd::PositionT& destPos);

        /// @brief Calculates the geometry data (e.g. pathLength, ipoLength)
        void calcGeoData();

        /// @brief Check if geometry data is consistent. If not, a prepare geometry will be called to calculate valid geometry data.
        void checkValidGeoData();


      private: // data

        // **************** Geometry data **************************
        ::motion::core::IGeoPosPtr m_iGeoPosPtr{this};                                  ///< (OUTPUT) interface for position part of the geometry
        ::motion::core::cmd::GroupParamGeometry m_groupParGeometry {cmd::GroupParamGeometry::SINGLE_PARAMETRIZATION}; ///< (OUTPUT) group geometry parametrization of the geometry handler
        bool m_dirtyFlag {true};                                                        ///< the dirty flag signals, that the geometry is invalid and needs to be recalculated
        std::atomic_uint32_t m_consistencyCounter {1};                                  ///< counter for the consistency check
        ::motion::core::cmd::PositionT m_startPos {0.0, 0.0, 0.0};                      ///< used for interpolating start position (moveLinear:PCS) 
        ::motion::core::cmd::PositionT m_endPos {0.0, 0.0, 0.0};                        ///< used for end pos in path calculation (moveLinear:PCS)
        ::motion::core::cmd::PositionT m_normedDeriv {0.0, 0.0, 0.0};                   ///< unit vector from SP to EP
        double m_pathWayPos {};                                                         ///< path length of the geometry
        const GeoPosPathType m_geoPosPathType {GeoPosPathType::LINEAR};                 ///< path type of linear movement
        ::motion::core::cmd::PosCap m_posCap {::motion::core::cmd::PosCap::NO_POS};     ///< position type information
        bool m_flagPosMove {false};                                                     ///< flag if there is some pos movement at command

      };
    }
  }
}
