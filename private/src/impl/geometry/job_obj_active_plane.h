#pragma once

/// @file
///
/// This file is part of the motion library and defines the JobObject for the active plane (for kinematics command option).
///
/// SPDX-FileCopyrightText: Copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_active_plane.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"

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
// Name Spaces
// ---------------------------------------------------------------------------

namespace motion
{
  namespace core
  {
    namespace job
    {

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This is the JobObject for the active plane.
      class JobObjActivePlane : public JobObjectBase, public IActivePlane
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjActivePlane() = default;
        /// @brief Destructor
        virtual ~JobObjActivePlane() noexcept = default;


        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable* createNew() const final;
        IDType getID() const final;
        std::string getJobString() const final;
        JobResult setJobData(const IContainer* optValues) final;
        const IContainer* getJobData() const final;


        cmd::PositionT getPlaneCoordFromPos3(const cmd::PositionT& posPCS) const final;
        cmd::Position2DT getPlaneCoordFromPos2(const cmd::PositionT& posPCS) const final;
        std::array<std::uint8_t, MAX_POS_CRDS> getPlaneCoordIdx() const final;
        double getPlaneCoordFromPos(const cmd::PositionT& pos, cmd::ActivePlaneCoordIdx idx) const final;
        std::uint8_t getPlaneCoordIdx(cmd::ActivePlaneCoordIdx idx) const final;
        bool isPlaneCoordAvailable(cmd::ActivePlaneCoordIdx idx) const final;
        void setPosFromPlaneCoord3(const cmd::PositionT& newCoords, cmd::PositionT& posPCS) const final;
        void setPosFromPlaneCoord2(const cmd::Position2DT& newCoords, cmd::PositionT& posPCS) const final;

      private: // methods

        std::array<std::uint8_t, MAX_POS_CRDS> getCoordIdxInternal() const;
        std::uint8_t getCoordIdxInternal(cmd::ActivePlaneCoordIdx idx) const;
        bool isPlaneCoordAvailable(std::uint8_t idx) const;

      private: // data

        const IGeometryRead* m_iGeoIf {};          ///< (INPUT) this is the geometry interface for reading the PosCapabilities

        IActivePlanePtr m_actPlaneIf;                                             ///< OUTPUT: provide interface for active plane handling
        cmd::OptActivePlaneData m_cmdData {{cmd::ActivePlane::XY_PLANE, false}};  ///< command data of the command option
      };
    }
  }
}
