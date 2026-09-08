#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the job object for save limited speed for movedirectn handling.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/common/interface/i_dia.h"
#include "motion/jobs/interface/i_geometry_read.h"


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

      /// @brief This is the job object class for the save limited speed functionality for move direct.
      class JobObjSLSMoveDirect : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjSLSMoveDirect() = default;
        /// @brief Destructor
        virtual ~JobObjSLSMoveDirect() noexcept = default;

        /// @brief This method returns the class name.
        /// @return   Return class name.
        static const char* getClassName(void) { return (CLASS_NAME(JobObjSLSMoveDirect)); }

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;

        IAmCreatable *createNew() const final;
        IDType getID() const final;

        std::string getJobString( ) const final { return ""; }
        bool copyToInsertCmd() const final { return false;}
        JobResult copyOutputs(IJobObject* destObj) const final;
        

      private: // methods

        /// @brief determine drive-SLS velocity for kinematics out of slave axes drive-SLS velocities.
        /// @return STATUS_OK, when okay.
        JobResult calcSLSMoveDirect();

      private: // data
        // **************** Configuration data of slaves *************************
        const IObjPtr* m_iObjPtr {};              ///< (INPUT) pointer to the associated motion object

        const IGeometryReadPtr* m_iPathGeoPtr {}; ///< (INPUT) provided path geometry interface
        VelDriveSLSKinJD m_velKinSLS {};               ///< (OUTPUT) save limited speed velocity for kinematic
      };
    }
  }
}
