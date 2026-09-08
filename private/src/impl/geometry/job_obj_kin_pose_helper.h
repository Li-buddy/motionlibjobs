#pragma once

/// @file
///
/// @brief This header file is part of the motion library and implements the job object
/// to provide additional information (e.g. kinPoseInfo, kinAxsCfgData, ...) for the JobObjCyclicSetPointPcs.
/// The jobObject is only used in the command KinCmdCyclicSetPointPCS.
///
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/core/internal/i_obj_master.h"
#include "motion/jobs/geometry/geometry_handler.h"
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
      /// @brief jobObject for basic functionality (e.g. kinPoseInfo, kinAxsCfgData, ...), if you do not need the jobObjGeoBase for geometry functionality
      ///
      class JobObjKinPoseHelper : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjKinPoseHelper();
        /// @brief Destructor
        virtual ~JobObjKinPoseHelper() noexcept = default;

        // Implementation of IAmCreatable interface
        // *****************************************

        IAmCreatable* createNew() const final;
        IDType getID() const final;

        // Implementation of IJobObject interface
        // *****************************************

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) override;
        virtual JobResult registerInputs(motion::core::job::IJobDataHandler* handler) override;
        std::string getJobString( ) const final;
        bool copyToInsertCmd() const final { return false;}

      private: // methods

        // Job methods
        // *****************************************

        /// @brief Initialize command's kinematics pose info:
        ///        kinPoseInfo         some additional data, e.g. pos and ori capabilities
        /// @return   Status = STS_OK, when everything is okay.
        JobResult initKinPoseInfo();

        /// @brief Initialization job for kinematics axes configuration access
        ///
        /// @return     STATUS_OK, when okay.
        JobResult initKinAxsCfg();

        /// @brief Initializes some base data of the JobObj, like rel/abs, ipoCOS, ...
        /// @return   Status = STS_OK, when everything is ok
        JobResult initBaseData();

        /// @brief generates the KinPoseInfo and publish it as jobData
        /// @return   Status = STS_OK, when everything is ok, else ori capabilities are not supported
        JobResult generateKinPoseInfo();

        /// @brief Execution job (call the geometry job list)
        ///
        /// @return     STATUS_OK, when okay.
        JobResult callGeometryJobList();

        //! @brief Job for trafo joblists modulo calculation
        //! @param[in,out] context      context with position data
        //! @return        STATUS_OK, when okay.
        JobResult moduloCalculation(const JobListContext& context);

        //! @brief Checks if axis exists and calculates in case of modulo the modulo position
        //! @param[in]     crdIdx     the index of kinematics slave
        //! @param[in,out] pos        position
        //! @return        true, when slave exists
        bool moduloACS(std::uint32_t crdIdx, double& pos);

        /// @brief Convert the axis type to axis info
        /// @param[in] axsType axsType
        /// @return AxisInfo
        cmd::AxisInfo toAxisInfo(const cfg::AxsType& axsType);

      private: // data
        //
        // **************** Preparation data **************************
        const motion::core::ICmdPtr* m_cmd {};                          ///< (INPUT) cmd in which this job runs.
        KinAxsCfg m_kinAxsCfg;                                          ///< (OUTPUT) Array for kinematics axes configuration access

        const IObjPtr* m_iObjPtr{};                                     ///< (INPUT) pointer to the associated motion object
        const CmdMainDiagnosis* m_cmdMainDiag{};                        ///< (INPUT) pointer to main diagnosis of calling command

        motion::core::JointTrafoCapabilities m_capabilities {};         ///< (MUTABLE OUTPUT) Capabilities of all active joint trafos (written by MCS JobObjects)

        motion::core::KinPoseInfoJD m_kinPoseInfo {};                   ///< additional information for command's kinematics poses
        IpoKinPos m_ipoKinPos {};                                       ///< (OUTPUT) interpolated kinematics position in ACS
        const KinematicsPos* m_geoIpoPos {};                            ///< (INPUT) the interpolated kinematics position
        motion::core::KinPoseCapACSJD m_kinPoseCapACS {};               ///< (OUTPUT) capabilities of the kinematics pose in ACS


        IObjMaster* m_objMaster {};                                     ///< pointer to associated master object

        // **************** Geometry data **************************
        GeometryHandler m_geometryHandler {};                           ///< path geometry handler
        motion::core::IGeometryReadWritePtr m_iGeoItfPtr {};            ///< (OUTPUT) geometry interface for write + read access to all geometry data
        motion::core::IGeometryReadPtr m_iGeoReadItfPtr {};             ///< (OUTPUT) geometry interface for only read access to all geometry data
        motion::core::KinCapabilities m_kinCapabilities {};             ///< (OUTPUT) resulting capabilities of the kinematics

        // **************** diagnostic data ************************
        dia::IDia* m_diagnosis{};                                       ///< diagnosis object of the related motion object
        std::uint32_t m_mainDiagCode{};                                 ///< main diagnosis code to use for logs
      };
    }
  }
}
