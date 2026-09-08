#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_obj_kin_common.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2020
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the job object for
//! common jobs of kinematics'.
//
// ---------------------------------------------------------------------------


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
      //! This macro prints the given parameter as string.
      #define _CLASS_NAME_(x)   (           # x )
      //! This macro maps the given parameter to a macro that prints it as string.
      #define CLASS_NAME(x)     (_CLASS_NAME_(x))
      
      
      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------
      
      
      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class JobObjKinCommon
      //! This is the interface for the common jobs of kinematics.
      class JobObjKinCommon : public JobObjectBase
      {
      public: // methods

        //! @brief Constructor
        explicit JobObjKinCommon() = default;
        //! @brief Destructor
        virtual ~JobObjKinCommon() noexcept = default;

        //! @brief This method returns the class name.
        //!
        //! @return                      Return class name.
        static const char* getClassName(void) { return (CLASS_NAME(JobObjKinCommon)); }

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;

        IAmCreatable *createNew() const final;
        IDType getID() const final;

        std::string getJobString( ) const final { return ""; }
        bool copyToInsertCmd() const final { return false;}
        JobResult copyOutputs(IJobObject* destObj) const final;
        

      private: // methods

        //! @brief Initilization job for kinematics axes configuration access
        //!
        //! @return     STATUS_OK, when okay.
        JobResult initKinAxsCfg( );

        /// @brief Transforms the calculated end position from targetCOS to ACS
        /// @return   Status = STS_OK, when everything is okay.
        JobResult setCmdEndPosACS();

        //! @brief Execution job (call the geometry job list)
        //!
        //! @return     STATUS_OK, when okay.
        JobResult callGeometryJobList( );

        //! @brief Job for trafo joblists modulo calculation
        //! @param[in,out] context      context with position data
        //! @return        STATUS_OK, when okay.
        JobResult moduloCalculation(const JobListContext &context);

        //! @brief Checks if Coordinate exists and calculates in case of modulo the modulo position
        //! @param[in]     crdIdx     the index of kinematics slave
        //! @param[in,out] pos        position
        //! @return        true, when slave exists
        bool moduloCoordinate( std::uint32_t crdIdx, double &pos );

        //! @brief job to calculate the effective start and end positions in ACS
        //!
        //! @return     STATUS_OK, when okay.
        JobResult calcPosACS();

        //! @brief job to check the position limits
        //!
        //! @return     STATUS_OK, when okay.
        JobResult checkPosACS();

        /// @brief Convert the axis type to axis info
        /// @param[in] axsType axsType
        /// @return AxisInfo
        cmd::AxisInfo toAxisInfo(const cfg::AxsType& axsType);

      private: // data
        // **************** Configuration data of slaves *************************
        const IObjPtr* m_iObjPtr{};                        ///< (INPUT) pointer to the associated motion object
        cfg::IKinCfg const* m_kinCfg {};                   ///< (INPUT) Interface of kinematics config

        KinAxsCfg m_kinAxsCfg;                             ///< (OUTPUT) Array for kinematics axes configuration access
        cmd::CmdKinPosition m_cmdEndPosACS;                ///< (OUTPUT) absolute ACS target position of the cmd
        VelDriveSLSKinJD m_velDriveSLS {};                 ///< (OUTPUT) save limited speed velocity for kinematic
        motion::core::KinPoseCapACSJD m_kinPoseCapACS {};  ///< (OUTPUT) capabilities of the kinematics pose in ACS

        cmd::KinPose m_startPosACS{};                 //!<  calculated ACS start position
        cmd::KinPose m_endPosACS{};                   //!<  calculated ACS end position
        
        SuppressCheckAxisPosLimitsInPrepJD m_suppressCheckAxisPosLimits {false};  ///< (OUTPUT/INPUT) This flag signals that the check of axis position limits at start/end point of cmd should be suppressed in the preparation of the command.
        KinFeedrateScalingFactorJD m_kinFeedrateScalingFactor {1.0};              ///< (OUTPUT/INPUT) Factor for feedrate scaling, e.g. used for cut comp circles

        // **************** Execution data *************************
        const ICmdPtr* m_cmd {};                      //!< (INPUT) cmd in which this job runs.
        const InterpolatedLength* m_ipoLength {};     //!< (INPUT) interpolated length from the ipo (as input for the geometry job list)
        IpoKinPos m_ipoKinPos {};                     //!< (OUTPUT) interpolated length from the ipo (as input for the geometry job list)

        // **************** Geometry data **************************
        const KinematicsPos *m_geoIpoPos{};           //!< (INPUT) the interpolated kinematics position
        const IGeometryReadPtr* m_iGeoIf {};          ///< (INPUT) pointer to the geometry read interface
      };
    }
  }
}
