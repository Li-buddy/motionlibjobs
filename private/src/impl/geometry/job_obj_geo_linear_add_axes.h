#pragma once

/// @file
///
/// This header file is part of the motion library and implements the job object
/// for linear geometry additional axes.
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
#include "motion/jobs/interface/i_geo_add_axes.h"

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

      /// Supports the geometry interface for path and setpoint calculation of additional axes
      /// https://inside-docupedia.bosch.com/confluence/x/rhidjQ
      class JobObjGeoLinearAddAxes : public JobObjectBase, public IGeoAddAxes
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoLinearAddAxes() = default;
        /// @brief Destructor
        virtual ~JobObjGeoLinearAddAxes() noexcept = default;

        // Implementation of IAmCreatable interface
        // *****************************************

        IAmCreatable* createNew() const override;
        IDType getID() const override;

        // Implementation of IJobObject interface
        // *****************************************

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) final;
        JobResult registerInputs(motion::core::job::IJobDataHandler* handler) final;
        std::string getJobString( ) const final;
        bool copyToInsertCmd() const final { return false;}

        // Implementation of IGeoAddAxes interface
        // *****************************************

        JobResult getGeoAddAxes(double pathWay, double* addAxesPos, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoAddAxesStart(double* addAxesPos) const final;
        JobResult getGeoAddAxesEnd(double* addAxesPos) const final;
        JobResult getGeoAddAxesDeriv(double pathWay, double* deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoParamMax(double& pathWayAddAxes) final;
        JobResult getGeoAddAxesPathLength(double& wayAddMax) final;
        GeoAddAxesPathType getGeoAddAxesPathType() const override;
        const ::motion::core::cmd::AxisInfo* getAddAxesTypeInfo() const final;
        JobResult getFlagAddAxesMove(bool& flagAddAxesMove) final;

        JobResult setGeoAddAxesStart(const double* newAddAxesPos) final;
        JobResult setGeoAddAxesEnd(const double* newAddAxesPos) final;
        void setAddAxesTypeInfo(const ::motion::core::cmd::AxisInfo* addAxesType) final;
        std::uint32_t getConsistencyCounter() const final;
        void setDirty() final;


      private: // methods

        // Helper methods
        // *****************************************

        /// @brief Calculates the geometry data (e.g. pathLength, ipoLength)
        void calcGeoData();

        /// @brief Check if geometry data is consistent. If not, a prepare geometry will be called to calculate valid geometry data.
        void checkValidGeoData();

      private: // data

        // **************** Geometry data **************************
        ::motion::core::IGeoAddAxesPtr m_iGeoAddAxesPtr{this};                          ///< interface for the additional axes part of the geometry
        const IObjPtr* m_iObjPtr {};                                                    ///< (INPUT) pointer to associated motion object
        bool m_dirtyFlag {true};                                                        ///< the dirty flag signals, that the geometry is invalid and needs to be recalculated
        std::atomic_uint32_t m_consistencyCounter {1};                                  ///< counter for the consistency check
        double m_startPos[MAX_AXES_PER_KIN] {};                                         ///< used for interpolating start position (moveLinear:PCS)
        double m_endPos[MAX_AXES_PER_KIN] {};                                           ///< used for end pos in path calculation (moveLinear:PCS)
        double m_normedDeriv[MAX_AXES_PER_KIN] {};                                      ///< unit vector from SP to EP
        double m_pathWayAddAxes {};                                                     ///< path way of the sub geo add axes
        const GeoAddAxesPathType m_geoAddAxesPathType {GeoAddAxesPathType::LINEAR};     ///< path type of linear movement
        ::motion::core::cmd::AxisInfo m_addAxesTypeInfo[MAX_AXES_PER_KIN] {};           ///< position type information
        std::vector<std::uint32_t> m_iterAxes {};                                            ///< indexes of additional axes
        double m_rotToLinFactor {1.0};                                                  ///< factor to convert a rotational way into a translatorical way
        bool m_flagAddAxesMove {false};                                                 ///< flag if there is some ori additional axes at command

      };
    }
  }
}
