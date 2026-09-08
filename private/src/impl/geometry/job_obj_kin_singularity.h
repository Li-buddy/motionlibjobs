#pragma once

/// @file
///
/// This file is part of the motion library and defines a job object for
/// detection and handling of singularities caused by the kinematics MCS transformation.
/// Link to the concept: https://inside-docupedia.bosch.com/confluence/x/T8Mvsw
///
/// @copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"

#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/kinematics/defines/eigen3.h"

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

      /// @brief This is the JobObject for detection and handling of singularities caused by the kinematics MCS transformation.
      class JobObjKinSingularity final : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjKinSingularity() = default;
        /// @brief Destructor
        ~JobObjKinSingularity() noexcept final = default;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable* createNew() const final;
        IDType getID() const final;
        inline bool copyToInsertCmd() const final
        {
          return false;
        }

      private: // methods
        // -------------------- jobs of the JobObject ---------------------

        /// @brief Job, that probes the Cartesian path for singularities
        /// @return success or error
        JobResult detectSingularityJob();

        /// @brief Job, handles the detected singularities
        /// @return success or error
        JobResult handleSingularityJob() const;


        // -------------------- internal methods of the JobObject ---------------------
        using AcsVector = Eigen::Vector<double, MAX_AXES_PER_KIN>;

        /// @brief this method calculates the maximum deviation from the linear path if a moveDirect command would be inserted between startMoveDirectIpo and endMoveDirectIpo
        /// @param[in] ipoParamStart  the ipo value representing the start of the potentially inserted moveDirect command
        /// @param[in] ipoParamEnd    the ipo value representing the end of the potentially inserted moveDirect commend
        /// @param[in] acsValuesStart the ACS values at ipoParamStart
        /// @param[in] acsValuesEnd   the ACS values at ipoParamEnd
        /// @param[out] maxDeviation  the deviation
        /// @return success or error
        JobResult findMaxDeviation(double ipoParamStart, double ipoParamEnd, const AcsVector& acsValuesStart, const AcsVector& acsValuesEnd, double& maxDeviation) const;

        /// @brief calculates the ACS Position at a given IPO Length
        /// @param[in] ipoParam       the ipo value representing the start of the potentially inserted moveDirect command
        /// @param[out] acsValues     the ACS-Position at the given IPO length
        /// @return STS_OK if succesfull or an error code when running the geometry job list fails
        JobResult getAcsValuesAtIpo(double ipoParam, JobObjKinSingularity::AcsVector& acsValues) const;

        /// @brief checks for singularities in a given segment by splitting it into regions of approximately constant slope (see isApproxDirect()) and detecting a range that exceeds the allowed slope (see handleDirectSegment())
        /// @param[in] ipoParamFrom       ipo value at start of segment
        /// @param[in] acsValuesFrom      acs pos at start of segment
        /// @param[in] ipoParamTo         ipo value at end of segment
        /// @param[in] acsValuesTo        acs pos at end of segment
        /// @retval STS_OK                if end of singularity was not found before the end of the segment
        /// @retval STS_CHECK_FAILED      if a singularity was found
        /// @retval ERR_TRAFO_UNREACHABLE if the path went through the unreachable area
        JobResult checkSegment(double ipoParamFrom, const AcsVector& acsValuesFrom, double ipoParamTo, const AcsVector& acsValuesTo);

        /// @brief determines if the positions fromPos, midPos, endPos are approximately a direct movement (i.e. the axis values are interpolated linearly)
        /// @param[in] ipoParamFrom       ipo value at start of segment
        /// @param[in] acsValuesFrom      acs pos at start of segment
        /// @param[in] ipoParamMid        ipo value at chosen position inside of segment
        /// @param[in] acsValuesMid       acs pos at chosen position inside of segment
        /// @param[in] ipoParamTo         ipo value at end of segment
        /// @param[in] acsValuesTo        acs pos at end of segment
        /// @retval true    if path described by given positions is approximately a direct movement
        /// @retval false   otherwise
        bool isApproxDirect(double ipoParamFrom, const AcsVector& acsValuesFrom, double ipoParamMid, const AcsVector& acsValuesMid, double ipoParamTo, const AcsVector& acsValuesTo);

        /// @brief checks if an approximately linear segment contains a jump or exceeds a threshold slope
        /// @param[in] ipoParamFrom       ipo value at start of segment
        /// @param[in] acsValuesFrom      acs pos at start of segment
        /// @param[in] ipoParamTo         ipo value at end of segment
        /// @param[in] acsValuesTo        acs pos at end of segment
        ///
        /// @retval STS_OK    if no singularity range was found yet, and the search should be continued
        /// @retval STS_CHECK_FAILED   if a range with too high slope was discovered, so that the search can be stopped
        JobResult handleDirectSegment(double ipoParamFrom, const AcsVector& acsValuesFrom, double ipoParamTo, const AcsVector& acsValuesTo);

        /// @brief calculates the IPO parameters for the moveDirect command
        /// @param[in] singularityEps         epsilon value for singularity handling
        /// @param[out] ipoParamStart         calculated start IPO parameter
        /// @param[out] ipoParamEnd           calculated end IPO parameter
        /// @param[out] endWithMoveDirect     flag indicating if command ends with moveDirect
        JobResult calculateMoveDirectIpoParams(double singularityEps, double& ipoParamStart, double& ipoParamEnd, bool& endWithMoveDirect) const;

        /// @brief calculates ACS positions at start and end of moveDirect command and kinPose at start
        /// @param[in] ipoParamStart          start IPO parameter of the moveDirect command
        /// @param[in] ipoParamEnd            end IPO parameter of the moveDirect command
        /// @param[out] acsValuesStart        ACS values at start of the moveDirect command
        /// @param[out] acsValuesEnd          ACS values at end of the moveDirect command
        /// @param[out] kinPoseStart          kinematic pose at start of the moveDirect command
        /// @return success or error
        JobResult calculateMoveDirectPositions(double ipoParamStart, double ipoParamEnd, AcsVector& acsValuesStart, AcsVector& acsValuesEnd, motion::core::cmd::KinPose& kinPoseStart) const;

        /// @brief sets the diagnoses for disabled singularity handling. Singularity data is taken from m_firstKinSingularity
        /// @return success or error
        void setDiagnosesForDisabledSingularityHandling() const;

        /// @brief checks the singularity's range and the deviation from the original command and sets the correct diagnoses if either is too large
        /// @param[in] singularityEps         epsilon value for singularity handling
        /// @param[in] ipoParamStart          start IPO parameter of the moveDirect command
        /// @param[in] ipoParamEnd            end IPO parameter of the moveDirect command
        /// @param[in] acsValuesStart         ACS values at ipoParamStart
        /// @param[in] acsValuesEnd           ACS values at ipoParamEnd
        /// @return success or error
        JobResult checkRangeAndDeviation(double singularityEps, double ipoParamStart, double ipoParamEnd, const AcsVector& acsValuesStart, const AcsVector& acsValuesEnd) const;

        /// @brief creates and inserts the moveDirect command
        /// @param[in] acsValuesEnd           ACS values at end of the moveDirect command
        /// @param[in] kinPoseStart           kinematic pose at start of the moveDirect command
        /// @return success or error
        JobResult createAndInsertMoveDirectCommand(const AcsVector& acsValuesEnd, const cmd::KinPose& kinPoseStart) const;

        /// @brief sets the NoBlendingToPrevCmd job data of the given command to true
        /// @param[in] command     the command of which to set the NoBlendingToPrevCmd job data to true
        static void setNoBlendingToPrevCommand(const cmd::kin::IKinCmd* command);

        /// @brief splits the original command
        /// @param[in] ipoParam            IPO parameter to split the original command at
        /// @return success or error
        JobResult splitOriginalCommand(double ipoParam) const;

        /// @brief Check, if the found singularity is a real singularity or just a modulo gap of one axis
        /// @param[in] singularity         Data of the found singularity
        /// @return true, when its just a modulo gap; false, when its really a singularity
        bool singularityIsAxisModulo(const cmd::FirstKinSingularityT& singularity) const;

      private: // data
        cmd::kin::IKinCmd* m_kinCmd {};                      ///< (INPUT) cmd in which this job runs
        IObjKin* m_kinObj {};                                ///< (INPUT) kinematics object in which this job runs
        dia::IDia* m_dia {};                                 ///< (INPUT) diagnosis of the motion object
        const KinAxsCfg* m_kinAxsCfg {};                     ///< (INPUT) Array for kinematics axes configuration access
        const cfg::IKinCfg* m_kinCfg {};                     ///< (INPUT) pointer to the kinematics configuration
        cmd::IInsertCmdHelper* m_insertCmdHelper {};         ///< (INPUT) Interface for the insert command helper
        cmd::ISplitCmdHelper* m_splitCmdHelper {};           ///< (INPUT) Interface for the split command helper

        IGeometryReadWrite* m_geoIF {};                      ///< (INPUT) read/write geometry interface to determine the interpolation length of the command and modify start/end position
        const KinematicsPos* m_geoIpoPosACS {};              ///< (INPUT) ACS position as a result of the geometry JobList call

        FirstKinSingularity m_firstKinSingularity {};        ///< (INPUT/OUTPUT) mutable container for the first found singularity
        SuppressSingularityDetectionJD m_suppressSingularityDetection {false};         ///< (INPUT/OUTPUT) This flag signals that the singularity detection should be suppressed in the preparation of the command. It can be set by other job

      };
    }
  }
}
