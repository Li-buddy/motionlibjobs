#pragma once

// ---------------------------------------------------------------------------
//
/// @file       job_obj_mcs.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2020
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements the job object for
/// MCS transformations.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <memory>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/i_job_obj_mcs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/common/interface/i_dia.h"

#include "motion/kinematics/defines/joint_trafo_defs.h"
#include "job_obj_mcs_fallback_cartesian.h"
#include "wcs_coord_sys.h"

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
namespace motion
{
  namespace core
  {
    class IContainer;
    class IObjMaster;

    namespace joint_trafo
    {
      class IJointTrafo;
    }
  }
}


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
      /// @class JobObjMCS
      /// Job object for MCS transformations.
      class JobObjMCS : public JobObjectBase, public IJobObjMCS, public JobObjMCSFallbackCartesian
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjMCS();
        /// @brief Destructor
        virtual ~JobObjMCS() noexcept override = default;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        JobResult setJobData(const IContainer* jobData) final;
        const IContainer* getJobData() const final;
        std::string getJobString( ) const final;
        JobResult setCmdOptMetaInfo(const OptMetaInfo optMetaInfo) final;
        OptMetaInfo getCmdOptMetaInfo() const final;
        JobResult checkParameter(const IContainer* optValues, dia::IDia* diagnosis) const final;

        // IJobObjMCS  
        std::int32_t getPointOfWorkIndex() const final;
        motion::core::joint_trafo::JntTrafoResult getAdditionalJointPoses(const ::motion::core::cmd::KinPose& kinPoseIn, std::unique_ptr<::motion::core::cmd::PoseT[]>& jointsPoses) final;
        JobResult getAllJointTrafoCapabilities(::motion::core::joint_trafo::AllCapabilities& allCapa) const final;
        void reinitTrafoForUnbufferedCmd() final;

      private: // methods

        /// @brief Job for backward transformation
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult bwdTrafo(const JobListContext &context);

        /// @brief Job for backward transformation
        /// @param[in]  mcsPos     MCS Position
        /// @param[out] acsPos     calculated ACS position
        /// @return     STATUS_OK, when okay.
        JobResult bwdTrafo(const cmd::KinPose& mcsPos, cmd::KinPose& acsPos);

        /// @brief Job for forward transformation
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult fwdTrafo(const JobListContext &context);

        /// @brief Job for init the axis transformation
        /// @return     STATUS_OK, when okay.
        JobResult initTrafo();

        /// @brief Job for determination of axis hints
        /// @return     STATUS_OK, when okay.
        JobResult determineAxisHints();

        /// @brief General init for the axis transformation (which is only done once)
        /// @return     STATUS_OK, when okay.
        JobResult generalInitTrafo();

        /// @brief Command init for the axis transformation (which is done once per command)
        /// @return     STATUS_OK, when okay.
        JobResult cmdInitTrafo();

        /// @brief Check, if the currently assigned axes fit to the required axes of the joint transformation (called in context of cmdInitTrafo() )
        /// @return     STATUS_OK, when okay.
        JobResult checkAxisTypes();

        /// @brief Get the point-of-work for the given trafo
        /// @param[in]  trafoName     name of the axis trafo
        /// @param[out] pow           point of work
        /// @return     true, when okay. false, when the trafo was not found.
        bool getPOW(const char* trafoName, joint_trafo::JntTrafoType& pow) const;

        /// @brief Job for calculation of orientation from axis values in case of an axes based ori
        /// 
        /// job only exists in case of m_pow == JntTrafoType::ORIENTATION
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult calcOriFromAxValues(const JobListContext& context);

        /// @brief Job for calculation of orientation from axis values in case of an axes based ori
        /// 
        /// job only exists in case of m_pow == JntTrafoType::ORIENTATION
        /// @param[in]  poseWithoutOri     KinPose without orientation part
        /// @param[out] poseWithOri        KinPose including orientation part
        /// @return     STATUS_OK, when okay.
        JobResult calcOriFromAxValues(const cmd::KinPose& mcsPos, cmd::KinPose& acsPos);

        /// @brief Job for removing orientation part from KinPose
        /// 
        /// job only exists in case of m_pow == JntTrafoType::ORIENTATION
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult removeOriFromPose(const JobListContext& context);

        /// @brief Job for WCS backward transformation
        /// 
        /// job only exists in case of m_pow == JntTrafoType::BASE
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult bwdTrafoWCS(const JobListContext& context);

        /// @brief Job for WCS forward transformation
        /// 
        /// job only exists in case of m_pow == JntTrafoType::BASE
        /// @param[in,out]  context     trafo context
        /// @return     STATUS_OK, when okay.
        JobResult fwdTrafoWCS(const JobListContext& context);

        /// @brief checks if orientation trafo is of type axisOri
        /// @return true  orientation trafo is of type axisOri
        bool isAxisOri();

      private: // types

        /// @brief internal type for the usage mode
        enum class UsageMode
        {
          USE_MCS_SET,          ///< "standard" use-case: use the commanded MCS set, maybe BASE, ORI or ADDITIONAL pow
          USE_FALLBACK_MCS,     ///< use the fallback MCS when the configuration is unambiguous and no MCS set is explicitly commanded, maybe BASE or ORI pow
          USE_CARTESIAN,        ///< use the cartesian simple trafo (no MCS set commanded and fallback is not possible), only BASE pow
        };

      private: // data

        static const Section* GEO_JOBLIST_SECTIONS[static_cast<int>(joint_trafo::JntTrafoType::ADDITIONAL) + 1];   ///< sections in which the jobs of the geometry job list should be put
        static const Section* FWD_TRAFO_SECTIONS[static_cast<int>(joint_trafo::JntTrafoType::ADDITIONAL) + 1];     ///< sections in which the jobs of the forward trafo job list should be put
        static const Section* BWD_TRAFO_SECTIONS[static_cast<int>(joint_trafo::JntTrafoType::ADDITIONAL) + 1];     ///< sections in which the jobs of the backward trafo job list should be put

        cmd::OptMCS m_jobContainer;                           ///< container with job parameters
        cmd::OptionMCST m_mcsData;                            ///< MCS parameter of the cmd option.
        std::shared_ptr<joint_trafo::IJointTrafo> m_trafo {}; ///< pointer to the joint transformation
        joint_trafo::JntTrafoType m_pow {};                   ///< POW of the joint transformation
        std::array<double, MAX_AXES_PER_KIN> m_axsOffsets {}; ///< zero point offsets for joint trafo axes; not used for the cartesian simple trafo
        OptMetaInfo m_optMetaInfo {};                         ///< context in which this job object got added to a command
        std::shared_ptr<WcsCoordSys> m_wcsCoordSys {};        ///< pointer to the wcs coord sys class

        joint_trafo::CmdLocalData m_localData {};             ///< local data for the joint transformation

        const motion::core::ICmdPtr* m_cmd {};                       ///< (INPUT) cmd in which this job runs.
        const motion::core::cmd::CmdTargetKinPose* m_cmdKinPose {};  ///< (INPUT) commanded pose (includes hints for joint trafo)
        const KinStartPos* m_startPosACS{};                          ///< (INPUT) start position of the command in ACS (required for init of the joint transformation)
        const cmd::CmdKinPosition* m_endPosACS {};                   ///< (INPUT) end position of the command in ACS (when start pos is not avaiable - in a non-motion command)
        const IGeometryReadPtr* m_geoIF {};                          ///< (INPUT) read-only geometry interface to determine start and end position of the command
        const motion::core::OriDir1D* m_oriDir1D {};                 ///< (INPUT) optional direction for 1D orientation movement
        const motion::core::KinCapabilities* m_capabilities {};      ///< (INPUT) capabilities of the kinematics
        motion::core::ForbidWCSCommandingJD m_forbidWCSCmd {};       ///< (OUTPUT) flag that indicates that commanding in WCS is forbidden, depending on WCS transformation capabilities for POW==BASE
        motion::core::ForbidWCSCommandingJD* m_forbidWCSCmdPtr {};   ///< (INPUT) pointer to flag that indicates that commanding in WCS is forbidden, depending on WCS transformation capabilities for POW!=BASE

        const KinematicsPos* m_poseWithoutOri {};            ///< (INPUT)  kinPose axis orientation (backward transformation in execution joblist)
        KinematicsPos m_poseWithOri;                         ///< (OUTPUT) kinPose with axis + real orientation (backward transformation in execution joblist)

        bool m_gotJointsPositionErr {false};     ///< variable to prevent multiple error messages during reading of the joints positions

        bool m_validHints {};            // indicates that hints should be used
        double m_hintValue {};           // axis hints for backward transformation
        std::uint16_t m_oriAxIdx {};          // idx of orientation axis
        cmd::AxisInfo m_hintMeanings[MAX_AXES_PER_KIN] {}; // meanings for hints

        UsageMode m_usageMode {};        // usage mode of the joint transformation
      };
    }
  }
}
