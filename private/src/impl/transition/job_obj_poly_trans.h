#pragma once

/// @file job_obj_poly_trans.h
///
/// This source file is part of the motion library and implements the job object for the polynomial transition option 
/// to insert a polynomial between two commands
/// 
/// @SPDX-FileCopyrightText: @copyright  (c) 2021-25 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/math/interface/i_polynomial.h"
#include "motion/math/defines/spline_statusdefs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/jobs/interface/i_job_feedgroup.h"
#include "motion/jobs/defines/geo_defs.h"
#include "motion/jobs/interface/i_transition_path_adapt_fct.h"
#include "motion/jobs/interface/i_kin_cmd.h"

#include "helper/kin_pose_cos_trafo.h"

#include "motion/base/utility/key_value_pair_map_mutex.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace obj_manager
    {
      class IObjectManager;
    }
    namespace job
    {
      class IGeometryReadWrite;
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
    namespace transition
    {
      // ---------------------------------------------------------------------------
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------
      const double MIN_PATH_LENGTH = 100.0 / 1000.0 / 1000.0;         ///< minimum path length for polynomial transition  -- 100µm
      const double KEEP_WAY_OF_ORIGINAL_CMD = 1.0 / 1000.0 / 1000.0;  ///< keep at least this way of the original command (don't let it become to 0)  -- 1µm
      const double MIN_ANGLE = 1.0;                 ///< minimum angle for polynomial transition (0° == Tangetial movement)
      const double MAX_ANGLE = 179.0;               ///< maximum angle for polynomial transition (180° == direction change)

      const motion::core::IAmCreatable::IDType JOB_OBJECT_POLY_TRANS_ID = "motion::core::transition::JobObjPolyTrans";   ///< ID of the job object
      const motion::core::kv_pair::KeyType KEY_POLY_TRANS_CURVE_PARAM_FACTOR = "PolyTransCurveParamFactor";    ///< key for hidden user parameter to stretch/shrink curve param


      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      /// @brief defines the modification mode for the pre and post corner command
      enum class ModifyMode
      {
        MODIFY_PRE_CORNER,        ///< modify the previous corner command 
        MODIFY_POST_CORNER,       ///< modify the post corner command 
      };

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This is the job object class for polynomial transition
      class JobObjPolyTrans : public job::JobObjectBase, public job::ITransitionPathAdaptFct
      {
      public: // methods

        /// Constructor
        explicit JobObjPolyTrans( ) = default;
        /// Destructor
        virtual ~JobObjPolyTrans( ) noexcept;

        motion::core::job::JobResult addJobsToJoblist( job::IJobList* jobList, job::JobListTypes jobListType ) final;
        motion::core::job::JobResult registerOutputs( job::IJobDataHandler* handler ) final;
        motion::core::job::JobResult registerInputs( job::IJobDataHandler *handler ) final;

        motion::core::job::JobResult setJobData(const IContainer* optValues) final;
        const IContainer* getJobData() const final;
        motion::core::job::JobResult setCmdOptMetaInfo(const job::OptMetaInfo optMetaInfo) final;
        motion::core::job::OptMetaInfo getCmdOptMetaInfo() const final;
        std::string getJobString() const final;

        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;

        // from ITransitionPathAdaptFct interface
        void getDistances(double& d1, double& d2) const final;

      private:  // types

        /// @brief indicator of the iteration phase for the epsilon iteration
        enum class EpsIterationPhase
        {
          INITIAL,                  ///< very first step of the iteration
          MAX_SYMMETRIC_TEST,       ///< we test the max. symmetric lengths (L1==L2==min(maxL1, maxL2))
          SYMMETRIC_ITERATION,      ///< we do a symmetric iteration in which L1==L2  (upper and lower bounds have to be valid here)
        };

        /// @brief indicator which part of the kinPose is currently meant
        enum class KinPosePart
        {
          POS,       ///< position part of kinPose
          ORI,       ///< orientation part of kinPose
          ADD_AXS,   ///< additional axes part of kinPose
        };

        /// @brief internal eps iteration data
        struct EpsIterationData
        {
          EpsIterationPhase m_phase {EpsIterationPhase::INITIAL};   ///< iteration phase
          double m_upperBound {};                                   ///< upper bound for the iteration
          double m_lowerBound {};                                   ///< lower bound for the iteration
          double m_lastGoodLength {};                               ///< last length for L1/L2, that was okay (ensuring the given eps)
        };

      private:  // methods

        /// @brief Calculate and insert a polynomial between two commands, if the corner is suitable for this
        /// @return STS_OK or error code
        motion::core::job::JobResult calcAndInsertPolyAtCorner();

        /// @brief Check if both commands meet the requirements to be able to insert a polynomial
        /// @param[in]   nextCmd              pointer to the next command
        /// @param[in]   iFGPtrNext           pointer to FeedGroup Interface of next command
        /// @param[out]  cmdInsertionNeeded   should be a blending done here?
        /// 
        /// @return true, if the requirements are good
        motion::core::job::JobResult checkTransition(const cmd::ICmd* nextCmd, const ::motion::core::IJobObjFeedGroupPtr* iFGPtrNext, bool& cmdInsertionNeeded);

        /// @brief Calculate the maximum curve parameter using start and end point of inserted command
        /// @return calculated curve parameter
        double calcMaxCurveParam();

        /// @brief Insert the new command between the previous and post command using the command helper interface
        /// @return STS_OK or error code
        motion::core::job::JobResult insertCommand();

        /// @brief Parameterize the insert command by setting start and end point and polynomial data (derivations, curve parameter)
        /// @param[in]   pathGeometry     spline path geometry pointer of the insert command
        /// @return STS_OK or error code
        motion::core::job::JobResult parameterizeInsertCommand(motion::core::job::IGeometryReadWrite* pathGeometry);

        /// @brief setter for original path length before modifications from poly trans took place
        /// @param[in] length             path length to set in job object data
        void setOrigCmdLength(const double length){m_origCmdLengthBeforePolyTrans = length;};

        /// @brief getter for original path length before modifications from poly trans took place
        /// @return path length of original cmd before poly trans modifications
        double getOrigCmdLength(){return m_origCmdLengthBeforePolyTrans;};

        /// @brief Calculates the original ipo length of pre and post corner before poly trans modification take place.
        /// @param nextCmd                  pointer to the next command 
        /// @param ipoLengthPreCornerOrig   ipo length of pre corner cmd that can be used for l1 limitation
        /// @param ipoLengthPostCornerOrig  ipo length of post corner cmd that can be used for l2 limitation
        /// @return STS_OK                  everything ok
        ///         ERR_*                   pre and post corner lenghts couldn't be read from geo iface
        job::JobResult calcOrigLengthPreAndPostCorner(const cmd::ICmd* nextCmd, double& ipoLengthPreCornerOrig, double& ipoLengthPostCornerOrig);

        /// @brief Limit l1 and l2 and stores it in internal data
        /// @param ipoLengthEffPreCorner     ipo length of pre corner cmd that can be used for l1 limitation
        /// @param ipoLengthEffPostCorner    ipo length of post corner cmd that can be used for l2 limitation
        void setEffL1L2(double ipoLengthEffPreCorner, double ipoLengthEffPostCorner);

        /// @brief determines, if the calculated polynomial path fits the epsilon parameter (will return okay when Eps is not used)
        /// @param[in]   pathGeometry     spline geometry pointer of the insert command
        /// @param[out]  isOkay           result of the check
        /// @return STS_OK or error code (when parts of the calculation fail)
        job::JobResult pathFitsEpsParameter(motion::core::job::IGeometryReadWrite* pathGeometry, bool& isOkay);

        /// @brief checks of the minimal distance of the polymonial path to the corner point is lower than the given eps parameter
        /// @param[in]   pathGeometry                   spline path geometry pointer of the insert command
        /// @param[out]  minDistLowerThanEps            minimal distance of the polymonial path to the corner point
        /// @return STS_OK or error code (when parts of the calculation fail)
        job::JobResult isMinDistanceToCornerPointLowerThanEps(job::IGeometryReadWrite* pathGeometry, bool& minDistLowerThanEps);

        /// @brief checks if the given geo path types and the ipo lengths of pre and post corner command are suitable applying poly trans.
        /// @return STS_OK                pre and post corner cmd can be rounded
        ///         STS_CHECK_FAILED      pre and post corner cmd can not be rounded
        ///         ERR_*                 pre and post corner ipo lenghts couldn't be read from geo iface
        job::JobResult checkGeoTypeAndIpoLength();

        /// @brief checks if the given position geo path type is suitable for poly trans.
        /// @param[in]    posPathType     given geo path type for position to analyze
        /// return true, if check was successful 
        bool checkGeoPosPathType(job::GeoPosPathType posPathType);

        /// @brief checks if the given orientation geo path type is suitable for poly trans.
        /// @param[in]    oriPathType     given geo path type for orientation to analyze
        /// return true, if check was successful 
        bool checkGeoOriPathType(job::GeoOriPathType oriPathType);

        /// @brief checks if the given add axes geo path type is suitable for poly trans.
        /// @param[in]    addAxesPathType     given geo path type for add axes to analyze
        /// return true, if check was successful 
        bool checkGeoAddAxesPathType(job::GeoAddAxesPathType addAxesPathType);

        /// @brief stretch/shrink the curve param by hidden user parameter 
        /// @param[in,out] curveParamMax    max curve param
        void stretchCurveParam(double& curveParamMax);

        /// @brief Set the distance parameters in the JobObject instance of PolyTrans in the inserted command
        ///
        /// This is required, for the ITransitionPathAdaptFct interface to provide the distances to the pre and post corner for the path
        /// adaption function in context of the inserted command (and not in context of the original command in which the PolyTrans JobObject worked).
        /// @param[in]  insertCmd       Inserted command, that was created by PolyTrans
        void setDistanceParametersInInsertCmd(const cmd::kin::IKinCmd& insertCmd) const;

        private:  // data

        const motion::core::ICmdPtr* m_iCmd{};                     ///< (INPUT) cmd in which this job runs.
        motion::core::cmd::ICmd* m_iCmdNext{};                     ///< next cmd pointer 
        const IObjPtr* m_iObjPtr {};                               ///< (INPUT) pointer to the associated motion object
        const ObjKinCfg* m_kinCfg {};                              ///< (INPUT) kinematics object configuration


        motion::core::job::IGeometryReadWrite* m_iPathGeoPreCorner {};  ///< (INPUT) this is the path geometry interface of the previous corner command
        motion::core::job::IGeometryReadWrite* m_iPathGeoPostCorner {}; ///< (INPUT) this is the path geometry interface of the post corner command
        const ::motion::core::IJobObjFeedGroupPtr* m_iFeedGroupPtr {};  ///< (INPUT) interface to the feedGroup


        // input data to generate MoveCmdData for insert command
        const cmd::CmdKinPosition* m_cmdKinPosition {};            ///< (INPUT) Container for the new target position
        const cmd::DynamicLimits* m_cmdDynamicLimits {};           ///< (INPUT) Container for the dynamic limits
        const KinCmdTargetCOS* m_cmdKinTargetCOS {};               ///< (INPUT) Container for the coordinate system of the new target position

        cmd::OptPolyTrans m_polyTransData {};                      ///< (INPUT) commanded polynomial transition data (set via setJobData)

        NoPolyTransToPrevCmd m_noPolyTransToPrevCmd {};            ///< (MUTABLE OUTPUT) should we prevent a PolyTrans rounding to the previous command? (must be set before section g_prepPolyTrans)
        motion::core::BeltSyncControlFlagsJD* m_beltSyncFlag {};   ///< (MUTABLE INPUT) belt sync ctrl flag to declare a belt sync sequence
        ITransitionPathAdaptFctPtr m_iTransitionPathAdaptFctPtr {this};  ///< (OUTPUT) Provide interface for a generic path adaption function for a command transition


        double m_origCmdLengthBeforePolyTrans {-1};                ///< original path length of the command before poly trans modifications
        double m_effL1 {};                                         ///< effective used value for l1
        double m_effL2 {};                                         ///< effective used value for l2
        double m_effL1InsertCmd {};                                ///< effective used value for l1 in the inserted command
        double m_effL2InsertCmd {};                                ///< effective used value for l2 in the inserted command

        EpsIterationData m_epsItData {};                           ///< internal eps iteration data

        bool m_jobObjFoundInNextCmd {false};                       ///< is the JobObject JobObjPolyTrans in the following command present?
        motion::core::job::OptMetaInfo m_optMetaInfo {};           ///< context in which this job object got added to a command

        cmd::KinPose m_origCornerPoint {};                         ///< Original corner point

        // data of inserted Polynomial
        cmd::KinPoseAndDerivs m_kinPoseAndDerivsStartPoly {};      ///< start point of the inserted polynomial command
        cmd::KinPoseAndDerivs m_kinPoseAndDerivsEndPoly {};        ///< end point of the inserted polynomial command
        cmd::KinPose m_kinPoseStartPostCornerNew {};               ///< new start point of the post corner command
        cmd::KinPoseInfo m_kinPoseInfoPoly {};                     ///< kinPoseInfo of the inserted polynomial command
        double m_rotToLinConvFactorPoly {1.0};                     ///< rotToLinConvFactor of the inserted polynomial command

        bool m_geoOriIFAvailable {false};                          ///< Indicates if GeoOriIF is available or not. If not, we won't set any orientation data for the polyTrans inserted command and also skip checks regarding the GeoOriIF and its path type
        bool m_flagPCSChanged {false};                             ///< Indicates if the PCS has changed between pre and post corner command. If yes, transform point on post corner command to pre corner command PCS
        job::KinPoseCosTrafo m_postToPrePCS {};               ///< transformation between the PCS of the post corner command (COS A) and the PCS of the pre corner command (COS B), only initialized if the PCS changed
      };
    }
  }
}
