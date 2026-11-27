#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_obj_kin_ivaj.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the job object for
//! the ipo IVAJ.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/Uis_U">https://inside-docupedia.bosch.com/confluence/x/Uis_U</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_object.h"
#include "motion/jobs/interface/i_job_obj_ipo_kin.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/math/interface/i_ipo.h"
#include "zone_manager.h"
#include "raw_ipo_ivaj.h"
#include "motion/math/defines/zone_manager_defs.h"
#include "motion/jobs/interface/i_job_feedgroup.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"

#include "motion/base/utility/key_value_pair_map_mutex.h"
#include "motion/core/defines/cem_data_defs_celix.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion::core::data
{
  class IOverrideData;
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
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------
      constexpr size_t LOOK_AHEAD_NUM = 5;                                //!< number of look ahead commands during phase end condition calculation
      const motion::core::kv_pair::KeyType KEY_BELT_SYNC_VEL_DYN_TYPE = "BeltSyncVelDynType";    //!< Key for belt sync velocity dynamic type
      const motion::core::kv_pair::KeyType KEY_BELT_SYNC_ACC_DYN_TYPE = "BeltSyncAccDynType";    //!< Key for belt sync acceleration dynamic type
      const motion::core::kv_pair::KeyType KEY_DYN_LIM_REDUCTION_TYPE = "BeltSyncKinDynLimReductionType";    //!< Key for dynamic limit reduction type

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      //! @brief This is the interface for the IpoIVAJ.
      class JobObjKinIVAJ : public motion::core::ipo::IJobObjIpoKin
      {
      public: // methods

        //! @brief Constructor
        JobObjKinIVAJ() = default;
        //! @brief Destructor
        virtual ~JobObjKinIVAJ() noexcept;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        std::string getJobString() const final;

        IAmCreatable* createNew() const final;
        IDType getID() const final;

        motion::core::ipo::IIpo* getIpoCopy() const final;

        motion::core::ipo::IpoResult executeAbs(motion::core::ipo::IIpo* ipo, double timeAbs, double& pos, double& vel, double& acc, double& jrk) final;
        motion::core::job::JobResult prepareAbs(motion::core::ipo::IIpo* ipo);

        bool copyToInsertCmd() const final { return false;}

        /// @brief Change the internal ipo. Only for testing!
        /// @param[in]   ipo      new ipo to be set
        void setIpoForTesting(std::unique_ptr<ipo::IIpo> &ipo)
        {
          m_ipoIVAJ = std::move(ipo);
        };

        /// @brief Get the internal ipo. Only for testing!
        /// return pointer to ipo
        ipo::IIpo* getIpoForTesting()
        {
          return m_ipoIVAJ.get();
        };

        enum class DynLimReductionType
        {
          NO,             ///< no reduction of zone dynamic limits
          PERCENT_10,     ///< up to 10 percent reduction of zone dynamic limits
          PERCENT_50,     ///< up to 50 percent reduction of zone dynamic limits
          PERCENT_70,     ///< up to 70 percent reduction of zone dynamic limits
          LAST_ITEM,      ///< last item for checks, add new items before its all local
        };

      private: // methods

        //! @brief This method determines the dynamic limits and create the zones for the preparation of the interpolator.
        //! @return                     Return value indicating success or error.
        JobResult rawIpoJob();

        //! @brief This method calls the prepare method of the interpolator.
        //! @return                     Return value indicating success or error.
        JobResult ivajPrepareJob();

        //! @brief Initialize the VAJ interpolator for SingleBlock mode with remaining way and worst-case limits.
        //! Derives min dynamic limits over all zones (storing m_vajBaseMaxAcc) and sets up a rest-start profile.
        //! @param[in] remainingWay   remaining way to the end of the command
        void initVajForSingleBlock(double remainingWay);

        //! @brief Get the minimum dynamic limits over all zones of the command.
        //! @param[out] res  DynamicLimits with minimum values across all zones
        void getMinDynLimitsOverAllZones(motion::core::cmd::DynamicLimitsT& res);

        /// @brief Gets the dynamic limits for the maximum-velocity zone and writes them to the output argument.
        /// @param[out] res A reference to a DynamicLimitsT object that receives the dynamic limits.
        void getDynLimitsAtVelMaxZone(motion::core::cmd::DynamicLimitsT& res);

        /// @brief Special job for calculation of the phase end conditions.
        /// @return                     STS_OK success, ERR_NOK internal error occurs
        JobResult ivajPhaseEndCondJob();

        //! @brief This method calls the execute method of the interpolator.
        //! @return                     Return value indicating success or error.
        JobResult ivajExecutionJob();

        //! @brief This method is used in the execution in case of "no motion".
        //! @return                     Return value indicating success or error.
        JobResult ivajExecutionJobNoMotion();

        //! @brief Handles Command Execution Mode (CEM) state initialization and Automatic<->SingleStep transitions.
        //!        Re-initializes the VAJ interpolator when switching to SingleStep.
        //! @param[in] currentCemState  the CEM state read this cycle
        //! @param[in] currentIsSingle  true when currentCemState == CEM_SINGLE
        //! @return  STS_OK on success; error if VAJ re-initialization fails
        JobResult handleCemStateChange(motion::core::data::CEMState currentCemState, bool currentIsSingle);

        //! @brief Execution job for CEM_AUTOMATIC mode: drives the IVAJ interpolator.
        //! @return  STS_CMD_FINISHED when done, STS_OK to continue, or error.
        JobResult ivajExecutionJobAutomatic();

        //! @brief Execution job for CEM_SINGLE mode: drives the VAJ interpolator with step trigger logic.
        //! @return  STS_CMD_FINISHED when done, STS_OK to continue, or error.
        JobResult vajExecutionJobSingleStep();

        //! @brief Calls the geometry chain and calculates the position of all axes at the path parameter.
        //!        If the path parameter is outside the command, an error is returned.
        //! @param[in]   way      Path parameter at which the calculations should be made 
        //! @param[out]  kinPos   List of all axes positions
        //! @param[out]  poseMCS  optional: when error ERR_TRAFO_UNREACHABLE is returned, the pose in MCS at the way is provided here (if available)
        //! @return  STS_OK on success; error on error (special ERR_TRAFO_UNREACHABLE, when position is not reachable)
        JobResult calcAxesPosForRawIpo(double way, ::motion::core::cmd::KinPose& kinPos, std::optional<motion::core::cmd::PoseT>& poseMCS);

        /// @brief Calculates the actual command velocity including override, limits and safety mode and limits
        /// @return   Return actual command velocity for kinematics
        double getActCommandVelocity();

        /// @brief Returns the active velocity override factor. For a recursively called pre corner blending command
        ///        the internal stop condition BELT_SYNC_WAIT_FOR_START is ignored.
        /// @return   Active velocity override factor
        double getVelOverrideFactor() const;

      private: // data

        std::unique_ptr<ipo::IIpo> m_ipoIVAJ {motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_IVAJ)};   //!< ipo math for iterative VAJ limited 1D interpolator
        RawIpoIVAJ m_rawIpo{};                            ///< raw ipo
        ZoneManager m_zoneMgr;                            ///< local zone manager
        bool m_firstExecutionCall {true};                 ///< is this the first call of the execution?
        ::motion::core::ipo::ZoneLimits m_cmdZoneLimit{}; ///< Path limits of the command in form of ZoneLimits
        bool m_noMotion {false};                          ///< does this command contain some motion? very short ways are not interpolated, but achieved in one motion cycle
        double m_cmdIpoLength {0.0};                       ///< IPO length of the command, cached in rawIpoJob() to avoid repeated getGeoIpoLength() calls during execution

        // inputs of job object
        const IGeometryReadPtr* m_iPathGeoPtr{};           ///< (INPUT) provided path geometry interface
        const cmd::DynamicLimits* m_cmdDynamicLimits {};   ///< (INPUT) commanded motion values
        const cmd::DynamicLimitsFact* m_cmdAxsDynFact{};   ///< (INPUT) commanded axis limits factor for this command
        const KinAxsCfg* m_kinAxsCfg {};                   ///< (INPUT) Array for kinematics axes configuration access
        const KinAxsCfg* m_kinAxsCfgLim{};                 ///< (INPUT) Array for limited kinematics axes configuration access. If no cmd option for limited limits is set, than it points to m_kinAxsCfg
        const ObjKinData* m_kinData {};                    ///< (INPUT) kinematics object data
        const ObjKinCfg* m_kinCfg {};                      ///< (INPUT) kinematics object configuration
        const IObjPtr* m_iobjPtr {};                       ///< (INPUT) kinematics object (required for the cycle time)
        const ICmdPtr* m_cmdPtr {};                        ///< (INPUT) command (required for look ahead and look back)
        const CmdTransitionLimit* m_cmdTransLim {};        ///< (INPUT) transition limits of the command
        const KinematicsPos* m_geoIpoPos{};                ///< (INPUT) the interpolated kinematics position
        const RequestedPathVelStart* m_reqPathVelStart {}; ///< (INPUT) requested path start velocity
        const BlendingPreCmdJD* m_isBlendingPreCmd {};     ///< (INPUT, optional) flag signals that this command is a pre corner blending command
        ::motion::core::job::IJobObjFeedGroup* m_iFeedGroup {};         ///< (INPUT) interface to the feedGroup
        const VelDriveSLSKinJD* m_velKinDriveSLSJD {};        ///< (INPUT) kinematics path SLS velocity (SLS from Drive)
        const KinFeedrateScalingFactorJD* m_kinFeedrateScalingFactor {};  ///< (INPUT) kinematics path feedrate scaling factor
        const IGeometryReadPtr* m_geoReadPtr {};           ///< (INPUT) geometry read interface 
        const cmd::OptRadialAccLimitData* m_accRadialLim {};      ///< (INPUT) radial acceleration limit for kinematics path 
        const data::IOverrideData* m_velOvr {};            ///< velocity override
        const data::IOverrideData* m_accOvr {};            ///< acceleration override


        // outputs of job object
        IZoneMgr m_iZoneMgr {&m_zoneMgr};   ///< (OUTPUT) provide access to the own zone manager for other jobs and commands
        InterpolatedLength m_ipoLength;     ///< (OUTPUT) the interpolated length
        InterpolatedTime m_ipoTime;         ///< (OUTPUT) the interpolated time
        IpoKinVel m_ipoKinVel;              ///< (OUTPUT) interpolated velocity
        IpoKinAcc m_ipoKinAcc;              ///< (OUTPUT) interpolated acceleration
        IpoKinJrk m_ipoKinJrk;              ///< (OUTPUT) interpolated jerk
        IJobObjIpoKinPtr m_ipoJobObject;    ///< (OUTPUT) IJobObjIpoKin interface
        DynamicLimitsAtVelMaxZoneJD m_dynLimAtVelMaxZone;   ///< (OUTPUT) dynamic limits at the zone with maximum velocity (for the command)
        AdditionalLimits m_addLimits{};     ///< (OUTPUT) determined additional path limits for this command (dec and jerkdec for configured and limited axes limits)
        TotalTimeMinIpoMoveCmdJD m_dTMinIpoMoveCmd {-1.0}; ///< (OUTPUT) minimal total time the ipo needs to move the command
        SuppressRawIpoAxisPartJD m_suppressRawIpoACS {false};        ///< (INPUT/OUTPUT) flag to suppress the rawIpo ACS calculations; in this case we will get only one zone with dynamics are derived directly from the command/kinematics limits without looking at the axis limits or less zones in case of accRadial;


        // SingleBlock / CEM (Command Execution Mode) related members
        cmd::DynamicLimitsT m_dynLimMinOverAllZones {};  ///< minimum dynamic limits over all zones of the command (used for VAJ single-step)
        std::unique_ptr<motion::core::ipo::IIpo> m_ipoVAJSingleStep {motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VAJ)};  ///< VAJ interpolator for SingleBlock mode
        motion::core::data::CEMState m_cemState {motion::core::data::CEMState::CEM_AUTOMATIC};  ///< currently tracked Command Execution Mode (CEM) state
        bool m_cemStateInitialized {false};     ///< CEM state initialized in first execution cycle?
        bool m_vajBaseSet {false};              ///< VAJ base time/length have been stored for the current single-step segment
        double m_vajBaseTime {0.0};             ///< command time at which the VAJ interpolation started (first SingleStep execution call)
        double m_vajBaseLength {0.0};           ///< interpolated length at which the VAJ interpolation started (after trigger)
        double m_vajBaseMaxAcc {0.0};           ///< base max acceleration set during initVajForSingleBlock (before override scaling)
        double m_vajPrvCmdVel {-1.0};           ///< previous effective command velocity used in VAJ single-step; triggers replan when it changes (vel override response)
        double m_vajPrvCmdAcc {-1.0};           ///< previous effective command acceleration used in VAJ single-step; triggers replan when it changes (acc override response)
      };
    }
  }
}
