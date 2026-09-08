#pragma once

// ---------------------------------------------------------------------------
//
/// @file       job_obj_blending.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2019
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements the job object for
/// blending.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <optional>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/common/interface/i_dia.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "kin_blend_p2p_helper.h"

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

    namespace ipo
    {
      class IIpo;
    }
    namespace cmd
    {
      namespace kin
      {
        class IKinCmd;
      }
    }
  }
}

class TestCmdOptBlend;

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

      /// @brief This is the JobObject for Blending.
      class JobObjBlending : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjBlending() = default;
        /// @brief Destructor
        virtual ~JobObjBlending() noexcept = default;

        friend class ::TestCmdOptBlend;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs( IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        std::string getJobString( ) const final;
        JobResult setJobData(const IContainer* optValues) final;
        const IContainer* getJobData() const final;
        JobResult setCmdOptMetaInfo(const OptMetaInfo optMetaInfo) final;
        OptMetaInfo getCmdOptMetaInfo() const final;

        /// @brief check, if the parameters are valid (should be run before setJobData())
        /// @param[in]      optValues   parameter of the command option
        /// @param[in,out]  diagnosis   diagnosis object to be filled in case of an error
        /// @return     STATUS_OK, when okay.
        JobResult checkParameter(const IContainer* optValues, dia::IDia* diagnosis) const final;


      private: // methods

        // -------------------------- Jobs -----------------------------------

        /// @brief Prepare job (calculate the time, when the command switch should happen)
        ///
        /// @return     STATUS_OK, when okay.
        JobResult calcSwitchTimeJob();

        /// @brief Prepare job (calculate additional line for safe zone check)
        /// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/ErOmXg">https://inside-docupedia.bosch.com/confluence/x/ErOmXg</a>
        ///
        /// @return     STATUS_OK, when okay.
        JobResult calcAdditionalSafeZoneLineJob();

        /// @brief Prepare job (enforce a full stop at the end of the command, when there is a blending in the following command)
        /// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/ofANXg">https://inside-docupedia.bosch.com/confluence/x/ofANXg</a>
        ///
        /// @return     STATUS_OK, when okay.
        JobResult enforceFullStopJob();

        /// @brief Execution job (check, if the command should be switched and do the blending calculation)
        ///
        /// @return     STATUS_OK, when okay.
        JobResult execBlendingJob();



        // -------------------------- internal functions -----------------------------------

        /// @brief fills the member variables for the older command/blending object
        /// @return true on success
        bool getOlderBlending( );

        /// @brief determines the command switch time and sets it in the older blending object
        /// @param[in]  oldCmd    pointer to the older command
        /// @param[in]  oldBlend  pointer to the older blending job object
        /// @return     STATUS_OK, when okay.
        JobResult calcBlendTime( cmd::ICmd *oldCmd, JobObjBlending *oldBlend );

        /// @brief determines the command switch time by calling the IIpo
        /// @param[in]  ipoLength ipoLength, that refer to D1 or D2
        /// @param[in]  maxIpoLength  maximum ipo length for the movement
        /// @param[in]  isOld     flag, if blending time for old command (true) or for this command (false) should be calculated
        /// @param[in]  ipo       interface of the interpolator
        /// @param[in]  ipoJO     interface of the interpolator job object
        /// @param[out] dTime     the determined command switch time
        /// @return     STATUS_OK, when okay.
        JobResult getBlendTime(double ipoLength, double maxIpoLength, bool isOld, motion::core::ipo::IIpo *ipo, const motion::core::IJobObjIpoKinPtr* ipoJO, double &dTime ) const;

        /// @brief determines the command switch time by calling the IIpo
        /// @param[in]  ipoLength ipoLength, that refer to D1 or D2
        /// @param[in]  maxIpoLength  maximum ipo length for the movement
        /// @param[in]  highTime  total time of the movement
        /// @param[in]  isOld     flag, if blending time for old command (true) or for this command (false) should be calculated
        /// @param[in]  ipo       interface of the interpolator
        /// @param[in]  ipoJO     interface of the interpolator job object
        /// @param[out] dTime     the determined command switch time
        /// @return     STATUS_OK, when okay.
        JobResult getBlendTime(double ipoLength, double maxIpoLength, double highTime, bool isOld, motion::core::ipo::IIpo *ipo, const motion::core::IJobObjIpoKinPtr* ipoJO, double &dTime ) const;

        /// @brief calculate the switch position
        /// @param[in]  cmd       the previous command (look back)
        /// @param[in]  way       the path way for the required switch position
        /// @param[out] dest      put the result here
        /// @return true, when successful
        bool getBlendSwitchPoint(motion::core::cmd::kin::IKinCmd* cmd, double way, cmd::KinPose& dest);

        /// @brief checks if suppressing the command switch is ok. 
        /// @return true, when it is ok. Else false
        bool isSuppressSwitchCmdOk();

        /// @brief checks if CEM is currently in single block mode (CEM_SINGLE or CEM_SINGLE_PRESELECTED).
        ///        In single block mode, blending must never be performed: the command always
        ///        runs to its "edge" (end of path) instead of switching early.
        /// @return true, when single block mode is active
        bool isSingleBlockActive() const;

        // *****************************************************************************************
        // this might go to a IBlend interface in the future (if we have multiple blending classes)
        // *****************************************************************************************

        /// @brief get the blending parameters
        /// @return     the blending parameters
        const cmd::OptBlending& getParam() const;

        /// @brief get the interpolated position from the job data handler
        /// @return the interpolated position from the job data handler
        const cmd::KinPose &getBlendedPos( ) const;

        /// @brief get the interpolated velocity from the job data handler
        /// @return the interpolated velocity from the job data handler
        const double &getBlendedVel( ) const;

        /// @brief set the command switch length for this command (this enables blending)
        /// @param[in]  newLength       the new command switch length
        void setSwitchLength( double newLength );


      private: // data

        // output
        IpoKinPos m_blendKinPos {};                               ///< (OUTPUT) the interpolated blended kinematics position
        IpoKinVel m_blendKinVel {};                               ///< (OUTPUT) the interpolated blended kinematics velocity
        StopAtCmdEnd m_stopAtCmdEnd {false};                      ///< (OUTPUT) tell the ContMotion JobObject, that it should stop at the end of the command
        NoBlendingToPrevCmd m_noBlendToPrevCmd {false};           ///< (MUTABLE OUTPUT) if true, blending from the previous command has to be suppressed by reason of other job objects activities
                                                                  /// must be written before section g_safeZoneMod
        BlendingPostCmdJD m_isBlendingPostCmd {false};            ///< (OUTPUT) Flag signals that this command is a post corner command and it is waiting to get active or currently blending with the pre corner command.
                                                                  ///  When the pre corner command has finished (CMD_STATE_DONE) the flag is reset.
        BlendingPreCmdJD m_isBlendingPreCmd {false};              ///< (OUTPUT) Flag signals that this command is a pre corner command.
                                                                  ///  This flag is set during preparation of post corner command and is never reset.

        // input
        cmd::ICmd* m_iCmd{};                                      ///< (INPUT) cmd in which this job runs.
        IObj* m_iObj{};                                           ///< (INPUT) Interface of the motion object
        const IJobObjIpoKinPtr *m_currentIpoJobObject{};          ///< (INPUT) Interpolator of the current command
        const InterpolatedLength *m_ipoLength{};                  ///< (INPUT) the interpolated length
        const IpoKinPos *m_ipoKinPos{};                           ///< (INPUT) the interpolated kinematics position
        const IpoKinVel *m_ipoKinVel{};                           ///< (INPUT) the interpolated kinematics velocity
        SafeZoneLines* m_safeZoneLines{};                         ///< (INPUT/OUTPUT) current safe zone lines AND safe zone lines with additional blending line
        const CmdTransitionLimit* m_cmdTransLim {};               ///< (INPUT) command transition limits


        cmd::OptBlending m_blendingData {};                       ///< blending parameter of the cmd option.
        std::optional<double> m_switchLength;                     ///< cmd exchange length (measured from the start of the own movement)
        bool m_active{false};                                     ///< is blending currently active?
        cmd::ICmd *m_oldCmd{};                                    ///< older command
        JobObjBlending *m_oldBlend{};                             ///< older blending
        IGeometryRead* m_oldGeometryRead {};                      ///< Geometry read interface of old command
        cmd::KinPose m_oldTargetPos{};                            ///< target position of the old command
        OptMetaInfo m_optMetaInfo {};                             ///< context in which this job object got added to a command
        IGeometryRead* m_myGeometryRead {};                       ///< Geometry read interface of the current command

        bool m_doBlendingToPrevCmd {false};                       ///< do we blend to the previous command? (set to false, when some precondition are not okay; determined in g_safeZoneMod)

        bool m_switchTraceShown{false};                           ///< the trace message for switching in execution was shown?
        bool m_blendingFirstTimeShown{false};                     ///< the trace message for first call in execution was shown?
        bool m_recursiveCallShown{false};                         ///< the trace message for first call of recursive execution was shown?
        bool m_blendingActiveShown{false};                        ///< the trace message for first call of active blending was shown?
        bool m_singleBlockSuppressionShown{false};                ///< the trace message for blending suppressed by CEM SingleBlock was shown?

        double m_ipoLengthOldCmd {};                              ///< interpolation length for blending for the old command
        double m_ipoLengthMyCmd {};                               ///< interpolation length for blending for the current command

      };
    }
  }
}
