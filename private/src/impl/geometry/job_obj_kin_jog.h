#pragma once

// ---------------------------------------------------------------------------
//
/// @file       job_obj_kin_jog.h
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
/// kinematics' jog movement.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/common/interface/i_dia.h"
#include "kin_jog_limit_helper.h"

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
      /// This macro prints the given parameter as string.
      #define _CLASS_NAME_(x)   (           # x )
      /// This macro maps the given parameter to a macro that prints it as string.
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
      /// @brief This is the job object class for the kinematics jogging functionality.
      class JobObjKinJog : public JobObjectBase
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjKinJog() = default;
        /// @brief Destructor
        virtual ~JobObjKinJog() noexcept = default;

        /// @brief This method returns the class name.
        ///
        /// @return                      Return class name.
        static const char* getClassName(void) { return (CLASS_NAME(JobObjKinJog)); }

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerInputs(IJobDataHandler *handler) final;
        std::string getJobString( ) const final;

        IAmCreatable *createNew() const final;
        IDType getID() const final;
        bool copyToInsertCmd() const final { return false;}

      private: // methods

        /// @brief determines the absolute end position of this command
        /// @return     STATUS_OK, when okay.
        JobResult calculateJogTargetPos( );

        /// @brief calculate a target position based on m_cmdPCSStartPos, m_normedDir and a given length
        /// @param[in]  startPos   start position
        /// @param[out] targetPos  resulting target position
        /// @param[in]  length     given length to calculate the target position
        void setTargetPose(const cmd::KinPose* startPos, cmd::KinPose& targetPos, const double length);

        /// @brief Determine some initial increment value
        /// @param[out] increment   returned increment value
        /// @return  Return value indicating success or error.
        JobResult getInitialIncrement ( double &increment );

        /// @brief set the relevant pose informations and save them in member vectors
        void setRelevantPoseInfo();

        /// @brief calculate radius factor
        void setRadiusFactor();

        /// @brief normalizes the jog direction and calculates the orientation part of movement
        /// @return  returns an error when the norm of the direction vector equals zero.
        JobResult getDirAndNormings();

        /// @brief changes the handling of singularities to not occur before reaching it
        /// @return success or error
        JobResult handleSingularity();

        /// @brief save the root cause to create a message when the interpolation is finished
        /// @param[in]  rootCause     root cause, why the kin jog was stopped
        void rootCausetoDiag(RootCause rootCause);

        /// @brief checks if the interpolation of the jog command is done
        /// @return     STATUS_OK, when okay.
        JobResult checkInterpolationDone();

      private: // data

        // **************** Preparation data **************************
        const IObjPtr* m_iObjPtr{};                       ///< (INPUT) Interface of the motion object
        const ICmdPtr* m_cmd{};                           ///< (INPUT) cmd in which this job runs.
        const KinAxsCfg *m_kinAxsCfg{};                   ///< (INPUT) Array for kinematics axes configuration access

        const cmd::kin::KinCmdJogData*m_cmdData{};        ///< (INPUT) Jog information
        const IGeometryReadWritePtr *m_iGeoIf{};          ///< (INPUT) this is the geometry interface for start and end position
        const KinematicsPos *m_geoIpoPos{};               ///< (INPUT) axis positions (is output of the geometry job list)
        const ISafeZonesPtr* m_safeZonesIF {};            ///< (INPUT) interface for safe zone calculations
        const ObjKinCfg* m_kinCfg {};                     ///< (INPUT) pointer to the kinematics configuration
        FirstKinSingularity* m_firstKinSingularity {};    ///< (INPUT) singularity information
        cmd::CmdKinPosition* m_cmdEndPosACS {};           ///< (MUTABLE INPUT) absolute ACS target position of the cmd
        IgnoreBasicWorkAreaInCheck* m_ignoreBasicWorkArea {}; /// (MUTABLE INPUT) switch to disable the basic work area check in JobObject SafeZone
        IgnoreBasicWorkAreaInExecCheck* m_ignoreBasicWorkAreaExec {}; /// (MUTABLE INPUT) switch to disable the basic work area check in JobObject SafeZoneExec

        double m_targetLength{0.0};                       ///< target length on path (will be calculated)
        double m_normedDir[MAX_AXES_PER_KIN]{0.0};        ///< normed direction vector
        double m_rotToLinFactor {1.0};                    ///< factor to convert a rotational way into a translatorical way
        double m_targetLengthToIncr {};                   ///< factor between targetLength (ipoLength) and jogIncrement
        double m_factorOriPartOfJogDir {};                ///< factor of ori part regarding to the cmdDir
        bool m_oriPartInDir {};                           ///< true, if dir contains an ori part
        bool m_jogACS {};                                 ///< true, if axes should be jogged
        
        std::vector<std::uint8_t> m_iterPos {};               ///< indexes of relevant positions axes
        std::vector<std::uint8_t> m_iterAxes {};              ///< indexes of relevant additional axes
        std::vector<std::uint8_t> m_iterOri {};               ///< indexes of relevant orientation axes

        std::string m_messageText {};                         ///< additional text for the diagnosis
        std::uint32_t m_detailDiagCode {};                    ///< detail diagnosis code
        bool m_createRootCauseMessage {false};                ///< true, if a stop condition occured and a message needs to be sent after interpolation finished
        double m_targetIpoLength {};                          ///< ipo length to the target position

        // **************** Execution data **************************
        const InterpolatedLength* m_ipoLengthExec {};     ///< (INPUT) interpolated length from the ipo

      };
    }
  }
}
