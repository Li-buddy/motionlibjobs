#pragma once

// ---------------------------------------------------------------------------
//
/// @file       cmd_transition.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2021
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements the part of the job object for
/// continuous motion over multiple commands, that determines to command transition limits.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/ofANXg">https://inside-docupedia.bosch.com/confluence/x/ofANXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_object.h"
#include "motion/jobs/interface/i_look_ahead.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "ipo/ivaj/path_constrains.h"
#include "ipo/ivaj/trajectory_helper.h"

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
      /// @class CmdTransition
      /// This is the interface for the part of continuous motion over multiple commands, that gets the transition limits.
      class CmdTransition
      {
      public: // methods

        /// @brief Constructor
        CmdTransition() = default;
        /// @brief Destructor
        virtual ~CmdTransition() noexcept = default;

        /// @brief add job to preparation JobList
        /// @param[in]  jobList   pointer to the preparation JobList
        /// @return success or error
        JobResult addJobsToPrepare(IJobList* jobList);

        /// @brief register outputs in JobDataHandler
        /// @param[in]  handler   pointer to the JobDataHandler
        /// @return success or error
        JobResult registerOutputs(IJobDataHandler* handler);

        /// @brief register required inputs in JobDataHandler
        /// @param[in]  handler   pointer to the JobDataHandler
        /// @return success or error
        JobResult registerInputs(IJobDataHandler* handler);

        /// @brief set the command start transition velocity from a other command
        /// @param[in]   vel   the new command start transition velocity
        void setCmdStartTransitionVel(double vel);

      private: // methods

        /// @brief This method determines the command transition limits and provide them for other JobObjects
        /// @return                     Return value indicating success or error.
        JobResult cmdTransitionJob();

        /// @brief determine the command transition velocity
        /// @param[in]   nextCmd   the following command
        /// @param[in]   nextWay   the total way of the following command
        /// @param[out]  vel       the result of the calculation
        /// @return success or error
        JobResult determineTransitionVel(cmd::ICmd* nextCmd, double nextWay, double& vel);

        /// @brief Determines the transition velocity without considering axis dynamic limits.
        ///        Because of this we can only set the transition velocity to zero or a maximum value.
        /// @param[in]    nextCmd    the following command
        /// @param[in]    iGeoNxt    Pointer to the next command geometry read interface.
        /// @param[in]    nextWay    The distance or path length for the next movement.
        /// @param[out]   vel        Output parameter that receives the calculated transition velocity (vel \in {0, STD_MAX_PATH_VELOCITY_VAL}).
        /// @return success or error
        JobResult determineTransitionVelWOAxis(cmd::ICmd* nextCmd, const IGeometryReadPtr* iGeoNxt, double nextWay, double& vel);

        /// @brief Calls the geometry chain and calculates the position of all axes at the path parameter.
        ///        If the path parameter is outside the command, an error is returned.
        /// @param[in]   way          Path parameter at which the calculations should be made 
        /// @param[in]   totalWay     total way of the command
        /// @param[in]   cmd          command to be checked (required to call the geometry job list)
        /// @param[out]  kinPos       List of all axes positions
        /// @param[out] poseMCS       optional: when error ERR_TRAFO_UNREACHABLE is returned, the pose in MCS at the way is provided here (if available)
        /// @return  STS_OK on success; error on error (special ERR_TRAFO_UNREACHABLE, when position is not reachable)
        static JobResult calcAxesPos(double way, double totalWay, motion::core::cmd::kin::IKinCmd* cmd, ::motion::core::cmd::KinPose& kinPos, std::optional<motion::core::cmd::PoseT>& poseMCS);

        /// @brief No continuous motion to the following command is possible (e.g. stop before command, error case),
        ///        so the velocity has to be zero at the end of the own command.
        /// @return always STS_OK (this is a regular case, not an error)
        JobResult setStopAtCmdEnd();

      private: // types


      private: // data

        ILookAhead* m_lookAhead {};                       ///< (INPUT) pointer to the look ahead object of the motion object
        cmd::ICmd* m_myCmd {};                            ///< (INPUT) pointer to the own command
        const KinAxsCfg* m_kinAxsCfg {};                  ///< (INPUT) Array for kinematics axes configuration access
        const IGeometryReadPtr* m_iGeoPtr{};              ///< (INPUT) provided geometry (read-only) interface
        double m_way{};                                   ///< (geometry interface INPUT)the path length
        const StopAtCmdEnd* m_stopAtCmdEnd {};            ///< (INPUT) stop at the end of the command?
        CmdTransitionLimit m_cmdTransLim;                 ///< (OUTPUT) command transition limits
        dia::IDia* m_diagnosis {};                        ///< (INPUT) pointer to diagnosis interface
        const SuppressRawIpoAxisPartJD* m_suppressRawIpo {};      ///< (INPUT) Flag to suppress the rawIpo, then we need a special handling for the transition velocity

        PathConstrains m_pathConstrains;                  ///< path constrains sub class

        double m_cycleTime {};                            ///< cycle time from motion object
      };
    }
  }
}
