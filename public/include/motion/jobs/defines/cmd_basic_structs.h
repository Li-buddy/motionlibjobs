#pragma once

// ---------------------------------------------------------------------------
//
/// @file       cmd_basic_structs.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2018
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and defines basic structs which
/// are used in the specialized command data definitions.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <functional>
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/job_named_type.h"
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/core/extension/i_axs_cfg.h"

namespace motion
{
  namespace core
  {
    namespace cmd
    {


      /// @brief hold pointers to all kinematics axes configuration
      struct KinAxsCfgT
      {
        cfg::IAxsCfg* m_axsCfg[MAX_AXES_PER_KIN] = { nullptr };   ///< pointers to all kinematics axes configuration (or nullptr)
      };

      /// @brief Name of a motion object
      struct MotionObjNameT
      {
        char m_name[MAX_OBJ_NAME_LENGTH];     ///< Name of a motion object as zero terminated char string
      };

      /// @brief Single line definition for safe zone checks (typical in PCS)
      struct SafeZoneLineT
      {
        KinPose m_start;                      ///< start point of the line
        KinPose m_end;                        ///< end point of the line
      };

      /// @brief All line definitions for safe zone checks
      struct SafeZoneAllLinesT
      {
        std::vector<SafeZoneLineT> m_lines;   ///< line definitions for safe zone checks
      };

      /// @brief Limits regarding the command transition
      struct CmdTransitionLimitT
      {
        double m_velLimitStart {0.0};         ///< command transition velocity limit at the start of the command
        double m_velLimitEnd {0.0};           ///< command transition velocity limit at the end of the command
      };

      /// @brief Additional limits for configured and limited axes limits
      struct AdditionalLimitsT
      {
        double m_decMaxAxsCfg {};            ///< max deceleration for configured axes limits
        double m_decMaxAxsLim {};            ///< max deceleration for limited axes limits
        double m_jrkDecMaxAxsCfg {};         ///< max jerk deceleration for configured axes limits
        double m_jrkDecMaxAxsLim {};         ///< max jerk deceleration for limited axes limits
      };

      /// @brief Structure for the commanded axis target position
      struct CmdAxisPositionT
      {
        double m_pos {};                     ///< commanded axis target position
        bool m_valid {true};                 ///< is the commanded axis target position valid?
      };

      /// @brief Data of the first found mcs transformation singularities on the Cartesian path
      struct FirstKinSingularityT
      {
        bool m_valid {false};                 ///< is there any data here?
        bool m_doHandle {true};               ///< if true, the handle singularity job will try to handle the singularity, unless handling is disabled alltogether.
        double m_ipoLength {0.0};             ///< interpolation parameter of the point on path near or on the singularity
        double m_ipoPrecision {0.0};          ///< singularity is inside 'm_ipoLength +/- m_ipoPrecision'
        bool m_doCheck {true};                ///< if true, the handle singularity job checks whether the deviation to the actual command and the range of the problematic region are within a certain limit
        KinPose m_kinPose{};                  ///< cartesian position of the singularity
        std::uint32_t m_mostDominantAxis{};   ///< axis with most movement at the singularity
      };

      /// @brief Command data for AxsCmdWaitExec and KinCmdWaitExec
      struct CmdWaitExecDataT
      {
        double m_timeToWaitinSec {0};               ///< Time to wait in the execution in seconds
      };

      /// Here, the IDs for additional job data types have to be defined.
      /// These data types are provided by the command and will be distributed via the job data handler.
      /// Use macro DECLARE_JOB_DATA_TYPE(NAME, BASETYPE) for this.
      /// Keep in mind, that you have to register the command data ID in the basic_structs CPP file.

      DECLARE_JOB_DATA_TYPE(DynamicLimits, DynamicLimitsT);        ///< Commanded dynamic limits of a motion command
      DECLARE_JOB_DATA_TYPE(DynamicLimitsFact, DynamicLimitsT);    ///< Factors for dynamic limits of a motion command

      DECLARE_JOB_DATA_TYPE(CmdAxisPosition, CmdAxisPositionT);    ///< Target axis position of a motion command
      DECLARE_JOB_DATA_TYPE(CmdAxisDirection, double);             ///< Commanded moving direction of a motion command
      DECLARE_JOB_DATA_TYPE(CmdKinPosition, KinPose);              ///< Target kinematic position of a motion command
      DECLARE_JOB_DATA_TYPE(CmdTargetKinPose, CmdKinPose);         ///< Command's target kinematics pose
      DECLARE_JOB_DATA_TYPE(CmdCircleDataJD, CmdCircleData);       ///< Circle Data of a motion command
      DECLARE_JOB_DATA_TYPE(CmdWaitExecData, CmdWaitExecDataT);    ///< Command data for AxsCmdWaitExec and KinCmdWaitExec

    }
  }
}
