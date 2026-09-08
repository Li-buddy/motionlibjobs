#pragma once

/// @file
///
/// This file is part of the motion library and provides a limit helper for the kin jog functionality
///
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <variant>
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/common/interface/i_dia.h"
#include "motion/jobs/interface/i_kin_cmd.h"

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
      // Declaration of data types
      // ---------------------------------------------------------------------------

      /// @brief Root cause structure when there is no error
      struct RootCauseNoError
      {
      };

      /// @brief Root cause structure for axis limit violations
      struct RootCauseAxsLimit
      {
        std::uint8_t m_axisIndex {};              ///< index of the axis, that violates its limits
        bool m_isMinLimit {};                     ///< true, if min limit is violated; false, if max limit is violated
        double m_limitValue {};                   ///< limit value that is violated
      };

      /// @brief Root cause structure for safe zone violations
      struct RootCauseSafeZone
      {
        std::string m_safeZoneName {};            ///< name of the safe zone that is violated
        std::uint32_t m_detailCode {};            ///< detail code of the safe zone violation (SafeZone, excl. WorkArea, incl. WorkArea, BasicWorkArea)
        motion::core::cmd::KinPose m_posPCS {};   ///< PCS position where the violation occured
      };

      /// @brief Root cause structure for case, that some point is not reachable by the joint transformation
      struct RootCauseTrafoNotReachable
      {
        motion::core::cmd::KinPose m_posPCS {};   ///< PCS position where the issue occured (last valid pos)
      };

      /// @brief Root cause structure for case, that some point is not reachable by the joint transformation
      struct RootCauseTrafoError
      {
        motion::core::cmd::KinPose m_pose {};   ///< PCS position where the issue occured (last valid pos)
        bool m_isFwdTrafo {};                   ///< true, if the error occured in the forward trafo; false, if in the backward trafo (use either m_pose.m_pose or m_pose.m_axes)
        motion::core::job::JobResult m_trafoError {};  ///< the trafo error that occured
      };

      /// @brief Root cause structure for case, that some other (generic) error occured
      struct RootCauseGenericError
      {
        std::string m_text {};                    ///< text for the generic error
        std::uint32_t m_detailCode {};            ///< detail code of the generic error
        motion::core::cmd::KinPose m_posPCS {};   ///< PCS position where the issue occured (last valid pos)
      };

      /// @brief Root cause, why the kin jog was stopped
      using RootCause = std::variant<RootCauseNoError, RootCauseAxsLimit, RootCauseSafeZone, RootCauseTrafoNotReachable, RootCauseTrafoError, RootCauseGenericError>;


      // todo ----------------------------------------- Remove this (start) -----------------------------------------

      /// @brief defines the return type of several methods in the KinJogLimitHelper class
      enum class KinJogLimitHelperResult
      {
        OK_OK = 0,                      ///< okay, no message
        END_OF_INTERPOLATION,           ///< interpolation reached the end
        NOT_REACHABLE,                  ///< trafo not reachable
        ERROR_ERROR,                    ///< error in trafo occured
        STOP_CONDITION                  ///< stop condition occured
      };

      // todo ----------------------------------------- Remove this (end) -----------------------------------------


      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @brief This is the helper class for the kinematics jogging functionality.
      class KinJogLimitHelper
      {
      public: // methods

        /// @brief Constructor
        /// @param[in] isAxisJog              true, if axis should be jogged
        /// @param[in] iterPos                indexes of relevant positions axes
        /// @param[in] iterAxes               indexes of relevant additional axes
        /// @param[in] iterOri                indexes of relevant orientation axes
        /// @param[in] initialIncrement       initial increment from the command data
        /// @param[in] factorOriPartOfJogDir  factor of ori part regarding to the cmdDir
        /// @param[in] rotToLinFactor         factor to convert a rotational way into a translatorical way
        /// @param[in] oriPartInDir           true, if dir contains an ori part
        /// @param[in] normedDir              normed direction vector
        /// @param[in] iGeoIf                 geometry interface
        /// @param[in] iObjPtr                interface of the motion object
        /// @param[in] safeZonesIF            interface for safe zone calculations
        /// @param[in] kinAxsCfg              array for kinematics axes configuration access
        explicit KinJogLimitHelper(bool isAxisJog,
                                   const std::vector<std::uint8_t>& iterPos,
                                   const std::vector<std::uint8_t>& iterAxes,
                                   const std::vector<std::uint8_t>& iterOri,
                                   double initialIncrement,
                                   double factorOriPartOfJogDir,
                                   double rotToLinFactor,
                                   bool oriPartInDir,
                                   double* normedDir,    // should be of size MAX_AXES_PER_KIN
                                   const IGeometryRead* iGeoIf,
                                   motion::core::cmd::kin::IKinCmd* cmd,
                                   IObj* iObjPtr,
                                   ISafeZones* safeZonesIF,
                                   const KinAxsCfg* kinAxsCfg) :
                                   m_isAxisJog(isAxisJog), m_iterPos(iterPos), m_iterAxes(iterAxes), m_iterOri(iterOri),
                                   m_initialIncrement(initialIncrement), m_factorOriPartOfJogDir(factorOriPartOfJogDir), m_rotToLinFactor(rotToLinFactor), m_oriPartInDir(oriPartInDir), m_normedDir {normedDir},
                                   m_iGeoIf(iGeoIf), m_cmd(cmd), m_iObjPtr(iObjPtr), m_safeZonesIF(safeZonesIF), m_kinAxsCfg(kinAxsCfg) {}

        /// @brief Destructor
        virtual ~KinJogLimitHelper()noexcept = default;

        /// @brief function to find a valid target position
        /// @param[in]  startPose     kin jog start position
        /// @param[out] targetPose    valid target position
        /// @param[in]  isAxisJog     true, if axis should be jogged
        /// @param[out] rootCause     keeps track of the stop condition and is used later to create a proper diagnosis
        /// @return success or error
        JobResult findValidTargetPose(const cmd::KinPose& startPose, cmd::KinPose& targetPose, bool isAxisJog, RootCause &rootCause);


      private: // types

        /// @brief Structure to keep a position pair of PCS and ACS (same position in different coord. systems)
        struct PosPair
        {
          cmd::KinPose m_posPCS {};                            ///< PCS position with coordinates, orientation and additional axes
          double m_posACS[motion::core::MAX_AXES_PER_KIN] {};  ///< ACS position as 16 axis values
        };

        /// @brief function pointer type for step increment function
        using StepIncrementFuncPtr = std::function<KinJogLimitHelperResult(double increment, PosPair& newPose, RootCause& rootCause)>;

      private: // methods

        /// @brief function to interpolate along the path (either PCS or ACS) and check if each step is a valid motion
        /// @param[in/out] newPos           new kin jog position
        /// @param[in]     stepIncrementFct function to calculate a single interpolation step
        /// @param[in]     rootCause        keeps track of the stop condition and is used later to create a proper diagnosis
        /// @param[out]    increment        final increment counter, that lead to a not-ok position
        /// @return success or error
        KinJogLimitHelperResult interpolateAlongPath(PosPair& newPos, const StepIncrementFuncPtr& stepIncrementFct, RootCause& rootCause, std::uint32_t& increment);

        /// @brief function to calculate a single interpolation step in ACS
        /// @param[in]  increment   step increment counter
        /// @param[in]  startPose   kin jog start position
        /// @param[out] newPos      new kin jog target position
        /// @param[out] rootCause   keeps track of the stop condition and is used later to create a proper diagnosis
        /// @return success or error
        KinJogLimitHelperResult stepIncrementACS(double increment, const cmd::KinPose& startPose, PosPair& newPos, RootCause& rootCause);

        /// @brief function to calculate a single interpolation step in PCS
        /// @param[in]  increment   step increment counter
        /// @param[in]  startPose   kin jog start position
        /// @param[out] newPos      new kin jog target position
        /// @param[out] rootCause   keeps track of the stop condition and is used later to create a proper diagnosis
        /// @return success or error
        KinJogLimitHelperResult stepIncrementPCS(double increment, const cmd::KinPose& startPose, PosPair& newPos, RootCause& rootCause);

        /// @brief function to check if the jog motion is good
        /// @param[in]  startPos    kin jog start position of step
        /// @param[out] endPos      kin jog target position of step
        /// @param[out] rootCause   keeps track of the stop condition and is used later to create a proper diagnosis
        /// @return true, if motion is good
        bool isMotionGood(const PosPair& startPos, const PosPair& endPos, RootCause& rootCause);

        /// @brief function to check if the jog motion is good
        /// @param[in]  lastIncrement     increment of the iteration before
        /// @param[in]  stepIncrementFct  function to calculate a single interpolation step
        /// @param[out] finalPose         final target position
        /// @param[out] rootCause         keeps track of the stop condition and is used later to create a proper diagnosis
        /// @return success or error
        JobResult iterateToLimit(std::uint32_t lastIncrement, const StepIncrementFuncPtr& stepIncrementFct, PosPair& finalPos, RootCause& rootCause);

      private: // data

        StepIncrementFuncPtr m_stepIncrementFct {}; ///< function to calculate a single interpolation step

        bool m_isAxisJog {};                        ///< is it axs jog
        std::vector<std::uint8_t> m_iterPos {};     ///< indexes of relevant positions axes
        std::vector<std::uint8_t> m_iterAxes {};    ///< indexes of relevant additional axes
        std::vector<std::uint8_t> m_iterOri {};     ///< indexes of relevant orientation axes
        double m_initialIncrement {};               ///< initial increment of the command data
        double m_factorOriPartOfJogDir {};          ///< factor of ori part regarding to the cmdDir
        double m_rotToLinFactor {1.0};              ///< factor to convert a rotational way into a translatorical way
        bool m_oriPartInDir {};                     ///< true, if dir contains an ori part
        const double *m_normedDir {};               ///< normed direction vector
        const IGeometryRead* m_iGeoIf {};           ///< this is the geometry interface for start and end position
        motion::core::cmd::kin::IKinCmd* m_cmd {};  ///< cmd in which this job runs.
        IObj* m_iObjPtr {};                         ///< Interface of the motion object
        ISafeZones* m_safeZonesIF {};               ///< interface for safe zone calculations
        const KinAxsCfg* m_kinAxsCfg {};            ///< Array for kinematics axes configuration access
      };

    }
  }
}
