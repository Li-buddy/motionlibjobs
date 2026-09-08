#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_ipo_kin_async.h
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
//! This file is part of the motion library and defines an interface for the administration
//! for the instances of the very special interpolator for the KinMoveDirectAsync.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/lR9gYg">https://inside-docupedia.bosch.com/confluence/x/lR9gYg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/common/interface/i_dia.h"
#include "motion/math/common/ipo.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/core/extension/i_axs_cfg.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace ipo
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
      
      //! @class IIpoKinAsync
      //! This is the interface of the very special interpolator for the KinMoveDirectAsync
      class IIpoKinAsync : public Ipo
      {
      public: // methods
        //! @brief Constructor.
        IIpoKinAsync() = default;

        //! @brief Destructor.
        virtual ~IIpoKinAsync() noexcept = default;

        /// @brief initialize the interpolator
        /// @param[in]  startPos   16 values of the start position of all axes
        /// @param[in]  targPos    16 values of the target position of all axes
        /// @param[in]  axsCfg     16 pointers to the axis configuration or nullptr when no axis is assigned
        /// @param[in]  dynFact    dynamic limit factors
        /// @param[in]  diag       pointer to the diagnosis object of the kinematics
        /// @param[in]  cycleTime  cycle time
        /// @return success or error
        virtual IpoResult init(const double* startPos, const double* targPos, cfg::IAxsCfg* const* axsCfg, const cmd::DynamicLimitsT& dynFact, dia::IDia* diag, double cycleTime) = 0;

        /// @brief replan all sub interpolators based on the given position
        /// @param[in]  ipoPos          16 values of the last interpolated position
        /// @param[in]  velFactor       factor for the commanded velocity
        /// @param[in]  accFactor       factor for the commanded acceleration
        /// @param[in]  velAxsDriveSLS  configured safe axis velocity for every axis
        /// @param[in]  flagAxsDriveSLS configured safe enable state velocity for every axis
        /// @param[in]  safeOpMode      current safety operation mode read from drives in execution task
        /// @return success or error
        virtual IpoResult replan(const double* ipoPos, double velFactor, double accFactor,
                                 const std::array<double, MAX_AXES_PER_KIN>& velAxsDriveSLS,
                                 const std::array<bool, MAX_AXES_PER_KIN>& flagAxsDriveSLS,
                                 DriveSafetyOperationMode safeOpMode) = 0;

        /// @brief replan all sub interpolators based on the given path start velocity
        /// @param[in]  pathStartVel    requested path start velocity
        /// @return success or error
        virtual IpoResult setPathStartVel(double pathStartVel) = 0;

        /// @brief copy the internal interpolated position to the given destination
        /// @param[out] ipoPos    copy the interpolated position here (must be at least MAX_AXES_PER_KIN doubles)
        virtual void updatePos(double* ipoPos) = 0;

        /// @brief get the finish times of all underlaying interpolators
        /// @return the finish times of all underlaying interpolators
        virtual std::vector<double> getAxsFinishTimes() const = 0;

        /// @brief get the finish positions of all underlaying interpolators assuming equal constant velocity
        /// @return the finish positions of all underlaying interpolators assuming equal constant velocity
        virtual std::vector<cmd::KinPose> getAxsFinishPositionsConstVel() const = 0;

      };
    }
  }
}
