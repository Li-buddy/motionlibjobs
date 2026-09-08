#pragma once

// ---------------------------------------------------------------------------
//
//! @file       ipo_kin_async_safe_area.h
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
//! This file is part of the motion library and defines some helper functions
//! for the very special interpolator for the KinMoveDirectAsync and the safe area monitoring.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/lR9gYg">https://inside-docupedia.bosch.com/confluence/x/lR9gYg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "i_ipo_kin_async.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/common/interface/i_dia.h"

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

      //! @class IpoKinAsyncSafeArea
      //! This is the helper class for the very special interpolator for the KinMoveDirectAsync and safe area monitoring.
      class IpoKinAsyncSafeArea
      {
      public: // methods

        //! @brief Constructor.
        explicit IpoKinAsyncSafeArea() = default;
        //! @brief Destructor.
        virtual ~IpoKinAsyncSafeArea() noexcept = default;
        
        //! delete unwanted Copy Constructor.
        IpoKinAsyncSafeArea(const IpoKinAsyncSafeArea&) = delete;
        //! delete unwanted assignment Constructor.
        IpoKinAsyncSafeArea& operator=(IpoKinAsyncSafeArea const&) = delete;
        
        /// @brief Prepare job (calculate additional lines for safe zone check)
        /// @param[in]  kinCmd      pointer to the command (required for transformations ACS->PCS)
        /// @param[in]  startPCS    start position of the motion in PCS
        /// @param[in]  endPCS      end position of the motion in PCS
        /// @param[in]  ipo         the async interpolator (must be initialized), that will be used for calculations
        /// @param[out] lines       additional safe area check lines are added to this vector
        /// @param[in]  dia         diagnosis of the motion object
        /// @return     STATUS_OK, when okay.
        static job::JobResult calcAdditionalSafeZoneLines(cmd::kin::IKinCmd* kinCmd, const cmd::KinPose& startPCS, const cmd::KinPose& endPCS,
                                                          IIpoKinAsync& ipo, std::vector<cmd::SafeZoneLineT>& lines, dia::IDia* dia);

      private: // methods

        /// @brief just a helper to calculate a PCS position base on a given time stamp
        /// @param[in]  kinCmd      pointer to the command (required for transformations ACS->PCS)
        /// @param[in]  ipo         the async interpolator, that will be used for calculations
        /// @param[in]  time        time stamp, that leads to the PCS position
        /// @param[out] PCSPos      the PCS position is returned here
        /// @param[in]  dia         diagnosis of the motion object
        /// @return                     Return value indicating success or error.
        static job::JobResult getPCSPosition(cmd::kin::IKinCmd* kinCmd, IIpoKinAsync& ipo, double time, cmd::KinPose& PCSPos, dia::IDia* dia);

      };
    }
  }
}
