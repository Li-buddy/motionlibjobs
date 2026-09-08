#pragma once

// ---------------------------------------------------------------------------
//
//! @file       trajectory_helper.h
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
//! This file is part of the motion library and implements the trajectory helper for
//! the ipo IVAJ.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/iFoIXg">https://inside-docupedia.bosch.com/confluence/x/iFoIXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "i_trajectory_helper.h"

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
      //! @class TrajectoryHelper
      //! This is the interface for the trajectory helper of the ipo IVAJ.
      class TrajectoryHelper : public ITrajectoryHelper
      {
      public: // methods
        //! @brief Constructor
        TrajectoryHelper() = default;
        //! @brief Destructor
        virtual ~TrajectoryHelper() noexcept override = default;

        //! @brief initialize the trajectory helper
        //! @param[in]  way       the total way of the command
        //! @param[in]  velStart  the maximum start velocity of the command
        //! @param[in]  velEnd    the maximum end velocity of the command
        //! @param[in]  velMax    the commanded+configured maximum path velocity of the command
        //! @param[in]  accMax    the commanded+configured maximum path acceleration of the command
        //! @param[in]  decMax    the commanded+configured maximum path deceleration of the command
        //! @return true on success
        bool init(double way, double velStart, double velEnd, double velMax, double accMax, double decMax);

        double getVel(double way) const final;
        double getTotalWay() const final;

      private:  // methods

        //! @brief calculates the maximum possible path velocity at the given way for an acceleration phase
        //! @param[in]  way       the way at which the velocity is requested
        //! @return  the maximum possible path velocity at the given way for an acceleration phase
        double getVelOfAccPhase(double way) const;

        //! @brief calculates the maximum possible path velocity at the given way for an deceleration phase
        //! @param[in]  way       the way at which the velocity is requested
        //! @return  the maximum possible path velocity at the given way for an deceleration phase
        double getVelOfDecPhase(double way) const;

        //! @brief check if we only can do acceleration in this command
        //! When we only can do acceleration in this command, this method sets up all data for later calls of getVel().
        //! @param[in]  totalWay    the total way of the command
        //! @return  true, when we only can do acceleration in this command and can about all calculations
        bool checkPureAcceleration(double totalWay);

        //! @brief check if we only can do deceleration in this command
        //! When we only can do deceleration in this command, this method sets up all data for later calls of getVel().
        //! @param[in]  totalWay    the total way of the command
        //! @return  true, when we only can do deceleration in this command and can about all calculations
        bool checkPureDeceleration(double totalWay);

      private:  // data

        double m_wayAcc {};      //!< way of phase with constant acceleration
        double m_wayConst {};    //!< way of phase with constant velocity
        double m_wayDec {};      //!< way of phase with constant deceleration
        double m_totalWay {};    //!< total way of the command

        double m_velMax {};      //!< velocity limit
        double m_velStart {};    //!< start velocity
        double m_velEnd {};      //!< end velocity
        double m_accMax {};      //!< acceleration limit
        double m_decMax {};      //!< deceleration limit
      };
    }
  }
}
