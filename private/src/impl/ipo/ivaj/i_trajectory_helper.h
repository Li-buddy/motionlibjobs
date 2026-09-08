#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_trajectory_helper.h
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
//! This file is part of the motion library and defines the interface for the trajectory helper for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------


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
      //! @class ITrajectoryHelper
      //! This is the interface for the trajectory helper of the ipo IVAJ.
      class ITrajectoryHelper
      {
      public: // methods
        //! @brief Constructor
        ITrajectoryHelper() = default;
        //! @brief Destructor
        virtual ~ITrajectoryHelper() noexcept = default;

        //! @brief Calculates an upper bound of the path velocity at the given way,
        //!        based on the start and end transition velocity of the command.
        //! @param[in]  way       the way at which the velocity is requested
        //! @return  the maximum possible path velocity at the given way
        virtual double getVel(double way) const = 0;

        //! @brief returns the total way of the path
        //! @return  the total way of the path
        virtual double getTotalWay() const = 0;

      };
    }
  }
}
