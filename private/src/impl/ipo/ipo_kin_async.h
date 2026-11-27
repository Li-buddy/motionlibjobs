#pragma once

// ---------------------------------------------------------------------------
//
//! @file       ipo_kin_async.h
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
//! This file is part of the motion library and implements the administration
//! for the instances of the very special interpolator for the KinMoveDirectAsync.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/lR9gYg">https://inside-docupedia.bosch.com/confluence/x/lR9gYg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "i_ipo_kin_async.h"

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
      constexpr std::size_t UNSET = static_cast<std::size_t>(-1);     //!< uninitialize value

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
      
      //! @class IpoKinAsync
      //! This is the class of the very special interpolator for the KinMoveDirectAsync
      class IpoKinAsync : public IIpoKinAsync
      {
      public: // methods
        //! @brief Constructor.
        IpoKinAsync() = default;

        //! @brief Destructor.
        virtual ~IpoKinAsync() noexcept override = default;

        //! delete unwanted Copy Constructor.
        IpoKinAsync(const IpoKinAsync&) = delete;
        //! delete unwanted assignment Constructor.
        IpoKinAsync& operator=(IpoKinAsync const&) = delete;

        IIpo *createNew() const final;
        IpoResult prepare() final;

        IpoResult execute(const double currentTime, double* position, double* velocity, double* acceleration, double* jerk) final;
        double getTotalTime() const final;
        double getTotalWay() const final;
        double getTotalWaySigned() const final;


        // from the IIpoKinAsync interface
        IpoResult init(const double* startPos, const double* targPos, cfg::IAxsCfg* const* axsCfg, const cmd::DynamicLimitsT& dynFact, dia::IDia* diag, double cycleTime) final;
        IpoResult replan(const double* ipoPos, double velFactor, double accFactor,
                         const std::array<double, MAX_AXES_PER_KIN>& velAxsDriveSLS,
                         const std::array<bool, MAX_AXES_PER_KIN>& flagAxsDriveSLS,
                         DriveSafetyOperationMode safeOpMode) final;

        void updatePos(double* ipoPos) final;
        std::vector<double> getAxsFinishTimes() const final;
        std::vector<cmd::KinPose> getAxsFinishPositionsConstVel() const final;
        IpoResult setPathStartVel(double pathStartVel) final;

      private: // types

        //! @brief data of a single axis
        struct SingleAxisData
        {
          std::size_t m_index {};         //!< index of this axis in the kinematics axes array
          std::unique_ptr<IIpo> m_ipo;    //!< pointer to the interpolator of this axis
          double m_baseAcc {};            //!< base max. acceleration limit (before using the override factor)
          double m_basePos {};            //!< position in the last preparation
          double m_lastVel {};            //!< last calculated velocity for this axis (required for replanning because of override change)
          double m_lastAcc {};            //!< last calculated acceleration for this axis (required for replanning because of override change)
          double m_dir {1.0};             //!< move direction
          double m_velLim[2] {};          //!< lower and upper velocity limit
          bool m_active {true};           //!< is this instance still active? (it's not, when the ipo reached its target position)
        };

        //! @brief data for the synchronous coodinates without axes
        struct SyncCoordData
        {
          bool m_isInit {false};                     //!< has the structure been initialized (this only have to be done once)
          std::size_t m_refAxsIdx {UNSET};           //!< index of the reference axis for the stubs
          std::vector<std::size_t> m_coordIdx;       //!< stubs for the 1D interpolators for all moving coordinates, that have no axes assigned
        };


      private: //methods

        /// @brief find the max. time of all sub interpolators
        /// @return the max. time of all sub interpolators
        double determineTotalTime();

        /// @brief calculate the distance from the start position to the given target position
        /// @param[in]  target   target position for the length calculation
        /// @return the distance from the start position to the given target position
        double determineWayToTarget(const double* target);

        /// @brief determines the effective axis velocity taking safety state into account
        /// @param[in] velActCmd          act cmd vel for axis (velMax * poti)
        /// @param[in] velAxsDriveSLS     configured safe velocity for the focused axis
        /// @param[in] flagAxsDriveSLS    configured safety state for the focused axis
        /// @param[in] safeOpMode         current safety operation mode read from drives in execution task
        /// @return determined effective velocity
        double getVelAxsIpoEff(double velActCmd, double velAxsDriveSLS,
                               bool flagAxsDriveSLS, DriveSafetyOperationMode safeOpMode) const;


      private: //data
        double m_totalTime {};                        //!< total time (max. time of all sub interpolators)
        double m_totalWay {};                         //!< total length of the motion (as sqrt of the sum of squard differences)
        double m_startPos[MAX_AXES_PER_KIN] {};       //!< start position
        double m_targPos[MAX_AXES_PER_KIN] {};        //!< target position
        double m_ipoPos[MAX_AXES_PER_KIN] {};         //!< interpolated position (will be updated every cycle)
        dia::IDia* m_diag {};                         //!< pointer to the diagnosis object of the kinematics

        std::vector<SingleAxisData> m_activeIpo;        //!< the 1D interpolators for all moving axes
        SyncCoordData m_syncData;                       //!< data for the synchronous coodinates without axes
      };
    }
  }
}
