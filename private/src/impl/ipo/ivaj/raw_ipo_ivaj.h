#pragma once

// ---------------------------------------------------------------------------
//
//! @file       raw_ipo_ivaj.h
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
//! This file is part of the motion library and implements the raw ipo for
//! the ipo IVAJ.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/iFoIXg">https://inside-docupedia.bosch.com/confluence/x/iFoIXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <forward_list>

#include "path_constrains.h"
#include "zone_refinement.h"
#include "zone_cluster.h"
#include "trajectory_helper.h"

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

      class IGeometryRead;

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class RawIpoIVAJ
      //! This is the interface for the raw ipo of the ipo IVAJ.
      class RawIpoIVAJ
      {
      public: // methods

        //! @brief Constructor
        explicit RawIpoIVAJ() = default;
        //! @brief Destructor
        virtual ~RawIpoIVAJ() noexcept = default;


        /// @brief initializes the raw ipo
        /// @param[in]   zoneMgr          pointer to the zone manager
        /// @param[in]   geoFunct         Function for calling the geometry JobList of the command
        /// @param[in]   axisConfig       axes configuration pointer
        /// @param[in]   axisConfigLim    limited axes configuration pointer
        //! @param[in]   axisDynFact      axis dynamics limitations (relative, optional)
        /// @param[in]   pathLimits       commanded path dynamic limits
        /// @param[in]   accRadialLim     radial acceleration limit (can be used to reduce the maximum path velocity)
        /// @param[in]   suppressRawIpoACS  true: suppress the raw ipo ACS (no zone splitting from axis derivatives); false: use the complete raw ipo
        /// @param[in]   targetDist       target distance; way/length of the command path
        /// @param[in]   cycleTime        cycle time
        /// @param[in]   diagnosis        pointer to the diagnosis object (will be filled - but not sent - in case of an error); caller must still set the source information and send the diagnosis
        /// @param[in]   velStartMax      max. limit for the command transition velocity from the previous command
        /// @param[in]   velEndMax        max. limit for the command transition velocity to the following command
        /// @param[in]   kinParam         pointer to the kinematic parameter map (optional, can be used for additional limits or for the zone clustering)
        /// @param[in]   geoRead          pointer to the geometry read interface 
        void init(ipo::IZoneManager* zoneMgr, const GeoFunct& geoFunct,
                  const cmd::KinAxsCfgT& axisConfig, const cmd::KinAxsCfgT& axisConfigLim, const cmd::DynamicLimitsT* axisDynFact,
                  ipo::ZoneLimits& pathLimits, double accRadialLim, bool suppressRawIpoACS, double targetDist, double cycleTime, dia::IDia* diagnosis, double velStartMax = 0.0, double velEndMax = 0.0,
                  const motion::core::kv_pair::KVPairMapWithMutex* kinParam = nullptr, IGeometryRead* geoRead = nullptr);

        //! @brief creates the zones of the command (within the zone manager)
        //! @return  true on success
        bool createZones();

        //! @brief set pointer to the sub classes; tests can use this to install mockups
        //! @param[in]   pathConstrains    pointer to the path constrains sub class
        //! @param[in]   zoneRefinement    pointer to the zone refinement sub class
        void setSubClasses(IPathConstrains* pathConstrains, IZoneRefinement* zoneRefinement);

      private: // methods

        //! @brief prepare the zoneData for the initial zone (in the to-do-list)
        //! @param[in]   totalWay     total way of the command (>= 0)
        //! @return  true on success
        bool prepareInitialZone(double totalWay);

        //! @brief work on the to-do-list to check all zones and split when required
        //! @return  true on success
        bool refineZones();

        //! @brief set the effective limits of a single zone in the zone manager based on the data of the to-do-list
        //! @param[in]   zone     the data of the to-do-list
        //! @param[out]  dest     zone in the zone manager, in which the limits should be set
        static void setZoneEffectiveLimits(const ZoneData& zone, ::motion::core::ipo::ZoneEffLimits& dest);

        //! @brief split a single zone and update all data structures
        //! @param[in,out]   zonePtr     zone in the zone manager, that should be split
        //! @param[in,out]   zoneData    the data of the to-do-list, must also be modified
        //! @param[in]       waySplit    way at which the zone should be splitted
        //! @return  true on success
        bool splitZone(::motion::core::ipo::Zone* zonePtr, ZoneData& zoneData, double waySplit);

        /// @brief calculate the additional limits for the axes configuration in parameter
        /// @param[in]     axsConfig    axes configuration
        void calculateAdditionalLimits(const ::motion::core::cmd::KinAxsCfgT* axsConfig);


      private: // types

      private: // data
        ::motion::core::ipo::IZoneManager* m_zoneMgr {};          ///< pointer to the zone manager
        std::forward_list<ZoneData> m_zoneData;                   ///< hold the already calculated data of the zones to be checked (== to-do-list)
        ::motion::core::ipo::ZoneLimits m_pathLimits {};          ///< commanded path limits (copy of the original commanded limits, that might be reduced to meaningful values)
        double m_cmdTransLimitVel {};                             ///< velocity transition limit at the end of the command

        PathConstrains m_pathConst;                               ///< path constrains sub class
        ZoneRefinement m_zoneRef;                                 ///< zone refinement sub class
        TrajectoryHelper m_trajHelper;                            ///< trajectory helper to determine maximum path velocity based on a simple VA profile
        ZoneCluster m_zoneCluster;                                ///< zone cluster sub class
        IPathConstrains* m_pathConstrains {&m_pathConst};         ///< pointer to the path constrains sub class
        IZoneRefinement* m_zoneRefinement {&m_zoneRef};           ///< pointer to the zone refinement sub class
        const ::motion::core::cmd::KinAxsCfgT* m_axisConfigLim {};///< pointer to the limited axes configuration. m_axisConfigLim is equal to m_axisConfig, if no limited axes configuration exist.
        const ::motion::core::cmd::KinAxsCfgT* m_axisConfig {};   ///< pointer to the axes configuration
        double m_cycleTime {};                                    ///< cycle time
        const motion::core::kv_pair::KVPairMapWithMutex* m_kinParam {nullptr};   ///< pointer to the kinematic parameter map (optional, can be used for additional limits or for the zone clustering)
      };
    }
  }
}
