#pragma once

// ---------------------------------------------------------------------------
//
//! @file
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
//! This file is part of the motion library and implements the zone cluster helper for
//! the ipo IVAJ.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/iFoIXg">https://inside-docupedia.bosch.com/confluence/x/iFoIXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <vector>
#include <functional>
#include <queue>

#include "motion/math/interface/i_zone_manager.h"

#include "motion/base/utility/key_value_pair_map_mutex.h"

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
      //! @class ZoneCluster
      //! This is the interface for the zone cluster helper of the ipo IVAJ.
      class ZoneCluster
      {
      public:  // methods
        //! @brief Constructor
        ZoneCluster() = default;
        //! @brief Destructor
        virtual ~ZoneCluster() noexcept = default;

        //! @brief merge adjacent zones with approximately identical path constraints
        //! @param[in]   zones      the zones to be clustered
        //! @param[in]   kinParam   the kinematic parameters to be considered for the merge decision
        void mergeZones(::motion::core::ipo::IZoneManager* zoneMgr, const motion::core::kv_pair::KVPairMapWithMutex* kinParam = nullptr);

      private:  // types

        //! @brief cluster data (required to find a good merge solution)
        struct ClusterData
        {
          std::size_t m_idx;    //!< index of the zone
          std::size_t m_left;   //!< number of zones to merge to the left
          std::size_t m_right;  //!< number of zones to merge to the right
        };

        //! @brief helper to compare two entries in our priority queue
        struct MergePair
        {
          std::size_t m_index;    //!< index of the first zone of the pair to be merged (the second zone is index + 1)
          double m_difference;    //!< difference of the dynamic limits of the two zones (scaled with the factors)

          //! @brief comparison operator for the priority queue (we want the smallest difference on top)
          //! @param[in]   other   the other MergePair to compare with
          //! @return  true if this MergePair has a greater difference than the other
          bool operator>(const MergePair& other) const
          {
            return m_difference > other.m_difference;
          }
        };

      private:  // methods

        //! @brief find clusters in the zones
        //! @param[out]  clusters   put the data of the clusters here
        void findClusters(std::vector<ClusterData>& clusters);

        //! @brief check how many zones are valid from a given zone
        //! @param[in]   startIdx   start from the zone with this index
        //! @param[in]   offset     -1 or +1; move into this direction
        //! @return  then number of zones, that might be merged with the zone with the index startIdx
        std::size_t findValidZones(std::size_t startIdx, int offset);

        //! @brief check if the given zones might be merged
        //! @param[in]   base       base zone
        //! @param[in]   test       zone to be tested
        //! @return  true, when the given zones may be merged
        bool isZoneValid(const ::motion::core::ipo::Zone& base, const ::motion::core::ipo::Zone& test);

        //! @brief merge the zones from the given start index to the given end index
        //! @param[in]     startIdx start index where to merge
        //! @param[in]     endIdx   end index where to merge
        void mergeClusterZones(std::size_t startIdx, std::size_t endIdx);

        //! @brief adapt the cluster data to the recently done merge of the zones from the given start index to the given end index
        //! @param[in,out] clusters the cluster data, that have to be adapted
        //! @param[in]     startIdx start index where was merged
        //! @param[in]     endIdx   end index where was merged
        static void adaptClusters(std::vector<ClusterData>& clusters, std::size_t startIdx, std::size_t endIdx);

        //! @brief remove all clusters from the given vector, that are of size 1
        //! @param[in,out] clusters the cluster data, that should be cleaned
        static void removeSizeOneClusters(std::vector<ClusterData>& clusters);

        //! @brief read the kinematic parameters from the given key-value-pair map and set the factors for the merge decision
        //! @param[in]   kinParam   the kinematic parameters to be considered for the merge decision
        void readKinematicParameters(const motion::core::kv_pair::KVPairMapWithMutex& kinParam);

        //! @brief Merge zones until the number is less or equal to the given limit. Always merge the zones with the smallest difference of dynamic limits.
        //! @param[in]   targetSize Number of zones, that should be not exceeded
        void reduceZoneCntToLimit(size_t targetSize);

        //! @brief Merge zones until there is only a limited number of zones per path length.
        //! @param[in]   kinParam   the kinematic parameters to be considered for the merge decision
        void limitNumberOfZonesPerPathLength(const motion::core::kv_pair::KVPairMapWithMutex* kinParam);

        //! @brief get a scaled difference based on the dynamic limits of two zones.
        //! @param[in]  zone1       effective limits of first zone
        //! @param[in]  zone2       effective limits of second zone
        //! @return scaled difference based on the dynamic limits of two zones
        double getScaledDifference(const motion::core::ipo::ZoneEffLimits& zone1, const motion::core::ipo::ZoneEffLimits& zone2) const;

        //! @brief Count the number of zones currently held by the zone manager.
        //! @return  number of zones
        std::size_t countZones() const;

        //! @brief Build the priority queue of adjacent zone pairs sorted by their scaled difference.
        //! @param[in]   cnt    number of zones
        //! @param[out]  next   linked-list next indices
        //! @param[out]  prev   linked-list previous indices
        //! @return priority queue of MergePair entries (smallest difference on top)
        std::priority_queue<MergePair, std::vector<MergePair>, std::greater<MergePair>>
          buildMergePriorityQueue(std::size_t cnt, std::vector<std::size_t>& next, std::vector<std::size_t>& prev) const;

        //! @brief Merge zone pairs from the priority queue until mergeCount merges have been performed.
        //! @param[in]     cnt        total number of zones
        //! @param[in]     mergeCount number of merges to perform
        //! @param[in,out] next       linked-list next indices
        //! @param[in,out] prev       linked-list previous indices
        //! @param[in,out] active     flags indicating which zones are still active
        //! @param[in,out] pq         priority queue of MergePair entries
        void mergeZonePairs(std::size_t cnt, std::size_t mergeCount,
                            std::vector<std::size_t>& next, std::vector<std::size_t>& prev,
                            std::vector<bool>& active,
                            std::priority_queue<MergePair, std::vector<MergePair>, std::greater<MergePair>>& pq);

        //! @brief Compact the active zones by shifting them to the front of the zone manager.
        //! @param[in]   cnt    total number of zones before compaction
        //! @param[in]   active flags indicating which zones are still active
        //! @param[in]   targetSize number of zones after compaction
        void compressZones(std::size_t cnt, const std::vector<bool>& active, std::size_t targetSize);

        /// @brief Merge/copy the effective limits of two zones into the first one (which is kept active).
        ///
        /// The effective limits of the resulting zone are the minimum of the effective limits of the two zones.
        /// The second zone is not kept active after this operation and has to be removed in a later step.
        /// 
        /// @param[in,out] dest       First zone, where the merged effective limits are stored (and which is kept active)
        /// @param[in]     src2       Second zone, which is merged into the first one (and which is not kept active)
        static void mergeZoneEffectiveLimits(::motion::core::ipo::ZoneEffLimits& dest, const ::motion::core::ipo::ZoneEffLimits& src2);

      private:  // data

        ::motion::core::ipo::IZoneManager* m_zoneMgr {};      //!< the zone manager

        static std::function<bool(const ZoneCluster::ClusterData& a, const ZoneCluster::ClusterData& b)> s_compare;       ///< compare function for two clusters

        const double VEL_FACTOR = 0.025;                      //!< default velocity factor to determine if two zones may be merged (2.5%)
        const double ACC_FACTOR = 0.1;                        //!< default acceleration factor to determine if two zones may be merged (10%)
        const double JRK_FACTOR = 0.5;                        //!< default jerk factor to determine if two zones may be merged (50%)

        double m_velFactor = VEL_FACTOR;                      //!< velocity factor to determine if two zones may be merged
        double m_accFactor = ACC_FACTOR;                      //!< acceleration factor to determine if two zones may be merged
        double m_jrkFactor = JRK_FACTOR;                      //!< jerk factor to determine if two zones may be merged
        double m_velScaleFactor{1.0};                         //!< scaling velocity factor to determine a scaled difference between the dynamic limits of two zones
        double m_accScaleFactor{1.0};                         //!< scaling acceleration factor to determine a scaled difference between the dynamic limits of two zones
        double m_jrkScaleFactor{1.0};                         //!< scaling jerk factor to determine a scaled difference between the dynamic limits of two zones
      };
    }
  }
}
