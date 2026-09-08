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
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>

#include "zone_cluster.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;
using namespace motion::core::kv_pair;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

// anonymous namespace for file local constants
namespace 
{
  const std::string ZONE_CLUSTER_VEL_FACTOR {"ZONE_CLUSTER_VEL_FACTOR"};   ///< key for the velocity factor in the kinematic parameter map
  const std::string ZONE_CLUSTER_ACC_FACTOR {"ZONE_CLUSTER_ACC_FACTOR"};   ///< key for the acceleration factor in the kinematic parameter map
  const std::string ZONE_CLUSTER_JRK_FACTOR {"ZONE_CLUSTER_JRK_FACTOR"};   ///< key for the jerk factor in the kinematic parameter map
  const std::string ZONES_PER_PATH_LENGTH {"ZONES_PER_PATH_LENGTH"};       ///< key for the max. number of zones per path length (in meters)

  const double ZONES_PER_PATH_LENGTH_DEFAULT = 100.0 / 5.0;      // one zone per 5cm (path length is in meters); multiply this value with the path length in meters and you get the max. number of zones
  const double MINIMUM_FACTOR = 1E-4;                            // minimum allowed factor
}


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------


/// @brief Comparator for ClusterData objects used to determine merge priority.
///
/// Compares two ClusterData entries by their total span (left + right neighbor count),
/// so that the cluster with the largest span is selected first for merging.
///
/// @param[in] a  First cluster data entry to compare.
/// @param[in] b  Second cluster data entry to compare.
/// @return       @c true if the total span of @p a is less than the total span of @p b,
///               @c false otherwise.
std::function<bool(const ZoneCluster::ClusterData& a, const ZoneCluster::ClusterData& b)> ZoneCluster::s_compare =
               [] (const ZoneCluster::ClusterData& a, const ZoneCluster::ClusterData& b) -> bool
  {
    return a.m_left + a.m_right < b.m_left + b.m_right;
  };



void ZoneCluster::mergeZones(::motion::core::ipo::IZoneManager* zoneMgr, const motion::core::kv_pair::KVPairMapWithMutex* kinParam)
{
  m_zoneMgr = zoneMgr;
  if (m_zoneMgr->getFirstZoneOfCmd() == m_zoneMgr->getLastZoneOfCmd())
  {
    // there is only one zone (or none zone at all), nothing to merge
    return;
  }

  // Read kinematic parameters if provided
  if (kinParam)
  {
    readKinematicParameters(*kinParam);
  }


  // Step 1: First look for clusters of adjacent zones with similar dynamic limits and merge them (without considering the path length).
  // This is done iteratively by always merging the cluster with the largest number of similar neighbors until no more clusters are left.
  std::vector<ClusterData> clusters;
  findClusters(clusters);

  while (!clusters.empty())
  {
    auto max = std::max_element(clusters.begin(), clusters.end(), s_compare);
    auto startIdx = max->m_idx - max->m_left;
    auto endIdx = max->m_idx + max->m_right;
    mergeClusterZones(startIdx, endIdx);
    adaptClusters(clusters, startIdx, endIdx);
  }

  // Step2: Now limit the number of zones based on the path length of the command.
  limitNumberOfZonesPerPathLength(kinParam);
}

void ZoneCluster::limitNumberOfZonesPerPathLength(const motion::core::kv_pair::KVPairMapWithMutex* kinParam)
{
  m_velScaleFactor = 1.0 / std::max(m_velFactor, MINIMUM_FACTOR);
  m_accScaleFactor = 1.0 / std::max(m_accFactor, MINIMUM_FACTOR);
  m_jrkScaleFactor = 1.0 / std::max(m_jrkFactor, MINIMUM_FACTOR);
  auto normingFactor = 1.0 / (m_velScaleFactor + m_accScaleFactor + m_jrkScaleFactor);
  m_velScaleFactor *= normingFactor;
  m_accScaleFactor *= normingFactor;
  m_jrkScaleFactor *= normingFactor;
  double zonesPerPathLength = ZONES_PER_PATH_LENGTH_DEFAULT;      // one zone per 5cm (path length is in meters); multiply this value with the path length in meters and you get the max. number of zones
  if (kinParam)
  {
    KeyValuePairMapWithMutex::getValue(*kinParam, ZONES_PER_PATH_LENGTH, zonesPerPathLength);    // hidden parameter can overwrite the default
  }

  double pathLength = m_zoneMgr->getLastZoneOfCmd()->m_effectiveLimits.m_wayEnd;
  // Since pathLength is always > 0 and zonesPerPathLength is positive, std::ceil guarantees that targetZonesCntLimit is at least 1. So we never end up reducing the zone count to zero.
  std::size_t targetZonesCntLimit = static_cast<std::size_t>(std::ceil(pathLength * zonesPerPathLength));
  reduceZoneCntToLimit(targetZonesCntLimit);
}

double ZoneCluster::getScaledDifference(const motion::core::ipo::ZoneEffLimits& zone1, const motion::core::ipo::ZoneEffLimits& zone2) const
{
  auto difVel = fabs(zone1.m_velMax - zone2.m_velMax) * m_velScaleFactor;
  auto difAcc = std::max(fabs(zone1.m_accMax - zone2.m_accMax), fabs(zone1.m_decMax - zone2.m_decMax)) * m_accScaleFactor;
  auto difJrk = std::max(fabs(zone1.m_jrkAccMax - zone2.m_jrkAccMax), fabs(zone1.m_jrkDecMax - zone2.m_jrkDecMax)) * m_jrkScaleFactor;
  return difVel + difAcc + difJrk;
}

void ZoneCluster::reduceZoneCntToLimit(size_t targetSize)
{
  const std::size_t cnt = countZones();

  // do we hate to do anything at all?
  if (cnt <= targetSize)
  {
    return;
  }

  std::vector<std::size_t> next(cnt), prev(cnt);
  std::vector<bool> active(cnt, true);

  // build the priority queue with all mergeable pairs of zones
  auto pq = buildMergePriorityQueue(cnt, next, prev);

  // now merge the zones until we are down to the target size
  mergeZonePairs(cnt, cnt - targetSize, next, prev, active, pq);

  // finally, compact the zones in the zone manager by shifting all active zones to the front and resizing the zone vector
  compressZones(cnt, active, targetSize);
}
void ZoneCluster::readKinematicParameters(const motion::core::kv_pair::KVPairMapWithMutex& kinParam)
{
  // Try to read hidden parameter factors
  KeyValuePairMapWithMutex::getValue(kinParam, ZONE_CLUSTER_VEL_FACTOR, m_velFactor);
  KeyValuePairMapWithMutex::getValue(kinParam, ZONE_CLUSTER_ACC_FACTOR, m_accFactor);
  KeyValuePairMapWithMutex::getValue(kinParam, ZONE_CLUSTER_JRK_FACTOR, m_jrkFactor);
}


void ZoneCluster::findClusters(std::vector<ClusterData>& clusters)
{
  clusters.clear();

  std::size_t i = 0;
  while (m_zoneMgr->getZoneOfCmd(i))
  {
    std::size_t left = findValidZones(i, -1);
    std::size_t right = findValidZones(i, 1);
    if ((left > 0) || (right > 0))
    {
      clusters.push_back({i, left, right});
    }
    ++i;
  }
}

std::size_t ZoneCluster::findValidZones(std::size_t startIdx, int offset)
{
  std::size_t idx = startIdx;
  std::size_t cnt = 0;

  auto base = m_zoneMgr->getZoneOfCmd(startIdx);
  while (true)
  {
    idx += offset;
    const ::motion::core::ipo::Zone* zone = m_zoneMgr->getZoneOfCmd(idx);
    if (!zone || !isZoneValid(*base, *zone))
    {
      return cnt;
    }

    ++cnt;
  }
}

bool ZoneCluster::isZoneValid(const ::motion::core::ipo::Zone& base, const ::motion::core::ipo::Zone& test)
{
  double max;

#define CHECK(WHAT, FACTOR) \
  max = std::max(base.m_effectiveLimits.WHAT, test.m_effectiveLimits.WHAT); \
  if (fabs(base.m_effectiveLimits.WHAT - test.m_effectiveLimits.WHAT) > max * FACTOR) \
  { return false; }

  CHECK(m_velMax, m_velFactor);
  CHECK(m_accMax, m_accFactor);
  CHECK(m_decMax, m_accFactor);
  CHECK(m_jrkAccMax, m_jrkFactor);
  CHECK(m_jrkDecMax, m_jrkFactor);

#undef CHECK

  return true;
}

void ZoneCluster::mergeClusterZones(std::size_t startIdx, std::size_t endIdx)
{
  for (auto i = startIdx + 1; i<= endIdx; ++i)
  {
    auto startZone = m_zoneMgr->getZoneOfCmd(startIdx);
    auto zone = m_zoneMgr->getZoneOfCmd(startIdx + 1);
    mergeZoneEffectiveLimits(zone->m_effectiveLimits, startZone->m_effectiveLimits);
    m_zoneMgr->mergeZones(startZone);     // this deleted the zone at (startIdx + 1) and copy all its values to the startZone (also adapting way correctly)
  }
}

void ZoneCluster::mergeZoneEffectiveLimits(::motion::core::ipo::ZoneEffLimits& dest, const ::motion::core::ipo::ZoneEffLimits& src2) const
{
  dest.m_velMax = std::min(dest.m_velMax, src2.m_velMax);
  dest.m_accMax = std::min(dest.m_accMax, src2.m_accMax);
  dest.m_decMax = std::min(dest.m_decMax, src2.m_decMax);
  dest.m_jrkAccMax = std::min(dest.m_jrkAccMax, src2.m_jrkAccMax);
  dest.m_jrkDecMax = std::min(dest.m_jrkDecMax, src2.m_jrkDecMax);
}

void ZoneCluster::adaptClusters(std::vector<ClusterData>& clusters, std::size_t startIdx, std::size_t endIdx)
{
  for (auto& cluster : clusters)
  {
    if (cluster.m_idx < startIdx)
    {
      cluster.m_right = std::min(cluster.m_right, startIdx - cluster.m_idx - 1);
      continue;
    }

    if (cluster.m_idx > endIdx)
    {
      cluster.m_left = std::min(cluster.m_left, cluster.m_idx - endIdx - 1);
      cluster.m_idx -= endIdx - startIdx;
      continue;
    }

    cluster.m_left = cluster.m_right = 0;
  }

  removeSizeOneClusters(clusters);
}

void ZoneCluster::removeSizeOneClusters(std::vector<ClusterData>& clusters)
{
  for (std::size_t i=0; i<clusters.size(); )
  {
    if ((clusters[i].m_left == 0) && (clusters[i].m_right == 0))
    {
      clusters.erase(clusters.begin() + i);
    }
    else
    {
      ++i;
    }
  }
}

std::size_t ZoneCluster::countZones() const
{
  std::size_t cnt = 0;
  while (m_zoneMgr->getZoneOfCmd(cnt))
  {
    ++cnt;
  }
  return cnt;
}

std::priority_queue<ZoneCluster::MergePair, std::vector<ZoneCluster::MergePair>, std::greater<ZoneCluster::MergePair>>
  ZoneCluster::buildMergePriorityQueue(std::size_t cnt, std::vector<std::size_t>& next, std::vector<std::size_t>& prev) const
{
  next.resize(cnt);
  prev.resize(cnt);
  for (std::size_t i = 0; i < cnt; ++i)
  {
    next[i] = i + 1;   // note that next[cnt-1] will be set to a cnt, but this is ok since we always check, if the value is less than cnt (and do nothing if it is not)
    prev[i] = i - 1;   // note that prev[0] will be set to a very large number, but this is ok since we always check, if the value is less than cnt (and do nothing if it is not)
  }

  std::priority_queue<MergePair, std::vector<MergePair>, std::greater<MergePair>> pq;
  for (std::size_t i = 0; i + 1 < cnt; ++i)
  {
    double diff = getScaledDifference(m_zoneMgr->getZoneOfCmd(i)->m_effectiveLimits,
                                      m_zoneMgr->getZoneOfCmd(i + 1)->m_effectiveLimits);
    pq.push({i, diff});
  }
  return pq;
}

void ZoneCluster::mergeZonePairs(std::size_t cnt, std::size_t mergeCount,
                                  std::vector<std::size_t>& next, std::vector<std::size_t>& prev,
                                  std::vector<bool>& active,
                                  std::priority_queue<MergePair, std::vector<MergePair>, std::greater<MergePair>>& pq)
{
  while (mergeCount > 0 && !pq.empty())
  {
    auto [idx1, diff] = pq.top();
    pq.pop();

    std::size_t idx2 = next[idx1];

    if (!active[idx1] || idx2 >= cnt || !active[idx2])
    {
      continue;
    }

    // Copy minimum limits of both zones into the first one (which is kept active)
    auto& zone1Lim = m_zoneMgr->getZoneOfCmd(idx1)->m_effectiveLimits;
    const auto& zone2Lim = m_zoneMgr->getZoneOfCmd(idx2)->m_effectiveLimits;
    mergeZoneEffectiveLimits(zone1Lim, zone2Lim);
    zone1Lim.m_wayEnd = zone2Lim.m_wayEnd;
    zone1Lim.m_dWay = zone1Lim.m_wayEnd - zone1Lim.m_wayStart;
    active[idx2] = false;

    // Update links
    next[idx1] = next[idx2];
    if (next[idx2] < cnt)
    {
      prev[next[idx2]] = idx1;
    }

    // Add new pairs
    if (next[idx1] < cnt && active[next[idx1]])
    {
      double newDiff = getScaledDifference(zone1Lim, m_zoneMgr->getZoneOfCmd(next[idx1])->m_effectiveLimits);
      pq.push({idx1, newDiff});
    }
    if (prev[idx1] < cnt && active[prev[idx1]])
    {
      double newDiff = getScaledDifference(zone1Lim, m_zoneMgr->getZoneOfCmd(prev[idx1])->m_effectiveLimits);
      pq.push({prev[idx1], newDiff});
    }

    mergeCount--;
  }
}

void ZoneCluster::compressZones(std::size_t cnt, const std::vector<bool>& active, std::size_t targetSize)
{
  std::size_t writeIdx = 0;
  for (std::size_t i = 0; i < cnt; ++i)
  {
    if (active[i])
    {
      if (writeIdx != i)
      {
        auto zoneDest = m_zoneMgr->getZoneOfCmd(writeIdx);
        auto zoneSrc = m_zoneMgr->getZoneOfCmd(i);
        *zoneDest = *zoneSrc;
      }
      ++writeIdx;
    }
  }

  m_zoneMgr->resizeZoneVector(targetSize);
}
