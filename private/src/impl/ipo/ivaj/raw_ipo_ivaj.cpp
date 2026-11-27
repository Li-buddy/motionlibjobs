// ---------------------------------------------------------------------------
//
//! @file       raw_ipo_ivaj.cpp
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
//! This file is part of the motion library and implements the the raw ipo for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "raw_ipo_ivaj.h"
#include "motion/common/debug_trace.h"
#include "motion/base/utility/dynamic_limits_helper.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

void RawIpoIVAJ::init(::motion::core::ipo::IZoneManager* zoneMgr, const GeoFunct& geoFunct, const ::motion::core::cmd::KinAxsCfgT& axisConfig, const ::motion::core::cmd::KinAxsCfgT& axisConfigLim,
                      const cmd::DynamicLimitsT* axisDynFact, ::motion::core::ipo::ZoneLimits& pathLimits, double accRadialLim, bool suppressRawIpoACS,
                      double targetDist, double cycleTime, dia::IDia* diagnosis, double velStartMax, double velEndMax,
                      const motion::core::kv_pair::KVPairMapWithMutex* kinParam, IGeometryRead* geoRead)
{
  m_zoneMgr = zoneMgr;
  m_pathLimits = pathLimits;    // make a copy
  if ((m_pathLimits.m_accMax != 0.0) && (m_pathLimits.m_decMax != 0.0))
  {
    motion::core::DynamicLimitsHelper::getMeaningfulLimits(m_pathLimits.m_jrkAccMax, m_pathLimits.m_jrkDecMax, m_pathLimits.m_accMax, m_pathLimits.m_decMax, m_pathLimits.m_velMax, cycleTime, 1E10);
    m_pathLimits.m_jrkAccMax = std::min(::motion::core::ipo::STD_MAX_JERK_VAL, m_pathLimits.m_jrkAccMax);
    m_pathLimits.m_jrkDecMax = std::min(::motion::core::ipo::STD_MAX_JERK_VAL, m_pathLimits.m_jrkDecMax);
    m_pathLimits.m_accMax = std::min(::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, m_pathLimits.m_accMax);
    m_pathLimits.m_decMax = std::min(::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, m_pathLimits.m_decMax);
  }
  m_cmdTransLimitVel = velEndMax;
  (void)m_trajHelper.init(targetDist, velStartMax, velEndMax, m_pathLimits.m_velMax, m_pathLimits.m_accMax, m_pathLimits.m_decMax);

  m_pathConstrains->init(geoFunct, axisConfigLim, axisDynFact, m_pathLimits, accRadialLim, suppressRawIpoACS, &m_trajHelper, geoRead, motion::core::MAIN_DIAG_MOTION_CORE_F2_CMDKIN_RAW_IPO, diagnosis);
  m_zoneRefinement->init(axisConfigLim, suppressRawIpoACS);
  m_zoneRefinement->initRadialAcc(geoRead ? accRadialLim : 0.0, m_pathLimits.m_velMax);
  m_axisConfig = &axisConfig;
  m_axisConfigLim = &axisConfigLim;
  m_cycleTime = cycleTime;
  m_kinParam = kinParam;
}

bool RawIpoIVAJ::createZones()
{
  if (!prepareInitialZone(m_trajHelper.getTotalWay()) || !refineZones())
  {
    return false;
  }
  m_zoneCluster.mergeZones(m_zoneMgr, m_kinParam);
  m_zoneMgr->getLastZoneOfCmd()->m_phaseEndCond.m_addData.m_cmdTransitionVelMax = m_cmdTransLimitVel;

  if (m_axisConfigLim != m_axisConfig)
  {// Pointers are different, that means it exists limited axis limits
    calculateAdditionalLimits(m_axisConfig);
  }

  std::uint32_t zoneCnt {};
  motion::core::ipo::Zone* zone = m_zoneMgr->getFirstZoneOfCmd();
  while (zone != nullptr)
  {
    motion::core::DynamicLimitsHelper::getMeaningfulLimits(zone->m_effectiveLimits.m_jrkAccMax, zone->m_effectiveLimits.m_jrkDecMax, zone->m_effectiveLimits.m_accMax, zone->m_effectiveLimits.m_decMax, zone->m_effectiveLimits.m_velMax, m_cycleTime);
    motion::core::DynamicLimitsHelper::getMeaningfulLimits(zone->m_effectiveLimits.m_jrkAccMax, zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsCfg, zone->m_effectiveLimits.m_accMax, zone->m_effectiveLimits.m_addLimits.m_decMaxAxsCfg, zone->m_effectiveLimits.m_velMax, m_cycleTime);
    if (m_axisConfigLim != m_axisConfig)
    {
      motion::core::DynamicLimitsHelper::getMeaningfulLimits(zone->m_effectiveLimits.m_jrkAccMax, zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsLim, zone->m_effectiveLimits.m_accMax, zone->m_effectiveLimits.m_addLimits.m_decMaxAxsLim, zone->m_effectiveLimits.m_velMax, m_cycleTime);
    }
    else
    {
      zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsLim = zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsCfg;
      zone->m_effectiveLimits.m_addLimits.m_decMaxAxsLim = zone->m_effectiveLimits.m_addLimits.m_decMaxAxsCfg;
    }
    zone = m_zoneMgr->getNextZone(zone);
    ++zoneCnt;
  }
  MOTION_CORE_TRACE_MESSAGE("RawIpoIVAJ created %u zones", zoneCnt);

  return true;
}

void RawIpoIVAJ::calculateAdditionalLimits(const ::motion::core::cmd::KinAxsCfgT* axsConfig)
{
  m_pathConstrains->setAxisConfig(*axsConfig);
  motion::core::ipo::Zone* zone = m_zoneMgr->getFirstZoneOfCmd();
  while (zone != nullptr)
  {
    ZoneData toDoZone;
    toDoZone.m_zoneIdx = 0;     // cppcheck-suppress unreadVariable ; False positive: variable is used in "m_zoneMgr->getNextZone(zone)"

    m_pathConstrains->calculate(zone->m_effectiveLimits.m_wayStart, toDoZone.m_start);
    m_pathConstrains->calculate(zone->m_effectiveLimits.m_wayEnd, toDoZone.m_end);
    zone->m_effectiveLimits.m_addLimits.m_decMaxAxsCfg = std::min(::motion::core::ipo::STD_MAX_PATH_ACCELERATION_VAL, std::min(toDoZone.m_start.m_pathConstrains.m_addLimits.m_decMaxAxsCfg, toDoZone.m_end.m_pathConstrains.m_addLimits.m_decMaxAxsCfg));
    zone->m_effectiveLimits.m_addLimits.m_jrkDecMaxAxsCfg = std::min(::motion::core::ipo::STD_MAX_JERK_VAL, std::min(toDoZone.m_start.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg, toDoZone.m_end.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg));
    zone = m_zoneMgr->getNextZone(zone);
  }
}

void RawIpoIVAJ::setSubClasses(IPathConstrains* pathConstrains, IZoneRefinement* zoneRefinement)
{
  m_pathConstrains = pathConstrains;
  m_zoneRefinement = zoneRefinement;
}

bool RawIpoIVAJ::prepareInitialZone(double totalWay)
{
  // clear any old stuff
  m_zoneData.clear();

  // add this zone to the to-do-list
  ZoneData toDoZone;
  toDoZone.m_zoneIdx = 0;
  if (!m_pathConstrains->calculate(0.0, toDoZone.m_start) ||
      !m_pathConstrains->calculate(totalWay, toDoZone.m_end))
  {
    MOTION_CORE_TRACE_ERROR("RawIpoIVAJ: No initial path constraints could be calculated for the current command [0.0 m, %0.5f m]!", totalWay);
    return false;
  }

  m_zoneData.push_front(toDoZone);
  return true;
}

bool RawIpoIVAJ::refineZones()
{
  while (!m_zoneData.empty())
  {
    auto& zoneData = m_zoneData.front();
    auto zonePtr = m_zoneMgr->getZoneOfCmd(zoneData.m_zoneIdx);
    double waySplit {};
    auto res = m_zoneRefinement->findWaySplit(zonePtr->m_effectiveLimits.m_wayStart, zonePtr->m_effectiveLimits.m_wayEnd, zoneData, waySplit);
    switch (res)
    {
      case FindWaySplitResult::ERR_ERROR:
        MOTION_CORE_TRACE_ERROR("RawIpoIVAJ: An unexpected error occurred while determining the split point at zone [%0.5f m, %0.5f m].",
                                zonePtr->m_effectiveLimits.m_wayStart, zonePtr->m_effectiveLimits.m_wayEnd);
        return false;
      case FindWaySplitResult::NO_SPLIT_REQUIRED:
        setZoneEffectiveLimits(zoneData, zonePtr->m_effectiveLimits);
        m_zoneData.pop_front();             // remove zone from the to-do-list
        break;
      case FindWaySplitResult::SPLIT_REQUIRED:
        if (!splitZone(zonePtr, zoneData, waySplit))
        {
          // when the split was done, then the zonePtr became invalid --> we have to get it new
          zonePtr = m_zoneMgr->getZoneOfCmd(m_zoneData.front().m_zoneIdx);
          MOTION_CORE_TRACE_ERROR("RawIpoIVAJ: A zone [%0.5f m, %0.5f m] of the command could not be splited as expected at %0.5f m.",
                                  zonePtr->m_effectiveLimits.m_wayStart, zonePtr->m_effectiveLimits.m_wayEnd, waySplit);
          return false;
        }
        break;
    }
  }

  return true;
}

void RawIpoIVAJ::setZoneEffectiveLimits(const ZoneData& zone, ::motion::core::ipo::ZoneEffLimits& dest)
{
  dest.m_velMax = std::min(zone.m_start.m_pathConstrains.m_velMax, zone.m_end.m_pathConstrains.m_velMax);
  dest.m_accMax = std::min(zone.m_start.m_pathConstrains.m_accMax, zone.m_end.m_pathConstrains.m_accMax);
  dest.m_decMax = std::min(zone.m_start.m_pathConstrains.m_decMax, zone.m_end.m_pathConstrains.m_decMax);
  dest.m_jrkAccMax = std::min(zone.m_start.m_pathConstrains.m_jrkAccMax, zone.m_end.m_pathConstrains.m_jrkAccMax);
  dest.m_jrkDecMax = std::min(zone.m_start.m_pathConstrains.m_jrkDecMax, zone.m_end.m_pathConstrains.m_jrkDecMax);
  dest.m_addLimits.m_decMaxAxsLim = std::min(zone.m_start.m_pathConstrains.m_addLimits.m_decMaxAxsCfg, zone.m_end.m_pathConstrains.m_addLimits.m_decMaxAxsCfg);
  dest.m_addLimits.m_jrkDecMaxAxsLim = std::min(zone.m_start.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg, zone.m_end.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg);
  dest.m_addLimits.m_decMaxAxsCfg = std::min(zone.m_start.m_pathConstrains.m_addLimits.m_decMaxAxsCfg, zone.m_end.m_pathConstrains.m_addLimits.m_decMaxAxsCfg);
  dest.m_addLimits.m_jrkDecMaxAxsCfg = std::min(zone.m_start.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg, zone.m_end.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg);
}


bool RawIpoIVAJ::splitZone(::motion::core::ipo::Zone* zonePtr, ZoneData& zoneData, double waySplit)
{
  // split the zone in the zone manager
  auto splitZoneFirst = m_zoneMgr->splitZone(waySplit, zonePtr);
  if (!splitZoneFirst)
  {
    MOTION_CORE_TRACE_ERROR("RawIpoIVAJ: The zone manager of the command could not split a zone [%0.5f m, %0.5f m] at %0.5f m.",
                            zonePtr->m_effectiveLimits.m_wayStart, zonePtr->m_effectiveLimits.m_wayEnd, waySplit);
    return false;
  }

  // make a copy and calculate its end data
  ZoneData newFirstZone = zoneData;
  if (!m_pathConstrains->calculate(waySplit, newFirstZone.m_end))
  {
    MOTION_CORE_TRACE_ERROR("RawIpoIVAJ: No path constraints could be calculated for zone [%0.5f m, %0.5f m] at the split point %0.5f m.",
                            splitZoneFirst->m_effectiveLimits.m_wayStart, splitZoneFirst->m_effectiveLimits.m_wayEnd, waySplit);
    return false;
  }

  // copy the now calculated values as start values to the exising entry in the to-to-list
  zoneData.m_start = newFirstZone.m_end;

  // increase zone index of all zone data in the to-do-list
  for (auto& data : m_zoneData)
  {
    ++data.m_zoneIdx;
  }

  // finally add the new zone at front of the to-do-list
  m_zoneData.push_front(newFirstZone);

  return true;
}
