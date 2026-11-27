// ---------------------------------------------------------------------------
//
//! @file       zone_manager.cpp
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
//! This file is part of the motion library and implements the zone manager for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cassert>

#include "zone_manager.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/job_section_defs.h"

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

void ZoneManager::clearZoneVector()
{
  m_zoneVector.clear();
}

motion::core::ipo::Zone* ZoneManager::getFirstZoneOfCmd()
{
  if (m_zoneVector.empty())
  {
    return nullptr;
  }
  return &m_zoneVector.front();
}

motion::core::ipo::Zone* ZoneManager::getLastZoneOfCmd()
{
  if (m_zoneVector.empty())
  {
    return nullptr;
  }
  return &m_zoneVector.back();
}

motion::core::ipo::Zone* ZoneManager::getNextZone(const motion::core::ipo::Zone* actZone)
{
  if (!actZone)
  {
    return nullptr;
  }

  // when given zone is not of this zone manager, then forward the request to the zone manager, that owns the given zone
  if (actZone->m_zoneID.m_mgrPtr && (actZone->m_zoneID.m_mgrPtr != this))
  {
    return actZone->m_zoneID.m_mgrPtr->getNextZone(actZone);
  }

  // the zone index must always be a valid position inside our vector, otherwise the zone id is corrupted
  assert(actZone->m_zoneID.m_index < m_zoneVector.size());

  // when given zone is not the last zone of this zone manager, then return the next zone in the vector
  if (actZone->m_zoneID.m_index + 1U < m_zoneVector.size())
  {
    return &m_zoneVector[actZone->m_zoneID.m_index + 1U];
  }

  if (!m_myCmd)
  {
    // there is no command available --> return nullptr
    return nullptr;
  }

  // the current zone is the last zone of this zone manager, so get the next/newer cmd over frame mechanism (This is not a look ahead)
  auto* cmdFrame = m_myCmd;
  while ((cmdFrame = cmdFrame->getNewer()) != nullptr)
  {
    cmd::ICmd* pCmd = cmdFrame->getCommand();
    if (!pCmd)
    {
      // the frame carries no command --> This should never happen, we cannot look any further ahead
      return nullptr;
    }
    cmd::kin::IKinCmd* kinCmd = pCmd->toIKinCmd();
    if (!kinCmd)
    {
      // not a kinematic command --> This should never happen, we cannot look any further ahead
      return nullptr;
    }
    if (!kinCmd->getCmdFlag(cmd::kin::CmdFlag::MOVEMENT_CMD))
    {
      // the next command is no movement command --> we are not allowed to look further ahead
      return nullptr;
    }
    if (kinCmd->getCmdFlag(cmd::kin::CmdFlag::SUSPENDED) || kinCmd->getCmdFlag(cmd::kin::CmdFlag::ZERO_WAY))
    {
      // the next command is suspended or has zero way --> it does not interrupt the motion, look further ahead
      continue;
    }

    // We found a movement command, that is not suspended --> get the first zone of its zone manager
    const motion::core::IZoneMgr* zoneMgrPtr {};

    if (jobStatusFailed(motion::core::IZoneMgr::readWhenAvailable(pCmd->getJobDataHandler(), &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, zoneMgrPtr)) || !zoneMgrPtr || !zoneMgrPtr->get())
    {
      // this should never happen, because the command is a movement command with the ipo IVAJ
      return nullptr;
    }
    return zoneMgrPtr->get()->getFirstZoneOfCmd();
  }

  // there is no newer command in the preparation buffer --> no look ahead possible (this is a regular case)
  return nullptr;
}

motion::core::ipo::Zone* ZoneManager::getPrevZone(const motion::core::ipo::Zone* actZone)
{
  if (!actZone)
  {
    return nullptr;
  }

  // when given zone is not of this zone manager, then forward the request to the zone manager, that owns the given zone
  if (actZone->m_zoneID.m_mgrPtr && (actZone->m_zoneID.m_mgrPtr != this))
  {
    return actZone->m_zoneID.m_mgrPtr->getPrevZone(actZone);
  }

  // when given zone is the first zone of this zone manager, then we have to do a look back
  if (actZone->m_zoneID.m_index == 0)
  {
    if (!m_myCmd)
    {
      // there is no command available --> return nullptr
      return nullptr;
    }

    // get the previous (older) command
    // Note: in the command is the newest command FIRST and with getOlder() you iterate towards the oldest command LAST
    // copy the CmdFrame of the next older command into a local variable;
    // when we look too far, we might get a collision with the execution, which removes the oldest command from the preparation buffer;
    // we prevent nullptr access, when we check and only work with the local copy
    auto olderCmdFrame = m_myCmd->getOlder();
    while (olderCmdFrame)
    {
      cmd::ICmd* pCmd = olderCmdFrame->getCommand();
      if (!pCmd || (olderCmdFrame->getCmdState() >= cmd::CmdState::CMD_STATE_ACTIVE))
      {
        // there is no command available or we already look at the command in the execution --> return nullptr
        return nullptr;
      }
      const cmd::kin::IKinCmd* kinCmd = pCmd->toIKinCmd();
      if (!kinCmd)
      {
        // not a kinematic command --> This should never happen, we cannot look any further back
        return nullptr;
      }
      if (!kinCmd->getCmdFlag(cmd::kin::CmdFlag::MOVEMENT_CMD))
      {
        // the previous command is no movement command --> we are not allowed to look further back
        return nullptr;
      }
      if (kinCmd->getCmdFlag(cmd::kin::CmdFlag::SUSPENDED) || kinCmd->getCmdFlag(cmd::kin::CmdFlag::ZERO_WAY))
      {
        // the previous command is suspended or has zero way --> it does not interrupt the motion, look further back
        olderCmdFrame = olderCmdFrame->getOlder();
        continue;
      }

      const motion::core::IZoneMgr* zoneMgrPtr {};

      // try to get a pointer to the zone manager of the previous command
      const auto readResult = motion::core::IZoneMgr::readWhenAvailable(pCmd->getJobDataHandler(), &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, zoneMgrPtr);
      if (jobStatusFailed(readResult) || !zoneMgrPtr || !zoneMgrPtr->get())
      {
        // there is no pointer to the zone manager of the previous command --> not a command with the ipo IVAJ
        return nullptr;
      }

      // we got it --> now return its last zone
      return zoneMgrPtr->get()->getLastZoneOfCmd();
    }

    // there is no (further) older command available --> return nullptr
    return nullptr;
  }

  // the zone index must always be a valid position inside our vector, otherwise the zone id is corrupted
  assert(actZone->m_zoneID.m_index < m_zoneVector.size());

  return &m_zoneVector[actZone->m_zoneID.m_index - 1U];
}

motion::core::ipo::Zone* ZoneManager::splitZone(double way, const motion::core::ipo::Zone* actZone)
{
  if (!actZone)
  {
    return nullptr;
  }

  if (actZone->m_zoneID.m_mgrPtr && (actZone->m_zoneID.m_mgrPtr != this))
  {
    return actZone->m_zoneID.m_mgrPtr->splitZone(way, actZone);
  }

  auto idx = actZone->m_zoneID.m_index;
  if ((idx >= m_zoneVector.size()) || (way <= m_zoneVector[idx].m_effectiveLimits.m_wayStart) || (way >= m_zoneVector[idx].m_effectiveLimits.m_wayEnd))
  {
    return nullptr;   // error
  }

  m_zoneVector.insert(m_zoneVector.begin() + idx + 1, m_zoneVector[idx]);   // copy the whole zone with all its data and insert it in the vector
  double wayEndOld = m_zoneVector[idx].m_effectiveLimits.m_wayEnd;
  m_zoneVector[idx].m_effectiveLimits.m_wayEnd = way;
  m_zoneVector[idx].m_effectiveLimits.m_dWay = m_zoneVector[idx].m_effectiveLimits.m_wayEnd - m_zoneVector[idx].m_effectiveLimits.m_wayStart;
  m_zoneVector[idx + 1].m_effectiveLimits.m_wayStart = way;
  m_zoneVector[idx + 1].m_effectiveLimits.m_wayEnd = wayEndOld;
  m_zoneVector[idx + 1].m_effectiveLimits.m_dWay = m_zoneVector[idx + 1].m_effectiveLimits.m_wayEnd - m_zoneVector[idx + 1].m_effectiveLimits.m_wayStart;
  m_zoneVector[idx].m_phaseEndCond = {}; // all data of the phase end cond is invalid for the first of the two zones

  for (std::size_t i = idx + 1; i < m_zoneVector.size(); ++i)
  {
    m_zoneVector[i].m_zoneID.m_index = i;
  }

  return &m_zoneVector[idx];
}

motion::core::ipo::Zone* ZoneManager::mergeZones(const motion::core::ipo::Zone* firstZone)
{
  if (!firstZone)
  {
    return nullptr;
  }

  if (firstZone->m_zoneID.m_mgrPtr && (firstZone->m_zoneID.m_mgrPtr != this))
  {
    return firstZone->m_zoneID.m_mgrPtr->mergeZones(firstZone);
  }

  auto idx = firstZone->m_zoneID.m_index;
  if (idx + 1 >= m_zoneVector.size())
  {
    return nullptr;   // error
  }
  double wayStart = m_zoneVector[idx].m_effectiveLimits.m_wayStart;
  m_zoneVector[idx] = m_zoneVector[idx + 1];
  m_zoneVector[idx].m_effectiveLimits.m_wayStart = wayStart;
  m_zoneVector[idx].m_effectiveLimits.m_dWay = m_zoneVector[idx].m_effectiveLimits.m_wayEnd - wayStart;
  m_zoneVector.erase(m_zoneVector.begin() + idx + 1);
  for (std::size_t i = idx; i < m_zoneVector.size(); ++i)
  {
    m_zoneVector[i].m_zoneID.m_index = i;
  }

  return &m_zoneVector[idx];
}

void ZoneManager::resizeZoneVector(std::size_t newsize)
{
  if (newsize == m_zoneVector.size())
  {
    return;
  }

  m_zoneVector.resize(newsize);
  for (std::size_t i = 0; i < m_zoneVector.size(); ++i)
  {
    m_zoneVector[i].m_zoneID.m_index = i;
    m_zoneVector[i].m_zoneID.m_mgrPtr = this;
  }
}

motion::core::ipo::Zone* ZoneManager::getZoneOfCmd(std::size_t idx)
{
  return (idx < m_zoneVector.size()) ? &m_zoneVector[idx] : nullptr;
}

void ZoneManager::init(motion::core::cmd::ICmdFrame* cmdPtr, const ::motion::core::ipo::Zone& zone)
{
  m_myCmd = cmdPtr;
  clearZoneVector();
  m_zoneVector.push_back(zone);
  m_zoneVector.back().m_zoneID.m_index = m_zoneVector.size() - 1U;
  m_zoneVector.back().m_zoneID.m_mgrPtr = this;
}

motion::core::cmd::ICmdFrame* ZoneManager::getCmdFrame() const
{
  return m_myCmd;
}

std::uint64_t ZoneManager::getCmdId() const
{
  return m_myCmd ? m_myCmd->getId() : 0;
}
