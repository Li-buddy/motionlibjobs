// ---------------------------------------------------------------------------
//
//! @file       prepare_zones.cpp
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
//! This file is part of the motion library and implements the part of the job object for
//! continuous motion over multiple commands, that prepares zones for the break ramps.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/extension/i_kin_data.h"
#include "motion/math/common/collision_avoidance.h"
#include "motion/common/debug_trace.h"
#include "motion/common/interface/kin_cfg_flat_items.h"
#include "motion/common/interface/i_dia.h"
#include "motion/base/interface/unit_helper.h"

#include "prepare_zones.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

const std::size_t NUMBER_OF_CMDS_FOR_OTHER_LOOKAHEADS = 5;            ///< estimated number of other look ahead calls (e.g. Polytrans, ContMotion, ...), that have to be taken into account, when we do a look ahead call
const double PREPARE_BUFFER_USAGE_DIAGNOSIS_THRESHOLD = 0.8;          ///< threshold for sending a diagnosis, when the preparation buffer is used up to this value (80%)

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobResult PrepareZones::addJobsToPrepare(IJobList* jobList)
{
  return jobList->addJob([self = this]() { return self->zonePrepareJob(); }, "PrepareZones::zonePrepareJob()", SectionNameList::g_prepCmdTransition.getID());
}

JobResult PrepareZones::registerInputs(IJobDataHandler* handler)
{
  JobResult jobRes = cmd::DynamicLimits::registerRead(handler, &SectionNameList::g_prepCmdTransition, SectionMatchMode::MATCH_SECTION_BEFORE, "motion::core::job::PrepareZones::zonePrepareJob()", m_dynLim);
  if (jobStatusFailed(jobRes) ||
      !getInput<IObjPtr, IObj*>(handler, &SectionNameList::g_objData, jobRes, m_obj) ||
      !getInput<ICmdPtr, cmd::ICmd*>(handler, &SectionNameList::g_cmdData, jobRes, m_myCmd) ||
      !getInput<IZoneMgr, ipo::IZoneManager*>(handler, &SectionNameList::g_cmdData, jobRes, m_zoneMgr, true))
  {
    return jobRes;
  }

  m_lookAhead = m_obj->getLookAhead();
  m_newestPreparedCmd = m_myCmd;      // initial start from the own command
  m_jdh.reserve(NUMBER_OF_LOOKAHEAD_STEPS);
  m_sumLookahead = 0;
  m_prepareBufferSize = m_obj->toIObjKin()->getKinCfg()->getFlatItems()->getItem<std::uint64_t>(cfg::KinCfgFlatItemsEnum::MAX_CMDS_IN_BUFFER);
  return JobResult::STS_OK;
}

JobResult PrepareZones::zonePrepareJob()
{
  if (!m_lookAhead || !m_zoneMgr)
  {
    // there seems to be no objects to work on
    // this is okay, because this may be a command, that does not contains the ipo IVAJ
    return JobResult::STS_OK;
  }
  // reinit, because the look ahead is located in the motion object and may be used by other commands
  m_lookAhead->init(m_myCmd);

  // require more commands for checking, if the break ramp can be covered
  MOTION_CORE_TRACE_MESSAGE("Cmd %" PRIu64 ": PrepZones: try LookAhead for %u %s commands (sum then %u, string from cmd %" PRIu64 ")",
                            m_myCmd->getFrame()->getId(), m_lhSteps, m_sumLookahead == 0 ? "new" : "additional", m_sumLookahead + m_lhSteps, m_newestPreparedCmd->getFrame()->getId());
  auto res = m_lookAhead->requireAndGetData(m_jdh, m_lhSteps, m_newestPreparedCmd);  // start behind the m_newestPreparedCmd (which is the own command in the first call) and get m_lhSteps commands
  if (jobStatusIsLookAheadFailed(res))
  {
    // there were not enough commands in the buffer, we reached the last command OR
    // there is a WAIT_PREPARE command --> we continue with the commands we have
    // and return here directly. Otherwise we would "wait" in the breakRamp logic (bug716494)
    return JobResult::STS_OK;
  }
  if (jobStatusFailed(res))
  {
    // some other error code
    MOTION_CORE_TRACE_ERROR("Error %x from LookAhead", static_cast<std::uint32_t>(res));
    return res;
  }

  if (m_jdh.empty())
  {
    // no command was ready, look ahead required (when res==STS_LOOKAHEAD_REQUIRED) or job finished (when res==STS_OK) or not commands in buffer and streaming on (when res==STS_MORE_CMDS_REQUIRED)
    return res;
  }

  if (!m_breakRamp.m_init && !m_breakRamp.init(m_zoneMgr, m_dynLim->get(), m_myCmd->getFrame()->getId()))
  {
    // initialization of the break ramp structure failed, because there is no Zone in the following command,
    // which means, that we can't do a continuous motion and are finished here
    return JobResult::STS_OK;
  }

  // update to the newest prepared command
  m_newestPreparedCmd = m_lookAhead->getNewestCmd();
  auto breakRampRes = breakRampCheckSomeCmds(m_jdh, res);
  return breakRampRes;  // return in good case either LookAheadRequired, OK or MoreCmdsRequired
}

JobResult PrepareZones::breakRampCheckSomeCmds(const std::vector<IJobDataHandler*>& allJDH, JobResult lhResult)
{
  m_sumLookahead += m_jdh.size();
  for (const auto& jdh : allJDH)
  {
    // try to get the pointer to the zone manager from this JDH (which represents a command)
    JobResult jobRes;
    ipo::IZoneManager* zoneMgr {};
    if (!getInput<IZoneMgr, ipo::IZoneManager*>(jdh, &SectionNameList::g_cmdData, jobRes, zoneMgr, true))
    {
      MOTION_CORE_TRACE_ERROR("Error %x from getInput", static_cast<std::uint32_t>(jobRes));
      return jobRes;
    }
    if (!zoneMgr)
    {
      // there is no zone manager in this command --> we can abort and finish here
      return JobResult::STS_OK;
    }

    if (breakRampCheckSingleCmd(zoneMgr))
    {
      // reached velocity 0 --> we are done
      return JobResult::STS_OK;
    }
  }

  if (!m_obj->toIObjKin()->getData()->getCmdBufferWarningSent() && !allJDH.empty() && (m_sumLookahead + NUMBER_OF_CMDS_FOR_OTHER_LOOKAHEADS >= m_prepareBufferSize * PREPARE_BUFFER_USAGE_DIAGNOSIS_THRESHOLD))
  {
    // we used already 80% of the preparation buffer, send a warning diagnosis
    auto dia = m_obj->getDiagnosis();
    double coveredPathLen = m_breakRamp.m_coveredWay;
    double requiredPathLen = m_breakRamp.m_totalWay;
    const char* unitStr = "";
    (void)UnitHelper::convertFromSI(UnitValueType::POSITION, m_obj->toIObjKin()->getKinCfg()->getUnitCfg()->getCfg(), unitStr, coveredPathLen, requiredPathLen);
    dia->setNewDiag(MAIN_DIAG_MOTION_CORE_PREP_BUFFER_WARN, DETAILED_DIAG_CONT_MOTION_REQ_PREP_CMDS, m_myCmd->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                    "Cmds acquired: %u; Buffer size: %u; Covered path length %g %s, Required path length %g %s",
                    m_sumLookahead, m_prepareBufferSize, coveredPathLen, unitStr, requiredPathLen, unitStr);
    dia->sendDiagnosis(__FILE__, __FUNCTION__, __LINE__);
    m_obj->toIObjKin()->getData()->setCmdBufferWarningSent(true);
  }

  // we require more look ahead for the break ramp
  return lhResult == JobResult::STS_OK ? JobResult::STS_LOOKAHEAD_REQUIRED : lhResult;
}

bool PrepareZones::breakRampCheckSingleCmd(ipo::IZoneManager* zoneMgr)
{
  for (std::size_t idx=0; auto zone = zoneMgr->getZoneOfCmd(idx); ++idx)
  {
    const auto& limits = zone->m_effectiveLimits;

    // do we have lower limits in the zone?
    bool lowerLimits {false};
    if (limits.m_decMax < m_breakRamp.m_decLim - STD_EPS)
    {
      m_breakRamp.m_decLim = limits.m_decMax;
      lowerLimits = true;
    }
    if ((limits.m_jrkDecMax != 0.0) &&
        ((m_breakRamp.m_jrkLim == 0.0) || (limits.m_jrkDecMax < m_breakRamp.m_jrkLim - STD_EPS)))
    {
      m_breakRamp.m_jrkLim = limits.m_jrkDecMax;
      lowerLimits = true;
    }

    if (lowerLimits)
    {
      // we have to recalculate the total way
      m_breakRamp.updateTotalWay();
    }

    // increase the covered way with the way of the current zone
    m_breakRamp.m_coveredWay += limits.m_dWay;

    // ...and check, if we have enough way accumulated to finish the break ramp
    if (m_breakRamp.m_coveredWay >= m_breakRamp.m_totalWay - STD_EPS)
    {
      // finished --> abort work
      return true;
    }
  }
  return false;
}

bool PrepareZones::BreakRampData::init(ipo::IZoneManager* zoneMgr, const cmd::DynamicLimitsT& cmdDynLim, std::uint64_t cmdID)
{
  // the break ramp (phase end condition) will start at the end of the own command; we can directly access the zones of the m_zoneMgr
  auto lastZoneOfCmd = zoneMgr->getLastZoneOfCmd();
  auto firstZoneOfNextCmd = zoneMgr->getNextZone(lastZoneOfCmd);
  if (!firstZoneOfNextCmd)
  {
    // there is no Zone in the following command, which means, that we can't do a continuous motion
    return false;
  }
  m_velStart = std::min(lastZoneOfCmd->m_effectiveLimits.m_velMax, firstZoneOfNextCmd->m_effectiveLimits.m_velMax);
  m_accStart = std::min(lastZoneOfCmd->m_effectiveLimits.m_accMax, firstZoneOfNextCmd->m_effectiveLimits.m_accMax);

  // initialize the dynamic limits with the commanded limits
  m_decLim = cmdDynLim.m_dec;
  m_jrkLim = cmdDynLim.m_jrkDec;

  // calculate the total way
  updateTotalWay();

  // struct is initialized now
  m_init = true;

  MOTION_CORE_TRACE_MESSAGE("Cmd %" PRIu64 ": PrepZones: required initial brake ramp length %g m", cmdID, m_totalWay);
  return true;
}

void PrepareZones::BreakRampData::updateTotalWay()
{
  m_totalWay = CollisionAvoidance::getBrakingDistance(m_velStart, 0.0, m_decLim, m_jrkLim) * 1.1;     // calculate brake ramp way (starting with commanded velocity and acceleration 0.0) with 10% safety margin
}

