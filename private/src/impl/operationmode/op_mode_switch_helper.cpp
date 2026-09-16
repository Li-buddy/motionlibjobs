/// @file
///
/// This file is part of the motion library and defines a helper for
/// switching the drive operation mode.
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/op_mode_switch_helper.h"

#include "motion/common/debug_trace.h"
#include "motion/core/extension/i_axisprofile_adapter.h"
#include "motion/core/extension/i_obj_axs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_axs_data.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/common/interface/axs_cfg_flat_items.h"
#include "motion/core/extension/i_axs_cfg.h"

#include "motion/jobs/ext_dep_mgr.h"

#include "motion/common/interface/i_capability_mgr.h"
#include "motion/common/interface/i_dia.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include<iostream>
// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::opmode;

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
bool OpModeSwitchHelper::isStandstill(MotionAxsOperationMode opMode, motion::core::data::IAxsData* axsData)
{
  bool standstill = false;
  if (opMode == MotionAxsOperationMode::UNDEFINED ||
      opMode == MotionAxsOperationMode::PENDING ||
      opMode == MotionAxsOperationMode::POSITIONING ||
      opMode == MotionAxsOperationMode::VELOCITY)
  {
    standstill = fabs(axsData->getIpoVel()) < motion::core::ipo::STD_STAND_STILL_VEL;
  }
  return standstill;
}

motion::core::job::JobResult OpModeSwitchHelper::opModeSwitchWithCheck(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                                       std::uint32_t mainDiagnosisCode, const motion::core::dia::CmdSourceInfoInternal& sourceInfo, std::uint32_t timeout)
{
  return opModeSwitchWithCheck(obj, targetMode, ctx, mainDiagnosisCode, sourceInfo, motion::core::cmd::axs::AxsCmdType::AXS_CMD_UNDEF, timeout);
}

motion::core::job::JobResult OpModeSwitchHelper::opModeSwitchWithCheck(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                                       std::uint32_t mainDiagnosisCode, const motion::core::dia::CmdSourceInfoInternal& sourceInfo, motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout)
{
  return opModeSwitchWithCheckImpl(obj, targetMode, ctx, mainDiagnosisCode, sourceInfo, axsCmdType, timeout, __FUNCTION__);
}

motion::core::job::JobResult OpModeSwitchHelper::opModeSwitchWithCheckImpl(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                                            std::uint32_t mainDiagnosisCode, const motion::core::dia::CmdSourceInfoInternal& sourceInfo,
                                                                            motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout,
                                                                            const char* diagnosisFunction)
{
  std::cout << "OpModeSwitchHelper::opModeSwitchWithCheck" << std::endl;
  AxsCapability requiredCapability;
  switch (targetMode)
  {
    case MotionAxsOperationMode::POSITIONING:
        requiredCapability = AxsCapability::POSITION_MODE;
      break;
    case MotionAxsOperationMode::VELOCITY:
        requiredCapability = AxsCapability::VELOCITY_MODE;
      break;
    case MotionAxsOperationMode::TORQUE:
      requiredCapability = AxsCapability::TORQUE_MODE;
      break;
    default:
      // should never happen
      MOTION_CORE_TRACE_ERROR("Switching to OpMode %s not supported", motionAxsOperationModeToString(targetMode));
      return job::JobResult::ERR_NOK;
  }

  auto dia = obj->toIObj()->getDiagnosis();
  const CapabilityError* err = obj->getCapabilityMgr()->readTableElement(requiredCapability);
  if (err)
  {
    dia->setNewDiag(mainDiagnosisCode, err->m_detailDiag, sourceInfo, __FILE__, diagnosisFunction, __LINE__,
                    "Requested opMode: %s; AddInfo: %s", motionAxsOperationModeToString(targetMode), err->m_addInfo.c_str());
    return job::JobResult::ERR_FKT_NOT_SUPPORTED;
  }
  std::cout << "before check op mode" << std::endl;
  if ((obj->getAxisProfileAdapter()->getMotionOperationMode() != targetMode) && !isStandstill(obj->getAxisProfileAdapter()->getMotionOperationMode(), obj->getData()))
  {
    requiredCapability = AxsCapability::FUNC_OPERATION_MODE_CYCLIC;
    err = obj->getCapabilityMgr()->readTableElement(requiredCapability);
    if (err)
    {
      MOTION_CORE_TRACE_ERROR("Switching to OpMode % s not possible.Axis was moving and OpMode is not cyclic available.", motionAxsOperationModeToString(targetMode));
      dia = obj->toIObj()->getDiagnosis();
      dia->setNewDiag(mainDiagnosisCode, err->m_detailDiag, sourceInfo, __FILE__, diagnosisFunction, __LINE__,
                      "Requested opMode: %s; AddInfo: %s", motionAxsOperationModeToString(targetMode), err->m_addInfo.c_str());
      return job::JobResult::ERR_FKT_NOT_SUPPORTED;
    }
  }

  auto res = opModeSwitchImpl(obj, targetMode, ctx, axsCmdType, timeout);
  if (job::jobStatusFailed(res))
  {
    // main diagnosis code have to be set by the command (because its command dependend) when receiving the error result of the job list execution
    switch (res)
    {
      case job::JobResult::ERR_TIMEOUT:     // timeout in opMode switch
        dia->setNewDiag(mainDiagnosisCode, DETAILED_DIAG_SWITCH_OPMODE_TIMEOUT, sourceInfo, __FILE__, diagnosisFunction, __LINE__, "Requested opMode: %s", motionAxsOperationModeToString(targetMode));
        break;

      case job::JobResult::ERR_BUSY:        // an operation mode switch is ongoing, therefor no other switch is possible
        dia->setNewDiag(mainDiagnosisCode, DETAILED_DIAG_SWITCH_OPMODE_SWITCH_ONGOING, sourceInfo, __FILE__, diagnosisFunction, __LINE__, "Requested opMode: %s, Active switch to: %s", motionAxsOperationModeToString(targetMode),
                        motionAxsOperationModeToString(obj->getAxisProfileAdapter()->getLastCmdMotionOperationMode()));
        break;

      default:                              // generic error from the axis profile
        dia->setNewDiag(mainDiagnosisCode, DETAILED_DIAG_SWITCH_OPMODE_FAILED, sourceInfo, __FILE__, diagnosisFunction, __LINE__, "Requested opMode: %s; Result %x", motionAxsOperationModeToString(targetMode), res);
        break;
    }
  }


  return res;
}

motion::core::job::JobResult OpModeSwitchHelper::opModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx, std::uint32_t timeout)
{
  return opModeSwitch(obj, targetMode, ctx, motion::core::cmd::axs::AxsCmdType::AXS_CMD_UNDEF, timeout);

}

motion::core::job::JobResult OpModeSwitchHelper::opModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx, motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout)
{
  return opModeSwitchImpl(obj, targetMode, ctx, axsCmdType, timeout);
}

motion::core::job::JobResult OpModeSwitchHelper::opModeSwitchImpl(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                                  motion::core::cmd::axs::AxsCmdType axsCmdType, std::uint32_t timeout)
{
  auto actualOperationMode = MotionAxsOperationMode::UNDEFINED;
  auto switchProgress = advanceOperationModeSwitch(obj, targetMode, ctx, timeout, actualOperationMode);
  if (switchProgress != job::JobResult::STS_PENDING)
  {
    resetOperationModeSwitch(obj, ctx);
    return switchProgress;
  }

  auto ipoSyncResult = synchronizeIpoDuringOperationModeSwitch(obj, targetMode, actualOperationMode,
                                                               ctx, axsCmdType);
  if (ipoSyncResult == job::JobResult::STS_PENDING)
  {
    ctx.m_switchTriggered = true;
  }
  else
  {
    resetOperationModeSwitch(obj, ctx);
  }
  return ipoSyncResult;
}

motion::core::job::JobResult OpModeSwitchHelper::advanceOperationModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode, Context& ctx,
                                                                             std::uint32_t timeout, MotionAxsOperationMode& actualOperationMode)
{
  if (obj->getData()->getOpModeSwitchOngoing() &&
     (targetMode != obj->getAxisProfileAdapter()->getLastCmdMotionOperationMode()))
  {
    MOTION_CORE_TRACE_ERROR("Switching to OpMode %s not possible. Switch ongoing LastCmdOpMode %s.", motionAxsOperationModeToString(targetMode), motionAxsOperationModeToString(obj->getAxisProfileAdapter()->getLastCmdMotionOperationMode()));
    return job::JobResult::ERR_BUSY;
  }

  actualOperationMode = obj->getAxisProfileAdapter()->getMotionOperationMode();
  // check if even a axisprofile is connected or we already in requested opMode
  if (targetMode == actualOperationMode)
  {
    // -> correct mode -> reset triggervariable
    MOTION_CORE_TRACE_MESSAGE("Switching to OpMode %s --> done.", motionAxsOperationModeToString(targetMode));
    return job::JobResult::STS_OK;
  }

  // check if switch triggered
  if (ctx.m_switchTriggered)
  {
    // no trace here, because this is cyclic called
    ++ctx.m_switchTimeout;
  }
  else
  {
    // start switch operation mode
    MOTION_CORE_TRACE_MESSAGE("Start switching to OpMode %s", motionAxsOperationModeToString(targetMode));
    ctx.m_switchTimeout = 0;
    obj->getData()->setOpModeSwitchOngoing(true);
  }

  // op mode switch has to be triggered each cycle for CoE drives without cyclic op-mode setter.
  auto switchResult = obj->getAxisProfileAdapter()->setAndCheckOperationMode(targetMode);
  if (objectStatusFailed(switchResult))
  {
    MOTION_CORE_TRACE_ERROR("Switching to OpMode %s failed with result: 0x0%x", motionAxsOperationModeToString(targetMode), static_cast<std::uint32_t>(switchResult));
    return job::JobResult::ERR_NOK;
  }

  // check for switch timeout
  if (ctx.m_switchTimeout > timeout)
  {
    MOTION_CORE_TRACE_ERROR("Switching to OpMode %s not possible. Got timeout (%u cycles).", motionAxsOperationModeToString(targetMode), timeout);
    return job::JobResult::ERR_TIMEOUT;
  }

  // in standstill we do not extrapolate because the actual op mode is possibly still unkown (non-cyclic request)
  // the opmode may have changed after setAndCheckOperationMode, so we have to read it again
  actualOperationMode = obj->getAxisProfileAdapter()->getMotionOperationMode();
  return job::JobResult::STS_PENDING;
}

motion::core::job::JobResult OpModeSwitchHelper::synchronizeIpoDuringOperationModeSwitch(IObjAxs* obj, MotionAxsOperationMode targetMode,
                                                                                         MotionAxsOperationMode actualOperationMode,
                                                                                         Context& ctx,
                                                                                         motion::core::cmd::axs::AxsCmdType axsCmdType)
{
  if ( actualOperationMode == MotionAxsOperationMode::UNDEFINED ||
       actualOperationMode == MotionAxsOperationMode::PENDING)
  {
    if (actualOperationMode == MotionAxsOperationMode::UNDEFINED &&
        !(axsCmdType==motion::core::cmd::axs::AxsCmdType::AXS_CMD_POWER && isStandstill(actualOperationMode, obj->getData())))
    {
      MOTION_CORE_TRACE_ERROR("Switching from OpMode %s in %s with vel %f is not supported", motionAxsOperationModeToString(actualOperationMode),
                              motion::core::cmd::axs::axsCmdTypeTostring(axsCmdType),
                              obj->getData()->getIpoVel());

      return job::JobResult::ERR_NOK;
    }
    // set values to ipo
    auto axsData = obj->getData();
    axsData->setIpoPos(axsData->getActualPos());
    axsData->setIpoPosOrig(axsData->getActualPos());
    axsData->setIpoVel(0.0);
    axsData->setIpoAcc(0.0);
    axsData->setIpoTrq(axsData->getActualTrq());
    ctx.m_ipoExtrapolationInitialized = false;
    return job::JobResult::STS_PENDING;
  }

  // Initialize extrapolation on its first usable mode, independently of when the mode switch started.
  auto switchExtrapolateResult = obj->extrapolateOpModeSwitch(!ctx.m_ipoExtrapolationInitialized);
  if (objectStatusFailed(switchExtrapolateResult))
  {
    MOTION_CORE_TRACE_ERROR("Switching to OpMode %s extrapolation failed with result: 0x0%x", motionAxsOperationModeToString(targetMode), static_cast<std::uint32_t>(switchExtrapolateResult));
    return job::JobResult::ERR_NOK;
  }

  if (MotionAxsOperationMode::UNDEFINED == targetMode)
  {
    MOTION_CORE_TRACE_ERROR("Switching to OpMode %s not supported", motionAxsOperationModeToString(targetMode));
    return job::JobResult::ERR_NOK;
  }

  // use the actual value as new ipo values, when switching the OPMODE
  auto axsData = obj->getData();
  bool standstill = isStandstill(actualOperationMode, axsData);
  auto position = axsData->getExtrapolatedOpModeActualPos();
  auto velocity = standstill ? 0.0 : axsData->getExtrapolatedOpModeActualVel();
  auto acceleration = axsData->getExtrapolatedOpModeActualAcc();
  auto torque = axsData->getActualTrq();
  MOTION_CORE_TRACE_MESSAGE("use actual values pos %0.4f, vel %0.4f, acc %0.4f, trq %0.4f as new ipo position (old ipo values: pos %0.4f, vel %0.4f, acc %0.4f, trq %0.4f)", position, velocity, acceleration, torque, axsData->getIpoPos(), axsData->getIpoVel(), axsData->getIpoAcc(), axsData->getIpoTrq());

  // set values to ipo
  axsData->setIpoPos(position);
  axsData->setIpoPosOrig(position);
  axsData->setIpoVel(velocity);
  axsData->setIpoAcc(acceleration);
  axsData->setIpoTrq(torque);

  ctx.m_ipoExtrapolationInitialized = true;

  return job::JobResult::STS_PENDING;
}

void OpModeSwitchHelper::resetOperationModeSwitch(IObjAxs* obj, Context& ctx)
{
  ctx.m_switchTriggered = false;
  ctx.m_ipoExtrapolationInitialized = false;
  obj->getData()->setOpModeSwitchOngoing(false);
}

std::uint32_t OpModeSwitchHelper::getDefaultSwitchTimeoutInCycles(double cycleTimeInS)
{
  auto sysCfg = motion::jobs::ExtDepMgr::getInstance()->getSysCfg();
  auto opModeSwitchTimeoutInS = sysCfg ? sysCfg->getItem<double>(cfg::SysCfgFlatItemsEnum::DRIVE_OP_MODE_SWITCH_TIMEOUT_S) : 0.0;
  return opModeSwitchTimeoutInS > 0.0 ? static_cast<std::uint32_t>(opModeSwitchTimeoutInS / cycleTimeInS + 1.0) : SWITCH_TIMEOUT;
}

std::uint32_t OpModeSwitchHelper::getDefaultSwitchTimeoutInCycles(const IObjPtr* iObjPtr)
{
  return iObjPtr && iObjPtr->get() ? getDefaultSwitchTimeoutInCycles(iObjPtr->get()->getCycleTime()) : SWITCH_TIMEOUT;
}
