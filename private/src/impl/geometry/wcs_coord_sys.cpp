/// @file
///
/// This file is part of the jobs library and defines the world coordinate system transformations
///
/// SPDX-FileCopyrightText: Copyright (c) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "wcs_coord_sys.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/common/debug_trace.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
{

  // ---------------------------------------------------------------------------
  // Declaration of constants
  // ---------------------------------------------------------------------------


  // ---------------------------------------------------------------------------
  // Forward function references
  // ---------------------------------------------------------------------------


  // ---------------------------------------------------------------------------
  // implementation
  // ---------------------------------------------------------------------------

  void WcsCoordSys::initWCS(const motion::core::cmd::PositionT& translation, const motion::core::cmd::OrientationT& rotation)
  {
    // no add axes transformations at WCS <-> MCS
    double ofsAddAxsMcs[motion::core::MAX_AXES_PER_KIN] {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    m_coordTrafoWcs->init(translation, rotation, ofsAddAxsMcs, motion::core::geo::TrafoDirection::BWD);
  }

  void WcsCoordSys::determineWCSCapability(const cmd::KinPoseCapabilitiesT& capabilitiesMCS, cmd::KinPoseCapabilitiesT& capabilitiesWCS) const
  {
    cmd::KinCapabilitiesT capWCS {};
    m_coordTrafoWcs->fwdTrafoACapability({capabilitiesMCS.m_posCap, capabilitiesMCS.m_oriCap}, capWCS);
    capabilitiesWCS.m_posCap = capWCS.m_posCap;
    capabilitiesWCS.m_oriCap = capWCS.m_oriCap;
    std::memcpy(capabilitiesWCS.m_axsCap, capabilitiesMCS.m_axsCap, sizeof(cmd::AxisInfo) * MAX_AXES_PER_KIN); // get add axs cap from ACS
  }

  bool WcsCoordSys::checkWCSCapability(const cmd::KinPoseCapabilitiesT& capMCS, const cmd::KinPoseCapabilitiesT& capWCS) const
  {
    return checkPosCapability(capMCS.m_posCap, capWCS.m_posCap) && checkOriCapability(capMCS.m_oriCap, capWCS.m_oriCap);
  }

  motion::core::job::JobResult WcsCoordSys::bwdTrafoWCS(const core::cmd::KinPose& kinPoseWCS, core::cmd::KinPose& kinPoseMCS, const core::cmd::KinCapabilitiesT& capabilities) const
  {
    if (core::geo::geoStatusFailed(m_coordTrafoWcs->bwdTrafoCapability(kinPoseWCS, kinPoseMCS, capabilities)))
    {
      return core::job::JobResult::ERR_NOK;
    }
    return core::job::JobResult::STS_OK;
  }

  motion::core::job::JobResult WcsCoordSys::fwdTrafoWCS(const core::cmd::KinPose& kinPoseMCS, core::cmd::KinPose& kinPoseWCS, const core::cmd::KinCapabilitiesT& capabilities) const
  {
    if (core::geo::geoStatusFailed(m_coordTrafoWcs->fwdTrafoCapability(kinPoseMCS, kinPoseWCS, capabilities)))
    {
      return core::job::JobResult::ERR_NOK;
    }
    return core::job::JobResult::STS_OK;
  }

  bool WcsCoordSys::checkPosCapability(const cmd::PosCap& posCapMCS, const cmd::PosCap& posCapWCS) const
  {
    if (posCapMCS == cmd::PosCap::POS_3D)
    {
      return true;
    }

    // check that the WCS is just a 2D capability if the MCS is only 2D
    if (posCapMCS == cmd::PosCap::POS_XY || posCapMCS == cmd::PosCap::POS_YZ || posCapMCS == cmd::PosCap::POS_ZX)
    {
      if (posCapWCS != cmd::PosCap::POS_XY && posCapWCS != cmd::PosCap::POS_YZ && posCapWCS != cmd::PosCap::POS_ZX)
      {
        MOTION_CORE_TRACE_WARNING("Position Capability at WCS not fits to capability at MCS. capMCS(%u) == 2D but capWCS(%u) != 2D. For this commanding at WCS is not supported.", posCapMCS, posCapWCS);
        return false;
      }
    }

    // check that the WCS is just a 1D capability if the MCS is only 1D
    if (posCapMCS == cmd::PosCap::POS_X || posCapMCS == cmd::PosCap::POS_Y || posCapMCS == cmd::PosCap::POS_Z)
    {
      if (posCapWCS != cmd::PosCap::POS_X && posCapWCS != cmd::PosCap::POS_Y && posCapWCS != cmd::PosCap::POS_Z)
      {
        MOTION_CORE_TRACE_WARNING("Position Capability at WCS not fits to capability at MCS. capMCS(%u) == 1D but capWCS(%u) != 1D. For this commanding at WCS is not supported.", posCapMCS, posCapWCS);
        return false;
      }
    }

    // check that the WCS has no position capability if the MCS has no position capability
    if (posCapMCS == cmd::PosCap::NO_POS && posCapWCS != cmd::PosCap::NO_POS)
    {
      MOTION_CORE_TRACE_WARNING("Position Capability at WCS not fits to capability at MCS. capMCS(%u) == NO_POS but capWCS(%u) != NO_POS. For this commanding at WCS is not supported.", posCapMCS, posCapWCS);
      return false;
    }
    return true; // WCS capability is larger than MCS capability, thats ok.
  }

  bool WcsCoordSys::checkOriCapability(const cmd::OriCap& oriCapMCS, const cmd::OriCap& oriCapWCS) const
  {
    if (oriCapMCS == cmd::OriCap::ORI_3D || oriCapMCS == cmd::OriCap::ORI_2D || oriCapMCS == cmd::OriCap::ORI_1A_X || oriCapMCS == cmd::OriCap::ORI_1A_Y ||
        oriCapMCS == cmd::OriCap::ORI_1A_Z || oriCapMCS == cmd::OriCap::ORI_2A || oriCapMCS == cmd::OriCap::ORI_UNCONTROLLED)
    {
      return true;
    }

    // check that the WCS is just a 1D capability if the MCS is only 1D
    if (oriCapMCS == cmd::OriCap::ORI_1D_X || oriCapMCS == cmd::OriCap::ORI_1D_Y || oriCapMCS == cmd::OriCap::ORI_1D_Z)
    {
      if (oriCapWCS != cmd::OriCap::ORI_1D_X && oriCapWCS != cmd::OriCap::ORI_1D_Y && oriCapWCS != cmd::OriCap::ORI_1D_Z)
      {
        MOTION_CORE_TRACE_WARNING("Orientation Capability at WCS not fits to capability at MCS. capMCS(%u) == 1D but capWCS(%u) != 1D. For this commanding at WCS is not supported.", oriCapMCS, oriCapWCS);
        return false;
      }
    }

    // check that the WCS has no orientation capability if the MCS has no position capability
    if (oriCapMCS == cmd::OriCap::NO_ORI && oriCapWCS != cmd::OriCap::NO_ORI)
    {
      MOTION_CORE_TRACE_WARNING("Position Capability at WCS not fits to capability at MCS. capMCS(%u) == NO_ORI but capWCS(%u) != NO_ORI. For this commanding at WCS is not supported.", oriCapMCS, oriCapWCS);
      return false;
    }
    return true; // WCS capability is larger than MCS capability, thats ok.
  }

}  // namespace motion::core::job
