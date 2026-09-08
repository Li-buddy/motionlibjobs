/// @file kin_pose_cos_trafo.cpp
///
/// This source file is part of the motion library and implements a helper class to transform kinematic poses
/// and their derivatives between two coordinate systems (COS A and COS B).
///
/// @SPDX-FileCopyrightText: @copyright  (c) 2021-25 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <cstring>

#include "helper/kin_pose_cos_trafo.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/common/debug_trace.h"
#include "motion/jobs/interface/i_kin_cmd.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


void KinPoseCosTrafo::initFromTrafo(const cmd::KinPose& aInB)
{
  setTrafoAInB(aInB);
}

JobResult KinPoseCosTrafo::initFromCmds(cmd::ICmd* cmdA, cmd::ICmd* cmdB)
{
  reset();

  if ((cmdA == nullptr) || (cmdB == nullptr))
  {
    MOTION_CORE_TRACE_ERROR("KinPoseCosTrafo: no commands available to determine the transformation between the two coordinate systems.");
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // determine the origin of the PCS of cmdA in the MCS
  cmd::KinPose aInA {{{}, {1.0, 0.0, 0.0, 0.0}}};
  cmd::KinPose aInMcs {};

  JobResult res = cmdA->toIKinCmd()->runBwdTrafoJobList(aInA, aInMcs, cmd::CoordSys::PCS, cmd::CoordSys::MCS);
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("KinPoseCosTrafo: backward transformation PCS -> MCS of the command of COS A failed. The origin of COS A could not be determined, no coordinate system compensation possible.");
    return res;
  }

  // express the origin of the PCS of cmdA in the PCS of cmdB
  cmd::KinPose aInB {};
  res = cmdB->toIKinCmd()->runFwdTrafoJobList(aInMcs, aInB, cmd::CoordSys::MCS, cmd::CoordSys::PCS);
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("KinPoseCosTrafo: forward transformation MCS -> PCS into the command of COS B failed. COS A could not be expressed in COS B, no coordinate system compensation possible.");
    return res;
  }

  setTrafoAInB(aInB);

  return JobResult::STS_OK;
}

JobResult KinPoseCosTrafo::initFromBaseTrafoAndCmd(const cmd::KinPose& bInBase, cmd::CoordSys baseCos, cmd::ICmd* cmdA)
{
  reset();

  if (cmdA == nullptr)
  {
    MOTION_CORE_TRACE_ERROR("KinPoseCosTrafo: no command available to determine the transformation between the two coordinate systems.");
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // express the given frame in the PCS of cmdA
  cmd::KinPose bInA {};
  const JobResult res = cmdA->toIKinCmd()->runFwdTrafoJobList(bInBase, bInA, baseCos, cmd::CoordSys::PCS);
  if (jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("KinPoseCosTrafo: forward transformation of the base coordinate system into the PCS of the command of COS A failed, no coordinate system compensation possible.");
    return res;
  }

  m_bInA = bInA;
  m_aInB = invertFrame(bInA);
  m_valid = true;

  return JobResult::STS_OK;
}

void KinPoseCosTrafo::reset()
{
  m_aInB = cmd::KinPose {};
  m_bInA = cmd::KinPose {};
  m_valid = false;
}

bool KinPoseCosTrafo::isValid() const
{
  return m_valid;
}

const motion::core::cmd::KinPose& KinPoseCosTrafo::getTrafoAInB() const
{
  return m_aInB;
}

const motion::core::cmd::KinPose& KinPoseCosTrafo::getTrafoBInA() const
{
  return m_bInA;
}

motion::core::cmd::KinPose KinPoseCosTrafo::transformKinPoseAToB(const cmd::KinPose& kinPoseInA) const
{
  if (!m_valid)
  {
    return kinPoseInA;
  }
  return applyFrameToKinPose(m_aInB, kinPoseInA);
}

motion::core::cmd::KinPose KinPoseCosTrafo::transformKinPoseBToA(const cmd::KinPose& kinPoseInB) const
{
  if (!m_valid)
  {
    return kinPoseInB;
  }
  return applyFrameToKinPose(m_bInA, kinPoseInB);
}

motion::core::cmd::KinPose KinPoseCosTrafo::transformKinPoseDerivAToB(const cmd::KinPose& kinPoseDerivInA) const
{
  if (!m_valid)
  {
    return kinPoseDerivInA;
  }
  return applyFrameToKinPoseDeriv(m_aInB, kinPoseDerivInA);
}

motion::core::cmd::KinPose KinPoseCosTrafo::transformKinPoseDerivBToA(const cmd::KinPose& kinPoseDerivInB) const
{
  if (!m_valid)
  {
    return kinPoseDerivInB;
  }
  return applyFrameToKinPoseDeriv(m_bInA, kinPoseDerivInB);
}

motion::core::cmd::KinPoseAndDerivs KinPoseCosTrafo::transformKinPoseAndDerivsAToB(const cmd::KinPoseAndDerivs& kinPoseAndDerivsInA) const
{
  if (!m_valid)
  {
    return kinPoseAndDerivsInA;
  }

  cmd::KinPoseAndDerivs kinPoseAndDerivsInB {};

  kinPoseAndDerivsInB.m_kinPose = transformKinPoseAToB(kinPoseAndDerivsInA.m_kinPose);

  if (kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD1.has_value())
  {
    kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD1 = transformKinPoseDerivAToB(kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD1.value());
  }
  if (kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD2.has_value())
  {
    kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD2 = transformKinPoseDerivAToB(kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD2.value());
  }
  if (kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD3.has_value())
  {
    kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD3 = transformKinPoseDerivAToB(kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD3.value());
  }

  return kinPoseAndDerivsInB;
}

motion::core::cmd::KinPoseAndDerivs KinPoseCosTrafo::transformKinPoseAndDerivsBToA(const motion::core::cmd::KinPoseAndDerivs& kinPoseAndDerivsInB) const
{
  if (!m_valid)
  {
    return kinPoseAndDerivsInB;
  }

  cmd::KinPoseAndDerivs kinPoseAndDerivsInA {};

  kinPoseAndDerivsInA.m_kinPose = transformKinPoseBToA(kinPoseAndDerivsInB.m_kinPose);

  if (kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD1.has_value())
  {
    kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD1 = transformKinPoseDerivBToA(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD1.value());
  }
  if (kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD2.has_value())
  {
    kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD2 = transformKinPoseDerivBToA(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD2.value());
  }
  if (kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD3.has_value())
  {
    kinPoseAndDerivsInA.m_kinPoseDerivs.m_kinPoseD3 = transformKinPoseDerivBToA(kinPoseAndDerivsInB.m_kinPoseDerivs.m_kinPoseD3.value());
  }

  return kinPoseAndDerivsInA;
}

motion::core::cmd::KinPose KinPoseCosTrafo::applyFrameToKinPose(const cmd::KinPose& frame, const cmd::KinPose& kinPose)
{
  cmd::KinPose result {};

  result.m_pose.m_pos = frame.m_pose.m_ori * kinPose.m_pose.m_pos + frame.m_pose.m_pos;
  result.m_pose.m_ori = frame.m_pose.m_ori * kinPose.m_pose.m_ori;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    result.m_axes[i] = kinPose.m_axes[i] + frame.m_axes[i];
  }

  return result;
}

motion::core::cmd::KinPose KinPoseCosTrafo::applyFrameToKinPoseDeriv(const cmd::KinPose& frame, const cmd::KinPose& kinPoseDeriv)
{
  cmd::KinPose result {};

  result.m_pose.m_pos = frame.m_pose.m_ori * kinPoseDeriv.m_pose.m_pos;

  const Eigen::Vector3d angularDeriv = frame.m_pose.m_ori * kinPoseDeriv.m_pose.m_ori.vec();
  result.m_pose.m_ori = Eigen::Quaterniond(0.0, angularDeriv.x(), angularDeriv.y(), angularDeriv.z());

  memcpy(result.m_axes, kinPoseDeriv.m_axes, sizeof(double) * MAX_AXES_PER_KIN);

  return result;
}

motion::core::cmd::KinPose KinPoseCosTrafo::invertFrame(const cmd::KinPose& frame)
{
  cmd::KinPose result {};

  result.m_pose.m_ori = frame.m_pose.m_ori.conjugate();
  result.m_pose.m_pos = result.m_pose.m_ori * (-frame.m_pose.m_pos);
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    result.m_axes[i] = -frame.m_axes[i];
  }

  return result;
}

void KinPoseCosTrafo::setTrafoAInB(const cmd::KinPose& aInB)
{
  m_aInB = aInB;
  m_bInA = invertFrame(aInB);
  m_valid = true;
}
