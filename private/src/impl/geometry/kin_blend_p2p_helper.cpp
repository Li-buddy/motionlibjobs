/// @file
///
/// This file is part of the motion library and provides a helper for blending of p2p commands
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "kin_blend_p2p_helper.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace motion::core::job
{

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Implementation of classes and structures
// ---------------------------------------------------------------------------

JobResult KinBlendP2PHelper::calculateInterpolationLength(IGeometryRead& geometry,
                                                          cmd::kin::IKinCmd& kinCmd,
                                                          double targetDistancePCS,
                                                          bool useStartPos,
                                                          double& ipoLength)
{
  // Get and validate maximum interpolation length
  double maxIpoLength = 0.0;
  JobResult result = validateAndGetMaxLength(geometry, maxIpoLength);
  if (jobStatusFailed(result))
  {
    return result;
  }
  if (result == JobResult::STS_CHECK_FAILED)
  {
    // no ipo length --> return OK
    ipoLength = 0.0;
    return JobResult::STS_OK;
  }

  // Calculate reference position
  cmd::PositionT referencePos;
  result = calculateReferencePosition(kinCmd, maxIpoLength, useStartPos, referencePos);
  if (jobStatusFailed(result))
  {
    return result;
  }

  // Perform coarse search to find boundaries
  double lowerBound, upperBound;
  result = performCoarseSearch(kinCmd, referencePos, targetDistancePCS, maxIpoLength, useStartPos, lowerBound, upperBound);
  if (jobStatusFailed(result))
  {
    return result;
  }

  // Perform binary search for precise result
  return binarySearchInterpolationLength(kinCmd, referencePos, targetDistancePCS, useStartPos, lowerBound, upperBound, ipoLength);
}

JobResult KinBlendP2PHelper::validateAndGetMaxLength(IGeometryRead& geometry,
                                                      double& maxIpoLength)
{
  JobResult result = geometry.getGeoIpoLength(maxIpoLength);
  if (jobStatusFailed(result))
  {
    return result;
  }

  return (fabs(maxIpoLength) < ipo::STD_IPO_EPS_WAY) ? JobResult::STS_CHECK_FAILED : JobResult::STS_OK;
}

JobResult KinBlendP2PHelper::calculateReferencePosition(cmd::kin::IKinCmd& kinCmd,
                                                        double maxIpoLength,
                                                        bool useStartPos,
                                                        cmd::PositionT& referencePos)
{
  double refIpoLength = useStartPos ? 0.0 : maxIpoLength;
  return calculatePCSPosition(kinCmd, refIpoLength, referencePos);
}

JobResult KinBlendP2PHelper::performCoarseSearch(cmd::kin::IKinCmd& kinCmd,
                                                  const cmd::PositionT& referencePos,
                                                  double targetDistancePCS,
                                                  double maxIpoLength,
                                                  bool useStartPos,
                                                  double& lowerBound,
                                                  double& upperBound)
{
  double stepSize = maxIpoLength / INITIAL_STEPS;
  double lastBound;
  double newBound = useStartPos ? 0.0 : maxIpoLength;

  // Find the step where distance exceeds target
  for (std::size_t step = 1; step <= INITIAL_STEPS; ++step)
  {
    lastBound = newBound;

    double testIpoLength = useStartPos ? step * stepSize : maxIpoLength - step * stepSize;

    cmd::PositionT testPos;
    JobResult result = calculatePCSPosition(kinCmd, testIpoLength, testPos);
    if (jobStatusFailed(result))
    {
      return result;
    }

    double distance = calculateEuclideanDistance(referencePos, testPos);

    newBound = testIpoLength;
    if (distance >= targetDistancePCS)
    {
      break;
    }
  }

  if (!useStartPos)
  {
    std::swap(lastBound, newBound);
  }

  lowerBound = lastBound;
  upperBound = newBound;

  return JobResult::STS_OK;
}

JobResult KinBlendP2PHelper::calculatePCSPosition(cmd::kin::IKinCmd& kinCmd,
                                                  double ipoLength,
                                                  cmd::PositionT& pcsPos)
{
  // Use runGeometryJobListReentrant to calculate position
  motion::core::cmd::KinPose outputPos;
  auto res = kinCmd.runGeometryJobListReentrant(ipoLength, outputPos, motion::core::cmd::CoordSys::PCS);
  if (jobStatusFailed(res))
  {
    return res;
  }
  pcsPos = outputPos.m_pose.m_pos;
  if (std::isnan(pcsPos[0]))
  {
    pcsPos[0] = 0.0;
  }
  if (std::isnan(pcsPos[1]))
  {
    pcsPos[1] = 0.0;
  }
  if (std::isnan(pcsPos[2]))
  {
    pcsPos[2] = 0.0;
  }
  return JobResult::STS_OK;
}

double KinBlendP2PHelper::calculateEuclideanDistance(const cmd::PositionT& pos1,
                                                     const cmd::PositionT& pos2)
{
  auto dist = (pos1 - pos2).norm();
  return dist;
}

JobResult KinBlendP2PHelper::binarySearchInterpolationLength(cmd::kin::IKinCmd& kinCmd,
                                                             const cmd::PositionT& referencePos,
                                                             double targetDistance,
                                                             bool useStartPos,
                                                             double lowerBound,
                                                             double upperBound,
                                                             double& result)
{
  double lower = lowerBound;
  double upper = upperBound;

  // Binary search until precision is reached
  while ((upper - lower) > ITERATION_PRECISION)
  {
    double middle = (lower + upper) * 0.5;

    cmd::PositionT middlePos;
    JobResult jobResult = calculatePCSPosition(kinCmd, middle, middlePos);
    if (jobStatusFailed(jobResult))
    {
      return jobResult;
    }

    double distance = calculateEuclideanDistance(referencePos, middlePos);

    if ((distance < targetDistance && useStartPos) ||
        (distance > targetDistance && !useStartPos))
    {
      lower = middle;
    }
    else
    {
      upper = middle;
    }
  }

  result = (lower + upper) * 0.5;
  return JobResult::STS_OK;
}

}  // namespace  motion::core::job
