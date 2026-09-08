/// @file
///
/// This file is part of the motion library and provides helper function for kinematics
///
/// SPDX-FileCopyrightText: Copyright (c) 2023-2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <format>

#include "motion/jobs/interface/kin_basic_helper.h"
#include "motion/core/defines/obj_defs.h"
#include "motion/kinematics/defines/orientation_defs.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/common/debug_trace.h"

#include "motion/base/interface/unit_helper.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/extension/i_kin_unit_cfg.h"
#include "motion/core/internal/i_obj_master.h"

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
// Name Spaces
// ---------------------------------------------------------------------------

using namespace motion::core::job;
using namespace motion::core;

// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

void KinBasicHelper::patchPose(double* patchedCoordinates, const cmd::KinPose& kinPose, cmd::OriCap oriCap, motion::core::orientation::EulerConvention eulerConv)
{
  patchPose2(patchedCoordinates, kinPose, motion::core::cmd::PosCap::POS_3D, oriCap, eulerConv);
}

void KinBasicHelper::patchPose2(double* patchedCoordinates, const cmd::KinPose& kinPose, cmd::PosCap posCap /*= motion::core::cmd::PosCap::POS_3D*/,
                                cmd::OriCap oriCap /*= motion::core::cmd::OriCap::NO_ORI*/, motion::core::orientation::EulerConvention eulerConv /*= orientation::EulerConvention::XYZ_extrinsic*/,
                                const motion::core::orientation::OriHints* /*metaData = nullptr*/)
{
  // copy the values of the additional axes
  memcpy(patchedCoordinates + ADD_CRDS_OFFSET, kinPose.m_axes + ADD_CRDS_OFFSET, sizeof(double) * MAX_ADD_CRDS);

  // copy the values of the XYZ coordinates
  patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_X)] = cmd::posCapHasCoord(posCap, cmd::POS_CAP_X) ? kinPose.m_pose.m_pos.x() : 0.0;
  patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_Y)] = cmd::posCapHasCoord(posCap, cmd::POS_CAP_Y) ? kinPose.m_pose.m_pos.y() : 0.0;
  patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_Z)] = cmd::posCapHasCoord(posCap, cmd::POS_CAP_Z) ? kinPose.m_pose.m_pos.z() : 0.0;

  // do we have an orientation?
  if (oriCapHasRealOri(oriCap))
  {
    // transform the quaternion to Euler angles and copy them
    orientation::Orientation orientation;
    orientation.initFromQuaternion(kinPose.m_pose.m_ori);
    orientation::EulerAngles eulerAngles;
    eulerAngles = orientation::EulerAngles::fromOrientation(eulerConv, orientation);
    patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_A)] = eulerAngles.getR1();
    patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_B)] = eulerAngles.getR2();
    patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_C)] = eulerAngles.getR3();
    return;
  }

  // in case of no orientation set all euler angles to 0
  patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_A)] = 0.0;
  patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_B)] = 0.0;
  patchedCoordinates[static_cast<std::uint8_t>(KinAxsMeaning::MAIN_AXIS_C)] = 0.0;
}

void KinBasicHelper::readFromKinPoseToDoubleArray(double* output, const cmd::KinPose& kinPose, bool isACS /*= false*/, cmd::PosCap posCap /*= motion::core::cmd::PosCap::POS_3D*/,
                                                  cmd::OriCap oriCap /*= motion::core::cmd::OriCap::NO_ORI*/, motion::core::orientation::EulerConvention eulerConv /*= orientation::EulerConvention::XYZ_extrinsic*/,
                                                  const motion::core::orientation::OriHints* metaData /*= nullptr*/)
{
  if (isACS)
  {
    memcpy(output, kinPose.m_axes, sizeof(kinPose.m_axes));
  }
  else
  {
    // MCS/WCS/PCS
    patchPose2(output, kinPose, posCap, oriCap, eulerConv, metaData);
  }
}

JobResult KinBasicHelper::getSafeZoneLinesForACSMotion(const double* startPosACS, const double* endPosAcs, cmd::kin::IKinCmd* kinCmd, std::vector<::motion::core::cmd::SafeZoneLineT>& lines)
{
  // Constants for the algorithm
  const double MIN_DISTANCE = 0.005;     // 5mm minimum distance to consider splitting

  // Clear the output vector
  lines.clear();

  // Check for valid kinematics command pointer
  if (!kinCmd)
  {
    MOTION_CORE_TRACE_ERROR("KinBasicHelper::getSafeZoneLinesForACSMotion: Invalid kinematics command pointer");
    return JobResult::ERR_INVALID_POINTER;
  }

  // check if positions are equal
  bool equal = true;
  for (size_t i = 0; (i < MAX_AXES_PER_KIN) && equal; i++)
  {
    equal = (std::abs(startPosACS[i] - endPosAcs[i]) < ipo::STD_IPO_EPS_WAY);
  }
  if (equal)
  {
    return JobResult::STS_OK;
  }

  // Create initial ACS poses
  cmd::KinPose startACS;
  cmd::KinPose endACS;
  memcpy(startACS.m_axes, startPosACS, sizeof(double) * MAX_AXES_PER_KIN);
  memcpy(endACS.m_axes, endPosAcs, sizeof(double) * MAX_AXES_PER_KIN);

  // Create initial segments by splitting into three parts
  auto res = createInitialSegments(startACS, endACS, kinCmd, lines);
  if (jobStatusFailed(res))
  {
    return res;
  }

  // Process segments to check deviation and split if necessary
  size_t currentIndex = 0;
  size_t iterationCount = 0;

  while (currentIndex < lines.size())
  {
    iterationCount++;

    bool wasSplit;
    res = processSegment(kinCmd, lines, currentIndex, geo::STD_GEO_SAFE_ZONES_PREC, MIN_DISTANCE, wasSplit);
    if (jobStatusFailed(res))
    {
      return res;
    }

    // If the segment wasn't split, move to the next one
    if (!wasSplit)
    {
      currentIndex++;
    }
  }

  return JobResult::STS_OK;
}

JobResult KinBasicHelper::doFwdTrafoACStoPCS(cmd::kin::IKinCmd* kinCmd, cmd::KinPose& pose)
{
  cmd::KinPose inp {pose};
  JobResult res = kinCmd->runFwdTrafoJobList(inp, pose, cmd::CoordSys::ACS, cmd::CoordSys::PCS);
  if (jobStatusSucceeded(res))
  {
    // coordinates might be NAN, because of limited capabilities of the kinematics
    for (std::uint32_t crd = 0; crd < MAX_POS_CRDS; ++crd)
    {
      if (std::isnan(pose.m_pose.m_pos[crd]))
      {
        pose.m_pose.m_pos[crd] = 0.0; // replace NAN with 0.0 for easier handling in following calculations
      }
    }

    // copy coresponding ACS positions to the KinPose structures
    memcpy(pose.m_axes, inp.m_axes, sizeof(pose.m_axes));
  }

  return res;
}

JobResult KinBasicHelper::createInitialSegments(const cmd::KinPose& startACS, const cmd::KinPose& endACS,
                                                cmd::kin::IKinCmd* kinCmd,
                                                std::vector<::motion::core::cmd::SafeZoneLineT>& lines)
{
  // Calculate the one-third and two-thirds points in ACS
  cmd::KinPose start {startACS};
  cmd::KinPose end {endACS};
  cmd::KinPose oneThird;
  cmd::KinPose twoThirds;

  // Linear interpolation for ACS positions
  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    oneThird.m_axes[i] = start.m_axes[i] + (end.m_axes[i] - start.m_axes[i]) / 3.0;
    twoThirds.m_axes[i] = start.m_axes[i] + 2.0 * (end.m_axes[i] - start.m_axes[i]) / 3.0;
  }

  // Transform the all points to PCS
  JobResult res1 = doFwdTrafoACStoPCS(kinCmd, start);
  JobResult res2 = doFwdTrafoACStoPCS(kinCmd, oneThird);
  JobResult res3 = doFwdTrafoACStoPCS(kinCmd, twoThirds);
  JobResult res4 = doFwdTrafoACStoPCS(kinCmd, end);

  if (jobStatusFailed(res1) || jobStatusFailed(res2) || jobStatusFailed(res3) || jobStatusFailed(res4))
  {
    MOTION_CORE_TRACE_ERROR("KinBasicHelper::getSafeZoneLinesForACSMotion: forward trafo failed with error code 0x%x",
                            jobStatusFailed(res1) ? res1 :
                            jobStatusFailed(res2) ? res2 :
                            jobStatusFailed(res3) ? res3 : res4);
    return jobStatusFailed(res1) ? res1 :
      jobStatusFailed(res2) ? res2 :
      jobStatusFailed(res3) ? res3 : res4;
  }

  // Add the segments to the lines vector (all poses have PCS coordinates as well as ACS axis positions)
  lines.push_back({start, oneThird});
  lines.push_back({oneThird, twoThirds});
  lines.push_back({twoThirds, end});

  return JobResult::STS_OK;
}

JobResult KinBasicHelper::processSegment(cmd::kin::IKinCmd* kinCmd,
                                         std::vector<::motion::core::cmd::SafeZoneLineT>& lines,
                                         size_t currentIndex,
                                         double maxDeviation, double minDistance,
                                         bool& splitDone)
{
  // Get the current line segment
  const auto& currentLine = lines[currentIndex];
  const cmd::KinPose& lineStart = currentLine.m_start;
  const cmd::KinPose& lineEnd = currentLine.m_end;

  // Check if the line segment is too short to split
  Eigen::Vector3d lineVector = lineEnd.m_pose.m_pos - lineStart.m_pose.m_pos;
  // Calculate the length of the line segment
  if (lineVector.norm() < minDistance)
  {
    splitDone = false;        // Line segment is too short, don't split
    return JobResult::STS_OK;
  }

  // Calculate the middle position in ACS with linear interpolation
  cmd::KinPose mid;
  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    mid.m_axes[i] = lineStart.m_axes[i] + 0.5 * (lineEnd.m_axes[i] - lineStart.m_axes[i]);
  }

  // Transform the middle position to PCS
  JobResult resFwd = doFwdTrafoACStoPCS(kinCmd, mid);
  if (jobStatusFailed(resFwd))
  {
    MOTION_CORE_TRACE_ERROR("KinBasicHelper::getSafeZoneLinesForACSMotion: forward trafo failed with error code 0x%x", resFwd);
    return resFwd; // transformation error
  }

  // Calculate the deviation
  double deviation = calculateDeviation(lineStart, lineEnd, mid);

  // If deviation exceeds threshold, split the segment
  if (deviation > maxDeviation)
  {
    // Create two new segments
    cmd::SafeZoneLineT segmentStart = {lineStart, mid};
    cmd::SafeZoneLineT segmentEnd = {mid, lineEnd};

    // Replace the current segment with the first half
    lines[currentIndex] = segmentStart;

    // Insert the second half after the current index
    lines.insert(lines.begin() + currentIndex + 1, segmentEnd);

    splitDone = true;        // Segment was split
    return JobResult::STS_OK;
  }

  splitDone = false;        // Segment wasn't split
  return JobResult::STS_OK;
}

double KinBasicHelper::calculateDeviation(const cmd::KinPose& lineStartPCS,
                                          const cmd::KinPose& lineEndPCS,
                                          const cmd::KinPose& midPointPCS)
{
  // Create vectors for the start, end, and mid points
  const Eigen::Vector3d& startPoint = lineStartPCS.m_pose.m_pos;
  const Eigen::Vector3d& endPoint = lineEndPCS.m_pose.m_pos;
  const Eigen::Vector3d& midPoint = midPointPCS.m_pose.m_pos;

  // Calculate the line vector from start to end
  Eigen::Vector3d lineDirection = endPoint - startPoint;
  lineDirection.normalize(); // Normalize the line vector

  // Calculate the vector from start to mid point
  Eigen::Vector3d startToMid = midPoint - startPoint;

  // Project this vector onto the line direction
  double projectionLength = startToMid.dot(lineDirection);

  // Calculate the projected point on the line
  Eigen::Vector3d projectedPoint = startPoint + projectionLength * lineDirection;

  // Calculate the perpendicular vector from the line to the midpoint
  Eigen::Vector3d perpendicularVector = midPoint - projectedPoint;

  // Return the perpendicular distance (deviation)
  return perpendicularVector.norm();
}

std::string KinBasicHelper::getKinPosString(const cmd::KinPose& kinPose, const motion::core::IObjKin& kinObj)
{
  std::string result {"Pos: "};
  for (std::uint32_t i = 0; i < MAX_POS_CRDS; ++i)
  {
    double scaledPos = std::isnan(kinPose.m_pose.m_pos[i]) ? 0.0 : kinPose.m_pose.m_pos[i];   // NaN might be for 2D kinematics
    UnitHelper::convertFromSI(kinObj.getKinCfg()->getKinUnitCfg()->getPosUnit(i), scaledPos);
    const char* unit = UnitHelper::unitToString(kinObj.getKinCfg()->getKinUnitCfg()->getPosUnit(i));
    result += std::format("{:g}{}{}", scaledPos, unit ? unit : "", i<MAX_POS_CRDS-1 ? ", " : "");
  }
  return result;
}

std::string KinBasicHelper::getKinOriString(const cmd::KinPose& kinPose)
{
  orientation::Orientation orientation;
  orientation.initFromQuaternion(kinPose.m_pose.m_ori);
  orientation::EulerAngles eulerAngles;
  eulerAngles = orientation::EulerAngles::fromOrientation(orientation::EulerConvention::XYZ_extrinsic, orientation);
  return std::format("Ori: {:g}, {:g}, {:g}", eulerAngles.getR1(), eulerAngles.getR2(), eulerAngles.getR3());
}

std::string KinBasicHelper::getKinAddAxesString(const cmd::KinPose& kinPose, motion::core::IObjKin& kinObj, const cmd::KinAxsCfgT& kinAxsCfg)
{
  std::string result;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (!kinObj.toIObj()->getMaster()->isSlaveAssigned(i) || !kinAxsCfg.m_axsCfg[i] || !kinObj.toIObj()->getMaster()->getSlaveName(i))
    {
      continue; // skip unassigned axes
    }

    const auto* slaveName = kinObj.toIObj()->getMaster()->getSlaveName(i);
    if (!slaveName)
    {
      slaveName = "<unnamed>";
    }
    if (!result.empty())
    {
      result += ", ";
    }
    double scaledPos = kinPose.m_axes[i];
    Unit unit = kinAxsCfg.m_axsCfg[i]->getUnitCfg()->getUnit(UnitValueType::POSITION);
    UnitHelper::convertFromSI(unit, scaledPos);
    const char* unitStr = UnitHelper::unitToString(unit);
    result += std::format("{}={:g}{}", slaveName, scaledPos, unitStr ? unitStr : "");
  }
  return result;
}

std::string KinBasicHelper::getKinPoseString(const cmd::KinPose& kinPose, const motion::core::IObjKin& kinObj)
{
  return getKinPosString(kinPose, kinObj) + "; " + getKinOriString(kinPose);
}

std::string KinBasicHelper::getKinPoseFullString(const cmd::KinPose& kinPose, motion::core::IObjKin& kinObj, const cmd::KinAxsCfgT& kinAxsCfg)
{
  std::string result = getKinPoseString(kinPose, kinObj);
  std::string addAxesStr = getKinAddAxesString(kinPose, kinObj, kinAxsCfg);
  if (!addAxesStr.empty())
  {
    result += "; " + addAxesStr;
  }
  return result;
}

std::string KinBasicHelper::getKinACSPositionString(const cmd::KinPose& kinPoseACS, motion::core::IObjKin& kinObj, const cmd::KinAxsCfgT& kinAxsCfg)
{
  // its the same function inside
  return getKinAddAxesString(kinPoseACS, kinObj, kinAxsCfg);
}
