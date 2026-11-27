#pragma once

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

#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/kinematics/interface/euler_angle.h"
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"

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

namespace motion::core
{
  class IObjKin;

  namespace cmd::kin
  {
    class IKinCmd;
  }
}

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace motion::core::job
{

  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------
  ///@brief helper with basic kinematics functions 
  class KinBasicHelper
  {
  public: // methods

    /// @brief destructor
    virtual ~KinBasicHelper() noexcept = default;

    /// @brief Deprecated! Please use patchPose2() instead.
    static void patchPose(double* patchedCoordinates, const cmd::KinPose& kinPose, cmd::OriCap oriCap = motion::core::cmd::OriCap::NO_ORI,
                          motion::core::orientation::EulerConvention eulerConv = orientation::EulerConvention::ZYZ_intrinsic);

    /// @brief copy kin pose coordinates to a flat coordinate store of 16 double values
    ///
    /// This is required, whenever you got a KinPos structure and and to provide the position values in an (old) interface of 16 double values and the values are requested in MCS/WCS/PCS.
    /// See https://inside-docupedia.bosch.com/confluence/display/IAX/Norming+implementation for details.
    /// 
    /// @param[out] patchedCoordinates  coordinate store
    /// @param[in]  kinPose             kinematics pose
    /// @param[in]  posCap              active position capability (depending on the active joint transformation)
    /// @param[in]  oriCap              active orientation capability (depending on the active joint transformation)
    /// @param[in]  eulerConv           euler convention
    /// @param[in]  metaData            pointer to the OriMetaData
    static void patchPose2(double* patchedCoordinates, const cmd::KinPose& kinPose, cmd::PosCap posCap = motion::core::cmd::PosCap::POS_3D,
                           cmd::OriCap oriCap = motion::core::cmd::OriCap::NO_ORI, motion::core::orientation::EulerConvention eulerConv = orientation::EulerConvention::XYZ_extrinsic,
                           const motion::core::orientation::OriHints* metaData = nullptr);

    /// @brief copy kin pose position values (depending on the requested coordinate system) to a flat store of 16 double values
    ///
    /// This is required, whenever you got a KinPos structure and and to provide the position values in an (old) interface of 16 double values.
    /// See https://inside-docupedia.bosch.com/confluence/display/IAX/Norming+implementation for details.
    /// 
    /// @param[out] output              position store
    /// @param[in]  kinPose             kinematics pose
    /// @param[in]  isACS               in case of ACS, the axis values are copied; when not, the position, orientation and additional axes are copied
    /// @param[in]  posCap              active position capability (depending on the active joint transformation)
    /// @param[in]  oriCap              active orientation
    /// @param[in]  eulerConv           euler convention
    /// @param[in]  metaData            pointer to the OriMetaData
    static void readFromKinPoseToDoubleArray(double* output, const cmd::KinPose& kinPose, bool isACS = false, cmd::PosCap posCap = motion::core::cmd::PosCap::POS_3D,
                                             cmd::OriCap oriCap = motion::core::cmd::OriCap::NO_ORI, motion::core::orientation::EulerConvention eulerConv = orientation::EulerConvention::XYZ_extrinsic,
                                             const motion::core::orientation::OriHints* metaData = nullptr);

    /// @brief Get check lines for safe zone monitoring for a motion in ACS (e.g. for MoveDirect)
    ///
    /// The algorithm will use the transformation to calculate PCS positions from the ACS positions.
    /// It will check the deviation of these PCS positions from the line between the start and end position.
    /// When the deviation exceeds 5mm, the line is split into two lines. This is done in a recusive way until the lines approximate the TCP path.
    /// 
    /// @param[in]  startPosACS          start position of the motion; an array of 16 double values
    /// @param[in]  endPosAcs            end position of the motion; an array of 16 double values
    /// @param[in]  kinCmd               pointer to the kinematics command; this is used to do the forward transformation from ACS to PCS
    /// @param[out] lines                the lines (given as PCS start and end point) that can then be used for the safe zone checks
    /// @return success or error (error when the forward transformation fails)
    static JobResult getSafeZoneLinesForACSMotion(const double* startPosACS, const double* endPosAcs, cmd::kin::IKinCmd* kinCmd, std::vector<::motion::core::cmd::SafeZoneLineT>& lines);


    /// @brief Get a string (e.g. for diagnoses) with the kinematics Cartesian position (including unit scaling) from a KinPose
    /// @param[in]  kinPose              KinPose structure with the position 
    /// @param[in]  kinObj               Kinematics object (required for unit scaling)
    /// @return string with the position values (like "Pos: 100.0mm, 200.0mm, 300.0mm")
    static std::string getKinPosString(const cmd::KinPose& kinPose, const motion::core::IObjKin& kinObj);

    /// @brief Get a string (e.g. for diagnoses) with the kinematics orientation as Euler-angles in XYZ extrinsic from a KinPose
    /// @param[in]  kinPose              KinPose structure with the orientation
    /// @return string with the orientation values (like "Ori: 90, -12.5, -90")
    static std::string getKinOriString(const cmd::KinPose& kinPose);

    /// @brief Get a string (e.g. for diagnoses) with the kinematics additional axes (including unit scaling) from a KinPose
    /// @param[in]  kinPose              KinPose structure with the additional axes
    /// @param[in]  kinObj               Kinematics object (required for axis names)
    /// @param[in]  kinAxsCfg            Kinematics axes configuration (required for unit scaling)
    /// @return string with the additional axes values (like "R1=25deg, Lin2=2.5in")
    static std::string getKinAddAxesString(const cmd::KinPose& kinPose, motion::core::IObjKin& kinObj, const cmd::KinAxsCfgT& kinAxsCfg);

    /// @brief Get a string (e.g. for diagnoses) with the kinematics position (including units) and orientation as Euler-angles in XYZ extrinsic from a KinPose
    /// @param[in]  kinPose              KinPose structure with the position and orientation
    /// @param[in]  kinObj               Kinematics object (required for unit scaling)
    /// @return string with the position and orientation values (like "Pos: 100.0mm, 200.0mm, 300.0mm; Ori: 90, -12.5, -90")
    static std::string getKinPoseString(const cmd::KinPose& kinPose, const motion::core::IObjKin& kinObj);

    /// @brief Get a string (e.g. for diagnoses) with the kinematics position (including units), orientation as Euler-angles in XYZ extrinsic and additional axes from a KinPose
    /// @param[in]  kinPose              KinPose structure with the position and orientation
    /// @param[in]  kinObj               Kinematics object (required for unit scaling)
    /// @param[in]  kinAxsCfg            Kinematics axes configuration (required for unit scaling)
    /// @return string with the position, orientation and additional axes values (like "Pos: 100.0mm, 200.0mm, 300.0mm; Ori: 90, -12.5, -90; R2=12.3deg, Lin1=17.98mm")
    static std::string getKinPoseFullString(const cmd::KinPose& kinPose, motion::core::IObjKin& kinObj, const cmd::KinAxsCfgT& kinAxsCfg);

    /// @brief Get a string (e.g. for diagnoses) with the ACS position (given as a list of axes+position values) from a KinPose
    /// @param[in]  kinPose              KinPose structure with the axis values
    /// @param[in]  kinObj               Kinematics object (required for axis names)
    /// @param[in]  kinAxsCfg            Kinematics axes configuration (required for unit scaling)
    /// @return string with the axis values (like "R1=25deg, Lin2=2.5in")
    static std::string getKinACSPositionString(const cmd::KinPose& kinPoseACS, motion::core::IObjKin& kinObj, const cmd::KinAxsCfgT& kinAxsCfg);

  private: // methods

    /// @brief Initialize safe zone lines with start positions and validate the kinematics command
    /// @param[in]  startPosACS          start position of the motion in ACS
    /// @param[in]  endPosAcs            end position of the motion in ACS
    /// @param[in]  kinCmd               pointer to the kinematics command
    /// @param[out] lines                output vector for the safe zone lines
    /// @param[out] startPCS             transformed start position in PCS
    /// @param[out] endPCS               transformed end position in PCS
    /// @return success or error
    static JobResult initializeSafeZoneLines(const double* startPosACS, const double* endPosAcs,
                                             cmd::kin::IKinCmd* kinCmd,
                                             std::vector<::motion::core::cmd::SafeZoneLineT>& lines,
                                             cmd::KinPose& startPCS, cmd::KinPose& endPCS);

    /// @brief Create initial segments by splitting the path into three parts
    /// @param[in]  startACS             start position in ACS
    /// @param[in]  endACS               end position in ACS
    /// @param[in]  kinCmd               pointer to the kinematics command
    /// @param[out] lines                output vector to store the segments
    /// @return success or error
    static JobResult createInitialSegments(const cmd::KinPose& startACS, const cmd::KinPose& endACS,
                                           cmd::kin::IKinCmd* kinCmd,
                                           std::vector<::motion::core::cmd::SafeZoneLineT>& lines);

    /// @brief Process a single segment to check deviation and split if necessary
    /// @param[in]  kinCmd               pointer to the kinematics command
    /// @param[in,out] lines             vector of line segments to process
    /// @param[in]  currentIndex         index of the current segment to process
    /// @param[in]  maxDeviation         maximum allowed deviation
    /// @param[in]  minDistance          minimum distance to consider splitting
    /// @param[out] splitDone            flag indicating if the segment was split
    /// @return success or error
    static JobResult processSegment(cmd::kin::IKinCmd* kinCmd,
                                    std::vector<::motion::core::cmd::SafeZoneLineT>& lines,
                                    size_t currentIndex,
                                    double maxDeviation, double minDistance,
                                    bool& splitDone);

    /// @brief Calculate the perpendicular deviation from a point to a line in PCS
    /// @param[in]  lineStartPCS         start point of the line in PCS
    /// @param[in]  lineEndPCS           end point of the line in PCS
    /// @param[in]  midPointPCS          point to calculate deviation for in PCS
    /// @return deviation distance
    static double calculateDeviation(const cmd::KinPose& lineStartPCS,
                                     const cmd::KinPose& lineEndPCS,
                                     const cmd::KinPose& midPointPCS);

    /// @brief Do forward transformation from ACS to PCS (uses the axis array of the input and puts the result in the pose part)
    /// @param[in]  kinCmd               pointer to the kinematics command (required for forward transformation call)
    /// @param[in,out] pose              axis array is input, kin pose is output
    /// @return success or error
    static JobResult doFwdTrafoACStoPCS(cmd::kin::IKinCmd* kinCmd, cmd::KinPose& pose);
  };

  /// @brief Converts enums from CoordSys to CmdCoordSys
  inline cmd::kin::CmdTargetCOS coordSysToCmdCoordSys(cmd::CoordSys coordSys)
  {
    switch (coordSys)
    {
      case cmd::CoordSys::PCS:      return cmd::kin::CmdTargetCOS::PCS;
      case cmd::CoordSys::WCS:      return cmd::kin::CmdTargetCOS::WCS;
      case cmd::CoordSys::MCS:      return cmd::kin::CmdTargetCOS::MCS;
      case cmd::CoordSys::ACS:      return cmd::kin::CmdTargetCOS::ACS;
      case cmd::CoordSys::CCS:      return cmd::kin::CmdTargetCOS::CCS;
      case cmd::CoordSys::TCS:      return cmd::kin::CmdTargetCOS::TCS;
      case cmd::CoordSys::TCP:      return cmd::kin::CmdTargetCOS::MCS_TCP;
      default:
        break;
    }
    return cmd::kin::CmdTargetCOS::UNDEF;
  }

  /// @brief Converts enums from CmdCoordSys to CoordSys
  inline cmd::CoordSys cmdCoordSysToCoordSys(cmd::kin::CmdTargetCOS cmdCoordSys)
  {
    switch (cmdCoordSys)
    {
      case cmd::kin::CmdTargetCOS::PCS:      return cmd::CoordSys::PCS;
      case cmd::kin::CmdTargetCOS::WCS:      return cmd::CoordSys::WCS;
      case cmd::kin::CmdTargetCOS::MCS:      return cmd::CoordSys::MCS;
      case cmd::kin::CmdTargetCOS::ACS:      return cmd::CoordSys::ACS;
      case cmd::kin::CmdTargetCOS::CCS:      return cmd::CoordSys::CCS;
      case cmd::kin::CmdTargetCOS::TCS:      return cmd::CoordSys::TCS;
      case cmd::kin::CmdTargetCOS::MCS_TCP:  return cmd::CoordSys::TCP;
      default:
        break;
    }
    return cmd::CoordSys::UNDEF;
  }
}
