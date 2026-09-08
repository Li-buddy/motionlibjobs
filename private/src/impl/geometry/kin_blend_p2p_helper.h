#pragma once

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
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include <cmath>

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
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief This is a helper for blending of p2p commands
  class KinBlendP2PHelper
  {
  public: // methods

    /// @brief Constructor
    KinBlendP2PHelper() = default;

    /// @brief Destructor
    virtual ~KinBlendP2PHelper() noexcept = default;

    /// @brief Calculates interpolation length for point-to-point motion from Cartesian distance
    /// @param[in] geometry         Geometry interface to get maximum interpolation length
    /// @param[in] kinCmd           Kinematics command interface for position calculations
    /// @param[in] targetDistance   Target Euclidean distance in PCS coordinates
    /// @param[in] useStartPos      True: distance to start position, False: distance to end position
    /// @param[out] ipoLength       Found interpolation length
    /// @return                     JobResult::STS_OK on success, error code on failure
    static JobResult calculateInterpolationLength(IGeometryRead& geometry,
                                                  cmd::kin::IKinCmd& kinCmd,
                                                  double targetDistance,
                                                  bool useStartPos,
                                                  double& ipoLength);

  private: // types

  private: // methods

    /// @brief Validates input and gets maximum interpolation length from geometry
    /// @param[in] geometry         Geometry interface
    /// @param[out] maxIpoLength    Maximum interpolation length
    /// @return                     JobResult indicating success or failure
    static JobResult validateAndGetMaxLength(IGeometryRead& geometry,
                                             double& maxIpoLength);

    /// @brief Calculates reference position (start or end of motion)
    /// @param[in] kinCmd           Kinematics command interface
    /// @param[in] maxIpoLength     Maximum interpolation length
    /// @param[in] useStartPos      True for start position, false for end position
    /// @param[out] referencePos    Calculated reference position
    /// @return                     JobResult indicating success or failure
    static JobResult calculateReferencePosition(cmd::kin::IKinCmd& kinCmd,
                                                double maxIpoLength,
                                                bool useStartPos,
                                                cmd::PositionT& referencePos);

    /// @brief Performs coarse search to find boundaries for binary search
    /// @param[in] kinCmd           Kinematics command interface
    /// @param[in] referencePos     Reference position for distance calculation
    /// @param[in] targetDistance   Target distance to find
    /// @param[in] maxIpoLength     Maximum interpolation length
    /// @param[in] useStartPos      Search direction flag
    /// @param[out] lowerBound      Lower boundary for binary search
    /// @param[out] upperBound      Upper boundary for binary search
    /// @return                     JobResult indicating success or failure
    static JobResult performCoarseSearch(cmd::kin::IKinCmd& kinCmd,
                                         const cmd::PositionT& referencePos,
                                         double targetDistance,
                                         double maxIpoLength,
                                         bool useStartPos,
                                         double& lowerBound,
                                         double& upperBound);

    /// @brief Calculates PCS position at given interpolation length
    /// @param[in] kinCmd           Kinematics command interface
    /// @param[in] ipoLength        Interpolation length
    /// @param[out] pcsPos          Calculated PCS position
    /// @return                     JobResult indicating success or failure
    static JobResult calculatePCSPosition(cmd::kin::IKinCmd& kinCmd,
                                          double ipoLength,
                                          cmd::PositionT& pcsPos);

    /// @brief Calculates Euclidean distance between two PCS positions
    /// @param[in] pos1             First position
    /// @param[in] pos2             Second position
    /// @return                     Euclidean distance
    static double calculateEuclideanDistance(const cmd::PositionT& pos1,
                                             const cmd::PositionT& pos2);

    /// @brief Performs binary search to find interpolation length with target distance
    /// @param[in] kinCmd           Kinematics command interface
    /// @param[in] referencePos     Reference position (start or end)
    /// @param[in] targetDistance   Target distance
    /// @param[in] useStartPos      Search direction flag
    /// @param[in] lowerBound       Lower boundary for search
    /// @param[in] upperBound       Upper boundary for search
    /// @param[out] result          Found interpolation length
    /// @return                     JobResult indicating success or failure
    static JobResult binarySearchInterpolationLength(cmd::kin::IKinCmd& kinCmd,
                                                     const cmd::PositionT& referencePos,
                                                     double targetDistance,
                                                     bool useStartPos,
                                                     double lowerBound,
                                                     double upperBound,
                                                     double& result);

  private: // data

    /// @brief Precision constant for binary search iteration
    static constexpr double ITERATION_PRECISION = 1e-6;

    /// @brief Number of initial steps for coarse search
    static constexpr std::size_t INITIAL_STEPS = 20;

  };

}  // namespace  motion::core::job
