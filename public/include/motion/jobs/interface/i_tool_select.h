#pragma once

/// @file
///
/// This file is part of the motion library and defines the interface for access to the data of the selected tool (only read access).
/// 
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


#include "motion/kinematics/defines/kin_basic_types_sdk_basic.h"
#include "motion/jobs/defines/kin_basic_defs_celix.h"

namespace motion
{
namespace core
{
namespace job
{

/// @brief This is the interface for the selected tool data (only read access)
class IToolSelect
{
public: // methods

  /// @brief Destructor
  virtual ~IToolSelect() noexcept = default;

  // -------------------------------------------------------------------------------------------------------------------
  // -------------------------------------------- Reader functions -----------------------------------------------------
  // -------------------------------------------------------------------------------------------------------------------

  /// @brief get the tool length vector from TCP to flange of the selected tool
  /// @return   the tool length vector
  virtual Eigen::Vector3d getLenghthsVector() const = 0;

  /// @brief get the rotation from TCP and to flange
  /// @return   the tool rotation 
  virtual motion::core::cmd::OrientationT getRotation() const = 0;

  /// @brief get the rotation capability
  /// @return   the tool rotation capability 
  virtual motion::core::cmd::OriCap getRotationCap() const = 0;

  /// @brief get the edge radius of the selected tool
  /// @return   the tool radius
  virtual double getRadius() const = 0;

  /// @brief get the sector of the tool edge orientation
  /// @return  the tool edge 
  virtual motion::core::cfg::ToolDataEdgeOri getEdgeOri() const = 0;

  /// @brief get the direction vector for the tool edge direction, e.g. {1.0, -1.0}
  /// @return   the tool edge direction
  virtual Eigen::Vector2d getEdgeDir() const = 0;

  /// @brief get the name of the selected tool
  /// @return   the name of the tool
  virtual const std::string &getName() = 0;

};

}
}
}
