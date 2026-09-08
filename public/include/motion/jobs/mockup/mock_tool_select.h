#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the tool selection interface.
/// 
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_tool_select.h"
#include <string>

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace test
{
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
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief This is the mockup for the tool selection interface
  class MockToolSelect : public ::motion::core::job::IToolSelect
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockToolSelect() noexcept = default;

    Eigen::Vector3d getLenghthsVector() const override { return m_lengthsVector; }
    ::motion::core::cmd::OrientationT getRotation() const override { return m_rotation; }
    ::motion::core::cmd::OriCap getRotationCap() const override { return m_rotationCap; }
    double getRadius() const override { return m_radius; }
    ::motion::core::cfg::ToolDataEdgeOri getEdgeOri() const override { return m_edgeOri; }
    Eigen::Vector2d getEdgeDir() const override { return m_edgeDir; }
    const std::string &getName() override { return m_name; }

  public: // data

    Eigen::Vector3d m_lengthsVector {0.0, 0.0, 0.0};            ///< tool length vector from TCP to flange
    ::motion::core::cmd::OrientationT m_rotation {0, 0, 0, 0};  ///< tool rotation from TCP to flange
    ::motion::core::cmd::OriCap m_rotationCap {};               ///< tool rotation capability
    double m_radius {0.0};                                      ///< tool edge radius
    ::motion::core::cfg::ToolDataEdgeOri m_edgeOri {};          ///< tool edge orientation sector
    Eigen::Vector2d m_edgeDir {1.0, 0.0};                       ///< tool edge direction vector
    std::string m_name {"MockTool"};                            ///< tool name
  };
}
