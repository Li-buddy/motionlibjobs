#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the ISafeZone interface.
///
/// SPDX-FileCopyrightText: Copyright (C) 2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_safe_zones.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"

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

  /// @brief SafeZone definition 2D for tests
  struct TestZone
  {
    double m_min[2];        ///< min values of the zone
    double m_max[2];        ///< max values of the zone
    motion::core::cmd::OptionSafeZoneType m_type; ///< type of the zone (SAFE_ZONE, WORK_AREA_EXCL, WORK_AREA_INCL, BASIC_WORK_AREA)
    std::string m_name;     ///< name of the zone
  };

  // ---------------------------------------------------------------------------
  // Forward references
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief This is the mockup for the ISafeZone interface
  class MockISafeZones: public motion::core::job::ISafeZones
  {
  public: // methods
    /// @brief Destructor
    virtual ~MockISafeZones() noexcept = default;

    void addSafeZone(const TestZone& zone)
    {
      m_safeZones.push_back(zone);
    }

    void setBasicWorkAreaResult(motion::core::job::BasicWorkAreaCheck result)
    {
      m_basicWorkAreaResult = result;
    }

    // Override ISafeZones interface methods
    motion::core::job::BasicWorkAreaCheck checkMoveForBasicWorkArea(const motion::core::cmd::PositionT& /*lineStart*/,
                                                                    const motion::core::cmd::PositionT& /*lineEnd*/) override
    {
      return m_basicWorkAreaResult;
    }

    void setCheckLinePCSResult(motion::core::job::JobResult result)
    {
      m_checkLinePCSResult = result;
    }

    motion::core::job::JobResult checkLinePCS(const motion::core::cmd::PositionT& lineStart,
                                              const motion::core::cmd::PositionT& /*lineEnd*/,
                                              std::uint32_t& /*detailCode*/,
                                              std::string& safeZoneName,
                                              motion::core::safe_zones::Uncovered& /*uncovered*/) override
    {
      // Check if the line intersects any safe zone
      for (const auto& zone : m_safeZones)
      {
        if (zone.m_type == motion::core::cmd::OptionSafeZoneType::SAFE_ZONE)
        {
          // Simplified check - in real code would do proper intersection test
          if (lineStart[0] >= zone.m_min[0] && lineStart[0] <= zone.m_max[0] &&
              lineStart[1] >= zone.m_min[1] && lineStart[1] <= zone.m_max[1])
          {
            safeZoneName = zone.m_name;
            return motion::core::job::JobResult::STS_CHECK_FAILED;
          }
        }
      }
      if (m_checkLinePCSResult != motion::core::job::JobResult::STS_OK)
      {
        return m_checkLinePCSResult;
      }
      return motion::core::job::JobResult::STS_OK;
    }

    motion::core::job::JobResult checkLinePCSWithSafeZones(const motion::core::cmd::PositionT& /*lineStart*/, const motion::core::cmd::PositionT& /*lineEnd*/,
                                                           std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>>& /*remain*/) override
    {
      return motion::core::job::JobResult::STS_OK;
    }

    std::string getBasicWorkAreaName() const override
    {
      return "BasicWorkArea";
    }

  protected:
    std::vector<TestZone> m_safeZones;
    motion::core::job::BasicWorkAreaCheck m_basicWorkAreaResult = motion::core::job::BasicWorkAreaCheck::OK_COMPLETELY_INSIDE;
    motion::core::job::JobResult m_checkLinePCSResult = motion::core::job::JobResult::STS_OK;

  public:
    void setAxisLimits(double min, double max)
    {
      m_posMin = min;
      m_posMax = max;
    }

    void setAxisType(motion::core::cfg::AxsType axsType)
    {
      m_axsType = axsType;
    }

    void setActive(bool active)
    {
      m_active = active;
    }

    bool isActive() const
    {
      return m_active;
    }

  private:
    double m_posMin = -100.0;
    double m_posMax = 100.0;
    motion::core::cfg::AxsType m_axsType = motion::core::cfg::AxsType::LINEAR;
    bool m_active = false;
  };
}
