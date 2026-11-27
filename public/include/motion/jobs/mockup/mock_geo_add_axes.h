#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the geometry part additional axes.
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>

#include "motion/jobs/interface/i_geo_add_axes.h"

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
  /// @brief This is the mockup for the geometry part additional axes of a single motion command
  class MockGeoAddAxes : public ::motion::core::job::IGeoAddAxes
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockGeoAddAxes() noexcept = default;

    ::motion::core::job::JobResult getGeoAddAxes(double /*param*/, double* /*addAxesPos*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesStart(double* /*addAxesPos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesEnd(double* /*addAxesPos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesDeriv(double /*param*/, double* /*deriv*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::GeoAddAxesPathType getGeoAddAxesPathType() const override { return m_geoAddAxesPathType; }
    const ::motion::core::cmd::AxisInfo* getAddAxesTypeInfo() const override{ return m_axisInfo; }
    std::uint32_t getConsistencyCounter() const override { return m_consistCounter; };
    ::motion::core::job::JobResult getGeoParamMax(double& paramMax) override { paramMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesPathLength(double& wayAddMax) override { wayAddMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getFlagAddAxesMove(bool& flagAddAxesMove) override {flagAddAxesMove = m_flagAddAxesMove; return m_jobResult; };


    ::motion::core::job::JobResult setGeoAddAxesStart(const double* /*newAddAxesPos*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoAddAxesEnd(const double* /*newAddAxesPos*/) override { return m_jobResult; }
    void setAddAxesTypeInfo(const ::motion::core::cmd::AxisInfo* addAxesType) override
    {
      std::copy(addAxesType, addAxesType + ::motion::core::MAX_AXES_PER_KIN, m_axisInfo);
    }
    void setDirty() override {}


  public: // data
    double m_paramMax;                                                                                                    ///< maximum parameter
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};                                  ///< Return result value
    ::motion::core::job::GeoAddAxesPathType m_geoAddAxesPathType {::motion::core::job::GeoAddAxesPathType::LINEAR};       ///< Path type dummy
    ::motion::core::cmd::AxisInfo m_axisInfo[::motion::core::MAX_AXES_PER_KIN] {::motion::core::cmd::AxisInfo::LIN_AXIS}; ///< Axis info dummy
    std::uint32_t m_consistCounter {0};                                                                                        ///< Consistency counter dummy
    bool m_flagAddAxesMove {true};                                                                                        ///< flag if movement at current command has some add axes part
  };
}
