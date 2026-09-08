#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the geometry part orientation.
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_geo_ori.h"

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
  /// @brief This is the mockup for the geometry part orientation of a single motion command
  class MockGeoOri : public ::motion::core::job::IGeoOri
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockGeoOri() noexcept = default;

    ::motion::core::job::JobResult getGeoOri(double /*param*/, ::motion::core::cmd::OrientationT& /*ori*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriStart(::motion::core::cmd::OrientationT& /*ori*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriEnd(::motion::core::cmd::OrientationT& /*ori*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriDeriv(double /*param*/, ::motion::core::cmd::OrientationT& /*deriv*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::GeoOriPathType getGeoOriPathType() const override { return m_geoOriPathType; }
    ::motion::core::cmd::OriCap getOriCapInfo() const override { return m_oriCap; }
    std::uint32_t getConsistencyCounter() const override { return m_consistCounter; };
    ::motion::core::job::JobResult getGeoParamMax(double& paramMax) override { paramMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriPathLength(double& wayOriMax) override { wayOriMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getFlagOriMove(bool& flagOriMove) override {flagOriMove = m_flagOriMove; return m_jobResult; };


    ::motion::core::job::JobResult setGeoOriStart(const ::motion::core::cmd::OrientationT& /*newOri*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoOriEnd(const ::motion::core::cmd::OrientationT& /*newOri*/) override { return m_jobResult; }
    void setOriCapInfo(const ::motion::core::cmd::OriCap /*oriCap*/) override {}
    void setDirty() override {}


  public: // data
    double m_paramMax;                                                                                    ///< maximum parameter
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};                  ///< Return result value
    ::motion::core::job::GeoOriPathType m_geoOriPathType {::motion::core::job::GeoOriPathType::LINEAR};   ///< geo path type
    ::motion::core::cmd::OriCap m_oriCap {::motion::core::cmd::OriCap::ORI_2D};                           ///< orientation capability
    std::uint32_t m_consistCounter {0};                                                                        ///< constistency counter
    bool m_flagOriMove {true};                                                                            ///< flag if movement at current command has some orientation part
  };
}
