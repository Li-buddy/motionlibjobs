#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the geometry part position (e.g. X, Y, Z).
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_geo_pos.h"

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
  /// @brief This is the mockup for the geometry part position of a single motion command
  class MockGeoPos : public ::motion::core::job::IGeoPos
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockGeoPos() noexcept = default;

    ::motion::core::job::JobResult getGeoPos(double /*param*/, ::motion::core::cmd::PositionT& /*pos*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosStart(::motion::core::cmd::PositionT& /*pos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosEnd(::motion::core::cmd::PositionT& /*pos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosDeriv(double /*param*/, ::motion::core::cmd::PositionT& /*deriv*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::GeoPosPathType getGeoPosPathType() const override { return m_geoPosPathType; }
    ::motion::core::cmd::PosCap getPosCapInfo() const override { return m_posCap; }
    std::uint32_t getConsistencyCounter() const override { return m_consistCounter; };
    ::motion::core::job::JobResult getGeoParamMax(double& paramMax) override { paramMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosPathLength(double& wayPosMax) override { wayPosMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getFlagPosMove(bool& flagPosMove) override {flagPosMove = m_flagPosMove; return m_jobResult; };


    ::motion::core::job::JobResult setGeoPosStart(const ::motion::core::cmd::PositionT& /*newPos*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoPosEnd(const ::motion::core::cmd::PositionT& /*newPos*/) override { return m_jobResult; }
    void setPosCapInfo(const ::motion::core::cmd::PosCap /*posCap*/) override {}
    void setDirty() override {}

  public: // data

    double m_paramMax;                                                                                  ///< maximum parameter
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};                ///< Return result value
    ::motion::core::job::GeoPosPathType m_geoPosPathType {::motion::core::job::GeoPosPathType::LINEAR}; ///< geo position path type dummy
    ::motion::core::cmd::PosCap m_posCap {::motion::core::cmd::PosCap::POS_3D};                         ///< position capability dummy
    std::uint32_t m_consistCounter {0};                                                                      ///< constistency counter
    bool m_flagPosMove {true};                                                                          ///< flag if movement at current command has some position part

  };
}
