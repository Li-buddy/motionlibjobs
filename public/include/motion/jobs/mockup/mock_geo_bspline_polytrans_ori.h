#pragma once

/// @file
///
/// This file is part of the motion library and implements a mock for the geometry BSpline polytrans orientation.
/// 
/// @copyright  (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_geo_bspline_polytrans_ori.h"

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
  /// @brief This is the mock for the geometry BSpline orientation of a polytrans motion command
  class MockGeoBSplinePolytransOri : public ::motion::core::job::IGeoBSplinePolytransOri
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockGeoBSplinePolytransOri() noexcept = default;

    // IGeoOri interface
    // *****************************************
    ::motion::core::job::JobResult getGeoOri(double /*curveParam*/, ::motion::core::cmd::OrientationT& /*ori*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriStart(::motion::core::cmd::OrientationT& /*ori*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriEnd(::motion::core::cmd::OrientationT& /*ori*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriDeriv(double /*curveParam*/, ::motion::core::cmd::OrientationT& /*deriv*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::GeoOriPathType getGeoOriPathType() const override { return ::motion::core::job::GeoOriPathType::SPLINE; }
    ::motion::core::cmd::OriCap getOriCapInfo() const override { return m_oriCap; }
    std::uint32_t getConsistencyCounter() const override { return m_consistCounter; };
    
    ::motion::core::job::JobResult setGeoOriStart(const ::motion::core::cmd::OrientationT& /*newOri*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoOriEnd(const ::motion::core::cmd::OrientationT& /*newOri*/) override { return m_jobResult; }
    void setOriCapInfo(const ::motion::core::cmd::OriCap /*oriCap*/) override {}
    void setDirty() override {}
    ::motion::core::job::JobResult getFlagOriMove(bool& flagOriMove) override {flagOriMove = m_flagOriMove; return m_jobResult; };

    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- Reader functions -----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------

    ::motion::core::job::JobResult getGeoParamMax(double& paramMax) override { paramMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriPathLength(double& wayOriMax) override { wayOriMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriDerivAll(double /*curveParam*/, motion::core::cmd::OriAndOriDerivs& /*derivs*/, ::motion::core::job::PathReference /*ref*/) override { return m_jobResult; }

    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- Writer functions -----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------

    ::motion::core::job::JobResult setGeoParamMax(const double paramMax) override { m_paramMax = paramMax; return m_jobResult; }
    ::motion::core::job::JobResult setGeoStartDeriv(const motion::core::math::DerivOrder /* order */, const ::motion::core::cmd::OrientationT& /* startDeriv */) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoEndDeriv(const motion::core::math::DerivOrder   /* order */, const ::motion::core::cmd::OrientationT& /* endDeriv   */) override { return m_jobResult; }

    /// @brief set a return value for the functions
    /// @param[in]  returnValue  the new return value
    virtual void setReturnValue(motion::core::job::JobResult returnValue)    { m_jobResult = returnValue; }

  private:
    double m_paramMax;                                                                                  ///< maximum parameter
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};                ///< Return result value
    ::motion::core::cmd::OriCap m_oriCap {::motion::core::cmd::OriCap::ORI_3D};                         ///< default ori capability
    std::uint32_t m_consistCounter {0};
    bool m_flagOriMove {true};                                                                          ///< flag if movement at current command has some orientation part
  };
}
