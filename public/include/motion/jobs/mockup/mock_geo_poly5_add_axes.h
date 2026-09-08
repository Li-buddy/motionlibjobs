#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the geometry spline additional axes 
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/geo_defs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_geo_poly5_add_axes.h"
#include "motion/base/defines/math_defs.h"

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
  /// @brief This is the mock for the geometry poly5 part addition axes of a single motion command
  class MockGeoPoly5AddAxes : public ::motion::core::job::IGeoPoly5AddAxes
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockGeoPoly5AddAxes() noexcept = default;
    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- IGeoAddAxes functions ----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------
    ::motion::core::job::JobResult getGeoAddAxes(double /*pathWay*/, double* /*addAxesPos*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesStart(double* /*addAxesPos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesEnd(double* /*addAxesPos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesDeriv(double /*pathWay*/, double* /*deriv*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::GeoAddAxesPathType getGeoAddAxesPathType() const override { return m_geoAddAxesPathType; }
    const ::motion::core::cmd::AxisInfo* getAddAxesTypeInfo() const override{ return m_axisInfo; }
    std::uint32_t getConsistencyCounter() const override { return m_consistCounter; };
    ::motion::core::job::JobResult getFlagAddAxesMove(bool& flagAddAxesMove) override {flagAddAxesMove = m_flagAddAxesMove; return m_jobResult; };
    
    ::motion::core::job::JobResult setGeoAddAxesStart(const double* /*newAddAxesPos*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoAddAxesEnd(const double* /*newAddAxesPos*/) override { return m_jobResult; }
    void setAddAxesTypeInfo(const ::motion::core::cmd::AxisInfo* /*addAxesType*/) override {}
    void setDirty() override {}

    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- Reader functions -----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------

    ::motion::core::job::JobResult getGeoParamMax(double& paramMax) override { paramMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesPathLength(double& wayAddMax) override { wayAddMax = m_paramMax; return m_jobResult; }


    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- Writer functions -----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------

    ::motion::core::job::JobResult setGeoParamMax(const double paramMax) override { m_paramMax = paramMax; return m_jobResult; }
    ::motion::core::job::JobResult setGeoStartDeriv(const motion::core::math::DerivOrder /* order */, const double* /* startDeriv */) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoEndDeriv(const motion::core::math::DerivOrder   /* order */, const double* /* endDeriv   */) override { return m_jobResult; }

    /// @brief set a return value for the functions
    /// @param[in]  returnValue  the new return value
    virtual void setReturnValue(motion::core::job::JobResult returnValue)    { m_jobResult = returnValue; }
  private:
    double m_paramMax;                                                                                                    ///< maximum parameter
    ::motion::core::cmd::KinPoseInfo m_kinPoseInfo {};
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};                                  ///< Return result value
    ::motion::core::job::GeoAddAxesPathType m_geoAddAxesPathType {::motion::core::job::GeoAddAxesPathType::SPLINE};
    ::motion::core::cmd::AxisInfo m_axisInfo[::motion::core::MAX_AXES_PER_KIN] {::motion::core::cmd::AxisInfo::LIN_AXIS};
    std::uint32_t m_consistCounter {0};
    bool m_flagAddAxesMove {true};                                                                                        ///< flag if movement at current command has some add axes part
  };
}
