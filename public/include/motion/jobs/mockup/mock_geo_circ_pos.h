#pragma once

/// @file
///
/// This file is part of the motion library and implements a mock for the circular geometry.
/// 
/// SPDX-FileCopyrightText: Copyright (C) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_geo_circular_pos.h"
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
  /// @brief This is the mock for the geometry poly5 part position of a single motion command
  class MockGeoPosCircular : public ::motion::core::job::IGeoPosCircular
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockGeoPosCircular() noexcept = default;
    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- IGeoPos functions ----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------
    ::motion::core::job::JobResult getGeoPos(double /*pathWay*/, ::motion::core::cmd::PositionT& /*pos*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosStart(::motion::core::cmd::PositionT& /*pos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosEnd(::motion::core::cmd::PositionT& /*pos*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosDeriv(double /*pathWay*/, ::motion::core::cmd::PositionT& /*deriv*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::GeoPosPathType getGeoPosPathType() const override { return m_geoPosPathType; }
    ::motion::core::cmd::PosCap getPosCapInfo() const override { return m_posCap; }
    std::uint32_t getConsistencyCounter() const override { return m_consistCounter; };
    ::motion::core::job::JobResult getFlagPosMove(bool& flagPosMove) override {flagPosMove = m_flagPosMove; return m_jobResult; };
    
    ::motion::core::job::JobResult setGeoPosStart(const ::motion::core::cmd::PositionT& /*newPos*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoPosEnd(const ::motion::core::cmd::PositionT& /*newPos*/) override { return m_jobResult; }

    void setPosCapInfo(const ::motion::core::cmd::PosCap /*posCap*/) override {}
    void setDirty() override {}

    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- Reader functions -----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------

    ::motion::core::job::JobResult getGeoParamMax(double& paramMax) override { paramMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getGeoPosPathLength(double& wayPosMax) override { wayPosMax = m_paramMax; return m_jobResult; }
    ::motion::core::job::JobResult getRotationDir(motion::core::cmd::RotationDirection& /*rotDir*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getCenterPoint(::motion::core::cmd::PositionT& /*centerPoint*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getRadius(double& /*radius*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getStartAngle(double& /*startAngle*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getEndAngle(double& /*endAngle*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getRotationAxis(Eigen::Vector3d& /*rotAxis*/) override { return m_jobResult; }
    bool isFullCircle() const override { return false; }

    // -------------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- Writer functions -----------------------------------------------------
    // -------------------------------------------------------------------------------------------------------------------

    ::motion::core::job::JobResult setCenterPoint(const ::motion::core::cmd::PositionT& /*newCenterPoint*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setRadius(const double& /*newRadius*/) override { return m_jobResult; }
    void deleteFullCircle() override {};
    ::motion::core::job::JobResult setRotationDirection(const motion::core::cmd::RotationDirection& /*rotationDirection*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoPosIntermediate(const ::motion::core::cmd::PositionT& /*newPos*/) override { return m_jobResult; }
    

    /// @brief set a return value for the functions
    /// @param[in]  returnValue  the new return value
    virtual void setReturnValue(motion::core::job::JobResult returnValue)    { m_jobResult = returnValue; }

  private:
    double m_paramMax;                                                                                    ///< maximum parameter
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};                  ///< Return result value
    ::motion::core::job::GeoPosPathType m_geoPosPathType {::motion::core::job::GeoPosPathType::CIRCULAR}; ///< default geometry type
    ::motion::core::cmd::PosCap m_posCap {::motion::core::cmd::PosCap::POS_3D};                           ///< default position capability
    std::uint32_t m_consistCounter {0};                                                                   ///< constistency counter
    bool m_flagPosMove {true};                                                                            ///< flag if movement at current command has some position part
  };
}
