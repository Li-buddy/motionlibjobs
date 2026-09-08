#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the geometry.
/// 
/// @copyright  (c) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_geometry_read_write.h"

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
  /// @brief This is the mockup for the geometry of a single motion command
  class MockGeometryReadWrite : public ::motion::core::job::IGeometryReadWrite
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockGeometryReadWrite() noexcept = default;

    ::motion::core::job::JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& /*newKinPose*/) override { return m_jobResult; }
    ::motion::core::job::JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& /*newKinPose*/) override { return m_jobResult; }

    ::motion::core::job::IGeoPos* getGeoPosItf() const override { return nullptr; }
    ::motion::core::job::IGeoOri* getGeoOriItf() const override { return nullptr; }
    ::motion::core::job::IGeoAddAxes* getGeoAddAxesItf() const override { return nullptr; }

    ::motion::core::job::JobResult getGeoKinPoseFromIpoParam(double /*ipoParam*/, ::motion::core::cmd::KinPose& /*kinPose*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoKinPoseDerivsAllFromIpoParam(double /*ipoParam*/, ::motion::core::cmd::KinPoseAndDerivs& /*poseDerivs*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/)  override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& /*kinPose*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& /*kinPose*/) const override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoDerivFromIpoParam(double /*ipoParam*/, ::motion::core::cmd::KinPose& /*deriv*/, motion::core::math::DerivOrder /*order = motion::core::math::DerivOrder::DER_1*/, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoPathLength(double& /*pathLength*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoIpoLength(double& ipoLength) override
    {
      ipoLength = m_ipoLength;
      return m_jobResult;
    }
    ::motion::core::job::JobResult getGeoPosPathLength(double& /*wayPosMax*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoOriPathLength(double& /*wayOriMax*/) override { return m_jobResult; }
    ::motion::core::job::JobResult getGeoAddAxesPathLength(double& /*wayAddMax*/) override { return m_jobResult; }
    ::motion::core::job::GeoPosPathType getGeoPosPathType() const override { return ::motion::core::job::GeoPosPathType::LINEAR; }
    ::motion::core::job::GeoOriPathType getGeoOriPathType() const override { return ::motion::core::job::GeoOriPathType::LINEAR; }
    ::motion::core::job::GeoAddAxesPathType getGeoAddAxesPathType() const override { return ::motion::core::job::GeoAddAxesPathType::LINEAR; }
    const ::motion::core::cmd::KinPoseInfo getKinPoseInfo( ) const override { return m_kinPoseInfo; }
    const ::motion::core::cmd::KinPoseInfo& getKinCapInfo() const override { return m_kinPoseInfo; }
    double getRotToLinFactor() const override { return m_rotToLinFactor; }
    ::motion::core::job::JobResult getFlagPosMove(bool& flagPosMove) override {flagPosMove = m_flagPosMove; return m_jobResult; };
    ::motion::core::job::JobResult getFlagOriMove(bool& flagOriMove) override {flagOriMove = m_flagOriMove; return m_jobResult; };
    ::motion::core::job::JobResult getFlagAddAxesMove(bool& flagAddAxesMove) override {flagAddAxesMove = m_flagAddAxesMove; return m_jobResult; };

    // Special mockup function to set the kinPoseInfo
    void setGeoKinPoseInfo(const ::motion::core::cmd::KinPoseInfo& kinPoseInfo)
    {
      m_kinPoseInfo = kinPoseInfo;
    }
    // Special mockup function to set ipoLength
    void setIpoLength(double ipoLength)
    {
      m_ipoLength = ipoLength;
    }

    /// @brief Set a RotToLinFactor to be read by getRotToLinFactor()
    /// @param[in]  factor     new rotToLinFactor
    void setRotToLinFactor(double& factor) { m_rotToLinFactor = factor; }

  private: // data

    ::motion::core::cmd::KinPoseInfo m_kinPoseInfo {};
    double m_ipoLength {};
    double m_rotToLinFactor {1.0};

  public: // data

    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};    ///< Return result value
    bool m_flagPosMove {true};                                                              ///< flag if pos movement 
    bool m_flagOriMove {true};                                                              ///< flag if ori movement 
    bool m_flagAddAxesMove {true};                                                          ///< flag if add axes movement
  };
}
