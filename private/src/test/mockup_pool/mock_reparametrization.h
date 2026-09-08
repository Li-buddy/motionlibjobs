#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the reparametrization interface).
///
/// @copyright  (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/geometry/i_reparametrization.h"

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
  /// @brief This is the mockup for the reparametrization
  class MockReparametrization : public ::motion::core::geo::IReparametrization
  {
  public: // methods

    /// @brief Destructor
    virtual ~MockReparametrization() noexcept = default;

    ::motion::core::job::JobResult init(const double Par1Max, const ::motion::core::cmd::KinPoseInfo& /*kinPoseInfo*/, const double /*rotToLinConv*/, const ::motion::core::geo::GeoKinPoseDerivFunc& /*kinPoseFunc*/) override
    {
      m_par1Max = Par1Max;
      return m_jobResult;
    }
    double getPar1Max() const override
    {
      return m_par1Max;
    }
    double getPar2Max() const override
    {
      return getPar1Max() * m_factorPar1ToPar2;
    }
    double getPar2ByPar1(double par1) const override
    {
      return par1 * m_factorPar1ToPar2;
    }
    double getPar1ByPar2(double par2) const override
    {
      return par2 / m_factorPar1ToPar2;
    }
    ::motion::core::job::JobResult convDerivsPar1ToDerivsPar2(const ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar1, ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar2) const override
    {
      kinPoseDerivsPar2 = kinPoseDerivsPar1;
      kinPoseDerivsPar2.m_kinPoseD1.value().m_pose.m_pos /= m_factorPar1ToPar2;
      return m_jobResult;
    }

    void setFactorPar1ToPar2(double factorPar1ToPar2)
    {
      m_factorPar1ToPar2 = factorPar1ToPar2;
    }

  public: // data
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};    ///< Return result value
    double m_factorPar1ToPar2 {2.0};          ///< linear factor from par1 to par2
    double m_par1Max {1.0};                   ///< maximum value of par1
  };
}
