/// @file
///
/// This file is part of the motion library and defines a job object for
/// the operation mode handling of the axis 
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "motion/jobs/interface/ipo_kin_async_helper.h"
#include "motion/jobs/defines/cmd_defs.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::ipo;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

void IpoKinAsyncHelper::prepareDynamicFactors(motion::core::cmd::DynamicLimitsT& dynFact)
{
  // a value of 0.0 is the "unset default" and means, that the previous value should be used
  // this way a single value will be used for all factors
  // the first value may never be 0.0 (should be checked in the bundleIF); and all values should be non-negative
  dynFact.m_acc = (dynFact.m_acc < STD_EPS) ? dynFact.m_vel : dynFact.m_acc;
  dynFact.m_dec = (dynFact.m_dec < STD_EPS) ? dynFact.m_acc : dynFact.m_dec;
  dynFact.m_jrkAcc = (dynFact.m_jrkAcc < STD_EPS) ? dynFact.m_dec : dynFact.m_jrkAcc;
  dynFact.m_jrkDec = (dynFact.m_jrkDec < STD_EPS) ? dynFact.m_jrkAcc : dynFact.m_jrkDec;
}
