#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_prep.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements a mockup for the preparation.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "base/i_prepare.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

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
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  //! @class MockPrep
  //! @brief This class implements a mockup for the preparation.
  class MockPrep : public motion::core::IPrepare
  {
  public:
    MockPrep() = default;
    virtual ~MockPrep() noexcept = default;

    motion::core::MotionResult init( motion::core::ISystem *system ) override { return motion::core::MotionResult::STS_OK; }
    motion::core::MotionResult run() override { return motion::core::MotionResult::STS_OK; }
    motion::core::MotionResult stop() override { return motion::core::MotionResult::STS_OK; }
    void wakeup() override {}
  };
}
