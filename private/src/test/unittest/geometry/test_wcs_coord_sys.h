#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "mockup_pool.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for wcs coordinate system transformations.
class TestWCSCoordSys : public xTST_Test2
{
public:
  /// @brief Constructor
  TestWCSCoordSys() = default;
  /// @brief Destructor
  virtual ~TestWCSCoordSys() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("WCS.CoordSys");                   ///< Test name
  TEST_DECLARE_DESCRIPTION("Test of wcs coordinate system transformations."); ///< Test description
  TEST_DECLARE_TIMEOUT_MINUTES(1);                        ///< Test timeout
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_LK);               ///< Test responsible
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JUK);               ///< Test deputy

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest() final;

private:  // types

  struct TestCaseCheckCap
  {
    const wchar_t* m_name {};                             ///< name of the test case
    motion::core::cmd::KinPoseCapabilitiesT m_capMCS {};      ///< MCS capabilities
    motion::core::cmd::KinPoseCapabilitiesT m_capWCS {};      ///< WCS capabilities
    bool m_expRes {};                                     ///< expected result of checkWCSCapability
  };

private:

  /// @brief test bwdTrafo for mcs to wcs
  /// @return  S_OK, when test was successful.
  HRESULT testBwdTrafoWCS();

  /// @brief test the fwdTrafo for wcs to mcs
  /// @return  S_OK, when test was successful.
  HRESULT testFwdTrafoWCS();

  /// @brief Test the checkWCSCapability function.
  /// @return  S_OK, when test was successful.
  HRESULT testCheckWCSCapability();

  /// @brief compares given KinPoses
 /// param[in]  kinPose1  first KinPose
 /// param[in]  kinPose2  second KinPose
 /// param[in]  eps       epsilon for check
 /// @return  S_OK, when test was successfull.
  HRESULT compareKinPoses(const motion::core::cmd::KinPose& kinPose1, const motion::core::cmd::KinPose& kinPose2, double eps);

private: //data
  static const std::vector<TestCaseCheckCap> s_testCasesCheckCap;         ///< all pos test cases
};
