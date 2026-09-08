#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "job/job_datahandler.h"
#include "mockup_pool.h"
#include "motion/base/defines/motionsystem_defs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      class JobObjToolData;
      class JobDataHandler;
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjToolLengths.
class TestJobObjToolData : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjToolData() = default;
  /// @brief Destructor
  virtual ~TestJobObjToolData() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.Tool.Data");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjToolData");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JD);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_)

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // data

  /// @brief Structure with test data for interface test
  struct TestData
  {
    const wchar_t* m_name {};                                                                  ///< name of the test case
    motion::core::cmd::OriCap m_rotCap {motion::core::cmd::OriCap::NO_ORI};                    ///< rotation capabiliy: provides general information about the the rotation
    Eigen::Quaterniond m_rotation {1, 0, 0, 0};                                                ///< rotation representes by quarternion
    Eigen::Vector3d m_offset {0, 0, 0};                                                        ///< tool offset between TCP and tool holder
    double m_radius {};                                                                        ///< the radius of the tool edge
    motion::core::cfg::ToolDataEdgeOri m_edgeOri {motion::core::cfg::ToolDataEdgeOri::NO_ORI}; ///< the segment of the tool orientation
    std::string m_setName;                                                                     ///< the tool set name
  };

  /// @brief Test structure for edge direction
  struct ToolEdgeTestData
  {
    motion::core::cfg::ToolDataEdgeOri m_edgeOri {motion::core::cfg::ToolDataEdgeOri::NO_ORI}; ///< the segment of the tool orientation
    Eigen::Vector2d m_expOriDir {0, 0};                                                        ///< the expected orientation vector
  };

  static const std::vector<TestData> s_testData;                 ///< test data for tool data interface
  static const std::vector<ToolEdgeTestData> s_toolEdgeTestData; ///< test data for tool edge

  
private: // methods

  /// @brief Test the register calls.
  /// @return     S_OK, when the test was successful.
  HRESULT testRegister();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for the implemented interface methods.
  /// @return  S_OK, when the test was successful
  HRESULT interfaceTest();

  /// @brief Test for conversion from toolEdge to edgeDirection.
  /// @return  S_OK, when the test was successful
  HRESULT toolEdgeTest();

  /// @brief do one single test case to check the tool data interface
  /// param[in]  test  set containing test data
  /// @return  S_OK, when test was successful.
  HRESULT singleInterfaceTest(const TestData& test);

  /// @brief do one single test case for tool edge conversion
  /// param[in]  test  set containing test data
  /// @return  S_OK, when test was successful.
  HRESULT singleToolEdgeTest(const ToolEdgeTestData& test);
};

