#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/jobs/interface/kin_basic_helper.h"
#include "job/job_datahandler.h"
#include "mockup_pool.h"
#include "motion/jobs/mockup/mock_geometry_read_write.h"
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
      class JobObjCosPos;
      class JobDataHandler;
      class JobList;
    }
    namespace cmd
    {
      namespace kin
      {
        enum class KinCmdType;
      }
    }
  }
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------


//! @class TestJobObjCosPos
//! Test class for the job object JobObjCosPos.
class TestJobObjCosPos : public xTST_Test2
{
public:
  //! @brief Constructor
  TestJobObjCosPos() = default;
  //! @brief Destructor
  virtual ~TestJobObjCosPos() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.CosPos");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjCosPos");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_DS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);

  //! @brief   main test, calls sub-test functions.
  //! @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types
//! @class CmdKin mockup
  class TestCmdKin : public test::MockCmdKin
  {
  public:
    //! @brief Constructor
    TestCmdKin() = default;
    //! @brief Destructor
    virtual ~TestCmdKin() noexcept = default;
    void setCmdType (motion::core::cmd::kin::KinCmdType type) { m_cmdType = type; };
    motion::core::job::JobResult runFwdTrafoJobList (const motion::core::cmd::KinPose& /*inputPos*/,
                                                     motion::core::cmd::KinPose& outputPos,
                                                     motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS,
                                                     motion::core::cmd::CoordSys outCOS = motion::core::cmd::CoordSys::PCS) override
    {
      if (m_jobResult == motion::core::job::JobResult::STS_OK)
      {
        motion::core::cmd::kin::CmdTargetCOS cmdOutCOS = motion::core::job::coordSysToCmdCoordSys(outCOS);
        outputPos = m_kinCosPos[static_cast<std::uint32_t>(cmdOutCOS)];
        return motion::core::job::JobResult::STS_OK;
      }
      else
      {
        if (!m_cnt)
        {
          return m_jobResult;
        }
        else
        {
          m_cnt--;
          return motion::core::job::JobResult::STS_OK;
        }
      }
    }
    void setFwdTrafoOutput (motion::core::cmd::kin::CmdTargetCOS cos, const double* pos, std::uint32_t size)
    {
      for (auto i = 0U; i < motion::core::MAX_POS_CRDS; i++)
      {
        m_kinCosPos[ static_cast<std::uint32_t>( cos ) ].m_pose.m_pos[ i ] = pos[ i ];
      }

      for ( auto i = 0U; i < size/sizeof(double); i++ )
      {
        m_kinCosPos[ static_cast<std::uint32_t>( cos ) ].m_axes[ i ] = pos[ i ];
      }
    }

    //! @brief set result of runBwdTrafoJobList()
    void setResult(motion::core::job::JobResult res, std::uint32_t cnt)
    {
      m_jobResult = res;
      m_cnt = cnt;
    }

  private:

    std::array<motion::core::cmd::KinPose, static_cast<std::uint32_t>( motion::core::cmd::kin::CmdTargetCOS::ACS ) + 1> m_kinCosPos{};
    motion::core::job::JobResult m_jobResult = motion::core::job::JobResult::STS_OK;  ///< result of the mockup methods
    std::uint32_t m_cnt {};                     ///< Counter to control when the m_jobResult should gets active, needed for multible call of runFwdTrafoJobList
  };


  //! @brief structure for test data
  struct TestData
  {
    const wchar_t* m_name{ }; //!< test case description
    const std::vector<std::pair<const motion::core::job::IJobSection*, const std::array<double, 3>>> m_sectionPublished{}; //!< published sections with positions
    const double m_mcsCompareData[ 3 ]{}; //!< expected mcs data
    const double m_wcsCompareData[ 3 ]{}; //!< expected wcs data
    const double m_pcsCompareData[ 3 ]{}; //!< expected pcs data
    const motion::core::cmd::CoordSys m_coordSys{}; //!< interpolation coordinate system
    const motion::core::cmd::OriCap  m_oriCap {}; //!< orientation capabilities of the command
    const bool   m_blendingActive {false};        //!< true : blending job active
    const std::uint32_t m_poseTestData {0};        //!< 0 old, 1..n trafo data set, without Posedata
  };


private: // data
  static const std::vector<TestData> s_testData;                             //!< test cases for kinData update
  test::MockGeometryReadWrite m_pathGeo;              ///< mockup for path geometry
  motion::core::IGeometryReadPtr m_iPathGeoPtr;       ///< pointer to interface of path geometry

private: // methods
  //! @brief Test some failing register calls.
  //! @return                 S_OK, when the test was successful.
  HRESULT testRegisterFails ();

  //! @brief Test for simple things.
  //! @return  S_OK, when the test was successful
  HRESULT simpleTest ();

  //! @brief test kinData interpolation position update.
  //! @param[in] testCase   test case
  //! @return  S_OK, when the test was successful
  HRESULT updateKinDataTest (const TestData& testCase);

  //! @brief Test for Fwd trafo diagnosis
  //! @return S_OK, when successful.
  HRESULT testFwdTrafoDiagnosis();
};

