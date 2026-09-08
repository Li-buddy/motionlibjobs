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
/// @class TestGeometryHandler
/// Test class for the central GeometryHandler.
class TestGeometryHandler : public xTST_Test2
{
public:

  /// @brief Constructor
  TestGeometryHandler() = default;
  /// @brief Destructor
  virtual ~TestGeometryHandler() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Geometry.Handler");
  TEST_DECLARE_DESCRIPTION("Test of the geometry handler");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_ME);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JF);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // methods

  /// @brief Test for error cases.
  /// @return  S_OK, when the test was successful
  HRESULT errorTest();

  /// @brief Test for the read/write interface.
  /// @return  S_OK, when the test was successful
  HRESULT readWriteInterfaceTest();

  /// @brief Check ipoLength if FeedGroup_XYZ without motion in XYZ, but with motion in orientation or additional axes.
  /// @return  S_OK, when the test was successful
  HRESULT checkGeoIpoLength();

private: //mockups

  /// @brief Mockup for the geometry orientation interface to get a path length 
  class TestMockGeoOri : public test::MockGeoOri
  {
  public:
    /// @brief Constructor
    TestMockGeoOri() = default;

    /// @brief Destructor
    ~TestMockGeoOri() noexcept = default;

    motion::core::job::JobResult getGeoParamMax(double& pathWay) final
    {
      pathWay = m_mockPathWayOri;
      return test::MockGeoOri::m_jobResult;
    }

  public: //variables
    const double m_mockPathWayOri = 2.0;
  };

  class TestJOFeedGroup : public test::MockJOFeedGroup
  {
  public: // methods
    virtual ::motion::core::job::JobResult checkPartOfFeedGroup(bool& isPart, ::motion::core::job::KinPoseSubset const subset) const override
    {
      isPart = false;
      switch (subset)
      {
        case ::motion::core::job::KinPoseSubset::POSITION:
          isPart = true;
          break;
        case ::motion::core::job::KinPoseSubset::ORIENTATION:
          if ((m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O) || (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O_A))
          {
            isPart = true;
          }
          break;
        case ::motion::core::job::KinPoseSubset::ADD_AXES:
          if ((m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_A) || (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O_A))
          {
            isPart = true;
          }
          break;
        default:
          return ::motion::core::job::JobResult::ERR_INVALID_PARAMETER;
      }
      return ::motion::core::job::JobResult::STS_OK;
    }
    virtual motion::core::job::JobResult stripKinPose(motion::core::cmd::KinPose& kinPose) override
    {
      switch (m_feedGroup)
      {
        case ::motion::core::cfg::FeedGroup::FG_XYZ:
          kinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0};
          std::memset(kinPose.m_axes, 0, sizeof(kinPose.m_axes));
          break;
        case ::motion::core::cfg::FeedGroup::FG_XYZ_A:
          kinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0};
          break;
        case ::motion::core::cfg::FeedGroup::FG_XYZ_O:
          std::memset(kinPose.m_axes, 0, sizeof(kinPose.m_axes));
          break;
        case ::motion::core::cfg::FeedGroup::FG_XYZ_O_A:
          break;
        default:
          return ::motion::core::job::JobResult::ERR_NOK;
      }
      return ::motion::core::job::JobResult::STS_OK;
    };
    virtual motion::core::job::JobResult addToFeedGroup(::motion::core::job::KinPoseSubset addSubset) override
    {
      switch (m_feedGroup)
      {
        case ::motion::core::cfg::FeedGroup::FG_XYZ:
          if (::motion::core::job::KinPoseSubset::ADD_AXES == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_A;
          if (::motion::core::job::KinPoseSubset::ORIENTATION == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_O;
          break;

        case ::motion::core::cfg::FeedGroup::FG_XYZ_O:
          if (::motion::core::job::KinPoseSubset::ADD_AXES == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_O_A;
          break;

        case ::motion::core::cfg::FeedGroup::FG_XYZ_A:
          if (::motion::core::job::KinPoseSubset::ORIENTATION == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_O_A;
          break;
        default:
          return motion::core::job::JobResult::ERR_NOK;
      }
      return motion::core::job::JobResult::STS_OK;
    }
    virtual motion::core::job::JobResult overwriteFeedGroup(::motion::core::cfg::FeedGroup fg) override
    {
      m_feedGroup = fg; return motion::core::job::JobResult::STS_OK;
    };

  private:
    ::motion::core::cfg::FeedGroup m_feedGroup {::motion::core::cfg::FeedGroup::FG_XYZ}; ///< FeedGroup
  };

};

