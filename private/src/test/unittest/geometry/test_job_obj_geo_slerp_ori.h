#pragma once

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/base/interface/i_obj_factory.h"
#include "mockup_pool.h"
#include "motion/kinematics/interface/euler_angle.h"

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
      class JobObjGeoSlerpOri;
      class IJobDataHandler;
      class IJobList;
    }
  }
}

namespace test
{
  class SlerpOriMockCmdKin : public MockCmdKin
  {

  public:
    // Simulate deciding orientation change direction based on hints. If the difference between the calculated angle and the hint is greater than 180 degrees, adjust the output angle accordingly.
    motion::core::job::JobResult runBwdTrafoJobListWithAddData(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos,
      const motion::core::job::AdditionalDataForTrafoJobList& addData, motion::core::cmd::CoordSys = motion::core::cmd::CoordSys::PCS,
      motion::core::cmd::CoordSys = motion::core::cmd::CoordSys::ACS) override
    {
      using namespace motion::core::orientation;
      outputPos = inputPos;
      Orientation orientation;
      if (orientationStatusFailed(orientation.initFromQuaternion(inputPos.m_pose.m_ori)))
      {
        return motion::core::job::JobResult::ERR_NOK;
      }
      EulerAngles angles = EulerAngles::fromOrientation(EulerConvention::XYZ_extrinsic, orientation);

      outputPos.m_axes[0] = angles.getR3();
      if (!addData.m_hints.has_value())
      {
        return motion::core::job::JobResult::ERR_NOK;
      }
      if (angles.getR3() - addData.m_hints.value().m_values[0] > 180) outputPos.m_axes[0] = angles.getR3() - 360;
      if (addData.m_hints.value().m_values[0] - angles.getR3() > 180) outputPos.m_axes[0] = angles.getR3() + 360;

      return motion::core::job::JobResult::STS_OK;
    }
  };
}


// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @class TestJobObjGeoSlerpOri
/// Test class for the job object JobObjGeoSlerpOri.
class TestJobObjGeoSlerpOri : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjGeoSlerpOri() = default;
  /// @brief Destructor
  virtual ~TestJobObjGeoSlerpOri() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjGeoSlerpOri");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjGeoSlerpOri. Math is checked in motion.lib.kinematics");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_ME);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_JD);

  /// @brief Init necessary motion system objects on test call.
  /// @return S_OK, when initialization successful.
  HRESULT doInit();

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

  /// @brief Free memory of allocated objects in doInit() test function.
  /// @return S_OK, when deletion successful.
  HRESULT doEnd();

private: // types

  struct TestCases
  {
    const wchar_t* m_name {};                        ///< Name of the test case
    double m_startOri[motion::core::MAX_ORI_CRDS] {}; ///< INPUT:  start orientation (Euler angles ZYZ intrinsic)
    double m_targetOri[motion::core::MAX_ORI_CRDS] {}; ///< INPUT:  target orientation (Euler angles ZYZ intrinsic)
    motion::core::cmd::AddAttributes m_rotDir {};    ///< INPUT:  rotation direction for axis orientation
    motion::core::cmd::OriCap m_oriCap {};           ///< INPUT:  ori capapility of kinematics
    double m_ipoLength;                              ///< INPUT:  path length to interpolate
    double m_pathLenght;                             ///< (geometry interface OUTPUT): total path length
    double m_ipoPos[motion::core::MAX_ORI_CRDS];     ///< OUTPUT: interpolated orientation on path
    motion::core::job::JobResult m_result;           ///< expected result after running the jobs
    motion::core::cmd::OriMode m_expectedOriMode {motion::core::cmd::OriMode::DEFAULT}; ///< expected orientation mode
    double m_axisPosLimits[2] {-1000.0, 1000.0};     ///< axis position limits for the test case; min and max
    std::uint32_t m_expectedMainDiagCode {};          ///< expected main diagnosis code
    std::uint32_t m_expectedDetailedDiagCode {};      ///< expected detailed diagnosis code
  };

private: // data

  motion::core::job::IJobDataHandler* m_handler {};       ///< data handler
  motion::core::job::IJobList* m_list {};                 ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;///< object factory for job list and job data handler
  motion::core::IGeometryReadWritePtr m_iGeoItfPtr;       ///< INPUT: get access to GeometryHandler via this interface
  motion::core::IGeometryReadPtr m_geoItf;                 ///< INPUT: get read access to GeometryHandler via this interface
  motion::core::KinAxsCfg m_kinAxsCfg;                    ///< INPUT: get axis config array, mainly for axis limits
  double m_pathWayOri{};                                  ///< (geometry interface OUTPUT): the length of the path
  test::MockKinObject m_mockObj;                          ///< mock of kinematics object
  motion::core::IObjPtr m_objPtr {&m_mockObj};            ///< OUTPUT: dummy object
  test::SlerpOriMockCmdKin m_kinCmd;                      ///< mock of kin command
  test::MockCmdFrame frame {&m_kinCmd};                   ///< mock of command frame for diag info
  motion::core::ICmdPtr m_cmdPtr {&m_kinCmd};             ///< OUTPUT: dummy command
  motion::core::OriDir1D m_oriDir {};                     ///< OUTPUT: direction for orientation
  motion::core::KinStartPos m_startPosACS {};             ///< OUTPUT: start position of the command in ACS (required for init of the joint transformation)
  const motion::core::OriMode1DJD* m_oriMode1D {};          ///< OUTPUT: selected orientation mode
  test::MockAxsObject m_axs;                              ///< axis used to constrain the test

  static std::vector<TestCases> s_testCases;              ///< definition of all good test cases

private: // methods

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Second test.
  /// @return S_OK, when the test was successful.
  HRESULT runAllTestCases();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test for the geometry part position interface.
  /// @return  S_OK, when the test was successful
  HRESULT geoOriInterfaceTest();

};

