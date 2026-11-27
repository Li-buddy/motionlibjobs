#pragma once

/// @file
///
/// This file is part of the motion library and defines the unit test for a job object for
/// detection and handling of singularities caused by the kinematics MCS transformation.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/T8Mvsw">https://inside-docupedia.bosch.com/confluence/x/T8Mvsw</a>
///
/// @copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"
#include "mockup_pool.h"
#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/base/interface/i_obj_factory.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/core/mockup/mock_axs_object.h"
#include "motion/core/mockup/mock_kin_object.h"
#include "motion/kinematics/common/obj_register.h"
#include "motion/kinematics/interface/i_orientation_interpolation.h"
#include "motion/kinematics/interface/orientation.h"
#include "motion/kinematics/interface/unit_quaternion.h"

#include <deque>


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
namespace test::JobObjKinSingularity::helper
{
  /// @brief This class implements a queue with default values
  /// @tparam DataT the datatype of the queue's elements
  template<typename DataT>
  class DataQueue
  {
  public:
    /// @brief Constructor
    /// @param[in] defaultValue the queues default value
    explicit DataQueue(const DataT& defaultValue): m_queue(), m_defaultValue(defaultValue)
    {}

    /// @brief pops and returns the first elements of the queue. If the queue is empty, returns the default value
    /// @return the former first element of the queue, or a copy to the default value if the queue was empty
    DataT next()
    {
      DataT result{};
      if (m_queue.empty())
      {
        result = m_defaultValue;
      }
      else
      {
        result = m_queue.front();
        m_queue.pop_front();
      }
      return result;
    }

    /// @brief sets the default value of the DataQueue
    // cppcheck-suppress functionStatic ; this updates the queue instance state
    void setDefaultValue(const DataT& value)
    {
      m_defaultValue = value;
    }

    /// @brief add a value to the back of the queue
    void addValue(const DataT& value)
    {
      m_queue.push_back(value);
    }

  private:
    std::deque<DataT> m_queue;    ///< the internally used std::deque
    DataT m_defaultValue;         ///< the default value of the DataQueue
  };

  /// @brief this class represents a DataQueue of result values for a mock object
  /// @tparam DataT the type of the result values
  template<typename DataT>
  class ResultValues
  {
  protected:
    /// @brief constructor
    /// @param defaultValue the default result
    explicit ResultValues(const DataT& defaultValue): m_queue(defaultValue), m_wasCalledAtLeastOnce(false)
    {}
  public:
    /// @brief destructor
    virtual ~ResultValues() = default;

    /// @brief pops and returns the next result. If the queue was empty returns the default value instead
    /// @return the former first element of the queue, or a copy to the default value if the queue was empty
    DataT nextResult()
    {
      m_wasCalledAtLeastOnce = true;
      return m_queue.next();
    }

    /// @brief adds a new value to the back of the result queue
    /// @param[in] value the value to add
    void addResultValue(const DataT& value)
    {
      m_queue.addValue(value);
    }

    /// @brief sets the default result
    /// @param[in] value the new default result
    void setDefaultResult(const DataT& value)
    {
      m_queue.setDefaultValue(value);
    }

    /// @brief checks if there was at least one call to nextResult
    /// @return true if nextResult was called at least once
    bool wasCalledAtLeastOnce() const
    {
      return m_wasCalledAtLeastOnce;
    }

  private:
    DataQueue<DataT> m_queue;         ///< the internally used DataQueue
    bool m_wasCalledAtLeastOnce;      ///< tracks whether the nextResult was called (true) or not (false)
  };

  /// @brief this class represents a DataQueue of output values for a mock object
  /// @tparam DataT the type of the output values
  template<typename DataT>
  class OutputValues
  {
  protected:
    /// @brief constructor
    /// @param defaultValue the default result
    explicit OutputValues(const DataT& defaultValue): m_queue(defaultValue)
    {}
  public:
    /// @brief destructor
    virtual ~OutputValues() = default;

    /// @brief pops and returns the next output. If the queue was empty returns the default value instead
    /// @return the former first element of the queue, or a copy to the default value if the queue was empty
    DataT nextOutput()
    {
      return m_queue.next();
    }

    /// @brief adds a new value to the back of the output queue
    /// @param[in] value the value to add
    void addOutputValue(const DataT& value)
    {
      m_queue.addValue(value);
    }

    /// @brief sets the default output
    /// @param[in] value the new default result
    void setDefaultOutput(const DataT& value)
    {
      m_queue.setDefaultValue(value);
    }

  private:
    DataQueue<DataT> m_queue;       ///< the internally used DataQueue
  };

  /// @brief this class represents a DataQueue of input values for a mock object
  /// @tparam DataT the type of the input values
  template<typename DataT>
  class InputValues
  {
  protected:
    /// @brief constructor
    /// @param defaultValue the default result
    explicit InputValues(const DataT& defaultValue): m_queue(defaultValue)
    {}
  public:
    /// @brief destructor
    virtual ~InputValues() = default;

    /// @brief pops and returns the next input. If the queue was empty returns the default value instead
    /// @return the former first element of the queue, or a copy to the default value if the queue was empty
    DataT nextInput()
    {
      return m_queue.next();
    }

    /// @brief adds a new value to the back of the input queue
    /// @param[in] value the value to add
    void addInputValue(const DataT& value)
    {
      m_queue.addValue(value);
    }

    /// @brief sets the default input
    /// @param[in] value the new default result
    void setDefaultInput(const DataT& value)
    {
      m_queue.setDefaultValue(value);
    }

  private:
    DataQueue<DataT> m_queue;       ///< the internally used DataQueue
  };

  /// @brief this is a helper class to implement mocked methods
  /// It has a queue for the possible ResultValues, OutputValues and InputValues
  /// @tparam ResultT the type of the result values
  /// @tparam OutputT the type of the output values
  /// @tparam InputT the type of the input values
  template<typename ResultT, typename OutputT, typename InputT>
  class MethodMockHelper
    : public ResultValues<ResultT>,
    public OutputValues<OutputT>,
    public InputValues<InputT>
  {
  public:
    /// @brief constructor
    /// @param[in] defaultResult the default result value
    /// @param[in] defaultOutput the default output value
    /// @param[in] defaultInput the default input value
    MethodMockHelper(const ResultT& defaultResult, const OutputT& defaultOutput, const InputT& defaultInput)
      : ResultValues<ResultT>(defaultResult),
      OutputValues<OutputT>(defaultOutput),
      InputValues<InputT>(defaultInput)
    {}
  };

  /// @brief explicit template specialization where the InputT is void
  /// @tparam ResultT the type of the result values
  /// @tparam OutputT the type of the output values
  template<typename ResultT, typename OutputT>
  class MethodMockHelper<ResultT, OutputT, void>
    : public ResultValues<ResultT>,
    public OutputValues<OutputT>
  {
  public:
    /// @brief constructor
    /// @param[in] defaultResult the default result value
    /// @param[in] defaultOutput the default output value
    MethodMockHelper(const ResultT& defaultResult, const OutputT& defaultOutput)
      : ResultValues<ResultT>(defaultResult),
      OutputValues<OutputT>(defaultOutput)
    {}
  };

  /// @brief explicit template specialization where the OutputT is void
  /// @tparam ResultT the type of the result values
  /// @tparam OutputT the type of the output values
  template<typename ResultT, typename InputT>
  class MethodMockHelper<ResultT, void, InputT>
    : public ResultValues<ResultT>,
    public InputValues<InputT>
  {
  public:
    /// @brief constructor
    /// @param[in] defaultResult the default result value
    /// @param[in] defaultInput the default input value
    MethodMockHelper(const ResultT& defaultResult, const InputT& defaultInput)
      : ResultValues<ResultT>(defaultResult),
      InputValues<InputT>(defaultInput)
    {}
  };
}

namespace test::JobObjKinSingularity::mockups::value_based
{
  /// @brief this class extends the MockCmdKin such that the MethodMockHelper can be used for runGeometryJobList and runFwdTrafoJobList
  class ValueBasedTestCmd : public test::MockCmdKin
  {
  public:
    /// @brief destructor
    ~ValueBasedTestCmd() noexcept override = default;


    motion::core::job::JobResult runGeometryJobList(double curIpolength) override;

    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override;


    helper::MethodMockHelper<motion::core::job::JobResult, std::array<double, motion::core::MAX_AXES_PER_KIN>, double> m_runGeometryJobListMock {motion::core::job::JobResult::STS_OK, std::array<double, motion::core::MAX_AXES_PER_KIN>{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, 0.0};  ///< helper to keep track of runGeometryJobList results, inputs and outputs
    helper::MethodMockHelper<motion::core::job::JobResult, motion::core::cmd::KinPose, motion::core::cmd::KinPose> m_runFwdTrafoJobListMock {motion::core::job::JobResult::STS_OK, {}, {}};             ///< helper to keep track of runFwdTrafoJobList results, inputs and outputs

    motion::core::KinematicsPos* m_geoPos {};       ///< pointer to the test's KinematicPos, to allow ValueBasedTestCmd to update axis values with the call to runGeometryJobList
  };

  /// @brief this class extends the MockGeometryReadWrite such that the MethodMockHelper can be used for getGeoKinPoseFromIpoParam, setGeoKinPoseStart, setGeoKinPoseEnd and getGeoIpoLength
  class ValueBasedGeoRW : public test::MockGeometryReadWrite
  {
  public:
    /// @brief destructor
    ~ValueBasedGeoRW() noexcept override = default;

    motion::core::job::JobResult getGeoKinPoseFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& kinPose, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override;

    ::motion::core::job::JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& newKinPose) override;
    ::motion::core::job::JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& newKinPose) override;

    ::motion::core::job::JobResult getGeoIpoLength(double& ipoLength) override;


    helper::MethodMockHelper<motion::core::job::JobResult, motion::core::cmd::KinPose, double> m_getGeoKinPoseFromIpoParamMock {motion::core::job::JobResult::STS_OK, {}, 0.0};   ///< helper to keep track of getGeoKinPoseFromIpoParam results, inputs and outputs
    helper::MethodMockHelper<motion::core::job::JobResult, void, motion::core::cmd::KinPose> m_setGeoKinPoseStartMock {motion::core::job::JobResult::STS_OK, {}};                 ///< helper to keep track of setGeoKinPoseStart results, inputs and outputs
    helper::MethodMockHelper<motion::core::job::JobResult, void, motion::core::cmd::KinPose> m_setGeoKinPoseEndMock {motion::core::job::JobResult::STS_OK, {}};                   ///< helper to keep track of setGeoKinPoseEnd results, inputs and outputs
    helper::MethodMockHelper<motion::core::job::JobResult, double, void> m_getGeoIpoLengthMock {motion::core::job::JobResult::STS_OK, 0.0};                                       ///< helper to keep track of getGeoIpoLength results and outputs
  };

  /// @brief this class extends the MockInsertCmdHelper such that the MethodMockHelper can be used for insertNewKinCmd
  class TestInsertCmdHelper : public test::MockInsertCmdHelper
  {
  public:
    motion::core::cmd::CmdResult insertNewKinCmd(const motion::core::cmd::ICmd* parentCmd, motion::core::cmd::kin::KinCmdType cmdType,
                                                 const motion::core::IContainer& cmdDataContainer, const motion::core::cmd::kin::IKinCmd** kinCmd = nullptr,
                                                 const motion::core::IGeometryReadWritePtr** pathGeometryInterface = nullptr,
                                                 const motion::core::job::SectionID sectId = motion::core::cmd::SECTION_ID_UNUSED,
                                                 bool setOtherParentID = false) override;

    motion::core::IGeometryReadWritePtr m_geoRWPtr;         ///< pointer to the mocked geometry interface of the new kin command
    helper::MethodMockHelper<motion::core::cmd::CmdResult, void, std::pair<motion::core::cmd::kin::KinCmdType, std::shared_ptr<motion::core::cmd::kin::KinCmdMoveDataEx>>> m_insertNewKinCmdMock {motion::core::cmd::CmdResult::STS_OK, std::make_pair<motion::core::cmd::kin::KinCmdType, std::shared_ptr<motion::core::cmd::kin::KinCmdMoveDataEx>>(motion::core::cmd::kin::KinCmdType::KIN_CMD_DUMMY, std::make_shared<motion::core::cmd::kin::KinCmdMoveDataEx>())};  ///< helper to keep track of setGeoKinPoseEnd results and inputs
  };

  /// @brief this class extends the MockSplitCmdHelper such that the MethodMockHelper can be used for splitKinCmd
  class TestSplitCmdHelper : public test::MockSplitCmdHelper
  {
  public:
    ::motion::core::cmd::CmdResult splitKinCmd(::motion::core::cmd::kin::IKinCmd& parentCmd, double ipoLengthSplitPos,
                                               ::motion::core::cmd::kin::IKinCmd** childCmd = nullptr,
                                               const ::motion::core::IGeometryReadWritePtr** childGeometryInterface = nullptr,
                                               const ::motion::core::job::SectionID sectId = ::motion::core::cmd::SECTION_ID_UNUSED, bool setOtherParentID = false) override;

    helper::MethodMockHelper<motion::core::cmd::CmdResult, void, double> m_splitKinCmdMock {motion::core::cmd::CmdResult::STS_OK, 0.0};  ///< helper to keep track of setGeoKinPoseEnd results and inputs
    test::MockCmdKin m_childCmd;   ///< the child command that is created by the splitKinCmd
  };
}

/// @brief Test class for the job object JobObjKinSingularity.
class TestJobObjKinSingularity final : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjKinSingularity() = default;
  /// @brief Destructor
  ~TestJobObjKinSingularity() noexcept override = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.KinSingularity");
  TEST_DECLARE_DESCRIPTION("Test of job object TestJobObjKinSingularity");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JK);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_KF);



  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest() override;

private:

  /// @brief Selection of test cases with KinAxsCfg (in testSingularityDetection())
  enum class KinAxsCfgCases
  {
    NULL_PTR,         ///< kinAxsCfg is not set (just a trace error)
    NO_MODULO_AXIS,   ///< kinAxsCfg is set, but the axis is no modulo axis
    MODULO_AXIS_100,  ///< kinAxsCfg is set and its a modulo axis with modulo value 100
    MODULO_AXIS_X     ///< 
  };

  /// @brief Mockup for a generated fake movement
  class TestCmd final : public test::MockCmdKin
  {
  public:

    /// @brief constructor
    TestCmd() = default;

    TestCmd(const TestCmd&) = delete;
    TestCmd(TestCmd&&) = delete;
    TestCmd& operator=(const TestCmd&) = delete;
    TestCmd& operator=(TestCmd&&) = delete;

    /// @brief destructor
    ~TestCmd() noexcept override = default;

    /// @brief mock implementation of runGeometryJobList
    motion::core::job::JobResult runGeometryJobList(double curIpolength) override;

    /// @brief mock implementation of runFwdTrafoJobList for tests
    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos, motion::core::cmd::CoordSys /*inCOS*/ = motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys /*outCOS*/ = motion::core::cmd::CoordSys::PCS) override;


    /// @brief initialize test-movement command
    void initialize();

    /// @brief returns the mock-ipo Length
    /// @return mocked Ipo-Length
    inline double getIpoLength() const
    {
      return m_ipoLength;
    }

    /// @brief helper-structure for plotting data. Contains an array of x-Values
    struct PlotValues
    {
      std::vector<double> data;
    };

    /// @brief helper-structure for plotting acs positions.
    struct PlotData
    {
      std::array<PlotValues, motion::core::MAX_AXES_PER_KIN>  acsValues;
      PlotValues ipoValues;
    };

    /// @brief calculates the axis-values for plotting in test output
    /// @param ipoDelta   the x-resolution
    /// @return axis-values in PlotData-Format
    PlotData calculateAcsPositionsForMovement(double ipoDelta);

    motion::core::KinematicsPos* m_geoPos {nullptr};   ///< position output of the geometry job list (for test)
    int m_numGeometryJoblistCalls = 0;                 ///< statistics for test output
    motion::core::job::JobResult m_geometryJLResult {motion::core::job::JobResult::STS_OK};   ///< result of the runGeometryJobList
  private:
    double m_ipoLength {};                             ///< mocked ipo length
  };

  struct SyntheticTestData
  {
    const wchar_t* m_name {};                         ///< name of the test case
    bool expectedSingularity = true;                  ///< expected a singularity to be detected?
    double m_expectedMinIpoPos = 0.0;                 ///< singularity is not allowed to be detect lower than this ipoPos
    double m_expectedMaxIpoPos = 1.0;                 ///< singularity is not allowed to be detect higher than this ipoPos
    bool m_plot = false;                              ///< plot Graphs?
    std::array<double, 3> m_expectedMinPos {};        ///< expected minimum of all cartesian coordinates
    std::array<double, 3> m_expectedMaxPos {};        ///< expected maximum of all cartesian coordinates
    uint32_t expectedMinMostDominantAxis {};          ///< minimum expected axis to move the most
    uint32_t expectedMaxMostDominantAxis {};          ///< maximum expected axis to move the most
    std::uint32_t m_expDetailCode {};                 ///< expected detail error code in case of an error
    KinAxsCfgCases m_kinAxsCfgCase {KinAxsCfgCases::NULL_PTR};  ///< Test cases for KinAxsCfg
  };

  /// @brief Mockup, in order to use fake axis names
  class MockKinCfgWithAxsNamesAndMeanings : public test::MockKinCfg
  {
  public:
    // @brief constructor
    explicit MockKinCfgWithAxsNamesAndMeanings(motion::core::cfg::KinAxsNames kinAxsNames = {}): m_kinAxsNames(kinAxsNames)
    {}

    /// @brief get the fake axis names
    motion::core::cfg::KinAxsNames getKinAxsNames(void) const override
    {
      return m_kinAxsNames;
    }

    /// @brief set fake axis names
    void setKinAxsNames(motion::core::cfg::KinAxsNames kinAxsNames)
    {
      m_kinAxsNames = kinAxsNames;
    }

    /// @brief get fake kin axis meaning
    const motion::core::KinAxsMeaning* getKinAxsMeaning(const std::string& axsName) const override
    {
      for (size_t i = 0; i < m_kinAxsNames.size(); i++)
      {
        if (m_kinAxsNames.at(i) == axsName && i < m_kinAxsMeanings.size())
        {
          return &m_kinAxsMeanings.at(i);
        }
      }
      return nullptr;
    }

    /// @brief set fake kin axis meanings
    void setKinAxsMeanings(const std::vector<motion::core::KinAxsMeaning>& kinAxsMeanings)
    {
      m_kinAxsMeanings = kinAxsMeanings;
    };
  private:
    motion::core::cfg::KinAxsNames m_kinAxsNames {};  ///< fake axis names
    std::vector<motion::core::KinAxsMeaning> m_kinAxsMeanings;
  };

  /// @brief Mockup, in order to use fake axis names
  class TestKinObject : public test::MockKinObject
  {
  public:
    // / @brief constructor
    explicit TestKinObject(motion::core::cfg::KinAxsNames kinAxsNames = {}): m_newKinCfg(kinAxsNames)
    {}

    /// @brief get the kinematics configuration
    motion::core::cfg::IKinCfg* getKinCfg() override
    {
      return &m_newKinCfg;
    }

    /// @brief set fake axis names
    void setKinAxsNames(motion::core::cfg::KinAxsNames kinAxsNames)
    {
      m_newKinCfg.setKinAxsNames(kinAxsNames);
    }

    /// @brief set fake kin axis meanings
    void setKinAxsMeanings(const std::vector<motion::core::KinAxsMeaning>& kinAxsMeanings)
    {
      m_newKinCfg.setKinAxsMeanings(kinAxsMeanings);
    };
  private:
    MockKinCfgWithAxsNamesAndMeanings m_newKinCfg {};  ///< fake kinematics configuration with fake axis names
  };

  /// @brief Mockup, in order to use fake kin poses
  class TestGeometryReadWrite : public test::MockGeometryReadWrite
  {
  public:
    /// @brief get fake kin pose from ipo param
    ::motion::core::job::JobResult getGeoKinPoseFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& kinPose, ::motion::core::job::PathReference /*ref = ::motion::core::job::PathReference::PATH_START*/) override
    {
      kinPose.m_pose.m_pos = ::motion::core::cmd::PositionT {ipoParam, 2 * ipoParam, 3 * ipoParam};
      return m_jobResult;
    }
  };

  /// @brief Test environment
  /// @tparam ValueBased changes the type of the IKinCmd and IGeometryReadWrite mock objects
  template<bool ValueBased>
  struct TestEnv
  {
    using TestMoveCmd = typename std::conditional_t<ValueBased, test::JobObjKinSingularity::mockups::value_based::ValueBasedTestCmd, TestCmd>;
    using TestGeoRW = typename std::conditional_t<ValueBased, test::JobObjKinSingularity::mockups::value_based::ValueBasedGeoRW, TestGeometryReadWrite>;
    motion::core::job::JobObjKinSingularity m_jobObjKinSing {};                            ///< test subject
    TestKinObject m_kinObj;                                                                ///< kinematics object (in which the job commands runs)
    test::MockDia* m_dia {nullptr};                                                        ///< pointer to the m_kinObj's MockDiagnosis
    motion::core::job::JobList m_prepJobList;                                              ///< preparation job list
    motion::core::job::JobDataHandler m_handler;                                           ///< job data handler (of the command)
    motion::core::KinematicsPos m_geoPos;                                                  ///< job data for kinematic positions
    test::MockCmdFrame m_cmdFrame;                                                         ///< the frame of the kinCmd
    TestMoveCmd m_cmd;                                                                     ///< dummy command
    TestGeoRW m_geoRW;                                                                     ///< mockup for the geometry interface
    TestGeoRW m_moveDirectGeoRW;                                                           ///< mockup for the move direct geometry interface
    test::JobObjKinSingularity::mockups::value_based::TestInsertCmdHelper  m_insCmdHlp;    ///< mockup for the insert command helper
    test::JobObjKinSingularity::mockups::value_based::TestSplitCmdHelper m_splitCmdHlp;    ///< mockup for the split command helper

    motion::core::IObjPtr m_iObjPtr {&m_kinObj};                                           ///< JobData: motion object
    motion::core::IGeometryReadWritePtr m_iGeoIfPtr {&m_geoRW};                            ///< JobData: geometry interface for start and end position
    motion::core::ICmdPtr m_iCmd {&m_cmd};                                                 ///< JobData: pointer to the command
    motion::core::IInsertCmdHelperPtr m_insCmdHlpPtr {&m_insCmdHlp};                       ///< JobData: interface of the insert command helper
    motion::core::ISplitCmdHelperPtr m_splitCmdHlpPtr {&m_splitCmdHlp};                    ///< JobData: interface of the split command helper
    motion::core::KinAxsCfg m_axsCfg {{nullptr}};                                          ///< JobData: axis configurations (can be set by test case)
    motion::core::ObjKinCfg m_kinCfg {m_kinObj.getKinCfg()};                               ///< JobData: kinematics configurations (can be set by test case)

    explicit TestEnv(TestJobObjKinSingularity* test);

    /// @brief Destructor to cleanup
    ~TestEnv();
  };
private: //data
  static const std::vector<SyntheticTestData> s_testData;              ///< test data

private: // methods

  /// @brief Test some failing calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testErrors();

  /// @brief Test some misc method calls.
  /// @return                 S_OK, when the test was successful.
  HRESULT testMisc();

  /// @brief Test the singularity detection
  /// @return                 S_OK, when the test was successful.
  HRESULT testSingularityDetection();

  /// @brief Test that no singularity is detected when EPS is configured to 0
  /// @return                 S_OK, when the test was successful.
  HRESULT testSingularityDetectionNoDetectionForEpsZero();

  /// @brief Test the singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity();

  /// @brief Test for suppressSingularityDetection functionality
  /// @return  S_OK, when the test was successful
  HRESULT testSuppressSingularityDetection();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_SingularityHandlingDisabled();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_NoSingularity();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_DoNotHandle();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_IpoPrecision_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_GetGeoIpoLength_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_findMaxDeviation_runGeometryJobList_failure1();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_findMaxDeviation_runGeometryJobList_failure2();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_findMaxDeviation_getGeoKinPoseFromIpoParam_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_findMaxDeviation_runFwdTrafoJobList_GENERAL_ERROR();

  /// @brief Testcase for singularity handling
 /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_findMaxDeviation_runFwdTrafoJobList_POS_LIMIT_EXCEEDED();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_getGeoKinPoseFromIpoParam_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_getAcsPosAtIpo_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_splitKinCmd_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_setGeoKinPoseEnd_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_insertNewKinCmd_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_maxDeviation_failure();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_maxDeviation_success();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_endWithMoveLin();

  /// @brief Testcase for singularity handling
  /// @return                 S_OK, when the test was successful.
  HRESULT testHandleSingularity_endWithMoveDirect();

  /// @brief Testcase for GeoJobListHelper::callGeoJobList()
  /// @return                 S_OK, when the test was successful.
  HRESULT testGeoJobListHelperCallGeoJobList();

  /// @brief Testcase for singularity detection in which function getGeoIpoLength has an error
  /// @return                 S_OK, when the test was successful.
  HRESULT testSingularityDetection_GetGeoIpoLength_failure();
};

