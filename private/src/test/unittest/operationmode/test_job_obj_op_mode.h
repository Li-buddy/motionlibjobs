#pragma once

/// @file
///
/// This file is part of the motion library and defines the test for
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
#include <cstddef>

#include "xTST_Test.h"
#include "operationmode/job_obj_op_mode.h"

#include "mockup_pool.h"
#include "motion/core/mockup/mock_axisprofile_adapter.h"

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

class TestCmdAxs : public test::MockCmdAxs
{
public:
  /// @brief constructor
  /// @param[in] type      Type of axis command.
  /// @param[in] buffered  Whether or not this command is buffered.
  explicit TestCmdAxs(motion::core::cmd::axs::AxsCmdType type, bool buffered = false): MockCmdAxs(type, buffered)  {}
  /// @brief destructor
  virtual ~TestCmdAxs() noexcept = default;
  /// @brief setter for axis command type
  /// @param[in] type   axis command type
  void setType(motion::core::cmd::axs::AxsCmdType type) {m_cmdType=type;}
};
  /// @brief Test class for the oepration mode switch job object.
class TestJobObjOpMode : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjOpMode() = default;
  /// @brief Destructor
  virtual ~TestJobObjOpMode() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.OperationMode");
  TEST_DECLARE_DESCRIPTION("Test of operation mode job object");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_RAK);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_);

  /// @brief   main test, calls sub-test functions.
  /// @return  S_OK, when the test was successful.
  HRESULT doTest();

private: // types

  /// @brief Data of a single test case
  struct TestCase
  {
    const wchar_t* m_name {};                              ///< name of the test case
    motion::core::MotionAxsOperationMode m_startOpMode {}; ///< start operation mode
    motion::core::MotionAxsOperationMode m_endOpMode {};   ///< end operation mode
  };

  /// @brief Interface of the (generic) capability manager
  class TestMockCapabilityMgr : public test::MockCapabilityMgr
  {
    public:

      /// @brief Destructor
      virtual ~TestMockCapabilityMgr() noexcept = default;
      const ::motion::core::CapabilityError* readTableElement(::motion::core::AxsCapability function) const override
      {
        return getCapaDiag(function);
      }
      const ::motion::core::CapabilityError* readTableElement(::motion::core::AxsCapability function, std::size_t& cnt) const override
      {
        cnt = getCapaCount(function); return getCapaDiag(function);
      }

      /// @brief set a result for the isAvailable() and the countAvailable() axis function
      /// @param[in] function         axis specific capability function which is 
      /// @param[in] detailCode       detail code for the error OR set to 0 for returning a success
      /// @param[in] addInfo          (OPTIONAL) additional info for the error
      /// @prarm[in] cnt              capability counter
      void setResultAxsFunction(::motion::core::AxsCapability function, std::uint32_t detailCode, const std::string& addInfo = "", std::size_t cnt = 1)
      {
        auto iter = m_capability.find(function);
        if (iter == m_capability.end())
        {
          m_capability.insert(std::pair<::motion::core::AxsCapability, std::pair<std::size_t, ::motion::core::CapabilityError>>(function, {cnt, {detailCode, addInfo, 0}}));
          return;
        }
        iter->second.first = cnt;
        iter->second.second = {detailCode, addInfo, 0};
      }
      /// @brief remove capabilities from axis
      void clearCapabilities() { m_capability.clear(); }

    private: // methods
      /// @brief Axis function specific capability diagnosis lookup 
      /// @param[in] function  axis capability 
      /// @return capability diagnosis 
      const ::motion::core::CapabilityError* getCapaDiag(::motion::core::AxsCapability function) const
      {
        return m_capability.size() == 0 ? test::MockCapabilityMgr::readTableElement(function) : m_capability.find(function)->second.second.m_detailDiag == 0 ? nullptr : &m_capability.find(function)->second.second;
      }
      /// @brief Axis function specific capability count lookup
      /// @param[in] function  axis capability 
      /// @return capability count 
      std::size_t getCapaCount(::motion::core::AxsCapability function) const
      {
        size_t cnt; return m_capability.size() == 0 ? test::MockCapabilityMgr::readTableElement(function, cnt), cnt : m_capability.find(function)->second.first;
      }
    private: // data
      std::map<::motion::core::AxsCapability, std::pair<std::size_t, ::motion::core::CapabilityError>> m_capability; ///< map with different capabilities
      std::size_t m_cnt {3};                                  ///< some value for count
  };

  class TestAxisObject : public test::MockAxsObject
  {
  public:
    /// @brief Constructor
    TestAxisObject() = default;
    /// @brief Destructor
    virtual ~TestAxisObject() noexcept = default;

    /// @brief mockup for extrapolationOpModeSwitch
    /// @param init 
    /// @return simulated result
    motion::core::ObjectResult extrapolateOpModeSwitch(bool init) override
    {
      ++m_extrapolationInitCallCount;
      m_lastExtrapolationInitValue = init;
      return m_result;
    }
    /// @brief setter for return code
    /// @param[in] result return code
    void setObjectResult(motion::core::ObjectResult result)
    {
      m_result = result;
    }
    std::size_t getExtrapolationInitCallCount() const
    {
      return m_extrapolationInitCallCount;
    }
    bool getLastExtrapolationInitValue() const
    {
      return m_lastExtrapolationInitValue;
    }
    /// @brief get test capability manager interface
    /// @return capability manager interface
    const ::motion::core::ICapabilityMgr* getCapabilityMgr() const override
    {
      return &m_capMgr;
    }
    /// @brief get test capability manager instance
    /// @return capability manager instance
    TestMockCapabilityMgr* getCapabilityMgr()
    {
      return &m_capMgr;
    }

  private:
    TestMockCapabilityMgr m_capMgr;
    motion::core::ObjectResult m_result {motion::core::ObjectResult::STS_OK}; ///< return code 
    std::size_t m_extrapolationInitCallCount {0}; ///< number of operation-mode extrapolations
    bool m_lastExtrapolationInitValue {false}; ///< init argument from the latest extrapolation
  };

  class TestAxisprofileAdapter : public test::MockAxisProfileAdapter
  {
    public:
      /// @brief Constructor
      TestAxisprofileAdapter() = default;
      /// @brief Destructor
      virtual ~TestAxisprofileAdapter() noexcept = default;

      motion::core::ObjectResult setAndCheckOperationMode(motion::core::MotionAxsOperationMode operationMode)
      {
        m_commandedOpMode = operationMode;
        m_lastCmdOperationMode = operationMode;
        return m_returnValue;
      }
      motion::core::MotionAxsOperationMode getMotionOperationMode()
      {
        return m_returnOpMode;
      }
      const IAxisProfileC* getProfile() const
      {
        if(m_returnProfile)
        {
          return m_defaultProfile.m_mockProfileShared.get();
        }
        else
        {
          return nullptr;
        }

      }


    public: // data
      motion::core::MotionAxsOperationMode m_returnOpMode = motion::core::MotionAxsOperationMode::POSITIONING;
      motion::core::MotionAxsOperationMode m_commandedOpMode = motion::core::MotionAxsOperationMode::UNDEFINED;

      bool m_returnProfile = true;
  };

private: // methods

  /// @brief do some test cases, that result in errors
  /// @return  S_OK, when the test was successful.
  HRESULT doErrorTests( );

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT doSimpleTest();

  /// @brief execute testcases that switch the operation mode
  /// @return  S_OK, when the test was successful.
  HRESULT doOpModeSwitchTests();

  /// @brief execute testcases that switch the operation mode
  /// @param startOpMode         the operating mode from which the switch is made
  /// @param endOpMode           the operating mode to which the switch is made
  /// @param axisprofileAdapter  reference to the axisprofile adapter
  /// @param targetOpMode        target operation mode of the command for the axis
  /// @param preExecJobList      reference to the joblist
  /// @param axsObject           reference to the axis object
  /// @param dia                 diagnosis interface
  void doOpModeSwitchTest(motion::core::MotionAxsOperationMode startOpMode, motion::core::MotionAxsOperationMode endOpMode, TestJobObjOpMode::TestAxisprofileAdapter& axisprofileAdapter, motion::core::TargetAxisOperationMode& targetOpMode, motion::core::job::JobList& preExecJobList, TestJobObjOpMode::TestAxisObject& axsObject, motion::core::dia::IDia* dia);

private: // data

  static const std::vector<TestCase> s_testCases; ///< all test cases
  static const std::vector<TestCase> s_testCasesNonCyclic; ///< all non cyclic test cases
};

