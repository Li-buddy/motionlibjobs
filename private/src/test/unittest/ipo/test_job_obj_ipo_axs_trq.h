#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the unit test for a job object for
/// the axis torque interpolator (torque operation mode is required) when torque cmd is active
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <vector>
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"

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
namespace motion
{
  namespace core
  {
    namespace job
    {
      class JobDataHandler;
      class JobList;
    }
    namespace ipo
    {
      class JobObjIpoAxs;
    }
  }
}
namespace test
{
  class MockAxsObject;
}



// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------

/// @brief Test for interpolator JobObject for axis command torque.
class TestJobObjIpoAxsTrq : public xTST_Test2
{
public:
  /// Destructor
  virtual ~TestJobObjIpoAxsTrq() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.IpoAxsTrq");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjIpoAxsTrq");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_DS);
  //TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_ML);

  /// @brief   main test function
  /// @return  S_OK, when the test was successful
  HRESULT doTest();

private: // types

  /// @brief Mockup for IIpo to set the internal IIpoIVAJ
  class TestIIpo : public test::MockIIpo
  {
  public:
    ~TestIIpo() noexcept = default;
    void setActCmdVelocity(double vel) final
    {
      m_velCmdAct = vel;
    };
    double getActCmdVelocity() const final
    {
      return m_velCmdAct;
    };
    void setCmdMaxVelocity(double vel) final
    {
      m_velCmdMax = vel;
    };
    double getCmdMaxVelocity() const final
    {
      return m_velCmdMax;
    };
  private:
    double m_velCmdAct {}; ///< command actual velocity
    double m_velCmdMax {}; ///< command max velocity
  };

  /// @brief Data of a single override change
  struct OvrChange
  {
    std::uint32_t m_cycle;                         ///< cycle in which the override change happens
    double m_velOvr;                          ///< new velocity override
  };

  /// @brief Data of a single test case
  struct TestCase
  {
    const wchar_t* m_name;                    ///< name of the test case
    double m_targetTrq;                       ///< target torque
    double m_torqueRampLimit;                 ///< torque ramp limit
    double m_torqueVelMax;                    ///< velocity limit for drive
    double m_startTrq;                        ///< initial torque
    double m_startTrqRamp;                    ///< initial torque ramp
    double m_startTrqRampD1;                  ///< initial torque ramp acceleration
    std::vector<OvrChange> m_ovrChange;       ///< override changes
    bool m_plot;                              ///< plot trajectories
    bool m_distToTargetChangeAtOvr {false};   ///< do we expect a direction change of the distToTarget at the first override change
  };

  /// @brief test case structure for tests with drive-sls
  struct TestCasesDriveSLS
  {
    const wchar_t* m_name {};     ///< Name of the test case
    double m_velDriveSLS {};      ///< given driveSLS velocity
    motion::core::DriveSafetyOperationMode m_opModeDriveSLS {}; ///< drive safety operation mode
    double m_velCmdMax {};        ///< given velocity limit for cmd
    double velActCmdExp {};       ///< expected act cmd velocity
  };

  /// @brief Test environment for JobObject tests 
  struct TestEnv
  {
    test::MockAxsObject m_axsObj;                       ///< axis object
    test::MockCmdAxs m_cmd;                             ///< own command
    test::MockJobListRun m_jlPrep;                      ///< preparation joblist
    test::MockJobListRun m_jlPreExec;                   ///< preexecution joblist
    test::MockJobListRun m_jlExec;                      ///< execution joblist

    // Inputs for the JobObject
    motion::core::TargetIpoTorque m_targetTrq;          ///< input jobData: target torque
    motion::core::TorqueRampLimit m_torqueRampLimit;    ///< input jobData: target torque
    motion::core::cmd::DynamicLimits m_dynLim;          ///< input jobData: dynamic limits
    motion::core::ICmdPtr m_iCmdPtr;                    ///< input jobData: cmd pointer
    motion::core::ObjAxsData m_axsData;                 ///< input jobData: axis data pointer
    motion::core::ObjAxsCfg m_axsCfg;                   ///< input jobData: axis cfg pointer
    motion::core::IObjPtr m_iObjPtr;                    ///< input jobData: axis object pointer

    // Outputs of the JobObject
    const motion::core::IpoAxsTrq* m_ipoTrq {};         ///< output jobData: interpolated torque
    const motion::core::TorqueVelLimit* m_ipoMaxVel {}; ///< output jobdata: maximum torque velocity limit
    const motion::core::InterpolatedTime* m_ipoTime {}; ///< output jobData: interpolated time

    std::vector<double> m_trq;                          ///< log torque output here
    std::vector<double> m_maxVel;                       ///< log maximum velocty output here
    std::vector<double> m_time;                         ///< log interpolated time outputs here
    std::vector<double> m_timeFromStart;                ///< log time from start outputs here
    std::vector<double> m_timeToTarget;                 ///< log time to target outputs here
    std::vector<double> m_distFromStart;                ///< log distance from start outputs here
    std::vector<double> m_distToTarget;                 ///< log distance to target outputs here

    /// @brief Constructor
    explicit TestEnv(const TestCase& testCase);

    /// @brief Register all stuff for the given JobObject
    /// @param[in] test   pointer to the test for log output
    /// @param[in] jo     JobObject, that should register inputs, outputs and jobs
    /// @return   S_OK, when successful
    HRESULT registerAll(TestJobObjIpoAxsTrq* test, motion::core::job::IJobObject& jo);

    /// @brief log all data of a single execution cycle (to be called after running the execution jobs)
    void logExecutionCycle();
  };

private: // methods

  /// @brief Test that MOTION_CMD CmdFrameFlag is set after preexecution.
  /// @return  S_OK, when the test was successful
  HRESULT testMotionCmdFlag();

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Tests for normal calculation.
  /// @return  S_OK, when the test was successful
  HRESULT calcTests();

  //! @brief Test reaction of sls velocity and mode
  //! @return S_OK, when the test was successful.
  HRESULT testSLS();

  /// @brief Test for normal calculation.
  /// @param[in]  testCase    the test case
  /// @return  S_OK, when the test was successful
  HRESULT doCalcTest(const TestCase& testCase);


  /// @brief Check the results of the test case
  /// @param[in]  testCase    the test case
  /// @param[in]  env         the test envorinment
  /// @return  S_OK, when the test was successful
  HRESULT checkTestResults(const TestCase& testCase, const TestEnv& env);

  /// @brief Check the results of the test case regarding the additional ipo data
  /// @param[in]  testCase    the test case
  /// @param[in]  env         the test envorinment
  /// @return  S_OK, when the test was successful
  HRESULT checkTestResultsAddIpoData(const TestCase& testCase, const TestEnv& env);

  /// @brief Check vector for a constant value regarding to an epsilon
  /// @param[in] data         the test vector
  /// @param[in] value        expected constant value
  /// @param[in] eps          +/- epsilon range
  /// return S_OK, when all data elements equal to 'value' (+/- eps)
  HRESULT checkVectorConst(const std::vector<double>& data, double value, double eps);

  /// @brief Check vector for compliance with corresponding limit value
  /// @param[in] data         the test vector
  /// @param[in] posLim       limit value in positive direction
  /// @param[in] negLim       limit value in negative direction
  /// return S_OK, when all data elements are less than or equal to the corresponding limit
  HRESULT checkVectorPosOrNegLimit(const std::vector<double>& data, double posLim, double negLim);

private: // data

  static const std::vector<TestCase> s_testCases;                                                                   ///< all test cases
  static const std::vector<TestCasesDriveSLS> s_testCasesDriveSLS;                                                  ///< test cases for tests with drive SLS
  static inline const motion::core::cmd::DynamicLimitsT s_dynLim {10000.0, 200.0, 200.0, 0.0, 0.0};                 ///< dynamic limits for the jobObject
  static inline const motion::core::cfg::AxsLimT s_axsLim {-1.5, 1.5, 10000.0, 10000.0, 200.0, 200.0, 0.0, 0.0, 0.0, 0.0, 2100.0, 2200.0};    ///< configured axis limits
  static inline const double s_axsModulo {100.0};                                                                   ///< modulo range of the axis for modulo test cases

};

