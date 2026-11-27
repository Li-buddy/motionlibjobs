#pragma once

///
/// @brief Unit tests for JobObjKinReEntry
///
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "stdafx.h"
#include "xTST_Test.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/base/interface/i_obj_factory.h"
#include "motion/core/mockup/mock_kin_reentry_data.h"
#include "motion/jobs/mockup/mock_geometry_read_write.h"
#include "mockup_pool.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      class JobObjKinReEntry;
      class IJobDataHandler;
      class IJobList;
    }
  }
}

// ---------------------------------------------------------------------------
// Test Geometry Mockup
// ---------------------------------------------------------------------------
class TestGeometryMock : public test::MockGeometryReadWrite
{
public:
  TestGeometryMock() = default;
  virtual ~TestGeometryMock() noexcept = default;
  ::motion::core::job::JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& newKinPose) override {    m_endPose = newKinPose; return m_jobResult;}
  ::motion::core::job::JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& kinPose) const override {  kinPose = m_endPose; return m_jobResult;}
  ::motion::core::job::JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& newKinPose) override {    m_startPose = newKinPose; return m_jobResult;}
  ::motion::core::job::JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& kinPose) const override {  kinPose = m_startPose; return m_jobResult;}
  ::motion::core::job::JobResult getGeoKinPoseFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& kinPose, ::motion::core::job::PathReference ref = ::motion::core::job::PathReference::PATH_START) override
  {
    kinPose = (ref == ::motion::core::job::PathReference::PATH_START)? m_startPose:m_endPose;
    if (ipoParam<1.0)
    {
      kinPose.m_pose.m_pos = m_startPose.m_pose.m_pos + ipoParam*(m_endPose.m_pose.m_pos - m_startPose.m_pose.m_pos);
    }
    return m_jobResult;
  }
  private:
    ::motion::core::cmd::KinPose m_endPose;
    ::motion::core::cmd::KinPose m_startPose;
    double m_ipoLength {0.0};
};

// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------
/// @brief Test class for the job object JobObjKinReEntry.
class TestJobObjKinReEntry : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjKinReEntry() = default;
  /// @brief Destructor
  virtual ~TestJobObjKinReEntry() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.JobObjKinReEntry");
  TEST_DECLARE_DESCRIPTION("Test of job object JobObjKinReEntry");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_DS);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_LM);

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

  /// @brief Mockup for ReEntry command
  class MockCmdKinExt : public test::MockCmdKin
  {
  public:
    MockCmdKinExt(): test::MockCmdKin(motion::core::cmd::kin::KinCmdType::KIN_CMD_REENTRY)
    {
    }
    virtual ~MockCmdKinExt() = default;
  };

private: // methods

  /// @brief Test some failing register calls.
  /// @return S_OK, when the test was successful.
  HRESULT testRegisterFails();

  /// @brief Test for simple things.
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Test the addJobsToJoblist method.
  /// @return  S_OK, when the test was successful
  HRESULT testAddJobsToJoblist();

  /// @brief Test the determineTargetPos method with different approach points.
  /// @return  S_OK, when the test was successful
  HRESULT testDetermineTargetPos();

  /// @brief Test the prepareReEntry method with various states.
  /// @return  S_OK, when the test was successful
  HRESULT testPrepareReEntry();

  /// @brief Test prepareTargetPos behavior for different background thread states.
  /// @return S_OK, when the test was successful
  HRESULT testPrepareTargetPosThreadStates();

  /// @brief Test the take over limits method.
  /// @return  S_OK, when the test was successful
  HRESULT testTakeOverLimits();

private: // data

  motion::core::job::IJobDataHandler* m_handler {};                   ///< data handler
  motion::core::job::IJobList* m_list {};                             ///< job list
  std::unique_ptr<motion::core::IObjFactory> m_objFactory;            ///< object factory for job list and job data handler
  MockCmdKinExt m_cmd;                                                ///< some dummy command
  test::MockKinObject m_kinObj;                                       ///< kinematics object
  TestGeometryMock m_mockGeometry;                                    ///< mock geometry interface

  motion::core::IObjPtr m_objPtr {&m_kinObj};                         ///< (OUTPUT) JobData for the object
  motion::core::ICmdPtr m_cmdPtr {&m_cmd};                            ///< (OUTPUT) JobData for the command
  motion::core::cmd::kin::KinCmdReentryData m_cmdData;                ///< (OUTPUT) JobData of the re-entry command
  motion::core::ObjKinData m_kinData;                                 ///< (OUTPUT) kinematics data
  motion::core::ObjKinCfg m_kinCfg;                                   ///< (OUTPUT) kinematics configuration
  motion::core::IGeometryReadWritePtr m_iGeoIfPtr;                    ///< (OUTPUT) geometry interface pointer
  motion::core::cmd::DynamicLimits m_cmdDynamicLimits;                ///< (OUTPUT) dynamic limits
};
