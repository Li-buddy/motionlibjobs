#include "stdafx.h"
#include "test_job_obj_ipo_axs.h"
#include <cmath>

#include "motion/jobs/defines/axs_cmd_data_defs.h"

#include "job/job_datahandler.h"
#include "job/job_list.h"

#include "motion/jobs/defines/job_statusdefs.h"

#include "ipo/job_obj_ipo_axs.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"

#include "motion/jobs/mockup/mock_cmd_axs.h"
#include "motion/core/mockup/mock_axs_object.h"

#include "motion/test/string_helper.h"
#include "motion/base/defines/math_defs.h"

#include "motion/math/interface/i_ipo.h"
#include "motion/math/defines/ipo_statusdefs.h"


#include "motion/jobs/interface/i_job_list.h"

REGISTER_TEST(TestJobObjIpoAxs);
REGISTER_TEST_TO_GROUP(TestJobObjIpoAxs, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjIpoAxs, AutoTest);


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Constructor/Destructor
using namespace motion::core;

const std::vector<TestJobObjIpoAxs::TestCasesDriveSLS> TestJobObjIpoAxs::s_testCasesDriveSLS {
  //name                                                      velSLS    opModeSLS                                                           velCmdMax   velActCmdExp
  {L"1. Lower SLS velocity set but SOM_NORMAL_MODE",          0.2,      ::motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE,          1.0,        1.0},
  {L"2. Lower SLS velocity set and SOM_SAFE_LIMITED_SPEED",   0.2,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,   1.0,        0.2},
  {L"3. Higher SLS velocity set and SOM_SAFE_LIMITED_SPEED",  3.0,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_LIMITED_SPEED,   1.0,        1.0},
  {L"4. SLS velocity set and SOM_SAFE_HOLD",                  2.0,      ::motion::core::DriveSafetyOperationMode::SOM_SAFE_HOLD,            1.0,        0.0},
};

HRESULT TestJobObjIpoAxs::doInit()
{
  delete m_list;
  m_list = new job::JobList();
  delete m_axsObject;
  m_axsObject = new test::MockAxsObject();
  m_axsObject->getAxsCfg()->setLim({-1000.0, 1000.0, 1000.0, 1000.0, 2000.0, 2000.0, 0.0, 0.0});
  return S_OK;
}

HRESULT TestJobObjIpoAxs::doEnd()
{
  delete m_list;
  m_list = nullptr;
  m_ipoJobObject = nullptr; // must be deleted in test because of local variable dummyCmd
  delete m_axsObject;
  m_axsObject = nullptr;
  return S_OK;
}



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test

HRESULT TestJobObjIpoAxs::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObjIpoAxs Test -------</b></BLUE>\n");

  res |= testRegisterFails();
  res |= simpleTest();
  res |= testSLS();
  res |= testMotionCmdFlag();
  
  LOG_TEST_FAILED(testMoveAxis(false, false, false), L"Error in testMoveAxis function");
  
  LOG_TEST_FAILED(testMoveAxis(false, true, false), L"Error in testMoveAxis function");
  
  LOG_TEST_FAILED(testMoveAxis(true, false, false), L"Error in testMoveAxis (with override) function");
  
  LOG_TEST_FAILED(testMoveAxis(true, true, false), L"Error in testMoveAxis (with override) function");
  
  log(L"\n<BLUE><b>------- JobObjIpoAxs Test using IpoVAJ-------</b></BLUE>\n");
  
  LOG_TEST_FAILED(testMoveAxis(false, false, true), L"Error in testMoveAxis function");
  
  LOG_TEST_FAILED(testMoveAxis(false, true, true), L"Error in testMoveAxis function");
  
  LOG_TEST_FAILED(testMoveAxis(true, false, true), L"Error in testMoveAxis (with override) function");
  
  LOG_TEST_FAILED(testMoveAxis(true, true, true), L"Error in testMoveAxis (with override) function");
  LOG_TEST_FAILED(testDynamicLimitHelper(9.0, {0.01,2000.0,2000.0,100000.0,100000.0,0.0,0.0}), L"Error in testDynamicLimitHelper function");

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjIpoAxs::runMotionCmdFlagCase(const wchar_t* caseName, double cmdPos, bool expectedFlag)
{
  log(L"\n\t%ls (targetIpoDistance=%.0f, expected flag=%ls)", caseName, cmdPos, expectedFlag ? L"true" : L"false");

  std::unique_ptr<motion::core::job::IJobList> jobList = std::make_unique<test::MockJobList>();

  test::MockCmdAxs dummyCmd(cmd::axs::AxsCmdType::AXS_CMD_POS_ABS);
  test::MockCmdFrame cmdFrame(&dummyCmd);
  m_axsObject->registerObjInterfacesForTest(&dummyCmd, "TestJobObjIpoAxs::testMotionCmdFlag()");

  // Register data required by registerInputs; only m_targetIpoDistance value affects the flag.
  cmd::DynamicLimits dynamicLimits;
  cmd::CmdAxisPosition cmdAxisPositionAbs;
  LOG_TEST_FAILED(cmd::DynamicLimits::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "testMotionCmdFlag", &dynamicLimits),
                  L"\nError registering DynamicLimits!");
  LOG_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_targetPosReady, "testMotionCmdFlag", &cmdAxisPositionAbs),
                  L"\nError registering CmdAxisPosition!");
  LOG_TEST_FAILED(TargetIpoDistance::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_preExec, "testMotionCmdFlag", &m_targetIpoDistance),
                  L"\nError registering TargetIpoDistance!");

  auto ipoJobObject = std::make_unique<ipo::JobObjIpoAxs>();
  ipoJobObject->addJobsToJoblist(jobList.get(), job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION);
  LOG_TEST_FAILED(ipoJobObject->registerOutputs(dummyCmd.getJobDataHandler()), L"\nError registering IpoAxs outputs!");
  LOG_TEST_FAILED(ipoJobObject->registerInputs(dummyCmd.getJobDataHandler()), L"\nError registering IpoAxs inputs!");

  m_axsObject->getData()->setIpoPos(0.0);
  m_targetIpoDistance.set(cmdPos);
  dynamicLimits.set({150.0, 200.0, 50.0, 0.0, 0.0});

  LOG_TEST_FAILED(ipoJobObject->prepare(), L"\nError in prepare()!");

  const bool actualFlag = dummyCmd.getFrame()->getCmdFrameFlag(cmd::CmdFrameFlags::MOTION_CMD);
  LOG_TEST_RESULT(actualFlag, L"\nMOTION_CMD flag value does not match expectation after prepare()!", expectedFlag);
  return (actualFlag == expectedFlag) ? S_OK : E_FAIL;
}

HRESULT TestJobObjIpoAxs::testMotionCmdFlag()
{
  log(L"\n<b>------- Test MOTION_CMD CmdFrameFlag -------</b>");
  HRESULT result = S_OK;

  result |= runMotionCmdFlagCase(L"Case 1: non-zero TargetIpoDistance (500) → flag expected true",  500.0, true);
  result |= runMotionCmdFlagCase(L"Case 2: zero TargetIpoDistance (0) → flag expected false",         0.0, false);

  log(L"\n");
  return result;
}

HRESULT TestJobObjIpoAxs::testRegisterFails()
{
  HRESULT res = S_OK;
  ipo::JobObjIpoAxs ipoAxs;

  log(L"\n------- Test some error handling ---------\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipoAxs.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(ipoAxs.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(ipoAxs.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipoAxs.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(ipoAxs.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    job::JobDataHandler handler;

    log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    TargetIpoDistance targetIpoDistance;
    RETURN_TEST_FAILED(TargetIpoDistance::registerPublish(&handler, &job::SectionNameList::g_preExec, "TestJobObjIpoAxs (not really written)", &targetIpoDistance), L"\nCan't register output TargetIpoDistance");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    cmd::CmdAxisPosition cmdAxisPosition;
    RETURN_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(&handler, &job::SectionNameList::g_targetPosReady, "TestJobObjIpoAxs (not really written)", &cmdAxisPosition), L"\nCan't register output CmdAxisPosition");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    cmd::DynamicLimits dynamicLimits;
    RETURN_TEST_FAILED(cmd::DynamicLimits::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs (not really written)", &dynamicLimits), L"\nCan't register output DynamicLimits");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    ICmdPtr cmdPtr;
    RETURN_TEST_FAILED(ICmdPtr::registerPublish(&handler, &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs (not really written)", &cmdPtr), L"\nCan't register output ICmdPtr");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    ObjAxsData objAxsData;
    RETURN_TEST_FAILED(ObjAxsData::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjIpoAxs (not really written)", &objAxsData), L"\nCan't register output ObjAxsData");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    ObjAxsCfg objAxsCfg;
    RETURN_TEST_FAILED(ObjAxsCfg::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjIpoAxs (not really written)", &objAxsCfg), L"\nCan't register output ObjAxsCfg");
    log(L"\nTry run registerInputs() with only some outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    IObjPtr iObjPtr;
    RETURN_TEST_FAILED(IObjPtr::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjIpoAxs (not really written)", &iObjPtr), L"\nCan't register output IObjPtr");

    log(L"\nTry run registerInputs() with all outputs defined (should return STS_OK)...");
    LOG_TEST_RESULT(ipoAxs.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  {
    // register outputs test cases
    {
      job::JobDataHandler handler;
      InterpolatedTime interpolatedTime;
      RETURN_TEST_FAILED(InterpolatedTime::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjIpoAxs (not really written)", &interpolatedTime), L"\nCan't register output InterpolatedTime");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(ipoAxs.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);
    }

    {
      job::JobDataHandler handler;
      IpoAxsJrk ipoAxsJrk;
      RETURN_TEST_FAILED(IpoAxsJrk::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjIpoAxs (not really written)", &ipoAxsJrk), L"\nCan't register output IpoAxsJrk");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(ipoAxs.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);
    }

    {
      job::JobDataHandler handler;
      IpoAxsAcc ipoAxsAcc;
      RETURN_TEST_FAILED(IpoAxsAcc::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjIpoAxs (not really written)", &ipoAxsAcc), L"\nCan't register output IpoAxsAcc");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(ipoAxs.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);
    }

    {
      job::JobDataHandler handler;
      IpoAxsVel ipoAxsVel;
      RETURN_TEST_FAILED(IpoAxsVel::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjIpoAxs (not really written)", &ipoAxsVel), L"\nCan't register output IpoAxsVel");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(ipoAxs.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);
    }

    {
      job::JobDataHandler handler;
      IpoAxsPos ipoAxsPos;
      RETURN_TEST_FAILED(IpoAxsPos::registerPublish(&handler, &job::SectionNameList::g_execDynamics, "TestJobObjIpoAxs (not really written)", &ipoAxsPos), L"\nCan't register output IpoAxsPos");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(ipoAxs.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);
    }

  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjIpoAxs::simpleTest()
{
  log(L"\n\n<u>Simple test:</u>");

  ipo::JobObjIpoAxs ipoAxs;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(ipoAxs.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run createNew()...");
  auto dummy = ipoAxs.createNew();
  LOG_TEST_RESULT_SET_PTR(dummy, L"\nExpected set pointer!");
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = ipoAxs.getID();
  if (strcmp(id, "motion::core::ipo::JobObjIpoAxs") != 0)
  {
    error(L"getID() returned wrong ID for JobObjIpoAxs, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(ipoAxs.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(ipoAxs.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

void TestJobObjIpoAxs::executeTest(std::uint32_t maxCycles, std::vector<double> &pos, std::vector<double> &vel, std::vector<double> &acc, double targetPos)
{
  m_distFromStart.clear();
  m_distToTarget.clear();
  m_timeFromStart.clear();
  m_timeToTarget.clear();

  std::uint32_t loopCounter = 0;
  while (loopCounter < maxCycles)
  {
    m_axsObject->setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
    LOG_TEST_FAILED(m_ipoJobObject->execute(), L"Error during execution of interpolator axis.");

    pos.push_back(m_ipoAxsPos->get());
    vel.push_back(m_ipoAxsVel->get());
    acc.push_back(m_ipoAxsAcc->get());
    m_distFromStart.push_back(m_axsObject->getData()->getIpoAdditionalData().m_distFromStart);
    m_distToTarget.push_back(m_axsObject->getData()->getIpoAdditionalData().m_distToTarget);
    m_timeFromStart.push_back(m_axsObject->getData()->getIpoAdditionalData().m_timeFromStart);
    m_timeToTarget.push_back(m_axsObject->getData()->getIpoAdditionalData().m_timeToTarget);

    m_axsObject->getData()->setIpoPos(m_ipoAxsPos->get());

    if (m_ipoJobObject->getState() == ipo::IpoState::IPO_DONE)
    {
      log(L"\n\tIpo state: done!");
      break;
    }
    loopCounter++;
  }

  log(L"\n\tActual position: %03.03f", m_ipoAxsPos->get());

  if (loopCounter == maxCycles)
  {
    error(L"\nIpo did not reach state done.");
  }

  if (fabs(m_ipoAxsPos->get() - targetPos) > ipo::STD_IPO_IN_POS)
  {
    error(L"\nDid not reach target position. \nTarget position: %.2f \nActual position:    %.2f\n", targetPos, m_ipoAxsPos->get());
  }

  log(L" Target position reached.\n");

  double targetDist = m_distFromStart[0] + m_distToTarget[0];
  for (std::size_t i = 0; i < std::min(m_distFromStart.size(), m_distToTarget.size()); ++i)
  {
    if (!test::DynamicsHelper::isEqual(m_distFromStart[i] + m_distToTarget[i], targetDist))
    {
      error(L"\nDistFromStart (%f) + DistToTarget (%f) != abs(Target (%f))", m_distFromStart[i], m_distToTarget[i], targetDist);
      return;
    }
  }
}

void TestJobObjIpoAxs::executeTestOverride(std::uint32_t maxCycles, std::vector<double> &pos, std::vector<double> &vel, std::vector<double> &acc, double targetPos)
{
  m_distFromStart.clear();
  m_distToTarget.clear();
  m_timeFromStart.clear();
  m_timeToTarget.clear();

  std::uint32_t loopCounter = 0;
  std::uint32_t testState = 0;
  bool testFinished = false;
  while (loopCounter < maxCycles)
  {
    m_axsObject->setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
    LOG_TEST_FAILED(m_ipoJobObject->execute(), L"Error during execution of interpolator axis.");

    pos.push_back(m_ipoAxsPos->get());
    vel.push_back(m_ipoAxsVel->get());
    acc.push_back(m_ipoAxsAcc->get());
    m_distFromStart.push_back(m_axsObject->getData()->getIpoAdditionalData().m_distFromStart);
    m_distToTarget.push_back(m_axsObject->getData()->getIpoAdditionalData().m_distToTarget);
    m_timeFromStart.push_back(m_axsObject->getData()->getIpoAdditionalData().m_timeFromStart);
    m_timeToTarget.push_back(m_axsObject->getData()->getIpoAdditionalData().m_timeToTarget);

    switch (testState)
    {
    case 0:
      // Set override to zero after 1% of the distance
      // We use 1% because we need some time to stop (especially test case ipo_vaj)
      if ( ( (targetPos > 0.0) && (m_ipoAxsPos->get() >= (targetPos * 0.01)) ) ||
           ( (targetPos < 0.0) && (m_ipoAxsPos->get() <= (targetPos * 0.01)) ) )
      {
        log(L"\n\tSet override to 0.0!");
        m_axsObject->getData()->getVelOverrideData().setOverrideValueUser(0.0);
        m_axsObject->getData()->setIpoPos(m_ipoAxsPos->get());  // Update data in objAxs mockup
        m_axsObject->getData()->setIpoVel(m_ipoAxsVel->get());  // Update data in objAxs mockup
        m_axsObject->getData()->setIpoAcc(m_ipoAxsAcc->get());  // Update data in objAxs mockup
        testState++;
      }
      break;
    case 1:
      if (m_ipoJobObject->getState() == ipo::IpoState::IPO_STANDSTILL)
      {
        log(L"\n\tIpo state: standstill!");
        log(L"\n\tSet override back to 1.0!");
        m_axsObject->getData()->getVelOverrideData().setOverrideValueUser(1.0);
        m_axsObject->getData()->setIpoPos(m_ipoAxsPos->get());  // Update data in objAxs mockup
        m_axsObject->getData()->setIpoVel(m_ipoAxsVel->get());  // Update data in objAxs mockup
        m_axsObject->getData()->setIpoAcc(m_ipoAxsAcc->get());  // Update data in objAxs mockup
        testState++;
      }
      break;
    case 2:
      if (m_ipoJobObject->getState() == ipo::IpoState::IPO_DONE)
      {
        log(L"\n\tIpo state: done!");
        testFinished = true;
      }
      break;
    default:
      error(L"\nUnknown test case!");
      break;
    }

    if (testFinished)
    {
      break;
    }

    loopCounter++;
  }

  log(L"\n\tActual position: %03.03f", m_ipoAxsPos->get());

  if (loopCounter == maxCycles)
  {
    error(L"\nIpo did not reach state done.");
  }

  if (fabs(m_ipoAxsPos->get() - targetPos) > ipo::STD_IPO_IN_POS)
  {
    error(L"\nDid not reach target position. \nTarget position: %.2f \nActual position:    %.2f\n", targetPos, m_ipoAxsPos->get());
  }

  log(L" Target position reached.\n");

  double targetDist = m_distFromStart[0] + m_distToTarget[0];
  for (std::size_t i = 0; i < std::min(m_distFromStart.size(), m_distToTarget.size()); ++i)
  {
    if (!test::DynamicsHelper::isEqual(m_distFromStart[i] + m_distToTarget[i], targetDist))
    {
      error(L"\nDistFromStart (%f) + DistToTarget (%f) != abs(Target (%f))", m_distFromStart[i], m_distToTarget[i], targetDist);
        return;
    }
  }
}

HRESULT TestJobObjIpoAxs::testMoveAxis(bool checkOverride, bool negativePos, bool useIpoVAJ)
{
  checkOverride ? log(L"\n<b>------- Test Movement of Axis with Override -------</b>") : log(L"\n<b>------- Test Movement of Axis -------</b>");

  int sign = 1;
  if (negativePos)
  {
    log(L"\n<b>------- Test negative movement -------</b>");
    sign = -1;
  }

  log(L"\n\tCreate ipoAxis..");
  HRESULT result = S_OK;

  test::MockCmdAxs dummyCmd(cmd::axs::AxsCmdType::AXS_CMD_POS_ABS);
  m_axsObject->registerObjInterfacesForTest(&dummyCmd, "TestJobObjIpoAxs::testMoveAxis()");
  
  motion::core::cmd::axs::AxsCmdPosData setCmdDataContainer;
  motion::core::cmd::axs::AxsCmdPosDataT& setCmdData = setCmdDataContainer.getRef();
  motion::core::cmd::DynamicLimits dynamicLimits;
  motion::core::cmd::CmdAxisPosition cmdAxisPosition;
  motion::core::cmd::CmdAxisPosition cmdAxisPositionAbs;
  motion::core::ICmdPtr cmdPtr( &dummyCmd );
  motion::core::ObjAxsData IAxsData(m_axsObject->getData());  

  LOG_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs::testMoveAxis()", &cmdAxisPosition),
                  L"\nError while registering CmdAxisPosition as output at job data handler!");
  LOG_TEST_FAILED(cmd::DynamicLimits::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs::testMoveAxis()", &dynamicLimits),
                  L"\nError while registering CmdDynamicLimits as output at job data handler!");
  LOG_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_targetPosReady, "TestJobObjIpoAxs::testMoveAxis()", &cmdAxisPositionAbs),
                  L"\nError while registering CmdAxisPosition as output at job data handler!");

  delete m_ipoJobObject;
  m_ipoJobObject = new ipo::JobObjIpoAxs();
  m_ipoJobObject->addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION);

  LOG_TEST_FAILED( m_ipoJobObject->registerOutputs(dummyCmd.getJobDataHandler()), L"\nError while registering IpoAxis outputs at job data handler!" );
  LOG_TEST_FAILED(TargetIpoDistance::registerPublish(dummyCmd.getJobDataHandler(), &motion::core::job::SectionNameList::g_preExec, "TestJobObjIpoAxs::testMoveAxis()", &m_targetIpoDistance),
                   L"\nError while registering TargetIpoDistance as output at job data handler!" );
  LOG_TEST_FAILED( m_ipoJobObject->registerInputs(dummyCmd.getJobDataHandler()), L"\nError while registering IpoAxis inputs at job data handler!" );

  LOG_TEST_FAILED( IpoAxsPos::registerRead(dummyCmd.getJobDataHandler(), &motion::core::job::SectionNameList::g_execDynamics, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjIpoAxs::testMoveAxis()", m_ipoAxsPos ),
                   L"\nError while registering IpoAxsPos as input at job data handler!" );
  LOG_TEST_FAILED( IpoAxsVel::registerRead(dummyCmd.getJobDataHandler(), &motion::core::job::SectionNameList::g_execDynamics, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjIpoAxs::testMoveAxis()", m_ipoAxsVel ),
                   L"\nError while registering IpoAxsVel as input at job data handler!" );
  LOG_TEST_FAILED( IpoAxsAcc::registerRead(dummyCmd.getJobDataHandler(), &motion::core::job::SectionNameList::g_execDynamics, motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobObjIpoAxs::testMoveAxis()", m_ipoAxsAcc ),
                   L"\nError while registering IpoAxsAcc as input at job data handler!" );

  // intialize axis position
  log(L"\n\tSet start position to zero ...");
  m_axsObject->getData()->setIpoPos(0.0);

  // simulate move abs command starting from 0.0
  log(L"\n\tCreate motion command values..");
  // prepare command set values
  setCmdData.m_cmdPos = 500.0 * sign;
  setCmdData.m_cmdDynamicLimits.m_vel = 150.0;
  setCmdData.m_cmdDynamicLimits.m_acc = 200.0;
  setCmdData.m_cmdDynamicLimits.m_dec = 50.0;
  setCmdData.m_cmdDynamicLimits.m_jrkAcc = 0.0;
  setCmdData.m_cmdDynamicLimits.m_jrkDec = 0.0;

  if (useIpoVAJ)
  {
    setCmdData.m_cmdDynamicLimits.m_jrkAcc = 10.0;
    setCmdData.m_cmdDynamicLimits.m_jrkDec = 10.0;
  }

  dummyCmd.setCmdValues(&setCmdDataContainer, dia::CmdSourceInfo(), m_axsObject, true);
  m_targetIpoDistance.set( setCmdData.m_cmdPos );
  dynamicLimits.set( setCmdData.m_cmdDynamicLimits );
  cmdAxisPosition.set({setCmdData.m_cmdPos, true});
  cmdAxisPositionAbs.set({setCmdData.m_cmdPos, true});

  // --- set active Ipo internally ---
  log( L"\n\tSet active ipo.." );
  LOG_TEST_FAILED( m_ipoJobObject->chooseActiveIpoObject(), L"\nError while setting active IPO!" );

  // --- copy data to Ipo ---
  log(L"\n\tCopy data to ipo..");
  LOG_TEST_FAILED(m_ipoJobObject->copyDataToIpo(), L"\nError while copying data to ipo!");
  log(L"done!");

  // --- prepare ipo ---
  log(L"\n\tPrepare ipo..");
  LOG_TEST_FAILED(m_ipoJobObject->prepare(), L"Error while preparing ipo!");
  log(L"done!");

  // --- execute ipo axis ---
  log(L"\n\n<b>---  Test Ipo execute ---</b>");
  log(L"\n\tStart ipo execution..");
  constexpr std::uint32_t maxCycles = 9000;
  std::vector<double> pos;
  std::vector<double> vel;
  std::vector<double> acc;

  if (!checkOverride)
  {
    // --- execute ---
    executeTest(maxCycles, pos, vel, acc, setCmdData.m_cmdPos);

    // --- simulate motion command with start position != 0
    log(L"\n<b>---  Test consecutive interpolated movement ---</b>");
    setCmdData.m_cmdPos = 750.0 * sign;
    setCmdData.m_cmdDynamicLimits.m_vel = 100.0;
    setCmdData.m_cmdDynamicLimits.m_acc = 75.0;
    setCmdData.m_cmdDynamicLimits.m_dec = 75.0;
    setCmdData.m_cmdDynamicLimits.m_jrkAcc = 0.0;
    setCmdData.m_cmdDynamicLimits.m_jrkDec = 0.0;

    if (useIpoVAJ)
    {
      setCmdData.m_cmdDynamicLimits.m_jrkAcc = 10.0;
      setCmdData.m_cmdDynamicLimits.m_jrkDec = 10.0;
    }

    dummyCmd.setCmdValues(&setCmdDataContainer, dia::CmdSourceInfo(), m_axsObject, true);
    m_targetIpoDistance.set(setCmdData.m_cmdPos - m_axsObject->getData()->getIpoPos());
    dynamicLimits.set(setCmdData.m_cmdDynamicLimits);
    cmdAxisPosition.set({setCmdData.m_cmdPos, true});
    cmdAxisPositionAbs.set({setCmdData.m_cmdPos, true});

    // --- copy data to Ipo ---
    log(L"\n\tCopy new data to ipo..");
    RETURN_STATUS_FAILED(m_ipoJobObject->copyDataToIpo());
    log(L"\n\tActivate recalculation..");
    RETURN_STATUS_FAILED(m_ipoJobObject->activateRecalculation(true));
    log(L"\n\tPrepare ipo..");
    RETURN_STATUS_FAILED(m_ipoJobObject->prepare());
    log(L"\n\tTry run getJobString()...");
    auto jobStr = m_ipoJobObject->getJobString();
    log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

    // --- execute with new values ---
    log(L"\n\tStart ipo execution again..");
    executeTest(maxCycles, pos, vel, acc, setCmdData.m_cmdPos);

#ifdef _MSC_VER
    // plot
    test::DynamicsHelper testHelper(this);
    testHelper.plotTrajectory(pos, vel, acc, motion::core::STD_CYCLE_TIME);
    log(L"\n");
    const std::vector<const std::vector<double>*> dataDist {&m_distFromStart, &m_distToTarget};
    testHelper.plotArray(dataDist, L"distFromStart (blue) + distToTarget (red)", motion::core::STD_CYCLE_TIME);
    const std::vector<const std::vector<double>*> dataTime {&m_timeFromStart, &m_timeToTarget};
    testHelper.plotArray(dataTime, L"timeFromStart (blue) + timeToTarget (red)", motion::core::STD_CYCLE_TIME);
#endif

    // --- check ipo states ---
    log(L"\n\tCheck if ipo in standstill state..");
    setCmdData.m_cmdPos += 1.0;
    dummyCmd.setCmdValues(&setCmdDataContainer, dia::CmdSourceInfo(), m_axsObject, true);
    cmdAxisPosition.set({setCmdData.m_cmdPos, true});
    cmdAxisPositionAbs.set({setCmdData.m_cmdPos, true});
    m_targetIpoDistance.set(setCmdData.m_cmdPos);
    RETURN_STATUS_FAILED(m_ipoJobObject->copyDataToIpo());

    m_ipoJobObject->prepare();
    if (m_ipoJobObject->getState() != ipo::IpoState::IPO_STANDSTILL)
    {
      error(L"\nIpo state not in stand still state!");
    }
    else
    {
      log(L"true!");
    }

    log(L"\n\tTrigger ipo execution..");
    m_ipoJobObject->activateRecalculation(true);
    m_ipoJobObject->execute();
    log(L"\n\tCheck if ipo in motion state..");
    if (m_ipoJobObject->getState() != ipo::IpoState::IPO_IN_MOTION)
    {
      error(L"\nIpo state not in motion state!");
    }
    else
    {
      log(L"true!");
    }
    // done state already tested in previous test
  }
  else
  {
    // --- execute ---
    executeTestOverride(maxCycles, pos, vel, acc, setCmdData.m_cmdPos);

#ifdef _MSC_VER
    // plot
    test::DynamicsHelper testHelper(this);
    testHelper.plotTrajectory(pos, vel, acc, motion::core::STD_CYCLE_TIME);
    log(L"\n");
    const std::vector<const std::vector<double>*> dataDist {&m_distFromStart, &m_distToTarget};
    testHelper.plotArray(dataDist, L"distFromStart (blue) + distToTarget (red)", motion::core::STD_CYCLE_TIME);
    const std::vector<const std::vector<double>*> dataTime {&m_timeFromStart, &m_timeToTarget};
    testHelper.plotArray(dataTime, L"timeFromStart (blue) + timeToTarget (red)", motion::core::STD_CYCLE_TIME);
#endif
  }

  delete m_ipoJobObject;
  m_ipoJobObject = nullptr;

  return result;
}


HRESULT TestJobObjIpoAxs::testDynamicLimitHelper(double targetPos, motion::core::cmd::DynamicLimitsT dynLim)
{
  log(L"\n<b>------- Test dynamic limit helper -------</b>");
 
  test::MockCmdAxs dummyCmd(cmd::axs::AxsCmdType::AXS_CMD_POS_ABS);
  m_axsObject->registerObjInterfacesForTest(&dummyCmd, "TestJobObjIpoAxs::testMoveAxis()");

  motion::core::cmd::axs::AxsCmdPosData setCmdDataContainer;
  motion::core::cmd::axs::AxsCmdPosDataT& setCmdData = setCmdDataContainer.getRef();
  motion::core::cmd::DynamicLimits dynamicLimits;
  motion::core::cmd::CmdAxisPosition cmdAxisPosition;
  motion::core::cmd::CmdAxisPosition cmdAxisPositionAbs;

  LOG_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs::testMoveAxis()", &cmdAxisPosition),
                  L"\nError while registering CmdAxisPosition as output at job data handler!");
  LOG_TEST_FAILED(cmd::DynamicLimits::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs::testMoveAxis()", &dynamicLimits),
                  L"\nError while registering CmdDynamicLimits as output at job data handler!");
  LOG_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_targetPosReady, "TestJobObjIpoAxs::testMoveAxis()", &cmdAxisPositionAbs),
                  L"\nError while registering CmdAxisPosition as output at job data handler!");

  delete m_ipoJobObject;
  m_ipoJobObject = new ipo::JobObjIpoAxs();
  m_ipoJobObject->addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION);

  LOG_TEST_FAILED(m_ipoJobObject->registerOutputs(dummyCmd.getJobDataHandler()), L"\nError while registering IpoAxis outputs at job data handler!");
  LOG_TEST_FAILED(TargetIpoDistance::registerPublish(dummyCmd.getJobDataHandler(), &motion::core::job::SectionNameList::g_preExec, "TestJobObjIpoAxs::testMoveAxis()", &m_targetIpoDistance),
                  L"\nError while registering TargetIpoDistance as output at job data handler!");
  LOG_TEST_FAILED(m_ipoJobObject->registerInputs(dummyCmd.getJobDataHandler()), L"\nError while registering IpoAxis inputs at job data handler!");

  // intialize axis position
  log(L"\n\tSet start position to zero ...");
  m_axsObject->getData()->setIpoPos(0.0);

  // simulate move abs command starting from 0.0
  log(L"\n\tCreate motion command values..");
  // prepare command set values
  setCmdData.m_cmdPos = targetPos;
  setCmdData.m_cmdDynamicLimits.m_vel = dynLim.m_vel;
  setCmdData.m_cmdDynamicLimits.m_acc = dynLim.m_acc;
  setCmdData.m_cmdDynamicLimits.m_dec = dynLim.m_dec;
  setCmdData.m_cmdDynamicLimits.m_jrkAcc = dynLim.m_jrkAcc;
  setCmdData.m_cmdDynamicLimits.m_jrkDec = dynLim.m_jrkDec;

  dummyCmd.setCmdValues(&setCmdDataContainer, dia::CmdSourceInfo(), m_axsObject, true);
  m_targetIpoDistance.set(setCmdData.m_cmdPos);
  dynamicLimits.set(setCmdData.m_cmdDynamicLimits);
  cmdAxisPosition.set({setCmdData.m_cmdPos, true});
  cmdAxisPositionAbs.set({setCmdData.m_cmdPos, true});

  // --- set active Ipo internally ---
  log(L"\n\tSet active ipo..");
  LOG_TEST_FAILED(m_ipoJobObject->chooseActiveIpoObject(), L"\nError while setting active IPO!");

  // --- prepare ipo ---
  log(L"\n\tPrepare ipo..");
  LOG_TEST_FAILED(m_ipoJobObject->prepare(), L"Error while preparing ipo!");
  log(L"done!");

  m_axsObject->setRemainingCycleTime(motion::core::STD_CYCLE_TIME);
  // --- execute ipo just once to get the time to target ---
  log(L"\n\tExecute ipo..");
  LOG_TEST_FAILED(m_ipoJobObject->execute(), L"Error during execution of interpolator axis.");

  delete m_ipoJobObject;
  m_ipoJobObject = nullptr;

  log(L"\n\tCalculate time to target without dynamic limit helper..");
  double refTime = 0.0;
  RETURN_TEST_RESULT(calculateRefTime(targetPos, dynLim, refTime), L"calculateRefTime failed", S_OK);

  refTime -= motion::core::STD_CYCLE_TIME; //refTime is total time but the time to target after one exec cycle is needed.

  log(L"\n\tCheck time to target..");
  RETURN_TEST_RESULT(cmp(m_axsObject->getData()->getIpoAdditionalData().m_timeToTarget, refTime, motion::core::math::CmpType::LAR_NOT_EQL, motion::core::STD_CYCLE_TIME / 4), L"Expected time to target failed", true);
  RETURN_TEST_RESULT(cmp(m_axsObject->getData()->getIpoAdditionalData().m_timeToTarget, refTime, motion::core::math::CmpType::EQL, motion::core::STD_CYCLE_TIME * 2), L"Expected time not in a falid range", true);


  return S_OK;
}


HRESULT TestJobObjIpoAxs::calculateRefTime(double targetPos, const motion::core::cmd::DynamicLimitsT& dynLim, double& time)
{
  
  std::unique_ptr<motion::core::ipo::IIpo> ipoVAJ;
  ipoVAJ.reset(motion::core::ipo::getIpo(motion::core::ipo::IpoTypeID::IPO_TYPE_ID_VAJ));

  ipoVAJ->setCmdMaxVelocity(dynLim.m_vel);
  ipoVAJ->setCmdMaxAcceleration(dynLim.m_acc);
  ipoVAJ->setCmdMaxDeceleration(dynLim.m_dec);
  ipoVAJ->setCmdMaxJerkAcc(dynLim.m_jrkAcc);
  ipoVAJ->setCmdMaxJerkDec(dynLim.m_jrkDec);
  ipoVAJ->setActCmdVelocity(dynLim.m_vel);
  ipoVAJ->setTargetIpoDistance(targetPos);
  ipoVAJ->setEndAcceleration(0.0);
  ipoVAJ->setEndVelocity(0.0);
  ipoVAJ->setStartAcceleration(0.0);
  ipoVAJ->setStartVelocity(0.0);
   
  ipoVAJ->activateRecalculation();

  motion::core::ipo::IpoResult result = ipoVAJ->prepare();
  time = ipoVAJ->getTotalTime();
  ipoVAJ.reset();
  RETURN_TEST_RESULT(motion::core::ipo::ipoStatusFailed(result), L"ipoVAJ prepare failed", false);

  return S_OK;
}

HRESULT TestJobObjIpoAxs::testSLS()
{
  // init JobObject
  log(L"\n\n<u>Special TestCase for consideration of safe limited speed...</u>");
  log(L"\nInitialize test...");
  test::MockCmdAxs dummyCmd(cmd::axs::AxsCmdType::AXS_CMD_POS_ABS);
  m_axsObject->registerObjInterfacesForTest(&dummyCmd, "TestJobObjIpoAxs::testMoveAxis()");

  motion::core::cmd::DynamicLimits dynamicLimits {{1.0, 2.0, 3.0, 4.0, 5.0}};
  motion::core::cmd::CmdAxisPosition cmdAxisPosition;
  motion::core::cmd::CmdAxisPosition cmdAxisPositionAbs;
  TargetIpoDistance targetDistance {1.0};

  LOG_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs::slsTest()", &cmdAxisPosition),
                  L"\nError while registering CmdAxisPosition as output at job data handler!");
  LOG_TEST_FAILED(cmd::DynamicLimits::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_cmdData, "TestJobObjIpoAxs::slsTest()", &dynamicLimits),
                  L"\nError while registering CmdDynamicLimits as output at job data handler!");
  LOG_TEST_FAILED(cmd::CmdAxisPosition::registerPublish(dummyCmd.getJobDataHandler(), &job::SectionNameList::g_targetPosReady, "TestJobObjIpoAxs::slsTest()", &cmdAxisPositionAbs),
                  L"\nError while registering CmdAxisPosition as output at job data handler!");
  LOG_TEST_FAILED(TargetIpoDistance::registerPublish(dummyCmd.getJobDataHandler(), &motion::core::job::SectionNameList::g_preExec, "TestJobObjIpoAxs::slsTest()", &targetDistance),
                  L"\nError while registering TargetIpoDistance as output at job data handler!");

  delete m_ipoJobObject;
  m_ipoJobObject = new ipo::JobObjIpoAxs();
  // let the job object register it's jobs

  LOG_TEST_FAILED(m_ipoJobObject->registerOutputs(dummyCmd.getJobDataHandler()), L"\nError while registering IpoAxis outputs at job data handler!");
  LOG_TEST_FAILED(m_ipoJobObject->registerInputs(dummyCmd.getJobDataHandler()), L"\nError while registering IpoAxis inputs at job data handler!");

  std::unique_ptr<motion::core::ipo::IIpo> mockIIpo {new TestIIpo()};
  log(L"\nRun test cases...");
  for (const auto& test : s_testCasesDriveSLS)
  {
    log(L"\n\tRunning test case: %ls ...", test.m_name);
    m_axsObject->getAxsCfg()->setLimVelForDriveSLS(test.m_velDriveSLS);
    LOG_TEST_FAILED(m_ipoJobObject->prepare(), L"Error while preparing ipo!");
    m_ipoJobObject->setIpoForTesting(mockIIpo);
    mockIIpo.get()->setCmdMaxVelocity(test.m_velCmdMax);

    m_axsObject->getData()->setDriveSLSOperationMode(test.m_opModeDriveSLS);
    LOG_TEST_FAILED(m_ipoJobObject->execute(), L"Error while preparing ipo!");
    LOG_TEST_RESULT_FLT(mockIIpo.get()->getActCmdVelocity(), L"Not the expected command velocity from ipo!", test.velActCmdExp, STD_EPS);
  }
  //reset DriveSafetyOperationMode
  m_axsObject->getData()->setDriveSLSOperationMode(motion::core::DriveSafetyOperationMode::SOM_NORMAL_MODE);
  return S_OK;
}
