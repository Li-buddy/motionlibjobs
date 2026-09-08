#include "stdafx.h"
#include <string>
#include <algorithm>
#include <format>

#include "motion/jobs/job_named_type.h"

#include "test_job_datahandler.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "job/job_section_mgr.h"
#include "job/job_data_id_mgr.h"
#include "job/job_datahandler.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/axs_cmd_data_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"
#include "motion/test/test_helper.h"
#include "motion/jobs/helper/jobdata_helper.h"
#include "mockup_pool.h"
#include "motion/jobs/defines/job_data_defs.h"

REGISTER_TEST(TestJobDataHandler);
REGISTER_TEST_TO_GROUP(TestJobDataHandler, JobTest);
REGISTER_TEST_TO_GROUP(TestJobDataHandler, AutoTest);

using namespace motion::core;



///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


namespace motion
{
  namespace core
  {
    namespace job
    {
      Section g_testInput(          "TST_Input" );
      Section g_testPrepOffset(     "TST_PrepOffset" );
      Section g_testTargetPosReady( "TST_TargetPosReady" );
      Section g_testPrepGeometry(   "TST_PrepGeometry" );
      Section g_testPrepIpo(        "TST_PrepIpo" );
      Section g_testDummySection(   "TST_DummySection" );
      Section g_testExecIpo(        "TST_ExecIpo" );
      Section g_testExecGeometry(   "TST_ExecGeometry" );
      Section g_testOutput(         "TST_Output" );
      Section g_testErrorSection(   "TST_Error" );
    }
  }
}



std::string containerToString(const motion::core::IContainer* container)
{
  motion::core::DataID data = container->getID();
  const char* name = ::motion::core::job::JobDataIDMgr::getInstance()->getName(data);
  if (!name)
  {
    return "";
  }

  if (data == TST_TargetPos::getMyID())
  {
    const TST_TargetPos* p = static_cast<const TST_TargetPos*>(container);
    return std::format("{} ({:g}; {:g})", name, p->get().m_pos[0], p->get().m_pos[1]);
  }

  if (data == TST_PathLength::getMyID())
  {
    const TST_PathLength* p = static_cast<const TST_PathLength*>(container);
    return std::format("{} {:g}", name, p->get());
  }

  if (data == TST_CurrentTime::getMyID())
  {
    const TST_CurrentTime* p = static_cast<const TST_CurrentTime*>(container);
    return std::format("{} {:g}", name, p->get());
  }

  if (data == TST_InterpolatedLength::getMyID())
  {
    const TST_InterpolatedLength* p = static_cast<const TST_InterpolatedLength*>(container);
    return std::format("{} {:g}", name, p->get());
  }

  if (data == TST_InterpolatedVelocity::getMyID())
  {
    const TST_InterpolatedVelocity* p = static_cast<const TST_InterpolatedVelocity*>(container);
    return std::format("{} {:g}", name, p->get());
  }

  if (data == TST_InterpolatedPos::getMyID())
  {
    const TST_InterpolatedPos* p = static_cast<const TST_InterpolatedPos*>(container);
    return std::format("{} ({:g}; {:g})", name, p->get().m_pos[0], p->get().m_pos[1]);
  }

  return "";
}


HRESULT TestJobDataHandler::doTest()
{
  HRESULT res = S_OK;

  // define IDs for the named types
  REGISTER_DATA_TYPE(TST_TargetPos, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(TST_PathLength, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(TST_CurrentTime, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(TST_InterpolatedLength, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(TST_InterpolatedVelocity, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(TST_InterpolatedPos, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(TST_MetaData, ::motion::core::job::getJobDataIdMgr());
  REGISTER_DATA_TYPE(TST_Mutable, ::motion::core::job::getJobDataIdMgr());

  motion::core::job::SectionManager::getMgr()->readSectionSequence(nullptr);

  std::string dataIDs = job::JobDataIDMgr::getInstance()->toString();
  std::wstring dataIDsWide = test::StringHelper::utf8ToWide(dataIDs.c_str());
  log(L"\n\nDump of the data IDs:\n%ls\n\n", dataIDsWide.c_str());

  res |= test1();
  res |= test2();
  res |= test3();
  res |= test4();
  res |= test5();
  res |= testJobData();
  res |= testMutableJobData();

  // instanciate the Mockup for the LookAhead here, because the real implementation is in motion.core and its unit test too,
  // but I want to ensure, that the mockup, which is part of motion.lib.jobs, is okay
  test::MockLookAhead lh;
  // do something, that cppcheck is happy.
  lh.init(nullptr);

  return res;
}

HRESULT TestJobDataHandler::test1()
{
  log(L"\n\n----------------------------- Test case 1 (two job objects) -----------------------------\n");

  job::JobDataHandler handler;
  DummyPath path(this);
  DummyIpo ipo(this);

  log(L"\nTry to create a new instance of jobDataHandler...");
  IAmCreatable *tmp = handler.createNew();
  LOG_TEST_RESULT_ANY(tmp, L"\nNo valid pointer get!");
  delete tmp;
  tmp = nullptr;

  motion::core::IAmCreatable::IDType tmpID = handler.getID();
  std::wstring tmpIDWide = test::StringHelper::utf8ToWide(tmpID);
  log(L"\nGet ID of jobDataHandler: %s", tmpIDWide.c_str());

  // register all outputs first
  RETURN_STATUS_FAILED(path.registerOutputs(&handler));
  RETURN_STATUS_FAILED(ipo.registerOutputs(&handler));

  // create job list input container (that are some kind of outputs)
  TST_TargetPos tp;
  LOG_TEST_RESULT(TST_TargetPos::registerPublish(&handler, nullptr, "TestJobDataHandler::test1()", &tp), L"register outputs did get unexpected result.", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_RESULT(TST_TargetPos::registerPublishMutable(&handler, nullptr, "TestJobDataHandler::test1()", tp), L"register outputs did get unexpected result.", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_FAILED(TST_TargetPos::registerPublish(&handler, &job::g_testInput, "TestJobDataHandler::test1()", &tp), L"register outputs failed.");
  TST_CurrentTime ti;
  LOG_TEST_FAILED(TST_CurrentTime::registerPublish(&handler, &job::g_testExecIpo, "TestJobDataHandler::test1()", &ti), L"register outputs failed.");

  // register all inputs second
  RETURN_STATUS_FAILED(path.registerInputs(&handler));
  RETURN_STATUS_FAILED(ipo.registerInputs(&handler));

  // create job list output container (that are some kind of inputs)
  const TST_InterpolatedPos* ip = nullptr;
  LOG_TEST_RESULT(TST_InterpolatedPos::registerRead(&handler, nullptr, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobDataHandler::test1()", ip), L"register inputs did get unexpected result.", job::JobResult::ERR_INVALID_POINTER);
  LOG_TEST_FAILED(TST_InterpolatedPos::registerRead(&handler, &job::g_testOutput, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobDataHandler::test1()", ip), L"register inputs failed.");

  // from here, the REAL-TIME starts
  log(L"\n\nset input values:\n");
  tp.set(m_targetPosition);
  log(L"  set TST_TargetPos --> %g; %g\n", tp.get().m_pos[0], tp.get().m_pos[1]);
  ti.set( m_currentTime );
  log(L"  set TST_CurrentTime --> %g\n", ti.get());

  log(L"\nrun jobs:\n");
  path.prepareGeometryJob(m_pathLength, m_targetPosition);
  ipo.calculateVelocityProfileJob(m_pathLength);
  ipo.executeVelocityProfileJob(m_interpolatedLength, m_currentTime);
  path.calcIpoPositionJob(m_interpolatedPosition, m_interpolatedLength);

  log(L"\nget results:\n");
  if (ip->get() == m_interpolatedPosition)
  {
    log(L"   check and access TST_InterpolatedPos --> %g; %g\n", ip->get().m_pos[0], ip->get().m_pos[1]);
  }
  else
  {
    error(L"   wrong value in TST_InterpolatedPos --> %g; %g\n", ip->get().m_pos[0], ip->get().m_pos[1]);
  }
  // REAL-TIME done

  log(L"\ncheck read value TST_PathLength:");
  const TST_PathLength* tmpPathLength = nullptr;
  LOG_TEST_FAILED(TST_PathLength::readWhenAvailable(&handler, &job::g_testPrepGeometry, job::SectionMatchMode::MATCH_SECTION_EXACT, tmpPathLength), L"read failed.");
  if (tmpPathLength->get() == m_pathLength)
  {
    log(L" OK\n");
  }
  else
  {
    error(L"   wrong value --> %g\n", tmpPathLength->get() );
  }

  log(L"\n\ndump data handler:\n");
  dumpDataHandler(&handler);
  return S_OK;
}

HRESULT TestJobDataHandler::test2()
{
  log(L"\n\n----------------------------- Test case 2 (four job objects) -----------------------------\n");
  job::JobDataHandler handler;
  DummyPath path(this);
  DummyIpo ipo(this);
  DummyOffset offset(this);
  DummySender sender(this);
  TST_PathLength dummyPathLength;
  // register all outputs first
  RETURN_STATUS_FAILED(path.registerOutputs(&handler));
  RETURN_STATUS_FAILED(ipo.registerOutputs(&handler));
  RETURN_STATUS_FAILED(offset.registerOutputs(&handler));
  RETURN_STATUS_FAILED(sender.registerOutputs(&handler));

  // create job list input container (that are some kind of outputs)
  TST_TargetPos tp;
  LOG_TEST_FAILED(TST_TargetPos::registerPublish(&handler, &job::g_testInput, "TestJobDataHandler::test2()", &tp), L"register outputs failed.");

  TST_CurrentTime ti;
  LOG_TEST_FAILED(TST_CurrentTime::registerPublish(&handler, &job::g_testExecIpo, "TestJobDataHandler::test2()", &ti), L"register outputs failed.");

  //register data behind search begin
  LOG_TEST_FAILED(TST_PathLength::registerPublish(&handler, &job::g_testOutput, "TestJobDataHandler::test2()", &dummyPathLength), L"register outputs failed.");

  // register all inputs second
  RETURN_TEST_RESULT(path.registerInputs(&handler), L"\nCan't register inputs of path JobObject!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(ipo.registerInputs(&handler), L"\nCan't register inputs of ipo JobObject!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(offset.registerInputs(&handler), L"\nCan't register inputs of offset JobObject!", job::JobResult::STS_OK);
  RETURN_TEST_RESULT(sender.registerInputs(&handler), L"\nCan't register inputs of sender JobObject!", job::JobResult::STS_OK);

  // create job list output container (that are some kind of inputs)
  const TST_InterpolatedPos *ip = nullptr;
  LOG_TEST_RESULT(TST_InterpolatedPos::registerRead(&handler, &job::g_testOutput, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobDataHandler::test2()", ip), L"register read failed.", job::JobResult::STS_OK);

  // from here, the REAL-TIME starts
  log(L"\nset input values:\n");
  tp.set(m_targetPosition);
  log(L"  set TST_TargetPos-- > %g; %g\n", tp.get().m_pos[0], tp.get().m_pos[1]);
  ti.set(m_currentTime);
  log(L"  set TST_CurrentTime-- > %g\n", ti.get());

  log(L"\nrun jobs:\n");
  offset.addGeometryOffsetJob(m_offset, m_targetPosition);
  path.prepareGeometryJob(m_pathLength, m_targetPosition + m_offset);
  ipo.calculateVelocityProfileJob(m_pathLength);
  ipo.executeVelocityProfileJob(m_interpolatedLength, m_currentTime);
  path.calcIpoPositionJob(m_interpolatedPosition, m_interpolatedLength);
  sender.sendSignalJob(m_targetPosition);

  log(L"\nget results:\n");
  if (ip->get() == m_interpolatedPosition)
  {
    log(L"   check and access TST_InterpolatedPos-- > %g; %g\n", ip->get().m_pos[0], ip->get().m_pos[1]);
  }
  else
  {
    error(L"   wrong value in TST_InterpolatedPos-- > %g; %g\n", ip->get().m_pos[0], ip->get().m_pos[1]);
  }
  // REAL-TIME done


  log(L"\n\ndump data handler:\n");
  dumpDataHandler(&handler);
  return S_OK;
}

HRESULT TestJobDataHandler::test3()
{
  log(L"\n\n----------------------------- Test case 3 (four job objects with forced expected errors) -----------------------------\n");
  job::JobDataHandler handler;
  ErrorPath path(this);
  DummyIpo ipo(this);
  DummyOffset offset(this);
  DummySender sender(this);
  const TST_CurrentTime *curTime;

  TST_CurrentTime ti;

  log(L"\nRegister Currenttime .. ");
  LOG_TEST_FAILED(TST_CurrentTime::registerPublish(&handler, &job::g_testDummySection, "TestJobDataHandler::test3()", &ti), L"register outputs failed.");

  log(L"\nRegister none existent input of exact section -> expected error occurs.. ");
  LOG_TEST_RESULT(TST_CurrentTime::registerRead(&handler, &job::g_testExecIpo, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobDataHandler::test3()", curTime), L"register inputs failed.", job::JobResult::ERR_DATA_NOT_EXIST);

  log(L"\nRegister read to data, that is never written.. ");
  const TST_PathLength* tmpPathLength;
  LOG_TEST_RESULT(TST_PathLength::registerRead(&handler, &job::g_testExecIpo, job::SectionMatchMode::MATCH_SECTION_EXACT, "TestJobDataHandler::test3()", tmpPathLength), L"register inputs failed.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  // register outputs outputs of path object
  LOG_TEST_FAILED(path.registerOutputs(&handler), L"register outputs failed.");

  log(L"\nRegister outputs of path object a second time -> expected error occurs.. ");
  LOG_TEST_RESULT(path.registerOutputs(&handler), L"register outputs failed.", job::JobResult::ERR_DATA_DOUBLE_WRITE);

  log(L"\nRegister inputs of ipo object with data in a wrong section -> expected error occurs.. ");
  LOG_TEST_RESULT(ipo.registerInputs(&handler), L"register inputs failed.", job::JobResult::ERR_DATA_READ_TOO_EARLY);

  log(L"\n\ndump data handler:\n");
  dumpDataHandler(&handler);
  return S_OK;
}


HRESULT TestJobDataHandler::test4()
{
  log(L"\n\n----------------------------- Test case 4 (dynamic section extension) -----------------------------\n");
  job::JobDataHandler handler;
  DummyPath path(this);
  DummyIpo ipo(this);
  DummyOffset offset(this);
  DummySender sender(this);
  TST_PathLength dummyPathLength;

  // get the interface of the SectionManager
  job::SectionManager *smgr = job::SectionManager::getMgr();

  log(L"\n---------------------- Test 4: Late register tests -----------------------------");
  //new sequence:
  const char *sequence = "TST_Input\nTARGETPOS_READY\nTST_PrepOffset\nTST_TargetPosReady\nTST_PrepGeometry\nTST_PrepIpo\nTST_DummySection\n\
PREEXEC_OPMODE\nTST_ExecIpo\nTST_ExecGeometry\nTST_Output";
  // setup the test case
  LOG_TEST_RESULT_S(smgr->readSectionSequence(sequence), L"readSectionSequence failed", job::JobResult::STS_OK);

  // register all outputs first
  LOG_TEST_FAILED(path.registerOutputs(&handler), L"register outputs failed.");

  LOG_TEST_FAILED(ipo.registerOutputs(&handler), L"register outputs failed.");

  LOG_TEST_FAILED(offset.registerOutputs(&handler), L"register outputs failed.");

  LOG_TEST_FAILED(sender.registerOutputs(&handler), L"register outputs failed.");

  // create job list input container (that are some kind of outputs)
  TST_TargetPos tp;
  LOG_TEST_FAILED(TST_TargetPos::registerPublish(&handler, &job::g_testInput, "TestJobDataHandler::test4()", &tp), L"register outputs failed.");

  TST_CurrentTime ti;
  LOG_TEST_FAILED(TST_CurrentTime::registerPublish(&handler, &job::g_testExecIpo, "TestJobDataHandler::test4()", &ti), L"register outputs failed.");

  //register data behind search begin
  LOG_TEST_FAILED(TST_PathLength::registerPublish(&handler, &job::g_testOutput, "TestJobDataHandler::test4()", &dummyPathLength), L"register outputs failed.");

  // register all inputs second
  LOG_TEST_FAILED(path.registerInputs(&handler), L"register inputs failed.");

  LOG_TEST_FAILED(ipo.registerInputs(&handler), L"register inputs failed.");
  RETURN_TEST_FAILED(offset.registerInputs(&handler), L"register inputs failed.");
  LOG_TEST_FAILED(sender.registerInputs(&handler), L"register inputs failed.");

  // create job list output container (that are some kind of inputs)
  const TST_InterpolatedPos *ip = nullptr;
  LOG_TEST_FAILED(TST_InterpolatedPos::registerRead(&handler, &job::g_testOutput, job::SectionMatchMode::MATCH_SECTION_BEFORE, "TestJobDataHandler::test4()", ip), L"register outputs failed.");

  // from here, the REAL-TIME starts
  log(L"\nset input values:\n");
  tp.set(m_targetPosition);
  log(L"  set TST_TargetPos-- > %g; %g\n", tp.get().m_pos[0], tp.get().m_pos[1]);
  ti.set(m_currentTime);
  log(L"  set TST_CurrentTime-- > %g\n", ti.get());

  log(L"\nrun jobs:\n");
  offset.addGeometryOffsetJob(m_offset, m_targetPosition);
  path.prepareGeometryJob(m_pathLength, m_targetPosition + m_offset);
  ipo.calculateVelocityProfileJob(m_pathLength);
  ipo.executeVelocityProfileJob(m_interpolatedLength, m_currentTime);
  path.calcIpoPositionJob(m_interpolatedPosition, m_interpolatedLength);
  sender.sendSignalJob(m_targetPosition);

  log(L"\nget results:\n");
  if (ip->get() == m_interpolatedPosition)
  {
    log(L"   check and access TST_InterpolatedPos-- > %g; %g\n", ip->get().m_pos[0], ip->get().m_pos[1]);
  }
  else
  {
    error(L"   wrong value in TST_InterpolatedPos-- > %g; %g\n", ip->get().m_pos[0], ip->get().m_pos[1]);
  }
  // REAL-TIME done

  log(L"\nCheck read data from a section, that is not in the sequence list... ");
  LOG_TEST_RESULT(TST_InterpolatedPos::readWhenAvailable(&handler, &job::g_testErrorSection, job::SectionMatchMode::MATCH_SECTION_EXACT, ip), L"read value failed.", job::JobResult::ERR_DATA_NOT_EXIST);

  log(L"\n\ndump data handler:\n");
  dumpDataHandler(&handler);

  //delete additional sections
  smgr->readSectionSequence(nullptr);
  return S_OK;
}

HRESULT TestJobDataHandler::test5()
{
  const char *testName = "TST_SomeNewData";

  log(L"\n\n----------------------------- Test case 5 (JobDataIDManager) -----------------------------\n");
  motion::core::DataID id;
  LOG_TEST_RESULT_ANY(!job::JobDataIDMgr::getInstance()->findID(testName, id), L"\nAn unregistered named was found!");

  log(L"\ntry to get name with data invalid ID...");
  const char *resName = job::JobDataIDMgr::getInstance()->getName(10000000);
  if (resName != nullptr)
  {
    error(L"\n%s:%d Got invalid name address (result %p != %p).", LITERALWIDECHAR(__FILE__), __LINE__, resName, testName);
  }
  else
  {
    log(L"<DARK_GREEN><b>success.</b></DARK_GREEN>");
  }

  return S_OK;
}

HRESULT TestJobDataHandler::testJobData()
{
  log(L"\n\n----------------------------- Test case JobData -----------------------------\n");
  {
    log(L"\nusing SafeZoneLines...");
    SafeZoneLines safeZones;
    safeZones.getRef().m_lines.clear();
    LOG_TEST_RESULT(safeZones.get().m_lines.size(), L"\nExpected size 0 of cleared vector!", 0);
  }

  {
    log(L"\nusing CmdTransitionLimit...");
    CmdTransitionLimit cmdLim;
    cmdLim.getRef().m_velLimitStart = 1.0;
    LOG_TEST_RESULT_FLT(cmdLim.get().m_velLimitStart, L"\nExpected limit 1.0 of start velocity!", 1, STD_EPS);
  }

  {
    log(L"\nusing KinCmdMoveData...");
    cmd::kin::KinCmdMoveData cmdData;
    cmdData.getRef().m_cmdPos.m_axes[0] = 1.0;
    LOG_TEST_RESULT_FLT(cmdData.get().m_cmdPos.m_axes[0], L"\nExpected position[0] as 1.0!", 1, STD_EPS);
  }

  {
    log(L"\nusing KinCmdMoveDirectData...");
    cmd::kin::KinCmdMoveDirectData cmdData;
    cmdData.getRef().m_cmdPos.m_axes[0] = 1.0;
    LOG_TEST_RESULT_FLT(cmdData.get().m_cmdPos.m_axes[0], L"\nExpected position[0] as 1.0!", 1, STD_EPS);
  }

  {
    log(L"\nusing KinCmdMoveDirectAsyncData...");
    cmd::kin::KinCmdMoveDirectAsyncData cmdData;
    cmdData.getRef().m_cmdPos.m_axes[0] = 1.0;
    LOG_TEST_RESULT_FLT(cmdData.get().m_cmdPos.m_axes[0], L"\nExpected position[0] as 1.0!", 1, STD_EPS);
  }

  {
    log(L"\nusing KinCmdJogData...");
    cmd::kin::KinCmdJogData cmdData;
    cmdData.getRef().m_cmdDir.m_axes[0] = 1.0;
    LOG_TEST_RESULT_FLT(cmdData.get().m_cmdDir.m_axes[0], L"\nExpected dir[0] as 1.0!", 1, STD_EPS);
  }

  {
    log(L"\nusing KinCmdContourData...");
    cmd::kin::KinCmdContourData cmdData;
    cmdData.getRef().m_cmdsToPrepare = 4;
    LOG_TEST_RESULT(cmdData.get().m_cmdsToPrepare, L"\nExpected cmdToPrepare as 4!", 4);
  }

  {
    log(L"\nusing KinCmdAbortData...");
    cmd::kin::KinCmdAbortData cmdData;
    cmdData.getRef().m_brakeLim = ipo::IVAJBrakeLimit::COUNT;
    LOG_TEST_RESULT(cmdData.get().m_brakeLim, L"\nExpected brakeLim as COUNT!", ipo::IVAJBrakeLimit::COUNT);
  }

  {
    log(L"\nusing KinCmdInterruptData...");
    cmd::kin::KinCmdInterruptData cmdData;
    cmdData.getRef().m_brakeLim = ipo::IVAJBrakeLimit::COUNT;
    LOG_TEST_RESULT(cmdData.get().m_brakeLim, L"\nExpected brakeLim as COUNT!", ipo::IVAJBrakeLimit::COUNT);
  }

  {
    log(L"\nusing AxsCmdJogData...");
    cmd::axs::AxsCmdJogData cmdData;
    cmdData.getRef().m_cmdJogDist = 1.0;
    LOG_TEST_RESULT_FLT(cmdData.getRef().m_cmdJogDist, L"\nExpected jog distance as 1.0!", 1, STD_EPS);
  }

  {
    log(L"\nusing AxsCmdSyncSlaveData...");
    cmd::axs::AxsCmdSyncSlaveData cmdData;
    cmdData.getRef().m_master = nullptr;
    LOG_TEST_RESULT_PTR(cmdData.getRef().m_master, L"\nExpected nullptr as master!", nullptr);
  }

  {
    log(L"\nusing AdditionalLimits...");
    AdditionalLimits cmdData;
    cmdData.getRef().m_decMaxAxsCfg = 1.0;
    LOG_TEST_RESULT_FLT(cmdData.getRef().m_decMaxAxsCfg, L"\nExpected max config deceleration as 1.0!", 1.0, STD_EPS);
  }

  return S_OK;
}

HRESULT TestJobDataHandler::testMutableJobData()
{
  log(L"\n\n----------------------------- Test case MutableJobData -----------------------------\n");
  const int INITIAL_VALUE = 1;
  const int OTHER_VALUE = 5;
  job::JobDataHandler jdh;
  TST_Mutable value(INITIAL_VALUE);
  log(L"\nregisterPublish a mutable JobData (with value %d)", INITIAL_VALUE);
  LOG_TEST_RESULT(TST_Mutable::registerPublishMutable(&jdh, &job::g_testInput, "writer", value), L"\nExpected success!", job::JobResult::STS_OK);
  TST_CurrentTime curTime(0.0);
  log(L"\nregisterPublish a const JobData (with value 0.0)");
  LOG_TEST_RESULT(TST_CurrentTime::registerPublish(&jdh, &job::g_testInput, "writer2", &curTime), L"\nExpected success!", job::JobResult::STS_OK);

  (void)jdh.getMap();   // just for more coverage

  log(L"\ntry to read it with a read-only access");
  const TST_Mutable* readOnly {};
  LOG_TEST_RESULT(TST_Mutable::registerRead(&jdh, &job::g_testInput, job::SectionMatchMode::MATCH_SECTION_EXACT, "read-only reader", readOnly), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\ntry to read");
  LOG_TEST_RESULT(readOnly->get(), L"\nUnexpected value found!", INITIAL_VALUE);

  log(L"\ntry to get a mutable pointer to the value");
  TST_Mutable* mutablePtr {};
  LOG_TEST_RESULT(TST_Mutable::registerReadMutable(&jdh, &job::g_testInput, job::SectionMatchMode::MATCH_SECTION_EXACT, "mutable reader", mutablePtr), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\ntry to read");
  LOG_TEST_RESULT(mutablePtr->get(), L"\nUnexpected value found!", INITIAL_VALUE);
  log(L"\ntry to change and read back with the read-only access");
  mutablePtr->set(OTHER_VALUE);
  LOG_TEST_RESULT(readOnly->get(), L"\nUnexpected value found!", OTHER_VALUE);
  log(L"\nfinally read back with the original published variable");
  LOG_TEST_RESULT(value.get(), L"\nUnexpected value found!", OTHER_VALUE);

  log(L"\ntry to get a mutable pointer to the const value");
  TST_CurrentTime* curTimeRead {};
  LOG_TEST_RESULT(TST_CurrentTime::registerReadMutable(&jdh, &job::g_testInput, job::SectionMatchMode::MATCH_SECTION_EXACT, "mutable reader 2", curTimeRead), L"\nExpected error!", job::JobResult::ERR_READ_ONLY_JOBDATA);

  log(L"\ntry to registerPublish a mutable JobData in the same section again");
  LOG_TEST_RESULT(TST_Mutable::registerPublishMutable(&jdh, &job::g_testInput, "writer", value), L"\nExpected error!", job::JobResult::ERR_DATA_DOUBLE_WRITE);

  jdh.clear();  // just for more coverage
  return S_OK;
}

void TestJobDataHandler::dumpDataHandler(job::JobDataHandler *handler)
{
  std::string dump = test::JobDataHelper::dumpDataHandler(handler, containerToString);
  log(L"%ls\n", test::StringHelper::utf8ToWide(dump).c_str());

  dumpGraph(handler);
}


void TestJobDataHandler::dumpGraph(job::JobDataHandler *handler)
{
  std::string dot = test::JobDataHelper::dumpGraph(handler, containerToString);
#ifdef _MSC_VER
  auto hlp = std::make_unique<test::TestHelper>(this);
  hlp->plotDot(dot.c_str(), const_cast<wchar_t*>(L"Data flow Dot Diagram"));
#else
  //for cpp-check...
  log(L"%ls\n", test::StringHelper::utf8ToWide(dot).c_str());
#endif
}


job::JobResult TestJobDataHandler::DummyPath::registerOutputs(job::IJobDataHandler *handler)
{
  job::JobResult result = TST_PathLength::registerPublish(handler, &job::g_testPrepGeometry, "DummyPath::prepareGeometryJob()", &m_pathLength);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = TST_InterpolatedPos::registerPublish(handler, &job::g_testExecGeometry, "DummyPath::calcIpoPositionJob()", &m_ipoPos);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

job::JobResult TestJobDataHandler::DummyPath::registerInputs(job::IJobDataHandler *handler)
{
  job::JobResult result = TST_TargetPos::registerRead(handler, &job::g_testPrepGeometry, job::SectionMatchMode::MATCH_SECTION_BEFORE, "DummyPath::prepareGeometryJob()", m_targPos);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = TST_InterpolatedLength::registerRead(handler, &job::g_testExecGeometry, job::SectionMatchMode::MATCH_SECTION_BEFORE, "DummyPath::calcIpoPositionJob()", m_ipoLength);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return JobObjectBase::registerInputs(handler);    // just for coverage
}

void TestJobDataHandler::DummyPath::prepareGeometryJob(const double pathLength, const TSTchannelPos& expectedTargetPos)
{
  // Check input value
  if (m_targPos->get() == expectedTargetPos)
  {
    m_base->log(L"DummyPath prepareGeometryJob:\n   check and access TST_TargetPos --> %g; %g\n", m_targPos->get().m_pos[0], m_targPos->get().m_pos[1]);
  }
  else
  {
    m_base->error(L"DummyPath prepareGeometryJob:\n   wrong value in TST_TargetPos --> %g; %g\n", m_targPos->get().m_pos[0], m_targPos->get().m_pos[1]);
  }

  // Set output value
  m_base->log(L"   write TST_PathLength to %g\n", pathLength);
  m_pathLength.set(pathLength);
}

void TestJobDataHandler::DummyPath::calcIpoPositionJob(const TSTchannelPos& ipoPosition, const double expectedIpoLength)
{
  // Check input value
  if (m_ipoLength->get() == expectedIpoLength)
  {
    m_base->log(L"DummyPath calcIpoPositionJob:\n   check and access TST_InterpolatedLength --> %g\n", m_ipoLength->get());
  }
  else
  {
    m_base->error(L"DummyPath calcIpoPositionJob:\n   wrong value in TST_InterpolatedLength --> %g\n", m_ipoLength->get());
  }

  // Set output value
  m_base->log(L"   write TST_InterpolatedPos to (%g; %g)\n", ipoPosition.m_pos[0], ipoPosition.m_pos[1]);
  m_ipoPos.set(ipoPosition);
}


job::JobResult TestJobDataHandler::DummyIpo::registerOutputs(job::IJobDataHandler *handler)
{
  job::JobResult result = TST_InterpolatedLength::registerPublish(handler, &job::g_testExecIpo, "DummyIpo::executeVelocityProfileJob()", &m_ipoLength);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

job::JobResult TestJobDataHandler::DummyIpo::registerInputs(job::IJobDataHandler *handler)
{
  job::JobResult result = TST_PathLength::registerRead(handler, &job::g_testPrepIpo, job::SectionMatchMode::MATCH_SECTION_BEFORE, "DummyIpo::calculateVelocityProfileJob()", m_pathLength);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = TST_CurrentTime::registerRead(handler, &job::g_testExecIpo, job::SectionMatchMode::MATCH_SECTION_EXACT, "DummyIpo::executeVelocityProfileJob()", m_time);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

void TestJobDataHandler::DummyIpo::calculateVelocityProfileJob(const double expectedPathLength)
{
  // Check input value
  if (m_pathLength->get() == expectedPathLength)
  {
    m_base->log(L"DummyIpo calculateVelocityProfileJob:\n   check and access TST_PathLength --> %g\n", m_pathLength->get());
  }
  else
  {
    m_base->error(L"DummyIpo calculateVelocityProfileJob:\n   wrong value in TST_PathLength --> %g\n", m_pathLength->get());
  }

  m_base->log(L"   write none\n");
}

void TestJobDataHandler::DummyIpo::executeVelocityProfileJob(const double ipoLength, const double expectedCurrentTime)
{
  // Check input value
  if (m_time->get() == expectedCurrentTime)
  {
    m_base->log(L"DummyIpo executeVelocityProfileJob:\n   check and access TST_CurrentTime --> %g\n", m_time->get());
  }
  else
  {
    m_base->error(L"DummyIpo executeVelocityProfileJob:\n   wrong value in TST_CurrentTime --> %g\n", m_time->get());
  }

  // Set output value
  m_base->log(L"   write TST_InterpolatedLength to %g\n", ipoLength);
  m_ipoLength.set(ipoLength);
}


job::JobResult TestJobDataHandler::DummyOffset::registerOutputs(job::IJobDataHandler *handler)
{
  job::JobResult result = TST_TargetPos::registerPublish(handler, &job::g_testPrepOffset, "DummyOffset::addGeometryOffsetJob()", &m_targPosOut);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

job::JobResult TestJobDataHandler::DummyOffset::registerInputs(job::IJobDataHandler *handler)
{
  job::JobResult result = TST_TargetPos::registerRead(handler, &job::g_testPrepOffset, job::SectionMatchMode::MATCH_SECTION_BEFORE, "DummyOffset::addGeometryOffsetJob()", m_targPosIn);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

void TestJobDataHandler::DummyOffset::addGeometryOffsetJob(const TSTchannelPos& offset, const TSTchannelPos& expectedTargetPos)
{
  // Check input value
  if (m_targPosIn->get() == expectedTargetPos)
  {
    m_base->log(L"DummyOffset addGeometryOffsetJob:\n   check and access TST_TargetPos --> %g; %g\n", m_targPosIn->get().m_pos[0], m_targPosIn->get().m_pos[1]);
  }
  else
  {
    m_base->error(L"DummyOffset addGeometryOffsetJob:\n   wrong value in TST_TargetPos --> %g; %g\n", m_targPosIn->get().m_pos[0], m_targPosIn->get().m_pos[1]);
  }

  // Set output value
  TSTchannelPos &tp = m_targPosOut.getRef();
  tp = m_targPosIn->get();
  tp.m_pos[0] += offset.m_pos[0];
  tp.m_pos[1] += offset.m_pos[1];
  m_base->log(L"   write TST_TargetPos with offset to (%g; %g)\n", tp.m_pos[0], tp.m_pos[1]);
}


job::JobResult TestJobDataHandler::DummySender::registerOutputs(job::IJobDataHandler* /*handler*/)
{
  return job::JobResult::STS_OK;
}

job::JobResult TestJobDataHandler::DummySender::registerInputs(job::IJobDataHandler *handler)
{
  job::JobResult result = TST_TargetPos::registerRead(handler, &job::g_testInput, job::SectionMatchMode::MATCH_SECTION_EXACT, "DummySender::sendSignalJob()", m_targPos);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

void TestJobDataHandler::DummySender::sendSignalJob(const TSTchannelPos& expectedTargetPos)
{
  // Check input value
  if (m_targPos->get() == expectedTargetPos)
  {
    m_base->log(L"DummySender sendSignalJob:\n   check and access TST_TargetPos (org. programmed) --> %g; %g\n", m_targPos->get().m_pos[0], m_targPos->get().m_pos[1]);
  }
  else
  {
    m_base->error(L"DummySender sendSignalJob:\n   wrong value in TST_TargetPos (org. programmed) --> %g; %g\n", m_targPos->get().m_pos[0], m_targPos->get().m_pos[1]);
  }

  m_base->log(L"   write none\n");
}


job::JobResult TestJobDataHandler::ErrorPath::registerOutputs(job::IJobDataHandler *handler)
{
  // even better: don't give the section ID of the writer, but the JobID
  // registerPublish will check the job priority list and determine the section by himself
  job::JobResult result = TST_PathLength::registerPublish(handler, &job::g_testExecGeometry, "ErrorPath::job2()", &m_pathLength);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = TST_InterpolatedPos::registerPublish(handler, &job::g_testPrepGeometry, "ErrorPath::job1()", &m_ipoPos);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

job::JobResult TestJobDataHandler::ErrorPath::registerInputs(job::IJobDataHandler *handler)
{
  // even better: give the JobID of the reader + the required section ID
  // this way, registerPublish can check for plausibility (required section ID have to be smaller than section id of the reader job)
  job::JobResult result = TST_TargetPos::registerRead(handler, &job::g_testTargetPosReady, job::SectionMatchMode::MATCH_SECTION_BEFORE, "ErrorPath::job1()", m_targPos);
  if (job::jobStatusFailed(result))
  {
    return result;
  }
  result = TST_InterpolatedLength::registerRead(handler, &job::g_testExecIpo, job::SectionMatchMode::MATCH_SECTION_BEFORE, "ErrorPath::job2()", m_ipoLength);
  if (job::jobStatusFailed(result))
  {
    return result;
  }

  return job::JobResult::STS_OK;
}

void TestJobDataHandler::ErrorPath::job1(const double pathLength, const TSTchannelPos& expectedTargetPos)
{
  // Check input value
  if (m_targPos->get() == expectedTargetPos)
  {
    m_base->log(L"ErrorPath job1:\n   check and access TST_TargetPos --> %g; %g\n", m_targPos->get().m_pos[0], m_targPos->get().m_pos[1]);
  }
  else
  {
    m_base->error(L"ErrorPath job1:\n   wrong value in TST_TargetPos --> %g; %g\n", m_targPos->get().m_pos[0], m_targPos->get().m_pos[1]);
  }

  // Set output value
  m_base->log(L"   write TST_PathLength to %g\n", pathLength);
  m_pathLength.set(pathLength);
}

void TestJobDataHandler::ErrorPath::job2(const TSTchannelPos& ipoPosition, const double expectedIpoLength)
{
  // Check input value
  if (m_ipoLength->get() == expectedIpoLength)
  {
    m_base->log(L"ErrorPath job2:\n   check and access TST_InterpolatedLength --> %g\n", m_ipoLength->get());
  }
  else
  {
    m_base->error(L"ErrorPath job2:\n   wrong value in TST_InterpolatedLength --> %g\n", m_ipoLength->get());
  }

  // Set output value
  m_base->log(L"   write TST_InterpolatedPos to (%g; %g)\n", ipoPosition.m_pos[0], ipoPosition.m_pos[1]);
  m_ipoPos.set(ipoPosition);
}
