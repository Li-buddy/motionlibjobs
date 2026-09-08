#include "stdafx.h"

#include "test_prep_zones.h"

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_data_defs.h"


#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

REGISTER_TEST(TestPrepZones);
REGISTER_TEST_TO_GROUP(TestPrepZones, JobTest);
REGISTER_TEST_TO_GROUP(TestPrepZones, AutoTest);


using namespace motion::core::job;
using namespace motion::core::cmd;
using namespace motion::core;



const std::vector<TestPrepZones::TestCase> TestPrepZones::s_testCases
{
  // name                                         velStart  accStart   zones of the commands                               expPrepCmds       expReturn
  {L"1 single zone, enough way",                     4,        2,       {{{{4, 2, 0}}}},                                      1,           JobResult::STS_OK },
  {L"2 two zones, enough way, same limits",          4,        2,       {{{{2, 2, 0}, {2, 2, 0}}}},                           1,           JobResult::STS_OK },
  {L"3 two cmds, enough way, same limits",           4,        2,       {{{{2, 2, 0}}}, {{{2, 2, 0}}}},                       2,           JobResult::STS_OK },
  {L"4 first cmds without zones",                    4,        2,       {{{}}, {{{2, 2, 0}}}},                                1,           JobResult::STS_OK },
  {L"5 second cmds without zones, way too short",    4,        2,       {{{{2, 2, 0}}}, {{}}},                                2,           JobResult::STS_OK },
  {L"6 two zones, zone 1 enough way",                4,        2,       {{{{6, 2, 0}, {2, 2, 0}}}},                           1,           JobResult::STS_OK },
  {L"7 two cmds, cmds 1 enough way",                 4,        2,       {{{{6, 2, 0}}}, {{{2, 2, 0}}}},                       1,           JobResult::STS_OK },
  {L"8 three cmds, cmds 2 low limits",               4,        2,       {{{{2, 2, 0}}}, {{{2, 1, 0}}}, {{{2, 2, 0}}}},        3,           JobResult::STS_OK },
  {L"9 three cmds, cmds 1 enough way",               4,        2,       {{{{4.5, 2, 0}}}, {{{2, 1, 0}}}, {{{2, 2, 0}}}},      1,           JobResult::STS_OK },
  {L"10 three cmds, cmds 2 low limits, jrk",         4,        2,       {{{{2, 2, 0}}}, {{{2, 1, 16}}}, {{{2, 2, 0}}}},       3,           JobResult::STS_OK },
};

// create myCmd with a single zone; vel and acc (start values of the break ramp) will be set directly
const TestPrepZones::TestCaseCmd TestPrepZones::s_myCmdData {{{1, 0, 1}}};


HRESULT TestPrepZones::doTest()
{
  HRESULT res = S_OK;

  res |= testFails( );
  res |= testFunction();
  res |= testManyCmds();

  log(L"\n");

  return res;
}

HRESULT TestPrepZones::testFails()
{
  log(L"\n\n<b><BLUE>------- Test some error handling ---------</BLUE></b>");

  PrepareZones contMotion;
  test::MockJobDataHandler jdh;
  log(L"\nTry run registerInputs() with empty jobDataHandler (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(contMotion.registerInputs(&jdh), L"Command should return ERR_DATA_NEVER_WRITTEN.", JobResult::ERR_DATA_NEVER_WRITTEN);
  DynamicLimits dynLim;
  RETURN_TEST_RESULT_S(DynamicLimits::registerPublish(&jdh, &SectionNameList::g_prepDynLimits, "dummy", &dynLim), L"\nCan't register output!", JobResult::STS_OK);
  log(L"\nTry run registerInputs() with some (but not all) data in jobDataHandler (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(contMotion.registerInputs(&jdh), L"Command should return ERR_DATA_NEVER_WRITTEN.", JobResult::ERR_DATA_NEVER_WRITTEN);
  IObjPtr objPtr;
  RETURN_TEST_RESULT_S(IObjPtr::registerPublish(&jdh, &SectionNameList::g_objData, "dummy", &objPtr), L"\nCan't register output!", JobResult::STS_OK);
  log(L"\nTry run registerInputs() with nullptr in data in jobDataHandler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(contMotion.registerInputs(&jdh), L"Command should return ERR_INVALID_POINTER.", JobResult::ERR_INVALID_POINTER);

  return S_OK;
}

HRESULT TestPrepZones::testFunction()
{
  log(L"\n\n<b><BLUE>------- Test main functionality ---------</BLUE></b>");
  HRESULT res = S_OK;
  for (const auto& testCase : s_testCases)
  {
    res |= runSingleTestCase(testCase);
  }
  return res;
}

HRESULT TestPrepZones::testManyCmds()
{
  TestCase testCase {
    .m_name = L"Test with many commands",       // name of the test
    .m_velStart = 5.0,                          // velocity limit of last zone of the current command
    .m_accStart = 0.5,                          // acceleration limit of last zone of the current command
    .m_cmds = {},                               // all command of this test case
    .m_expCmdPrepared = 100,                    // expected number of commands prepared
    .m_expReturn = motion::core::job::JobResult::STS_OK  // expected return code (when not STS_LOOKAHEAD_REQUIRED is returned)
  };

  const double BRAKE_RAMP_LENGTH = 25.0;        // when decelerate from 5m/s to 0 with 0.5m/s^2 --> 25m way required
  const std::uint32_t NUM_CMDS = 100;           // number of commands to create (that are required to cover the brake ramp)

  for (std::uint32_t i = 0; i < NUM_CMDS; ++i)
  {
    testCase.m_cmds.push_back({{{BRAKE_RAMP_LENGTH / static_cast<double>(NUM_CMDS), 0.5, 0}}});   // each command has a single zone with some way and 0.5m/s^2 deceleration (no jerk)
  }

  auto res = runSingleTestCase(testCase);

  log(L"\nCheck diagnosis (expect warning)...");
  LOG_TEST_RESULT(m_lastMainDiag, L"\nUnexpected main diagnosis!", MAIN_DIAG_MOTION_CORE_PREP_BUFFER_WARN);
  LOG_TEST_RESULT(m_lastDetailDiag, L"\nUnexpected detail diagnosis!", DETAILED_DIAG_CONT_MOTION_REQ_PREP_CMDS);
  // note: the message states 27.5m required path length, because we add 10% safety margin in the preparation (25*1.1=27)
  LOG_TEST_RESULT_STRING(m_lastDiagMsg, L"\nUnexpected diagnosis message!", "Cmds acquired: 75; Buffer size: 100; Covered path length 18.75 m, Required path length 27.5 m");

  return res;
}

HRESULT TestPrepZones::runSingleTestCase(const TestCase& testCase)
{
  log(L"\n\n<b>Running test case \'%ls\'...</b>", testCase.m_name);
  TestEnv data(this, testCase);
  JobResult res = JobResult::STS_LOOKAHEAD_REQUIRED;
  while (res == JobResult::STS_LOOKAHEAD_REQUIRED)
  {
    res = data.m_jobList.runAllJobs();
  }
  log(L"\nCheck result of job call...");
  LOG_TEST_RESULT(res, L"\nUnexpected result!", testCase.m_expReturn);
  std::size_t prepCnt = 0;
  for (const auto& cmd : data.m_cmds)
  {
    if (cmd.m_prepared)
    {
      ++prepCnt;
    }
  }
  log(L"\nCheck number of prepared commands...");
  LOG_TEST_RESULT(prepCnt, L"\nUnexpected result!", testCase.m_expCmdPrepared);

  m_lastMainDiag = data.m_testObj.getDiagnosis()->getMainDiagCode();
  m_lastDetailDiag = data.m_testObj.getDiagnosis()->getDetailedDiagCode();
  m_lastDiagMsg = data.m_testObj.getDiagnosis()->getDescription();

  return S_OK;
}

TestPrepZones::TestEnv::TestEnv(TestPrepZones* test, const TestCase& data) : m_myCmd(s_myCmdData), m_testObj(test, *this, data), m_objPtr(&m_testObj)
{
  m_myCmd.m_frame.setCmd(&m_myCmd.m_cmd);
  m_myCmd.m_frame.setCmdID(1);
  m_myCmd.prepare(data.m_velStart, data.m_accStart);   // create the initial zone
  m_myCmd.m_zoneMgr.getFirstZoneOfCmd()->m_effectiveLimits.m_velMax = data.m_velStart;
  m_myCmd.m_zoneMgr.getFirstZoneOfCmd()->m_effectiveLimits.m_accMax = data.m_accStart;
  IObjPtr::registerPublish(&m_myCmd.m_jdh, &SectionNameList::g_objData, "TestEnv", &m_objPtr);
  cmd::DynamicLimits::registerPublish(&m_myCmd.m_jdh, &SectionNameList::g_cmdData, "TestEnv", &m_limData);
  auto& dynLim = m_limData.getRef();
  dynLim.m_vel = data.m_velStart;
  dynLim.m_acc = data.m_accStart;
  dynLim.m_dec = data.m_accStart;

  // create all commands
  std::uint64_t cnt = 10;   // start with CmdID=10
  m_cmds.reserve(data.m_cmds.size());
  for (const auto& cmdData : data.m_cmds)
  {
    m_cmds.emplace_back(cmdData);
    m_cmds.back().m_frame.setCmd(&m_cmds.back().m_cmd);
    m_cmds.back().m_frame.setCmdID(cnt++);
  }

  // allow myCmd to do a single step look ahead via ZoneManager
  m_myCmd.m_zoneMgr.setSingleLHZones(&m_cmds.front().m_zoneMgr);

  m_contMotion.setLookAheadSteps(1);      // do only singe step look ahead, that we see some result
  m_contMotion.addJobsToPrepare(&m_jobList);
  m_contMotion.registerInputs(&m_myCmd.m_jdh);
}

TestPrepZones::TestDataCmd::TestDataCmd(const TestCaseCmd& data) : m_cmdPtr(&m_cmd), m_zmgr(&m_zoneMgr), m_testData(data)
{
  if (!data.m_zones.empty())
  {
    // when there are zones --> add the zone manager to the job data handler
    IZoneMgr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestDataCmd", &m_zmgr);
  }
  ICmdPtr::registerPublish(&m_jdh, &SectionNameList::g_cmdData, "TestDataCmd", &m_cmdPtr);
}

void TestPrepZones::TestDataCmd::prepare(double vel, double acc)
{
  m_zoneMgr.clearZoneVector();
  for (const auto& test : m_testData.m_zones)
  {
    ipo::Zone newZone;
    newZone.m_effectiveLimits.m_velMax = vel;
    newZone.m_effectiveLimits.m_accMax = acc;
    newZone.m_effectiveLimits.m_decMax = test.m_dec;
    newZone.m_effectiveLimits.m_jrkDecMax = test.m_jrk;
    newZone.m_effectiveLimits.m_wayStart = 0.0;
    newZone.m_effectiveLimits.m_wayEnd = test.m_dWay;
    newZone.m_effectiveLimits.m_dWay = test.m_dWay;
    m_zoneMgr.pushBackZone(newZone);
  }
  m_prepared = true;
}

JobResult TestPrepZones::TestLookAhead::requireAndGetData(std::vector<IJobDataHandler*>& jdh, std::size_t cnt, ICmd* startCmd)
{
  jdh.clear();

  // simulate look ahead: when the command have not yet been seen --> return LOOKAHEAD_REQUIRED else create the zones and return STS_OK
  if (m_seen.find(startCmd) == m_seen.end())
  {
    // not seen yet
    m_seen.insert(startCmd);          // cppcheck-suppress stlFindInsert ; Accepted: easier to understand this way (instead of just calling the inserts and check on the result)
    return JobResult::STS_LOOKAHEAD_REQUIRED;
  }

  // find the start command in the test data
  auto cmdIt = std::find_if(m_testEnv.m_cmds.begin(), m_testEnv.m_cmds.end(), [startCmd](const TestDataCmd& check) { return &check.m_cmd == startCmd; });
  if (cmdIt == m_testEnv.m_cmds.end())
  {
    // the start command is not in the list, but it might be myCmd
    if (startCmd != &m_testEnv.m_myCmd.m_cmd)
    {
      m_test->error(L"%ls:%u: given command is not known!", test::StringHelper::utf8ToWide(__FILE__).c_str(), __LINE__);
      return JobResult::ERR_NOK;
    }
    // in this case set the iterator to the first command in the list
    cmdIt = m_testEnv.m_cmds.begin();
  }
  else
  {
    // cmdIt points to the startCmd, now increment, that it points to the first command of look ahead
    ++cmdIt;
  }

  // "prepare the commands" --> create the zones
  while (cmdIt != m_testEnv.m_cmds.end())
  {
    jdh.push_back(&cmdIt->m_jdh);
    m_newestCmd = &cmdIt->m_cmd;
    cmdIt->prepare(m_testCase.m_velStart, m_testCase.m_accStart);
    --cnt;
    if (cnt == 0)
    {
      // prepared enough
      return JobResult::STS_OK;
    }

    ++cmdIt;
  }

  // not enough commands available
  return JobResult::ERR_DATA_NOT_EXIST;
}

ipo::Zone* TestPrepZones::TestZoneMgr::getNextZone(const ipo::Zone* actZone)
{
  if (m_zmgr && (actZone == getLastZoneOfCmd()))
  {
    return m_zmgr->getFirstZoneOfCmd();
  }
  return test::MockZoneManager::getNextZone(actZone);
}
