#include "stdafx.h"
#include "test_job_obj_tool_data.h"

#include "job/job_datahandler.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "tool/job_obj_tool_data.h"


#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

REGISTER_TEST(TestJobObjToolData);
REGISTER_TEST_TO_GROUP(TestJobObjToolData, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjToolData, AutoTest);


using namespace motion::core;



const std::vector<TestJobObjToolData::TestData> TestJobObjToolData::s_testData {
  // name of testcase,                     oriCap,   rotation,     toolLengths,       radius,                                toolEdge, setName                                                                                                                                                                                                      
  {L"ToolSet1", motion::core::cmd::OriCap::ORI_1A_X, {0, 1, 0, 0}, {1.1, -2.2,  3.3}, 2.96, motion::core::cfg::ToolDataEdgeOri::ORI1, "set1" },
  {L"ToolSet2", motion::core::cmd::OriCap::ORI_3D,   {0, 0, 0, 1}, {-2.2, 8.7, -2.2}, -1.2, motion::core::cfg::ToolDataEdgeOri::ORI2, "set2" },
};

const std::vector<TestJobObjToolData::ToolEdgeTestData> TestJobObjToolData::s_toolEdgeTestData {
  // toolEdge,                                 edgeDirection
  {motion::core::cfg::ToolDataEdgeOri::NO_ORI, {0.0, 0.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI1,   {1.0, 1.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI2,   {-1.0, 1.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI3,   {-1.0, -1.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI4,   {1.0, -1.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI5,   {1.0, 0.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI6,   {0.0, 1.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI7,   {-1.0, 0.0}},
  {motion::core::cfg::ToolDataEdgeOri::ORI8,   {0.0, -1.0}},
};

HRESULT TestJobObjToolData::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- Test for JobObjToolData -------</b></BLUE>");

  res |= testRegister( );
  res |= simpleTest( );
  res |= interfaceTest( );
  res |= toolEdgeTest( );

  log(L"\n\n<BLUE><b>------- End of test for JobObjToolData ---------</b></BLUE>");

  return res;
}

HRESULT TestJobObjToolData::testRegister( )
{
  HRESULT res = S_OK;

  job::JobObjToolData jobObj;
  motion::core::cmd::OptTLD  dataContainer;
  jobObj.setJobData(&dataContainer);
  test::MockJobList joblist;

  {
    log(L"\n<BLUE><b>------- Tool Data Test -------</b></BLUE>");

    log(L"\nTry run addJobsToJoblist() with invalid joblist pointer ...");
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"joblist should be added to geometry section.", job::JobResult::ERR_INVALID_POINTER);

    log(L"\nTry run addJobsToJoblist() for joblist type backward transformation ...");
    LOG_TEST_RESULT(jobObj.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"joblist should be added to backward trafo section.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

    
  }

  log(L"\n------- Test some error handling ---------\n");  
  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( jobObj.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register outputs
    job::JobDataHandler handler;

    log(L"\nTry run registerOutputs() with valid job data handler (should return STS_OK)...");
    LOG_TEST_RESULT(jobObj.registerOutputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjToolData::simpleTest()
{
  log(L"\n\n<u>Simple test:</u>");

  job::JobObjToolData jobObj;

  log(L"\nTry run setJobData() with nullptr should always return ERR_INVALID_PARAMETER...");
  RETURN_TEST_RESULT( jobObj.setJobData(nullptr), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER );

  log( L"\nTry run createNew()..." );
  auto dummy = jobObj.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = jobObj.getID();
  if (strcmp(id, "motion::core::job::JobObjToolSelect") != 0)
  {
    error(L"getID() returned wrong ID for JobObjToolSelect, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = jobObj.getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(jobObj.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(jobObj.copyToInsertCmd(), L"Command should return true", true);

  motion::core::cmd::OptTLD  opt;
  opt.getRef().m_orgSetName = "SuperCool!";
  log(L"\nSet job data and read it back...");
  LOG_TEST_RESULT(jobObj.setJobData(&opt), L"Command should return STS_OK.", job::JobResult::STS_OK);
  auto container = jobObj.getJobData();
  auto jobData = motion::core::cmd::OptTLD::safeCast(container);
  LOG_TEST_RESULT_SET_PTR(jobData, L"Pointer must be valid!");
  LOG_TEST_RESULT_STRING(jobData->get().m_orgSetName, L"Commanded value should be \'SuperCool!\'", "SuperCool!");

  return S_OK;
}

HRESULT TestJobObjToolData::interfaceTest()
{
  log(L"\n\n<u>Interface test for tool data</u>");
  HRESULT res = S_OK;

  for (const auto& test : s_testData)
  {
    res |= singleInterfaceTest(test);
  }

  return res;
}

HRESULT TestJobObjToolData::toolEdgeTest()
{
  log(L"\n\n<u>Test for tool edge conversion</u>");
  HRESULT res = S_OK;

  for (const auto& test : s_toolEdgeTestData)
  {
    res |= singleToolEdgeTest(test);
  }

  return res;
}

HRESULT TestJobObjToolData::singleInterfaceTest(const TestData& test)
{
  HRESULT res = S_OK;

  log(L"\n\ntest case %ls...", test.m_name);

  job::JobObjToolData jobObj;
  motion::core::cmd::OptTLD  dataContainer;
  motion::core::cmd::OptionTLDT* toolData = &dataContainer.getRef();

  log(L"\nInit tool data..");
  toolData->m_rotationCap = test.m_rotCap;
  toolData->m_rotation = test.m_rotation;
  toolData->m_offset = test.m_offset;
  toolData->m_edgeRadius = test.m_radius;
  toolData->m_edgeOri = test.m_edgeOri;
  toolData->m_orgSetName = test.m_setName;
  jobObj.setJobData(&dataContainer);

  auto rotCap = jobObj.getRotationCap();
  LOG_TEST_RESULT(rotCap, L"\nUnexpected rotation capability value found!", test.m_rotCap);

  auto rotation = jobObj.getRotation();
  for (std::uint32_t i = 0; i <= MAX_ORI_CRDS; i++)
  {
    double delta = fabs(rotation.coeffs()[i] - test.m_rotation.coeffs()[i]);
    if (delta > 1E-12)
    {
      error(L"Not exptected value for tool rotation at index %d. getRotation=%f expRotation=%f", i, rotation.coeffs()[i], test.m_rotation.coeffs()[i]);
      break;
    }
  }

  auto offset = jobObj.getLenghthsVector();
  LOG_TEST_RESULT_ANY(offset.isApprox(test.m_offset, STD_EPS), L"\nUnexpected tool lengths found!");

  double radius = jobObj.getRadius();
  LOG_TEST_RESULT(radius, L"\nUnexpected radius value found!", test.m_radius);

  auto edge = jobObj.getEdgeOri();
  LOG_TEST_RESULT(edge, L"\nUnexpected tool edge found!", test.m_edgeOri);

  auto name = jobObj.getName();
  LOG_TEST_RESULT_STRING(name, L"\nUnexpected st name found!", test.m_setName);

  return res;
}

HRESULT TestJobObjToolData::singleToolEdgeTest(const ToolEdgeTestData& test)
{
  HRESULT res = S_OK;

  job::JobObjToolData jobObj;
  motion::core::cmd::OptTLD  dataContainer;
  motion::core::cmd::OptionTLDT* toolData = &dataContainer.getRef();

  log(L"\nTool edge %u:  ", test.m_edgeOri);
  toolData->m_edgeOri = test.m_edgeOri;
  jobObj.setJobData(&dataContainer);

  auto dir = jobObj.getEdgeDir();
  LOG_TEST_RESULT_ANY(dir.isApprox(test.m_expOriDir, 1E-12), L"\nUnexpected edge direction found!");

  return res;
}
