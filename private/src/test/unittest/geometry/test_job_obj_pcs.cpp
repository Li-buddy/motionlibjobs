#include "stdafx.h"
#include "test_job_obj_pcs.h"
#include <cmath>

#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_pcs.h"

#include "motion/kinematics/interface/euler_angle.h"
#include "motion/kinematics/interface/orientation.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"
#include "motion/jobs/mockup/mock_job_list.h"
#include "motion/kinematics/helper/result_helper_kin.h"

REGISTER_TEST(TestJobObjPCS);
REGISTER_TEST_TO_GROUP(TestJobObjPCS, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjPCS, AutoTest);


using namespace motion::core;

HRESULT TestJobObjPCS::doTest()
{
  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjPCS Test -------</b></BLUE>");

  res |= testRegisterFails( false );
  res |= testRegisterFails( true );
  res |= simpleTest( );
  res |= doFwdBwdTrafoTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>");

  return res;
}

HRESULT TestJobObjPCS::testRegisterFails( bool isToolCorr )
{
  HRESULT res = S_OK;

  job::JobObjPCS pcs;
  job::JobList jobList;
  motion::core::cmd::OptPCS  pcsContainer;
  motion::core::cmd::OptionPCST *pcsValues = &pcsContainer.getRef();
  pcsValues->m_isToolCorr = isToolCorr;
  pcs.setJobData(&pcsContainer);
  test::MockJobList joblist;

  if ( isToolCorr )
  {
    log(L"\n<BLUE><b>------- PCS Tool Offset Test -------</b></BLUE>");

    log(L"\nTry run addJobsToJoblist() for joblist type geometry ...");
    LOG_TEST_RESULT(pcs.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"joblist should be added to geometry section.", job::JobResult::STS_OK);

    log(L"\nTry run addJobsToJoblist() for joblist type backward transformation ...");
    LOG_TEST_RESULT(pcs.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"joblist should be added to backward trafo section.", job::JobResult::STS_OK);

    log(L"\nTry run addJobsToJoblist() for joblist type geometry ...");
    LOG_TEST_RESULT(pcs.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"joblist should be added to forward trafo section.", job::JobResult::STS_OK);
  }
  else
  {
    log(L"\n<BLUE><b>------- PCS-MCS Trafo Test -------</b></BLUE>");

    log(L"\nTry run addJobsToJoblist() for joblist type geometry ...");
    LOG_TEST_RESULT(pcs.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"joblist should be added to geometry section.", job::JobResult::STS_OK);

    log(L"\nTry run addJobsToJoblist() for joblist type backward transformation ...");
    LOG_TEST_RESULT(pcs.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO), L"joblist should be added to backward trafo section.", job::JobResult::STS_OK);

    log(L"\nTry run addJobsToJoblist() for joblist type geometry ...");
    LOG_TEST_RESULT(pcs.addJobsToJoblist(&joblist, job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO), L"joblist should be added to forward trafo section.", job::JobResult::STS_OK);
  }

  log(L"\n------- Test some error handling ---------\n");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( pcs.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT( pcs.addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT( pcs.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID tha tis not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT( pcs.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( pcs.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT( pcs.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    job::JobDataHandler handler;

    log( L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)..." );
    LOG_TEST_RESULT( pcs.registerInputs( &handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    motion::core::KinematicsPos kinPos;
    RETURN_TEST_FAILED( KinematicsPos::registerPublish( &handler, &job::SectionNameList::g_objData, "TestJobObjPCS (not really written)", &kinPos ), L"\nCan't register output KinematicsPos" );
    KinCapabilities capabilities;
    RETURN_TEST_FAILED( KinCapabilities::registerPublish( &handler, &job::SectionNameList::g_getAbsEndPos, "TestJobObjPCS", &capabilities), L"\nCan't register output KinCapabilities");
    log(L"\nTry run registerInputs() with only some outputs defined (should return STS_OK)...");
    LOG_TEST_RESULT(pcs.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);
  }

  if (isToolCorr)
  {
    // WITH TOOL CORRECTION (output)
  }
  else
  {
    // NO TOOL CORRECTION (output)
    {
      job::JobDataHandler handler;
      KinematicsPos pos;
      RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_geometryPCSTrafo, "TestJobObjPCS (not really written)", &pos), L"\nCan't register output KinematicsPos");
      log(L"\nTry run registerOutputs() with some outputs already defined (should return ERR_DATA_DOUBLE_WRITE)...");
      LOG_TEST_RESULT(pcs.registerOutputs(&handler), L"Command should return ERR_DATA_DOUBLE_WRITE.", job::JobResult::ERR_DATA_DOUBLE_WRITE);
    }
  }

  log(L"\ndone!\n");
  return res;
}

HRESULT TestJobObjPCS::simpleTest()
{
  log(L"\n\n<u>Simple test:</u>");

  job::JobObjPCS pcs;

  log(L"\nTry run setJobData() with nullptr should always return ERR_INVALID_PARAMETER...");
  RETURN_TEST_RESULT( pcs.setJobData(nullptr), L"Command should return ERR_INVALID_PARAMETER.", job::JobResult::ERR_INVALID_PARAMETER );

  log( L"\nTry run createNew()..." );
  auto dummy = pcs.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = pcs.getID();
  if (strcmp(id, "motion::core::job::JobObjPCS") != 0)
  {
    error(L"getID() returned wrong ID for JobObjPCS, received: %ls", test::StringHelper::utf8ToWide(id).c_str());
    return E_FAIL;
  }

  log(L"\nTry run getJobString()...");
  auto jobStr = pcs.getJobString();
  log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(pcs.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(pcs.copyToInsertCmd(), L"Command should return true", true);

  motion::core::cmd::OptPCS  opt;
  opt.getRef().m_orgSetName = "SuperCool!";
  log(L"\nSet job data and read it back...");
  LOG_TEST_RESULT(pcs.setJobData(&opt), L"Command should return STS_OK.", job::JobResult::STS_OK);
  auto container = pcs.getJobData();
  auto jobData = motion::core::cmd::OptPCS::safeCast(container);
  LOG_TEST_RESULT_SET_PTR(jobData, L"Pointer must be valid!");
  LOG_TEST_RESULT_STRING(jobData->get().m_orgSetName, L"Commanded value should be \'SuperCool!\'", "SuperCool!");

  return S_OK;
}

HRESULT TestJobObjPCS::doFwdBwdTrafoTest()
{
  log(L"\n\nTest fwd/bwd trafo...");

  job::JobObjPCS pcs;
  job::JobList jobList;
  motion::core::cmd::OptPCS  pcsContainer;
  motion::core::cmd::OptionPCST* pcsValues = &pcsContainer.getRef();

  log(L"\nInit PCS data..");
  pcsValues->m_isToolCorr = false;
  pcsValues->m_rotationCap = cmd::OriCap::ORI_1D_X;
  pcsValues->m_translation = {-1, -2, -3};
  pcsValues->m_rotation = {1 / sqrt(2), 1 / sqrt(2), 0, 0};
  pcsValues->m_ofsAddAxes[2] = 2.0;
  pcs.setJobData(&pcsContainer);

  // define some necessary outputs in register them as inputs of the job object
  job::JobDataHandler handler;
  motion::core::KinematicsPos kinPos {};
  RETURN_TEST_FAILED(KinematicsPos::registerPublish(&handler, &job::SectionNameList::g_objData, "TestJobObjPCS (not really written)", &kinPos), L"\nCan't register output KinematicsPos");
  KinCapabilities capabilities;
  RETURN_TEST_FAILED(KinCapabilities::registerPublish(&handler, &job::SectionNameList::g_getAbsEndPos, "TestJobObjPCD", &capabilities), L"\nCan't register output KinCapabilities");
  LOG_TEST_RESULT(pcs.registerInputs(&handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  // write inputs
  capabilities.getRef().m_posCap = cmd::PosCap::POS_YZ;
  capabilities.getRef().m_oriCap = cmd::OriCap::ORI_1D_X;

  // create context for forward and backward trafo
  cmd::KinPose kinPoseMCS = {{{cmd::KINPOSE_VALUE_UNUSED, 20, 30}, {1, 0, 0, 0}}, {}}; // input pose
  cmd::KinPose kinPosePCSExp = {{{cmd::KINPOSE_VALUE_UNUSED, 33, -22}, {1 / sqrt(2), -1 / sqrt(2), 0, 0}}, {0,0,0,0,0,0,0,0,-2}}; // expected output pose
  KinematicsPos input(kinPoseMCS);
  KinematicsPos work(kinPoseMCS);
  job::AdditionalDataForTrafoJobList addDataForTrafoJoblist {USE_ACTIVE_CAPABILITY};
  AddDataForTrafoJobListJD addData(addDataForTrafoJoblist); // use given active capability
  job::JobListContext context;
  context.m_input = &input;
  context.m_work = &work;
  context.m_addData = &addData;


  // do forward transformation and check result.
  log(L"\nCalculate forward trafo..");
  RETURN_TEST_RESULT(pcs.fwdTrafo(context), L"Forward trafo failed!", job::JobResult::STS_OK);
  log(L"\nCompare expOutPose and forward trafo pos..");
  LOG_TEST_RESULT_KINPOSE(work.getRef(), L"\nWrong result of forward trafo!", kinPosePCSExp, geo::STD_GEO_EPS);

  // do backward calculation with output of forward calculation and check result
  // should be identical with original input
  input = work;
  log(L"\nCalculate backward trafo with the output of the forward trafo..");
  RETURN_TEST_RESULT(pcs.bwdTrafo(context), L"backward trafo failed!", job::JobResult::STS_OK);
  log(L"\nCompare inpPose and backward trafo pos..");
  LOG_TEST_RESULT_KINPOSE(work.getRef(), L"\nWrong result of backward trafo!", kinPoseMCS, geo::STD_GEO_EPS);
  KinematicsPos kinPosePCSIn(kinPosePCSExp);
  KinematicsPos kinPoseMCSOut {};
  RETURN_TEST_RESULT(pcs.bwdTrafo(kinPosePCSIn, kinPoseMCSOut), L"backward trafo failed!", job::JobResult::STS_OK);
  log(L"\nCompare inpPose and backward trafo pos..");
  LOG_TEST_RESULT_KINPOSE(kinPoseMCSOut.get(), L"\nWrong result of backward trafo!", kinPoseMCS, geo::STD_GEO_EPS);

  return S_OK;
}
