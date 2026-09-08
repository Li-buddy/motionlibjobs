/// @file
///
/// This file is part of the motion library and implements a helper for the job object MCS.
/// It can be used, to implement unit tests, that use a joint transformation.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include "motion/jobs/helper/mcs_helper.h"
#include "mockup_pool.h"

#include "motion/base/interface/i_obj_factory.h"
#include "job/job_list.h"
#include "job/job_list_reentrant.h"
#include "geometry/job_obj_mcs.h"
#include "motion/jobs/ext_dep_mgr.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace test;
using namespace motion::core::job;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

MCSHelper::MCSHelper(::motion::core::IObjKin* kinObj, ::motion::core::job::IJobDataHandler* jdh, ::motion::core::job::IJobList* prepJL, ::motion::core::job::IJobList* geoJL, ::motion::core::job::IJobList* fwdTrafoJL, ::motion::core::job::IJobList* bwdTrafoJL)
{
  if (kinObj)
  {
    m_kinObjUse = kinObj;
  }
  else
  {
    m_kinObj.reset(new MockKinObject());
    m_kinObjUse = m_kinObj.get();
  }

  if (jdh)
  {
    m_jdhUse = jdh;
  }
  else
  {
    m_jdh.reset(new MockJobDataHandler());
    m_jdhUse = m_jdh.get();
  }

  if (prepJL)
  {
    m_prepJLuse = prepJL;
  }
  else
  {
    m_prepJL.reset(new JobList());      // use real JobList, to have full functionality
    m_prepJLuse = m_prepJL.get();
  }

  if (geoJL)
  {
    m_geoJLuse = geoJL;
  }
  else
  {
    m_geoJL.reset(new JobList());      // use real JobList, to have full functionality
    m_geoJLuse = m_geoJL.get();
  }

  if (fwdTrafoJL)
  {
    m_fwdTrafoJLuse = fwdTrafoJL;
  }
  else
  {
    m_fwdTrafoJL.reset(new JobListReentrant());      // use real JobList, to have full functionality
    m_fwdTrafoJLuse = m_fwdTrafoJL.get();
  }

  if (bwdTrafoJL)
  {
    m_bwdTrafoJLuse = bwdTrafoJL;
  }
  else
  {
    m_bwdTrafoJL.reset(new JobListReentrant());      // use real JobList, to have full functionality
    m_bwdTrafoJLuse = m_bwdTrafoJL.get();
  }

  m_mcsJO.reset(new JobObjMCS());
}

MCSHelper::~MCSHelper()
{
  motion::jobs::ExtDepMgr::getInstance()->setObjFactory(nullptr);
}

HRESULT MCSHelper::initAll(JntTrafoType jntTrafoType)
{
  bool registerTrafo = registerJntTrafo() == S_OK;
  bool setTrafoParam = setMCSParameter(jntTrafoType) == S_OK;
  bool registerOut = registerOutputs() == S_OK;
  bool registerIn = registerInputs() == S_OK;
  bool registerJobs = addJobsToJoblist() == S_OK;

  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"Add1", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Add2", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"O1", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"O2", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"O3", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::ROTATIONAL, true},
                                                                                  {"Y", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"X", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Z", motion::core::KinAxsDir::POSITIVE, ::motion::core::cfg::AxsType::LINEAR, true}};
  static_cast<MockObjMaster*>(m_kinObjUse->toIObj()->getMaster())->setSlaveData(slaveData);

  return registerTrafo && setTrafoParam && registerOut && registerIn && registerJobs ? S_OK : E_FAIL;
}

HRESULT test::MCSHelper::registerJntTrafo()
{
  std::unique_ptr<::motion::core::IAmCreatable> jntTrafo {new MockJointTrafoSet()};

  auto objFactory = motion::jobs::ExtDepMgr::getInstance()->getObjFactory();
  if (!objFactory)
  {
    m_objFact.reset(motion::core::getObjFactory());
    objFactory = m_objFact.get();
    motion::jobs::ExtDepMgr::getInstance()->setObjFactory(objFactory);
  }

  objFactory->registerObj(jntTrafo, ::motion::core::ObjFactoryType::AXIS_TRANSFORMATION);

  return S_OK;
}

HRESULT test::MCSHelper::setMCSParameter(JntTrafoType jntTrafoType)
{
  motion::core::cmd::OptMCS paramContainer;
  motion::core::cmd::OptionMCST& param = paramContainer.getRef();
  MockJointTrafoSet dummy;
  param.m_trafoName = dummy.getID();
  param.m_isEternal = false;
  param.m_axsOffset = {{"X", 100}, {"Y", 100}, {"Z", 100}, {"O1", 1}, {"O2", 1}, {"O3", 1}, {"Add1", 200}, {"Add2", 200}};

  switch (jntTrafoType)
  {
    case JntTrafoType::XYZ: param.m_parameters = &MOCK_PARAM_SET_XYZ; break;
    case JntTrafoType::XYZ_ORI: param.m_parameters = &MOCK_PARAM_SET_XYZ_EUL; break;
  }

  return jobStatusSucceeded(m_mcsJO->setJobData(&paramContainer)) ? S_OK : E_FAIL;
}

HRESULT MCSHelper::registerInputs()
{
  ::motion::core::JointTrafoCapabilities::registerPublishMutable(m_jdhUse, &SectionNameList::g_cmdData, "MCSHelper::registerInputs()", m_capabilities);
  m_objPtr.set(m_kinObjUse->toIObj());
  ::motion::core::IObjPtr::registerPublish(m_jdhUse, &SectionNameList::g_objData, "MCSHelper::registerInputs()", &m_objPtr);
  m_kinData.set(m_kinObjUse->getData());
  ::motion::core::ObjKinData::registerPublish(m_jdhUse, &SectionNameList::g_objData, "MCSHelper::registerInputs()", &m_kinData);
  ::motion::core::KinematicsPos::registerPublish(m_jdhUse, &SectionNameList::g_geometryMCSReady, "MCSHelper::registerInputs()", &m_kinPosGeo);
  ::motion::core::KinStartPos::registerPublish(m_jdhUse, &SectionNameList::g_commonPrepDataReady, "MCSHelper::registerInputs()", &m_kinStartPos);
  return jobStatusSucceeded(m_mcsJO->registerInputs(m_jdhUse)) ? S_OK : E_FAIL;
}

HRESULT MCSHelper::registerOutputs()
{
  return jobStatusSucceeded(m_mcsJO->registerOutputs(m_jdhUse)) ? S_OK : E_FAIL;
}

HRESULT MCSHelper::addJobsToJoblist()
{
  bool prepRes = jobStatusSucceeded(m_mcsJO->addJobsToJoblist(m_prepJLuse, JobListTypes::JOB_JOBLISTTYPE_PREPARATION));
  bool geoRes = jobStatusSucceeded(m_mcsJO->addJobsToJoblist(m_geoJLuse, JobListTypes::JOB_JOBLISTTYPE_GEOMETRY));
  bool fwdTrafoRes = jobStatusSucceeded(m_mcsJO->addJobsToJoblist(m_fwdTrafoJLuse, JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO));
  bool bwdTrafoRes = jobStatusSucceeded(m_mcsJO->addJobsToJoblist(m_bwdTrafoJLuse, JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO));
  return prepRes && geoRes && fwdTrafoRes && bwdTrafoRes ? S_OK : E_FAIL;
}
