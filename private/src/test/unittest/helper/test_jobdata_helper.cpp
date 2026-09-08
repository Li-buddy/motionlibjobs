#include "stdafx.h"
#include <string>
#include <algorithm>

#include "motion/jobs/job_named_type.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "test_jobdata_helper.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "job/job_data_id_mgr.h"
#include "job/job_datahandler.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/test/string_helper.h"
#include "motion/test/result_helper.h"
#include "motion/test/test_helper.h"
#include "motion/jobs/helper/jobdata_helper.h"

REGISTER_TEST(TestJobDataHelper);
REGISTER_TEST_TO_GROUP(TestJobDataHelper, JobTest);
REGISTER_TEST_TO_GROUP(TestJobDataHelper, AutoTest);

using namespace motion::core;

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Constructor/Destructor

TestJobDataHelper::TestJobDataHelper()
{
}

TestJobDataHelper::~TestJobDataHelper(void)
{
}


///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
//
// Test


HRESULT TestJobDataHelper::doTest()
{
  HRESULT res = S_OK;
  res |= testToString();

  return res;
}


HRESULT TestJobDataHelper::testToString()
{
  HRESULT res = S_OK;

  log(L"\n\n----------------------------- Test named type to string -----------------------------\n");

  ObjKinData          m_ObjKinData         ;m_ObjKinData.getRef()={0};          log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_ObjKinData         ).c_str()).c_str());
  ObjKinStm           m_ObjKinStm          ;m_ObjKinStm.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_ObjKinStm          ).c_str()).c_str()); 
  ObjKinCfg           m_ObjKinCfg          ;m_ObjKinCfg.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_ObjKinCfg          ).c_str()).c_str()); 
  ObjAxsData          m_ObjAxsData         ;m_ObjAxsData.getRef()={0};          log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_ObjAxsData         ).c_str()).c_str());
  ObjAxsCfg           m_ObjAxsCfg          ;m_ObjAxsCfg.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_ObjAxsCfg          ).c_str()).c_str()); 
  ObjAxsStm           m_ObjAxsStm          ;m_ObjAxsStm.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_ObjAxsStm          ).c_str()).c_str()); 
  IObjPtr             m_IObjPtr            ;m_IObjPtr.getRef()={0};             log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IObjPtr            ).c_str()).c_str()); 
  ICmdPtr             m_ICmdPtr            ;m_ICmdPtr.getRef()={0};             log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_ICmdPtr            ).c_str()).c_str()); 
  IJobObjIpoKinPtr    m_IJobObjIpoKinPtr   ;m_IJobObjIpoKinPtr.getRef()={0};    log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IJobObjIpoKinPtr   ).c_str()).c_str());
  IpoAxsPos           m_IpoAxsPos          ;m_IpoAxsPos.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoAxsPos          ).c_str()).c_str()); 
  IpoAxsVel           m_IpoAxsVel          ;m_IpoAxsVel.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoAxsVel          ).c_str()).c_str()); 
  IpoAxsAcc           m_IpoAxsAcc          ;m_IpoAxsAcc.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoAxsAcc          ).c_str()).c_str()); 
  IpoAxsJrk           m_IpoAxsJrk          ;m_IpoAxsJrk.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoAxsJrk          ).c_str()).c_str()); 
  IpoKinPos           m_IpoKinPos          ;m_IpoKinPos.getRef()={};            log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoKinPos          ).c_str()).c_str()); 
  IpoKinVel           m_IpoKinVel          ;m_IpoKinVel.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoKinVel          ).c_str()).c_str()); 
  IpoKinAcc           m_IpoKinAcc          ;m_IpoKinAcc.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoKinAcc          ).c_str()).c_str()); 
  IpoKinJrk           m_IpoKinJrk          ;m_IpoKinJrk.getRef()={0};           log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_IpoKinJrk          ).c_str()).c_str()); 
  TargetIpoDistance   m_TargetIpoDistance  ;m_TargetIpoDistance.getRef()={0};   log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_TargetIpoDistance  ).c_str()).c_str());
  InterpolatedLength  m_InterpolatedLength ;m_InterpolatedLength.getRef()={0};  log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_InterpolatedLength ).c_str()).c_str());
  InterpolatedTime    m_InterpolatedTime   ;m_InterpolatedTime.getRef()={0};    log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_InterpolatedTime   ).c_str()).c_str()); 
  KinStartPos         m_KinStartPos        ;m_KinStartPos.getRef()={};          log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_KinStartPos        ).c_str()).c_str()); 
  GeometryInputLength m_GeometryInputLength;m_GeometryInputLength.getRef()={0}; log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_GeometryInputLength).c_str()).c_str());
  KinematicsPos       m_KinematicsPos      ;m_KinematicsPos.getRef()={};        log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_KinematicsPos      ).c_str()).c_str()); 
  BwdTrafoPos         m_BwdTrafoPos        ;m_BwdTrafoPos.getRef()={};          log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_BwdTrafoPos        ).c_str()).c_str()); 
  FwdTrafoPos         m_FwdTrafoPos        ;m_FwdTrafoPos.getRef()={};          log(L"\n%s",test::StringHelper::utf8ToWide(test::JobDataHelper::toString(&m_FwdTrafoPos        ).c_str()).c_str()); 

  return res;
}
