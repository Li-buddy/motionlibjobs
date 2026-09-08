#include "stdafx.h"
#include <cmath>

#include "test_job_obj_active_plane.h"

#include "geometry/job_obj_active_plane.h"

#include "mockup_pool.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"

REGISTER_TEST(TestJobObjActivePlane);
REGISTER_TEST_TO_GROUP(TestJobObjActivePlane, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjActivePlane, AutoTest);


using namespace motion::core::job;
using namespace motion::core;

HRESULT TestJobObjActivePlane::doTest()
{
  HRESULT res = S_OK;

  res |= testFails();
  res |= testMisc();
  res |= testInterface();

  return res;
}

HRESULT TestJobObjActivePlane::testFails()
{
  log(L"\n<BLUE><b>------- do test cases with fails -------</b></BLUE>");

  JobObjActivePlane jo;

  {
    test::MockJobList jobList;
    log(L"\ncall addJobsToJoblist() with nullptr as parameter...");
    LOG_TEST_RESULT(jo.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);
    log(L"\ncall addJobsToJoblist() with valid parameter...");
    LOG_TEST_RESULT(jo.addJobsToJoblist(&jobList, JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"\nExpected error!", JobResult::ERR_JOBLIST_IS_EMPTY);
  }

  {
    test::MockJobDataHandler jdh;
    log(L"\ncall registerOutputs() with nullptr as JobDataHandler...");
    LOG_TEST_RESULT(jo.registerOutputs(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);
    log(L"\ncall registerOutputs() twice, which lead to an error, because it tried to publish the data twice...");
    LOG_TEST_RESULT(jo.registerOutputs(&jdh), L"\nExpected success at the first call!", JobResult::STS_OK);
    LOG_TEST_RESULT(jo.registerOutputs(&jdh), L"\nExpected error at the second call!", JobResult::ERR_DATA_DOUBLE_WRITE);
  }

  {
    test::MockJobDataHandler jdh;
    log(L"\ncall registerInputs() with nullptr as JobDataHandler...");
    LOG_TEST_RESULT(jo.registerInputs(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_POINTER);
    log(L"\ncall registerInputs() without any data registered...");
    LOG_TEST_RESULT(jo.registerInputs(&jdh), L"\nExpected error!", JobResult::ERR_DATA_NEVER_WRITTEN);
  }

  {
    log(L"\ncall setJobData() with nullptr...");
    LOG_TEST_RESULT(jo.setJobData(nullptr), L"\nExpected error!", JobResult::ERR_INVALID_PARAMETER);
    log(L"\ncall setJobData() with invalid container type...");
    IGeometryReadPtr geoRead;
    LOG_TEST_RESULT(jo.setJobData(&geoRead), L"\nExpected error!", JobResult::ERR_INVALID_PARAMETER);
  }

  {
    log(L"\ncall getPlaneCoordIdx(idx) with invalid parameter...");
    LOG_TEST_RESULT(jo.getPlaneCoordIdx(static_cast<cmd::ActivePlaneCoordIdx>(100)), L"\nExpected 255!", UNSET_IDX);
    log(L"\ncall getPlaneCoordIdx() with invalid set jobData...");
    cmd::OptActivePlaneData jobData {{static_cast<cmd::ActivePlane>(100), false}};
    LOG_TEST_RESULT(jo.setJobData(&jobData), L"\nCan't set JobData!", JobResult::STS_OK);
    const std::array<std::uint8_t, MAX_POS_CRDS> expect {UNSET_IDX, UNSET_IDX, UNSET_IDX};
    LOG_TEST_RESULT_ANY(jo.getPlaneCoordIdx() == expect, L"\nExpected {255,255,255}!");
  }

  {
    log(L"\ncall isPlaneCoordAvailable(idx) with invalid parameter...");
    LOG_TEST_RESULT(jo.isPlaneCoordAvailable(static_cast<cmd::ActivePlaneCoordIdx>(100)), L"\nExpected 255!", false);
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjActivePlane::testMisc()
{
  log(L"\n<BLUE><b>------- do test cases of miscellaneous functions -------</b></BLUE>");

  JobObjActivePlane jo;

  {
    log(L"\ntry to create a new instance...");
    auto newInstance = jo.createNew();
    LOG_TEST_RESULT_SET_PTR(newInstance, L"\nExpected valid pointer!");
    log(L"\ntry to get the ID of the new instance...");
    LOG_TEST_RESULT_STRING(newInstance->getID(), L"\nGot unexpected ID!", "motion::core::job::JobObjActivePlane");
    delete newInstance;
  }

  {
    log(L"\ntry to get the JobString without any data...");
    LOG_TEST_RESULT_STRING(jo.getJobString(), L"\nGot unexpected JobString!", "activePlane(XY)");
    cmd::OptActivePlaneData jobData {{cmd::ActivePlane::ZX_PLANE, false}};
    LOG_TEST_RESULT(jo.setJobData(&jobData), L"\nCan't set JobData!", JobResult::STS_OK);
    LOG_TEST_RESULT_STRING(jo.getJobString(), L"\nGot unexpected JobString!", "activePlane(ZX)");
  }

  {
    log(L"\ntry to read the JobData...");
    auto jobData = jo.getJobData();
    LOG_TEST_RESULT_SET_PTR(jobData, L"\nExpected valid pointer!");
    auto jobDataTyped = cmd::OptActivePlaneData::safeCast(jobData);
    LOG_TEST_RESULT_SET_PTR(jobDataTyped, L"\nExpected valid pointer!");
    if (jobDataTyped)
    {
      LOG_TEST_RESULT(jobDataTyped->get().m_plane, L"\nUnexpected jobData found!", cmd::ActivePlane::ZX_PLANE);
    }
  }

  log(L"\ndone!\n");
  return S_OK;
}


HRESULT TestJobObjActivePlane::testInterface()
{
  log(L"\n<BLUE><b>------- do test cases of interface calls -------</b></BLUE>");

  JobObjActivePlane jo;
  cmd::PositionT posPCS {2, 4, 6};
  test::MockGeometryRead geoMock;
  IGeometryReadPtr geoIf {&geoMock};
  test::MockJobDataHandler jdh;
  IGeometryReadPtr::registerPublish(&jdh, &SectionNameList::g_cmdData, "TestJobObjActivePlane::testInterface()", &geoIf);

  log(L"\nRegister inputs of the JobObject...");
  RETURN_TEST_RESULT(jo.registerInputs(&jdh), L"\nCan't register inputs!", JobResult::STS_OK);

  auto poseInfo = geoMock.getKinPoseInfo();

  /// @brief Test case structure
  struct TestCase
  {
    cmd::ActivePlane m_plane;                   ///< plane, to be tested
    cmd::PosCap m_posCap;                       ///< position capability
    std::array<std::uint8_t, MAX_POS_CRDS> m_expIdx; ///< expected indexes
    cmd::PositionT m_expPos;                    ///< expected positions
  };
  const std::vector<TestCase> TEST_CASES {
    {cmd::ActivePlane::XY_PLANE, cmd::PosCap::POS_3D, {{0, 1, 2}}, {2, 4, 6}},
    {cmd::ActivePlane::YZ_PLANE, cmd::PosCap::POS_3D, {{1, 2, 0}}, {4, 6, 2}},
    {cmd::ActivePlane::ZX_PLANE, cmd::PosCap::POS_3D, {{2, 0, 1}}, {6, 2, 4}},
    {cmd::ActivePlane::UNDEF,    cmd::PosCap::POS_3D, {{0, 1, 2}}, {2, 4, 6}},
    {cmd::ActivePlane::XY_PLANE, cmd::PosCap::POS_ZX, {{0, UNSET_IDX, 2}}, {2, 0, 6}},
    {cmd::ActivePlane::YZ_PLANE, cmd::PosCap::POS_ZX, {{UNSET_IDX, 2, 0}}, {0, 6, 2}},
    {cmd::ActivePlane::ZX_PLANE, cmd::PosCap::POS_ZX, {{2, 0, UNSET_IDX}}, {6, 2, 0}},
  };

  for (const auto& tc : TEST_CASES)
  {
    log(L"\nRunning test case %ls...", test::StringHelper::utf8ToWide(cmd::activePlaneToString(tc.m_plane)).c_str());
    poseInfo.m_posCap = tc.m_posCap;
    geoMock.setKinPoseInfo(poseInfo);
    log(L"\n\tSet JobData...");
    cmd::OptActivePlaneData jobData {{tc.m_plane, false}};
    LOG_TEST_RESULT(jo.setJobData(&jobData), L"\nCan't set JobData!", JobResult::STS_OK);

    log(L"\n\tRead and check index array...");
    LOG_TEST_RESULT_ANY(jo.getPlaneCoordIdx() == tc.m_expIdx, L"\nUnexpected index array read!");
    log(L"\n\tRead and check position array 3...");
    LOG_TEST_RESULT_ANY(jo.getPlaneCoordFromPos3(posPCS) == tc.m_expPos, L"\nUnexpected position 3D read!");
    log(L"\n\tRead and check position array 2...");
    cmd::Position2DT expPos2D {tc.m_expPos.x(), tc.m_expPos.y()};
    LOG_TEST_RESULT_ANY(jo.getPlaneCoordFromPos2(posPCS) == expPos2D, L"\nUnexpected position 2D read!");

    log(L"\n\tRead and check first index...");
    LOG_TEST_RESULT(jo.getPlaneCoordIdx(cmd::ActivePlaneCoordIdx::PRIMARY_COORD), L"\nUnexpected index read!", tc.m_expIdx[0]);
    log(L"\n\tRead and check position array...");
    LOG_TEST_RESULT(jo.getPlaneCoordFromPos(posPCS, cmd::ActivePlaneCoordIdx::PRIMARY_COORD), L"\nUnexpected position read!", tc.m_expPos[0]);

    log(L"\n\tRead isPlaneCoordAvailable()...");
    for (std::uint32_t idx = 0; idx < MAX_POS_CRDS; ++idx)
    {
      LOG_TEST_RESULT(jo.isPlaneCoordAvailable(static_cast<cmd::ActivePlaneCoordIdx>(idx)), L"\nUnexpected result!", tc.m_expIdx[idx] != UNSET_IDX);
    }
  }

  {
    log(L"\n\nSet pose coordinates and check result...");
    poseInfo.m_posCap = cmd::PosCap::POS_ZX;
    geoMock.setKinPoseInfo(poseInfo);
    cmd::OptActivePlaneData jobData {{cmd::ActivePlane::ZX_PLANE, false}};
    LOG_TEST_RESULT(jo.setJobData(&jobData), L"\nCan't set JobData!", JobResult::STS_OK);
    cmd::PositionT destPos {2, 4, 6};
    cmd::PositionT newVals {10, 11, 12};  // (Z, X, Y)  but Y is ignored
    jo.setPosFromPlaneCoord3(newVals, destPos);
    LOG_TEST_RESULT_FLT(destPos[0], L"\nUnexpected position after setPose!", 11, STD_EPS);
    LOG_TEST_RESULT_FLT(destPos[1], L"\nUnexpected position after setPose!", 4, STD_EPS);
    LOG_TEST_RESULT_FLT(destPos[2], L"\nUnexpected position after setPose!", 10, STD_EPS);

  }

  {
    log(L"\n\nSet pose coordinates and check result...");
    poseInfo.m_posCap = cmd::PosCap::POS_YZ;
    geoMock.setKinPoseInfo(poseInfo);
    cmd::OptActivePlaneData jobData {{cmd::ActivePlane::ZX_PLANE, false}};
    LOG_TEST_RESULT(jo.setJobData(&jobData), L"\nCan't set JobData!", JobResult::STS_OK);
    cmd::PositionT destPos {2, 4, 6};
    cmd::Position2DT newVals {10, 11};  // (Z, X)  but X is ignored
    jo.setPosFromPlaneCoord2(newVals, destPos);
    LOG_TEST_RESULT_FLT(destPos[0], L"\nUnexpected position after setPose!", 2, STD_EPS);
    LOG_TEST_RESULT_FLT(destPos[1], L"\nUnexpected position after setPose!", 4, STD_EPS);
    LOG_TEST_RESULT_FLT(destPos[2], L"\nUnexpected position after setPose!", 10, STD_EPS);

  }

  log(L"\ndone!\n");
  return S_OK;
}
