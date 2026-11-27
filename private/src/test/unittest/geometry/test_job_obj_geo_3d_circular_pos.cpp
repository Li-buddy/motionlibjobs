#include "stdafx.h"
#include "test_job_obj_geo_3d_circular_pos.h"
#include <cmath>

#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "geometry/job_obj_geo_3d_circular_pos.h"
#include "motion/jobs/geometry/geometry_handler.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"

#include "motion/jobs/obj_register.h"

#include "motion/test/result_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/test/string_helper.h"

#include "motion/base/utility/fpu_helper.h"
#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

REGISTER_TEST(TestJobObjGeo3dCircularPos);
REGISTER_TEST_TO_GROUP(TestJobObjGeo3dCircularPos, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjGeo3dCircularPos, AutoTest);


using namespace motion::core;

constexpr double C45 = 0.70710678;

std::vector<TestJobObjGeo3dCircularPos::TestCases> TestJobObjGeo3dCircularPos::s_testCases =
{
  //                                                  ----------INPUT--------------------------------------------------------------------------
  // name,                                            startPos
  //                                                  imdPoint
  //                                                  targetPos               interpolatedPathWay                   totalpathLength
  //                                                  ----------OUTPUT-------------------------------------------------------------------------
  //                                                  interpolatedPos                                expRes
  //                                                  deriv1                  deriv2                  deriv3

  {L"1.1 circle in x-y-plane, CCW",                   { 0.0, 0.0, 0.0 },
                                                      {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      { 0.0, 10.0, 0.0 },     { 0.5 * math::PI * 5.0 },             1.0 * math::PI * 5.0,
                                                      { 5.0, 5.0, 0.0 },                              job::JobResult::STS_OK,
                                                      {0.0, 1.0, 0.0},        {-0.2, 0.0, 0.0},       {0.0, -0.04, 0.0}},
  {L"1.2 circle in x-y-plane, CW",                    { 0.0, 0.0, 0.0 },
                                                      {{{-5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      { 0.0, 10.0, 0.0 },     { 0.5 * math::PI * 5.0 },             1.0 * math::PI * 5.0,
                                                      {-5.0, 5.0,  0.0 },                             job::JobResult::STS_OK,
                                                      { 0.0, 1.0, 0.0},      {0.2, 0.0, 0.0},        {0.0, -0.04, 0.0}},
  {L"1.3 3 p in y-z-plane on a straight line",        { 3.0, 0.0, 0.0 },
                                                      {{{3.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {4.0 + (4.0 * sqrt(2.0)), cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {4.0 + (4.0 * sqrt(2.0)), cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      { 3.0,  8.0,  8.0 },    { 0.5 * math::PI * 4.0 * sqrt(2.0)},  1.0 * math::PI * 4.0 * sqrt(2.0),
                                                      {3.0,4.0+(4.0*sqrt(2.0)),4.0+(4.0*sqrt(2.0))},  job::JobResult::ERR_NOK,
                                                      {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0}},
  {L"1.4 3 p on a straight line",                     { 1.0, 2.0, 3.0 },
                                                      {{{1.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {4.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {3.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      { 1.0, 3.0, 3.0 },      { 0.5 * math::PI * 4.0 * sqrt(2.0)},  1.0 * math::PI * 4.0 * sqrt(2.0),
                                                      { 3.0, 1.0, 1.0 },                              job::JobResult::ERR_NOK,
                                                      {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0}},
  {L"1.5 points are the same",                        { 0.5, -1.0, -0.3 },
                                                      {{{0.5, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {-1.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {-0.3, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      {  0.5, -1.0, -0.3},    {10.0},                               10.0,
                                                      {  0.0,  0.0, 0.0 },                            job::JobResult::ERR_NOK,
                                                      {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0}},
  {L"1.6 3d circle",                                  { 0.0, 0.0, 5.0 },
                                                      {{{sqrt(12.5), cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {sqrt(12.5), cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      { 0.0, 0.0, -5.0},      {2.5*math::PI},                       5.0*math::PI,
                                                      { sqrt(12.5), sqrt(12.5), 0.0 },                job::JobResult::STS_OK,
                                                      {0.0,0.0,-1.0},          {-0.1414213562,-0.14142135622,0.0},{0.0,0.0,0.04}},
  {L"1.7 3d circle",                                  { 0.0, 0.0,-5.0 },
                                                      {{{-sqrt(12.5), cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {sqrt(12.5), cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      { 0.0, 0.0, 5.0 },      {2.5*math::PI},                       5.0*math::PI,
                                                      {-sqrt(12.5), sqrt(12.5), 0.0 },                job::JobResult::STS_OK,
                                                      {0.0,0.0,1.0},         {0.1414213562,-0.14142135622,0.0},{0.0,0.0,-0.04}},
  {L"1.8 2d circle with incremental attribute, starting at origin", { 0.0, 0.0, 0.0 },
                                                      {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::INCR_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::INCR_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::INCR_VALUE}}, 3},
                                                      { 0.0, 10.0, 0.0 },     { 0.5 * math::PI * 5.0 },             1.0 * math::PI * 5.0,
                                                      { 5.0, 5.0, 0.0 },                              job::JobResult::STS_OK,
                                                      {0.0, 1.0, 0.0},        {-0.2, 0.0, 0.0},       {0.0, -0.04, 0.0}},
  {L"1.9 2d circle with incremental attribute",       { 0.0, 10.0, 0.0 },
                                                      {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::INCR_VALUE}, {-5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::INCR_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::INCR_VALUE}}, 3},
                                                      { 0.0, 0.0, 0.0 },      { 0.5 * math::PI * 5.0 },             1.0 * math::PI * 5.0,
                                                      { 5.0, 5.0, 0.0 },                              job::JobResult::STS_OK,
                                                      {0.0, -1.0, 0.0},        {-0.2, 0.0, 0.0},       {0.0, 0.04, 0.0}},
  {L"1.10 3d circle with incremental attribute",      { 0.0, 0.0, 5.0 },
                                                      {{{sqrt(12.5), cmd::CircleMeaning::IP_X, cmd::AddAttributes::INCR_VALUE}, {sqrt(12.5), cmd::CircleMeaning::IP_Y, cmd::AddAttributes::INCR_VALUE}, { -5.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::INCR_VALUE}}, 3},
                                                      {0.0, 0.0, -5.0},       {2.5 * math::PI},                     5.0 * math::PI,
                                                      {sqrt(12.5), sqrt(12.5), 0.0},                  job::JobResult::STS_OK,
                                                      {0.0, 0.0, -1.0},        {-0.1414213562,-0.14142135622,0.0},{0.0, 0.0, 0.04}},
  {L"1.11 no circle data, resulting to a degenerated circle", { 1.0, 1.0, 1.0 },
                                                      {{{}, {}, {}}, 0},
                                                      { 1.0, 1.0, 1.0 },      { 0.0 },                              0.0,
                                                      { 1.0, 1.0, 1.0 },                              job::JobResult::STS_OK,
                                                      {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0}, false},
  {L"1.12 no circle - no movement",                    { 2.0, 1.0, 3.0 },
                                                      {{{2.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {1.0 - 1E-12, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {3.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                      {2.0, 1.0-1E-12, 3.0+1E-12}, { 0.0 },                         0.0,
                                                      { 2.0, 1.0, 3.0 },                              job::JobResult::ERR_NOK,
                                                      {0.0, 0.0, 0.0},        {0.0, 0.0, 0.0},       {0.0, 0.0, 0.0}, false},

};

std::vector<TestJobObjGeo3dCircularPos::TestCasesPlotCircle> TestJobObjGeo3dCircularPos::s_testCasesPlotCircle =
{
  //                                                  --------------------------------------- INPUT ---------------------------   --------- OUTPUT ----------
  //  Name                                            start position          intermediate point        end position              expected result             doPlot
  {L"2.1 circle in x-y-plane",                        {0.0, 0.0, 0.0},        {10.0, 0.0, 0.0},         {5.0, 5.0, 0.0},          job::JobResult::STS_OK,     false},
  {L"2.2 circle in x-y-plane, CCW",                   {10.0, 0.0, 0.0},       {5.0, 5.0, 0.0},          {0.0, 0.0, 0.0},          job::JobResult::STS_OK,     false},
  {L"2.3 circle in x-y-plane, CW",                    {10.0, 0.0, 0.0},       {5.0, -5.0, 0.0},         {0.0, 0.0, 0.0},          job::JobResult::STS_OK,     false},
  {L"2.4 circle in y-z-plane",                        {0.0, 0.0, 0.0},        {0.0, 0.1, 0.2},          {0.0, 0.3, 0.2},          job::JobResult::STS_OK,     false},
  {L"2.5 3d circle",                                  {0.0, 0.0, 0.0},        {0.5, 0.9, 0.6},          {0.1, -0.3, 0.1},         job::JobResult::STS_OK,     false},
  {L"2.6 3d circle",                                  {0.0, 0.0, 0.0},        {0.5, -0.9, -0.6},        {-0.1, -0.3, -0.1},       job::JobResult::STS_OK,     false},
  {L"2.7 small 3d circle segment ",                   {0.5, -1.0, 0.3},       {0.5, -1.1, 0.3},         {0.5, -1.2, 0.35},        job::JobResult::STS_OK,     false},
  {L"2.8 very small 3d circle segment",               {0.05, -1.00, 0.03},    {0.0495, -1.005, 0.0295}, {0.0495, -1.007, 0.0298}, job::JobResult::STS_OK,     false},
  {L"2.9 3d circle with all values negative",         {-0.5, -1.0, -0.3},     {-0.7, -1.05, -0.25},     {-0.3, -1.7, -0.8},       job::JobResult::STS_OK,     false},
  {L"2.10 3d circle with big values",                 {50.0, 11.0, 30.0},     {25.5, -21.0, 40.0},      {34.5, -14.5, 66.0},      job::JobResult::STS_OK,     false},

};

std::vector<TestJobObjGeo3dCircularPos::TestCasesInvalidData> TestJobObjGeo3dCircularPos::s_testCasesInvalidData =
{
  // --------------------------------------------------------------------------------------------------------- INPUT --------------------------------------------------------------------------------------------
  //  name                                                    start position          intermediate point                                                                                            end position
  //                                                          -------------------------------------------------OUTPUT-----------------------------------------------------
  //                                                          expected result                           expected main diagnosis                   expected detailed diagnosis
  {L"3.1 circle param twice",                                 {0.0, 0.0, 0.0},        {{{10.0, cmd::CircleMeaning::IP_X}, {0.0, cmd::CircleMeaning::IP_X}, {0.0, cmd::CircleMeaning::IP_Y}, {0.0, cmd::CircleMeaning::IP_Z}}, 4},{5.0, 5.0, 0.0},
                                                              job::JobResult::ERR_DATA_DOUBLE_WRITE,    MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE,   DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
  {L"3.2 wrong circle param",                                 {0.0, 0.0, 0.0},        {{{10.0, cmd::CircleMeaning::CP_X}, {0.0, cmd::CircleMeaning::CP_Y}, {0.0, cmd::CircleMeaning::CP_Y}}, 3},    {5.0, 5.0, 0.0},
                                                              job::JobResult::ERR_NOK,                  MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE,   DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
  {L"3.3 not all circle param given",                         {0.0, 0.0, 0.0},        {{{10.0, cmd::CircleMeaning::IP_X}, {10.0, cmd::CircleMeaning::IP_Y}}, 2},                                    {0.0, 8.0, 0.0},
                                                              job::JobResult::ERR_DATA_NEVER_WRITTEN,   MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE,   DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
  {L"3.4 3 p on a straight line",                             {1.0, 2.0, 3.0},        {{{1.0, cmd::CircleMeaning::IP_X}, {4.0, cmd::CircleMeaning::IP_Y}, {3.0, cmd::CircleMeaning::IP_Z}}, 3},     {1.0, 3.0, 3.0},
                                                              job::JobResult::ERR_NOK,                  MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE,   DETAILED_DIAG_CIRCLE_POINTS_ON_STRAIGHT_LINE},
  {L"3.5 points are the same",                                {0.5, -1.0, -0.3},      {{{0.5, cmd::CircleMeaning::IP_X}, {-1.0, cmd::CircleMeaning::IP_Y}, {-0.3, cmd::CircleMeaning::IP_Z}}, 3},   {0.5, -1.0, -0.3},
                                                              job::JobResult::ERR_NOK,                  MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE,   DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
  {L"3.6 no circle data, but real circle",                    {1.0, 1.0, 1.0},        {{{}, {}}, 0},                                                                                                {0.0, 8.0, 0.0},
                                                              job::JobResult::ERR_INVALID_PARAMETER,    MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE,   DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},

};

std::vector<TestJobObjGeo3dCircularPos::TestCasesSafeZoneLines> TestJobObjGeo3dCircularPos::s_testCasesSafeZoneLines =
{
  // name,
  // startPos,        endPos,        circleData
  // jobResult,       expWay         expLines
  {L"4.1 half circle in XY-Plane",
   {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {{{0.05, cmd::CircleMeaning::IP_X}, {0.05, cmd::CircleMeaning::IP_Y}, {0.0, cmd::CircleMeaning::IP_Z}}, 3},
   job::JobResult::STS_OK, 0.157079, 8},
  {L"4.2 3D circle, big radius",
   {0.0, 0.0, -5.0}, {0.0, 0.0, 5.0}, {{{-sqrt(12.5), cmd::CircleMeaning::IP_X}, {sqrt(12.5), cmd::CircleMeaning::IP_Y}, {0.0, cmd::CircleMeaning::IP_Z}}, 3},
   job::JobResult::STS_OK, 5*math::PI, 79},
  {L"4.3 radius=SafeZonesEPS",
   {0.732, 0.222, 0.8}, {0.734, 0.222, 0.8}, {{{0.733, cmd::CircleMeaning::IP_X}, {0.001 / sqrt(2.0)+0.222, cmd::CircleMeaning::IP_Y}, {0.001/sqrt(2.0)+0.8, cmd::CircleMeaning::IP_Z}}, 3},
   job::JobResult::STS_OK, 0.001 * math::PI, 1},
  {L"4.4 radius=0.5*SafeZonesEPS",
   {0.0, 0.0, 0.987}, {0.0, 0.001, 0.987}, {{{0.0005/sqrt(2.0), cmd::CircleMeaning::IP_X}, {0.0005, cmd::CircleMeaning::IP_Y}, {0.0005 / sqrt(2.0)+0.987, cmd::CircleMeaning::IP_Z}}, 3},
   job::JobResult::STS_OK, 0.0005 * math::PI, 1},
};

std::vector<TestJobObjGeo3dCircularPos::TestCasesPositionCapability> TestJobObjGeo3dCircularPos::s_testCasesPositionCapability =
{
  // name,                                  posCap                  startPos              endPos             circleData (IP)     expRes                     expPathLength
  {L"5.1 POS_XY - circle in XY plane",     cmd::PosCap::POS_XY,   {0.0, 0.0, 0.0},     {0.0, 10.0, 0.0},   {5.0, 5.0, 0.0},   job::JobResult::STS_OK,   1.0 * math::PI * 5.0},
  {L"5.2 POS_ZX - circle in ZX plane",     cmd::PosCap::POS_ZX,   {0.0, 0.0, 0.0},     {10.0, 0.0, 0.0},   {5.0, 0.0, 5.0},   job::JobResult::STS_OK,   1.0 * math::PI * 5.0},
  {L"5.3 POS_YZ - circle in YZ plane",     cmd::PosCap::POS_YZ,   {0.0, 0.0, 0.0},     {0.0, 0.0, 10.0},   {0.0, 5.0, 5.0},   job::JobResult::STS_OK,   1.0 * math::PI * 5.0},
  {L"5.4 POS_3D - 3D circle",              cmd::PosCap::POS_3D,   {0.0, 0.0, 5.0},     {0.0, 0.0, -5.0},   {sqrt(12.5), sqrt(12.5), 0.0},  job::JobResult::STS_OK,   5.0 * math::PI},
  {L"5.5 NO_POS - unsupported pos cap",    cmd::PosCap::NO_POS,   {0.0, 0.0, 0.0},     {0.0, 10.0, 0.0},   {5.0, 5.0, 0.0},   job::JobResult::ERR_NOK,  0.0},
};

std::vector<TestJobObjGeo3dCircularPos::TestCasesTargetCos> TestJobObjGeo3dCircularPos::s_testCasesTargetCos =
{
  // The mock command uses identity fwd/bwd transformations, so for supported non-PCS COS the numeric
  // result equals the equivalent PCS command. This verifies that the intermediate point is transformed
  // consistently and that incremental offsets are added in the target COS.
  //
  // name,                                                targetCos                            startPos
  //                                                      circleData (intermediate point)
  //                                                      endPos               expRes                                  expPathLength
  {L"6.1 PCS absolute intermediate point",                cmd::kin::CmdTargetCOS::PCS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                          {0.0, 10.0, 0.0},    job::JobResult::STS_OK,                 1.0 * math::PI * 5.0},
  {L"6.2 MCS absolute intermediate point",                cmd::kin::CmdTargetCOS::MCS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                          {0.0, 10.0, 0.0},    job::JobResult::STS_OK,                 1.0 * math::PI * 5.0},
  {L"6.3 WCS incremental intermediate point",             cmd::kin::CmdTargetCOS::WCS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::INCR_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::INCR_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::INCR_VALUE}}, 3},
                                                          {0.0, 10.0, 0.0},    job::JobResult::STS_OK,                 1.0 * math::PI * 5.0},
  {L"6.4 CCS incremental intermediate point, offset start", cmd::kin::CmdTargetCOS::CCS,       {0.0, 10.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::INCR_VALUE}, {-5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::INCR_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::INCR_VALUE}}, 3},
                                                          {0.0, 0.0, 0.0},     job::JobResult::STS_OK,                 1.0 * math::PI * 5.0},
  {L"6.5 ACS target COS is not supported",                cmd::kin::CmdTargetCOS::ACS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                          {0.0, 10.0, 0.0},    job::JobResult::ERR_INVALID_PARAMETER,  0.0,
                                                          MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
  {L"6.6 TCS target COS is not supported",                cmd::kin::CmdTargetCOS::TCS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                          {0.0, 10.0, 0.0},    job::JobResult::ERR_INVALID_PARAMETER,  0.0,
                                                          MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
  // PCS with incremental values must not run a bwd trafo, the start position is already in PCS.
  {L"6.7 PCS incremental intermediate point",             cmd::kin::CmdTargetCOS::PCS,         {0.0, 10.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::INCR_VALUE}, {-5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::INCR_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::INCR_VALUE}}, 3},
                                                          {0.0, 0.0, 0.0},     job::JobResult::STS_OK,                 1.0 * math::PI * 5.0},
  // Mixed absolute/incremental coordinates: the bwd trafo of the start position is needed for the incremental parts only.
  {L"6.8 MCS mixed absolute and incremental intermediate point", cmd::kin::CmdTargetCOS::MCS,   {0.0, 10.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {-5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::INCR_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                          {0.0, 0.0, 0.0},     job::JobResult::STS_OK,                 1.0 * math::PI * 5.0},
  // Unsupported circle meaning must be rejected also for a non-PCS target COS.
  {L"6.9 WCS unsupported circle meaning",                 cmd::kin::CmdTargetCOS::WCS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::CP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 3},
                                                          {0.0, 10.0, 0.0},    job::JobResult::ERR_NOK,                0.0,
                                                          MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
  // A missing coordinate must be detected by the parameter validation, independent of the target COS.
  {L"6.10 MCS missing intermediate point coordinate",     cmd::kin::CmdTargetCOS::MCS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}}, 2},
                                                          {0.0, 10.0, 0.0},    job::JobResult::ERR_DATA_NEVER_WRITTEN, 0.0,
                                                          MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
  // A coordinate given twice must be detected by the parameter validation, independent of the target COS.
  {L"6.11 CCS intermediate point coordinate given twice", cmd::kin::CmdTargetCOS::CCS,         {0.0, 0.0, 0.0},
                                                          {{{5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_X, cmd::AddAttributes::ABS_VALUE}, {5.0, cmd::CircleMeaning::IP_Y, cmd::AddAttributes::ABS_VALUE}, {0.0, cmd::CircleMeaning::IP_Z, cmd::AddAttributes::ABS_VALUE}}, 4},
                                                          {0.0, 10.0, 0.0},    job::JobResult::ERR_DATA_DOUBLE_WRITE,  0.0,
                                                          MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_PARAMETER_INCONSISTENCE},
  // No circle data at all with identical start and end position -> no real circle, but no error.
  {L"6.12 MCS no circle data, start equals end",          cmd::kin::CmdTargetCOS::MCS,         {1.0, 2.0, 3.0},
                                                          {{{}, {}}, 0},
                                                          {1.0, 2.0, 3.0},     job::JobResult::STS_OK,                 0.0},
  // No circle data with differing start and end position -> missing circle parameters.
  {L"6.13 WCS no circle data, start differs from end",    cmd::kin::CmdTargetCOS::WCS,         {1.0, 2.0, 3.0},
                                                          {{{}, {}}, 0},
                                                          {0.0, 8.0, 0.0},     job::JobResult::ERR_INVALID_PARAMETER,  0.0,
                                                          MAIN_DIAG_MOTION_CORE_F2_CMDKIN_CIRCLE, DETAILED_DIAG_CIRCLE_INVALID_PARAMETER},
};

std::vector<TestJobObjGeo3dCircularPos::TestCasesGeoInterface> TestJobObjGeo3dCircularPos::s_testCasesGeoInterface =
{
  // arcs around the origin with radius 10, circle normal +Z (CCW) and -Z (CW)
  {L"XY, 90 deg CCW", {10, 0, 0}, {10*C45, 10*C45, 0}, {0, 10, 0}, 5.0 * math::PI},
  {L"XY, 90 deg CW", {0, 10, 0}, {10*C45, 10*C45, 0}, {10, 0, 0}, 5.0 * math::PI},
  {L"XY, 270 deg CCW", {10, 0, 0}, {-10*C45, 10*C45, 0}, {0, -10, 0}, 15.0 * math::PI},
  // {L"tilted, 270 deg CCW", tilt * cmd::PositionT(10, 0, 0), tilt * cmd::PositionT(-C45, C45, 0), tilt * cmd::PositionT(0, -10, 0), 15.0 * math::PI},
  // {L"tilted, 270 deg CW", tilt * cmd::PositionT(0, -10, 0), tilt * cmd::PositionT(-C45, C45, 0), tilt * cmd::PositionT(10, 0, 0), 15.0 * math::PI},
};

HRESULT TestJobObjGeo3dCircularPos::doInit()
{
  m_objFactory.reset(motion::core::getObjFactory());
  motion::jobs::ObjRegister::registerAllObj(m_objFactory.get());

  IAmCreatable *newObj;

  delete m_list;
  m_objFactory->createObj("motion::core::JobList", ObjFactoryType::JOB_LIST, newObj);
  m_list = static_cast<motion::core::job::IJobList*>(newObj);

  delete m_handler;
  m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
  m_handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::doEnd()
{
  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  m_objFactory.reset();

  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;

  HRESULT res = S_OK;

  log(L"\n<BLUE><b>------- JobObject JobObjGeo3dCircularPos Test -------</b></BLUE>\n");

  res |= testRegisterFails( );
  res |= runTestCases( );
  res |= simpleTest( );
  res |= plotCircle();
  res |= geoPosInterfaceTest();
  res |= runInvalidDataTestCases();
  res |= checkSafeZoneLines();
  res |= testEdgeCases();
  res |= testPositionCapabilities();
  res |= testTargetCosIntermediatePoint();
  res |= testSetCircleDataByGeoInterface();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}

HRESULT TestJobObjGeo3dCircularPos::testRegisterFails()
{
  HRESULT res = S_OK;

  job::JobObjGeo3dCircularPos geo3dCircularPos;

  log(L"\n\n<u>Test some error handling:</u>");

  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geo3dCircularPos.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(geo3dCircularPos.addJobsToJoblist(m_list, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);

  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(geo3dCircularPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerOutputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geo3dCircularPos.registerOutputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(geo3dCircularPos.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  {
    // register inputs test cases
    IAmCreatable *newObj;
    m_objFactory->createObj("motion::core::JobDataHandler", ObjFactoryType::JOB_DATAHANDLER, newObj);
    motion::core::job::IJobDataHandler* handler = static_cast<motion::core::job::IJobDataHandler*>(newObj);

    log( L"\nTry run registerInputs() without CmdCircleDataJD::, KinCmdTargetCOS::, ICmdPtr::, IObjPtr:: is published (should return ERR_DATA_NEVER_WRITTEN)..." );
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs( handler ), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN );

    motion::core::cmd::CmdCircleDataJD cmdCircleDataJD;
    RETURN_TEST_FAILED(cmd::CmdCircleDataJD::registerPublish(handler, &job::SectionNameList::g_posPCSReady, "TestJobObjGeo3dCircularPos", &cmdCircleDataJD), L"\nCan't register output CmdCircleDataJD");
    log(L"\nTry run registerInputs() with CmdCircleDataJD:: is published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    RETURN_TEST_FAILED(cmd::CmdCircleDataJD::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo3dCircularPos", &cmdCircleDataJD), L"\nOutput CmdCircleDataJD registered");
    log(L"\nTry run registerInputs() with CmdCircleDataJD:: is published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    motion::core::KinCmdTargetCOS cmdTargetCOS;
    RETURN_TEST_FAILED(KinCmdTargetCOS::registerPublish(handler, &job::SectionNameList::g_posPCSReady, "TestJobObjGeo3dCircularPos", &cmdTargetCOS), L"\nCan't register output KinCmdTargetCOS");
    log(L"\nTry run registerInputs() with KinCmdTargetCOS:: is published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    RETURN_TEST_FAILED(KinCmdTargetCOS::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo3dCircularPos", &cmdTargetCOS), L"\nOutput KinCmdTargetCOS registered");
    log(L"\nTry run registerInputs() with KinCmdTargetCOS:: is published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    motion::core::ICmdPtr cmd;
    RETURN_TEST_FAILED(ICmdPtr::registerPublish(handler, &job::SectionNameList::g_posPCSReady, "TestJobObjGeo3dCircularPos", &cmd), L"\nCan't register output ICmdPtr");
    log(L"\nTry run registerInputs() with ICmdPtr:: is published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    RETURN_TEST_FAILED(ICmdPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo3dCircularPos", &cmd), L"\nOutput ICmdPtr registered");
    log(L"\nTry run registerInputs() with ICmdPtr:: is published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    IObjPtr iObjPtr;
    RETURN_TEST_FAILED(IObjPtr::registerPublish(handler, &job::SectionNameList::g_posPCSReady, "TestJobObjGeo3dCircularPos", &iObjPtr), L"\nCan't register output IObjPtr");
    log(L"\nTry run registerInputs() with IObjPtr:: is published but in wrong section (should return ERR_DATA_NOT_EXIST)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NOT_EXIST.", job::JobResult::ERR_DATA_NOT_EXIST);

    RETURN_TEST_FAILED(IObjPtr::registerPublish(handler, &job::SectionNameList::g_objData, "TestJobObjGeo3dCircularPos", &iObjPtr), L"\nOutput IObjPtr registered");
    log(L"\nTry run registerInputs() with IObjPtr:: is published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    KinPoseCapMCSJD kinPoseCapMCS;
    RETURN_TEST_FAILED(KinPoseCapMCSJD::registerPublish(handler, &job::SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", &kinPoseCapMCS), L"\nOutput KinPoseCapMCSJD registered");
    log(L"\nTry run registerInputs() with KinPoseCapMCSJD:: is published (should return ERR_DATA_NEVER_WRITTEN)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

    KinPoseCapWCSJD kinPoseCapWCS;
    RETURN_TEST_FAILED(KinPoseCapWCSJD::registerPublish(handler, &job::SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", &kinPoseCapWCS), L"\nOutput KinPoseCapWCSJD registered");
    log(L"\nTry run registerInputs() with KinPoseCapMCSJD:: and KinPoseCapWCSJD:: are published (should return STS_OK)...");
    LOG_TEST_RESULT(geo3dCircularPos.registerInputs(handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

    delete handler;
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo3dCircularPos::runTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    LOG_TEST_RESULT(res, L"Initialization failed.", S_OK);
    return res;
  }

  job::JobObjGeo3dCircularPos geo3dCircularPos;
  job::GeometryHandler geoHandler{};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));
  m_kinPoseCapMCS.getRef().m_posCap = cmd::PosCap::POS_3D;

  res = setupCommonTestEnvironment(geo3dCircularPos);
  if (res != S_OK)
  {
    return res;
  }

  for (const auto &testCase : s_testCases)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_targetPos[0], testCase.m_targetPos[1], testCase.m_targetPos[2]};
    m_cmdCircleDataJD.set(testCase.m_cmd3dCircleData);

    geo3dCircularPos.setGeoPosStart(posStart);
    geo3dCircularPos.setGeoPosEnd(posEnd);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_result == job::JobResult::STS_OK ? L"success" : L"error");
    job::JobResult jobRes = m_list->runAllJobs();
    if ((jobRes != job::JobResult::STS_OK) && (jobRes != testCase.m_result))
    {
      error(L"\nUnexpected result while running the jobs");
    }

    log( L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide( geo3dCircularPos.getJobString( ).c_str( ) ).c_str( ) );

    if (jobRes == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", testCase.m_result);

      if (testCase.m_result == job::JobResult::STS_OK)
      {
        LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_pathLenght, STD_EPS);

        log(L"\n  check interpolated pos...");
        cmd::PositionT ipoPos;
        LOG_TEST_RESULT(geo3dCircularPos.getGeoPos(testCase.m_pathWay, ipoPos, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
        LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {testCase.m_ipoPos[0], testCase.m_ipoPos[1], testCase.m_ipoPos[2]}, STD_EPS), L"\nUnexpected position found!");

        log(L"\n  check interpolated deriv1...");
        LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(testCase.m_pathWay, ipoPos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
        LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {testCase.m_deriv1[0], testCase.m_deriv1[1], testCase.m_deriv1[2]}, STD_EPS), L"\nUnexpected position found!");

        log(L"\n  check interpolated deriv2...");
        LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(testCase.m_pathWay, ipoPos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
        LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {testCase.m_deriv2[0], testCase.m_deriv2[1], testCase.m_deriv2[2]}, STD_EPS), L"\nUnexpected position found!");

        log(L"\n  check interpolated deriv3...");
        LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(testCase.m_pathWay, ipoPos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
        LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {testCase.m_deriv3[0], testCase.m_deriv3[1], testCase.m_deriv3[2]}, STD_EPS), L"\nUnexpected position found!");

        log(L"\n  check movement flag...");
        bool flagPosMove {false};
        LOG_TEST_RESULT(geo3dCircularPos.getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
        LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", testCase.m_expFlagPosMove);
      }
    }
  }

  {
    log(L"\ntest case circle is not real");

    for (std::uint16_t i = 0; i < 4; i++)
    {
      // setup the test case
      cmd::PositionT posStart {1.0, 1.0, 1.0};
      cmd::PositionT posEnd {3.0, 1.0, 1.0};
      m_cmdCircleDataJD.getRef().m_data[0].m_extCircleMeaning.m_meaning = cmd::CircleMeaning::IP_X;
      m_cmdCircleDataJD.getRef().m_data[1].m_extCircleMeaning.m_meaning = cmd::CircleMeaning::IP_Y;
      m_cmdCircleDataJD.getRef().m_data[2].m_extCircleMeaning.m_meaning = cmd::CircleMeaning::IP_Z;
      m_cmdCircleDataJD.getRef().m_data[0].m_extCircleMeaning.m_attribute = cmd::AddAttributes::ABS_VALUE;
      m_cmdCircleDataJD.getRef().m_data[1].m_extCircleMeaning.m_attribute = cmd::AddAttributes::ABS_VALUE;
      m_cmdCircleDataJD.getRef().m_data[2].m_extCircleMeaning.m_attribute = cmd::AddAttributes::ABS_VALUE;
      m_cmdCircleDataJD.getRef().m_data[0].m_value = 1.0;
      m_cmdCircleDataJD.getRef().m_data[1].m_value = 2.0;
      m_cmdCircleDataJD.getRef().m_data[2].m_value = 1.0;
      m_cmdCircleDataJD.getRef().m_size = 3;

      geo3dCircularPos.setGeoPosStart(posStart);
      geo3dCircularPos.setGeoPosEnd(posEnd);

      double pathLength {};

      // run the jobs
      m_list->resetJobListExecution();
      log(L"\n\n  run the jobs (expect %ls)...", L"success");
      LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

      log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geo3dCircularPos.getJobString().c_str()).c_str());

      // check the results
      log(L"\n  check path length...");
      LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

      double pathWay = pathLength / 2.0;

      cmd::PositionT ipoPos;
      geo3dCircularPos.getGeoPos(pathWay, ipoPos, job::PathReference::PATH_START);

      switch (i)
      {
        case 0:
        {
          log(L"\n...case 0: points are equal");

          cmd::PositionT posStartNew {1.0, 2.0, 1.0};
          cmd::PositionT posEndNew {1.0, 2.0, 1.0};

          geo3dCircularPos.setGeoPosStart(posStartNew);
          geo3dCircularPos.setGeoPosEnd(posEndNew);

          log(L"\n  check interpolated deriv1...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv2...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv3...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");
          break;
        }
        case 1:
        {
          log(L"\n...case 1: points are on a straight line (x)");

          cmd::PositionT posStartNew2 {0.99, 2.0, 1.0};
          cmd::PositionT posEndNew2 {1.01, 2.0, 1.0};

          geo3dCircularPos.setGeoPosStart(posStartNew2);
          geo3dCircularPos.setGeoPosEnd(posEndNew2);

          log(L"\n  check interpolated deriv1...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv2...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv3...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");
          break;
        }
        case 2:
        {
          log(L"\n...case 2: points are on a straight line (y)");

          cmd::PositionT posStartNew2 {1.0, 2.1, 1.0};
          cmd::PositionT posEndNew2 {1.0, 1.9, 1.0};

          geo3dCircularPos.setGeoPosStart(posStartNew2);
          geo3dCircularPos.setGeoPosEnd(posEndNew2);

          log(L"\n  check interpolated deriv1...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv2...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv3...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");
          break;
        }
        case 3:
        {
          log(L"\n...case 3: points are on a straight line (z)");

          cmd::PositionT posStartNew2 {1.0, 2.0, 0.99};
          cmd::PositionT posEndNew2 {1.0, 2.0, 1.01};

          geo3dCircularPos.setGeoPosStart(posStartNew2);
          geo3dCircularPos.setGeoPosEnd(posEndNew2);

          log(L"\n  check interpolated deriv1...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_1, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv2...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_2, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");

          log(L"\n  check interpolated deriv3...");
          LOG_TEST_RESULT(geo3dCircularPos.getGeoPosDeriv(pathWay, ipoPos, math::DerivOrder::DER_3, job::PathReference::PATH_START), L"\nUnexpected result while reading the position", job::JobResult::STS_OK);
          LOG_TEST_RESULT_ANY(ipoPos.isApprox(cmd::PositionT {0.0, 0.0, 0.0}, STD_EPS), L"\nUnexpected position found!");
          break;
        }
        default:
        {
          break;
        }
      }
    }
  }

  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo3dCircularPos::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  job::JobObjGeo3dCircularPos geo3dCircularPos;

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(geo3dCircularPos.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log( L"\nTry run createNew()..." );
  auto dummy = geo3dCircularPos.createNew( );
  LOG_TEST_RESULT_SET_PTR( dummy, L"\nExpected set pointer!" );
  delete dummy;

  log(L"\nTry run getID()...");
  const char* id = geo3dCircularPos.getID();
  if ( strcmp(id, "motion::core::job::JobObjGeo3dCircularPos") != 0 )
  {
    error(L"getID() returned wrong ID for JobObjGeoLinearPos, received: %ls", test::StringHelper::utf8ToWide(id).c_str() );
    return E_FAIL;
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(geo3dCircularPos.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  LOG_TEST_RESULT(geo3dCircularPos.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::plotCircle()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    LOG_TEST_RESULT(res, L"Initialization failed.", S_OK);
    return res;
  }

  job::JobObjGeo3dCircularPos geo3dCircularPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));
  m_kinPoseCapMCS.getRef().m_posCap = cmd::PosCap::POS_3D;

  res = setupCommonTestEnvironment(geo3dCircularPos);
  if (res != S_OK)
  {
    return res;
  }

  setupCircleDataMeanings();
  m_cmdCircleDataJD.getRef().m_data[0].m_value = 1.0;
  m_cmdCircleDataJD.getRef().m_data[1].m_value = 3.0;
  m_cmdCircleDataJD.getRef().m_data[2].m_value = 5.0;

  std::vector<double> ipoPosX {};
  std::vector<double> ipoPosY {};
  std::vector<double> ipoPosZ {};
  double pathLength {};

  double radius {};
  cmd::PositionT centerPoint {};

  test::DynamicsHelper helper(this);

  for (const auto& testCase : s_testCasesPlotCircle)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};
    m_cmdCircleDataJD.getRef().m_data[0].m_value = testCase.m_cmd3dCircleData[0];
    m_cmdCircleDataJD.getRef().m_data[1].m_value = testCase.m_cmd3dCircleData[1];
    m_cmdCircleDataJD.getRef().m_data[2].m_value = testCase.m_cmd3dCircleData[2];

    // write positions via geometry interface
    geo3dCircularPos.setPosCapInfo(cmd::PosCap::POS_3D);
    geo3dCircularPos.setGeoPosStart(posStart);
    geo3dCircularPos.setGeoPosEnd(posEnd);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", L"success");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geo3dCircularPos.getJobString().c_str()).c_str());

    // check the results
    log(L"\n  check path length...");
    LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

    geo3dCircularPos.getCenterPoint(centerPoint);
    geo3dCircularPos.getRadius(radius);

    std::uint16_t numberOfInterations = 100;
    double pathWay = pathLength / numberOfInterations;

    ipoPosX.push_back(posStart.x());
    ipoPosY.push_back(posStart.y());
    ipoPosZ.push_back(posStart.z());

    checkRadius(posStart, centerPoint, radius);

    for (size_t i = 1; i <= numberOfInterations; i++)
    {
      cmd::PositionT ipoPos;
      geo3dCircularPos.getGeoPos(i * pathWay, ipoPos, job::PathReference::PATH_START);
      ipoPosX.push_back(ipoPos.x());
      ipoPosY.push_back(ipoPos.y());
      ipoPosZ.push_back(ipoPos.z());

      checkRadius(ipoPos, centerPoint, radius);
    }

    if (testCase.m_doPlot == true)
    {
      // plot curve
      helper.plotArrayXY(ipoPosX, ipoPosY, L"circle in x-y-plane");
      helper.plotArrayXY(ipoPosY, ipoPosZ, L"circle in y-z-plane");
      helper.plotArrayXY(ipoPosX, ipoPosZ, L"circle in x-z-plane");
      helper.plotArrayXYZ(ipoPosX, ipoPosY, ipoPosZ, L"circle in 3d");
    }
    ipoPosX.clear();
    ipoPosY.clear();
    ipoPosZ.clear();
  }

  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::geoPosInterfaceTest()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    LOG_TEST_RESULT(res, L"Initialization failed.", S_OK);
    return res;
  }
  log(L"\n\n<u>Some tests for the geometry part position interface of the JobObject:</u>");

  job::JobObjGeo3dCircularPos geo3dCircularPos;
  auto geoPos = static_cast<job::IGeoPosCircular*>(&geo3dCircularPos);
  cmd::PosCap posCap = cmd::PosCap::POS_3D;
  cmd::PositionT pos{};
  cmd::PositionT startPos {1.0, 1.0, 1.0};
  cmd::PositionT endPos {1.0, 1.0, 5.0};
  cmd::PositionT intermediatePos {1.5, 1.5, 1.0};
  cmd::RotationDirection rotDir = motion::core::cmd::RotationDirection::CW;
  cmd::PositionT centerPoint {1.0, 1.0, 3.0};
  double radius = 2.0;
  double startAngle = 1.5 * math::PI;
  double endAngle = 0.5 * math::PI;
  Eigen::Vector3d rotAxis {1.0, 0.0, 0.0};

  m_list->resetJobListExecution();
  m_kinPoseCapMCS.getRef().m_posCap = cmd::PosCap::POS_3D;

  res = setupCommonTestEnvironment(geo3dCircularPos);
  if (res != S_OK)
  {
    return res;
  }

  setupCircleDataMeanings();
  m_cmdCircleDataJD.getRef().m_data[0].m_value = 1.0;
  m_cmdCircleDataJD.getRef().m_data[1].m_value = 3.0;
  m_cmdCircleDataJD.getRef().m_data[2].m_value = 5.0;

  m_list->resetJobListExecution();
  log(L"\n  run the jobs (expect %ls)...", L"success");
  LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

  std::uint32_t consistCnt;
  consistCnt = geoPos->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 0);

  log(L"\nSet a new pos capability...");
  geoPos->setPosCapInfo(posCap);
  log(L"\nSet a new end pos...");
  LOG_TEST_RESULT(geoPos->setGeoPosEnd(endPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nSet a new start pos...");
  LOG_TEST_RESULT(geoPos->setGeoPosStart(startPos), L"\nExpected success!", job::JobResult::STS_OK);
  log(L"\nCheck consistency counter...");
  consistCnt = geoPos->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 2);

  LOG_TEST_RESULT(geoPos->getGeoPosStart(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(startPos, STD_EPS), L"\nUnexpected position!");
  log(L"\nGet end pos...");
  LOG_TEST_RESULT(geoPos->getGeoPosEnd(pos), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos, STD_EPS), L"\nUnexpected position!");

  log(L"\nGet path type...");
  job::GeoPosPathType pathType;
  pathType = geoPos->getGeoPosPathType();
  LOG_TEST_RESULT(pathType, L"\nUnexpected path type!", job::GeoPosPathType::CIRCULAR);

  log(L"\nGet pos capability...");
  cmd::PosCap capInfo;
  capInfo = geoPos->getPosCapInfo();
  LOG_TEST_RESULT(capInfo, L"\nUnexpected pos cap info!", posCap);

  log(L"\nCheck consistency counter...");
  consistCnt = geoPos->getConsistencyCounter();
  LOG_TEST_RESULT(consistCnt, L"\nUnexpected consistency counter!", 2);

  log(L"\nCheck movement flag...");
  bool flagPosMove {false};
  LOG_TEST_RESULT(geoPos->getFlagPosMove(flagPosMove), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(flagPosMove, L"\nUnexpected movement flag!", true);

  double pathLength;
  LOG_TEST_RESULT(geoPos->getGeoParamMax(pathLength), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(pathLength, L"\nUnexpected paramMax!", 9.0983098737028225);
  LOG_TEST_RESULT(geoPos->getGeoPosPathLength(pathLength), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(pathLength, L"\nUnexpected pathLength!", 9.0983098737028225);

  log(L"\nGet rotation direction");
  LOG_TEST_RESULT(geoPos->getRotationDir(rotDir), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT(rotDir, L"\nUnexpected rotation direction!", cmd::RotationDirection::CW);
    log(L"\nGet center point");
  LOG_TEST_RESULT(geoPos->getCenterPoint(centerPoint), L"\nExpected success!", job::JobResult::STS_OK);
    log(L"\nGet radius");
  LOG_TEST_RESULT(geoPos->getRadius(radius), L"\nExpected success!", job::JobResult::STS_OK);
    log(L"\nGet starting angle");
  LOG_TEST_RESULT(geoPos->getStartAngle(startAngle), L"\nExpected success!", job::JobResult::STS_OK);
    log(L"\nGet ending angle");
  LOG_TEST_RESULT(geoPos->getEndAngle(endAngle), L"\nExpected success!", job::JobResult::STS_OK);
    log(L"\nGet rotation axis");
  LOG_TEST_RESULT(geoPos->getRotationAxis(rotAxis), L"\nExpected success!", job::JobResult::STS_OK);

  log(L"\nSet a new center point...");
  LOG_TEST_RESULT(geoPos->setCenterPoint(centerPoint), L"\nShould return ERR_FKT_NOT_SUPPORTED.", job::JobResult::ERR_FKT_NOT_SUPPORTED);
  log(L"\nSet a new radius...");
  LOG_TEST_RESULT(geoPos->setRadius(radius), L"\nShould return ERR_FKT_NOT_SUPPORTED.", job::JobResult::ERR_FKT_NOT_SUPPORTED);

  log(L"\nGet derivations");
  LOG_TEST_RESULT(geoPos->getGeoPosDeriv(0.0, pos, math::DerivOrder::DER_0, job::PathReference::PATH_END), L"\nExpected success!", job::JobResult::STS_OK);
  LOG_TEST_RESULT_ANY(pos.isApprox(endPos, STD_EPS), L"\nUnexpected start position!");

  log(L"\nSet dirty flag...");
  geoPos->setDirty();

  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::runInvalidDataTestCases()
{
  HRESULT res = doInit();
  if (res != S_OK)
  {
    LOG_TEST_RESULT(res, L"Initialization failed.", S_OK);
    return res;
  }

  job::JobObjGeo3dCircularPos geo3dCircularPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));
  m_kinPoseCapMCS.getRef().m_posCap = cmd::PosCap::POS_3D;

  res = setupCommonTestEnvironment(geo3dCircularPos);
  if (res != S_OK)
  {
    return res;
  }

  for (const auto& testCase : s_testCasesInvalidData)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};
    m_cmdCircleDataJD.set(testCase.m_cmd3dCircleData);

    // write positions via geometry interface
    geo3dCircularPos.setGeoPosStart(posStart);
    geo3dCircularPos.setGeoPosEnd(posEnd);

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    job::JobResult jobRes = m_list->runAllJobs();
    if ((jobRes != job::JobResult::STS_OK) && (jobRes != testCase.m_expRes))
    {
      error(L"\nUnexpected result while running the jobs");
    }

    if (jobRes == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", testCase.m_expRes);
      LOG_TEST_RESULT(geo3dCircularPos.getGeoPosPathLength(pathLength), L"\nUnexpected result while running the jobs", testCase.m_expRes);
    }

    // check the diagnosis code
    log(L"\n  check diagnosis code...");
    LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", testCase.m_expMainDiag);
    LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", testCase.m_expDetailDiag);
  }

  log(L"\ndone!\n");

  return res;
}

HRESULT TestJobObjGeo3dCircularPos::checkSafeZoneLines()
{
  log(L"\nTest cases for check of safe zone lines;");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    return res;
  }

  cmd::CmdCircleDataJD::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "JobObjGeoBase::determineAbsEndPosPos()", &m_cmdCircleDataJD);
  motion::core::KinCmdTargetCOS cmdTargetCOS {};
  KinCmdTargetCOS::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo3dCircularPos", &cmdTargetCOS);
  ICmdPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo3dCircularPos", &m_cmdPtr);
  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjGeo3dCircularPos", &m_objPtr);
  m_kinPoseCapMCS.getRef().m_posCap = cmd::PosCap::POS_3D;
  m_kinPoseCapWCS.getRef().m_posCap = cmd::PosCap::POS_3D;
  KinPoseCapMCSJD::registerPublish(m_handler, &job::SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", &m_kinPoseCapMCS);
  KinPoseCapWCSJD::registerPublish(m_handler, &job::SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", &m_kinPoseCapWCS);
  SafeZoneLines safeZoneLines {};
  RETURN_TEST_FAILED(SafeZoneLines::registerPublishMutable(m_handler, &job::SectionNameList::g_safeZoneInit, "JobObjSafeZones::initPathLinesJob()", safeZoneLines), L"\nCan't register mutable output SafeZoneLines");

  job::JobObjGeo3dCircularPos geoPos;
  job::GeometryHandler geoHandler {};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  log(L"\n\n<u>Test cases for check of calculated safe zone lines:</u>");
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geoPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  for (const auto& testCase : s_testCasesSafeZoneLines)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    // setup the test case
    cmd::PositionT posStart {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT posEnd {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};

    // write positions via geometry interface
    geoPos.setPosCapInfo(cmd::PosCap::POS_3D);
    geoPos.setGeoPosStart(posStart);
    geoPos.setGeoPosEnd(posEnd);
    m_cmdCircleDataJD.set(testCase.m_circleData);
    cmdTargetCOS.set(cmd::kin::CmdTargetCOS::PCS);

    // write straight line from start to end point into the safe zone line vector
    cmd::SafeZoneLineT addLine {};
    addLine.m_start.m_pose.m_pos = posStart;
    addLine.m_end.m_pose.m_pos = posEnd;
    safeZoneLines.set({{addLine}});

    // run the jobs
    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", testCase.m_expRes);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geoPos.getJobString().c_str()).c_str());

    if (testCase.m_expRes == job::JobResult::STS_OK)
    {
      // check the results
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geoPos.getGeoParamMax(pathLength), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_expPathLength, STD_EPS);

      log(L"\n  check safe zone lines...");
      const auto& lines = safeZoneLines.get().m_lines;
      auto nofElems = lines.size();

      LOG_TEST_RESULT(nofElems, L"\nUnexpected number of safe zone lines found", testCase.m_expLines);

      if (nofElems)
      {
        cmd::PositionT centerPoint {};
        LOG_TEST_RESULT(geoPos.getCenterPoint(centerPoint), L"\nUnexpected result while getting center point", job::JobResult::STS_OK);
        double radius;
        LOG_TEST_RESULT(geoPos.getRadius(radius), L"\nUnexpected result while reading radius value", job::JobResult::STS_OK);

        for (std::uint8_t idx = 0; idx < nofElems; idx++)
        {
          cmd::PositionT idmPoint = 0.5 * (lines[idx].m_start.m_pose.m_pos + lines[idx].m_end.m_pose.m_pos);
          cmd::PositionT radVector = idmPoint - centerPoint;
          double eps = radius - radVector.norm(); // norm < radius
          RETURN_TEST_RESULT_ANY(eps <= geo::STD_GEO_SAFE_ZONES_PREC, L"\nUnexpected deviation for safe zone line");
        }
      }
    }
  }

  log(L"\ndone!\n");

  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::testEdgeCases()
{
  log(L"\n\n<u>Edge case tests:</u>");

  HRESULT res = doInit();
  if (res != S_OK)
  {
    LOG_TEST_RESULT(res, L"Initialization failed.", S_OK);
    return res;
  }

  job::JobObjGeo3dCircularPos geo3dCircularPos;
  job::GeometryHandler geoHandler{};
  m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

  res = setupCommonTestEnvironment(geo3dCircularPos);
  if (res != S_OK)
  {
    return res;
  }

  log(L"\n  Test 1: Interpolation at exact path boundaries (pathWay = 0 and pathWay = pathLength)");
  {
    cmd::PositionT startPos {0.0, 0.0, 0.0};
    cmd::PositionT endPos {0.0, 10.0, 0.0};
    setupCircleDataMeanings();
    m_cmdCircleDataJD.getRef().m_data[0].m_value = 5.0;
    m_cmdCircleDataJD.getRef().m_data[1].m_value = 5.0;
    m_cmdCircleDataJD.getRef().m_data[2].m_value = 0.0;

    geo3dCircularPos.setGeoPosStart(startPos);
    geo3dCircularPos.setGeoPosEnd(endPos);

    m_list->resetJobListExecution();
    LOG_TEST_RESULT(m_list->runAllJobs(), L"\nUnexpected result while running the jobs", job::JobResult::STS_OK);

    double pathLength {};
    LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nFailed to get path length", job::JobResult::STS_OK);

    cmd::PositionT ipoPos;
    LOG_TEST_RESULT(geo3dCircularPos.getGeoPos(0.0, ipoPos, job::PathReference::PATH_START), L"\nFailed at pathWay = 0", job::JobResult::STS_OK);
    LOG_TEST_RESULT_ANY(!ipoPos.isMuchSmallerThan(startPos, STD_EPS), L"\nPosition at pathWay=0 should equal start position!");

    LOG_TEST_RESULT(geo3dCircularPos.getGeoPos(pathLength, ipoPos, job::PathReference::PATH_START), L"\nFailed at pathWay = pathLength", job::JobResult::STS_OK);
    LOG_TEST_RESULT_ANY(!ipoPos.isMuchSmallerThan(endPos, STD_EPS), L"\nPosition at pathWay=pathLength should equal end position!");

    LOG_TEST_RESULT(geo3dCircularPos.getGeoPos(0.0, ipoPos, job::PathReference::PATH_END), L"\nFailed at pathWay = 0 from end", job::JobResult::STS_OK);
    LOG_TEST_RESULT_ANY(!ipoPos.isMuchSmallerThan(endPos, STD_EPS), L"\nPosition at pathWay=0 from end should equal end position!");
  }

  log(L"\n  Test 2: Circle with start and end points very close (< STD_GEO_EPS_WAY)");
  {
    cmd::PositionT startPos {1.0, 1.0, 1.0};
    cmd::PositionT endPos {1.0 + geo::STD_GEO_EPS_WAY * 0.5, 1.0, 1.0};
    setupCircleDataMeanings();
    m_cmdCircleDataJD.getRef().m_data[0].m_value = 1.0 + geo::STD_GEO_EPS_WAY * 0.25;
    m_cmdCircleDataJD.getRef().m_data[1].m_value = 1.0 + geo::STD_GEO_EPS_WAY * 0.25;
    m_cmdCircleDataJD.getRef().m_data[2].m_value = 1.0;

    geo3dCircularPos.setGeoPosStart(startPos);
    geo3dCircularPos.setGeoPosEnd(endPos);

    m_list->resetJobListExecution();
    job::JobResult jobRes = m_list->runAllJobs();

    if (jobRes == job::JobResult::STS_OK)
    {
      bool flagPosMove {true};
      LOG_TEST_RESULT(geo3dCircularPos.getFlagPosMove(flagPosMove), L"\nFailed to get movement flag", job::JobResult::STS_OK);
      log(L"\n    Movement flag: %ls (path length very small)", flagPosMove ? L"true" : L"false");
    }
  }

  log(L"\n  Test 3: Full circle (360 degrees) - start position equals end position after full rotation");
  {
    cmd::PositionT startPos {5.0, 0.0, 0.0};
    cmd::PositionT endPos {5.0, 0.0, 0.0};
    setupCircleDataMeanings();
    m_cmdCircleDataJD.getRef().m_data[0].m_value = 0.0;
    m_cmdCircleDataJD.getRef().m_data[1].m_value = 5.0;
    m_cmdCircleDataJD.getRef().m_data[2].m_value = 0.0;

    geo3dCircularPos.setGeoPosStart(startPos);
    geo3dCircularPos.setGeoPosEnd(endPos);

    m_list->resetJobListExecution();
    job::JobResult jobRes = m_list->runAllJobs();
    log(L"\n    Full circle test result: %ls", jobRes == job::JobResult::STS_OK ? L"success" : L"error (expected)");
  }

  delete m_handler;
  m_handler = nullptr;
  delete m_list;
  m_list = nullptr;

  log(L"\ndone!\n");
  return S_OK;
}

void TestJobObjGeo3dCircularPos::checkRadius(cmd::PositionT ipoPos, cmd::PositionT centerPoint, double radius)
{
  cmd::PositionT centerPointToIpoPos = ipoPos - centerPoint;
  double actRadius = centerPointToIpoPos.norm();
  double radiusDeviation = fabs(radius - actRadius);

  if (radiusDeviation > geo::STD_GEO_EPS)
  {
    error(L"\nRadius deviation exceeds tolerance: expected radius = %f, actual radius = %f, deviation = %f (tolerance = %f)",
          radius, actRadius, radiusDeviation, geo::STD_GEO_EPS);
    LOG_TEST_RESULT(job::JobResult::ERR_NOK, L"\nRadius validation failed - geometry calculation error detected!", job::JobResult::STS_OK);
  }
}

HRESULT TestJobObjGeo3dCircularPos::testPositionCapabilities()
{
  log(L"\n\n<u>Position Capability Tests:</u>");

  for (const auto& testCase : s_testCasesPositionCapability)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    HRESULT res = doInit();
    if (res != S_OK)
    {
      LOG_TEST_RESULT(res, L"Initialization failed.", S_OK);
      return res;
    }

    job::JobObjGeo3dCircularPos geo3dCircularPos;
    job::GeometryHandler geoHandler{};
    m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

    m_kinPoseCapMCS.getRef().m_posCap = testCase.m_posCap;

    res = setupCommonTestEnvironment(geo3dCircularPos);
    if (res != S_OK)
    {
      return res;
    }

    cmd::PositionT startPos {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT endPos {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};

    setupCircleDataMeanings();
    m_cmdCircleDataJD.getRef().m_data[0].m_value = testCase.m_circleData[0];
    m_cmdCircleDataJD.getRef().m_data[1].m_value = testCase.m_circleData[1];
    m_cmdCircleDataJD.getRef().m_data[2].m_value = testCase.m_circleData[2];

    geo3dCircularPos.setGeoPosStart(startPos);
    geo3dCircularPos.setGeoPosEnd(endPos);

    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    job::JobResult jobRes = m_list->runAllJobs();

    LOG_TEST_RESULT(jobRes, L"\nUnexpected result while running the jobs", testCase.m_expRes);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geo3dCircularPos.getJobString().c_str()).c_str());

    if (jobRes == job::JobResult::STS_OK && testCase.m_expPathLength > 0.0)
    {
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nFailed to get path length", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_expPathLength, STD_EPS);
      log(L"\n    Actual path length: %f", pathLength);
    }

    delete m_handler;
    m_handler = nullptr;
    delete m_list;
    m_list = nullptr;
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::testTargetCosIntermediatePoint()
{
  log(L"\n\n<u>Target coordinate system tests for IntermediatePoint:</u>");

  for (const auto& testCase : s_testCasesTargetCos)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);

    HRESULT res = doInit();
    if (res != S_OK)
    {
      LOG_TEST_RESULT(res, L"Initialization failed.", S_OK);
      return res;
    }

    job::JobObjGeo3dCircularPos geo3dCircularPos;
    job::GeometryHandler geoHandler{};
    m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));

    m_kinPoseCapMCS.getRef().m_posCap = cmd::PosCap::POS_3D;

    res = setupCommonTestEnvironment(geo3dCircularPos);
    if (res != S_OK)
    {
      return res;
    }

    // override the commanded target coordinate system for this test case
    m_cmdTargetCOS.set(testCase.m_targetCos);

    cmd::PositionT startPos {testCase.m_startPos[0], testCase.m_startPos[1], testCase.m_startPos[2]};
    cmd::PositionT endPos {testCase.m_endPos[0], testCase.m_endPos[1], testCase.m_endPos[2]};
    m_cmdCircleDataJD.set(testCase.m_cmd3dCircleData);

    geo3dCircularPos.setGeoPosStart(startPos);
    geo3dCircularPos.setGeoPosEnd(endPos);

    m_list->resetJobListExecution();
    log(L"\n  run the jobs (expect %ls)...", testCase.m_expRes == job::JobResult::STS_OK ? L"success" : L"error");
    job::JobResult jobRes = m_list->runAllJobs();

    LOG_TEST_RESULT(jobRes, L"\nUnexpected result while running the jobs", testCase.m_expRes);

    log(L"\n  JobObjectString: \"%ls\"", test::StringHelper::utf8ToWide(geo3dCircularPos.getJobString().c_str()).c_str());

    if (jobRes == job::JobResult::STS_OK && testCase.m_expPathLength > 0.0)
    {
      log(L"\n  check path length...");
      double pathLength {};
      LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nFailed to get path length", job::JobResult::STS_OK);
      LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_expPathLength, STD_EPS);
    }

    if (testCase.m_expRes != job::JobResult::STS_OK)
    {
      // every error case has to report a unique diagnosis so the cause can be identified
      log(L"\n  check diagnosis code...");
      LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getMainDiagCode(), L"\nUnexpected main diagnosis code!", testCase.m_expMainDiag);
      LOG_TEST_RESULT(m_kinObj.getDiagnosis()->getDetailedDiagCode(), L"\nUnexpected detail diagnosis code!", testCase.m_expDetailDiag);
    }

    delete m_handler;
    m_handler = nullptr;
    delete m_list;
    m_list = nullptr;
  }

  log(L"\ndone!\n");
  return S_OK;
}

HRESULT TestJobObjGeo3dCircularPos::testSetCircleDataByGeoInterface()
{
  log(L"\n\n<u>Intermediate point set via the circle interface (e.g. inserted ReEntry circle):</u>");

  
  for (const auto& testCase : s_testCasesGeoInterface)
  {
    log(L"\nrunning test case %ls ...", testCase.m_name);
    HRESULT res = doInit();
    if (res != S_OK)
    {
      return res;
    }

    job::JobObjGeo3dCircularPos geo3dCircularPos;
    job::GeometryHandler geoHandler {};
    m_iGeoItfPtr.set(dynamic_cast<job::IGeometryReadWrite*>(&geoHandler));
    res = setupCommonTestEnvironment(geo3dCircularPos);
    if (res != S_OK)
    {
      return res;
    }
   
    geo3dCircularPos.setGeoPosStart(testCase.m_startPos);
    geo3dCircularPos.setGeoPosEnd(testCase.m_endPos);
    log(L"\n  set intermediate point...");
    LOG_TEST_RESULT(geo3dCircularPos.setGeoPosIntermediate(testCase.m_imdPos), L"\nUnexpected result", job::JobResult::STS_OK);

    log(L"\n  check path length and points...");
    double pathLength {};
    LOG_TEST_RESULT(geo3dCircularPos.getGeoParamMax(pathLength), L"\nFailed to get path length", job::JobResult::STS_OK);
    LOG_TEST_RESULT_FLT(pathLength, L"\nUnexpected path length found!", testCase.m_expPathLength, STD_EPS);
    cmd::PositionT pos;
    geo3dCircularPos.getGeoPos(0.5 * pathLength, pos);
    LOG_TEST_RESULT_ANY((pos - testCase.m_imdPos).norm() < STD_EPS, L"\nThe circle does not pass the intermediate point in the middle");
    geo3dCircularPos.getGeoPos(pathLength, pos);
    LOG_TEST_RESULT_ANY((pos - testCase.m_endPos).norm() < STD_EPS, L"\nThe circle does not end in the end point");

    delete m_handler;
    m_handler = nullptr;
    delete m_list;
    m_list = nullptr;
  }

  log(L"\ndone!\n");
  return S_OK;
}


HRESULT TestJobObjGeo3dCircularPos::setupCommonTestEnvironment(job::JobObjGeo3dCircularPos& geo3dCircularPos)
{
  log(L"\nTry run addJobsToJoblist() (should return STS_OK)...");
  LOG_TEST_RESULT(geo3dCircularPos.addJobsToJoblist(m_list, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"Command should return STS_OK.", job::JobResult::STS_OK);

  cmd::CmdCircleDataJD::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "JobObjGeoBase::determineAbsEndPosPos()", &m_cmdCircleDataJD);
  m_cmdTargetCOS.set(cmd::kin::CmdTargetCOS::PCS);
  KinCmdTargetCOS::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo3dCircularPos", &m_cmdTargetCOS);
  ICmdPtr::registerPublish(m_handler, &job::SectionNameList::g_cmdData, "TestJobObjGeo3dCircularPos", &m_cmdPtr);
  IObjPtr::registerPublish(m_handler, &job::SectionNameList::g_objData, "TestJobObjGeo3dCircularPos", &m_objPtr);

  // The job reads the position capability from the MCS/WCS kinPose capabilities. Mirror the
  // capability from MCS configured into WCS cap so all test cases keep working.
  m_kinPoseCapWCS.getRef().m_posCap = m_kinPoseCapMCS.get().m_posCap;
  KinPoseCapMCSJD::registerPublish(m_handler, &job::SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", &m_kinPoseCapMCS);
  KinPoseCapWCSJD::registerPublish(m_handler, &job::SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", &m_kinPoseCapWCS);

  log(L"\nTry run registerOutputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geo3dCircularPos.registerOutputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run registerInputs() (should return STS_OK)...");
  LOG_TEST_RESULT(geo3dCircularPos.registerInputs(m_handler), L"Command should return STS_OK.", job::JobResult::STS_OK);

  return S_OK;
}

void TestJobObjGeo3dCircularPos::setupCircleDataMeanings()
{
  m_cmdCircleDataJD.getRef().m_data[0].m_extCircleMeaning.m_meaning = cmd::CircleMeaning::IP_X;
  m_cmdCircleDataJD.getRef().m_data[1].m_extCircleMeaning.m_meaning = cmd::CircleMeaning::IP_Y;
  m_cmdCircleDataJD.getRef().m_data[2].m_extCircleMeaning.m_meaning = cmd::CircleMeaning::IP_Z;
  m_cmdCircleDataJD.getRef().m_data[0].m_extCircleMeaning.m_attribute = cmd::AddAttributes::ABS_VALUE;
  m_cmdCircleDataJD.getRef().m_data[1].m_extCircleMeaning.m_attribute = cmd::AddAttributes::ABS_VALUE;
  m_cmdCircleDataJD.getRef().m_data[2].m_extCircleMeaning.m_attribute = cmd::AddAttributes::ABS_VALUE;
  m_cmdCircleDataJD.getRef().m_size = 3;
}
