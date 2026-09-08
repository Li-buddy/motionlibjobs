// ---------------------------------------------------------------------------
//
/// @file       test_job_obj_kin_jog.cpp
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2020
//
// ---------------------------------------------------------------------------
//
/// This header file is part of the motion library and implements the tests for 
/// the jog kinematics job object.
//
// ---------------------------------------------------------------------------

#include "stdafx.h"
#include <cmath>
#include "job/job_datahandler.h"
#include "job/job_list.h"
#include "motion/jobs/ext_dep_mgr.h"
#include "test_job_obj_kin_jog.h"
#include "motion/kinematics/helper/result_helper_kin.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"

#include "motion/common/diagnosis/motion_core_detailed_diag.h"

#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"



REGISTER_TEST(TestJobObjKinJog);
REGISTER_TEST_TO_GROUP(TestJobObjKinJog, JobTest);
REGISTER_TEST_TO_GROUP(TestJobObjKinJog, AutoTest);

using namespace motion::core;
using namespace motion::core::cmd;


const std::uint32_t SAFE_ZONE = DETAILED_DIAG_SAFEZONE_SAFE_ZONE_VIOLATED;            ///< short cut
const std::uint32_t EXCL_WORK = DETAILED_DIAG_SAFEZONE_EXCL_WORKAREA_LEFT;            ///< short cut
const std::uint32_t INCL_WORK = DETAILED_DIAG_SAFEZONE_UNCOVERED_BY_INCL_WORKAREA;    ///< short cut
const double SAFE_ZONE_X_LIM = 2.0;                                              ///< X limit of the safe zone
const char* SAFE_NAME = "SafeZone1";                                             ///< name of the safe zone

const std::vector<TestJobObjKinJog::TestData> TestJobObjKinJog::s_testData{
  // name                            command type                        startPos               direction  increment  maxIter     cmd dynamics   geometryJob result        safeDetail  safeZoneName     result of prepare call     detail diagnosis                      calculated target position
  {L"1. Good case Incr",             kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,3,0}}}},
  {L"1b. Good case Incr at lim",     kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0.3, 0}}},       {0,1,0},   100,       100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,70,0}}}},
  {L"1c. Good case Incr with sing",  kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,1.47,0}}},  true, 0.5},
  {L"1d. Good case Incr with sing at start",  kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},{0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,3,0}}},     true, 0.0},
  {L"1e. Good case Incr with sing at eps",  kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},  {0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,3,0}}},     true, 0.01},
  {L"2. Good case Cont",             kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},         {0,0,1},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,0,60}}}},
  {L"2b. Good case Cont at lim",     kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0.3}}},       {0,0,1},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,0,60}}}},
  {L"2c. Good case Cont with sing",  kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},         {0,0,1},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,0,29.4}}},  true, 0.5},
  {L"2d. Good case Cont with sing at start",  kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},{0,0,1},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,0,60}}},    true, 0.0},
  {L"2e. Good case Cont with sing at eps",  kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},  {0,0,1},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0,0,60}}},    true, 0.01},
  {L"3. Incr cmd, incr=0",           kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {1,1,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::ERR_NOK,   DETAILED_DIAG_JOG_INCREMENT_ZERO,     {{{0,0,0}}}},
  {L"4. Incr cmd, incr=1000000",     kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {1,1,0},   1000000,   1000000,    {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::ERR_NOK,   DETAILED_DIAG_JOG_INCREMENT_TOO_LARGE,{{{0,0,0}}}},
  {L"5. Incr cmd, dir=0",            kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {0,0,0},   3,         3,          {1,2,2,4,4},   job::JobResult::ERR_NOK,  0,          "",              job::JobResult::ERR_NOK,   DETAILED_DIAG_JOG_DIRECTION_ZERO,     {{{0,0,0}}}},
  {L"6. Cont cmd, dir=0",            kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},         {0,0,0},   0,         0,          {1,2,2,4,4},   job::JobResult::ERR_NOK,  0,          "",              job::JobResult::ERR_NOK,   DETAILED_DIAG_JOG_DIRECTION_ZERO,     {{{0,0,0}}}},
  {L"7. GeoError",                   kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {6,8,0},   5,         5,          {1,2,2,4,4},   job::JobResult::ERR_MATH, 0,          "",              job::JobResult::ERR_NOK,   DETAILED_DIAG_JOG_TRAFO_ERROR,        {{{0,0,0}}}},
  {L"8. Good case Incr outside",     kin::KinCmdType::KIN_CMD_JOG_REL,   {{{-30, 69, 0}}},      {0,1,0},   100,       100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{-30,70,0}}}},
  {L"8b. Good case Incr outside",    kin::KinCmdType::KIN_CMD_JOG_REL,   {{{-30, 68.3, 0}}},    {0,2,0},   100,       100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{-30,70,0}}}},
  {L"9. Good case Cont outside",     kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{-30, 0, 59}}},      {0,0,1},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{-30,0,60}}}},
  {L"9b. Good case Cont outside",    kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{-30, 0, 58.3}}},    {0,0,2},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{-30,0,60}}}},
  {L"10. Bad case Cont outside",     kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{300, 0, 0}}},       {1,0,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    DETAILED_DIAG_JOG_AXS_LIMITS,         {{{300,0,0}}}},
  {L"11. Safe zone violation Incr",  kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {1,0,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   SAFE_ZONE,  SAFE_NAME,       job::JobResult::STS_OK,    0,                                    {{{2,0,0}}}},
  {L"12. Safe zone violation Cont",  kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},         {1,0,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   SAFE_ZONE,  SAFE_NAME,       job::JobResult::STS_OK,    0,                                    {{{2,0,0}}}},
  {L"13. Excl. work violation Incr", kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {1,0,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   EXCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    0,                                    {{{2,0,0}}}},
  {L"14. Excl. work violation Cont", kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},         {1,0,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   EXCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    0,                                    {{{2,0,0}}}},
  {L"15. Incl. work violation Incr", kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {1,0,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   INCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    0,                                    {{{2,0,0}}}},
  {L"16. Incl. work violation Cont", kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}}},         {1,0,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   INCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    0,                                    {{{2,0,0}}}},
  {L"17. Start in safe zone Incr",   kin::KinCmdType::KIN_CMD_JOG_REL,   {{{3, 0, 0}}},         {0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   SAFE_ZONE,  SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_SAFE_ZONE_VIOLATED, {{{3,0,0}}}},
  {L"18. Start in safe zone Cont",   kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{3, 0, 0}}},         {0,1,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   SAFE_ZONE,  SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_SAFE_ZONE_VIOLATED, {{{3,0,0}}}},
  {L"19. Start in exc. work Incr",   kin::KinCmdType::KIN_CMD_JOG_REL,   {{{3, 0, 0}}},         {0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   EXCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_EXCL_WORKAREA_LEFT, {{{3,0,0}}}},
  {L"20. Start in exc. work Cont",   kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{3, 0, 0}}},         {0,1,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   EXCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_EXCL_WORKAREA_LEFT, {{{3,0,0}}}},
  {L"21. Start in inc. work Incr",   kin::KinCmdType::KIN_CMD_JOG_REL,   {{{3, 0, 0}}},         {0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   INCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_UNCOVERED_BY_INCL_WORKAREA, {{{3,0,0}}}},
  {L"22. Start in inc. work Cont",   kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{3, 0, 0}}},         {0,1,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   INCL_WORK,  SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_UNCOVERED_BY_INCL_WORKAREA, {{{3,0,0}}}},
  {L"23. Start in invalid Incr",     kin::KinCmdType::KIN_CMD_JOG_REL,   {{{3, 0, 0}}},         {0,1,0},   3,         3,          {1,2,2,4,4},   job::JobResult::STS_OK,   123,        SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_SAFE_ZONE_VIOLATED, {{{3,0,0}}}},
  {L"24. Start in invalid Cont",     kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{3, 0, 0}}},         {0,1,0},   0,         100,        {1,2,2,4,4},   job::JobResult::STS_OK,   123,        SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_SAFE_ZONE_VIOLATED, {{{3,0,0}}}},
  {L"25. Start on border of safe zone & jog inside", kin::KinCmdType::KIN_CMD_JOG_REL, {{{2, 0, 0}}}, {1, 0, 0}, 3,   3,          {1,2,2,4,4},   job::JobResult::STS_OK,   SAFE_ZONE,  SAFE_NAME,       job::JobResult::STS_OK,    DETAILED_DIAG_JOG_SAFE_ZONE_VIOLATED, {{{2,0,0}}}},
  {L"26. Too large incr for ori",    kin::KinCmdType::KIN_CMD_JOG_REL,   {{{0, 0, 0}}},         {0,1,0,1}, 99.99,     0.25455844, {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{0.0, 0.18, 0.0}, {0.0, 1.0, 0.0, 0.0}}}},
  {L"27. Jog only orientation axis", kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1,1,1},{1,0,0,0}}}, {0,0,0,1}, 0.01,      0.01,       {1,2,2,4,4},   job::JobResult::STS_OK,   0,          "",              job::JobResult::STS_OK,    0,                                    {{{1.0, 1.0, 1.0}, {0.99619469809174555, 0.087155742747658166, 0.0, 0.0}}}},
  {L"28. Jog all (pos, ori, add)",   kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1,1,1},{1,0,0,0}},{0.5,0,0,0,0,0,0.5}}, {0, 1, 0, 0, 1, 0, 1}, 0.025,  0.025, {1,2,2,4,4}, job::JobResult::STS_OK, 0, "",   job::JobResult::STS_OK,    0,                                    {{{1.0, 1.0144337567297406, 1.0}, {0.9920777, 0.0, 0.1256255, 0.0}},{0.5,0,0,0,0,0, 0.5144337567297406}}},
  {L"30. Jog TCS x positive",                         kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1, 2, 3}, {0.70710678, 0.0, 0.0, -0.70710678}}, {}},                       {1,0,0},                3,      10,     {1,2,2,4,4},  job::JobResult::STS_OK, 0,  "",   job::JobResult::STS_OK,     0,  {{{1, -1, 3}, {0.70710678, 0.0, 0.0, -0.70710678}}, {}},                                                  false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"31. Jog TCS y negative",                         kin::KinCmdType::KIN_CMD_JOG_REL,   {{{-1, -2, -3}, {0.85355339, -0.14644661, 0.35355339, 0.35355339}}, {}},      {0, -1, 0},             2,      2,      {1,2,2,4,4},  job::JobResult::STS_OK, 0,  "",   job::JobResult::STS_OK,     0,  {{{-1+2/sqrt(2), -2-2/sqrt(2), -3}, {0.85355339, -0.14644661, 0.35355339, 0.35355339}}, {}},              false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"32. Jog TCS z to border",                        kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{0, 0, 0}, {0.65328148, 0.27059805, -0.65328148, 0.27059805}}, {}},         {0, 0, 1},              0,      100,    {1,2,2,4,4},  job::JobResult::STS_OK, 0,  "",   job::JobResult::STS_OK,     0,  {{{-10, -10, 0}, {0.65328148, 0.27059805, -0.65328148, 0.27059805}}, {}},                                 false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"33. Jog TCS A=10; Start: rot(z,90)",             kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1, 2, 3}, {0.70710678, 0.0, 0.0, 0.70710678}}, {}},                        {0, 0, 0, 1, 0, 0},     0.01,   0.01,   {1,2,2,4,4},  job::JobResult::STS_OK, 0,  "",   job::JobResult::STS_OK,     0,  {{{1, 2, 3}, {0.70441603, 0.06162842, 0.06162842, 0.70441603}}, {}},                                      false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"34. Jog TCS B=-25; Start: rot(z,-20)*rot(y,30)", kin::KinCmdType::KIN_CMD_JOG_REL,   {{{-1, -2, -3}, {0.95125124, 0.04494346,  0.254887, -0.16773126}}, {}},       {0, 0, 0, 0, 1, 0},     0.025,  0.025,  {1,2,2,4,4},  job::JobResult::STS_OK, 0,  "",   job::JobResult::STS_OK,     0,  {{{-1, -2, -3}, {0.87353515, 0.08018181, 0.45473361, -0.15402781}}, {}},                                  false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"35. Jog TCS C=max; Start: rot(y,90)",            kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{-1, -2, -3}, {0.70710678, 0.0, -0.70710678, 0.0}}, {}},                    {0, 0, 0, 0, 0, 1},     0.0,    100,    {1,2,2,4,4},  job::JobResult::STS_OK, 0,  "",   job::JobResult::STS_OK,     0,  {{{-1, -2, -3}, {0.0, -7.07106781e-01, 0.0, 7.07106781e-01}}, {}},                                        false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"36. Jog TCS addAxis",                            kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1, 2, 3}, {0.70710678, 0.0, 0.0, -0.70710678}}, {0,0,0,0,0,0,10,20,30}},   {0,0,0,0,0,0,1,-1,0},   12,     12,     {1,2,2,4,4},  job::JobResult::STS_OK, 0,  "",   job::JobResult::STS_OK,     0,  {{{1, 2, 3}, {0.70710678, 0.0, 0.0, -0.70710678}}, {0, 0, 0, 0, 0, 0, 10+12/sqrt(2), 20-12/sqrt(2), 30}}, false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"37. Jog TCS x=0.003,y=0.003,z=-0.003,A=52,B=-52,C=52; Start: rot(z,45)*rot(x,45)",
                                                      kin::KinCmdType::KIN_CMD_JOG_REL,   {{{5E-3, 6E-3, 7E-3}, {0.85355339, 0.35355339, 0.14644661, 0.35355339}}, {}}, {1, 1, -1, 10, -10, 10}, 3*sqrt(0.000303), 3, {1, 2, 2, 4, 4}, job::JobResult::STS_OK, 0, "", job::JobResult::STS_OK, 0, {{{(5 + 3 / sqrt(2) - 1.5 - 1.5)*1E-3, (6 + 3 / sqrt(2) + 1.5 + 1.5)*1E-3, (7 + 0 + 3 / sqrt(2) - 3 / sqrt(2))*1E-3}, {0.62549243, 0.66016368, -0.08423337,  0.40724423}}, {}}, false, 0.0, cmd::kin::CmdTargetCOS::TCS},
  {L"38. StopCond TrafoUnreachable", kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{3, 0, 0}}},         {1,0,0},    0,        100,        {1,2,2,4,4},   job::JobResult::ERR_TRAFO_UNREACHABLE,0,SAFE_NAME,     job::JobResult::STS_OK,    DETAILED_DIAG_JOG_TRAFO_NOT_REACHABLE,{{{3, 0, 0}}}},
  {L"39. StopCond TrafoError",       kin::KinCmdType::KIN_CMD_JOG_ABS,   {{{3, 0, 0}}},         {1,0,0},    0,        100,        {1,2,2,4,4},   job::JobResult::ERR_MATH, 0,          SAFE_NAME,       job::JobResult::ERR_NOK,   DETAILED_DIAG_JOG_TRAFO_ERROR,        {{{3, 0, 0}}}},

  {L"40. Jog ACS X positive", kin::KinCmdType::KIN_CMD_JOG_REL, {{{1, 2, 3}, {1, 0, 0, 0}}, {0, 0}}, {0, 0, 0, 0, 0, 0, 1}, 3, 10, {1, 2, 2, 4, 4}, job::JobResult::STS_OK, SAFE_ZONE, SAFE_NAME, job::JobResult::STS_OK, 0, {{{0, 0, 0}, {1, 0, 0, 0}}, {0, 0, 0, 0, 0, 0, 3, 0}}, false, 0.0, cmd::kin::CmdTargetCOS::ACS},
  {L"41. Safe zone violation ACS", kin::KinCmdType::KIN_CMD_JOG_REL, {{{0, 0, 0}}}, {1, 0, 0}, 3, 3, {1, 2, 2, 4, 4}, job::JobResult::STS_OK, SAFE_ZONE, SAFE_NAME, job::JobResult::STS_OK, 0, {{{2, 0, 0}, {1, 0, 0, 0}}, {2, 0, 0, 0, 0}}, false, 0.0, cmd::kin::CmdTargetCOS::ACS},
};

const std::vector<TestJobObjKinJog::TestDataKinPoseInfo> TestJobObjKinJog::s_testDataKinPoseInfo {
  // name                                                 command type                        startPos                                                                   direction               increment   maxIter       cmd dynamics      geometryJob result      safeDetail  safeZoneName     result of prepare call     detail diagnosis      calculated target position
  {L"1.a Jog TCS z positive but results to x movement",   kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1, 2, 0}, {0.70710678, 0.0, -0.70710678, 0.0}}, {}},                     {0,0,1},                3,          10,           {1,2,2,4,4},      job::JobResult::STS_OK, 0,            "",             job::JobResult::STS_OK,     0,                {{{-2, 2, 0}, {0.70710678, 0.0, -0.70710678, 0.0}}, {}},                                                  false, 0.0, cmd::kin::CmdTargetCOS::TCS, PosCap::POS_XY},
  {L"1.b Jog TCS z positive --> err",                     kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1, 2, 0}, {0.70710678, 0.0, -0.70710678, 0.0}}, {}},                     {0,0,1},                3,          10,           {1,2,2,4,4},      job::JobResult::STS_OK, 0,            "",             job::JobResult::ERR_NOK, DETAILED_DIAG_JOG_DIRECTION_INVALID,                {{{-2, 2, 0}, {0.70710678, 0.0, -0.70710678, 0.0}}, {}},                                                  false, 0.0, cmd::kin::CmdTargetCOS::TCS, PosCap::POS_YZ},
  {L"2.a Jog TCS A=10; Start: rot(z,90)",                 kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1, 2, 3}, {0.70710678, 0.0, 0.0, 0.70710678}}, {}},                      {0, 0, 0, 1, 0, 0},     0.01,       0.01,         {1, 2, 2, 4, 4},  job::JobResult::STS_OK, 0,            "",             job::JobResult::STS_OK,     0,                {{{1, 2, 3}, {0.70441603, 0.06162842, 0.06162842, 0.70441603}}, {}},                                     false, 0.0, cmd::kin::CmdTargetCOS::TCS, PosCap::POS_3D, OriCap::ORI_1D_Y},
  {L"2.b Jog TCS A=10; Start: rot(z,90) --> err",         kin::KinCmdType::KIN_CMD_JOG_REL,   {{{1, 2, 3}, {0.70710678, 0.0, 0.0, 0.70710678}}, {}},                      {0, 0, 0, 1, 0, 0},     0.01,       0.01,         {1, 2, 2, 4, 4},  job::JobResult::STS_OK, 0,            "",             job::JobResult::ERR_NOK, DETAILED_DIAG_JOG_DIRECTION_INVALID,                {{{1, 2, 3}, {0.70441603, 0.06162842, 0.06162842, 0.70441603}}, {}},                                     false, 0.0, cmd::kin::CmdTargetCOS::TCS, PosCap::POS_3D, OriCap::ORI_1D_X},

  };

HRESULT TestJobObjKinJog::doTest( )
{
  log( L"\n\n----------------------------------------------------------------" );
  log( L"\n  Test for job object kin_jog" );
  log( L"\n----------------------------------------------------------------" );

  HRESULT res = S_OK;

  res |= doErrorTests( );
  res |= simpleTest();
  res |= complexTests();
  res |= additionalRotAxisTest();

  log( L"\n\n" );

  return res;
}

HRESULT TestJobObjKinJog::doErrorTests( )
{
  log(L"\n------- Test some error handling ---------\n");

  motion::core::job::JobObjKinJog jobObjKinJog{ };   ///< test subject

  // register jobs to joblist
  log(L"\nTry run addJobsToJoblist() without a joblist (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jobObjKinJog.addJobsToJoblist(nullptr, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  job::JobList jobList;
  log(L"\nTry run addJobsToJoblist() with an invalid joblist ID (should return ERR_JOB_NOT_FOUND)...");
  LOG_TEST_RESULT(jobObjKinJog.addJobsToJoblist(&jobList, static_cast<job::JobListTypes>(-1)), L"Command should return ERR_JOB_NOT_FOUND.", job::JobResult::ERR_JOB_NOT_FOUND);
  
  log(L"\nTry run addJobsToJoblist() with a valid joblist ID that is not used (should return ERR_JOBLIST_IS_EMPTY)...");
  LOG_TEST_RESULT(jobObjKinJog.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);
  LOG_TEST_RESULT(jobObjKinJog.addJobsToJoblist(&jobList, job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION), L"Command should return ERR_JOBLIST_IS_EMPTY.", job::JobResult::ERR_JOBLIST_IS_EMPTY);

  log(L"\nTry run registerInputs() without a job data handler (should return ERR_INVALID_POINTER)...");
  LOG_TEST_RESULT(jobObjKinJog.registerInputs(nullptr), L"Command should return ERR_INVALID_POINTER.", job::JobResult::ERR_INVALID_POINTER);

  log(L"\nTry run prepJobList without registered input (should return ERR_INVALID_POINTER)...");
  job::JobList prepJobList;
  RETURN_TEST_FAILED(jobObjKinJog.addJobsToJoblist(&prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");
  LOG_TEST_RESULT(prepJobList.runAllJobs(), L"\nCan't run all jobs!", job::JobResult::ERR_INVALID_POINTER);

  job::JobDataHandler handler;
  log(L"\nTry run registerInputs() without any outputs defined (should return ERR_DATA_NEVER_WRITTEN)...");
  LOG_TEST_RESULT(jobObjKinJog.registerInputs(&handler), L"Command should return ERR_DATA_NEVER_WRITTEN.", job::JobResult::ERR_DATA_NEVER_WRITTEN);

  // some more general test cases
  log( L"\nTry to create an instance (expect success)..." );
  IAmCreatable *instance = jobObjKinJog.createNew( );
  LOG_TEST_RESULT_ANY( instance, L"\nTried to create an instance but got none!" );
  delete instance;

  log( L"\nTry to get the ID (expect success)..." );
  LOG_TEST_RESULT_ANY( std::string( "motion::core::job::JobObjKinJog" ) == jobObjKinJog.getID(), L"\nTried to get the ID but got not the right one!" );

  return S_OK;
}

HRESULT TestJobObjKinJog::doGoodTest(const TestData& test)
{
  log(L"\n\nTry to do test case %ls...", test.m_name);
  auto env = std::make_unique<TestEnv>(this, test);
  if (test.m_cmdCOS == cmd::kin::CmdTargetCOS::ACS)
  {
    cmd::KinPoseInfo kinPoseInfo = env->m_geoRW.getKinPoseInfo();
    kinPoseInfo.m_axisInfo[0] = cmd::AxisInfo::LIN_AXIS;
    kinPoseInfo.m_axisInfo[1] = cmd::AxisInfo::LIN_AXIS;
    kinPoseInfo.m_axisInfo[2] = cmd::AxisInfo::LIN_AXIS;
    env->m_geoRW.setGeoKinPoseInfo(kinPoseInfo);
  }

  log(L"\n  Run preparation joblist ..." );
  env->m_kinObj.toIObjKin()->getKinCfg()->setRot2LinConversionFactor(0.001);
  env->m_geoRW.setIpoLength(test.m_maxIterationLength);
  env->m_prepJobList.resetJobListExecution();
  LOG_TEST_RESULT(env->m_prepJobList.runAllJobs(), L"\nUnexpected result during runAllJobs!", test.m_expReturn);
  LOG_TEST_RESULT(env->m_execJobList.runAllJobs(), L"\nUnexpected result during runAllJobs execution!", job::JobResult::STS_OK);
 
  auto kinDetailedDiagCode = env->m_kinObj.getDiagnosis()->getDetailedDiagCode();
  if (kinDetailedDiagCode != test.m_expDetailCode)
  {
    if (test.m_expDetailCode != 0)
    {
      error(L"\nUnexpected diagnosis detail code! Expect:%d but got:%d!", test.m_expDetailCode, kinDetailedDiagCode);
    }
    else
    {
      error(L"\nWe didn't expect an diagnosis detail code but got:%d!", kinDetailedDiagCode);
    }
  }

  if (test.m_expReturn == job::JobResult::STS_OK)
  {
    cmd::KinPose result;
    env->m_geoRW.getGeoKinPoseEnd(result);
    result.m_pose.m_ori.normalize();
    LOG_TEST_RESULT_KINPOSE(result, L"\nUnexpected end kinPose!", test.m_expEndPose, STD_EPS);
  }

  env.reset();

  return S_OK;
}

HRESULT TestJobObjKinJog::doGoodTestKinPoseInfo(const TestDataKinPoseInfo& test)
{
  log(L"\n\nTry to do test case %ls...", test.m_name);
  auto env = std::make_unique<TestEnv>(this, test);


  log(L"\n  Run preparation joblist ...");
  env->m_kinObj.toIObjKin()->getKinCfg()->setRot2LinConversionFactor(0.001);
  env->m_geoRW.setIpoLength(test.m_maxIterationLength);
  env->m_prepJobList.resetJobListExecution();
  cmd::KinPoseInfo kinPoseInfo = env->m_geoRW.getKinPoseInfo();
  kinPoseInfo.m_posCap = test.m_kinPosInfo;
  kinPoseInfo.m_oriCap = test.m_kinOriInfo;
  env->m_geoRW.setGeoKinPoseInfo(kinPoseInfo);
  LOG_TEST_RESULT(env->m_prepJobList.runAllJobs(), L"\nUnexpected result during runAllJobs!", test.m_expReturn);

  auto kinDetailedDiagCode = env->m_kinObj.getDiagnosis()->getDetailedDiagCode();
  if (kinDetailedDiagCode != test.m_expDetailCode)
  {
    if (test.m_expDetailCode != 0)
    {
      error(L"\nUnexpected diagnosis detail code! Expect:%d but got:%d!", test.m_expDetailCode, kinDetailedDiagCode);
    }
    else
    {
      error(L"\nWe didn't expect an diagnosis detail code but got:%d!", kinDetailedDiagCode);
    }
  }

  if (test.m_expReturn == job::JobResult::STS_OK)
  {
    cmd::KinPose result;
    env->m_geoRW.getGeoKinPoseEnd(result);
    result.m_pose.m_ori.normalize();
    LOG_TEST_RESULT_KINPOSE(result, L"\nUnexpected end kinPose!", test.m_expEndPose, STD_EPS);
  }

  env.reset();

  return S_OK;
}

HRESULT TestJobObjKinJog::simpleTest()
{
  log(L"\n\n<u>Simple test for setJobData:</u>");

  motion::core::job::JobObjKinJog jobObjKinJog{ };   ///< test subject

  log(L"\nTry run setJobData() with nullptr should always return STS_OK...");
  RETURN_TEST_RESULT(jobObjKinJog.setJobData(nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  {
    auto env = std::make_unique<TestEnv>(this, s_testData[0]);
    log(L"\nTry run getJobString()...");
    auto jobStr = env->m_jobObjKinJog.getJobString();
    log(L"received: %ls", test::StringHelper::utf8ToWide(jobStr).c_str());
    env.reset();
  }

  log(L"\nTry run checkParameter() ...");
  RETURN_TEST_RESULT(jobObjKinJog.checkParameter(nullptr, nullptr), L"Command should return STS_OK.", job::JobResult::STS_OK);

  log(L"\nTry run copyToInsertCmd() ...");
  RETURN_TEST_RESULT(jobObjKinJog.copyToInsertCmd(), L"Command should return false", false);

  return S_OK;
}

HRESULT TestJobObjKinJog::complexTests()
{
  log(L"\n\n<u>Complex tests</u>");

  HRESULT res = S_OK;
  for (const auto& test : s_testData)
  {
    res |= doGoodTest(test);
  }

  log(L"\n\n<u>Complex tests with kinPoseInfo</u>");

  for (const auto& test : s_testDataKinPoseInfo)
  {
    res |= doGoodTestKinPoseInfo(test);
  }

  return res;
}

HRESULT TestJobObjKinJog::additionalRotAxisTest()
{
  log(L"\n<BLUE><b>------- do test cases for additional rotational axis jogging -------</b></BLUE>");

  {
    log(L"\nTesting Large rotational increment for additional axis jog...");

    // Create test case with rotational axis
    TestData testCase {
      L"Large rotational increment",
      cmd::kin::KinCmdType::KIN_CMD_JOG_ABS,
      {},
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, // direction - 7th axis (rotational)
      0.0, // increment in degrees (will be converted)
      10.0, {},
      job::JobResult::STS_OK,
    };

    auto env = std::make_unique<TestEnv>(this, testCase);

    env->m_axsCfg.getRef().m_axsCfg[6] = env->m_axsObjRot.getAxsCfg();

    log(L"\n  Run preparation joblist ...");
    env->m_kinObj.toIObjKin()->getKinCfg()->setRot2LinConversionFactor(0.001);
    env->m_geoRW.setIpoLength(testCase.m_maxIterationLength);
    env->m_prepJobList.resetJobListExecution();
    cmd::KinPoseInfo kinPoseInfo = env->m_geoRW.getKinPoseInfo();
    kinPoseInfo.m_posCap = cmd::PosCap::POS_3D;
    kinPoseInfo.m_oriCap = cmd::OriCap::NO_ORI;
    kinPoseInfo.m_axisInfo[7] = cmd::AxisInfo::NOT_ASSIGNED;
    kinPoseInfo.m_axisInfo[6] = cmd::AxisInfo::ROT_AXIS; // 7th axis is rotational
    env->m_geoRW.setGeoKinPoseInfo(kinPoseInfo);
    LOG_TEST_RESULT(env->m_prepJobList.runAllJobs(), L"\nUnexpected result during runAllJobs!", testCase.m_expReturn);

    cmd::KinPose targetPose;
    env->m_geoRW.getGeoKinPoseEnd(targetPose);

    // Movement should be limited by the maximum rotational distance (1800°)
    double actualMovement = targetPose.m_axes[6];
    double expectedMaxMovement = 1800.0;   // axis limit is not used because its a modulo axis
    log(L"\nCheck calculated target position (expect motion of %g deg, found %g deg)...", expectedMaxMovement, actualMovement);
    LOG_TEST_RESULT_FLT(actualMovement, L"\nUnexpected actual movement!", expectedMaxMovement, STD_EPS);
  }

  return S_OK;
}

motion::core::job::JobResult TestJobObjKinJog::SafeZone::checkLinePCS(const motion::core::cmd::PositionT& /*lineStart*/, const motion::core::cmd::PositionT& lineEnd, std::uint32_t& detailCode, std::string& safeZoneName, motion::core::safe_zones::Uncovered& uncovered)
{
  if (lineEnd[0] > m_xLim)
  {
    detailCode = m_detailCode;
    safeZoneName = m_safeZoneName;
    uncovered = m_uncovered;
    return job::JobResult::STS_CHECK_FAILED;
  }
  detailCode = 0;
  safeZoneName = "";
  uncovered = {};
  return job::JobResult::STS_OK;
}

motion::core::job::JobResult TestJobObjKinJog::SafeZone::checkLinePCSWithSafeZones(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                                                                   std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>>& remain)
{
  remain.clear();
  if (lineEnd[0] > m_xLim)
  {
    motion::core::cmd::PositionT dummy{lineEnd};
    dummy[0] = m_xLim; // adjust end position to the limit
    remain.push_back({ lineStart, dummy });
    return job::JobResult::STS_CHECK_FAILED;
  }

  remain.push_back({ lineStart, lineEnd });
  return job::JobResult::STS_OK;
}

motion::core::job::BasicWorkAreaCheck TestJobObjKinJog::SafeZone::checkMoveForBasicWorkArea(const motion::core::cmd::PositionT& /*lineStart*/, const motion::core::cmd::PositionT& /*lineEnd*/)
{
  // todo: must be adapted for the extension of the jogging JobObject
  return motion::core::job::BasicWorkAreaCheck::OK_COMPLETELY_INSIDE;
}

#define RETURN_FAILED(exp,comment) \
  {\
    std::uint32_t status = static_cast<std::uint32_t>(exp);\
    if (test::statusFailed(status))\
    {\
      const std::wstring wComment(comment);\
      test->error(L"\n%ls:%d %ls (result = %#010x).",LITERALWIDECHAR(__FILE__),__LINE__, wComment.c_str(), status);\
      return;\
    }\
  }


TestJobObjKinJog::TestEnv::TestEnv(TestJobObjKinJog* test, const TestJobObjKinJog::TestData& testData) : m_cmd(testData.m_cmdType)
{
  test::MockObjMaster::MockSlaveData slaveData[motion::core::MAX_AXES_PER_KIN] = {{"", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, false},
                                                                                  {"X", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Y", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, true},
                                                                                  {"Z", motion::core::KinAxsDir::POSITIVE, motion::core::cfg::AxsType::LINEAR, true}};
  static_cast<test::MockObjMaster*>(m_kinObj.getMaster())->setSlaveData(slaveData);

  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(&m_mockObjMgr);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("X", &m_axsObj1);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Y", &m_axsObj2);
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->addObject("Z", &m_axsObj3);

  // set some limits for axis positions
  m_axsObj1.getAxsCfg()->setLimPosMin(-10);
  m_axsObj1.getAxsCfg()->setLimPosMax(100);
  m_axsObj2.getAxsCfg()->setLimPosMin(-10);
  m_axsObj2.getAxsCfg()->setLimPosMax(70);
  m_axsObj3.getAxsCfg()->setLimPosMin(-10);
  m_axsObj3.getAxsCfg()->setLimPosMax(60);

  m_axsObjRot.getAxsCfg()->setAxisType(cfg::AxsType::ROTATIONAL);
  m_axsObjRot.getAxsCfg()->setAxisModulo(true);
  m_axsObjRot.getAxsCfg()->setAxisModuloValue(360);
  m_axsObjRot.getAxsCfg()->setLimPosMin(-1000);
  m_axsObjRot.getAxsCfg()->setLimPosMax(1000);

  for (std::size_t i = 0; i < testData.m_jogDir.size(); ++i)
  {
    m_cmdJogData.getRef().m_cmdDir.m_axes[i] = testData.m_jogDir[i];
  }

  cmd::KinPose kinPoseStart = testData.m_startPose;
  kinPoseStart.m_pose.m_ori.normalize();
  m_iGeoIfPtr.getRef()->setGeoKinPoseStart(kinPoseStart);
  cmd::KinPoseInfo kinPoseInfo {{AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED, AxisInfo::NOT_ASSIGNED, AxisInfo::LIN_AXIS, AxisInfo::LIN_AXIS}, PosCap::POS_3D, OriCap::ORI_3D};
  m_geoRW.setGeoKinPoseInfo(kinPoseInfo);

  m_kinObj.getKinCfg()->getFlatItems()->setItem(motion::core::cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS, 0.01);

  m_firstKinSingularity.getRef().m_valid = testData.m_valid_singularity;
  m_firstKinSingularity.getRef().m_ipoLength = testData.m_singularity_ipo;
  
  m_cmdJogData.getRef().m_cmdDynamicLimits = testData.m_cmdDynamicLimits;
  m_cmdJogData.getRef().m_increment = testData.m_increment;
  m_cmdJogData.getRef().m_cmdCOS = testData.m_cmdCOS;

  m_cmd.setResult(testData.m_geoJobResult);
  m_cmd.setStart(testData.m_startPose);
  m_cmd.setDir(m_cmdJogData.getRef().m_cmdDir);

  //set actual start position using Mock::runGeometryJobList
  m_cmd.runGeometryJobList(0.0);

  RETURN_FAILED(IObjPtr::registerPublish(&m_handler, &motion::core::job::SectionNameList::g_objData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_iObjPtr), L"\nCan't register output");
  RETURN_FAILED(IGeometryReadWritePtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_iGeoIfPtr), L"\nCan't register output");
  RETURN_FAILED(KinAxsCfg::registerPublish(&m_handler, &job::SectionNameList::g_getCmdStartPos, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_axsCfg), L"\nCan't register output");
  RETURN_FAILED(ICmdPtr::registerPublish(&m_handler, &job::SectionNameList::g_getCmdStartPos, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_iCmd), L"\nCan't register output");
  RETURN_FAILED(cmd::kin::KinCmdJogData::registerPublish(&m_handler, &job::SectionNameList::g_getCmdStartPos, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_cmdJogData), L"\nCan't register output");
  RETURN_FAILED(KinematicsPos::registerPublish(&m_handler, &job::SectionNameList::g_getCmdStartPos, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_cmd.m_geoPos), L"\nCan't register output");
  RETURN_FAILED(FirstKinSingularity::registerPublishMutable(&m_handler, &job::SectionNameList::g_singularityDetect, "TestJobObjKinJog::TestEnv::TestEnv( )", m_firstKinSingularity), L"\nCan't register output");
  RETURN_FAILED(ObjKinCfg::registerPublish(&m_handler, &job::SectionNameList::g_objData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_kinCfg), L"\nCan't register output");
  RETURN_FAILED(cmd::CmdKinPosition::registerPublishMutable(&m_handler, &job::SectionNameList::g_setCmdEndPosACS, "TestJobObjKinJog::TestEnv::TestEnv( )", m_cmdEndPosACS), L"\nCan't register output");
  RETURN_FAILED(InterpolatedLength::registerPublish(&m_handler, &job::SectionNameList::g_execDynamics, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_ipoLengthExec), L"\nCan't register output");
  RETURN_FAILED(IgnoreBasicWorkAreaInCheck::registerPublishMutable(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", m_ignoreBasicWorkArea), L"\nCan't register output");
  RETURN_FAILED(IgnoreBasicWorkAreaInExecCheck::registerPublishMutable(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", m_ignoreBasicWorkAreaExec), L"\nCan't register output");

  if (testData.m_safeZoneDetail != 0)
  {
    RETURN_FAILED(ISafeZonesPtr::registerPublish(&m_handler, &job::SectionNameList::g_cmdData, "TestJobObjKinJog::TestEnv::TestEnv( )", &m_safeZonePtr), L"\nCan't register output");
    m_safeZone.setResults(SAFE_ZONE_X_LIM, testData.m_safeZoneDetail, SAFE_NAME, {});
  }

  RETURN_FAILED(m_jobObjKinJog.registerOutputs(&m_handler), L"\nCan't register outputs!");
  RETURN_FAILED(m_jobObjKinJog.registerInputs(&m_handler), L"\nCan't register inputs!");
  RETURN_FAILED(m_jobObjKinJog.addJobsToJoblist(&m_prepJobList, job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION), L"\nCan't add preparation jobs!");
  RETURN_FAILED(m_jobObjKinJog.addJobsToJoblist(&m_execJobList, job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION), L"\nCan't add preparation jobs!");
}

TestJobObjKinJog::TestEnv::~TestEnv()
{
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("X");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Y");
  motion::jobs::ExtDepMgr::getInstance()->getObjectManager()->removeObject("Z");

  motion::jobs::ExtDepMgr::getInstance()->setObjectManager(nullptr);
}
