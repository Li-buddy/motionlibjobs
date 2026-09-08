/// @file
///
/// @brief Registration of basic command NamedTypes.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include "cmd_basic_structs_registration.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "job/job_data_id_mgr.h"

namespace motion::core::cmd
{
bool registerCmdBasicStructDefs(job::IJobDataIDMgr& jobDataIDMgr)
{
  bool success = REGISTER_DATA_TYPE(DynamicLimits, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(DynamicLimitsFact, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(CmdAxisDirection, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(CmdAxisPosition, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(CmdKinPosition, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(CmdTargetKinPose, &jobDataIDMgr);
  return success;
}
}  // namespace motion::core::cmd
