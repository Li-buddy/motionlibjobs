/// @file
///
/// @brief Registration of kinematics command NamedTypes
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include "kin_cmd_data_defs_registration.h"
#include "job/job_data_id_mgr.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"


namespace motion::core::cmd::kin
{
bool registerKinCmdDataDefs(job::IJobDataIDMgr& jobDataIDMgr)
{
  bool success = REGISTER_DATA_TYPE(KinCmdMoveData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinCmdMoveDirectData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinCmdMoveDirectAsyncData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinCmdJogData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinCmdContourData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinCmdAbortData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinCmdInterruptData, &jobDataIDMgr);
  return success;
}
} // namespace motion::core::cmd::kin
