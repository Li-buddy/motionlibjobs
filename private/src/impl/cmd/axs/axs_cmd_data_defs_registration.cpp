/// @file
///
/// @brief Registration of axis command NamedTypes
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include "axs_cmd_data_defs_registration.h"
#include "job/job_data_id_mgr.h"
#include "motion/jobs/defines/axs_cmd_data_defs.h"

namespace motion::core::cmd::axs
{
bool registerAxsCmdDataDefs(job::IJobDataIDMgr& jobDataIDMgr)
{
  bool success = REGISTER_DATA_TYPE(AxsCmdPosData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdVelData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdJogData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdPowerData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdAddToKinData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdAbortData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdAddToGantryData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdSyncSlaveData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdProbeData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdStopData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(AxsCmdTorqueData, &jobDataIDMgr);
  return success;
}
} // namespace motion::core::cmd::axs
