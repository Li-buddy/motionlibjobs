/// @file
///
/// @brief Registration of command options NamedTypes
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include "cmd_opt_data_defs_registration.h"
#include "job/job_data_id_mgr.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"

namespace motion::core::cmd
{
  bool registerCmdOptDataDefs(job::IJobDataIDMgr& jobDataIDMgr)
{

  bool success = REGISTER_DATA_TYPE(OptBlending, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(OptPCS, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(OptMCS, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(OptSafeZones, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(OptionKinAxsDynLim, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(OptPolyTrans, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(OptFeedGroup, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(OptActivePlaneData, &jobDataIDMgr);
  return success;
}
} // motion::core::cmd
