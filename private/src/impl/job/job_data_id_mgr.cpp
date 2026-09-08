/// @file
///
/// @brief Implementation of the job data id manager.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_data_id_mgr.h"

#include <assert.h>

#include "cmd/axs/axs_cmd_data_defs_registration.h"
#include "cmd/cmd_basic_structs_registration.h"
#include "cmd/kin/kin_cmd_data_defs_registration.h"
#include "cmd/opt/cmd_opt_data_defs_registration.h"
#include "job_data_defs_registration.h"



// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;

// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------
JobDataIDMgr *JobDataIDMgr::s_manager = nullptr;

JobDataIDMgr *JobDataIDMgr::getInstance()
{
  if ( !s_manager )
  {
    s_manager = new JobDataIDMgr();

    // register all job types in this JobDataIDMgr
    if (!motion::core::cmd::registerCmdBasicStructDefs(*s_manager) ||
        !motion::core::cmd::registerCmdOptDataDefs(*s_manager) ||
        !motion::core::cmd::axs::registerAxsCmdDataDefs(*s_manager) ||
        !motion::core::cmd::kin::registerKinCmdDataDefs(*s_manager) ||
        !motion::core::registerJobDataDefs(*s_manager))
    {
      assert(false);
      delete s_manager;
      s_manager = nullptr;
    }
  }
  return s_manager;
}

extern "C" motion::core::job::IJobDataIDMgr *getJobDataIdMgr()
{
  return motion::core::job::JobDataIDMgr::getInstance();
}
