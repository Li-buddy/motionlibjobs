/// @file
///
/// @brief Registration of axis command NamedTypes.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
namespace motion::core::job
{
class IJobDataIDMgr;
}  // namespace motion::core::job

namespace motion::core::cmd::axs
{
bool registerAxsCmdDataDefs(job::IJobDataIDMgr& jobDataIDMgr);
}  // namespace motion::core
