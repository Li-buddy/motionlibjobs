/// @file
///
/// @brief Registration of job NamedTypes.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include "job_data_defs_registration.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "job_data_id_mgr.h"

namespace motion::core
{
bool registerJobDataDefs(job::IJobDataIDMgr& jobDataIDMgr)
{
  bool success = REGISTER_DATA_TYPE(ObjKinData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ObjKinCfg, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ObjKinStm, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ObjAxsData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ObjAxsCfg, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ObjAxsStm, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IObjPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ICmdPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IJobObjIpoKinPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ISafeZonesPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinAxsCfg, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IZoneMgr, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(StopAtCmdEnd, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(NoBlendingToPrevCmd, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoAxsPos, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoAxsVel, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoAxsAcc, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoAxsJrk, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoKinPos, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoKinVel, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoKinAcc, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IpoKinJrk, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(TargetIpoDistance, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(TargetIpoVelocity, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(InterpolatedLength, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(InterpolatedTime, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(KinStartPos, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(JointTrafoCapabilities, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(GeometryInputLength, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinematicsPos, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinCmdTargetCOS, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(BwdTrafoPos, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(FwdTrafoPos, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(SafeZoneLines, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(CmdTransitionLimit, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(RequestedPathVelStart, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(FirstKinSingularity, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(IGeometryReadPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IGeometryReadWritePtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IGeoPosPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IGeoAddAxesPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IGeoOriPtr, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(IInsertCmdHelperPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(ISplitCmdHelperPtr, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(TargetAxisOperationMode, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(AdditionalLimits, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(IJobObjFeedGroupPtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(IActivePlanePtr, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(CmdMainDiagnosis, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(OriMetaData, &jobDataIDMgr);
  success &= REGISTER_DATA_TYPE(KinPoseInfoJD, &jobDataIDMgr);

  success &= REGISTER_DATA_TYPE(ITransitionPathAdaptFctPtr, &jobDataIDMgr);

  return success;
}
}  // namespace motion::core
