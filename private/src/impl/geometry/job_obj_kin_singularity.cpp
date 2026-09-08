/// @file
///
/// This file is part of the motion library and implements a job object for
/// detection and handling of singularities caused by the kinematics MCS transformation.
/// Link to the concept: https://inside-docupedia.bosch.com/confluence/x/T8Mvsw
///
/// @copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include "job_obj_kin_singularity.h"

#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/interface/i_split_cmd_helper.h"
#include "motion/jobs/interface/i_insert_cmd_helper.h"
#include "motion/jobs/interface/kin_basic_helper.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"

#include "common/geo_joblist_helper.h"

#include "motion/common/interface/i_dia.h"
#include "motion/common/interface/kin_cfg_flat_items.h"
#include "motion/common/debug_trace.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using motion::core::job::JobObjKinSingularity;
using motion::core::job::JobResult;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------
static constexpr double DETECTION_MIN_SEGMENT_SIZE = 0.000001;
static constexpr double DETECTION_ALLOWED_DEVIATION = 2.0 / 100.0;
static constexpr double DETECTION_ALLOWED_SLOPE = 180.0 / 0.001;
static constexpr std::uint8_t DEVIATION_CHECK_SAMPLE_COUNT = 7;
static constexpr double MAX_DEVIATION_CHECK_RELAXATION = 1.1;

static constexpr double MODULO_CHECK_EPS = 0.001;  ///< 0.001°; epsilon for check, if we found a modulo gap instead of a singularity
static constexpr std::uint32_t MAX_MODULO_GAPS_PER_COMMAND = 10;   ///< maximum number of modulo gaps per command, to avoid infinite loops in case of errors in the geometry job list (e.g. due to wrong configuration of the kinematics)

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------


JobResult JobObjKinSingularity::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{
  JobResult result = JobResult::STS_OK;

  if (!jobList)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] ()
                      {
                        return self->detectSingularityJob();
                      }, "JobObjKinSingularity::detectSingularityJob()", SectionNameList::g_singularityDetect.getID());
      jobList->addJob([self = this] ()
                      {
                        return self->handleSingularityJob();
                      }, "JobObjKinSingularity::handleSingularityJob()", SectionNameList::g_singularityHandle.getID());
      break;

    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

JobResult JobObjKinSingularity::registerOutputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;
  result.push_back(FirstKinSingularity::registerPublishMutable(handler, &SectionNameList::g_singularityDetect, "JobObjKinSingularity::detectSingularityJob()", m_firstKinSingularity));
  result.push_back(SuppressSingularityDetectionJD::registerPublishMutable(handler, &SectionNameList::g_cmdData, "JobObjKinSingularity::detectSingularityJob()", m_suppressSingularityDetection));

  return checkResultsVector(result);
}

JobResult JobObjKinSingularity::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  const ICmdPtr* iCmd {};
  const IObjPtr* iObj {};
  const IGeometryReadWritePtr* geoIF {};
  const IInsertCmdHelperPtr* insertCmdHlp {};
  const ISplitCmdHelperPtr* splitCmdHlp {};
  const ObjKinCfg* kinCfgPtr {};
  std::vector<JobResult> result;
  result.push_back(ICmdPtr::readWhenAvailable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, iCmd));
  result.push_back(IObjPtr::readWhenAvailable(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, iObj));
  result.push_back(ObjKinCfg::readWhenAvailable(handler, &SectionNameList::g_objData, SectionMatchMode::MATCH_SECTION_EXACT, kinCfgPtr));
  result.push_back(IInsertCmdHelperPtr::readWhenAvailable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, insertCmdHlp));
  result.push_back(ISplitCmdHelperPtr::readWhenAvailable(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, splitCmdHlp));
  result.push_back(IGeometryReadWritePtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjKinSingularity::detectSingularityJob()", geoIF));
  result.push_back(KinematicsPos::registerRead(handler, &SectionNameList::g_geometryOutput, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinSingularity::detectSingularityJob()", m_geoIpoPosACS));
  result.push_back(KinAxsCfg::registerRead(handler, &SectionNameList::g_singularityDetect, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjKinSingularity::detectSingularityJob()", m_kinAxsCfg));

  auto res = checkResultsVector(result);
  if (jobStatusFailed(res))
  {
    return res;
  }

  m_kinCmd = iCmd->get()->toIKinCmd();
  m_kinObj = iObj->get()->toIObjKin();
  m_dia = iObj->get()->getDiagnosis();
  m_geoIF = geoIF->get();
  m_insertCmdHelper = insertCmdHlp->get();
  m_splitCmdHelper = splitCmdHlp->get();
  m_kinCfg = kinCfgPtr->get();

  return JobResult::STS_OK;
}

motion::core::IAmCreatable* JobObjKinSingularity::createNew() const
{
  return new JobObjKinSingularity();
}

motion::core::IAmCreatable::IDType JobObjKinSingularity::getID() const
{
  return "motion::core::job::JobObjKinSingularity";
}

JobResult JobObjKinSingularity::detectSingularityJob()
{
  auto& firstSingularityRef = m_firstKinSingularity.getRef();
  firstSingularityRef.m_valid = false;

  if (m_suppressSingularityDetection.get())
  {
    return JobResult::STS_OK;
  }

  const auto singularityEps = m_kinCfg->getFlatItems()->getItem<double>(cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS);
  if (singularityEps == 0.0)
  {
    return JobResult::STS_OK;
  }

  double ipoLength;
  JobResult jobResult = m_geoIF->getGeoIpoLength(ipoLength);
  if (jobStatusFailed(jobResult))
  {
    MOTION_CORE_TRACE_ERROR("Error requesting geo ipo length! jobResult:%s", jobStatusToString(jobResult));
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_GENERAL, DETAILED_DIAG_GENERAL_ERROR, m_kinCmd->toICmd()->getFrame()->getSourceInfo(),
                      __FILE__, __FUNCTION__, __LINE__, "Error requesting interpolation length. Error 0x%x", jobResult);
    return jobResult;
  }

  if (fabs(ipoLength) < STD_EPS)
  {
    return JobResult::STS_OK;
  }

  AcsVector acsValuesEnd {AcsVector::Zero()};
  jobResult = getAcsValuesAtIpo(ipoLength, acsValuesEnd);
  if (jobStatusFailed(jobResult))
  {
    return jobResult;
  }

  double ipoStart = 0.0;
  auto maxNumModuloGaps = MAX_MODULO_GAPS_PER_COMMAND;  // to avoid infinite loops in case of errors in the geometry job list (e.g. due to wrong configuration of the kinematics)
  while (maxNumModuloGaps > 0)
  {
    AcsVector acsValuesStart {AcsVector::Zero()};
    jobResult = getAcsValuesAtIpo(ipoStart, acsValuesStart);
    if (jobStatusFailed(jobResult))
    {
      return jobResult;
    }

    jobResult = checkSegment(ipoStart, acsValuesStart, ipoLength, acsValuesEnd);
    if (jobResult == JobResult::STS_OK)
    {
      // If checkSegment returns STS_OK, it did not find the end of a problematic region.
      // This may be because there was no problem, or because the problematic region reaches
      // all the way to the end of the motion. To detect the latter case, we give the the
      // algorithm a synthetic region behind the motion that is guaranteed to be non-singular
      // (here: constant position for 1 IPO unit).
      handleDirectSegment(ipoLength, AcsVector::Zero(), ipoLength + 1, AcsVector::Zero());
    }

    // on error or when no singularity was found or when the singularity is not a modulo gap of one axis, then we continue.
    if (job::jobStatusFailed(jobResult) || !firstSingularityRef.m_valid ||
        !singularityIsAxisModulo(firstSingularityRef))
    {
      break;
    }

    // the singularity is not real but a modulo gap -> ignore it and search again for singularities after the modulo gap
    firstSingularityRef.m_valid = false;
    ipoStart = firstSingularityRef.m_ipoLength + firstSingularityRef.m_ipoPrecision + STD_EPS;
    if (ipoStart >= ipoLength)
    {
      // we are already at the end of the path -> abort search here
      break;
    }

    --maxNumModuloGaps;
  }

  if (job::jobStatusSucceeded(jobResult) && firstSingularityRef.m_valid)
  {
    // Only try to calculate the KinPose at the singularity if one was actually found.
    auto kinPoseResult = m_geoIF->getGeoKinPoseFromIpoParam(firstSingularityRef.m_ipoLength, firstSingularityRef.m_kinPose);
    if (jobStatusFailed(kinPoseResult)) // Only override jobResult if k inPoseResult is more severe
    {
      jobResult = kinPoseResult;
    }
  }
  if (job::jobStatusFailed(jobResult))
  {
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_BWD_TRAFO_JOBLIST,
                      (jobResult == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_INTER_POS_NOT_ALLOWED : DETAILED_DIAG_GENERAL_ERROR, m_kinCmd->toICmd()->getFrame()->getSourceInfo(),
                      __FILE__, __FUNCTION__, __LINE__);
  }
  return jobResult;
}

bool JobObjKinSingularity::singularityIsAxisModulo(const cmd::FirstKinSingularityT& singularity) const
{
  // sanity check
  if (singularity.m_mostDominantAxis >= MAX_AXES_PER_KIN)
  {
    MOTION_CORE_TRACE_ERROR("singularity.m_mostDominantAxis (%u) is larger than MAX_AXES_PER_KIN!", singularity.m_mostDominantAxis);
    return false;
  }
  const auto kinAxsCfg = m_kinAxsCfg->get().m_axsCfg[singularity.m_mostDominantAxis];

  // another sanity check
  if (!kinAxsCfg)
  {
    MOTION_CORE_TRACE_ERROR("singularity.m_mostDominantAxis (%u) has no axis configuration (kinAxsCfg)!", singularity.m_mostDominantAxis);
    return false;
  }

  double axsModulo = kinAxsCfg->getAxisModuloValue();
  if (!kinAxsCfg->getAxisModulo() || (axsModulo < STD_EPS))
  {
    // its no modulo axis --> real singularity
    return false;
  }

  // its a modulo axis --> compare the gap before and after the singularity with the modulo value
  AcsVector acsValues1 {AcsVector::Zero()};
  auto jobResult1 = getAcsValuesAtIpo(singularity.m_ipoLength - singularity.m_ipoPrecision, acsValues1);
  AcsVector acsValues2 {AcsVector::Zero()};
  auto jobResult2 = getAcsValuesAtIpo(singularity.m_ipoLength + singularity.m_ipoPrecision, acsValues2);
  if (jobStatusFailed(jobResult1) || jobStatusFailed(jobResult2))
  {
    MOTION_CORE_TRACE_ERROR("Can't calculate ACS positions for modulo check of axis %u!", singularity.m_mostDominantAxis);
    return false;
  }

  double axsPos1 = acsValues1[singularity.m_mostDominantAxis];
  double axsPos2 = acsValues2[singularity.m_mostDominantAxis];

  // Calculate the absolute difference between the two positions
  double posDifference = std::fabs(axsPos2 - axsPos1);
  
  // Calculate the remainder when dividing the difference by the modulo value
  double remainder = std::fmod(posDifference, axsModulo);
  
  // Check if the remainder is close to zero or close to the modulo value
  // (which would indicate the difference is a multiple of the modulo)
  bool isMultipleOfModulo = (remainder < MODULO_CHECK_EPS) || (std::fabs(remainder - axsModulo) < MODULO_CHECK_EPS);
  
  // If the difference is a multiple of the modulo, this is a modulo gap, not a real singularity
  return isMultipleOfModulo;
}

JobResult JobObjKinSingularity::calculateMoveDirectIpoParams(double singularityEps, double& ipoParamStart, double& ipoParamEnd, bool& endWithMoveDirect) const
{
  double ipoLength;
  JobResult jobStatus = m_geoIF->getGeoIpoLength(ipoLength);
  if (jobStatusFailed(jobStatus))
  {
    MOTION_CORE_TRACE_ERROR("Error requesting geo ipo length! jobResult:%s", jobStatusToString(jobStatus));
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_GENERAL, DETAILED_DIAG_GENERAL_ERROR, m_kinCmd->toICmd()->getFrame()->getSourceInfo(),
                      __FILE__, __FUNCTION__, __LINE__, "Error requesting interpolation length. Error 0x%x", jobStatus);
    return jobStatus;
  }
  ipoParamStart = m_firstKinSingularity.get().m_ipoLength - singularityEps;
  ipoParamEnd = m_firstKinSingularity.get().m_ipoLength + singularityEps;
  endWithMoveDirect = false;

  // If we should start the new inserted moveDirect command at ipo < 0, we instead set the start to ipo = 0.
  // This also ensures that the initial command's target position will be set to the startMoveDirectIpo = 0.
  // Then the command will have a total ipo length of 0 after the split.
  // This is due to limitations of the insert helper, that can only append a new command to an existing one.
  if (ipoParamStart < 0)
  {
    ipoParamStart = 0;
  }

  // if the calculated moveDirect's end positions is beyond the original command, we omit splitting the command
  // and just insert the moveDirect command from startMoveIpo until ipoLength.
  // Thus end with a moveDrect command
  if (ipoParamEnd > ipoLength)
  {
    ipoParamEnd = ipoLength;
    endWithMoveDirect = true;
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinSingularity::calculateMoveDirectPositions(double ipoParamStart, double ipoParamEnd, AcsVector& acsValuesStart, AcsVector& acsValuesEnd, motion::core::cmd::KinPose& kinPoseStart) const
{
  JobResult jobStatus = m_geoIF->getGeoKinPoseFromIpoParam(ipoParamStart, kinPoseStart);
  if (jobStatusFailed(jobStatus))
  {
    MOTION_CORE_TRACE_ERROR("Error calculating KinPose at moveDirect start ipo length. Ipo value was: %f", ipoParamStart);
    return jobStatus;
  }

  jobStatus = getAcsValuesAtIpo(ipoParamStart, acsValuesStart);
  if (jobStatusFailed(jobStatus))
  {
    MOTION_CORE_TRACE_ERROR("Error calculating start ACS position for the moveDirect command");
    return jobStatus;
  }

  jobStatus = getAcsValuesAtIpo(ipoParamEnd, acsValuesEnd);
  if (jobStatusFailed(jobStatus))
  {
    MOTION_CORE_TRACE_ERROR("Error calculating end ACS position for the moveDirect command");
    return jobStatus;
  }

  return JobResult::STS_OK;
}

void JobObjKinSingularity::setDiagnosesForDisabledSingularityHandling() const
{
  std::string maxMotionAxisName {"Unknown"};
  for (auto axis : m_kinCfg->getKinAxsNames())
  {
    if (static_cast<KinAxsMeaning>(m_firstKinSingularity.get().m_mostDominantAxis) == *m_kinCfg->getKinAxsMeaning(axis))
    {
      maxMotionAxisName = axis;
      break;
    }
  }
  m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_SINGULARITY_HANDLING, DETAILED_DIAG_SINGULARITY_DISABLED_BY_CFG, __FILE__, __FUNCTION__, __LINE__,
                    "PCS Position: %s, dominant axis %s",
                    KinBasicHelper::getKinPosString(m_firstKinSingularity.get().m_kinPose, *m_kinObj).c_str(), maxMotionAxisName.c_str());
}

JobResult JobObjKinSingularity::checkRangeAndDeviation(const double singularityEps, const double ipoParamStart, const double ipoParamEnd, const AcsVector& acsValuesStart, const AcsVector& acsValuesEnd) const
{
  if (m_firstKinSingularity.get().m_ipoPrecision > singularityEps)
  {
    MOTION_CORE_TRACE_ERROR("the singularity's range was bigger than the allowed epsilon; range: %f epsilon: %f", m_firstKinSingularity.get().m_ipoPrecision, singularityEps);
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_MOVE, DETAILED_DIAG_SINGULARITY_TOO_LARGE, __FILE__, __FUNCTION__, __LINE__, "%f > %f", m_firstKinSingularity.get().m_ipoPrecision, singularityEps);
    return JobResult::ERR_SINGULARITY;
  }

  double maxDeviation;
  JobResult jobStatus = findMaxDeviation(ipoParamStart, ipoParamEnd, acsValuesStart, acsValuesEnd, maxDeviation);
  if (jobStatusFailed(jobStatus))
  {
      MOTION_CORE_TRACE_ERROR("Error calculating the max deviation from the moveLin command. JobResult: %s", jobStatusToString(jobStatus));
    return jobStatus;
  }

  if (maxDeviation > (singularityEps * MAX_DEVIATION_CHECK_RELAXATION))
  {
    MOTION_CORE_TRACE_ERROR("The deviation from the moveLin command was greater than the maximum allowed deviation. Found deviation: %f max allowed deviation: %f", maxDeviation, singularityEps);
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_MOVE, DETAILED_DIAG_SINGULARITY_MOVE_DEVIATION, __FILE__, __FUNCTION__, __LINE__, "%f > %f", maxDeviation, singularityEps);
    return JobResult::ERR_SINGULARITY;
  }
  return JobResult::STS_OK;
}

JobResult JobObjKinSingularity::createAndInsertMoveDirectCommand(const AcsVector& acsValuesEnd, const cmd::KinPose& kinPoseStart) const
{
  // prepare the moveDirectEx command
  cmd::kin::KinCmdMoveDirectDataEx cmdDataMoveDirect {};
  auto& moveDirectCmdValuesRef = cmdDataMoveDirect.getRef();

  moveDirectCmdValuesRef.m_cmdPos.m_size = MAX_AXES_PER_KIN;
  for (auto idx = 0u; idx < moveDirectCmdValuesRef.m_cmdPos.m_size; idx++)
  {
    moveDirectCmdValuesRef.m_cmdPos.m_data[idx].m_value = acsValuesEnd[idx];
    moveDirectCmdValuesRef.m_cmdPos.m_data[idx].m_extMeaning.m_meaning = static_cast<cmd::Meaning>(static_cast<std::uint32_t>(cmd::Meaning::AX1) + idx);
    moveDirectCmdValuesRef.m_cmdPos.m_data[idx].m_extMeaning.m_attribute = cmd::AddAttributes::UNDEF;
  }

  moveDirectCmdValuesRef.m_cmdCOS = cmd::kin::CmdTargetCOS::ACS;

  const auto& dynamics = m_kinCfg->getSingularityDynamicFactors();
  moveDirectCmdValuesRef.m_cmdDynamicLimFactors.m_acc = dynamics.m_acc;
  moveDirectCmdValuesRef.m_cmdDynamicLimFactors.m_dec = dynamics.m_dec;
  moveDirectCmdValuesRef.m_cmdDynamicLimFactors.m_jrkAcc = dynamics.m_jerkAcc;
  moveDirectCmdValuesRef.m_cmdDynamicLimFactors.m_jrkAcc2 = dynamics.m_jerkAcc;
  moveDirectCmdValuesRef.m_cmdDynamicLimFactors.m_jrkDec = dynamics.m_jerkDec;
  moveDirectCmdValuesRef.m_cmdDynamicLimFactors.m_jrkDec2 = dynamics.m_jerkDec;
  moveDirectCmdValuesRef.m_cmdDynamicLimFactors.m_vel = dynamics.m_vel;

  // insert the command and retrieve the new GeometryInterface
  const IGeometryReadWritePtr* moveDirectGeoIf = nullptr;
  const cmd::kin::IKinCmd* insertedKinCmd = nullptr;
  const cmd::CmdResult cmdStatus = m_insertCmdHelper->insertNewKinCmd(m_kinCmd->toICmd(), cmd::kin::KinCmdType::KIN_CMD_MOVE_DIRECT_EX, cmdDataMoveDirect, &insertedKinCmd, &moveDirectGeoIf);
  if (cmd::cmdStatusFailed(cmdStatus))
  {
    MOTION_CORE_TRACE_ERROR("Error inserting the moveDirect command");
    return JobResult::ERR_NOK;    // TODO: check if there is a more expressive error code
  }

  if (insertedKinCmd)
  {
    setNoBlendingToPrevCommand(insertedKinCmd);
  }

  // set the start position of the moveDirect command
  JobResult jobStatus = moveDirectGeoIf->get()->setGeoKinPoseStart(kinPoseStart);
  if (jobStatusFailed(jobStatus))
  {
    MOTION_CORE_TRACE_ERROR("Error setting geo kin pose start of the moveDirect command");
    return jobStatus;
  }

  return JobResult::STS_OK;
}

void JobObjKinSingularity::setNoBlendingToPrevCommand(const cmd::kin::IKinCmd* command)
{
  IJobDataHandler* cmdJobDataHandler = command->toICmd()->getJobDataHandler();
  if (cmdJobDataHandler)
  {
    NoBlendingToPrevCmd* noBlendingToPrevCmd {};
    // ignore return value for case that this job data does not exist, pointer will be checked for nullptr before usage
    (void)NoBlendingToPrevCmd::registerReadMutable(cmdJobDataHandler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "", noBlendingToPrevCmd);
    if (noBlendingToPrevCmd)
    {
      noBlendingToPrevCmd->set(true);
    }
  }
}

JobResult JobObjKinSingularity::splitOriginalCommand(const double ipoParam) const
{
  cmd::kin::IKinCmd* childCmdAfterSplit {};
  const cmd::CmdResult cmdStatus = m_splitCmdHelper->splitKinCmd(*m_kinCmd, ipoParam, &childCmdAfterSplit, nullptr, SectionNameList::g_singularityDetect.getID());
  if (motion::core::cmd::cmdStatusFailed(cmdStatus) || !childCmdAfterSplit)
  {
    MOTION_CORE_TRACE_ERROR("Error splitting original command at ipo %f", ipoParam);
    return JobResult::ERR_NOK;    // TODO: check if there is a more expressive error code
  }
  setNoBlendingToPrevCommand(childCmdAfterSplit);
  return JobResult::STS_OK;
}

JobResult JobObjKinSingularity::handleSingularityJob() const
{
  const auto singularityEps = m_kinCfg->getFlatItems()->getItem<double>(cfg::KinCfgFlatItemsEnum::SINGULARITY_EPS);
  const auto singularityHandlingEnabled = m_kinCfg->getFlatItems()->getItem<bool>(cfg::KinCfgFlatItemsEnum::SINGULARITY_HANDLING_ENABLED);

  // This job should handle the found singularity. It gets data of the singularity from the JobData "m_firstKinSingularity".
  // This JobData might by either set by JobObjKinSingularity::detectSingularityJob() or by an other JobObject, that overwrote the JobData "m_firstKinSingularity".
  if (!m_firstKinSingularity.get().m_valid || !m_firstKinSingularity.get().m_doHandle)
  {
    // no singularity found --> nothing to do
    return JobResult::STS_OK;
  }

  double ipoParamStartMoveDirect;
  double ipoParamEndMoveDirect;
  bool endWithMoveDirect;
  JobResult jobStatus = calculateMoveDirectIpoParams(singularityEps, ipoParamStartMoveDirect, ipoParamEndMoveDirect, endWithMoveDirect);
  if (jobStatusFailed(jobStatus))
  {
    return jobStatus;
  }

  cmd::KinPose kinPoseStartMoveDirect;
  AcsVector acsValuesStartMoveDirect {AcsVector::Zero()};
  AcsVector acsValuesEndMoveDirect {AcsVector::Zero()};
  jobStatus = calculateMoveDirectPositions(ipoParamStartMoveDirect, ipoParamEndMoveDirect, acsValuesStartMoveDirect, acsValuesEndMoveDirect, kinPoseStartMoveDirect);
  if (jobStatusFailed(jobStatus))
  {
    return jobStatus;
  }

  if (!singularityHandlingEnabled)
  {
    setDiagnosesForDisabledSingularityHandling();
    return JobResult::ERR_SINGULARITY;
  }

  if (m_firstKinSingularity.get().m_doCheck)
  {
    jobStatus = checkRangeAndDeviation(singularityEps, ipoParamStartMoveDirect, ipoParamEndMoveDirect, acsValuesStartMoveDirect, acsValuesEndMoveDirect);
    if (jobStatusFailed(jobStatus))
    {
      return jobStatus;
    }
  }

  std::copy(acsValuesStartMoveDirect.begin(), acsValuesStartMoveDirect.end(), std::begin(kinPoseStartMoveDirect.m_axes));

  if (!endWithMoveDirect)
  {
    jobStatus = splitOriginalCommand(ipoParamEndMoveDirect);
    if (jobStatusFailed(jobStatus))
    {
      return jobStatus;
    }
  }

  jobStatus = createAndInsertMoveDirectCommand(acsValuesEndMoveDirect, kinPoseStartMoveDirect);
  if (jobStatusFailed(jobStatus))
  {
    return jobStatus;
  }

  jobStatus = m_geoIF->setGeoKinPoseEnd(kinPoseStartMoveDirect);
  if (jobStatusFailed(jobStatus))
  {
    MOTION_CORE_TRACE_ERROR("Error setting geo kin pose end of the original command");
    return jobStatus;
  }

  MOTION_CORE_TRACE_MESSAGE("Singularity detected in %s (ID: %i) at IPO value %f. Inserting moveDirect command.",
                            m_kinCmd->toICmd()->getCmdName(),
                            m_kinCmd->toICmd()->getFrame()->getId(),
                            m_firstKinSingularity.get().m_ipoLength);
  MOTION_CORE_TRACE_MESSAGE("Inserted command starts at [%f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f]",
                            kinPoseStartMoveDirect.m_axes[0],
                            kinPoseStartMoveDirect.m_axes[1],
                            kinPoseStartMoveDirect.m_axes[2],
                            kinPoseStartMoveDirect.m_axes[3],
                            kinPoseStartMoveDirect.m_axes[4],
                            kinPoseStartMoveDirect.m_axes[5],
                            kinPoseStartMoveDirect.m_axes[6],
                            kinPoseStartMoveDirect.m_axes[7],
                            kinPoseStartMoveDirect.m_axes[8],
                            kinPoseStartMoveDirect.m_axes[9],
                            kinPoseStartMoveDirect.m_axes[10],
                            kinPoseStartMoveDirect.m_axes[11],
                            kinPoseStartMoveDirect.m_axes[12],
                            kinPoseStartMoveDirect.m_axes[13],
                            kinPoseStartMoveDirect.m_axes[14],
                            kinPoseStartMoveDirect.m_axes[15]);
  MOTION_CORE_TRACE_MESSAGE("Inserted command ends at [%f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f]",
                            acsValuesEndMoveDirect[0],
                            acsValuesEndMoveDirect[1],
                            acsValuesEndMoveDirect[2],
                            acsValuesEndMoveDirect[3],
                            acsValuesEndMoveDirect[4],
                            acsValuesEndMoveDirect[5],
                            acsValuesEndMoveDirect[6],
                            acsValuesEndMoveDirect[7],
                            acsValuesEndMoveDirect[8],
                            acsValuesEndMoveDirect[9],
                            acsValuesEndMoveDirect[10],
                            acsValuesEndMoveDirect[11],
                            acsValuesEndMoveDirect[12],
                            acsValuesEndMoveDirect[13],
                            acsValuesEndMoveDirect[14],
                            acsValuesEndMoveDirect[15]);

  return JobResult::STS_INSERT_CMD; // we modify the cmd buffer and have to delete the prepare list
}

JobResult JobObjKinSingularity::findMaxDeviation(double ipoParamStart, double ipoParamEnd, const AcsVector& acsValuesStart, const AcsVector& acsValuesEnd, double& maxDeviation) const
{
  motion::core::cmd::KinPose outputDirect;
  motion::core::cmd::KinPose geoPosition;

  double deviation = std::numeric_limits<double>::min();

  // take samples from the movement
  // calculate the PCS position at every sample point for the interpolated ACS position
  // compare the the spatial distance from the linear movement to the interpolated ACS movement
  for (std::uint8_t currentSample = 1; currentSample <= DEVIATION_CHECK_SAMPLE_COUNT; currentSample++)
  {
    motion::core::cmd::KinPose inputDirect;
    double interpolationValue = static_cast<double>(currentSample) / static_cast<double>(DEVIATION_CHECK_SAMPLE_COUNT + 1);
    const double currentIpo = ipoParamStart + interpolationValue * (ipoParamEnd - ipoParamStart);

    // get the actual moveLin position
    JobResult status = m_geoIF->getGeoKinPoseFromIpoParam(currentIpo, geoPosition);
    if (jobStatusFailed(status))
    {
      MOTION_CORE_TRACE_ERROR("Error calculating MCS Position at ipo: %f", currentIpo);
      return status;
    }

    // generate the interpolated ACS values
    AcsVector acsValuesInterpolated = acsValuesStart + interpolationValue * (acsValuesEnd - acsValuesStart);
    std::copy(acsValuesInterpolated.begin(), acsValuesInterpolated.end(), inputDirect.m_axes);

    // calculate the PCS position corresponding to the ACS values
    status = m_kinCmd->runFwdTrafoJobList(inputDirect, outputDirect, motion::core::cmd::CoordSys::ACS, motion::core::cmd::CoordSys::PCS);
    if (jobStatusFailed(status))
    {
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST,
                        (status == JobResult::ERR_TRAFO_UNREACHABLE) ? DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED : DETAILED_DIAG_GENERAL_ERROR, m_kinCmd->toICmd()->getFrame()->getSourceInfo(),
                        __FILE__, __FUNCTION__, __LINE__);
      MOTION_CORE_TRACE_ERROR("Error running FwdTrafoJobList");
      return status;
    }

    /*
    NOTE:
    For now we are only using the spatial distance between the moveLin position and the moveDirect position.
    */
    double distance = motion::core::geo::kinPoseDistance(geoPosition, outputDirect, m_geoIF->getKinPoseInfo(), 0.0);

    deviation = std::max(deviation, distance);
  }

  maxDeviation = deviation;
  return JobResult::STS_OK;
}

JobResult JobObjKinSingularity::getAcsValuesAtIpo(double ipoParam, JobObjKinSingularity::AcsVector& acsValues) const
{
  std::optional<motion::core::cmd::PoseT> poseMCS;
  auto jobRes = GeoJobListHelper::callGeoJobList(ipoParam, 1E10, m_kinCmd, poseMCS);
  if (job::jobStatusFailed(jobRes))
  {
    MOTION_CORE_TRACE_ERROR("JobObjKinSingularity: The geometry chain could not be calculated successfully at way %g m.", ipoParam);
    if (m_dia)
    {
      if (jobRes == JobResult::ERR_TRAFO_UNREACHABLE)
      {
        if (poseMCS)
        {
          m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST, motion::core::DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED,
                            m_kinCmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                            "MCS Pos (%g, %g, %g); Ori (%g, %g, %g, %g)",
                            poseMCS->m_pos.x(), poseMCS->m_pos.y(), poseMCS->m_pos.z(),
                            poseMCS->m_ori.x(), poseMCS->m_ori.y(), poseMCS->m_ori.z(), poseMCS->m_ori.w());
        }
        else
        {
          m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST, motion::core::DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED,
                            m_kinCmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "");       // don't add any more info (because we don't have any)
        }
        return jobRes;
      }

      // fallback for other errors
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST, motion::core::DETAILED_DIAG_MATH_ERROR,
                        m_kinCmd->toICmd()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Geometry JobList returned error 0x%x", jobRes);
    }
    return jobRes;
  }

  std::copy_n(m_geoIpoPosACS->get().m_axes, MAX_AXES_PER_KIN, acsValues.begin());
  return JobResult::STS_OK;
}

JobResult JobObjKinSingularity::checkSegment(double ipoParamFrom, const AcsVector& acsValuesFrom, double ipoParamTo, const AcsVector& acsValuesTo)
{
  const double ipoParamM1 = ipoParamFrom + (ipoParamTo - ipoParamFrom) * (1.0 / 3.0);
  const double ipoParamM2 = ipoParamFrom + (ipoParamTo - ipoParamFrom) * (2.0 / 3.0);

  AcsVector acsValuesM1 {AcsVector::Zero()};
  JobResult error = getAcsValuesAtIpo(ipoParamM1, acsValuesM1);

  if (job::jobStatusFailed(error))
  {
    // exit on error, return error to stop the recursion
    return error;
  }

  AcsVector acsValuesM2 {AcsVector::Zero()};
  error = getAcsValuesAtIpo(ipoParamM2, acsValuesM2);

  if (job::jobStatusFailed(error))
  {
    // exit on error, return error to stop the recursion
    return error;
  }

  // Check if acsValuesM1 and acsValuesM2 are close to the direct connection from acsValuesFrom to acsValuesTo
  if (isApproxDirect(ipoParamFrom, acsValuesFrom, ipoParamM1, acsValuesM1, ipoParamTo, acsValuesTo) &&
      isApproxDirect(ipoParamFrom, acsValuesFrom, ipoParamM2, acsValuesM2, ipoParamTo, acsValuesTo))
  {
    // If so, handle this segment as approximately direct, and stop processing if the handler tells to do so
    return handleDirectSegment(ipoParamFrom, acsValuesFrom, ipoParamTo, acsValuesTo);
  }
  else
  {
    // otherwise, split into three segments and handle recursively (but stop if either segment fails with an error)
    error = checkSegment(ipoParamFrom, acsValuesFrom, ipoParamM1, acsValuesM1);
    if (error != JobResult::STS_OK)
    {
      return error;
    }
    error = checkSegment(ipoParamM1, acsValuesM1, ipoParamM2, acsValuesM2);
    if (error != JobResult::STS_OK)
    {
      return error;
    }
    error = checkSegment(ipoParamM2, acsValuesM2, ipoParamTo, acsValuesTo);
    return error;
  }
}

bool JobObjKinSingularity::isApproxDirect(double ipoParamFrom, const AcsVector& acsValuesFrom, double ipoParamMid, const AcsVector& acsValuesMid, double ipoParamTo, const AcsVector& acsValuesTo)
{
  // Segments shorter than MIN_SEGMENT_SIZE are assumed to be linear (to cope with non-continuous functions that
  // don't become linear no matter how short you split),
  if (ipoParamTo - ipoParamFrom < DETECTION_MIN_SEGMENT_SIZE)
  {
    return true;
  }

  // Calculate the position that would occur on a move_direct between start and end at the given ipo position
  const double totalLength = (acsValuesTo - acsValuesFrom).norm();

  const AcsVector acsValuesInterpolated = acsValuesFrom + (acsValuesTo - acsValuesFrom) * ((ipoParamMid - ipoParamFrom) / (ipoParamTo - ipoParamFrom));

  // Check that calculated position and given midPos differ by less than ALLOWED_DEVIATION
  return (acsValuesInterpolated - acsValuesMid).norm() < totalLength * DETECTION_ALLOWED_DEVIATION;
}

JobResult JobObjKinSingularity::handleDirectSegment(double ipoParamFrom, const AcsVector& acsValuesFrom, double ipoParamTo, const AcsVector& acsValuesTo)
{
  cmd::FirstKinSingularityT& singularity = m_firstKinSingularity.getRef();

  // Find out how much the position changes per ipo unit in this roughly linear segment
  const double slope = (acsValuesTo - acsValuesFrom).norm() / (ipoParamTo - ipoParamFrom);
  if (slope > DETECTION_ALLOWED_SLOPE)
  {
    if (!singularity.m_valid)
    {
      // If this is the first segment that exceeds the allowed slope, we record segment start position
      singularity.m_ipoLength = ipoParamFrom;
      (acsValuesTo - acsValuesFrom).cwiseAbs().maxCoeff(&singularity.m_mostDominantAxis);
      singularity.m_valid = true;
    }
    // Otherwise, the region exceeding the allowed slope is continuing, so nothing new here.
  }
  else
  {
    if (singularity.m_valid)
    {
      // If we previously found a segment that exceeds the slope, and this segment is fine, we found the end
      // of the problematic region. Thus, we store the region mid point and length in FirstKinSingularityT
      // and stop search.
      const double start = singularity.m_ipoLength, end = ipoParamFrom;
      singularity.m_ipoLength = (start + end) / 2;
      singularity.m_ipoPrecision = (end - start) / 2;
      return JobResult::STS_CHECK_FAILED;
    }
  }
  return JobResult::STS_OK;
}
