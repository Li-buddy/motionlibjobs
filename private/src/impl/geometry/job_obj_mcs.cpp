// ---------------------------------------------------------------------------
//
/// @file       job_obj_mcs.cpp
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
/// This file is part of the motion library and implements the job object for
/// MCS transformations.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cassert>
#include <cmath>

#include "motion/kinematics/interface/i_joint_trafo.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/kinematics/common/capability_helper.h"
#include "motion/kinematics/common/parameter_helper.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/common/debug_trace.h"

#include "motion/core/extension/i_kin_data.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/extension/i_obj.h"
#include "motion/core/extension/i_obj_kin.h"

#include "motion/jobs/ext_dep_mgr.h"
#include "motion/base/interface/i_obj_factory.h"
#include "motion/core/internal/i_obj_master.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_cmd_frame.h"
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/jobs/interface/i_kin_cmd.h"

#include "job_obj_mcs.h"
#include "motion/kinematics/interface/euler_angle.h"

#include "motion/common/diagnosis/motion_core_main_diag.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

const Section* JobObjMCS::GEO_JOBLIST_SECTIONS[static_cast<int>(motion::core::joint_trafo::JntTrafoType::ADDITIONAL) + 1]
{ // BASE/ROBOT                             ORIENTATION                               ADDITIONAL
  &SectionNameList::g_geometryACSTrafo,  &SectionNameList::g_geometryACSTrafoOri,  &SectionNameList::g_geometryACSTrafoAdd,
};

const Section* JobObjMCS::FWD_TRAFO_SECTIONS[static_cast<int>(motion::core::joint_trafo::JntTrafoType::ADDITIONAL) + 1]
{ // BASE/ROBOT                             ORIENTATION                               ADDITIONAL
  &FwdTrafoSectionNameList::g_ACStoMCS,  & FwdTrafoSectionNameList::g_ACStoMCSOri,  & FwdTrafoSectionNameList::g_ACStoMCSAdd,
};

const Section* JobObjMCS::BWD_TRAFO_SECTIONS[static_cast<int>(motion::core::joint_trafo::JntTrafoType::ADDITIONAL) + 1]
{ // BASE/ROBOT                             ORIENTATION                               ADDITIONAL
  &BwdTrafoSectionNameList::g_MCStoACS,  & BwdTrafoSectionNameList::g_MCStoACSOri,  & BwdTrafoSectionNameList::g_MCStoACSAdd,
};

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobObjMCS::JobObjMCS()
{
  if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::BASE))
  {
    m_wcsCoordSys = std::make_unique<WcsCoordSys>();
  }
}


IJobObjMCS* IJobObjMCS::from(IJobObject* jobObj) noexcept
{
  return static_cast<IJobObjMCS*>(static_cast<JobObjMCS*>(jobObj));
}


JobResult JobObjMCS::addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
{

  if ( !jobList )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  if (m_usageMode == UsageMode::USE_CARTESIAN)
  {
    return JobObjMCSFallbackCartesian::addJobsToJoblist(*jobList, jobListType);
  }

  // job registration for MCS transformation (either commanded MCS or fallback)
  JobResult result = JobResult::STS_OK;
  switch (jobListType)
  {
    case JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      if (m_usageMode == UsageMode::USE_FALLBACK_MCS)
      {
        jobList->addJob([self = this] () { return self->cmdInitTrafo(); }, "JobObjMCS::cmdInitTrafo()", SectionNameList::g_initJointTrafo.getID());
      }
      else
      {
        jobList->addJob([self = this] () { return self->initTrafo(); }, "JobObjMCS::initTrafo()", SectionNameList::g_initJointTrafo.getID());
      }
      jobList->addJob([self = this] () { return self->determineAxisHints(); }, "JobObjMCS::determineAxisHints()", SectionNameList::g_setAxisHints.getID());
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
      jobList->addJob([self = this] () { return self->bwdTrafo(self->m_mcsPosExec->get(), self->m_acsPosExec.getRef()); }, "JobObjMCS::bwdTrafo()", GEO_JOBLIST_SECTIONS[m_powIdx]->getID());
      if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::ORIENTATION))
      {
        jobList->addJob([self = this] () { return self->calcOriFromAxValues(self->m_poseWithoutOri->get(), self->m_poseWithOri.getRef()); }, "JobObjMCS::calcOriFromAxValues()", SectionNameList::g_geometryFwdAxisOri.getID());
      }
      break;

    case JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
      if (m_usageMode == UsageMode::USE_FALLBACK_MCS)
      {
        jobList->addJob([self = this] () { return self->cmdInitTrafo(); }, "JobObjMCS::cmdInitTrafo()", SectionNameList::g_initJointTrafo.getID());
      }
      else
      {
        jobList->addJob([self = this] () { return self->initTrafo(); }, "JobObjMCS::initTrafo()", SectionNameList::g_initJointTrafo.getID());
      }
      break;

    case JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      result = JobResult::ERR_JOBLIST_IS_EMPTY;
      break;

    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
      if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::BASE))
      {
        jobList->addJob([self = this] (const JobListContext& context) { return self->bwdTrafoWCS(context); }, "JobObjMCS::bwdTrafoWCS()", BwdTrafo2SectionNameList::g_WCStoMCSF.getID());
      }
      break;

    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
      if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::BASE))
      {
        jobList->addJob([self = this] (const JobListContext& context) { return self->fwdTrafoWCS(context); }, "JobObjMCS::fwdTrafoWCS()", FwdTrafo2SectionNameList::g_MCSFtoWCS.getID());
      }
      break;

    case JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
      jobList->addJob([self = this] (const JobListContext& context) { return self->bwdTrafo(context); }, "JobObjMCS::bwdTrafo()", BWD_TRAFO_SECTIONS[m_powIdx]->getID());
      if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::ORIENTATION))
      {
        jobList->addJob([self = this] (const JobListContext& context) { return self->calcOriFromAxValues(context); }, "JobObjMCS::calcOriFromAxValues()", BwdTrafoSectionNameList::g_FwdAxisOri.getID());
      }
      break;

    case JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
      jobList->addJob([self = this] (const JobListContext& context) { return self->fwdTrafo(context); }, "JobObjMCS::fwdTrafo()", FWD_TRAFO_SECTIONS[m_powIdx]->getID());
      if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::ORIENTATION))
      {
        jobList->addJob([self = this] (const JobListContext& context) { return self->removeOriFromPose(context); }, "JobObjMCS::removeOriFromPose()", FwdTrafoSectionNameList::g_BwdAxisOri.getID());
      }
      break;

    default:
      result = JobResult::ERR_JOB_NOT_FOUND;
      break;
  }

  return result;
}

void JobObjMCS::reinitTrafoForUnbufferedCmd()
{
  assert((m_usageMode == UsageMode::USE_FALLBACK_MCS) || (m_usageMode == UsageMode::USE_CARTESIAN)); // this should not happen (only the fallbacks are used in unbuffered commands)
  m_startPosACS = nullptr;      // don't use these
  m_endPosACS = nullptr;        // don't use these  -> use acs ipo values from kinData
  // reset some member data because of reinit
  m_kinPoseCapMCSPtr->set(motion::core::cmd::KinPoseCapabilitiesT(motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI, {}));
  m_kinPoseCapWCSPtr->set(motion::core::cmd::KinPoseCapabilitiesT(motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI, {}));
  m_forbidWCSCmdPtr->set(false);
  if (m_usageMode == UsageMode::USE_CARTESIAN)
  {
    initCartesianSimpleTrafo();
    return;
  }

  // MCS fallback
  m_mcsData.m_isAcsPosSet = false;
  cmdInitTrafo();
  determineAxisHints();
}

JobResult JobObjMCS::registerOutputs(IJobDataHandler *handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  std::vector<JobResult> result;

  // outputs of geometry joblist
  result.push_back(KinematicsPos::registerPublish(handler, GEO_JOBLIST_SECTIONS[m_powIdx], "JobObjMCS::bwdTrafo()", &m_acsPosExec));

  if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::ORIENTATION))
  {
    result.push_back(KinematicsPos::registerPublish(handler, &SectionNameList::g_geometryFwdAxisOri, "JobObjMCS::calOriFromAxValues()", &m_poseWithOri));
  }

  if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::BASE))
  {
    // Just publish the data by POW==BASE. It will then be read-mutable again by all POWs and written.
    result.push_back(KinPoseCapMCSJD::registerPublishMutable(handler, &SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", m_kinPoseCapMCS));
    result.push_back(KinPoseCapWCSJD::registerPublishMutable(handler, &SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", m_kinPoseCapWCS));
    result.push_back(ForbidWCSCommandingJD::registerPublishMutable(handler, &SectionNameList::g_initJointTrafo, "JobObjMCS::cmdInitTrafo()", m_forbidWCSCmd));
  }

  return checkResultsVector(result);
}

JobResult JobObjMCS::registerInputs(IJobDataHandler *handler)
{
  if ( !handler )
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  // inputs of geometry joblist
  std::vector<JobResult> result;

  auto resultCartesian = JobObjMCSFallbackCartesian::registerInputs(*handler);

  // do not check result of KinematicsPos register, since this input is not set in none move cmds like DummyCmd
  KinematicsPos::registerRead(handler, GEO_JOBLIST_SECTIONS[m_powIdx], SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::bwdTrafo()", m_mcsPosExec);
  if (m_powIdx == static_cast<int>(motion::core::joint_trafo::JntTrafoType::ORIENTATION))
  {
    KinematicsPos::registerRead(handler, &SectionNameList::g_geometryFwdAxisOri, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::calcOriFromAxValues()", m_poseWithoutOri);
  }
  // do not check result of CmdTargetKinPose register, since this input is not set in none move cmds like DummyCmd
  cmd::CmdTargetKinPose::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::initTrafo", m_cmdKinPose);

  result.push_back(resultCartesian);
  result.push_back(ICmdPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::registerInputs()", m_cmd));
  result.push_back(ObjKinCfg::registerRead(handler, &SectionNameList::g_setAxisHints, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::determineAxisHints()", m_kinCfg));
  result.push_back(KinPoseCapACSJD::registerRead(handler, &SectionNameList::g_initJointTrafo, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::initTrafo()", m_kinPoseCapACS));
  result.push_back(KinPoseCapMCSJD::registerReadMutable(handler, &SectionNameList::g_initJointTrafo, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::cmdInitTrafo()", m_kinPoseCapMCSPtr));
  result.push_back(KinPoseCapWCSJD::registerReadMutable(handler, &SectionNameList::g_initJointTrafo, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::cmdInitTrafo()", m_kinPoseCapWCSPtr));
  result.push_back(ForbidWCSCommandingJD::registerReadMutable(handler, &SectionNameList::g_initJointTrafo, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::cmdInitTrafo()", m_forbidWCSCmdPtr));

  // ignore the result here and allow the pointers to be invalid later
  KinStartPos::registerRead(handler, &SectionNameList::g_initJointTrafo, SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::initTrafo()", m_startPosACS);
  cmd::CmdKinPosition::registerRead(handler, &SectionNameList::g_setCmdEndPosACS, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::cmdInit()", m_endPosACS);
  IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjMCS::initPathLinesJob()", m_geoIF);
  OriMode1DJD::registerRead(handler, &job::SectionNameList::g_setAxisHints, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::determineAxisHints()", m_oriMode1D);
  motion::core::KinCapabilities::registerRead(handler, &job::SectionNameList::g_posACSReady, motion::core::job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMCS::fwdTrafoWCS()", m_capabilities);

  // check, how the MCS job object should behave
  // - is an explicit MCS commanded --> then use this MCS set
  // - is no MCS set commanded
  //   - is the fallback enabled (MCS configuration unambiguous)?  --> then use the fallback MCS set
  //   - is the fallback disabled (MCS configuration ambiguous)? --> then use the Cartesian fallback
  if (!m_mcsData.m_isEternal)
  {
    // commanded MCS set
    m_usageMode = UsageMode::USE_MCS_SET;
    return checkResultsVector(result);
  }

  // eternal MCS set
  if (m_mcsData.m_setName.empty())      // this is set by the command option
  {
    if (m_mcsData.m_pointOfWork != joint_trafo::JntTrafoType::BASE)
    {
      MOTION_CORE_TRACE_ERROR("The Cartesian fallback is only possible for the BASE trafo!");
      return JobResult::ERR_JOB_NOT_FOUND;    // should never happen
    }
    m_usageMode = UsageMode::USE_CARTESIAN;
    return resultCartesian;
  }

  // this is the MCS fallback, when the configuration is unambiguous (might either be a BASE or ORI trafo)
  const cfg::MCSSet* mcsSet = nullptr;
  assert(m_kinData && m_kinData->get());
  if (!m_kinData || !m_kinData->get())
  {
    MOTION_CORE_TRACE_ERROR("Invalid pointer to kinematics data!");
    return JobResult::ERR_INVALID_POINTER;    // should never happen
  }

  const auto& jntTrafoData = m_kinData->get()->getJointTrafoData();
  m_trafo = (m_mcsData.m_pointOfWork == joint_trafo::JntTrafoType::BASE) ? jntTrafoData.getBaseTrafo() : jntTrafoData.getOriTrafo();
  mcsSet = (m_mcsData.m_pointOfWork == joint_trafo::JntTrafoType::BASE) ? &jntTrafoData.getBaseTrafoMCSsetRef() : &jntTrafoData.getOriTrafoMCSsetRef();

  m_mcsData.m_parameters = &mcsSet->m_param;
  m_mcsData.m_trafoName = mcsSet->m_trafoName;
  m_mcsData.m_axsOffset = mcsSet->m_axsOffset;
  m_mcsData.m_isAcsPosSet = false;
  m_usageMode = UsageMode::USE_FALLBACK_MCS;
  return checkResultsVector(result);
}

motion::core::IAmCreatable * JobObjMCS::createNew() const
{
  return new JobObjMCS();
}

motion::core::IAmCreatable::IDType JobObjMCS::getID() const
{
  return "motion::core::job::JobObjMCS";
}

JobResult JobObjMCS::setJobData(const motion::core::IContainer* jobData)
{
  auto param = motion::core::cmd::OptMCS::safeCast(jobData);
  if (!param)
  {
    MOTION_CORE_TRACE_ERROR("Invalid parameter type! Found %u, expected %u.", jobData ? jobData->getID() : 0, motion::core::cmd::OptMCS::getMyID());
    return JobResult::ERR_INVALID_PARAMETER;
  }

  // save the parameters local
  m_jobContainer = *param;
  m_mcsData = m_jobContainer.get();
  if (!getPOW(m_jobContainer.get().m_trafoName.c_str(), m_pow))
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }
  m_powIdx = static_cast<int>(m_pow);

  // reset some member data because of new job data
  if (m_pow == joint_trafo::JntTrafoType::BASE)
  {
    m_kinPoseCapMCS.set(motion::core::cmd::KinPoseCapabilitiesT(motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI, {}));
    m_kinPoseCapWCS.set(motion::core::cmd::KinPoseCapabilitiesT(motion::core::cmd::PosCap::NO_POS, motion::core::cmd::OriCap::NO_ORI, {}));
    m_forbidWCSCmd.set(false);
  }

  return JobResult::STS_OK;
}

const motion::core::IContainer* JobObjMCS::getJobData() const
{
  return &m_jobContainer;
}

JobResult JobObjMCS::checkParameter(const motion::core::IContainer* optValues, dia::IDia* diagnosis) const
{
  auto param = motion::core::cmd::OptMCS::safeCast(optValues);
  if (!param)
  {
    MOTION_CORE_TRACE_ERROR("Invalid parameter type! Found %u, expected %u.", optValues ? optValues->getID() : 0, motion::core::cmd::OptMCS::getMyID());
    return JobResult::ERR_INVALID_PARAMETER;
  }

  motion::core::joint_trafo::JntTrafoType pow;
  if (!getPOW(param->get().m_trafoName.c_str(), pow))
  {
    // The requested joint transformation is not available.
    diagnosis->clear();
    diagnosis->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_MCS_AXS_TRAFO_NOT_FOUND, __FILE__, __FUNCTION__, __LINE__);
    diagnosis->setDescriptionFmt("chosen joint transformation: %s", param->get().m_trafoName.c_str());
    return JobResult::ERR_INVALID_PARAMETER;
  }
  if ((pow != motion::core::joint_trafo::JntTrafoType::BASE) &&
    (pow != motion::core::joint_trafo::JntTrafoType::ORIENTATION) &&
    (pow != motion::core::joint_trafo::JntTrafoType::ADDITIONAL))
  {
    // The requested transformation type is invalid.
    diagnosis->clear();
    diagnosis->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_MCS_INVALID_POW, __FILE__, __FUNCTION__, __LINE__);
    diagnosis->setDescriptionFmt("Check the chosen transformation type. Actual type: %d", pow);
    return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}

bool JobObjMCS::getPOW(const char* trafoName, motion::core::joint_trafo::JntTrafoType &pow) const
{
  if (m_mcsData.m_isEternal)
  {
    // eternal option is always trafo type base
    pow = m_mcsData.m_pointOfWork;
    return true;
  }

  auto objFactory = motion::jobs::ExtDepMgr::getInstance()->getObjFactory();
  const IAmCreatable* obj;
  auto res = objFactory->getConstObj(trafoName, ObjFactoryType::AXIS_TRANSFORMATION, obj);
  if (objFactoryResultStatusFailed(res))
  {
    return false;
  }
  auto trafo = static_cast<const joint_trafo::IJointTrafo*>(obj);
  pow = trafo->getJointTrafoType();
  return true;
}

TrafoHints JobObjMCS::adjustedForOffsets(const TrafoHints& hints)
{
  TrafoHints adjustedHints = hints;
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (!hints.m_hintValid[i]) continue;
    assert(((m_dirFactor[i] == 1.0) || (m_dirFactor[i] == -1.0)) && "dirFactor must be +1 or -1");
    adjustedHints.m_values[i] = (hints.m_values[i] * m_dirFactor[i]) - m_axsOffsets[i];
  }

  return adjustedHints;
}

JobResult JobObjMCS::bwdTrafo(const job::JobListContext& context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  auto additionalData = AddDataForTrafoJobListJD::safeCast(context.m_addData);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  motion::core::cmd::KinPose acsPos;
  auto areHintsGiven = additionalData && additionalData->get().m_hints.has_value();
  auto res = areHintsGiven ? bwdTrafo(work->get(), acsPos, additionalData->get().m_hints.value()) : bwdTrafo(work->get(), acsPos);
  if (jobStatusFailed(res))
  {
    return res;
  }
  work->set(acsPos);
  return JobResult::STS_OK;
}

JobResult JobObjMCS::bwdTrafo(const motion::core::cmd::KinPose& mcsPos, motion::core::cmd::KinPose& acsPos)
{
  // We could use the bwdTrafo(const cmd::KinPose& mcsPos, cmd::KinPose& acsPos, const TrafoHints& hints) overload, passing m_bwdTrafoHints, here.
  // However, this is an optimized version that uses what we were able to precompute once.

  // m_trafo has to be set here!
  acsPos = mcsPos;
  joint_trafo::JntTrafoResult jtResult;

  if (m_bwdTrafoHintCount == 0)
  {
    jtResult = m_trafo->bwdTrafo(mcsPos, acsPos, m_localData);
  }
  else
  {
    auto& mcsPosAxes = const_cast<motion::core::cmd::KinPose&>(mcsPos).m_axes;
    for (std::uint32_t hintNumber = 0; hintNumber < m_bwdTrafoHintCount; ++hintNumber)
    {
      const auto hintIndex = m_bwdTrafoHintIndices[hintNumber];
      mcsPosAxes[hintIndex] = m_bwdTrafoHints.m_values[hintIndex];
    }

    jtResult = m_trafo->bwdTrafo(mcsPos, acsPos, m_localData, m_bwdTrafoHintMeanings);
  }

  if (joint_trafo::jntTrafoStatusFailed(jtResult))
  {
    return (jtResult == joint_trafo::JntTrafoResult::ERR_UNREACHABLE) ? JobResult::ERR_TRAFO_UNREACHABLE : JobResult::ERR_MATH;
  }

  auto& acsPosAxes = acsPos.m_axes;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    acsPosAxes[i] += m_axsOffsets[i];
    if (m_pow == joint_trafo::JntTrafoType::BASE)
    {
      acsPosAxes[i] *= m_dirFactor[i];
    }
  }

  return JobResult::STS_OK;
}

JobResult JobObjMCS::bwdTrafo(const cmd::KinPose& mcsPos, cmd::KinPose& acsPos, const TrafoHints& hints)
{
  // m_trafo has to be set here!
  acsPos = mcsPos;
  joint_trafo::JntTrafoResult jtResult;

  if (std::none_of(std::begin(hints.m_hintValid), std::end(hints.m_hintValid), [](const bool valid) { return valid; }))
  {
    jtResult = m_trafo->bwdTrafo(mcsPos, acsPos, m_localData);
  }
  else
  {
    cmd::AxisInfo hintMeanings[MAX_AXES_PER_KIN] {};
    memcpy(hintMeanings, m_axisInfo, sizeof(hintMeanings));
    TrafoHints adjustedHints = adjustedForOffsets(hints); // consider axis offset and direction for hints

    auto& mcsPosAxes = const_cast<motion::core::cmd::KinPose&>(mcsPos).m_axes;
    for (size_t hintIndex = 0; hintIndex < MAX_AXES_PER_KIN; ++hintIndex)
    {
      if (adjustedHints.m_hintValid[hintIndex])
      {
        hintMeanings[hintIndex] = cmd::AxisInfo::TRAFO_META_HINT;
        mcsPosAxes[hintIndex] = adjustedHints.m_values[hintIndex];
      }
    }

    jtResult = m_trafo->bwdTrafo(mcsPos, acsPos, m_localData, hintMeanings);
  }

  if (joint_trafo::jntTrafoStatusFailed(jtResult))
  {
    return (jtResult == joint_trafo::JntTrafoResult::ERR_UNREACHABLE) ? JobResult::ERR_TRAFO_UNREACHABLE : JobResult::ERR_MATH;
  }

  auto& acsPosAxes = acsPos.m_axes;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    acsPosAxes[i] += m_axsOffsets[i];
    if (m_pow == joint_trafo::JntTrafoType::BASE)
    {
      acsPosAxes[i] *= m_dirFactor[i];
    }
  }

  return JobResult::STS_OK;
}

JobResult JobObjMCS::fwdTrafo(const job::JobListContext &context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  auto& axes = work->getRef().m_axes;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (m_pow == joint_trafo::JntTrafoType::BASE)
    {
      axes[i] *= m_dirFactor[i];
    }
    axes[i] -= m_axsOffsets[i];
  }

  motion::core::cmd::KinPose mcsPos {work->getRef()};

  // m_trafo has to be set here!
  auto res = m_trafo->fwdTrafo(work->getRef(), mcsPos, m_localData);
  if (joint_trafo::jntTrafoStatusFailed(res))
  {
    return (res == joint_trafo::JntTrafoResult::ERR_UNREACHABLE) ? JobResult::ERR_TRAFO_UNREACHABLE : JobResult::ERR_MATH;
  }
  work->set(mcsPos);
  return JobResult::STS_OK;
}

std::string JobObjMCS::getJobString( ) const
{
  if ((m_mcsData.m_pointOfWork == joint_trafo::JntTrafoType::ORIENTATION) && (m_mcsData.m_isEternal && m_usageMode == UsageMode::USE_CARTESIAN))
  {
    return "";
  }
  auto setName = m_mcsData.m_setName;
  if (m_mcsData.m_isEternal && !setName.empty())
  {
    setName += ",fallback";
  }
  return std::string( "setMCS(" ) + setName + ")";
}

JobResult JobObjMCS::initTrafo()
{
  // this Job is only called, when there is a real MCS set active; its not called for the Cartesian fallback
  // here we should have:
  //   command start position in ACS    m_startPosACS
  //   kinematics data                  m_kinData

  auto res = generalInitTrafo();
  if (jobStatusFailed(res))
  {
    return res;
  }

  return cmdInitTrafo();
}

bool JobObjMCS::doHintsImplyJump(const TrafoHints& hints, size_t& jumpingAxisIndex, double& jumpDistance) const
{
  if (!m_geoIF)
  {
    return true;
  }
  auto geo = m_geoIF->get();

  cmd::KinPose startPosePCS;
  if (jobStatusFailed(geo->getGeoKinPoseStart(startPosePCS)))
  {
    return true;
  }
  cmd::KinPose startPoseACSUsingHints;
  if (jobStatusFailed(m_cmd->get()->toIKinCmd()->runBwdTrafoJobListWithAddData(startPosePCS, startPoseACSUsingHints, {.m_hints = hints}, cmd::CoordSys::PCS, cmd::CoordSys::ACS)))
  {
    return true;
  }

  auto kinPoseInfo = geo->getKinPoseInfo();
  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (kinPoseInfo.m_axisInfo[i] == cmd::AxisInfo::TRAFO_MEMBER)
    {
      if (std::abs(startPoseACSUsingHints.m_axes[i] - m_startPosACS->get().m_axes[i]) > motion::core::STD_EPS)
      { // Jump detected
        jumpingAxisIndex = i;
        jumpDistance = std::abs(startPoseACSUsingHints.m_axes[i] - m_startPosACS->get().m_axes[i]);
        return true;
      }
    }
  }
  return false;
}

bool JobObjMCS::hintsInfluenceEndPose(const TrafoHints& hints) const
{
  if (!m_geoIF)
  {
    return true;
  }
  auto geo = m_geoIF->get();

  cmd::KinPose endPosePCS;
  if (jobStatusFailed(geo->getGeoKinPoseEnd(endPosePCS)))
  {
    return true;
  }
  cmd::KinPose endPoseACSWithoutHints;
  if (jobStatusFailed(m_cmd->get()->toIKinCmd()->runBwdTrafoJobListWithAddData(endPosePCS, endPoseACSWithoutHints, {.m_hints = TrafoHints {}}, cmd::CoordSys::PCS, cmd::CoordSys::ACS)))
  {
    return true;
  }
  cmd::KinPose endPoseACSUsingHints;
  if (jobStatusFailed(m_cmd->get()->toIKinCmd()->runBwdTrafoJobListWithAddData(endPosePCS, endPoseACSUsingHints, {.m_hints = hints}, cmd::CoordSys::PCS, cmd::CoordSys::ACS)))
  {
    return true;
  }

  auto kinPoseInfo = geo->getKinPoseInfo();
  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (kinPoseInfo.m_axisInfo[i] == cmd::AxisInfo::TRAFO_MEMBER)
    {
      if (std::abs(endPoseACSUsingHints.m_axes[i] - endPoseACSWithoutHints.m_axes[i]) > motion::core::STD_EPS)
      { // Endposes differ, so hints are needed
        return true;
      }
    }
  }
  return false;
}

JobResult JobObjMCS::determineAxisHints()
{
  m_bwdTrafoHints = {};
  m_bwdTrafoHintCount = 0;
  if (!m_geoIF || !m_startPosACS || !m_oriMode1D)
  { // We cannot confidently set hints when we do not know the original start position
    return JobResult::STS_OK;
  }
  // If oriMode is not default either we set it and know there will not be problems or the user specified it.
  // In the latter case we need to signal to the user the specified direction causes issues.
  auto okOr = [oriMode = m_oriMode1D](JobResult res) { return oriMode->get() == cmd::OriMode::DEFAULT ? JobResult::STS_OK : res; };
  auto geo = m_geoIF->get();
  auto oriCap = geo->getKinCapInfo().m_oriCap;
  auto has1DOriCap = (oriCap == cmd::OriCap::ORI_1D_X) || (oriCap == cmd::OriCap::ORI_1D_Y) || (oriCap == cmd::OriCap::ORI_1D_Z);
  if (!has1DOriCap)
  {
    return JobResult::STS_OK;
  }

  double length;
  JobResult res = geo->getGeoIpoLength(length);
  if (jobStatusFailed(res))
  {
    return okOr(res);
  }

  cmd::KinPose idmPosePCS;
  res = geo->getGeoKinPoseFromIpoParam(0.5 * length, idmPosePCS);
  if (jobStatusFailed(res))
  {
    return okOr(res);
  }

  cmd::KinPose hintPoseACS;
  res = m_cmd->get()->toIKinCmd()->runBwdTrafoJobListWithAddData(idmPosePCS, hintPoseACS, {.m_hints = TrafoHints{}}, cmd::CoordSys::PCS, cmd::CoordSys::ACS);
  if (jobStatusFailed(res))
  {
    return okOr(res);
  }

  cmd::KinPose endPosePCS;
  res = geo->getGeoKinPoseEnd(endPosePCS);
  if (jobStatusFailed(res))
  {
    return okOr(res);
  }

  auto kinPoseInfo = geo->getKinPoseInfo();
  memcpy(m_axisInfo, kinPoseInfo.m_axisInfo, sizeof(m_axisInfo));
  memcpy(m_bwdTrafoHintMeanings, m_axisInfo, sizeof(m_bwdTrafoHintMeanings));

  TrafoHints hints;
  std::uint32_t hintCount = 0;
  for (size_t i = 0; i < MAX_AXES_PER_KIN; i++)
  {
    if (kinPoseInfo.m_axisInfo[i] == cmd::AxisInfo::TRAFO_MEMBER)
    {
      hints.m_values[i] = hintPoseACS.m_axes[i];
      hints.m_hintValid[i] = true;
      if (static_cast<int>(m_capaJobData->getRef().m_jointTrafoAxes[i]) == static_cast<int>(m_pow))
      {
        m_bwdTrafoHintMeanings[i] = cmd::AxisInfo::TRAFO_META_HINT;
        m_bwdTrafoHintIndices[hintCount++] = static_cast<std::uint32_t>(i); // will be used to identify which of the hints are relevant to the current pow
      }
    }
  }

  if (!hintsInfluenceEndPose(hints)) // we do not need the hints
  {
    return JobResult::STS_OK;
  }

  double jumpDistance;
  size_t jumpingAxisIndex;
  if (doHintsImplyJump(hints, jumpingAxisIndex, jumpDistance))
  {
    if (m_oriMode1D->get() != cmd::OriMode::DEFAULT)
    {
      std::string jumpingAxisName {"Unknown"};
      for (auto axis : m_kinCfg->get()->getKinAxsNames())
      {
        if (jumpingAxisIndex == static_cast<size_t>(*m_kinCfg->get()->getKinAxsMeaning(axis)))
        {
          jumpingAxisName = axis;
          break;
        }
      }
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_JOINT_TRAFO_ORIDIR_IMPLIES_JUMP, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__, "Jumping axis %s, jumping distance %f", jumpingAxisName.c_str(), jumpDistance);
    }

    return okOr(JobResult::ERR_TRAFO_UNREACHABLE);
  }

  m_bwdTrafoHintCount = hintCount;  // store full hints in case we need them later
  // consider axis offset and direction for hints
  m_bwdTrafoHints = adjustedForOffsets(hints);
  return JobResult::STS_OK;
}

JobResult JobObjMCS::generalInitTrafo()
{
  auto& trafoData = m_kinData->get()->getActiveJointTrafoData();

  // when the command option is not explicit programmed in this command (but permanently active), we check, if its already there and correctly initialized
  if ((job::OptMetaInfo::OPT_PERM_FIRST != m_optMetaInfo) && (job::OptMetaInfo::OPT_PERM_RECOMMAND != m_optMetaInfo))
  {
    // first check if there is already the correct joint trafo instantiated in the kin data
    auto activeTrafo = trafoData.m_jointTrafo[m_powIdx];
    if (activeTrafo && (m_mcsData.m_trafoName == activeTrafo->getID()))
    {
      // the correct joint trafo is already active --> we are finished here (just get a counted copy)
      m_trafo = trafoData.m_jointTrafo[m_powIdx];
      return JobResult::STS_OK;
    }
  }

  trafoData.m_jointTrafo[m_powIdx].reset(); // this frees the old joint transformation object (when there is no other reference left)

  // here we have to create a new instance of the joint transformation
  auto objFactory = motion::jobs::ExtDepMgr::getInstance()->getObjFactory();
  IAmCreatable* obj;
  auto res = objFactory->createObj(m_mcsData.m_trafoName.c_str(), ObjFactoryType::AXIS_TRANSFORMATION, obj);
  if (objFactoryResultStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("Invalid joint transformation name %s!", m_mcsData.m_trafoName.c_str());
    return JobResult::ERR_DATA_NOT_EXIST;
  }
  m_trafo.reset(static_cast<joint_trafo::IJointTrafo*>(obj));

  auto initRes = m_trafo->init(*m_mcsData.m_parameters);
  if (joint_trafo::jntTrafoStatusFailed(initRes))
  {
    // this should not happen normally, because the parameters are already validated
    MOTION_CORE_TRACE_ERROR("Initialisation of joint trafo failed! Error 0x0%x", initRes);
    return JobResult::ERR_INVALID_PARAMETER;
  }

  trafoData.m_jointTrafo[m_powIdx] = m_trafo;                // put a copy into the kinData (and increasing the reference count)

  return JobResult::STS_OK;
}

JobResult JobObjMCS::cmdInitTrafo()
{
  double startPosACS[MAX_AXES_PER_KIN] {};

  // do some init steps just at first time (at POW==BASE)
  if (m_pow == joint_trafo::JntTrafoType::BASE)
  {
    // copy ACS kinPoseCap to MCS and WCS kinPoseCap as base. Later some axis will be marked as TrafoMember
    if (m_kinPoseCapACS)
    {
      std::memcpy(m_kinPoseCapMCSPtr->getRef().m_axsCap, m_kinPoseCapACS->get().m_axsCap, sizeof(cmd::AxisInfo) * MAX_AXES_PER_KIN);
    }
  }

  //check if the ACS position is already set in job data container
  if (!m_jobContainer.get().m_isAcsPosSet)
  {
    if (m_startPosACS)
    {
      //ACS position not set, copy the start ACS position into the job data container
      std::memcpy(m_jobContainer.getRef().m_acsPos, m_startPosACS->get().m_axes, sizeof(startPosACS));
    }
    else if (m_endPosACS)
    {
      //there is no ACS start position set (its a non-motion command); so copy the end ACS position (this is set in the kinCmd prepare)
      std::memcpy(m_jobContainer.getRef().m_acsPos, m_endPosACS->get().m_axes, sizeof(startPosACS));
    }
    else if (m_kinData)
    {
      std::memcpy(m_jobContainer.getRef().m_acsPos, m_kinData->get()->getIpoPos(), sizeof(startPosACS));
    }
    else
    {
      // neither ACS start nor end position is published -> get it from the kinData
      MOTION_CORE_TRACE_ERROR("neither ACS start nor end position is published -> error");
      return JobResult::ERR_DATA_NOT_EXIST;
    }
    m_jobContainer.getRef().m_isAcsPosSet = true;
  }

  std::memcpy(startPosACS, m_jobContainer.get().m_acsPos, sizeof(startPosACS));

  if (m_cmdKinPose)
  {
    // insert the found trafo hints into the axes array
    for (std::uint32_t idx = 0; idx < m_cmdKinPose->get().m_size; idx++)
    {
      auto axsIndex = cmd::hintMeaningToAxIdx(m_cmdKinPose->get().m_data[idx].m_extMeaning.m_meaning);
      if (axsIndex < MAX_AXES_PER_KIN)
      {
        startPosACS[axsIndex] = m_cmdKinPose->get().m_data[idx].m_value;
      }
    }
  }

  // get posType and oriType to use it later in calls of fwdTrafo()
  auto allCapabilities = m_trafo->getCapabilities();


  struct CapaElements
  {
    joint_trafo::Capability m_toRead;
    const char* m_errTxt {};
    std::pair<cmd::PosCap*, cmd::OriCap*> m_dest;
  };
  auto& destStruct = m_capaJobData->getRef().m_capAll[m_powIdx];
  const std::vector<CapaElements> CAPA_ELEMENTS {
    {joint_trafo::Capability::POS_FWD_TYPE_RESULT_POSTYPE, "PosCap (FWD)", {&destStruct.m_posCapIn, nullptr}},
    {joint_trafo::Capability::POS_BWD_TYPE_RESULT_POSTYPE, "PosCap (BWD)", {&destStruct.m_posCapOut, nullptr}},
    {joint_trafo::Capability::ORI_FWD_TYPE_RESULT_ORITYPE, "OriCap (FWD)", {nullptr, &destStruct.m_oriCapIn}},
    {joint_trafo::Capability::ORI_BWD_TYPE_RESULT_ORITYPE, "OriCap (BWD)", {nullptr, &destStruct.m_oriCapOut}}};

  for (const auto& elm : CAPA_ELEMENTS)
  {
    auto result = elm.m_dest.first ? joint_trafo::CapabilityHelper::getCapability(allCapabilities, elm.m_toRead, *elm.m_dest.first) :
      joint_trafo::CapabilityHelper::getCapability(allCapabilities, elm.m_toRead, *elm.m_dest.second);
    if (joint_trafo::jntTrafoStatusFailed(result))
    {
      MOTION_CORE_TRACE_ERROR("Can't get capability %s of joint transformation %s! Error code: 0x%x", elm.m_errTxt, m_trafo->getID(), result);
      return JobResult::ERR_INVALID_PARAMETER;
    }
  }
  // determine/update kin MCS capabilities (only one joint trafo instance is allowed to set the posCap and oriCap)
  if (destStruct.m_posCapIn != cmd::PosCap::NO_POS)
  {
    if (m_kinPoseCapMCSPtr->get().m_posCap != cmd::PosCap::NO_POS)
    {
      MOTION_CORE_TRACE_ERROR("PosCap is to be set again, but could only be set by one joint trafo instance. Previous PosCap: %u ; Current PosCap: %u ; Current POW: %u",
                              m_kinPoseCapMCSPtr->get().m_posCap, destStruct.m_posCapIn, m_powIdx);
      // todo: DETAILED_DIAG_MCS_ORI_TRAFO_INVALID or better new diag code with base and ori not fit?
      m_dia->clear();
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_MCS_ORI_TRAFO_INVALID, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_INVALID_PARAMETER;
    }
    m_kinPoseCapMCSPtr->getRef().m_posCap = destStruct.m_posCapIn;
  }
  if (destStruct.m_oriCapIn != cmd::OriCap::NO_ORI)
  {
    if (m_kinPoseCapMCSPtr->get().m_oriCap != cmd::OriCap::NO_ORI)
    { /* Error: oriCap could only be set by one joint trafo instance */
      MOTION_CORE_TRACE_ERROR("OriCap is to be set again, but could only be set by one joint trafo instance. Previous OriCap: %u ; Current OriCap: %u ; Current POW: %u",
                              m_kinPoseCapMCSPtr->get().m_oriCap, destStruct.m_oriCapIn, m_powIdx);
      // todo: DETAILED_DIAG_MCS_ORI_TRAFO_INVALID or better new diag code with base and ori not fit?
      m_dia->clear();
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_MCS_ORI_TRAFO_INVALID, m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_INVALID_PARAMETER;
    }
    m_kinPoseCapMCSPtr->getRef().m_oriCap = destStruct.m_oriCapIn;
  }

  auto axisCheckRes = checkAxisTypes();
  if (jobStatusFailed(axisCheckRes))
  {
    return axisCheckRes;
  }

  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (m_pow == joint_trafo::JntTrafoType::BASE)
    {
      startPosACS[i] *= m_dirFactor[i];
    }
    startPosACS[i] -= m_axsOffsets[i];
  }

  auto res = m_trafo->cmdInit(startPosACS, {}, m_localData);
  if (joint_trafo::jntTrafoStatusFailed(res))
  {
    if (res == joint_trafo::JntTrafoResult::ERR_UNREACHABLE)
    {
      m_dia->clear();
      m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST, DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED,
                        m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__);
      return JobResult::ERR_TRAFO_UNREACHABLE;
    }

    // this should not happen normally
    m_dia->clear();
    m_dia->setNewDiag(MAIN_DIAG_MOTION_CORE_F2_CMDKIN_FWD_TRAFO_JOBLIST, DETAILED_DIAG_GENERAL_ERROR,
                      m_cmd->get()->getFrame()->getSourceInfo(), __FILE__, __FUNCTION__, __LINE__,
                      "Command initialisation of joint trafo failed! Error 0x0%x", res);
    return JobResult::ERR_NOK;
  }

  if (m_pow == joint_trafo::JntTrafoType::BASE)
  {
    motion::core::cmd::PoseT pose {};
    double pos[MAX_POS_CRDS];
    double ori[MAX_POS_CRDS];
    m_iObjPtr->get()->toIObjKin()->getKinCfg()->getMcsInterface()->getWCSOffsets(m_mcsData.m_setName, pos, ori);

    pose.m_pos = {pos[0], pos[1], pos[2]};

    motion::core::orientation::EulerAngles eulerAngles;
    motion::core::orientation::Orientation orientation;
    eulerAngles.initFromEulerAngles(motion::core::orientation::EulerConvention::ZYZ_intrinsic, ori[0], ori[1], ori[2]);
    orientation = eulerAngles.toOrientation();
    pose.m_ori = orientation.getQuaternion();

    m_wcsCoordSys->initWCS(pose.m_pos, pose.m_ori);
  }

  // The following steps must be repeated for each POW because we receive more data with each one, but we do not know which one is the last.
  // -----------------------------------

  // determine/update kin WCS capabilities; do it again at each POW initialization, because the MCS capabilities might be changed
  m_wcsCoordSys->determineWCSCapability(m_kinPoseCapMCSPtr->get(), m_kinPoseCapWCSPtr->getRef());
  // check, if the WCS capability fits to MCS capability and forbid WCS commanding, when not
  if (!m_wcsCoordSys->checkWCSCapability(m_kinPoseCapMCSPtr->get(), m_kinPoseCapWCSPtr->get()))
  {
    m_forbidWCSCmdPtr->set(true);
  }

  return JobResult::STS_OK;
}

JobResult JobObjMCS::checkAxisTypes()
{
  assert(m_iObjPtr);
  assert(m_iObjPtr->get());
  IObjMaster* objMaster = m_iObjPtr->get()->getMaster();
  assert(objMaster);
  memset(m_axsOffsets.data(), 0, m_axsOffsets.size() * sizeof(double));

  // AxsDir comes from the config of the axes in the kinematics and not from the config of the jointTrafo,
  // therefore it is considered only once in the BASE-jointTrafo, which is always active.
  if (m_pow == joint_trafo::JntTrafoType::BASE)
  {
    for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i) { m_dirFactor[i] = (objMaster->getSlaveDir2(i) == KinAxsDir::NEGATIVE) ? -1 : +1; }
  }
  else
  {
    for (auto& dir : m_dirFactor) { dir = 1.0; }
  }

  const auto& reqAxes = m_trafo->getParameterDescription().m_reqAxes;
  for (auto axis : reqAxes)
  {
    std::uint32_t axsIndex;
    auto res = joint_trafo::parameter_helper::findAxisIndex(*m_mcsData.m_parameters, axis.m_description.m_name, axsIndex);
    if (joint_trafo::jntTrafoStatusFailed(res))
    {
      // the required axis is not assigned in the parameters of the MCS set; this can be okay, when the axis is not mandatory
      if (!axis.m_mandatory)
      {
        continue;   // continue with the next require axis
      }
      MOTION_CORE_TRACE_ERROR("Can't get axis index of axis %s of joint transformation %s! Error code: 0x%x", axis.m_description.m_name.c_str(), m_trafo->getID(), res);
      return JobResult::ERR_INVALID_PARAMETER;
    }
    if (axsIndex >= MAX_AXES_PER_KIN)
    {
      MOTION_CORE_TRACE_ERROR("Axis index of axis %s of joint transformation %s is set to %u (and therefore exceeding limit of %u)! Error code: 0x%x",
                              axis.m_description.m_name.c_str(), m_trafo->getID(), axsIndex, MAX_AXES_PER_KIN, res);
      return JobResult::ERR_INVALID_PARAMETER;
    }

    // now, the axis with index axsIndex must be assigned to the kinematics and have the expected type
    if (!objMaster->isSlaveAssigned(axsIndex) && !objMaster->isFallbackSlaveAssigned(axsIndex))
    {
      // we expect an axis here, but none is assigned.
      // this seems to be an error in the application and we can't continue here
      m_dia->clear();
      // todo: create fitting diagnosis code "Required axis for joint transformation is not assigned to kinematics"
      m_dia->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_MCS_AXIS_NOT_ASSIGNED, __FILE__, __FUNCTION__, __LINE__);
      m_dia->setDescriptionFmt("Joint transformation: %s; Joint axis: %s (index %u)", m_trafo->getID(), axis.m_description.m_name.c_str(), axsIndex);
      return JobResult::ERR_INVALID_PARAMETER;
    }

    // the axis is assigned, now we have to check for the expected axis type
    auto assignedAxisType = objMaster->getSlaveAxsType(axsIndex);
    auto requiredAxisType = axis.m_type;
    bool typeCheckResult {false};
    const char* reqAxisType = "Unknown";
    joint_trafo::AxisJntTrafoAssign jntTrafoAssign = joint_trafo::AxisJntTrafoAssign::NOT_ASSIGNED;
    switch (m_pow)
    {
      case joint_trafo::JntTrafoType::BASE:
        jntTrafoAssign = joint_trafo::AxisJntTrafoAssign::BASE;
        break;
      case joint_trafo::JntTrafoType::ORIENTATION:
        jntTrafoAssign = joint_trafo::AxisJntTrafoAssign::ORIENTATION;
        break;
      case joint_trafo::JntTrafoType::ADDITIONAL:
        jntTrafoAssign = joint_trafo::AxisJntTrafoAssign::ADDITIONAL;
        break;
    }

    switch (requiredAxisType)
    {
      case joint_trafo::RequiredAxisType::ANY:
        // don't care for the axis type --> okay
        typeCheckResult = true;
        break;

      case joint_trafo::RequiredAxisType::LINEAR:
        // we require a linear axis
        typeCheckResult = assignedAxisType == cfg::AxsType::LINEAR;
        reqAxisType = "LINEAR";
        break;

      case joint_trafo::RequiredAxisType::ROTATIONAL:
        // we require a rotational axis
        typeCheckResult = assignedAxisType == cfg::AxsType::ROTATIONAL;
        reqAxisType = "ROTATIONAL";
        break;
    }

    if (!typeCheckResult)
    {
      m_dia->clear();
      // todo: create fitting diagnosis code "Required axis for joint transformation is not assigned to kinematics"
      m_dia->setDiagCode(MAIN_DIAG_MOTION_CORE_F2_CMDOPT_MCS, DETAILED_DIAG_MCS_WRONG_AXIS_TYPE, __FILE__, __FUNCTION__, __LINE__);
      m_dia->setDescriptionFmt("Joint transformation: %s; Joint axis: %s (index %u); Require axis type %s; Found axis type: %s",
                                   m_trafo->getID(), axis.m_description.m_name.c_str(), axsIndex, reqAxisType, cfg::axsTypeToString(assignedAxisType));
      return JobResult::ERR_NOK;
    }

    // build up an array with the zero point offsets
    auto slaveAxisName = objMaster->getSlaveName(axsIndex);
    if (slaveAxisName)
    {
      auto ofsFound = m_mcsData.m_axsOffset.find(slaveAxisName);
      if (ofsFound != m_mcsData.m_axsOffset.end())
      {
        m_axsOffsets[axsIndex] = ofsFound->second;
      }
    }
    m_capaJobData->getRef().m_jointTrafoAxes[axsIndex] = jntTrafoAssign;
    // set axis at MCS and WCS Capability as TRAFO_MEMBER
    m_kinPoseCapMCSPtr->getRef().m_axsCap[axsIndex] = cmd::AxisInfo::TRAFO_MEMBER;
    m_kinPoseCapWCSPtr->getRef().m_axsCap[axsIndex] = cmd::AxisInfo::TRAFO_MEMBER;
  }
  return JobResult::STS_OK;
}

JobResult JobObjMCS::setCmdOptMetaInfo(const OptMetaInfo optMetaInfo)
{
  m_optMetaInfo = optMetaInfo;
  return JobResult::STS_OK;
}

OptMetaInfo JobObjMCS::getCmdOptMetaInfo() const
{
  return m_optMetaInfo;
}

std::int32_t JobObjMCS::getPointOfWorkIndex() const
{
  return m_powIdx;
}

motion::core::joint_trafo::JntTrafoResult JobObjMCS::getAdditionalJointPoses(const ::motion::core::cmd::KinPose& kinPoseIn, std::unique_ptr<::motion::core::cmd::PoseT[]>& jointsPoses)
{
  if (!m_trafo)
  {
    MOTION_CORE_TRACE_ERROR("Trafo is not defined!");
    // todo: implement some function for the cartesian fallback
    return motion::core::joint_trafo::JntTrafoResult::ERR_NOK;
  }
  std::uint64_t parallelJointChainCount = std::get<std::uint64_t>(m_trafo->getCapabilities().at(motion::core::joint_trafo::Capability::PARALLEL_JOINT_CHAIN_COUNT_UINT64));
  std::uint64_t jointSerialCount = std::get<std::uint64_t>(m_trafo->getCapabilities().at(motion::core::joint_trafo::Capability::JOINT_SERIAL_COUNT_UINT64));

  auto kinPose = kinPoseIn;
  auto& axes = kinPose.m_axes;
  for (std::uint32_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    axes[i] *= m_dirFactor[i];
    axes[i] -= m_axsOffsets[i];
  }

  //create array to store the joins
  jointsPoses = std::make_unique<::motion::core::cmd::PoseT[]>(parallelJointChainCount * jointSerialCount);
  auto res = m_trafo->getJointsFwd(kinPose, jointsPoses.get(), parallelJointChainCount, jointSerialCount);
  if (joint_trafo::jntTrafoStatusFailed(res))
  {
    if (!m_gotJointsPositionErr) //prevent multiple errors
    {
      m_gotJointsPositionErr = true;
      MOTION_CORE_TRACE_ERROR("trafo->getJointsFwd failed! ! Error code: 0x%x", res);
    }
    return res;
  }
  m_gotJointsPositionErr = false;
  return motion::core::joint_trafo::JntTrafoResult::STS_OK;
}

JobResult JobObjMCS::getAllJointTrafoCapabilities(::motion::core::joint_trafo::AllCapabilities& allCapa) const
{
  if (!m_trafo)
  {
    return JobResult::ERR_DATA_NOT_EXIST;
  }
  allCapa = m_trafo->getCapabilities();
  return JobResult::STS_OK;
}

JobResult JobObjMCS::calcOriFromAxValues(const job::JobListContext& context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  if (isAxisOri())
  {
    // calculate orientation in case of axisOri trafo
    motion::core::cmd::KinPose poseWithOri;
    auto res = calcOriFromAxValues(work->get(), poseWithOri);
    if (jobStatusFailed(res))
    {
      return res;
    }
    work->set(poseWithOri);
  }

  return JobResult::STS_OK;
}

JobResult JobObjMCS::calcOriFromAxValues(const motion::core::cmd::KinPose& poseWithoutOri, motion::core::cmd::KinPose& poseWithOri)
{
  poseWithOri = poseWithoutOri;
  motion::core::cmd::KinPose oriPose;

  if (isAxisOri())
  {
    // calculate orientation in case of axisOri trafo
    joint_trafo::JntTrafoResult jtResult;

    jtResult = m_trafo->fwdTrafo(poseWithoutOri, oriPose, m_localData);
    if (joint_trafo::jntTrafoStatusFailed(jtResult))
    {
      return (jtResult == joint_trafo::JntTrafoResult::ERR_UNREACHABLE) ? JobResult::ERR_TRAFO_UNREACHABLE : JobResult::ERR_MATH;
    }
    poseWithOri.m_pose.m_ori = oriPose.m_pose.m_ori;
  }
  return JobResult::STS_OK;
}

JobResult JobObjMCS::removeOriFromPose(const job::JobListContext& context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  if (!work)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }

  if (isAxisOri())
  {
    // set orientation to {0, 0, 0, 1}
    cmd::OrientationT ori {1, 0, 0, 0};
    work->getRef().m_pose.m_ori = ori;
  }
  return JobResult::STS_OK;
}

JobResult motion::core::job::JobObjMCS::bwdTrafoWCS(const JobListContext& context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  auto additionalData = AddDataForTrafoJobListJD::safeCast(context.m_addData);
  if (!work || !additionalData)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }
  motion::core::cmd::KinPose mcsPos {work->getRef()};

  // check if the active or full capabilities should be used for transformation
  cmd::KinCapabilitiesT cap = determineCapForTrafo(additionalData->get().m_options, m_capabilities->get());

  auto res = m_wcsCoordSys->bwdTrafoWCS(work->getRef(), mcsPos, cap);

  if (motion::core::job::jobStatusFailed(res))
  {
    return res;
  }
  work->set(mcsPos);
  return motion::core::job::JobResult::STS_OK;
}

JobResult motion::core::job::JobObjMCS::fwdTrafoWCS(const JobListContext& context)
{
  auto work = KinematicsPos::safeCast(context.m_work);
  auto additionalData = AddDataForTrafoJobListJD::safeCast(context.m_addData);
  if (!work || !additionalData)
  {
    // in fact an critical error, because this is an unexpected type
    return JobResult::ERR_INVALID_PARAMETER;
  }
  motion::core::cmd::KinPose wcsPos {work->getRef()};

  // check if the active or full capabilities should be used for transformation
  cmd::KinCapabilitiesT cap = determineCapForTrafo(additionalData->get().m_options, m_capabilities->get());

  auto res = m_wcsCoordSys->fwdTrafoWCS(work->getRef(), wcsPos, cap);

  if (motion::core::job::jobStatusFailed(res))
  {
    return res;
  }
  work->set(wcsPos);
  return JobResult::STS_OK;
}

bool JobObjMCS::isAxisOri()
{
  auto oriCap = m_capaJobData->getRef().m_capAll[static_cast<int>(joint_trafo::JntTrafoType::ORIENTATION)].m_oriCapIn;
  if ((oriCap == cmd::OriCap::ORI_2A) ||
      (oriCap == cmd::OriCap::ORI_1A_X) ||
      (oriCap == cmd::OriCap::ORI_1A_Y) ||
      (oriCap == cmd::OriCap::ORI_1A_Z))
  {
    return true;
  }
  return false;
}
