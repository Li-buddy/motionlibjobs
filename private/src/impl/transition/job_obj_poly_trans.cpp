/// @file job_obj_poly_trans.cpp
///
/// This source file is part of the motion library and implements the job object for the polynomial transition option 
/// to insert a polynomial between two commands
///
/// @SPDX-FileCopyrightText: @copyright  (c) 2021-25 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <format>

#include "job_obj_poly_trans.h"
#include "motion/core/extension/i_obj.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/kin_cmd_data_defs.h"
#include "motion/base/defines/math_defs.h" // RAD_TO_DEG
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_cmd.h"
#include "motion/jobs/interface/i_look_ahead.h"
#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_insert_cmd_helper.h"
#include "motion/math/common/math_basic.h"
#include "motion/common/debug_trace.h"
#include "motion/jobs/interface/i_geo_poly5_pos.h"
#include "motion/jobs/interface/i_geo_bspline_polytrans_ori.h"
#include "motion/jobs/interface/i_geo_poly5_add_axes.h"
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/core/extension/i_obj_kin.h"
#include "motion/core/extension/i_kin_data.h"



// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::transition;
using namespace motion::core;


// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------
constexpr std::uint32_t POS_X = 0;
constexpr std::uint32_t POS_Y = 1;
constexpr std::uint32_t POS_Z = 2;
constexpr std::uint32_t POS_ADD = 6;

inline job::IGeoPoly5Pos* toGeoSplinePosIF(job::IGeometryReadWrite* pathGeometry)
{  return static_cast<job::IGeoPoly5Pos*>(pathGeometry->getGeoPosItf()); }

inline job::IGeoBSplinePolytransOri* toGeoSplineOriIF(job::IGeometryReadWrite* pathGeometry)
{  return static_cast<job::IGeoBSplinePolytransOri*>(pathGeometry->getGeoOriItf()); }

inline job::IGeoPoly5AddAxes* toGeoSplineAddAxesIF(job::IGeometryReadWrite* pathGeometry)
{  return static_cast<job::IGeoPoly5AddAxes*>(pathGeometry->getGeoAddAxesItf());}


// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobObjPolyTrans::~JobObjPolyTrans() noexcept
{
}

IAmCreatable * JobObjPolyTrans::createNew( ) const
{
  return new JobObjPolyTrans();
}

IAmCreatable::IDType JobObjPolyTrans::getID( ) const
{
  return JOB_OBJECT_POLY_TRANS_ID;
}

job::JobResult JobObjPolyTrans::addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType)
{
  if (!jobList)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  switch (jobListType)
  {
    case job::JobListTypes::JOB_JOBLISTTYPE_PREPARATION:
      jobList->addJob([self = this] () { return self->calcAndInsertPolyAtCorner(); }, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", job::SectionNameList::g_prepPolyTrans.getID());
      return job::JobResult::STS_OK;

    case job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY:
    case job::JobListTypes::JOB_JOBLISTTYPE_GEOMETRY_REENTRANT:
    case job::JobListTypes::JOB_JOBLISTTYPE_EXECUTION:
    case job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO:
    case job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO:
    case job::JobListTypes::JOB_JOBLISTTYPE_BWDTRAFO2:
    case job::JobListTypes::JOB_JOBLISTTYPE_FWDTRAFO2:
    case job::JobListTypes::JOB_JOBLISTTYPE_INSERT_CMD_INIT:
    case job::JobListTypes::JOB_JOBLISTTYPE_PREEXECUTION:
      return job::JobResult::ERR_JOBLIST_IS_EMPTY;

    default:
      return job::JobResult::ERR_JOB_NOT_FOUND;
  }
}

job::JobResult JobObjPolyTrans::registerOutputs(job::IJobDataHandler* handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  auto res = ITransitionPathAdaptFctPtr::registerPublish(handler, &job::SectionNameList::g_cmdData, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", &m_iTransitionPathAdaptFctPtr);
  if (job::jobStatusFailed(res))
  {
    return res;
  }

  return NoPolyTransToPrevCmd::registerPublishMutable(handler, &job::SectionNameList::g_cmdData, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_noPolyTransToPrevCmd);
}

job::JobResult JobObjPolyTrans::registerInputs(job::IJobDataHandler* handler)
{
  if (!handler)
  {
    return job::JobResult::ERR_INVALID_POINTER;
  }

  std::vector<job::JobResult> result;
  result.push_back(ICmdPtr::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_iCmd));
  result.push_back(IObjPtr::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_iObjPtr));
  result.push_back(ObjKinCfg::registerRead(handler, &job::SectionNameList::g_objData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_kinCfg));


  // save the current KinCmdMoveData and pass it to the insert command
  result.push_back(cmd::CmdKinPosition::registerRead(handler, &job::SectionNameList::g_setCmdEndPosACS, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_cmdKinPosition));
  result.push_back(cmd::DynamicLimits::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_cmdDynamicLimits));
  result.push_back(KinCmdTargetCOS::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_cmdKinTargetCOS));
  result.push_back(IJobObjFeedGroupPtr::registerRead(handler, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "JobObjPolyTrans::calcAndInsertPolyAtCorner()", m_iFeedGroupPtr));

  // optional, with belt sync
  result.push_back(motion::core::BeltSyncControlFlagsJD::registerReadMutable(handler, &job::SectionNameList::g_prepPolyTrans, job::SectionMatchMode::MATCH_SECTION_BEFORE, "JobObjMoveJump::prepareMoveJump()", m_beltSyncFlag));
  if (job::JobResult::ERR_DATA_NEVER_WRITTEN == result.back())
  {
    result.pop_back();
  }

  auto badRes = std::find_if(result.begin(), result.end(), [] (job::JobResult res) { return jobStatusFailed(res); });

  if (badRes != result.end())
  {
    return *badRes;
  }
  return job::JobResult::STS_OK;
}

job::JobResult JobObjPolyTrans::setJobData(const IContainer* optValues)
{
  auto param = cmd::OptPolyTrans::safeCast(optValues);
  if (!param)
  {
    return job::JobResult::ERR_INVALID_PARAMETER;
  }

  m_polyTransData = *param;
  return job::JobResult::STS_OK;
}

const IContainer* JobObjPolyTrans::getJobData() const
{
  return &m_polyTransData;
}

std::string JobObjPolyTrans::getJobString() const
{
  if (m_polyTransData.get().m_mode == cmd::PolyTransMode::MODE_L1L2)
  {
    return std::format("polyTrans(D1={:g},D2={:g})", m_polyTransData.get().m_l1, m_polyTransData.get().m_l2);
  }
  return std::format("polyTrans(EPS={:g})", m_polyTransData.get().m_eps);
}



job::JobResult JobObjPolyTrans::calcOrigLengthPreAndPostCorner(const cmd::ICmd* nextCmd, double& ipoLengthEffPreCorner, double& ipoLengthEffPostCorner)
{
  // *************************************************************
  // get pre and post corner length of geo iface from ipo length
  // *************************************************************
  double ipoLengthPreCorner {};
  job::JobResult jobRes = m_iPathGeoPreCorner->getGeoIpoLength(ipoLengthPreCorner);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }
  double ipoLengthPostCorner {};
  jobRes = m_iPathGeoPostCorner->getGeoIpoLength(ipoLengthPostCorner);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }


  // *********************************************
  //             handle pre corner
  // *********************************************
  if (getOrigCmdLength() < 0)
  {
    // Orig path length of pre corner was not set yet, do it
    setOrigCmdLength(ipoLengthPreCorner);
  }
  ipoLengthEffPreCorner = getOrigCmdLength();


  // *********************************************
  //             handle post corner
  // *********************************************
  if (nextCmd)
  {
    job::IJobObject* nxtJobObjPtr = nullptr;
    nxtJobObjPtr = nextCmd->getJobObject(JOB_OBJECT_POLY_TRANS_ID);
    if (nxtJobObjPtr)
    {
      auto nextPolyTrans = static_cast<JobObjPolyTrans*>(nxtJobObjPtr);
      // if this job object is the first one in a sequence then do not call this job object in the next command, since we do not want to blend between them
      // motion decision 62: https://inside-docupedia.bosch.com/confluence/x/ERuSdw
      const job::OptMetaInfo nextPolyMetaInfo = nextPolyTrans->getCmdOptMetaInfo();
      if ((job::OptMetaInfo::OPT_ONCE_FIRST != nextPolyMetaInfo) && (job::OptMetaInfo::OPT_PERM_FIRST != nextPolyMetaInfo) && (job::OptMetaInfo::OPT_ONCE_AND_PERM_FIRST != nextPolyMetaInfo))
      {
        nextPolyTrans->setOrigCmdLength(ipoLengthPostCorner);
        m_jobObjFoundInNextCmd = true;
      }
      
    }
  }
  ipoLengthEffPostCorner = ipoLengthPostCorner;

  return job::JobResult::STS_OK;
}


void JobObjPolyTrans::setEffL1L2(double ipoLengthEffPreCorner, double ipoLengthEffPostCorner)
{
  cmd::OptionPolyTransT polyTransData = m_polyTransData.get();

  // when we have Eps given, we set the lengths L1/L2 initially to the half of the motion lengths (minus some very short way to prevent the command from becoming 0)
  // when L1/L2 is given, we limit them to the half of the motion lengths
  m_effL1 = (polyTransData.m_mode == cmd::PolyTransMode::MODE_EPS) ? 0.5 * ipoLengthEffPreCorner - KEEP_WAY_OF_ORIGINAL_CMD : std::min(0.5 * ipoLengthEffPreCorner - KEEP_WAY_OF_ORIGINAL_CMD,  polyTransData.m_l1);
  m_effL2 = (polyTransData.m_mode == cmd::PolyTransMode::MODE_EPS) ? 0.5 * ipoLengthEffPostCorner - KEEP_WAY_OF_ORIGINAL_CMD : std::min(0.5 * ipoLengthEffPostCorner - KEEP_WAY_OF_ORIGINAL_CMD, polyTransData.m_l2);
}

job::JobResult JobObjPolyTrans::calcAndInsertPolyAtCorner()
{
  // Check if the parameters are correct
  cmd::OptionPolyTransT polyTransData = m_polyTransData.get();
  if (polyTransData.m_mode == cmd::PolyTransMode::MODE_L1L2 && (polyTransData.m_l1 <= 0.0 || polyTransData.m_l2 <= 0.0))
  {
    // no polynomial transition possible
    MOTION_CORE_TRACE_ERROR("Faulty polynomial transition parameter! Mode_L1L2, l1:%f, l2:%f", polyTransData.m_l1, polyTransData.m_l2);
    return job::JobResult::STS_OK;
  }
  if ((polyTransData.m_mode == cmd::PolyTransMode::MODE_EPS) && (polyTransData.m_eps <= 0.0))
  {
    // no polynomial transition possible
    MOTION_CORE_TRACE_ERROR("Faulty polynomial transition parameter! Mode_EPS, eps:%f", polyTransData.m_eps);
    return job::JobResult::STS_OK;
  }

  // get lookAhead
  job::ILookAhead* lookAhead =  m_iObjPtr->get()->getLookAhead();
  // reinit, because the look ahead is located in the motion object and may be used by other commands
  lookAhead->init(m_iCmd->get());

  // require the next command
  job::IJobDataHandler* jdhNext;
  auto res = lookAhead->requireAndGetNextData(jdhNext);
  if (job::jobStatusIsLookAheadFailed(res))
  {
    // the own command is the last command in buffer  OR
    // we can't get more commands, because of a WAIT_PREPARE command
    return job::JobResult::STS_OK;
  }
  if (job::jobStatusIsReturnAfterSucessfulLookAhead(res))
  {
    // we require more look ahead
    return res;
  }
  if (job::jobStatusFailed(res))
  {
    // some other error code
    MOTION_CORE_TRACE_ERROR("Error 0x%x from LookAhead", static_cast<std::uint32_t>(res));
    return res;
  }

  // get the post-corner command from the look-ahead call above
  m_iCmdNext = lookAhead->getNewestCmd();

  // get the path geometry 
  const IGeometryReadWritePtr* pathGeoPtr = nullptr;
  const IGeometryReadWritePtr* pathGeoPtrNext = nullptr;
  (void)IGeometryReadWritePtr::readWhenAvailable(m_iCmd->get()->getJobDataHandler(), &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, pathGeoPtr);
  (void)IGeometryReadWritePtr::readWhenAvailable(jdhNext, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, pathGeoPtrNext);

  const ::motion::core::IJobObjFeedGroupPtr* iFeedGroupPtrNext {};
  (void)IJobObjFeedGroupPtr::readWhenAvailable(jdhNext, &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, iFeedGroupPtrNext);
  

  // no next command exist or no command with polyTrans 
  if (!m_iCmdNext || !m_iCmdNext->getJobObject(JOB_OBJECT_POLY_TRANS_ID))
  {
    return job::JobResult::STS_OK;
  }

  if (!pathGeoPtr || !pathGeoPtrNext || !iFeedGroupPtrNext)
  {
    // this has to be an error
    MOTION_CORE_TRACE_ERROR("path geometry interface or FeedGroup is not set correct");
    return job::JobResult::ERR_DATA_NOT_EXIST;
  }

  // set the path geometry interfaces
  m_iPathGeoPreCorner = pathGeoPtr->get();
  m_iPathGeoPostCorner = pathGeoPtrNext->get();

  // save orig path length and determine effective pre and post corner lengths
  double ipoLengthEffPreCorner {};
  double ipoLengthEffPostCorner {};
  job::JobResult jobRes = calcOrigLengthPreAndPostCorner(m_iCmdNext, ipoLengthEffPreCorner, ipoLengthEffPostCorner);
  if (job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  jobRes = m_iPathGeoPreCorner->getGeoKinPoseEnd(m_origCornerPoint);
  if (job::jobStatusFailed(jobRes))
  {
    MOTION_CORE_TRACE_ERROR("EndPos could not be determined! Result: 0x%x", jobRes);
    return jobRes;
  }

  // set effective lengths for limited l1 and l2
  setEffL1L2(ipoLengthEffPreCorner, ipoLengthEffPostCorner);

  // check if polynomial transition is possible for the two commands
  bool cmdInsertionNeeded {};
  res = checkTransition(m_iCmdNext, iFeedGroupPtrNext, cmdInsertionNeeded);

  if (job::jobStatusFailed(res))
  {
    return res;
  }

  if (cmdInsertionNeeded)
  {
    // now generate transition command, parametrize it and short the pre and post corner commands
    res = insertCommand();
    if (job::jobStatusFailed(res))
    {
      return res; // trace is set within insertCommand()
    }
    return job::JobResult::STS_INSERT_CMD; // we modify the cmd buffer and have to delete the prepare list
  }

  return job::JobResult::STS_OK;
}


bool JobObjPolyTrans::checkGeoPosPathType(job::GeoPosPathType posPathType)
{
  return (posPathType == job::GeoPosPathType::LINEAR) || (posPathType == job::GeoPosPathType::CIRCULAR);
}

bool JobObjPolyTrans::checkGeoOriPathType(job::GeoOriPathType oriPathType)
{
  return (oriPathType == job::GeoOriPathType::LINEAR) || (oriPathType == job::GeoOriPathType::SLERP) || (!m_geoOriIFAvailable); // if the GeoOriIF is not available, the check is okay
}

bool JobObjPolyTrans::checkGeoAddAxesPathType(job::GeoAddAxesPathType addAxesPathType)
{
  return (addAxesPathType == job::GeoAddAxesPathType::LINEAR);
}


job::JobResult JobObjPolyTrans::checkGeoTypeAndIpoLength()
{

  std::vector<job::JobResult> result; // result collector

  // get ipo lengths of pre and post corner cmd
  double ipoLengthPreCorner {};
  result.push_back(m_iPathGeoPreCorner->getGeoIpoLength(ipoLengthPreCorner));

  double ipoLengthPostCorner {};
  result.push_back(m_iPathGeoPostCorner->getGeoIpoLength(ipoLengthPostCorner));

  // check if there was an error 
  auto badRes = std::find_if(result.begin(), result.end(), [] (job::JobResult res) {return jobStatusFailed(res);});
  if (badRes != result.end())
  {
    return *badRes;
  }

  // check if the GeoOriIF is available (only check this for the pre corner cmd)
  if (m_iPathGeoPreCorner->getGeoOriItf())
  {
    m_geoOriIFAvailable = true; // This also effects checkGeoOriPathType.  
  }

  // get pre corner geo path types 
  auto posTypePreCorner = m_iPathGeoPreCorner->getGeoPosPathType();
  auto oriTypePreCorner = m_iPathGeoPreCorner->getGeoOriPathType();
  auto addAxesTypePreCorner = m_iPathGeoPreCorner->getGeoAddAxesPathType();

  // get post corner geo path types 
  auto posTypePostCorner = m_iPathGeoPostCorner->getGeoPosPathType();
  auto oriTypePostCorner = m_iPathGeoPostCorner->getGeoOriPathType();
  auto addAxesTypePostCorner = m_iPathGeoPostCorner->getGeoAddAxesPathType();


  // check if geo types and length are suitable for poly trans
  bool preCornerOkay = checkGeoPosPathType(posTypePreCorner) && checkGeoOriPathType(oriTypePreCorner) && checkGeoAddAxesPathType(addAxesTypePreCorner);
  bool postCornerOkay = checkGeoPosPathType(posTypePostCorner) && checkGeoOriPathType(oriTypePostCorner) && checkGeoAddAxesPathType(addAxesTypePostCorner);

  if (preCornerOkay && postCornerOkay && (ipoLengthPreCorner >= MIN_PATH_LENGTH) && (ipoLengthPostCorner >= MIN_PATH_LENGTH))
  {
    return job::JobResult::STS_OK;
  }
  else
  {
    return job::JobResult::STS_CHECK_FAILED;
  }
}


job::JobResult JobObjPolyTrans::checkTransition(const cmd::ICmd* nextCmd, const ::motion::core::IJobObjFeedGroupPtr* iFGPtrNext, bool& cmdInsertionNeeded)
{
  cmdInsertionNeeded = false;

  // check, if PolyTrans is prevented by switch (from the second command)
  {
    const NoPolyTransToPrevCmd* noPolyTransToPrevCmdPtr {};
    (void)NoPolyTransToPrevCmd::readWhenAvailable(nextCmd->getJobDataHandler(), &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, noPolyTransToPrevCmdPtr);
    if (noPolyTransToPrevCmdPtr && noPolyTransToPrevCmdPtr->get())
    {
      // PolyTrans is prevented by switch
      return job::JobResult::STS_OK;
    }
  }

  if (!m_jobObjFoundInNextCmd)
  {
    // the command option is not valid for the following command --> we don't blend
    return job::JobResult::STS_OK;
  }

  // coordinate system changed --> post corner data must be transformed into the pre corner PCS
  m_flagPCSChanged = (nextCmd->toIKinCmd()->getCOSChangeCounter().m_cosVersion != m_iCmd->get()->toIKinCmd()->getCOSChangeCounter().m_cosVersion);
  if (m_flagPCSChanged)
  {
    const job::JobResult res = m_postToPrePCS.initFromCmds(m_iCmdNext, m_iCmd->get());
    if (job::jobStatusFailed(res))
    {
      return res;
    }
  }
 
  // check for FeedGroup change
  cmd::KinPoseInfo kinPosePreFG {cmd::KIN_POSE_INFO_FULL};
  cmd::KinPoseInfo kinPosePostFG {cmd::KIN_POSE_INFO_FULL};
  m_iFeedGroupPtr->get()->mergeFeedGroupToKinPoseInfo(kinPosePreFG);
  iFGPtrNext->get()->mergeFeedGroupToKinPoseInfo(kinPosePostFG);

  // check if geo types and ipo lengths of pre and post corner cmd are suitalbe for poly trans
  job::JobResult jobResCheck = checkGeoTypeAndIpoLength();
  if (job::jobStatusFailed(jobResCheck))
  {
    return jobResCheck;
  }
  else if (jobResCheck == job::JobResult::STS_CHECK_FAILED)
  {
    // no poly trans possible
    cmdInsertionNeeded = false;
    return job::JobResult::STS_OK;
  }

  // check if FeedGroup or kinPoseInfo changes from pre to post corner command
  if (!geo::compareKinPoseInfoEqual(kinPosePreFG, kinPosePostFG) ||
      !geo::compareKinPoseInfoEqual(m_iPathGeoPreCorner->getKinPoseInfo(), m_iPathGeoPostCorner->getKinPoseInfo()))
  {
    return job::JobResult::STS_OK;
  }

  // calculate the angle of the two commands
  cmd::KinPose preCornerTangent;  // normalized pre corner tangent
  cmd::KinPose postCornerTangent; // normalized post corner tangent
  m_iPathGeoPreCorner->getGeoDerivFromIpoParam(0.0, preCornerTangent, math::DerivOrder::DER_1, job::PathReference::PATH_END);
  m_iPathGeoPostCorner->getGeoDerivFromIpoParam(0.0, postCornerTangent, math::DerivOrder::DER_1, job::PathReference::PATH_START);
  postCornerTangent = m_postToPrePCS.transformKinPoseDerivAToB(postCornerTangent);

  double scalarProd = geo::scalarProdKinPoseDerivs(preCornerTangent, postCornerTangent, m_iPathGeoPreCorner->getKinPoseInfo(), m_iPathGeoPreCorner->getRotToLinFactor());
  double kinPosePreAbs = geo::kinPoseDerivNorm(preCornerTangent, m_iPathGeoPreCorner->getKinPoseInfo(), m_iPathGeoPreCorner->getRotToLinFactor());
  double kinPosePostAbs = geo::kinPoseDerivNorm(postCornerTangent, m_iPathGeoPostCorner->getKinPoseInfo(), m_iPathGeoPostCorner->getRotToLinFactor());

  double angleCos = scalarProd / (kinPosePreAbs * kinPosePostAbs); // see angle between two vectors via scalar product

  angleCos = std::max(angleCos, -1.0);
  angleCos = std::min(angleCos,  1.0);
  double angle = acos(angleCos) * math::RAD_TO_DEG;

  if (angle < MIN_ANGLE)
  {
    // c1-continious transition between pre and post corner
    // check if a c2 continuity exists.

    cmd::KinPose preCornerD2; 
    cmd::KinPose postCornerD2;
    m_iPathGeoPreCorner->getGeoDerivFromIpoParam(0.0, preCornerD2, math::DerivOrder::DER_2, job::PathReference::PATH_END);
    m_iPathGeoPostCorner->getGeoDerivFromIpoParam(0.0, postCornerD2, math::DerivOrder::DER_2, job::PathReference::PATH_START);
    postCornerD2 = m_postToPrePCS.transformKinPoseDerivAToB(postCornerD2);

    bool isDeriv = true;
    if (geo::cmpKinPoseEql(preCornerD2, postCornerD2, geo::STD_GEO_EPS, geo::STD_GEO_EPS, geo::STD_GEO_EPS, isDeriv))
    {
      // c2-continious transition between pre and post corner, nothing to do.
      return job::JobResult::STS_OK;
    }
  }

  if (angle > MAX_ANGLE)
  {
    // Nothing to do.
    return job::JobResult::STS_OK;
  }

  cmdInsertionNeeded = true;
  return job::JobResult::STS_OK;
}

double JobObjPolyTrans::calcMaxCurveParam()
{
  cmd::KinPoseInfo kinPoseInfoWithFG {m_kinPoseInfoPoly};
  m_iFeedGroupPtr->get()->mergeFeedGroupToKinPoseInfo(kinPoseInfoWithFG);

  double distance = geo::kinPoseDistance(m_kinPoseAndDerivsStartPoly.m_kinPose, m_kinPoseAndDerivsEndPoly.m_kinPose, kinPoseInfoWithFG, m_rotToLinConvFactorPoly);

  double maxCurvePar = ((m_effL1 + m_effL2 + distance) / 2);

  // check position conditions
  double curveParMaxPosCond = maxCurvePar;
  if (m_effL1 != m_effL2)
  {
    // condition of convex hull
    curveParMaxPosCond = 2.5 * std::min(m_effL1, m_effL2);
  }

  // check orientation conditions
  double curveParMaxOriCondStart = maxCurvePar;
  if (m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec().norm() > math::DBL_EQL_EPS)
  {
    // conditions of Cumulative Ori B-Splines
    curveParMaxOriCondStart = 6.0 * m_effL1;
  }
  double curveParMaxOriCondEnd = maxCurvePar;
  if (m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec().norm() > math::DBL_EQL_EPS)
  {
    // conditions of Cumulative Ori B-Splines
    curveParMaxOriCondEnd = 6.0 * m_effL2;
  }

  // check add axes conditions
  double curveParMaxAddAxsCond = maxCurvePar;
  if (m_effL1 != m_effL2)
  {
    // condition of convex hull
    curveParMaxAddAxsCond = 2.5 * std::min(m_effL1, m_effL2);
  }

  // stretch/shrink curve param by hidden user parameter
  stretchCurveParam(maxCurvePar);

  return std::min({maxCurvePar, curveParMaxPosCond, curveParMaxOriCondStart, curveParMaxOriCondEnd, curveParMaxAddAxsCond});
}

job::JobResult JobObjPolyTrans::insertCommand()
{
  // set command data for the insert command
  cmd::kin::KinCmdType type = cmd::kin::KinCmdType::KIN_CMD_INSERT_POLY;
  cmd::kin::KinCmdMoveData setkinCmdDataContainer {};
  cmd::kin::KinCmdMoveDataT& kinCmdData = setkinCmdDataContainer.getRef();
  // set saved kinCmdMoveData from parent command
  kinCmdData.m_cmdPos = m_cmdKinPosition->get();
  kinCmdData.m_cmdDynamicLimits = m_cmdDynamicLimits->get();
  kinCmdData.m_cmdCOS = m_cmdKinTargetCOS->get();

  // get insert command helper
  const IInsertCmdHelperPtr* insertCmdHelperPtr;
  job::JobResult res = IInsertCmdHelperPtr::readWhenAvailable(m_iCmd->get()->getJobDataHandler(), &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, insertCmdHelperPtr);
  if (job::jobStatusFailed(res))
  {
    // can not get the insert command helper
    MOTION_CORE_TRACE_ERROR("Could not read the insert command helper: 0x%x", static_cast<std::uint32_t>(res));
    return res;
  }

  //store the post corner cmd when re-entry data collection is enabled
  cmd::ICmdFrame* cmdFramePostCorner {};
  if (m_iObjPtr->get()->toIObjKin()->getData()->getASUBData().getAdditionalReentryDataCollection())
  { 
    cmdFramePostCorner = m_iCmd->get()->getFrame()->getNewer();
  }

  // insert new command
  const IGeometryReadWritePtr* pathGeoInterInsert {};
  const cmd::kin::IKinCmd* insertCmd {};
  auto resCmd = insertCmdHelperPtr->get()->insertNewKinCmd(m_iCmd->get(), type, setkinCmdDataContainer, &insertCmd, &pathGeoInterInsert, cmd::SECTION_ID_UNUSED, true);
  if (cmd::cmdStatusFailed(resCmd) || !insertCmd)
  {
    MOTION_CORE_TRACE_ERROR("insertNewKinCmd() failed with error code: 0x%x", static_cast<std::uint32_t>(resCmd));
    return job::JobResult::ERR_NOK;
  }

  //Mark the pre-corner command in the following commands up to the post corner command
  if (cmdFramePostCorner)
  {
    resCmd = m_iCmd->get()->toIKinCmd()->getPreCorner().markPreCornerTo(cmdFramePostCorner);
    if (cmd::cmdStatusFailed(resCmd))
    {
      MOTION_CORE_TRACE_ERROR("markPreCornerTo() failed with error code: 0x%x", static_cast<std::uint32_t>(resCmd));
      return job::JobResult::ERR_NOK;
    }
  }

  NoBlendingToPrevCmd* noBlendingToPrevCmd {};
  (void)NoBlendingToPrevCmd::registerReadMutable(insertCmd->toICmd()->getJobDataHandler(), &job::SectionNameList::g_cmdData, job::SectionMatchMode::MATCH_SECTION_EXACT, "insertCommand()", noBlendingToPrevCmd);
  if (noBlendingToPrevCmd)
  {
    noBlendingToPrevCmd->set(true);   // prevent any blending from in the inserted command
  }
  if (insertCmd->toICmd()->getFrame() && insertCmd->toICmd()->getFrame()->getNewer() && insertCmd->toICmd()->getFrame()->getNewer()->getCommand())
  {
    (void)NoBlendingToPrevCmd::registerReadMutable(insertCmd->toICmd()->getFrame()->getNewer()->getCommand()->getJobDataHandler(), &job::SectionNameList::g_cmdData,
                                                   job::SectionMatchMode::MATCH_SECTION_EXACT, "insertCommand()", noBlendingToPrevCmd);
    if (noBlendingToPrevCmd)
    {
      noBlendingToPrevCmd->set(true);   // prevent any blending from in the second command
    }

    // optional, with belt sync
    motion::core::BeltSyncControlFlagsJD* beltSyncFlagInsertCmd {};
    res = BeltSyncControlFlagsJD::registerReadMutable(insertCmd->toICmd()->getJobDataHandler(),
                                                                     &job::SectionNameList::g_prepPolyTrans, job::SectionMatchMode::MATCH_SECTION_BEFORE,
                                                                     "JobObjMoveJump::prepareMoveJump()", beltSyncFlagInsertCmd);
    if (job::jobStatusSucceeded(res) && beltSyncFlagInsertCmd && m_beltSyncFlag)
    {
      switch (m_beltSyncFlag->get())
      {
        case BeltSyncControlFlags::ON:
        {
          m_beltSyncFlag->set(BeltSyncControlFlags::ON_FIRST);
          beltSyncFlagInsertCmd->set(BeltSyncControlFlags::ON_LAST);
          break;
        }
        case BeltSyncControlFlags::SWITCH:
        {
          m_beltSyncFlag->set(BeltSyncControlFlags::SWITCH_FIRST);
          beltSyncFlagInsertCmd->set(BeltSyncControlFlags::SWITCH_LAST);
          break;
        }
        case BeltSyncControlFlags::OFF:
        {
          m_beltSyncFlag->set(BeltSyncControlFlags::OFF_FIRST);
          beltSyncFlagInsertCmd->set(BeltSyncControlFlags::OFF_LAST);
          break;
        }
        default: break;
      }
    }
  }


  job::IGeometryReadWrite* pathGeo = pathGeoInterInsert-> get();
  if (pathGeo == nullptr)
  {
    // something went wrong
    MOTION_CORE_TRACE_ERROR("Something is wrong with the pathGeometry interface!");
    return job::JobResult::ERR_NOK;
  }
  if (pathGeo->getGeoPosPathType() != job::GeoPosPathType::SPLINE ||
      (m_geoOriIFAvailable && pathGeo->getGeoOriPathType() != job::GeoOriPathType::SPLINE) ||
      pathGeo->getGeoAddAxesPathType() != job::GeoAddAxesPathType::SPLINE)
  {
    MOTION_CORE_TRACE_ERROR("Wrong path type from inserted command!");
    return job::JobResult::ERR_NOK;
  }

  // derive pose info from pre corner 
  auto parentPoseInfo = m_iPathGeoPreCorner->getKinPoseInfo();
  toGeoSplinePosIF(pathGeo)->setPosCapInfo(parentPoseInfo.m_posCap);
  if (m_geoOriIFAvailable)
  {
    toGeoSplineOriIF(pathGeo)->setOriCapInfo(parentPoseInfo.m_oriCap);
  }
  toGeoSplineAddAxesIF(pathGeo)->setAddAxesTypeInfo(parentPoseInfo.m_axisInfo);

  // parameterize the new command via geometry interface (e.g. start & end point)
  bool epsIsOkay = false;
  while (!epsIsOkay)
  {
    res = parameterizeInsertCommand(pathGeo);
    if (job::jobStatusFailed(res))
    {
      MOTION_CORE_TRACE_ERROR("parameterizeInsertCommand() failed with error code: 0x%x", static_cast<std::uint32_t>(res));
      return res;
    }
    res = pathFitsEpsParameter(pathGeo, epsIsOkay);
    if (job::jobStatusFailed(res))
    {
      MOTION_CORE_TRACE_ERROR("pathFitsEpsParameter() failed with error code: 0x%x", static_cast<std::uint32_t>(res));
      return res;
    }
  }

  setDistanceParametersInInsertCmd(*insertCmd);

  // now short the pre corner and the post corner command
  // modify end point of previous corner
  res = m_iPathGeoPreCorner->setGeoKinPoseEnd(m_kinPoseAndDerivsStartPoly.m_kinPose);
  if (job::jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("setGeoPathEndPos of the pre corner command failed: 0x%x", static_cast<std::uint32_t>(res));
    return res;
  }
  // modify start point of post corner
  res = m_iPathGeoPostCorner->setGeoKinPoseStart(m_kinPoseStartPostCornerNew);
  if (job::jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("setGeoPathStartPos of the post corner command failed: 0x%x", static_cast<std::uint32_t>(res));
  }
  return res;
}

job::JobResult JobObjPolyTrans::parameterizeInsertCommand(job::IGeometryReadWrite* pathGeometry)
{
  std::vector<job::JobResult> result; // result collector

  // read data from pre and post corner command
  result.push_back(m_iPathGeoPreCorner->getGeoKinPoseDerivsAllFromIpoParam(m_effL1, m_kinPoseAndDerivsStartPoly, math::DerivOrder::DER_2, job::PathReference::PATH_END));
  result.push_back(m_iPathGeoPostCorner->getGeoKinPoseDerivsAllFromIpoParam(m_effL2, m_kinPoseAndDerivsEndPoly, math::DerivOrder::DER_2, job::PathReference::PATH_START));
  m_kinPoseInfoPoly = m_iPathGeoPreCorner->getKinPoseInfo();
  m_rotToLinConvFactorPoly = m_iPathGeoPreCorner->getRotToLinFactor();

  if (jobStatusFailed(result[0]) || jobStatusFailed(result[1]) || !m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD1 || !m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD2 ||
      !m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD1 || !m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD2)
  {
    MOTION_CORE_TRACE_ERROR("Error while reading data from pre or post corner geometry interface.");
    return job::JobResult::ERR_DATA_NOT_EXIST;
  }

  m_kinPoseStartPostCornerNew = m_kinPoseAndDerivsEndPoly.m_kinPose; // store in separate variable, since m_kinPoseAndDerivsEndPoly may be transformed into pre corner PCS below
  m_kinPoseAndDerivsEndPoly = m_postToPrePCS.transformKinPoseAndDerivsAToB(m_kinPoseAndDerivsEndPoly);

  // set start and end point for the inserted command
  result.push_back(pathGeometry->setGeoKinPoseStart(m_kinPoseAndDerivsStartPoly.m_kinPose));
  result.push_back(pathGeometry->setGeoKinPoseEnd(m_kinPoseAndDerivsEndPoly.m_kinPose));
  result.push_back(toGeoSplinePosIF(pathGeometry)->setGeoCornerPos(m_origCornerPoint.m_pose.m_pos));

  result.push_back(toGeoSplinePosIF(pathGeometry)->setGeoStartDeriv(math::DerivOrder::DER_1, m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_pos));
  result.push_back(toGeoSplinePosIF(pathGeometry)->setGeoStartDeriv(math::DerivOrder::DER_2, m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_pos));
  result.push_back(toGeoSplinePosIF(pathGeometry)->setGeoEndDeriv(math::DerivOrder::DER_1, m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_pos));
  result.push_back(toGeoSplinePosIF(pathGeometry)->setGeoEndDeriv(math::DerivOrder::DER_2, m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_pos));

  if (m_geoOriIFAvailable)
  {
    result.push_back(toGeoSplineOriIF(pathGeometry)->setGeoStartDeriv(math::DerivOrder::DER_1, m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori));
    result.push_back(toGeoSplineOriIF(pathGeometry)->setGeoStartDeriv(math::DerivOrder::DER_2, m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori));
    result.push_back(toGeoSplineOriIF(pathGeometry)->setGeoEndDeriv(math::DerivOrder::DER_1, m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori));
    result.push_back(toGeoSplineOriIF(pathGeometry)->setGeoEndDeriv(math::DerivOrder::DER_2, m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori));
  }

  result.push_back(toGeoSplineAddAxesIF(pathGeometry)->setGeoStartDeriv(math::DerivOrder::DER_1, m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_axes));
  result.push_back(toGeoSplineAddAxesIF(pathGeometry)->setGeoStartDeriv(math::DerivOrder::DER_2, m_kinPoseAndDerivsStartPoly.m_kinPoseDerivs.m_kinPoseD2.value().m_axes));
  result.push_back(toGeoSplineAddAxesIF(pathGeometry)->setGeoEndDeriv(math::DerivOrder::DER_1, m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD1.value().m_axes));
  result.push_back(toGeoSplineAddAxesIF(pathGeometry)->setGeoEndDeriv(math::DerivOrder::DER_2, m_kinPoseAndDerivsEndPoly.m_kinPoseDerivs.m_kinPoseD2.value().m_axes));

  // calculate the maximum curve parameter
  double curveParam = calcMaxCurveParam();
  result.push_back(toGeoSplinePosIF(pathGeometry)->setGeoParamMax(curveParam));
  if (m_geoOriIFAvailable)
  {
    result.push_back(toGeoSplineOriIF(pathGeometry)->setGeoParamMax(curveParam));
  }
  result.push_back(toGeoSplineAddAxesIF(pathGeometry)->setGeoParamMax(curveParam));

  // check if there was an error 
  auto badRes = std::find_if(result.begin(), result.end(), [] (job::JobResult res) { return jobStatusFailed(res); });
  if (badRes != result.end())
  {
    MOTION_CORE_TRACE_ERROR("Error while writing data to inserted polynomial geometry interface. Error code: 0x%x", *badRes);
    return *badRes;
  }

  return job::JobResult::STS_OK;
}

job::JobResult JobObjPolyTrans::pathFitsEpsParameter(job::IGeometryReadWrite* pathGeometry, bool& isOkay)
{
  if (m_polyTransData.get().m_mode != cmd::PolyTransMode::MODE_EPS)
  {
    // not in Eps mode --> the path is okay
    isOkay = true;
    return job::JobResult::STS_OK;
  }

  bool minDistLowerThanEps {};
  auto res = isMinDistanceToCornerPointLowerThanEps(pathGeometry, minDistLowerThanEps);
  if (job::jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("eps distance check failed: 0x%x", res);
    return res;
  }

  switch (m_epsItData.m_phase)
  {
    case EpsIterationPhase::INITIAL:
    {
      if (minDistLowerThanEps)
      {
        // even with the max. L1/L2 the minimal distance of the polynomial path to the corner is less than given epsilon --> we are done
        isOkay = true;
        return job::JobResult::STS_OK;
      }
      // with the max. L1/L2 the minimal distance of the polynomial path to the corner is greater than given epsilon --> we have to continue

      m_epsItData.m_upperBound = std::min(m_effL1, m_effL2);
      m_epsItData.m_lowerBound = 0.0;
      if (fabs(m_effL1 - m_effL2) >= STD_EPS)
      {
        // L1 is different to L2 --> we set both to the minimum and try this (as an upper bound)
        m_epsItData.m_phase = EpsIterationPhase::MAX_SYMMETRIC_TEST;
        m_effL1 = m_effL2 = m_epsItData.m_upperBound;
        isOkay = false;
        return job::JobResult::STS_OK;
      }

      // L1 is already almost equal to L2 --> we can directly start the iteration
      m_epsItData.m_phase = EpsIterationPhase::SYMMETRIC_ITERATION;
      break;
    }

    case EpsIterationPhase::MAX_SYMMETRIC_TEST:
    {
      // we did an upper bound test with L1==L2
      if (minDistLowerThanEps)
      {
        // even with the max. L1==L2 the minimal distance of the polynomial path to the corner is less than given epsilon --> we are done
        isOkay = true;
        return job::JobResult::STS_OK;
      }

      // with the max. L1==L2 the minimal distance of the polynomial path to the corner is greater than given epsilon --> we have to do the iteration
      m_epsItData.m_phase = EpsIterationPhase::SYMMETRIC_ITERATION;
      break;
    }

    case EpsIterationPhase::SYMMETRIC_ITERATION:
    {
      // we did an iteration test with L1==L2 somewhere between the upper and lower bound
      if (minDistLowerThanEps)
      {
        // with this setting, we are below the eps
        m_epsItData.m_lastGoodLength = m_effL1;     // save this value
        m_epsItData.m_lowerBound = m_effL1;         // use the upper interval
        break;
      }

      // with this setting, we are greater than eps
      m_epsItData.m_upperBound = m_effL1;           // use the lower interval
      break;
    }
  }

  if (m_epsItData.m_upperBound - m_epsItData.m_lowerBound < STD_EPS)
  {
    // enough iterations done --> use the last valid value (when not successful last time)
    isOkay = minDistLowerThanEps;
    m_effL1 = m_effL2 = m_epsItData.m_lastGoodLength;
    return job::JobResult::STS_OK;
  }

  m_effL1 = m_effL2 = (m_epsItData.m_upperBound + m_epsItData.m_lowerBound) * 0.5;
  isOkay = false;
  return job::JobResult::STS_OK;
}

job::JobResult JobObjPolyTrans::isMinDistanceToCornerPointLowerThanEps(job::IGeometryReadWrite* pathGeometry, bool& minDistLowerThanEps)
{
  double ipoLength {};
  auto res = pathGeometry->getGeoIpoLength(ipoLength);
  if (job::jobStatusFailed(res))
  {
    MOTION_CORE_TRACE_ERROR("can't get length of spline path: 0x%x", res);
    return res;
  }

  double lowerPathBound = 0.0;
  double upperPathBound = ipoLength;
  const double &eps = m_polyTransData.get().m_eps;

  cmd::KinPose kinPoseCorner = m_origCornerPoint;
  m_iFeedGroupPtr->get()->stripKinPose(kinPoseCorner);

  // try to find a point, that is closer to the corner than eps
  bool continueIteration = true;
  while (continueIteration)
  {
    double checkIpoLength = (upperPathBound + lowerPathBound) * 0.5;
    cmd::KinPose kinPose;
    res = pathGeometry->getGeoKinPoseFromIpoParam(checkIpoLength, kinPose);
    m_iFeedGroupPtr->get()->stripKinPose(kinPose);
    if (job::jobStatusFailed(res))
    {
      MOTION_CORE_TRACE_ERROR("can't get position for path length %f of spline path: 0x%x", checkIpoLength, res);
      return res;
    }
    
    double distance = geo::kinPoseDistance(kinPoseCorner, kinPose, m_kinPoseInfoPoly, m_rotToLinConvFactorPoly);
    if (distance <= eps)
    {
      minDistLowerThanEps = true;
      return job::JobResult::STS_OK;
    }

    // try to figure the direction of reducing the interval to check by a second kinPose very near to the first one
    res = pathGeometry->getGeoKinPoseFromIpoParam(checkIpoLength + STD_EPS, kinPose);
    m_iFeedGroupPtr->get()->stripKinPose(kinPose);
    if (job::jobStatusFailed(res))
    {
      MOTION_CORE_TRACE_ERROR("can't get position for path length %f of spline path: 0x%x", checkIpoLength, res);
      return res;
    }
    double distance2 = geo::kinPoseDistance(kinPoseCorner, kinPose, m_kinPoseInfoPoly, m_rotToLinConvFactorPoly);
    if (distance < distance2)
    {
      // the second point (more to the end of the polynomial path) is more distant to the corner, than the first one --> use the lower interval
      upperPathBound = checkIpoLength;
    }
    else
    {
      // the second point (more to the end of the polynomial path) is closer to the corner, than the first one --> use the upper interval
      lowerPathBound = checkIpoLength;
    }
    continueIteration = (upperPathBound - lowerPathBound > STD_EPS);
  }

  minDistLowerThanEps = false;
  return job::JobResult::STS_OK;
}

job::JobResult JobObjPolyTrans::setCmdOptMetaInfo(const job::OptMetaInfo optMetaInfo)
{
  m_optMetaInfo = optMetaInfo;
  return job::JobResult::STS_OK;
}

job::OptMetaInfo JobObjPolyTrans::getCmdOptMetaInfo() const
{
  return m_optMetaInfo;
}

void JobObjPolyTrans::stretchCurveParam(double& curveParamMax)
{
  const motion::core::kv_pair::KVPairMapWithMutex& kinKVPairMap = m_kinCfg->get()->getKVPairMap();
  if (!motion::core::kv_pair::KeyValuePairMapWithMutex::hasKey(kinKVPairMap, KEY_POLY_TRANS_CURVE_PARAM_FACTOR))
  {
    return;
  }
  double value;
  if (motion::core::kv_pair::resultFailed(motion::core::kv_pair::KeyValuePairMapWithMutex::getValue(kinKVPairMap, KEY_POLY_TRANS_CURVE_PARAM_FACTOR, value)))
  {
    return;
  }
  if (value < 0)
  {
    return;
  }
  curveParamMax *= value;
  auto cmdFrame = m_iCmd ? m_iCmd->get()->getFrame() : nullptr;
  MOTION_CORE_TRACE_MESSAGE("Cmd %" PRIu64 " (SubID %" PRIu64 ") : Use hidden parameter %s with value: %g", cmdFrame ? cmdFrame->getId() : 0, cmdFrame ? cmdFrame->getSubId() : 0, KEY_POLY_TRANS_CURVE_PARAM_FACTOR.c_str(), value);
  return;
}

void JobObjPolyTrans::setDistanceParametersInInsertCmd(const cmd::kin::IKinCmd& insertCmd) const
{
  auto jobObjectInInsertedCmd = insertCmd.toICmd()->getJobObject(JOB_OBJECT_POLY_TRANS_ID);
  if (!jobObjectInInsertedCmd)
  {
    // should never happen - the PolyTrans JobObject must always be in the inserted command
    MOTION_CORE_TRACE_ERROR("No PolyTrans JobObject in inserted command found!");
    return;
  }
  auto polyTransInInsertedCmd = static_cast<JobObjPolyTrans*>(jobObjectInInsertedCmd);
  polyTransInInsertedCmd->m_effL1InsertCmd = m_effL1;
  polyTransInInsertedCmd->m_effL2InsertCmd = m_effL2;
}

void JobObjPolyTrans::getDistances(double& d1, double& d2) const
{
  d1 = m_effL1InsertCmd;
  d2 = m_effL2InsertCmd;
}
