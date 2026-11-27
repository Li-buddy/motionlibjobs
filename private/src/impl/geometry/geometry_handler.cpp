
/// @file
///
/// This file is part of the motion library and implements the geometry handler
/// for calculating and distributing geometry data of position, orientation and additional axes parts.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
///


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/geometry/geometry_handler.h"
#include <cmath>

#include "motion/base/defines/ipo_defs.h"
#include "motion/common/debug_trace.h"
#include "motion/jobs/defines/kin_basic_defs.h"
#include "motion/jobs/interface/i_job_feedgroup.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace ::motion::core::job;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------


// ***********************************************************************
//   Implementation of IGeometryReadWrite interface
// ***********************************************************************

void GeometryHandler::setKinPoseInfo(const cmd::KinPoseInfo& kinPoseInfo)
{
  if (m_iGeoPos)
  {
    m_iGeoPos->setPosCapInfo(kinPoseInfo.m_posCap);
  }
  if (m_iGeoOri)
  {
    m_iGeoOri->setOriCapInfo(kinPoseInfo.m_oriCap);
  }
  if (m_iGeoAddAxes)
  {
    m_iGeoAddAxes->setAddAxesTypeInfo(kinPoseInfo.m_axisInfo);
  }

  m_COS = kinPoseInfo.m_COS;
  m_kinCapInfo = kinPoseInfo;
}


JobResult GeometryHandler::setGeoKinPoseStart(const cmd::KinPose& newKinPose)
{
  if (m_iGeoPos)
  {
    JobResult jobRes = m_iGeoPos->setGeoPosStart(newKinPose.m_pose.m_pos);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoOri)
  {
    auto jobRes = m_iGeoOri->setGeoOriStart(newKinPose.m_pose.m_ori);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoAddAxes)
  {
    auto jobRes = m_iGeoAddAxes->setGeoAddAxesStart(newKinPose.m_axes);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  return JobResult::STS_OK;
}


JobResult GeometryHandler::setGeoKinPoseEnd(const cmd::KinPose& newKinPose)
{
  if (m_iGeoPos)
  {
    JobResult jobRes = m_iGeoPos->setGeoPosEnd(newKinPose.m_pose.m_pos);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoOri)
  {
    auto jobRes = m_iGeoOri->setGeoOriEnd(newKinPose.m_pose.m_ori);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoAddAxes)
  {
    auto jobRes = m_iGeoAddAxes->setGeoAddAxesEnd(newKinPose.m_axes);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  return JobResult::STS_OK;
}


void GeometryHandler::setGeoPosItf(IGeoPos* geoPosItf)
{
  m_iGeoPos = geoPosItf;
}


void GeometryHandler::setGeoOriItf(IGeoOri* geoOriItf)
{
  m_iGeoOri = geoOriItf;
}


void GeometryHandler::setGeoAddAxesItf(IGeoAddAxes* geoAddAxesItf)
{
  m_iGeoAddAxes = geoAddAxesItf;
}


void GeometryHandler::setFeedgroupItf(IJobObjFeedGroup* iFeedGroup)
{
  m_iFeedGroup = iFeedGroup;
}


void GeometryHandler::setGroupParGeometry(cmd::GroupParamGeometry groupParGeometry)
{
  m_groupParGeometry = groupParGeometry;
}


IGeoPos* GeometryHandler::getGeoPosItf() const
{
  return m_iGeoPos;
}


IGeoOri* GeometryHandler::getGeoOriItf() const
{
  return m_iGeoOri;
}


IGeoAddAxes* GeometryHandler::getGeoAddAxesItf() const
{
  return m_iGeoAddAxes;
}


void GeometryHandler::setRotToLinFactor(double rotToLinFactor)
{
  m_rotToLinFactor = rotToLinFactor;
}


// ***********************************************************************
//   Implementation of IGeometryRead interface
// ***********************************************************************

JobResult GeometryHandler::getGeoKinPoseFromIpoParam(double ipoParam, cmd::KinPose& kinPose, PathReference ref /*= PathReference::PATH_START*/)
{
  JobResult jobRes = checkAndRecalcGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  double param1 = m_reparam.getPar1ByPar2(ipoParam);

  jobRes = getKinPoseOrDerivAccordSubParam(param1, kinPose, math::DerivOrder::DER_0, ref);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoDerivFromIpoParam(double ipoParam, cmd::KinPose& deriv, math::DerivOrder order /*= math::DerivOrder::DER_1*/, PathReference ref /*= PathReference::PATH_START*/)
{
  if (order == math::DerivOrder::DER_0)
  {
    return getGeoKinPoseFromIpoParam(ipoParam, deriv, ref);
  }

  JobResult jobRes = checkAndRecalcGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  if (order < math::DerivOrder::DER_0)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  cmd::KinPoseDerivs kinPoseDerivsIpoParam {};
  jobRes = getKinPoseDerivsAllAccordIpoParam(ipoParam, kinPoseDerivsIpoParam, order, ref);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // select and deliver wanted deriv (see given order)
  if (order == math::DerivOrder::DER_1 && kinPoseDerivsIpoParam.m_kinPoseD1)
  {
    deriv = kinPoseDerivsIpoParam.m_kinPoseD1.value();
  }
  else if (order == math::DerivOrder::DER_2 && kinPoseDerivsIpoParam.m_kinPoseD2)
  {
    deriv = kinPoseDerivsIpoParam.m_kinPoseD2.value();
  }
  else if (order == math::DerivOrder::DER_3 && kinPoseDerivsIpoParam.m_kinPoseD3)
  {
    deriv = kinPoseDerivsIpoParam.m_kinPoseD3.value();
  }
  else
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoKinPoseDerivsAllFromIpoParam(double ipoParam, cmd::KinPoseAndDerivs& poseDerivs, math::DerivOrder order /*= math::DerivOrder::DER_3*/, PathReference ref /*= PathReference::PATH_START*/)
{
  if (order < math::DerivOrder::DER_0)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  JobResult jobRes = getGeoKinPoseFromIpoParam(ipoParam, poseDerivs.m_kinPose, ref); // including checkAndRecalcGeoData()
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  jobRes = getKinPoseDerivsAllAccordIpoParam(ipoParam, poseDerivs.m_kinPoseDerivs, order, ref);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoKinPoseStart(cmd::KinPose& kinPose) const
{
  if (m_iGeoPos)
  {
    JobResult jobRes = m_iGeoPos->getGeoPosStart(kinPose.m_pose.m_pos);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoOri)
  {
    JobResult jobRes = m_iGeoOri->getGeoOriStart(kinPose.m_pose.m_ori);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoAddAxes)
  {
    JobResult jobRes = m_iGeoAddAxes->getGeoAddAxesStart(kinPose.m_axes);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoKinPoseEnd(cmd::KinPose& kinPose) const
{
  if (m_iGeoPos)
  {
    JobResult jobRes = m_iGeoPos->getGeoPosEnd(kinPose.m_pose.m_pos);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoOri)
  {
    JobResult jobRes = m_iGeoOri->getGeoOriEnd(kinPose.m_pose.m_ori);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }
  if (m_iGeoAddAxes)
  {
    JobResult jobRes = m_iGeoAddAxes->getGeoAddAxesEnd(kinPose.m_axes);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoPathLength(double& pathLength)
{
  if (m_groupParGeometry == cmd::GroupParamGeometry::SINGLE_PARAMETRIZATION)
  {
    JobResult jobRes = checkAndRecalcGeoData();
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }

    pathLength = m_wayAllMax;
    return JobResult::STS_OK;
  }

  return JobResult::ERR_FKT_NOT_SUPPORTED; // in case of group parametrization currently not supported
}


JobResult GeometryHandler::getGeoIpoLength(double& ipoLength)
{
  JobResult jobRes = checkAndRecalcGeoData();
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  ipoLength = m_ipoParMax;

  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoPosPathLength(double& wayPosMax)
{
  if (m_iGeoPos)
  {
    return m_iGeoPos->getGeoPosPathLength(wayPosMax);
  }
  wayPosMax = 0.0;
  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoOriPathLength(double& wayOriMax)
{
  if (m_iGeoOri)
  {
    return m_iGeoOri->getGeoOriPathLength(wayOriMax);
  }
  wayOriMax = 0.0;
  return JobResult::STS_OK;
}


JobResult GeometryHandler::getGeoAddAxesPathLength(double& wayAddMax)
{
  if (m_iGeoAddAxes)
  {
    return m_iGeoAddAxes->getGeoAddAxesPathLength(wayAddMax);
  }
  wayAddMax = 0.0;
  return JobResult::STS_OK;
}


GeoPosPathType GeometryHandler::getGeoPosPathType() const
{
  if (m_iGeoPos)
  {
    return m_iGeoPos->getGeoPosPathType();
  }

  return GeoPosPathType::NO_POS;
}


GeoOriPathType GeometryHandler::getGeoOriPathType() const
{
  if (m_iGeoOri)
  {
    return m_iGeoOri->getGeoOriPathType();
  }

  return GeoOriPathType::NO_ORI;
}


GeoAddAxesPathType GeometryHandler::getGeoAddAxesPathType() const
{
  if (m_iGeoAddAxes)
  {
    return m_iGeoAddAxes->getGeoAddAxesPathType();
  }

  return GeoAddAxesPathType::NO_ADD_AXES;
}


const ::motion::core::cmd::KinPoseInfo GeometryHandler::getKinPoseInfo( ) const
{
  cmd::KinPoseInfo kinPoseInfo {};

  if (m_iGeoPos)
  {
    kinPoseInfo.m_posCap = m_iGeoPos->getPosCapInfo();
  }
  if (m_iGeoOri)
  {
    kinPoseInfo.m_oriCap = m_iGeoOri->getOriCapInfo();
  }
  if (m_iGeoAddAxes)
  {
    memcpy(kinPoseInfo.m_axisInfo, m_iGeoAddAxes->getAddAxesTypeInfo(), sizeof(cmd::AxisInfo) * MAX_AXES_PER_KIN);
  }

  kinPoseInfo.m_COS = m_COS;

  return kinPoseInfo;
}

const::motion::core::cmd::KinPoseInfo& GeometryHandler::getKinCapInfo() const
{
  return m_kinCapInfo;
}

double GeometryHandler::getRotToLinFactor() const
{
  return m_rotToLinFactor;
}


JobResult GeometryHandler::getFlagPosMove(bool& flagPosMove)
{
  JobResult jobRes = JobResult::STS_OK;
  if (m_iGeoPos)
  {
    jobRes = m_iGeoPos->getFlagPosMove(flagPosMove);
  }
  else
  {
    flagPosMove = false;
  }
  return jobRes;
}


JobResult GeometryHandler::getFlagOriMove(bool& flagOriMove)
{
  JobResult jobRes = JobResult::STS_OK;
  if (m_iGeoOri)
  {
    jobRes = m_iGeoOri->getFlagOriMove(flagOriMove);
  }
  else
  {
    flagOriMove = false;
  }
  return jobRes;
}


JobResult GeometryHandler::getFlagAddAxesMove(bool& flagAddAxesMove)
{
  JobResult jobRes = JobResult::STS_OK;
  if (m_iGeoAddAxes)
  {
    jobRes = m_iGeoAddAxes->getFlagAddAxesMove(flagAddAxesMove);
  }
  else
  {
    flagAddAxesMove = false;
  }
  return jobRes;
}

// ***********************************************************************
//   Implementation of own methods
// ***********************************************************************


JobResult GeometryHandler::checkAndRecalcGeoData()
{
  if (false == isRecalcNecessary())
  {
    // data is valid
    return JobResult::STS_OK;
  }

  std::vector<JobResult> jobResVec;
  double paramMax {};

  if (m_groupParGeometry == cmd::GroupParamGeometry::SINGLE_PARAMETRIZATION)
  {
    double pathWayPos {0.0}, pathWayOri {0.0}, pathWayAddAxes {0.0};

    if (m_iGeoPos)
    {
      jobResVec.push_back(m_iGeoPos->getGeoParamMax(pathWayPos));
    }

    if (m_iGeoOri)
    {
      jobResVec.push_back(m_iGeoOri->getGeoParamMax(pathWayOri));
    }

    if (m_iGeoAddAxes)
    {
      jobResVec.push_back(m_iGeoAddAxes->getGeoParamMax(pathWayAddAxes));
    }

    if (getJobResult(jobResVec) != JobResult::STS_OK)
    {
      return getJobResult(jobResVec);
    }

    m_wayAllMax = sqrt(POW2(pathWayPos) + POW2(pathWayOri) + POW2(pathWayAddAxes));
    paramMax = m_wayAllMax;

    if (m_wayAllMax >= geo::STD_GEO_EPS_WAY)
    {
      m_factorGeoToPosSubGeo = pathWayPos / m_wayAllMax;
      m_factorGeoToOriSubGeo = pathWayOri / m_wayAllMax;
      m_factorGeoToAddAxesSubGeo = pathWayAddAxes / m_wayAllMax;
    }
    else
    {
      m_factorGeoToPosSubGeo = 1;
      m_factorGeoToOriSubGeo = 1;
      m_factorGeoToAddAxesSubGeo = 1;
      m_wayAllMax = m_ipoParMax = 0.0;
      return JobResult::STS_OK;
    }
  }
  else if (m_groupParGeometry == cmd::GroupParamGeometry::GROUP_PARAMETRIZATION)
  {
    m_factorGeoToPosSubGeo = 1;
    m_factorGeoToOriSubGeo = 1;
    m_factorGeoToAddAxesSubGeo = 1;

    if (m_iGeoPos)
    {
      m_iGeoPos->getGeoParamMax(paramMax);
    }
  }

  // check if we have a FeedGroup and speedup if not (e.g. for moveDirect)
  if (m_iFeedGroup)
  {
    // lambda func for geometry
    geo::GeoKinPoseDerivFunc geoFunc = [this] (double par, math::DerivOrder order, cmd::KinPose& kinPose)
    {
      return calcKinPose(par, order, kinPose);
    };

    double ipoParMaxOrig {0.0};
    bool extendFG {false};
    while (1)
    {
      cmd::KinPoseInfo kinPoseInfo = getKinPoseInfo();
      // adapt kinPoseInfo by FeedGroup

      bool isPartOfFG = false;
      m_iFeedGroup->checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::POSITION);
      if (!isPartOfFG)
      {
        kinPoseInfo.m_posCap = cmd::PosCap::NO_POS;
      }
      m_iFeedGroup->checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::ORIENTATION);
      if (!isPartOfFG)
      {
        kinPoseInfo.m_oriCap = cmd::OriCap::NO_ORI;
      }
      m_iFeedGroup->checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::ADD_AXES);
      if (!isPartOfFG)
      {
        for (size_t idx = 0u; idx < MAX_AXES_PER_KIN; ++idx)
        {
          kinPoseInfo.m_axisInfo[idx] = cmd::AxisInfo::NOT_ASSIGNED;
        }
      }
      auto jobRes = m_reparam.init(paramMax, kinPoseInfo, m_rotToLinFactor, geoFunc);

      // check for zero ipo length, this is a hit all FeedGroup parts have o movement at this command
      double ipoParMax = m_reparam.getPar2Max();
      if ((jobRes == JobResult::ERR_PATH_LENGTH_ZERO) || (ipoParMax < geo::STD_GEO_MIN_CMD_IPO_WAY))
      {
        // add all parts to FeedGroup
        ipoParMaxOrig = ipoParMax;
        extendFG = false;
        isPartOfFG = false;
        m_iFeedGroup->checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::POSITION);
        if (!isPartOfFG)
        {
          m_iFeedGroup->addToFeedGroup(KinPoseSubset::POSITION);
          extendFG = true;
        }
        m_iFeedGroup->checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::ORIENTATION);
        if (!isPartOfFG)
        {
          m_iFeedGroup->addToFeedGroup(KinPoseSubset::ORIENTATION);
          extendFG = true;
        }
        m_iFeedGroup->checkPartOfFeedGroup(isPartOfFG, KinPoseSubset::ADD_AXES);
        if (!isPartOfFG)
        {
          m_iFeedGroup->addToFeedGroup(KinPoseSubset::ADD_AXES);
          extendFG = true;
        }

        if (extendFG)
        {
          continue;
        }
      }
      if (jobStatusFailed(jobRes))
      {
        m_ipoParMax = 0.0;
        return jobRes;
      }
      break; // avoids endless loop
    }

    m_ipoParMax = m_reparam.getPar2Max();
    if (extendFG)
    {
      m_iFeedGroup->setFlagExtendedFG(true);
      m_iFeedGroup->setFactorExtendedFG(ipoParMaxOrig / m_ipoParMax);
    }
  }
  else
  {
    // there is no FeedGroup pointer, e.g.at moveDirect
    m_ipoParMax = m_wayAllMax;
    m_reparam.initLinearRepametrizationManually(m_wayAllMax, m_ipoParMax, getKinPoseInfo(), m_rotToLinFactor);
  }

  return getJobResult(jobResVec);
}

JobResult GeometryHandler::getKinPoseDerivsAllAccordIpoParam(double ipoParam, cmd::KinPoseDerivs& derivsIpoParam, math::DerivOrder order, PathReference ref)
{
  double param1 = m_reparam.getPar1ByPar2(ipoParam);
  cmd::KinPoseDerivs derivsPar1 {};

  JobResult jobRes = getKinPoseDerivsAllAccordParam(param1, derivsPar1, order, ref);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // convert deriv according to the given parameter
  jobRes = m_reparam.convDerivsPar1ToDerivsPar2(derivsPar1, derivsIpoParam);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // check optionals to avoid access to nullopt
  jobRes = checkOptionalDerivsConsistency(order, derivsIpoParam);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  return JobResult::STS_OK;
}

JobResult GeometryHandler::getKinPoseDerivsAllAccordParam(double param, cmd::KinPoseDerivs& derivsParam, math::DerivOrder order, PathReference ref)
{
  cmd::KinPoseDerivs kinPoseDerivsSubParam {};
  auto jobRes = getKinPoseDerivsAllAccordSubParam(param, kinPoseDerivsSubParam, order, ref);
  if (jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  convDerivsParSubToDerivsPar(kinPoseDerivsSubParam, derivsParam);

  return JobResult::STS_OK;
}

JobResult GeometryHandler::getKinPoseDerivsAllAccordSubParam(double param, cmd::KinPoseDerivs& derivsSubParam, math::DerivOrder order, PathReference ref)
{
  const std::uint16_t derivOrderFirst = static_cast<std::uint16_t>(math::DerivOrder::DER_1);
  const std::uint16_t derivOrderLast = static_cast<std::uint16_t>(order);

  for (std::uint16_t derivOrder = derivOrderFirst; derivOrder <= derivOrderLast; ++derivOrder)
  {
    cmd::KinPose kinPoseDerivSubParam {};
    auto jobRes = getKinPoseOrDerivAccordSubParam(param, kinPoseDerivSubParam, static_cast<math::DerivOrder>(derivOrder), ref);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }

    switch (static_cast<math::DerivOrder>(derivOrder))
    {
      case math::DerivOrder::DER_1:
      {
        derivsSubParam.m_kinPoseD1 = kinPoseDerivSubParam;
        break;
      }
      case math::DerivOrder::DER_2:
      {
        derivsSubParam.m_kinPoseD2 = kinPoseDerivSubParam;
        break;
      }
      case math::DerivOrder::DER_3:
      {
        derivsSubParam.m_kinPoseD3 = kinPoseDerivSubParam;
        break;
      }
      default: return JobResult::ERR_INVALID_PARAMETER;
    }
  }

  return JobResult::STS_OK;

}

JobResult GeometryHandler::getKinPoseOrDerivAccordSubParam(double param, cmd::KinPose& derivSubParam, math::DerivOrder order, PathReference ref)
{

  JobResult jobRes {JobResult::STS_OK};

  if (m_iGeoPos)
  {
    jobRes = m_iGeoPos->getGeoPosDeriv(getParSubPosByPar(param), derivSubParam.m_pose.m_pos, order, ref);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  if (m_iGeoOri)
  {
    jobRes = m_iGeoOri->getGeoOriDeriv(getParSubOriByPar(param), derivSubParam.m_pose.m_ori, order, ref);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  if (m_iGeoAddAxes)
  {
    jobRes = m_iGeoAddAxes->getGeoAddAxesDeriv(getParSubAddAxesByPar(param), derivSubParam.m_axes, order, ref);
    if (jobStatusFailed(jobRes))
    {
      return jobRes;
    }
  }

  return jobRes;
}

JobResult GeometryHandler::checkOptionalDerivsConsistency(math::DerivOrder order, cmd::KinPoseDerivs derivsOptional)
{

  switch (order)
  {
    case math::DerivOrder::DER_0:
    {
      return JobResult::STS_OK;
    }
    case math::DerivOrder::DER_1:
    {
      if (derivsOptional.m_kinPoseD1)
      {
        return JobResult::STS_OK;
      }
      return JobResult::ERR_NOK;
    }
    case math::DerivOrder::DER_2:
    {
      if (derivsOptional.m_kinPoseD1 && derivsOptional.m_kinPoseD2)
      {
        return JobResult::STS_OK;
      }
      return JobResult::ERR_NOK;
    }
    case math::DerivOrder::DER_3:
    {
      if (derivsOptional.m_kinPoseD1 && derivsOptional.m_kinPoseD2 && derivsOptional.m_kinPoseD3)
      {
        return JobResult::STS_OK;
      }
      return JobResult::ERR_NOK;
    }
    default: return JobResult::ERR_INVALID_PARAMETER;
  }

}

bool GeometryHandler::isRecalcNecessary()
{
  bool isRecalcNecessary = false;

  if (m_iGeoPos)
  {
    isRecalcNecessary |= (m_consistCntPos != m_iGeoPos->getConsistencyCounter());
  }
  if (m_iGeoOri)
  {
    isRecalcNecessary |= (m_consistCntOri != m_iGeoOri->getConsistencyCounter());
  }
  if (m_iGeoAddAxes)
  {
    isRecalcNecessary |= (m_consistCntAddAxes != m_iGeoAddAxes->getConsistencyCounter());
  }

  if (isRecalcNecessary)
  {
    if (m_iGeoPos)
    {
      m_consistCntPos = m_iGeoPos->getConsistencyCounter();
    }
    if (m_iGeoOri)
    {
      m_consistCntOri = m_iGeoOri->getConsistencyCounter();
    }
    if (m_iGeoAddAxes)
    {
      m_consistCntAddAxes = m_iGeoAddAxes->getConsistencyCounter();
    }
  }

  return isRecalcNecessary;
}

void GeometryHandler::calcKinPose(double par, math::DerivOrder order, cmd::KinPose& kinPose)
{
  // function is used as lambda function for reparametrization class

  getKinPoseOrDerivAccordSubParam(par, kinPose, order, PathReference::PATH_START);
  if (order != math::DerivOrder::DER_0)
  {
    cmd::KinPoseDerivs kinPoseDeriv;
    kinPoseDeriv.m_kinPoseD1.emplace() = kinPose;
    convDerivsParSubToDerivsPar(kinPoseDeriv, kinPoseDeriv);
    kinPose = kinPoseDeriv.m_kinPoseD1.value();
  }
}


// *******************************************************************************************************************************************************
//   Implementation of special linear reparametrization: parameter (e.g. wayAll or curvePar) to sub parameters (e.g. wayPos, wayOri, wayAdd, curvePar)
// *******************************************************************************************************************************************************

void GeometryHandler::convDerivsParSubToDerivsPar(const cmd::KinPoseDerivs& kinPoseDerivsParSub, cmd::KinPoseDerivs& kinPoseDerivsPar)
{
  kinPoseDerivsPar = kinPoseDerivsParSub;
  if (kinPoseDerivsPar.m_kinPoseD1)
  {
    kinPoseDerivsPar.m_kinPoseD1.value().m_pose.m_pos *= m_factorGeoToPosSubGeo;
    kinPoseDerivsPar.m_kinPoseD1.value().m_pose.m_ori.vec() *= m_factorGeoToOriSubGeo;
    for (size_t idx = 0u; idx < MAX_AXES_PER_KIN; ++idx)
    {
      kinPoseDerivsPar.m_kinPoseD1.value().m_axes[idx] *= m_factorGeoToAddAxesSubGeo;
    }
  }

  if (kinPoseDerivsPar.m_kinPoseD2)
  {
    kinPoseDerivsPar.m_kinPoseD2.value().m_pose.m_pos *= POW2(m_factorGeoToPosSubGeo);
    kinPoseDerivsPar.m_kinPoseD2.value().m_pose.m_ori.vec() *= POW2(m_factorGeoToOriSubGeo);
    for (size_t idx = 0u; idx < MAX_AXES_PER_KIN; ++idx)
    {
      kinPoseDerivsPar.m_kinPoseD2.value().m_axes[idx] *= POW2(m_factorGeoToAddAxesSubGeo);
    }
  }

  if (kinPoseDerivsPar.m_kinPoseD3)
  {
    kinPoseDerivsPar.m_kinPoseD3.value().m_pose.m_pos *= POW3(m_factorGeoToPosSubGeo);
    kinPoseDerivsPar.m_kinPoseD3.value().m_pose.m_ori.vec() *= POW3(m_factorGeoToOriSubGeo);
    for (size_t idx = 0u; idx < MAX_AXES_PER_KIN; ++idx)
    {
      kinPoseDerivsPar.m_kinPoseD3.value().m_axes[idx] *= POW3(m_factorGeoToAddAxesSubGeo);
    }
  }
}

double GeometryHandler::getParSubPosByPar(double par)
{
  return par * m_factorGeoToPosSubGeo;
}

double GeometryHandler::getParSubOriByPar(double par)
{
  return par * m_factorGeoToOriSubGeo;
}

double GeometryHandler::getParSubAddAxesByPar(double par)
{
  return par * m_factorGeoToAddAxesSubGeo;
}
