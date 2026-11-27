// ---------------------------------------------------------------------------
//
//! @file       path_constrains.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the the path constrains for the raw ipo for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "path_constrains.h"
#include "motion/common/debug_trace.h"
#include "motion/common/diagnosis/motion_core_detailed_diag.h"
#include "motion/jobs/interface/i_geometry_read_sdk_full.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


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

bool PathConstrains::init(const GeoFunct& geoFunct, const::motion::core::cmd::KinAxsCfgT& axisConfig, const cmd::DynamicLimitsT* axisDynFact, ::motion::core::ipo::ZoneLimits& pathLimits,
                          double accRadialLim, bool suppressRawIpoACS, ITrajectoryHelper* trjHelper, IGeometryRead* geoRead, std::uint32_t mainDiag, dia::IDia* diagnosis)
{
  m_pathLimits = &pathLimits;
  m_trjHelper = trjHelper;
  m_geoRead = geoRead;

  m_velFactor = (axisDynFact && axisDynFact->m_vel > 0) ? axisDynFact->m_vel : 1.0;
  m_accFactor = (axisDynFact && axisDynFact->m_acc > 0) ? axisDynFact->m_acc : 1.0;
  m_decFactor = (axisDynFact && axisDynFact->m_dec > 0) ? axisDynFact->m_dec : 1.0;
  m_jrkAccFactor = (axisDynFact && axisDynFact->m_jrkAcc > 0) ? axisDynFact->m_jrkAcc : 1.0;
  m_jrkDecFactor = (axisDynFact && axisDynFact->m_jrkDec > 0) ? axisDynFact->m_jrkDec : 1.0;
  m_accRadialLim = accRadialLim;
  m_suppressRawIpoACS = suppressRawIpoACS;

  return init(geoFunct, axisConfig, trjHelper->getTotalWay(), mainDiag, diagnosis);
}

bool PathConstrains::init(const GeoFunct& geoFunct, const::motion::core::cmd::KinAxsCfgT& axisConfig, double totalWay, std::uint32_t mainDiag, dia::IDia* diagnosis)
{
  m_axisConfig = &axisConfig;
  m_totalWay = totalWay;
  m_mainDiag = mainDiag;
  m_diagnosis = diagnosis;

  // Recognize and use only the active (configured) axes for the module and its calculations
  m_axsToCheck.clear();
  std::array<double, MAX_AXES_PER_KIN> axsModulo {{0.0}};
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (axisConfig.m_axsCfg[i])
    {
      m_axsToCheck.push_back(i);
      axsModulo[i] = axisConfig.m_axsCfg[i]->getAxisModulo() ? axisConfig.m_axsCfg[i]->getAxisModuloValue() : 0.0;
    }
  }
  geo::KinPoseGenFunct kinPoseGenFunct = [geoFunct](double way, ::motion::core::cmd::KinPose& kinPose, std::optional<::motion::core::cmd::PoseT>& poseMCS) -> bool
  {
    JobResult res = geoFunct(way, kinPose, poseMCS);
    return jobStatusSucceeded(res);
    };
  return geo::geoStatusSucceeded(m_kinPoseDeriv->init(kinPoseGenFunct, totalWay, m_axsToCheck, axsModulo));
}

bool PathConstrains::calculate(double way, SinglePointData& data)
{
  if (way < 0.0 || way > m_totalWay)
  {
    // we are outside the definition range of the command
    if (way < -EPS_WAY_OUTSIDE_CMD || way > (m_totalWay + EPS_WAY_OUTSIDE_CMD))
    {
      // no guarantee can be given for ways outside the definition range of the command, therefore it is canceled here
      MOTION_CORE_TRACE_ERROR("RawIpoIVAJ: A request is rejected to calculate the path constraints for a position on the path (%0.5f m) outside the command [0.0 m, %0.5f m].", way, m_totalWay);
      return false;
    }
    // very small overruns are pulled exactly to the limits
    way = (way < 0.0) ? 0.0 : m_totalWay;
  }

  // auxiliary variable: maximum possible achievable velocity in the command
  data.m_maxVel = m_trjHelper->getVel(way);

  // initialize the path constrains with the commanded path limits (will be reduced later)
  data.m_pathConstrains.m_velMax = m_pathLimits->m_velMax;
  data.m_pathConstrains.m_accMax = m_pathLimits->m_accMax;
  data.m_pathConstrains.m_decMax = m_pathLimits->m_decMax;
  data.m_pathConstrains.m_jrkAccMax = m_pathLimits->m_jrkAccMax;
  data.m_pathConstrains.m_jrkDecMax = m_pathLimits->m_jrkDecMax;
  // when the axis related part is suppressed, we have no relation between the axes and the kinematics;
  // in this case the additional limits are derived from the path limits (instead of the axis configuration)
  data.m_pathConstrains.m_addLimits.m_decMaxAxsCfg = m_suppressRawIpoACS ? m_pathLimits->m_decMax : ipo::STD_MAX_PATH_ACCELERATION_VAL;
  data.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg = m_suppressRawIpoACS ? m_pathLimits->m_jrkDecMax : ipo::STD_MAX_JERK_VAL;

  // Calculate velMax out of radial acceleration limit
  double velMaxAccRadial = getVelMaxFromAccRadial(way, data.m_pathGeoData);
  data.m_pathConstrains.m_velMax = std::min(data.m_pathConstrains.m_velMax, velMaxAccRadial);


  if (!m_suppressRawIpoACS)
  {
    // Calculate the axes derivatives of all axes necessary for the geometry.
    if (!calcAllAxesPositionsAndDerivatives(way, data.m_axisGeoData))
    {
      return false;
    }

    // Calculate the velocity path constraint
    calcVelPathConstraints(data);

    // Calculate the acceleration and deceleration path constraint
    calcAccPathConstraints(data);

    // Calculate the jerk(acc) and jerk(dec) path constraint
    calcJrkPathConstraints(data);
  }

  return true;
}

void PathConstrains::setAxisConfig(const ::motion::core::cmd::KinAxsCfgT& axisConfig)
{
  m_axisConfig = &axisConfig;
}

bool PathConstrains::calcAllAxesPositionsAndDerivatives(double way, AxsGeoData& axesData)
{
  geo::AxsGeoData axsDataGeo {};
  std::optional<::motion::core::cmd::PoseT> poseMCS;
  geo::GeoResult res = m_kinPoseDeriv->calcKinPoseAndDerivs(way, axsDataGeo, poseMCS);
  for (size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    axesData.m_data[i].axisPos = axsDataGeo[i].axisPos;
    axesData.m_data[i].axisDer[0] = axsDataGeo[i].axisDer[0];
    axesData.m_data[i].axisDer[1] = axsDataGeo[i].axisDer[1];
    axesData.m_data[i].axisDer[2] = axsDataGeo[i].axisDer[2];
  }
  if (geo::geoStatusFailed(res))
  {
    if (m_diagnosis)
    {
      // this method is called from the raw ipo and the continuous motion function -> therefore, we have to use the given (in init) main diagnosis code
      if (poseMCS)
      {
        m_diagnosis->setDiagCode(m_mainDiag, motion::core::DETAILED_DIAG_JOINT_TRAFO_POS_LIMIT_EXCEEDED, __FILE__, __FUNCTION__, __LINE__);
        m_diagnosis->setDescriptionFmt("MCS Pos (%g, %g, %g); Ori (%g, %g, %g, %g)",
                                       poseMCS->m_pos.x(), poseMCS->m_pos.y(), poseMCS->m_pos.z(),
                                       poseMCS->m_ori.x(), poseMCS->m_ori.y(), poseMCS->m_ori.z(), poseMCS->m_ori.w());
        return false;
      }
      m_diagnosis->setDiagCode(m_mainDiag, motion::core::DETAILED_DIAG_MATH_ERROR, __FILE__, __FUNCTION__, __LINE__);
      m_diagnosis->setDescription("");  // don't add any more info (because we don't have any)
    }
    return false;
  }
  return true;
}

void PathConstrains::calcVelPathConstraints(SinglePointData& data)
{
  double velMax = data.m_pathConstrains.m_velMax;

  /* --------------------------------------------
    Calculate velMax out of max axis velocity
  --------------------------------------------- */
  double velMaxAxsVel = ::motion::core::math::DBL_INF;
  for (size_t i : m_axsToCheck)
  {
    if (data.m_axisGeoData.m_data[i].axisDer[0] > ::motion::core::math::DBL_EQL_EPS)
    {
      velMaxAxsVel = std::min(velMaxAxsVel, m_axisConfig->m_axsCfg[i]->getLimVelPos() * m_velFactor / data.m_axisGeoData.m_data[i].axisDer[0]);
    }
    else if (data.m_axisGeoData.m_data[i].axisDer[0] < -::motion::core::math::DBL_EQL_EPS)
    {
      velMaxAxsVel = std::min(velMaxAxsVel, -m_axisConfig->m_axsCfg[i]->getLimVelNeg() * m_velFactor / data.m_axisGeoData.m_data[i].axisDer[0]);
    }
  }
  velMax = std::min(velMax, velMaxAxsVel);

  /* --------------------------------------------
  Calculate velMax out of max axis acceleration and deceleration
--------------------------------------------- */
  double velMaxAxsAcc = ::motion::core::math::DBL_INF;
  for (size_t i : m_axsToCheck)
  {
    if (fabs(data.m_axisGeoData.m_data[i].axisDer[1]) > ::motion::core::math::DBL_EQL_EPS)
    {
      double axsAcc = std::min(m_axisConfig->m_axsCfg[i]->getLimAcc() * m_accFactor, m_axisConfig->m_axsCfg[i]->getLimDec() * m_decFactor);
      velMaxAxsAcc = std::min(velMaxAxsAcc, axsAcc / fabs(data.m_axisGeoData.m_data[i].axisDer[1]));
    }
  }
  velMaxAxsAcc = sqrt(velMaxAxsAcc);
  velMax = std::min(velMax, velMaxAxsAcc);

  /* --------------------------------------------
  Calculate velMax out of max axis jerk(acc) and jerk(dec)
  --------------------------------------------- */
  double velMaxAxsJrk = ::motion::core::math::DBL_INF;
  for (size_t i : m_axsToCheck)
  {
    double axsJrk = std::min(m_axisConfig->m_axsCfg[i]->getLimJerkAcc() * m_jrkAccFactor, m_axisConfig->m_axsCfg[i]->getLimJerkDec() * m_jrkDecFactor);
    if (axsJrk != 0.0)
    {
      // axis jerk limitation is desired  for this axis!
      if (fabs(data.m_axisGeoData.m_data[i].axisDer[2]) > ::motion::core::math::DBL_EQL_EPS)
      {
        velMaxAxsJrk = std::min(velMaxAxsJrk, axsJrk / fabs(data.m_axisGeoData.m_data[i].axisDer[2]));
      }
    }
  }
  velMaxAxsJrk = cbrt(velMaxAxsJrk);
  velMax = std::min(velMax, velMaxAxsJrk);

  data.m_pathConstrains.m_velMax = velMax;
}


void PathConstrains::calcAccPathConstraints(SinglePointData& data)
{
  double accMax = data.m_pathConstrains.m_accMax;
  double decMax = data.m_pathConstrains.m_decMax;

  /* --------------------------------------------
    Calculate accMax and decMax out of max axis acceleration and deceleration
  --------------------------------------------- */
  double accMaxAxsAcc = ::motion::core::math::DBL_INF;
  double decMaxAxsDec = ::motion::core::math::DBL_INF;
  for (size_t i : m_axsToCheck)
  {
    if (fabs(data.m_axisGeoData.m_data[i].axisDer[0]) > ::motion::core::math::DBL_EQL_EPS)
    {
      accMaxAxsAcc = std::min(accMaxAxsAcc, m_axisConfig->m_axsCfg[i]->getLimAcc() * m_accFactor / fabs(data.m_axisGeoData.m_data[i].axisDer[0]));
      decMaxAxsDec = std::min(decMaxAxsDec, m_axisConfig->m_axsCfg[i]->getLimDec() * m_decFactor / fabs(data.m_axisGeoData.m_data[i].axisDer[0]));
    }
  }
  accMax = std::min(accMax, accMaxAxsAcc);
  decMax = std::min(decMax, decMaxAxsDec);

  data.m_pathConstrains.m_accMax = accMax;
  data.m_pathConstrains.m_decMax = decMax;
  data.m_pathConstrains.m_addLimits.m_decMaxAxsCfg = decMaxAxsDec;
}

void PathConstrains::calcJrkPathConstraints(SinglePointData& data)
{
  double jrkAccMax = data.m_pathConstrains.m_jrkAccMax;
  double jrkDecMax = data.m_pathConstrains.m_jrkDecMax;

  /* --------------------------------------------
    Calculate accMax and decMax out of max axis acceleration and deceleration
  --------------------------------------------- */
  double jrkAccMaxAxsJrkAcc = ::motion::core::math::DBL_INF;
  double jrkDecMaxAxsJrkDec = ::motion::core::math::DBL_INF;
  for (size_t i : m_axsToCheck)
  {
    if (fabs(data.m_axisGeoData.m_data[i].axisDer[0]) > ::motion::core::math::DBL_EQL_EPS)
    {
      if (m_axisConfig->m_axsCfg[i]->getLimJerkAcc() != 0.0)
      {
        // axis jerkAcc limitation is desired  for this axis!
        jrkAccMaxAxsJrkAcc = std::min(jrkAccMaxAxsJrkAcc, m_axisConfig->m_axsCfg[i]->getLimJerkAcc() * m_jrkAccFactor / fabs(data.m_axisGeoData.m_data[i].axisDer[0]));
      }
      if (m_axisConfig->m_axsCfg[i]->getLimJerkDec() != 0.0)
      {
        // axis jerkDec limitation is desired  for this axis!
        jrkDecMaxAxsJrkDec = std::min(jrkDecMaxAxsJrkDec, m_axisConfig->m_axsCfg[i]->getLimJerkDec() * m_jrkDecFactor / fabs(data.m_axisGeoData.m_data[i].axisDer[0]));
      }
    }
  }
  jrkAccMax = std::min(jrkAccMax, jrkAccMaxAxsJrkAcc);
  jrkDecMax = std::min(jrkDecMax, jrkDecMaxAxsJrkDec);

  data.m_pathConstrains.m_jrkAccMax = jrkAccMax;
  data.m_pathConstrains.m_jrkDecMax = jrkDecMax;
  data.m_pathConstrains.m_addLimits.m_jrkDecMaxAxsCfg = jrkDecMaxAxsJrkDec;
}

double PathConstrains::getVelMaxFromAccRadial(double wayIpo, PathGeoData& pathGeoData)
{
  pathGeoData.m_valid = false;
  if (m_accRadialLim < ipo::STD_IPO_EPS_ACC || !m_geoRead)
  {
    return ipo::STD_MAX_PATH_VELOCITY_VAL;
  }
  cmd::KinPose kinPoseD1 {};
  cmd::KinPose kinPoseD2 {};
  m_geoRead->getGeoDerivFromIpoParam(wayIpo, kinPoseD1, math::DerivOrder::DER_1);
  m_geoRead->getGeoDerivFromIpoParam(wayIpo, kinPoseD2, math::DerivOrder::DER_2);

  // ddX_Rad = X''(s) * v^2; ddY_Rad = Y''(s) * v^2; ddZ_Rad = Z''(s) * v^2
  // a_Radial = sqrt(ddX_Rad^2 + ddY_Rad^2 + ddZ_Rad^2)
  // v_max^2 = a_RadLim / sqrt(X''(s)^2 + Y''(s)^2 + Z''(s)^2)
  const double posD2Norm = kinPoseD2.m_pose.m_pos.norm();

  // store tangent and curvature for the zone refinement (arc length parametrization: curvature = |P''(s)|)
  pathGeoData.m_tangent = kinPoseD1.m_pose.m_pos;
  pathGeoData.m_curvature = posD2Norm;
  pathGeoData.m_valid = true;

  if (posD2Norm <= std::numeric_limits<double>::epsilon())
  {
    // straight path segment -> no radial acceleration -> no limitation
    return ipo::STD_MAX_PATH_VELOCITY_VAL;
  }

  return std::sqrt(m_accRadialLim / posD2Norm);
}
