// ---------------------------------------------------------------------------
//
//! @file       zone_refinement.cpp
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
//! This file is part of the motion library and implements the the zone refinement for the raw ipo for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "zone_refinement.h"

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

void ZoneRefinement::init(const::motion::core::cmd::KinAxsCfgT& axisConfig)
{
  m_axsToCheck.clear();
  for (std::size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    if (axisConfig.m_axsCfg[i])
    {
      m_axsToCheck.push_back(i);
    }
  }
}


FindWaySplitResult ZoneRefinement::checkZeroCrossing(double wayStart, double wayEnd, const ZoneData& zone, double& waySplit)
{
  waySplit = 0.0;
  double dWay = wayEnd - wayStart;
  const double minDiff2Bnd = 0.5 * MIN_ZONE_DWAY; // smallest distance to zone boundary for waySplit
  for (size_t i : m_axsToCheck)
  {
    const double startAxisDer[2] = { zone.m_start.m_axisGeoData.m_data[i].axisDer[0],zone.m_start.m_axisGeoData.m_data[i].axisDer[1] };
    const double endAxisDer[2]   = { zone.m_end.m_axisGeoData.m_data[i].axisDer[0],zone.m_end.m_axisGeoData.m_data[i].axisDer[1] };
    const double startAxisDerAbs[2] = { fabs(startAxisDer[0]), fabs(startAxisDer[1]) };
    const double endAxisDerAbs[2] = { fabs(endAxisDer[0]), fabs(endAxisDer[1]) };

    if (((startAxisDer[0] * endAxisDer[0]) < 0.0) && (startAxisDerAbs[0] > EPS_DERIVATE) && (endAxisDerAbs[0] > EPS_DERIVATE))
    {
      double pos = (startAxisDerAbs[0] / (startAxisDerAbs[0] + endAxisDerAbs[0])) * dWay;
      waySplit = wayStart + std::max(minDiff2Bnd, std::min(pos, dWay - minDiff2Bnd));
      return FindWaySplitResult::SPLIT_REQUIRED;
    }

    if (((startAxisDer[1] * endAxisDer[1]) < 0.0) && (startAxisDerAbs[1] > EPS_DERIVATE) && (endAxisDerAbs[1] > EPS_DERIVATE))
    {
      double pos = (startAxisDerAbs[1] / (startAxisDerAbs[1] + endAxisDerAbs[1])) * dWay;
      waySplit = wayStart + std::max(minDiff2Bnd, std::min(pos, dWay - minDiff2Bnd));
      return FindWaySplitResult::SPLIT_REQUIRED;
    }
  }
  return FindWaySplitResult::NO_SPLIT_REQUIRED;
}

FindWaySplitResult ZoneRefinement::checkByTaylorExpansion(double wayStart, double wayEnd, const ZoneData& zone, double& waySplit)
{
  waySplit = 0.0;
  double dWay = wayEnd - wayStart;
  double dWaySquare = dWay * dWay;
  for (size_t i : m_axsToCheck)
  {
    const double startAxisPosAndDer[3] = { zone.m_start.m_axisGeoData.m_data[i].axisPos, zone.m_start.m_axisGeoData.m_data[i].axisDer[0],zone.m_start.m_axisGeoData.m_data[i].axisDer[1] };
    const double endAxisPosAndDer[3] = { zone.m_end.m_axisGeoData.m_data[i].axisPos, zone.m_end.m_axisGeoData.m_data[i].axisDer[0],zone.m_end.m_axisGeoData.m_data[i].axisDer[1] };

    if ((fabs(startAxisPosAndDer[1]) > EPS_DERIVATE) || (fabs(startAxisPosAndDer[2]) > EPS_DERIVATE))
    {
      double endAxisTaylor = startAxisPosAndDer[0] + startAxisPosAndDer[1] * dWay + 0.5 * startAxisPosAndDer[2] * dWaySquare;
      if (fabs(endAxisTaylor - endAxisPosAndDer[0]) > DIFFER_POS_DERIVATE * dWay || (fabs(startAxisPosAndDer[1] * dWay) <= fabs(0.5 * startAxisPosAndDer[2] * dWaySquare)))
      {
        waySplit = (wayStart + wayEnd) * 0.5;
        return FindWaySplitResult::SPLIT_REQUIRED;
      }
    }
    if ((fabs(endAxisPosAndDer[1]) > EPS_DERIVATE) || (fabs(endAxisPosAndDer[2]) > EPS_DERIVATE))
    {
      double startAxisTaylor = endAxisPosAndDer[0] - endAxisPosAndDer[1] * dWay + 0.5 * endAxisPosAndDer[2] * dWaySquare;
      if (fabs(startAxisTaylor - startAxisPosAndDer[0]) > DIFFER_POS_DERIVATE * dWay || (fabs(endAxisPosAndDer[1] * dWay) <= fabs(0.5 * endAxisPosAndDer[2] * dWaySquare)))
      {
        waySplit = (wayStart + wayEnd) * 0.5;
        return FindWaySplitResult::SPLIT_REQUIRED;
      }
    }
  }
  return FindWaySplitResult::NO_SPLIT_REQUIRED;
}

bool ZoneRefinement::checkDifferenceByEps(double startVal, double endVal, double eps)
{
  double dVal = fabs(startVal - endVal);
  return (dVal <= eps * std::max(fabs(startVal), fabs(endVal)));
}

FindWaySplitResult ZoneRefinement::findWaySplit(double wayStart, double wayEnd, const ZoneData& zone, double& waySplit)
{

  if (fabs(wayEnd - wayStart) < MIN_ZONE_DWAY + EPS_MIN_ZONE_DWAY)
  {
    return FindWaySplitResult::NO_SPLIT_REQUIRED;
  }

  if (!checkDifferenceByEps(zone.m_start.m_pathConstrains.m_velMax, zone.m_end.m_pathConstrains.m_velMax, DIFFER_VEL_START_END))
  {
    waySplit = (wayStart + wayEnd) * 0.5;
    return FindWaySplitResult::SPLIT_REQUIRED;
  }

  if (!checkDifferenceByEps(zone.m_start.m_pathConstrains.m_accMax, zone.m_end.m_pathConstrains.m_accMax, DIFFER_ACC_START_END))
  {
    waySplit = (wayStart + wayEnd) * 0.5;
    return FindWaySplitResult::SPLIT_REQUIRED;
  }

  if (!checkDifferenceByEps(zone.m_start.m_pathConstrains.m_decMax, zone.m_end.m_pathConstrains.m_decMax, DIFFER_ACC_START_END))
  {
    waySplit = (wayStart + wayEnd) * 0.5;
    return FindWaySplitResult::SPLIT_REQUIRED;
  }

  if (!checkDifferenceByEps(zone.m_start.m_pathConstrains.m_jrkAccMax, zone.m_end.m_pathConstrains.m_jrkAccMax, DIFFER_JRK_START_END))
  {
    waySplit = (wayStart + wayEnd) * 0.5;
    return FindWaySplitResult::SPLIT_REQUIRED;
  }

  if (!checkDifferenceByEps(zone.m_start.m_pathConstrains.m_jrkDecMax, zone.m_end.m_pathConstrains.m_jrkDecMax, DIFFER_JRK_START_END))
  {
    waySplit = (wayStart + wayEnd) * 0.5;
    return FindWaySplitResult::SPLIT_REQUIRED;
  }

  //Check derivatives for zero crossings to find extreme values
  if ( checkZeroCrossing(wayStart, wayEnd, zone, waySplit) == FindWaySplitResult::SPLIT_REQUIRED)
  {
    return FindWaySplitResult::SPLIT_REQUIRED;
  }

  //Check if each of the two control points can be represented by the otherand its derivatives
  //It is tried to approximate the one point as good as possible by a tayler expansion of the other point.
  if ( checkByTaylorExpansion(wayStart, wayEnd, zone, waySplit) == FindWaySplitResult::SPLIT_REQUIRED)
  {
    return FindWaySplitResult::SPLIT_REQUIRED;
  }

  return FindWaySplitResult::NO_SPLIT_REQUIRED;
}
