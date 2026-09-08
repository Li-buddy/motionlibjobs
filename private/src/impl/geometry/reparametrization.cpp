
/// @file
///
/// @brief This file is part of the motion library and implements the reparametrization between two common parameter par1 and par2 and its derivatives.
///
/// Details at <a href="https://inside-docupedia.bosch.com/confluence/x/fTkqsQ">https://inside-docupedia.bosch.com/confluence/x/fTkqsQ</a>
///
/// SPDX-FileCopyrightText: Copyright (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/geometry/reparametrization.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/math/common/math_basic.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::geo;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------
namespace motion::core::geo
{
  const static size_t SIZE_REPARAM_TABLE = 1000;
}

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------


::motion::core::job::JobResult Reparametrization::init(const double par1Max, const cmd::KinPoseInfo& kinPoseInfo, const double rotToLinConv, const GeoKinPoseDerivFunc& kinPoseFunc)
{

  // init members
  m_par2Max = 0.0;
  m_par1Max = par1Max;
  m_kinPoseInfo = kinPoseInfo;
  m_rotToLinConv = rotToLinConv;
  m_reparamTable.clear();
  m_reparamTable.reserve(SIZE_REPARAM_TABLE);
  m_reparamTable.push_back({0.0, 0.0});
  m_flagIsLin = false;

  // init locals
  double par1Delta = (par1Max / (SIZE_REPARAM_TABLE-1));
  double par1Loc {};
  double par2Loc {};
  cmd::KinPose kinPoseCur {};
  cmd::KinPose kinPosePrev {};
  kinPoseFunc(par1Loc, math::DerivOrder::DER_0, kinPosePrev);

  // check for linear reparametrization
  job::JobResult jobRes = checkLinRepara(kinPoseFunc);
  if (m_flagIsLin || job::jobStatusFailed(jobRes))
  {
    return jobRes;
  }

  // generate reparam table
  for (size_t i = 1; i < SIZE_REPARAM_TABLE; i++)
  {
    par1Loc = i * par1Delta;
    kinPoseFunc(par1Loc, math::DerivOrder::DER_0, kinPoseCur);
    par2Loc += kinPoseDistance(kinPosePrev, kinPoseCur, kinPoseInfo, rotToLinConv);
    if (par2Loc == 0.0)
    {
      // if we have no length for par2 at the first step, we will have no length for par2 at all
      return job::JobResult::ERR_PATH_LENGTH_ZERO;
    }
    m_reparamTable.push_back({par1Loc, par2Loc});
    kinPosePrev = kinPoseCur;
  }

  // set member values
  m_par2Max = par2Loc;
  m_maxTableIdx = m_reparamTable.size() - 1;

  return job::JobResult::STS_OK;
}

void Reparametrization::initLinearRepametrizationManually(const double par1Max, const double par2Max, const cmd::KinPoseInfo& kinPoseInfo, const double rotToLinConv)
{
  m_par1Max = par1Max;
  m_par2Max = par2Max;
  m_kinPoseInfo = kinPoseInfo;
  m_rotToLinConv = rotToLinConv;
  m_flagIsLin = true;

  m_reparamTable.clear();
  m_reparamTable.reserve(SIZE_REPARAM_TABLE);
  m_reparamTable.push_back({0.0, 0.0});
  m_reparamTable.push_back({m_par1Max, m_par2Max});
  m_maxTableIdx = 1;
}

double Reparametrization::getPar2ByPar1(double par1) const
{
  if (m_flagIsLin)
  {
    // we have a linear reparametrization -> shorten the calculation
    return par1 * (m_par2Max / m_par1Max);
  }

  // no data has been prepared yet, just return zero
  if (m_reparamTable.size() < 2)
  {
    return 0.0;
  }

  // check for invalid parameter and return table limits
  if (par1 <= m_reparamTable[0].m_par1)
  {
    return m_reparamTable[0].m_par2;
  }
  if (m_reparamTable[m_maxTableIdx].m_par1<= par1)
  {
    return m_reparamTable[m_maxTableIdx].m_par2;
  }

  // do index estimation
  size_t idx = (size_t)(par1 * m_maxTableIdx / m_par1Max);
  size_t hi = std::min(idx + 1, m_maxTableIdx);
  size_t lo = idx; // idx is already rounded down

  // handle special case
  if (lo == hi)
  {
    return m_reparamTable[hi].m_par2;
  }

  // handle normal case

  //                                par2[hi]
  //  |                 par2           x
  //  |  par2[lo]        +
  //  |     x
  //  |
  //  |_____|____________|_____________|_____
  //   par1[lo]        par1         par1[hi]

  // do linear interpolation to get par2
  //
  //         (par2[hi] - par2[lo])
  // par2 =  --------------------- * ( par1 - par1[lo] ) + par2[lo]
  //         (par1[hi] - par1[lo])


  const double par1hi = m_reparamTable[hi].m_par1;
  const double par1lo = m_reparamTable[lo].m_par1;
  const double par2hi = m_reparamTable[hi].m_par2;
  const double par2lo = m_reparamTable[lo].m_par2;
  return (par2hi - par2lo) / (par1hi - par1lo) * (par1 - par1lo) + par2lo;

}

double Reparametrization::getPar1ByPar2(double par2) const
{
  if (m_flagIsLin)
  {
    // we have a linear reparametrization -> shorten the calculation
    return par2 * (m_par1Max / m_par2Max);
  }

  // no data has been prepared yet, just return zero
  if (m_reparamTable.size() < 2)
  {
    return 0.0;
  }

  // check for invalid parameter and return table limits
  if (par2 <= m_reparamTable[0].m_par2)
  {
    return m_reparamTable[0].m_par1;
  }
  if (m_reparamTable[m_maxTableIdx].m_par2 <= par2)
  {
    return m_reparamTable[m_maxTableIdx].m_par1;
  }


  size_t lo = 0;
  size_t hi = m_maxTableIdx;

  while ((hi - lo) > 1)
  {
    size_t idx = (size_t)((hi + lo) / 2);

    if (m_reparamTable[idx].m_par2 > par2)
    {
      hi = idx;
    }
    else
    {
      lo = idx;
    }
  }


  //                                par1[hi]
  //  |                 par1           x
  //  |  par1[lo]        +
  //  |     x
  //  |
  //  |_____|____________|_____________|_____
  //   par2[lo]        par2         par2[hi]

  // do linear interpolation to get par1
  //
  //         (par1[hi] - par1[lo])
  // par1 =  --------------------- * ( par2 - par2[lo] ) + par1[lo]
  //         (par2[hi] - par2[lo])


  const double par1hi = m_reparamTable[hi].m_par1;
  const double par1lo = m_reparamTable[lo].m_par1;
  const double par2hi = m_reparamTable[hi].m_par2;
  const double par2lo = m_reparamTable[lo].m_par2;
  return (lo != hi) ? (par1hi - par1lo) / (par2hi - par2lo) * (par2 - par2lo) + par1lo : m_reparamTable[hi].m_par1;

}


::motion::core::job::JobResult Reparametrization::convDerivsPar1ToDerivsPar2(const cmd::KinPoseDerivs& kinPoseDerivsPar1, cmd::KinPoseDerivs& kinPoseDerivsPar2) const
{
  // optional data for faster calculations
  CalcData calcData {};

  // **********
  //  DERIV 1
  // **********
  if (!kinPoseDerivsPar1.m_kinPoseD1)
  {
    return job::JobResult::ERR_INVALID_PARAMETER; // no 1st deriv is given --> we are done
  }

  double deriv1Par1AccordPar2 {};

  if (m_flagIsLin)
  {
    // we have a linear reparametrization -> shorten the calculation
    kinPoseDerivsPar2.m_kinPoseD1 = geo::scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD1.value(), (m_par1Max / m_par2Max));
  }
  else
  {
    // dr/dpar1 --> dr/dpar2 = dr/dpar1 * dpar1/dpar2
    job::JobResult res = calcDerivPar1AccordPar2(math::DerivOrder::DER_1, deriv1Par1AccordPar2, kinPoseDerivsPar1, calcData); // dpar1/dpar2
    if (jobStatusFailed(res))
    {
      double norm = geo::kinPoseDerivNorm(kinPoseDerivsPar1.m_kinPoseD1.value(), m_kinPoseInfo, m_rotToLinConv);
      if (norm < STD_GEO_EPS && res == job::JobResult::ERR_FPU_DIV_BY_ZERO)
      {
        kinPoseDerivsPar2 = kinPoseDerivsPar1;
        return job::JobResult::STS_OK;
      }
      else
      {
        return res;
      }
    }

    kinPoseDerivsPar2.m_kinPoseD1 = scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD1.value(), deriv1Par1AccordPar2); // dr/dpar2
  }


  // **********
  //  DERIV 2
  // **********
  if (!kinPoseDerivsPar1.m_kinPoseD2)
  {
    return job::JobResult::STS_OK; // no 2nd deriv is given --> we are done
  }

  double deriv2Par1AccordPar2 {};

  if (m_flagIsLin)
  {
    // we have a linear reparametrization -> shorten the calculation
    kinPoseDerivsPar2.m_kinPoseD2 = geo::scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD2.value(), POW2(m_par1Max / m_par2Max));
  }
  else
  {
    // d²r/dpar1² --> d²r/dpar2² = d²r/dpar1² * (dpar1/dpar2)² + dr/dpar1 * d²par1/dpar2²
    job::JobResult res = calcDerivPar1AccordPar2(math::DerivOrder::DER_2, deriv2Par1AccordPar2, kinPoseDerivsPar1, calcData); // d²par1/dpar2²
    if (jobStatusFailed(res))
    {
      return res;
    }

    cmd::KinPose kinPoseSum1 = scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD2.value(), POW2(deriv1Par1AccordPar2));  // d²r/dpar1² * (dpar1/dpar2)²
    cmd::KinPose kinPoseSum2 = scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD1.value(), deriv2Par1AccordPar2);        // dr/dpar1 * d²par1/dpar2²
    kinPoseDerivsPar2.m_kinPoseD2.emplace() = addKinPoseDerivs(kinPoseSum1, kinPoseSum2);                                   // d²r/dpar2²
  }


  // **********
  //  DERIV 3
  // **********
  if (!kinPoseDerivsPar1.m_kinPoseD3)
  {
    return job::JobResult::STS_OK; // no 3rd deriv is given --> we are done
  }

  if (m_flagIsLin)
  {
    // we have a linear reparametrization -> shorten the calculation
    kinPoseDerivsPar2.m_kinPoseD3 = geo::scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD3.value(), POW3(m_par1Max / m_par2Max));
  }
  else
  {
    // d³r/dpar1³ --> d³r/dpar2³ = d³r/dpar1³ * (dpar1/dpar2)³ + 3*d²r/dpar1² * dpar1/dpar2 * d²par1/dpar2² + dr/dpar1 * d³par1/dpar2³
    double deriv3Par1AccordPar2 {};
    job::JobResult res = calcDerivPar1AccordPar2(math::DerivOrder::DER_3, deriv3Par1AccordPar2, kinPoseDerivsPar1, calcData);            // d³par1/dpar2³
    if (jobStatusFailed(res))
    {
      return res;
    }

    cmd::KinPose kinPoseSum1 = scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD3.value(), POW3(deriv1Par1AccordPar2));        // d³r/dpar1³ * (dpar1/dpar2)³
    cmd::KinPose kinPoseTmp = scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD2.value(), 3.0);                        // 3 * d²r/dpar1²
    cmd::KinPose kinPoseSum2 = scalarVectorProdKinPoseDeriv(kinPoseTmp, deriv1Par1AccordPar2 * deriv2Par1AccordPar2);                  // 3 * d²r/dpar1² * dpar1/dpar2 * d²par1/dpar2²
    cmd::KinPose kinPoseSum3 = scalarVectorProdKinPoseDeriv(kinPoseDerivsPar1.m_kinPoseD1.value(), deriv3Par1AccordPar2);      // dr/dpar1 * d³par1/dpar2³

    kinPoseDerivsPar2.m_kinPoseD3.emplace() = addKinPoseDerivs(kinPoseSum1, addKinPoseDerivs(kinPoseSum2, kinPoseSum3));  // d³r/dpar2³
  }

  return job::JobResult::STS_OK;
}



::motion::core::job::JobResult Reparametrization::calcDerivPar2AccordPar1(const math::DerivOrder order, double& derivPar2AccordPar1, const cmd::KinPoseDerivs& kinPoseDerivsPar1, CalcData& calcData) const
{

  // error if no suitable derivation order is given
  bool paramError = !((order == math::DerivOrder::DER_1) || (order == math::DerivOrder::DER_2) || (order == math::DerivOrder::DER_3));

  // error if derivation data for wanted derivation order is not given
  paramError |= (order == math::DerivOrder::DER_2 && !kinPoseDerivsPar1.m_kinPoseD2) || (order == math::DerivOrder::DER_3 && !kinPoseDerivsPar1.m_kinPoseD2);

  if (paramError)
  {
    return job::JobResult::ERR_INVALID_PARAMETER;
  }


  // **********
  //  DERIV 1
  // **********
  // calculate par2'(par1) = |r'(par1)|
  if (!calcData.m_deriv1Par2AccordPar1)
  {
    calcData.m_deriv1Par2AccordPar1 = geo::kinPoseDerivNorm(kinPoseDerivsPar1.m_kinPoseD1.value(), m_kinPoseInfo, m_rotToLinConv);
  }
  const double& deriv1Par2AccordPar1 = calcData.m_deriv1Par2AccordPar1.value();
  if (order == math::DerivOrder::DER_1)
  {
    derivPar2AccordPar1 = deriv1Par2AccordPar1;
    return job::JobResult::STS_OK;
  }

  if (math::isAlmostEqual(deriv1Par2AccordPar1, 0.0))
  {
    return job::JobResult::ERR_FPU_DIV_BY_ZERO;
  }

  // **********
  //  DERIV 2
  // **********
  // calculate par2''(par1) = (r'(par1) * r''(par1)) / par2'(par1)
  if (!calcData.m_deriv2Par2AccordPar1)
  {
    calcData.m_deriv2Par2AccordPar1 = geo::scalarProdKinPoseDerivs(kinPoseDerivsPar1.m_kinPoseD1.value(), kinPoseDerivsPar1.m_kinPoseD2.value(), m_kinPoseInfo, m_rotToLinConv) / deriv1Par2AccordPar1;
  }
  const double& deriv2Par2AccordPar1 = calcData.m_deriv2Par2AccordPar1.value();
  if (order == math::DerivOrder::DER_2)
  {
    derivPar2AccordPar1 = deriv2Par2AccordPar1;
    return job::JobResult::STS_OK;
  }


  // **********
  //  DERIV 3
  // **********
  // calculate par'''(par1) = ((r''(par1) * r''(par1)) + (r'(par1) * r'''(par1)) - par2''(par1)^2) / par2'(par1)

  // step by step
  // 1. calculate (r''(par1) * r''(par1))
  double r2Timesr2 = geo::scalarProdKinPoseDerivs(kinPoseDerivsPar1.m_kinPoseD2.value(), kinPoseDerivsPar1.m_kinPoseD2.value(), m_kinPoseInfo, m_rotToLinConv);

  // 2. calculate (r'(par1) * r'''(par1))
  double r1Timesr3 = geo::scalarProdKinPoseDerivs(kinPoseDerivsPar1.m_kinPoseD1.value(), kinPoseDerivsPar1.m_kinPoseD3.value(), m_kinPoseInfo, m_rotToLinConv);

  // 3. calculate end result
  derivPar2AccordPar1 = (r2Timesr2 + r1Timesr3 - POW2(deriv2Par2AccordPar1)) / deriv1Par2AccordPar1;

  return job::JobResult::STS_OK;
}


::motion::core::job::JobResult Reparametrization::calcDerivPar1AccordPar2(const math::DerivOrder order, double& derivPar1AccordPar2, const cmd::KinPoseDerivs& kinPoseDerivsPar1, CalcData& calcData) const
{

  // error if no suitable derivation order is given
  bool paramError = !((order == math::DerivOrder::DER_1) || (order == math::DerivOrder::DER_2) || (order == math::DerivOrder::DER_3));

  // error if derivation data for wanted derivation order is not given
  paramError |= (order == math::DerivOrder::DER_2 && !kinPoseDerivsPar1.m_kinPoseD2) || (order == math::DerivOrder::DER_3 && !kinPoseDerivsPar1.m_kinPoseD2);

  if (paramError)
  {
    return job::JobResult::ERR_INVALID_PARAMETER;
  }


  // **********
  //  DERIV 1
  // **********
  // calculate par1'(par2) = 1 / par2'(par1)
  double deriv1Par2AccordPar1 {};
  if (!calcData.m_deriv1Par2AccordPar1)
  {
    job::JobResult res = calcDerivPar2AccordPar1(math::DerivOrder::DER_1, deriv1Par2AccordPar1, kinPoseDerivsPar1, calcData);
    if (jobStatusFailed(res))
    {
      return res;
    }
    if (math::isAlmostEqual(deriv1Par2AccordPar1, 0.0))
    {
      return job::JobResult::ERR_FPU_DIV_BY_ZERO;
    }
  }
  else
  {
    deriv1Par2AccordPar1 = calcData.m_deriv1Par2AccordPar1.value();
  }

  if (order == math::DerivOrder::DER_1)
  {
    derivPar1AccordPar2 = 1 / deriv1Par2AccordPar1;
    return job::JobResult::STS_OK;
  }


  // **********
  //  DERIV 2
  // **********
  // calculate par1''(par2) = - par2''(par1)/par2'(w)^3
  double deriv2Par2AccordPar1 {};
  if (!calcData.m_deriv2Par2AccordPar1)
  {
    job::JobResult res = calcDerivPar2AccordPar1(math::DerivOrder::DER_2, deriv2Par2AccordPar1, kinPoseDerivsPar1, calcData);
    if (jobStatusFailed(res))
    {
      return res;
    }
  }
  else
  {
    deriv2Par2AccordPar1 = calcData.m_deriv2Par2AccordPar1.value();
  }
  if (order == math::DerivOrder::DER_2)
  {
    derivPar1AccordPar2 = -deriv2Par2AccordPar1 / POW3(deriv1Par2AccordPar1);
    return job::JobResult::STS_OK;
  }


  // **********
  //  DERIV 3
  // **********
  // calculate par1'''(par2) = (3*par2''(par1)^2 - par2'(par1) * par2'''(par1)) / par2'(par1)^5
  double deriv3Par2AccordPar1 {};
  job::JobResult res = calcDerivPar2AccordPar1(math::DerivOrder::DER_3, deriv3Par2AccordPar1, kinPoseDerivsPar1, calcData);
  if (jobStatusFailed(res))
  {
    return res;
  }

  derivPar1AccordPar2 = (3 * POW2(deriv2Par2AccordPar1) - (deriv1Par2AccordPar1 * deriv3Par2AccordPar1)) / (POW3(deriv1Par2AccordPar1) * POW2(deriv1Par2AccordPar1));
  return job::JobResult::STS_OK;
}

::motion::core::job::JobResult Reparametrization::checkLinRepara(const GeoKinPoseDerivFunc& kinPoseFunc)
{
  // Check for linear reparametrization
  m_flagIsLin = false;

  cmd::KinPoseAndDerivs kPADStart {};
  cmd::KinPoseAndDerivs kPADEnd {};
  cmd::KinPoseAndDerivs kPADMid {};

  kinPoseFunc(0.0, math::DerivOrder::DER_1, kPADStart.m_kinPoseDerivs.m_kinPoseD1.emplace());
  kinPoseFunc(m_par1Max / 2.0, math::DerivOrder::DER_1, kPADMid.m_kinPoseDerivs.m_kinPoseD1.emplace());
  kinPoseFunc(m_par1Max, math::DerivOrder::DER_1, kPADEnd.m_kinPoseDerivs.m_kinPoseD1.emplace());

  double der1NormStart = kinPoseDerivNorm(kPADStart.m_kinPoseDerivs.m_kinPoseD1.value(), m_kinPoseInfo, m_rotToLinConv);
  double der1NormMid = kinPoseDerivNorm(kPADMid.m_kinPoseDerivs.m_kinPoseD1.value(), m_kinPoseInfo, m_rotToLinConv);
  double der1NormEnd = kinPoseDerivNorm(kPADEnd.m_kinPoseDerivs.m_kinPoseD1.value(), m_kinPoseInfo, m_rotToLinConv);

  // check for zero path length - zero first derivative abs for kinPoseInfo participants
  if (math::isEqual(der1NormStart, 0.0, STD_GEO_EPS) || math::isEqual(der1NormMid, 0.0, STD_GEO_EPS) || math::isEqual(der1NormEnd, 0.0, STD_GEO_EPS))
  {
    return job::JobResult::ERR_PATH_LENGTH_ZERO; // todo: werden alle Fälle erkannt?
  }

  // check if first derivative abs is constant overall the path. Check at three sampling points as a substitute.
  if (!(math::isEqual(der1NormStart, der1NormMid, STD_GEO_EPS) && math::isEqual(der1NormMid, der1NormEnd, STD_GEO_EPS)))
  {
    return job::JobResult::STS_OK; // nonlinear
  }

  // We are highly sure that this is a linear reparametrization
  m_flagIsLin = true;

  // Calculate parameter for linear reparametrization
  m_par2Max = der1NormStart * m_par1Max; // kinPoseDistance(kPADStart.m_kinPose, kPADEnd.m_kinPose, m_kinPoseInfo, m_rotToLinConv);
  m_reparamTable.push_back({m_par1Max, m_par2Max});
  m_maxTableIdx = 1;

  return job::JobResult::STS_OK;
}
