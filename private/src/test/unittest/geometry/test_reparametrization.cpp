#include "stdafx.h"
#include "test_reparametrization.h"

#include "motion/jobs/geometry/reparametrization.h"
#include "mockup_pool/mock_reparametrization.h"

#include "motion/base/defines/constants.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/kinematics/common/kin_basic_types_helper.h"
#include "motion/math/common/math_basic.h"

#include "motion/test/result_helper.h"
#include "motion/kinematics/helper/result_helper_kin.h"
#include "motion/test/string_helper.h"
#include "motion/test/dynamics_helper.h"
#include "motion/base/utility/fpu_helper.h"

REGISTER_TEST(TestReparametrization);
REGISTER_TEST_TO_GROUP(TestReparametrization, JobTest);
REGISTER_TEST_TO_GROUP(TestReparametrization, AutoTest);


using namespace motion::core;

#define POW5(x) (POW4(x) * (x))
#define POW6(x) (POW5(x) * (x))
#define POW7(x) (POW6(x) * (x))

HRESULT TestReparametrization::initTestCases()
{
  cmd::KinPoseInfo kinPoseInfoPosX {{}, {cmd::PosCap::POS_X}, {cmd::OriCap::NO_ORI}};
  cmd::KinPoseInfo kinPoseInfoPos3D {{}, {cmd::PosCap::POS_3D}, {cmd::OriCap::NO_ORI}};
  cmd::KinPoseInfo kinPoseInfoOri3D {{}, {cmd::PosCap::NO_POS}, {cmd::OriCap::ORI_3D}};
  cmd::KinPoseInfo kinPoseInfoAdd {{cmd::AxisInfo::TRAFO_MEMBER, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::TRAFO_META_HINT, cmd::AxisInfo::LIN_AXIS}, {cmd::PosCap::NO_POS}, {cmd::OriCap::NO_ORI}};
  cmd::KinPoseInfo kinPoseInfoAll {{cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS}, {cmd::PosCap::POS_3D}, {cmd::OriCap::ORI_3D}};
  cmd::KinPoseInfo kinPoseInfoPosAdd {{cmd::AxisInfo::NOT_ASSIGNED, cmd::AxisInfo::ROT_AXIS, cmd::AxisInfo::LIN_AXIS}, {cmd::PosCap::POS_3D}, {cmd::OriCap::NO_ORI}};


  geo::GeoKinPoseDerivFunc LinearPosX = [] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    double parMax {1.0};
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_pos.x() = par / parMax * 3.0;
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_pose.m_pos.x() = 3.0 / parMax;
        break;
      default:
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc LinearPos = [] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    double parMax {200.0};
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_pos.x() = 0.2 - par / parMax * 0.4;
        kinPos.m_pose.m_pos.y() = -0.1 + par / parMax * 0.15;
        kinPos.m_pose.m_pos.z() = 10.5 + par / parMax * 0.13;
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_pose.m_pos.x() = -0.4 / parMax;
        kinPos.m_pose.m_pos.y() = 0.15 / parMax;
        kinPos.m_pose.m_pos.z() = 0.13 / parMax;
        break;
      default:
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc LinearPosCircle = [] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    double parMax {1.5};
    double r {0.5};
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_pos.x() = -0.3 - r*cos(par/r);
        kinPos.m_pose.m_pos.y() = 0.6 + r*sin(par/r);
        kinPos.m_pose.m_pos.z() = 5.0 - par / parMax * 2.0;
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_pose.m_pos.x() = sin(par/r);
        kinPos.m_pose.m_pos.y() = cos(par/r);
        kinPos.m_pose.m_pos.z() = -2.0 / parMax;
        break;
      case math::DerivOrder::DER_2:
        kinPos.m_pose.m_pos.x() = cos(par/r)/r;
        kinPos.m_pose.m_pos.y() = -sin(par/r)/r;
        kinPos.m_pose.m_pos.z() = 0.0;
        break;
      case math::DerivOrder::DER_3:
        kinPos.m_pose.m_pos.x() = -sin(par/r)/POW2(r);
        kinPos.m_pose.m_pos.y() = -cos(par/r)/POW2(r);
        kinPos.m_pose.m_pos.z() = 0.0;
        break;
      default:
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc NonlinearPosPoly = [] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_pos.x() = 0.5 + -0.1*par + 0.04*POW2(par) + 0.02*POW3(par) + -0.006*POW4(par);
        kinPos.m_pose.m_pos.y() = -1.6 + 2.0 * par + 0.6 * POW2(par) + 0.7 * POW3(par) + -0.2 * POW4(par);
        kinPos.m_pose.m_pos.z() = 10.5 - 0.5 * par + 0.2 * POW2(par) + 0.8 * POW3(par) + 0.1 * POW4(par);
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_pose.m_pos.x() = -0.1 + 0.08 * par + 0.06 * POW2(par) + -0.024 * POW3(par);
        kinPos.m_pose.m_pos.y() = 2.0 + 1.2 * par + 2.1 * POW2(par) + -0.8 * POW3(par);
        kinPos.m_pose.m_pos.z() = -0.5 + 0.4 * par + 2.4 * POW2(par) + 0.4 * POW3(par);
        break;
      case math::DerivOrder::DER_2:
        kinPos.m_pose.m_pos.x() = 0.08 + 0.12 * par + -0.072 * POW2(par);
        kinPos.m_pose.m_pos.y() = 1.2 + 4.2 * par + -2.4 * POW2(par);
        kinPos.m_pose.m_pos.z() = 0.4 + 4.8 * par + 1.2 * POW2(par);
        break;
      case math::DerivOrder::DER_3:
        kinPos.m_pose.m_pos.x() = 0.12 + -0.144 * par;
        kinPos.m_pose.m_pos.y() = 4.2 + -4.8 * par;
        kinPos.m_pose.m_pos.z() = 4.8 + 2.4 * par;
        break;
      default:
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc linearSlerpOri = [] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    Eigen::Quaterniond oriStart {0.258819045, 0.892998742, 0.089299874, 0.357199497};
    Eigen::Quaterniond oriEnd {0.984807753, 0.052356896, 0.052356896, 0.157070687};
    Eigen::AngleAxisd oriDiffMax {oriStart.conjugate() * oriEnd};
    double parMax = oriDiffMax.angle() * motion::core::math::RAD_TO_DEG;
    Eigen::AngleAxisd oriDiff {par * motion::core::math::DEG_TO_RAD, oriDiffMax.axis()};
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_ori = oriStart * oriDiff;
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_pose.m_ori.w() = 0.0;
        kinPos.m_pose.m_ori.vec() = (parMax > 0) ? oriStart * oriDiffMax.axis() * motion::core::math::DEG_TO_RAD : Eigen::Vector3d(0.0, 0.0, 0.0);
        break;
      default:
        kinPos.m_pose.m_ori = {0.0, 0.0, 0.0, 0.0};
        break;
    }
    return true;
  };

  m_splineIpoForTestCase->prepare({{0.0, math::DerivOrder::DER_0, {0.951056516, 0.191644204, -0.229973045, 0.076657682}}, {0.0, math::DerivOrder::DER_1, {0, 1.25, -5.36, -3.65}}, {0.0, math::DerivOrder::DER_2, {0, 10.56, 24.36, -6.34}},
                                   {1.0, math::DerivOrder::DER_0, {0.382683432, -0.905242344, 0.181048469, -0.036209694}}, {1.0, math::DerivOrder::DER_1, {0, 5.37, 12.67, -3.45}}, {1.0, math::DerivOrder::DER_2, {0, -6.57, 0, 8.43}}}, 1.0);

  geo::GeoKinPoseDerivFunc nonlinearOriBSpline = [&splineIpo = m_splineIpoForTestCase] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    switch (order)
    {
      case math::DerivOrder::DER_0:
        splineIpo->getOri(par, kinPos.m_pose.m_ori);
        break;
      case math::DerivOrder::DER_1:
      {
        cmd::OriAndOriDerivs oriAndDerivs {};
        splineIpo->getOriDeriv(par, math::DerivOrder::DER_1, oriAndDerivs);
        kinPos.m_pose.m_ori = oriAndDerivs.m_oriDerivs.m_oriD1.value();
        break;
      }
      case math::DerivOrder::DER_2:
      {
        cmd::OriAndOriDerivs oriAndDerivs {};
        splineIpo->getOriDeriv(par, math::DerivOrder::DER_2, oriAndDerivs);
        kinPos.m_pose.m_ori = oriAndDerivs.m_oriDerivs.m_oriD2.value();
        break;
      }
      case math::DerivOrder::DER_3:
      {
        cmd::OriAndOriDerivs oriAndDerivs {};
        splineIpo->getOriDeriv(par, math::DerivOrder::DER_3, oriAndDerivs);
        kinPos.m_pose.m_ori = oriAndDerivs.m_oriDerivs.m_oriD3.value();
        break;
      }
      default:
        kinPos.m_pose.m_ori = {0.0, 0.0, 0.0, 0.0};
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc LinearAdd = [] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_axes[0] = 120 + 1500 * par;
        kinPos.m_axes[1] = 20 + 10 * par;
        kinPos.m_axes[2] = -250 - 3000 * par;
        kinPos.m_axes[3] = 0.01 - 0.03 * par;
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_axes[0] = 1500;
        kinPos.m_axes[1] = 10;
        kinPos.m_axes[2] = -3000;
        kinPos.m_axes[3] = -0.03;
        break;
      default:
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc LinearAll = [] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    double parMax {10.0};

    Eigen::Quaterniond oriStart {0.991444861, -0.033153686, -0.116037901, 0.049730529};
    Eigen::Quaterniond oriEnd {0.866025404, 0.440415165, -0.117444044, - 0.205527077};

    Eigen::AngleAxisd oriDiffMax {oriStart.conjugate() * oriEnd};
    double parMaxOri = oriDiffMax.angle() * motion::core::math::RAD_TO_DEG;
    Eigen::AngleAxisd oriDiff {parMaxOri / parMax * par * motion::core::math::DEG_TO_RAD, oriDiffMax.axis()};
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_pos.x() = 0.2 - par / parMax * 0.4;
        kinPos.m_pose.m_pos.y() = -0.1 + par / parMax * 0.15;
        kinPos.m_pose.m_pos.z() = 10.5 + par / parMax * 0.13;

        kinPos.m_pose.m_ori = oriStart * oriDiff;

        kinPos.m_axes[1] = 45 + 50 * par / parMax;
        kinPos.m_axes[2] = 2 - 0.6 * par / parMax;
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_pose.m_pos.x() = - 0.4 / parMax;
        kinPos.m_pose.m_pos.y() = 0.15 / parMax;
        kinPos.m_pose.m_pos.z() = 0.13 / parMax;

        kinPos.m_pose.m_ori.w() = 0.0;
        kinPos.m_pose.m_ori.vec() = (parMax > 0) ? oriStart * oriDiffMax.axis() * (parMaxOri / parMax) * motion::core::math::DEG_TO_RAD : Eigen::Vector3d(0.0, 0.0, 0.0);

        kinPos.m_axes[1] = 50 / parMax;
        kinPos.m_axes[2] = -0.6 / parMax;
        break;
      default:
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc NonlinearAll = [&splineIpo = m_splineIpoForTestCase] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_pos.x() = 0.5 + -0.1 * par + 0.04 * POW2(par) + 0.02 * POW3(par) + -0.006 * POW4(par);
        kinPos.m_pose.m_pos.y() = -1.6 + 2.0 * par + 0.6 * POW2(par) + 0.7 * POW3(par) + -0.2 * POW4(par);
        kinPos.m_pose.m_pos.z() = 10.5 - 0.5 * par + 0.2 * POW2(par) + 0.8 * POW3(par) + 0.1 * POW4(par);

        splineIpo->getOri(par, kinPos.m_pose.m_ori);

        kinPos.m_axes[0] = 10.5 - 0.5 * par + 0.2 * POW2(par) + 0.8 * POW3(par) + 0.1 * POW4(par);
        kinPos.m_axes[1] = -1.6 + 2.0 * par + 0.6 * POW2(par) + 0.7 * POW3(par) + -0.2 * POW4(par);
        break;
      case math::DerivOrder::DER_1:
      {
        kinPos.m_pose.m_pos.x() = -0.1 + 0.08 * par + 0.06 * POW2(par) + -0.024 * POW3(par);
        kinPos.m_pose.m_pos.y() = 2.0 + 1.2 * par + 2.1 * POW2(par) + -0.8 * POW3(par);
        kinPos.m_pose.m_pos.z() = -0.5 + 0.4 * par + 2.4 * POW2(par) + 0.4 * POW3(par);

        cmd::OriAndOriDerivs oriAndDerivs {};
        splineIpo->getOriDeriv(par, math::DerivOrder::DER_1, oriAndDerivs);
        kinPos.m_pose.m_ori = oriAndDerivs.m_oriDerivs.m_oriD1.value();

        kinPos.m_axes[0] = -0.5 + 0.4 * par + 2.4 * POW2(par) + 0.4 * POW3(par);
        kinPos.m_axes[1] = 2.0 + 1.2 * par + 2.1 * POW2(par) + -0.8 * POW3(par);
        break;
      }
      case math::DerivOrder::DER_2:
      {
        kinPos.m_pose.m_pos.x() = 0.08 + 0.12 * par + -0.072 * POW2(par);
        kinPos.m_pose.m_pos.y() = 1.2 + 4.2 * par + -2.4 * POW2(par);
        kinPos.m_pose.m_pos.z() = 0.4 + 4.8 * par + 1.2 * POW2(par);

        cmd::OriAndOriDerivs oriAndDerivs {};
        splineIpo->getOriDeriv(par, math::DerivOrder::DER_2, oriAndDerivs);
        kinPos.m_pose.m_ori = oriAndDerivs.m_oriDerivs.m_oriD2.value();

        kinPos.m_axes[0] = 0.4 + 4.8 * par + 1.2 * POW2(par);
        kinPos.m_axes[1] = 1.2 + 4.2 * par + -2.4 * POW2(par);
        break;
      }
      case math::DerivOrder::DER_3:
      {
        kinPos.m_pose.m_pos.x() = 0.12 + -0.144 * par;
        kinPos.m_pose.m_pos.y() = 4.2 + -4.8 * par;
        kinPos.m_pose.m_pos.z() = 4.8 + 2.4 * par;

        cmd::OriAndOriDerivs oriAndDerivs {};
        splineIpo->getOriDeriv(par, math::DerivOrder::DER_3, oriAndDerivs);
        kinPos.m_pose.m_ori = oriAndDerivs.m_oriDerivs.m_oriD3.value();

        kinPos.m_axes[0] = 4.8 + 2.4 * par;
        kinPos.m_axes[1] = 4.2 + -4.8 * par;
        break;
      }
      default:
        break;
    }
    return true;
  };

  geo::GeoKinPoseDerivFunc LinearNonlinearMixPosAdd = [&splineIpo = m_splineIpoForTestCase] (double par, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    double r {0.5};       // circle radius

    // calculate w to sA list by numerical integration
    std::array<std::array<double, 1001>, 2> w2SAList {{}};
    for (size_t i = 0; i < w2SAList[0].size(); ++i)
    {
      w2SAList[0][i] = (double)i / 1000.0;
      std::array<double, 2> interval {{0, w2SAList[0][i]}};
      math::FuncD0 kinPoseDeriv1Func = [] (double par)
      {
        return sqrt(POW2(-0.5 + 0.4 * par) + POW2(2 + 1.2 * par));
      };
      math::MathBasic::integral(interval.data(), kinPoseDeriv1Func, w2SAList[1][i]);
    }

    double sCMax = 1.5;   // length of circle path -> path length parametrized
    double sLMax = 2.0;   // length of linear path -> path length parametrized
    /*double wMax = 1.0;*/    // curve parameter for add poly -> not path length parametrized

    double sPMax = sqrt(POW2(sCMax) + POW2(sLMax));    // length of position path -> path length parametrized
    double sAMax = w2SAList[1][1000]; // length of add axes path -> path length parametrized (numerical calculated)
    double sMax = sqrt(POW2(sPMax) + POW2(sAMax));     // length of path -> path length parametrized

    double fP2C = sCMax / sPMax;  // factor for linear reparametrization from pos to circle
    double fP2L = sLMax / sPMax;  // factor for linear reparametrization from pos to linear z coordinate
    double fAll2P = sPMax / sMax; // factor for linear reparametrization from all to pos
    double fAll2A = sAMax / sMax; // factor for linear reparametrization from all to add axes

    double sP = fAll2P * par;
    double sA = fAll2A * par;
    double sC = fP2C * sP;
    double w = {};
    // calculate w out of lookup table
    for (size_t i = 1; i < w2SAList[1].size(); ++i)
    {
      if (sA <= w2SAList[1][i])
      {
        w = w2SAList[0][i - 1] + ((w2SAList[0][i] - w2SAList[0][i - 1]) / (w2SAList[1][i] - w2SAList[1][i - 1])) * (sA - w2SAList[1][i - 1]);
        break;
      }
    }

    switch (order)
    {
      case math::DerivOrder::DER_0:
      {
        double sL = fP2L * sP;
        kinPos.m_pose.m_pos.x() = -0.3 - r * cos(sC / r);
        kinPos.m_pose.m_pos.y() = 0.6 + r * sin(sC / r);
        kinPos.m_pose.m_pos.z() = 5.0 - sL;

        kinPos.m_axes[1] = 10.5 - 0.5 * w + 0.2 * POW2(w);
        kinPos.m_axes[2] = -1.6 + 2.0 * w + 0.6 * POW2(w);
        break;
      }
      case math::DerivOrder::DER_1:
      {
        // dx/dsC ->(lin repara)-> dx/dsP ->(lin repara)-> dx/ds
        kinPos.m_pose.m_pos.x() = sin(sC / r) * fP2C * fAll2P;
        kinPos.m_pose.m_pos.y() = cos(sC / r) * fP2C * fAll2P;
        kinPos.m_pose.m_pos.z() = -1.0 * fP2L * fAll2P;

        // dA/dw ->(nonlin repara)-> dA/dsA ->(lin repara)-> dA/ds
        // nonlinear reparametrization formulas see: https://inside-docupedia.bosch.com/confluence/x/fTkqsQ
        double wDerSA = 1.0 / sqrt(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w));
        kinPos.m_axes[1] = (- 0.5 + 0.4 * w) * wDerSA * fAll2A;
        kinPos.m_axes[2] = (2.0 + 1.2 * w) * wDerSA * fAll2A;
        break;
      }
      case math::DerivOrder::DER_2:
      {
        kinPos.m_pose.m_pos.x() = cos(sC / r) / r * POW2(fP2C) * POW2(fAll2P);
        kinPos.m_pose.m_pos.y() = -sin(sC / r) / r * POW2(fP2C) * POW2(fAll2P);
        kinPos.m_pose.m_pos.z() = 0.0;

        double wDerSA = 1.0 / sqrt(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w));
        double wDer2SA = -(2.2 + 1.6 * w) / POW2(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w));
        kinPos.m_axes[1] = (0.4 * POW2(wDerSA) + (- 0.5 + 0.4 * w) * wDer2SA) * POW2(fAll2A);
        kinPos.m_axes[2] = (1.2 * POW2(wDerSA) + (2.0 + 1.2 * w) * wDer2SA) * POW2(fAll2A);
        break;
      }
      case math::DerivOrder::DER_3:
      {
        kinPos.m_pose.m_pos.x() = -sin(sC / r) / POW2(r) * POW3(fP2C) * POW3(fAll2P);
        kinPos.m_pose.m_pos.y() = -cos(sC / r) / POW2(r) * POW3(fP2C) * POW3(fAll2P);
        kinPos.m_pose.m_pos.z() = 0.0;

        double wDerSA = 1.0 / sqrt(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w));
        double wDer2SA = -(2.2 + 1.6 * w) / POW2(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w));
        double wDer3SA =  -(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w))/ POW5(sqrt(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w))) + 4.0 * POW2(2.2 + 1.6 * w) / POW7(sqrt(POW2(-0.5 + 0.4 * w) + POW2(2.0 + 1.2 * w)));

        kinPos.m_axes[1] = (3.0 * 0.4 * wDerSA * wDer2SA + (-0.5 + 0.4 * w) * wDer3SA) * POW3(fAll2A);
        kinPos.m_axes[2] = (3.0 * 1.2 * wDerSA * wDer2SA + (2.0 + 1.2 * w) * wDer3SA) * POW3(fAll2A);
        break;
      }
      default:
        break;
    }
    return true;
  };

  #define moKPDs std::make_optional<cmd::KinPoseDerivs>
  #define moKP std::make_optional<cmd::KinPose>

  //                                                   pos              ori                      pos        ori                       pos         ori
  cmd::KinPoseDerivs kinPoseDerivsPar1TC11 = {moKP({{{3.0, 0.0, 0.0}, {0, 0, 0, 0}}, }), moKP({{{0, 0, 0}, {0, 0, 0, 0}}, }), moKP({{{0, 0, 0}, {0, 0, 0, 0}}, })};
  cmd::KinPoseDerivs kinPoseDerivsPar2TC11 = {moKP({{{1.0, 0.0, 0.0}, {0, 0, 0, 0}}, }), moKP({{{0, 0, 0}, {0, 0, 0, 0}}, }), moKP({{{0, 0, 0}, {0, 0, 0, 0}}, })};
  cmd::KinPoseDerivs kinPoseDerivsPar1TC12 = {moKP({{{-0.4 / 200,          0.15 / 200,          0.13 / 200},          {0, 0, 0, 0}}, }), moKP({{{0.0, 0.0, 0.0}, {0, 0, 0, 0}}, }), moKP({{{0.0, 0.0, 0.0}, {0, 0, 0, 0}}, })};
  cmd::KinPoseDerivs kinPoseDerivsPar2TC12 = {moKP({{{-0.4 / sqrt(0.1994), 0.15 / sqrt(0.1994), 0.13 / sqrt(0.1994)}, {0, 0, 0, 0}}, }), moKP({{{0.0, 0.0, 0.0}, {0, 0, 0, 0}}, }), moKP({{{0.0, 0.0, 0.0}, {0, 0, 0, 0}}, })};

  std::vector<TestReparametrization::TestCase> testCases
  {
    {
      L"1.1 Linear Reparametrization, just positions X", 1.0, LinearPosX, kinPoseInfoPosX, 1E99, 3.0,
    {{0.0, 0.0, moKPDs(kinPoseDerivsPar1TC11), moKPDs(kinPoseDerivsPar2TC11)},
     {0.2, 0.6, moKPDs(kinPoseDerivsPar1TC11), moKPDs(kinPoseDerivsPar2TC11)},
     {0.6, 1.8, moKPDs(kinPoseDerivsPar1TC11), moKPDs(kinPoseDerivsPar2TC11)},
     {1.0, 3.0, moKPDs(kinPoseDerivsPar1TC11), moKPDs(kinPoseDerivsPar2TC11)}},
    },
    {
      L"1.2 Linear Reparametrization, just positions XYZ", 200.0, LinearPos, kinPoseInfoPos3D, 1E99, sqrt(0.1994),
    {{0.0, 0.0,               moKPDs(kinPoseDerivsPar1TC12), moKPDs(kinPoseDerivsPar2TC12)},
     {120, 0.6*sqrt(0.1994),  moKPDs(kinPoseDerivsPar1TC12), moKPDs(kinPoseDerivsPar2TC12)},
     {200.0, sqrt(0.1994),    moKPDs(kinPoseDerivsPar1TC12), moKPDs(kinPoseDerivsPar2TC12)}},
    },
    {
      L"1.3 Linear Reparametrization, just positions XYZ, XY Circle and Z Straight", 1.5, LinearPosCircle, kinPoseInfoPos3D, 1E99, 2.5,
    {{0.6, 0.4* 2.5}},
    },
    {
      L"1.4 Nonlinear Reparametrization, just positions XYZ, Polynomial", 1.0, NonlinearPosPoly, kinPoseInfoPos3D, 1E99, 3.2507285949086020, {}, false
    },
    {
      L"2.1 Linear Reparametrization, just orientation SLERP", 20.0, linearSlerpOri, kinPoseInfoOri3D, 1E-3, 0.02,
    {{15, 0.015}},
    },
    {
      L"2.2 Nonlinear Reparametrization, just orientation Spline", 1.0, nonlinearOriBSpline, kinPoseInfoOri3D, 1E-1, 42.853689125273881, {}, false, false // check numerical just at extensive tests
    },
    {
      L"3.1 Linear Reparametrization, just additional axis, also with axis that should not be considered", 25.0, LinearAdd, kinPoseInfoAdd, 2E-3, sqrt(0.8125),
    {{20, 0.8*sqrt(0.8125)}},
    },
    {
      L"4.1 Linear Reparametrization, fully kinPose", 10.0, LinearAll, kinPoseInfoAll, 1E-2, 1.1048678947067980,
    {{9, 0.9* 1.1048678947067980}},
    },
    {
      L"4.2 Nonlinear Reparametrization, fully kinPose", 1.0, NonlinearAll, kinPoseInfoAll, 1E-3, 3.2805112225669424, {}, false, false // check numerical just at extensive tests
    },
    {
      L"4.3 Linear Reparametrization with nonlinear sub parametrization at Poly-AddAxes", 3.6227794673536948, LinearNonlinearMixPosAdd, kinPoseInfoPosAdd, 1.0, 3.6227794673536948, {} // check numerical just at extensive tests
    }
  };

  m_testCases = testCases;
  return S_OK;
}
HRESULT TestReparametrization::doTest()
{
  //ENABLE_FPU_EXCEPTIONS;

  HRESULT res = S_OK;

  res |= initTestCases();

  log(L"\n<BLUE><b>------- Reparametrization Test -------</b></BLUE>\n");

  for (const auto& testCase : m_testCases)
  {
    res |= simpleTest(testCase);
  }

  res |= errorTest();
  res |= miscTest();

  log(L"\n\n<BLUE><b>------- End Test ---------</b></BLUE>\n");

  return res;
}


HRESULT TestReparametrization::errorTest()
{
  log(L"\nSome Error or special test cases ...");

  geo::Reparametrization testRepara {};
  cmd::KinPoseDerivs kinPoseDummy1 {}, kinPoseDummy2 {};
  job::JobResult res = testRepara.convDerivsPar1ToDerivsPar2(kinPoseDummy1, kinPoseDummy2);
  LOG_TEST_RESULT_S(res, L"\nUnexpected error code", job::JobResult::ERR_INVALID_PARAMETER);


  kinPoseDummy1.m_kinPoseD1.emplace();
  kinPoseDummy1.m_kinPoseD1.value().m_pose.m_ori.w() = 0.0;
  res = testRepara.convDerivsPar1ToDerivsPar2(kinPoseDummy1, kinPoseDummy2);
  LOG_TEST_RESULT_S(res, L"\nUnexpected error code, expected success", job::JobResult::STS_OK);
  Eigen::Quaterniond test1 {kinPoseDummy2.m_kinPoseD1.value().m_pose.m_ori}, test2 {kinPoseDummy1.m_kinPoseD1.value().m_pose.m_ori};
  LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDummy2.m_kinPoseD1.value(), L"\nUnexpected kinPoseDeriv1Par2 by zero reparametrization out of kinPoseDeriv1Par1", kinPoseDummy1.m_kinPoseD1.value(), geo::STD_GEO_EPS_WAY);

  kinPoseDummy1.m_kinPoseD1.emplace().m_pose.m_pos[0] = 1.0;
  cmd::KinPoseInfo kinPoseInfoDummy {{}, {cmd::PosCap::POS_3D}};
  testRepara.init(2.0, kinPoseInfoDummy, 1, m_testCases[0].m_kinPoseFunc);
  res = testRepara.convDerivsPar1ToDerivsPar2(kinPoseDummy1, kinPoseDummy2);
  LOG_TEST_RESULT_S(res, L"\nUnexpected error code, expected success", job::JobResult::STS_OK);

  kinPoseDummy1.m_kinPoseD2.emplace().m_pose.m_pos[0] = 1.0;
  res = testRepara.convDerivsPar1ToDerivsPar2(kinPoseDummy1, kinPoseDummy2);
  LOG_TEST_RESULT_S(res, L"\nUnexpected error code, expected success", job::JobResult::STS_OK);

  geo::GeoKinPoseDerivFunc ZeroWayFunc = [] (double /*par*/, math::DerivOrder order, cmd::KinPose& kinPos)
  {
    switch (order)
    {
      case math::DerivOrder::DER_0:
        kinPos.m_pose.m_pos.x() = 5.0;
        break;
      case math::DerivOrder::DER_1:
        kinPos.m_pose.m_pos.x() = 0.0;
        break;
      default:
        break;
    }
    return true;
  };
  res = testRepara.init(2.0, kinPoseInfoDummy, 1, ZeroWayFunc);
  LOG_TEST_RESULT_S(res, L"\nUnexpected error code", job::JobResult::ERR_PATH_LENGTH_ZERO);
  return S_OK;
}

HRESULT TestReparametrization::simpleTest(const TestCase& tC)
{
  log(L"\nTestCase: %ls ...", tC.m_name);

  // check initialize reparametrization object correctly
  geo::Reparametrization testRepara {};
  auto res = testRepara.init(tC.m_par1Max, tC.m_kinPoseInfo, tC.m_rotToLinConv, tC.m_kinPoseFunc);
  LOG_TEST_RESULT_S(res, L"\nUnexpected result while initializing reparametrization object", job::JobResult::STS_OK);

  LOG_TEST_RESULT_FLT(testRepara.getPar1Max(), L"\nUnexpected max par1, that was set", tC.m_par1Max, geo::STD_GEO_EPS_WAY);
  LOG_TEST_RESULT_FLT(testRepara.getPar2Max(), L"\nUnexpected max par2, that was calculated", tC.m_par2MaxExp, geo::STD_GEO_EPS_WAY);

  LOG_TEST_RESULT_S(testRepara.getFlagIsLinearReparametrization(), L"\nUnexpected linear reparametrization flag", tC.m_expLinRepara);

  // iterate over expected parameter and derivatives list
  for (const auto& exp : tC.m_parAndDerivsPairListExp)
  {
    // check expected par to par reparametrization
    LOG_TEST_RESULT_FLT(testRepara.getPar2ByPar1(exp.m_par1), L"\nUnexpected par2 from par1", exp.m_par2, geo::STD_GEO_EPS_WAY);
    LOG_TEST_RESULT_FLT(testRepara.getPar1ByPar2(exp.m_par2), L"\nUnexpected par1 from par2", exp.m_par1, geo::STD_GEO_EPS_WAY);

    // check expected derivative to derivative reparametrization
    if (exp.m_kinPoseDerivsPar1 && exp.m_kinPoseDerivsPar2)
    {
      cmd::KinPoseDerivs kinPoseDerivsPar2Calc {};
      //calculate reparametrization
      testRepara.convDerivsPar1ToDerivsPar2(exp.m_kinPoseDerivsPar1.value(), kinPoseDerivsPar2Calc);

      // check first derivative
      LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsPar2Calc.m_kinPoseD1.value(), L"\nUnexpected kinPoseDeriv1Par2 by reparametrization out of kinPoseDeriv1Par1", exp.m_kinPoseDerivsPar2.value().m_kinPoseD1.value(), geo::STD_GEO_EPS_WAY);

      //check second derivative
      if (exp.m_kinPoseDerivsPar1.value().m_kinPoseD2 && exp.m_kinPoseDerivsPar2.value().m_kinPoseD2)
      {
        LOG_TEST_RESULT_S(kinPoseDerivsPar2Calc.m_kinPoseD2.has_value(), L"\nNo kinPoseDeriv2Par2 calculated but it should have been one", true);
        if (kinPoseDerivsPar2Calc.m_kinPoseD2)
        {
          LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsPar2Calc.m_kinPoseD2.value(), L"\nUnexpected kinPoseDeriv2Par2 by reparametrization out of kinPoseDeriv2Par1", exp.m_kinPoseDerivsPar2.value().m_kinPoseD2.value(), geo::STD_GEO_EPS_WAY);
        }
      }
      //check third derivative
      if (exp.m_kinPoseDerivsPar1.value().m_kinPoseD3 && exp.m_kinPoseDerivsPar2.value().m_kinPoseD3)
      {
        LOG_TEST_RESULT_S(kinPoseDerivsPar2Calc.m_kinPoseD3.has_value(), L"\nNo kinPoseDeriv3Par2 calculated but it should have been one", true);
        if (kinPoseDerivsPar2Calc.m_kinPoseD3)
        {
          LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsPar2Calc.m_kinPoseD3.value(), L"\nUnexpected kinPoseDeriv3Par2 by reparametrization out of kinPoseDeriv3Par1", exp.m_kinPoseDerivsPar2.value().m_kinPoseD3.value(), geo::STD_GEO_EPS_WAY);
        }
      }
    }
  }

  if (tC.m_doCheckNumerically || tC.m_doPlot || (getSeverity() == K_TST_TEST_EXTENSIVE))
  {
    return checkNumericallyAndPlot(testRepara, tC);
  }
  return S_OK;
}

void TestReparametrization::kinPoseDerivNumerical(const cmd::KinPoseAndDerivs& kPAD1, cmd::KinPoseAndDerivs& kPAD2, const double stepSize)
{
  // positions derivatives
  kPAD2.m_kinPoseDerivs.m_kinPoseD1.emplace().m_pose.m_pos = (kPAD2.m_kinPose.m_pose.m_pos - kPAD1.m_kinPose.m_pose.m_pos) / stepSize;
  kPAD2.m_kinPoseDerivs.m_kinPoseD2.emplace().m_pose.m_pos = (kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_pos - kPAD1.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_pos) / stepSize;
  if (kPAD1.m_kinPoseDerivs.m_kinPoseD2)
  {
    kPAD2.m_kinPoseDerivs.m_kinPoseD3.emplace().m_pose.m_pos = (kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_pos - kPAD1.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_pos) / stepSize;
  }

  // orientation derivatives
  auto angleAxisDiff = Eigen::AngleAxisd(kPAD1.m_kinPose.m_pose.m_ori.inverse() * kPAD2.m_kinPose.m_pose.m_ori);
  kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec() = kPAD1.m_kinPose.m_pose.m_ori * angleAxisDiff.axis() * angleAxisDiff.angle() / stepSize;
  kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.w() = 0.0; // real part always 0 in case of angular vel vec

  kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.vec() = (kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec() - kPAD1.m_kinPoseDerivs.m_kinPoseD1.value().m_pose.m_ori.vec()) / stepSize;
  kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.w() = 0.0; // real part always 0 in case of angular vel vec

  if (kPAD1.m_kinPoseDerivs.m_kinPoseD2)
  {
    kPAD2.m_kinPoseDerivs.m_kinPoseD3.value().m_pose.m_ori.vec() = (kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.vec() - kPAD1.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.vec()) / stepSize;
    kPAD2.m_kinPoseDerivs.m_kinPoseD3.value().m_pose.m_ori.w() = 0.0; // real part always 0 in case of angular vel vec
  }

  //additional axis derivatives
  for (size_t i = 0; i < MAX_AXES_PER_KIN; ++i)
  {
    kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_axes[i] = (kPAD2.m_kinPose.m_axes[i] - kPAD1.m_kinPose.m_axes[i]) / stepSize;
    kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_axes[i] = (kPAD2.m_kinPoseDerivs.m_kinPoseD1.value().m_axes[i] - kPAD1.m_kinPoseDerivs.m_kinPoseD1.value().m_axes[i]) / stepSize;
    if (kPAD1.m_kinPoseDerivs.m_kinPoseD2)
    {
      kPAD2.m_kinPoseDerivs.m_kinPoseD3.value().m_axes[i] = (kPAD2.m_kinPoseDerivs.m_kinPoseD2.value().m_axes[i] - kPAD1.m_kinPoseDerivs.m_kinPoseD2.value().m_axes[i]) / stepSize;
    }
  }
}

HRESULT TestReparametrization::checkNumericallyAndPlot(const::motion::core::geo::IReparametrization& reparaObject, const TestCase& tC)
{
  log(L"\nGenerate %d equidistant testsets and corresponding numerically ones...", tC.m_nmbNumStps);
  // generate test data for check and plot
  std::vector<double> par1List {}, par2NumList {}, par2CalcList {};
  std::vector<cmd::KinPose> kinPoseList{};
  std::vector<cmd::KinPoseDerivs> kinPoseDerivsPar1List {}, kinPoseDerivsPar2NumList {}, kinPoseDerivsPar2CalcList {};
  std::vector<double> checkNormDeriv1 {}, checkOrthoDeriv1Deriv2 {};

  for (size_t i = 0; i <= tC.m_nmbNumStps; ++i)
  {
    // calculate par1 at current step
    par1List.push_back((double)i / tC.m_nmbNumStps * tC.m_par1Max);

    // reparametrize par2 out of par1
    par2CalcList.push_back(reparaObject.getPar2ByPar1(par1List.back()));

    // calculate par2 by numerical integration
    std::array<double, 2> interval {{0, par1List.back()}};
    math::FuncD0 kinPoseDeriv1Func = [tC] (double par)
    {
      cmd::KinPose kinPoseDeriv1Par1 {};
      tC.m_kinPoseFunc(par, math::DerivOrder::DER_1, kinPoseDeriv1Par1);
      return geo::kinPoseDerivNorm(kinPoseDeriv1Par1, tC.m_kinPoseInfo, tC.m_rotToLinConv);
    };
    double par2 {};
    math::MathBasic::integral(interval.data(), kinPoseDeriv1Func, par2);
    par2NumList.push_back(par2);

    // calculate deriv0 up to deriv3 according par1
    kinPoseList.emplace_back();
    tC.m_kinPoseFunc(par1List.back(), math::DerivOrder::DER_0, kinPoseList.back());

    kinPoseDerivsPar1List.emplace_back(cmd::KinPoseDerivs {{}, {}, {}});
    tC.m_kinPoseFunc(par1List.back(), math::DerivOrder::DER_1, kinPoseDerivsPar1List.back().m_kinPoseD1.emplace());
    tC.m_kinPoseFunc(par1List.back(), math::DerivOrder::DER_2, kinPoseDerivsPar1List.back().m_kinPoseD2.emplace());
    tC.m_kinPoseFunc(par1List.back(), math::DerivOrder::DER_3, kinPoseDerivsPar1List.back().m_kinPoseD3.emplace());

    // reparametrize derivPar2 out of derivPar1
    kinPoseDerivsPar2CalcList.emplace_back();
    reparaObject.convDerivsPar1ToDerivsPar2(kinPoseDerivsPar1List.back(), kinPoseDerivsPar2CalcList.back());

    // check conditions of path length parametrized
    checkNormDeriv1.push_back(geo::kinPoseDerivNorm(kinPoseDerivsPar2CalcList.back().m_kinPoseD1.value(), tC.m_kinPoseInfo, tC.m_rotToLinConv));
    checkOrthoDeriv1Deriv2.push_back(geo::scalarProdKinPoseDerivs(kinPoseDerivsPar2CalcList.back().m_kinPoseD1.value(),
                                                                  kinPoseDerivsPar2CalcList.back().m_kinPoseD2.value(), tC.m_kinPoseInfo, tC.m_rotToLinConv));

    // calculate derivPar2 by numerical differentiation
    //if (kinPoseList.size() > 1 && par2NumList.size() > 1)
    if (i > 0)
    {
      cmd::KinPoseAndDerivs kinPoseAndDerivsPar2Last {kinPoseList[i-1], kinPoseDerivsPar2NumList[i-1]}, kinPoseAndDerivsPar2New {kinPoseList[i], {}};
      kinPoseDerivNumerical(kinPoseAndDerivsPar2Last, kinPoseAndDerivsPar2New, par2NumList[i] - par2NumList[i-1]);
      kinPoseDerivsPar2NumList.push_back(kinPoseAndDerivsPar2New.m_kinPoseDerivs);
    }
    else
    {
      kinPoseDerivsPar2NumList.push_back(kinPoseDerivsPar2CalcList.back());
    }
  }
  // compensate shift between calc and num vector
  kinPoseDerivsPar2CalcList.erase(kinPoseDerivsPar2CalcList.begin(), kinPoseDerivsPar2CalcList.begin() + 2);
  kinPoseDerivsPar2CalcList.erase(kinPoseDerivsPar2CalcList.end() - 1);
  kinPoseDerivsPar2NumList.erase(kinPoseDerivsPar2NumList.begin(), kinPoseDerivsPar2NumList.begin() + 3);

  // compare calc to num values
  if (tC.m_doCheckNumerically || (getSeverity() == K_TST_TEST_EXTENSIVE))
  {
    log(L"\nCompare %d equidistant automatically generated parameters and derivative reparametrizations with numerically generated comparison values.\nCheck:", tC.m_nmbNumStps);
    for (size_t i = 0; i < par2CalcList.size(); ++i)
    {
      std::wstring text = L"Unexpected result at index " + std::to_wstring(i) + L". par2Repara != par2Num";
      LOG_TEST_RESULT_FLT_S(par2CalcList[i], text.c_str(), par2NumList[i], NUM_WAY_EPS);
    }
    for (size_t i = 0; i < kinPoseDerivsPar2NumList.size(); ++i)
    {
      //compare reparametrization with numerical results
      std::wstring text = L"Unexpected result at index " + std::to_wstring(i) + L". kinPoseDeriv1Par2Repara != kinPoseDeriv1Par2Num";
      LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsPar2CalcList[i].m_kinPoseD1.value(), text.c_str(), kinPoseDerivsPar2NumList[i].m_kinPoseD1.value(), NUM_DER1_EPS);
      text = L"Unexpected result at index" + std::to_wstring(i) + L". kinPoseDeriv2Par2Repara != kinPoseDeriv2Par2Num";
      LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsPar2CalcList[i].m_kinPoseD2.value(), text.c_str(), kinPoseDerivsPar2NumList[i].m_kinPoseD2.value(), NUM_DER2_EPS);
      text = L"Unexpected result at index" + std::to_wstring(i) + L". kinPoseDeriv3Par2Repara != kinPoseDeriv3Par2Num";
      LOG_TEST_RESULT_KINPOSE_DERIV(kinPoseDerivsPar2CalcList[i].m_kinPoseD3.value(), text.c_str(), kinPoseDerivsPar2NumList[i].m_kinPoseD3.value(), NUM_DER3_EPS);
    }

    for (size_t i = 0; i < checkNormDeriv1.size(); ++i)
    {
      LOG_TEST_RESULT_FLT_S(checkNormDeriv1[i], L"\nUnexpected result. |dkinPose/dpar2| != 1.0", 1.0, NUM_WAY_EPS);
    }
    for (size_t i = 0; i < checkOrthoDeriv1Deriv2.size(); ++i)
    {
      LOG_TEST_RESULT_FLT_S(checkOrthoDeriv1Deriv2[i], L"\nUnexpected result. <dkinPose/dpar2, d^2kinPose/dpar2^2> != 0.0", 0.0, NUM_WAY_EPS);
    }
    log(L" ... done!");
  };

  // plot calc and num results
  if (tC.m_doPlot)
  {
    log(L"\nPlot %d automatically generated test sets.\n\t#red ... results from reparametrization class \n\t#purple ... results from numerical calculations ", tC.m_nmbNumStps);
    test::DynamicsHelper helper(this);
    const std::vector<const std::vector<double>*> comparisonPar2 = {&par2NumList, &par2CalcList};
    log(L"\n");
    helper.plotArray(comparisonPar2, L"Comparison par2Repara to par2Num", tC.m_par1Max / tC.m_nmbNumStps);

    log(L"\n Position derivatives");
    const size_t NUM_DERIV {3}, NUM_POS {3}, NUM_ORI {4}, NUM_ADD {16};

    std::array<std::vector<double>, NUM_POS> posOrig {{}};
    std::array<std::vector<double>, NUM_ORI> oriOrig {{}};
    std::array<std::vector<double>, NUM_ADD> addOrig {{}};
    std::array<std::array<std::vector<double>, NUM_DERIV>, NUM_POS> posCalc {{}};
    std::array<std::array<std::vector<double>, NUM_DERIV>, NUM_POS> posNum {{}};
    std::array<std::array<std::vector<double>, NUM_DERIV>, NUM_ORI> oriCalc {{}};
    std::array<std::array<std::vector<double>, NUM_DERIV>, NUM_ORI> oriNum {{}};
    std::array<std::array<std::vector<double>, NUM_DERIV>, NUM_ADD> addCalc {{}};
    std::array<std::array<std::vector<double>, NUM_DERIV>, NUM_ADD> addNum {{}};

    for (const auto& kinPoseDerivs : kinPoseDerivsPar2CalcList)
    {
      for (size_t iD = 0; iD < NUM_DERIV; ++iD)
      {
        const cmd::KinPose& kinPoseDeriv {(iD == 0) ? kinPoseDerivs.m_kinPoseD1.value() : (iD == 1) ? kinPoseDerivs.m_kinPoseD2.value() : kinPoseDerivs.m_kinPoseD3.value()};

        for (size_t ixyz = 0; ixyz < NUM_POS; ++ixyz)
        {
          posCalc[ixyz][iD].push_back(kinPoseDeriv.m_pose.m_pos[ixyz]);
        }

        //ori
        const double lenDer {kinPoseDeriv.m_pose.m_ori.vec().norm()};
        const auto vecDer {kinPoseDeriv.m_pose.m_ori.vec()};
        oriCalc[0][iD].push_back(lenDer);
        oriCalc[1][iD].push_back(vecDer[0]);
        oriCalc[2][iD].push_back(vecDer[1]);
        oriCalc[3][iD].push_back(vecDer[2]);

        for (size_t iAxs = 0; iAxs < NUM_ADD; ++iAxs)
        {
          addCalc[iAxs][iD].push_back(kinPoseDeriv.m_axes[iAxs]);
        }
      }
    }

    for (const auto& kinPoseDerivs : kinPoseDerivsPar2NumList)
    {
      for (size_t iD = 0; iD < NUM_DERIV; ++iD)
      {
        const cmd::KinPose& kinPoseDeriv {(iD == 0) ? kinPoseDerivs.m_kinPoseD1.value() : (iD == 1) ? kinPoseDerivs.m_kinPoseD2.value() : kinPoseDerivs.m_kinPoseD3.value()};

        for (size_t ixyz = 0; ixyz < NUM_POS; ++ixyz)
        {
          posNum[ixyz][iD].push_back(kinPoseDeriv.m_pose.m_pos[ixyz]);
        }

        //ori
        const double lenDer {kinPoseDeriv.m_pose.m_ori.vec().norm()};
        const auto vecDer {kinPoseDeriv.m_pose.m_ori.vec()};
        oriNum[0][iD].push_back(lenDer);
        oriNum[1][iD].push_back(vecDer[0]);
        oriNum[2][iD].push_back(vecDer[1]);
        oriNum[3][iD].push_back(vecDer[2]);

        for (size_t iAxs = 0; iAxs < NUM_ADD; ++iAxs)
        {
          addNum[iAxs][iD].push_back(kinPoseDeriv.m_axes[iAxs]);
        }
      }
    }
    for (const auto &kinPose : kinPoseList)
    {
      for (size_t ixyz = 0; ixyz < NUM_POS; ++ixyz)
      {
        posOrig[ixyz].push_back(kinPose.m_pose.m_pos[ixyz]);
      }

      oriOrig[0].push_back(kinPose.m_pose.m_ori.w());
      oriOrig[1].push_back(kinPose.m_pose.m_ori.x());
      oriOrig[2].push_back(kinPose.m_pose.m_ori.y());
      oriOrig[3].push_back(kinPose.m_pose.m_ori.z());

      for (size_t iAxs = 0; iAxs < NUM_ADD; ++iAxs)
      {
        addOrig[iAxs].push_back(kinPose.m_axes[iAxs]);
      }
    }
    log(L"\n Positions plots\n");
    bool posActive[NUM_POS] {};
    posActive[0] = (*max_element(posOrig[0].begin(), posOrig[0].end()) != *min_element(posOrig[0].begin(), posOrig[0].end()));
    posActive[1] = (*max_element(posOrig[1].begin(), posOrig[1].end()) != *min_element(posOrig[1].begin(), posOrig[1].end()));
    posActive[2] = (*max_element(posOrig[2].begin(), posOrig[2].end()) != *min_element(posOrig[2].begin(), posOrig[2].end()));
    if (posActive[0]) {helper.plotArray(posOrig[0], L"Position x", tC.m_par1Max / tC.m_nmbNumStps);};
    if (posActive[1]) {helper.plotArray(posOrig[1], L"Position y", tC.m_par1Max / tC.m_nmbNumStps);};
    if (posActive[2]) {helper.plotArray(posOrig[2], L"Position z", tC.m_par1Max / tC.m_nmbNumStps);};
    for (size_t iD = 0; iD < NUM_DERIV; ++iD)
    {
      log(L"\n");
      for (size_t ixyz = 0; ixyz < NUM_POS; ++ixyz)
      {
        if (!posActive[ixyz]) { continue; }
        const std::vector<const std::vector<double>*> plotData = {&posNum[ixyz][iD], &posCalc[ixyz][iD]};
        std::wstring text = L"d";
        text += (iD == 0) ? L"" : (iD == 1) ? L"^2" : L"^3";
        text += (ixyz == 0) ? L"x" : (ixyz == 1) ? L"y" : L"z";
        text += (iD == 0) ? L"/dpar_2^1" : (iD == 1) ? L"/dpar_2^2" : L"/dpar_2^3";
        helper.plotArray(plotData, text.c_str(), tC.m_par1Max / tC.m_nmbNumStps);
      }
    }

    log(L"\n Orientation plots\n");
    if ((*max_element(oriOrig[0].begin(), oriOrig[0].end()) != *min_element(oriOrig[0].begin(), oriOrig[0].end())) ||
        (*max_element(oriOrig[1].begin(), oriOrig[1].end()) != *min_element(oriOrig[1].begin(), oriOrig[1].end())) ||
        (*max_element(oriOrig[2].begin(), oriOrig[2].end()) != *min_element(oriOrig[2].begin(), oriOrig[2].end())) ||
        (*max_element(oriOrig[3].begin(), oriOrig[3].end()) != *min_element(oriOrig[3].begin(), oriOrig[3].end())))
    {
      helper.plotArray(oriOrig[0], L"Orientation w", tC.m_par1Max / tC.m_nmbNumStps);
      helper.plotArray(oriOrig[1], L"Orientation x", tC.m_par1Max / tC.m_nmbNumStps);
      helper.plotArray(oriOrig[2], L"Orientation y", tC.m_par1Max / tC.m_nmbNumStps);
      helper.plotArray(oriOrig[3], L"Orientation z", tC.m_par1Max / tC.m_nmbNumStps);
      for (size_t iD = 0; iD < NUM_DERIV; ++iD)
      {
        log(L"\n");
        for (size_t iOri = 0; iOri < NUM_ORI; ++iOri)
        {
          const std::vector<const std::vector<double>*> plotData = {&oriNum[iOri][iD], &oriCalc[iOri][iD]};
          std::wstring text = L"d";
          text += (iD == 0) ? L"" : (iD == 1) ? L"^2" : L"^3";
          text += (iOri == 0) ? L"w_x" : (iOri == 1) ? L"w_y" : L"w_z";
          text += (iD == 0) ? L"/dpar_2^1" : (iD == 1) ? L"/dpar_2^2" : L"/dpar_2^3";
          helper.plotArray(plotData, text.c_str(), tC.m_par1Max / tC.m_nmbNumStps);
        }
      }
    }

    log(L"\n Additional Axes plots\n");
    bool addActive[NUM_ADD] {};
    for (size_t iAxs = 0; iAxs < NUM_ADD; ++iAxs)
    {
      addActive[iAxs] = (*max_element(addOrig[iAxs].begin(), addOrig[iAxs].end()) != *min_element(addOrig[iAxs].begin(), addOrig[iAxs].end()));
      if (!addActive[iAxs]) { continue; }
      std::wstring text = L"Axis ";
      text += std::to_wstring(iAxs);
      helper.plotArray(addOrig[iAxs], text.c_str(), tC.m_par1Max / tC.m_nmbNumStps);
    }
    for (size_t iD = 0; iD < NUM_DERIV; ++iD)
    {
      log(L"\n");
      for (size_t iAdd = 0; iAdd < NUM_ADD; ++iAdd)
      {
        if (!addActive[iAdd]) { continue; }
        const std::vector<const std::vector<double>*> plotData = {&addNum[iAdd][iD], &addCalc[iAdd][iD]};
        std::wstring text = L"d";
        text += (iD == 0) ? L"" : (iD == 1) ? L"^2" : L"^3";
        text += L"A_";
        text += std::to_wstring(iAdd);
        text += (iD == 0) ? L"/dpar_2^1" : (iD == 1) ? L"/dpar_2^2" : L"/dpar_2^3";
        helper.plotArray(plotData, text.c_str(), tC.m_par1Max / tC.m_nmbNumStps);
      }
    }

    log(L"\n Checks if result of reparametrization is always path length parametrized...\n");
    helper.plotArray(checkNormDeriv1, L"Length of tangent always one? |dr/dpar2| == 1", tC.m_par1Max / tC.m_nmbNumStps);
    helper.plotArray(checkOrthoDeriv1Deriv2, L"Curvature is always orthogonal on tangent? <dr/dpar2, d^2r/dpar2^2> == 0", tC.m_par1Max / tC.m_nmbNumStps);
  }
  return S_OK;
}


HRESULT TestReparametrization::miscTest()
{
  log(L"\nTest special manual init function...");
  double parMax1 = 2.0;
  double parMax2 = 0.5;
  geo::Reparametrization testRepara {};
  testRepara.initLinearRepametrizationManually(parMax1, parMax2, cmd::KIN_POSE_INFO_FULL, 1.0);

  LOG_TEST_RESULT_FLT(testRepara.getPar1Max(), L"\nUnexpected max par1, that was set", parMax1, geo::STD_GEO_EPS_WAY);
  LOG_TEST_RESULT_FLT(testRepara.getPar2Max(), L"\nUnexpected max par2, that was calculated", parMax2, geo::STD_GEO_EPS_WAY);
  LOG_TEST_RESULT_S(testRepara.getFlagIsLinearReparametrization(), L"\nUnexpected linear reparametrization flag", true);

  return S_OK;
}







