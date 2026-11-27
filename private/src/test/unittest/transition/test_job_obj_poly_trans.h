#pragma once
/// @file test_job_obj_poly_trans.h
///
/// This header file is part of the motion library and defines the test for the job object poly trans
///
///
/// @copyright  (c) 2021 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "xTST_Test.h"

#include "transition/job_obj_poly_trans.h"
#include "motion/jobs/geometry/geometry_handler.h"
#include "geometry/job_obj_geo_poly5_pos.h"
#include "geometry/job_obj_geo_bspline_polytrans_ori.h"
#include "geometry/job_obj_geo_poly5_add_axes.h"

#include "mockup_pool.h"
#include "motion/jobs/mockup/mock_geo_poly5_add_axes.h"
#include "motion/jobs/mockup/mock_geo_poly5_pos.h"
#include "motion/jobs/mockup/mock_geo_bspline_polytrans_ori.h"
#include "motion/base/defines/math_defs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Test Class
// ---------------------------------------------------------------------------


/// Component test class for the job object of the polynomial transition
class TestJobObjPolyTrans : public xTST_Test2
{
public:
  /// @brief Constructor
  TestJobObjPolyTrans() = default;
  /// @brief Destructor
  virtual ~TestJobObjPolyTrans() noexcept = default;

  //
  // interface functions
  //
  TEST_DECLARE_NAME("Job.Object.PolyTrans");
  TEST_DECLARE_DESCRIPTION("Test of job object TestJobObjPolyTrans");
  TEST_DECLARE_TIMEOUT_MINUTES(1);
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_JK);
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RM);

  /// @brief   main test function
  /// @return  S_OK, when the test was successful
  HRESULT doTest();
private: // classes

  /// @brief Mockup for the lookahead
  class TestLookAhead : public test::MockLookAhead
  {
  public:
    TestLookAhead() = default;
    ~TestLookAhead() noexcept = default;
    ::motion::core::cmd::ICmd* getNewestCmd() const final
    {
      return m_cmd;
    }

    /// @brief set a command to be returned on the getNewestCmd() call
    /// @param[in]  cmd    the command to be returned on the getNewestCmd() call
    void setNewestCmd(motion::core::cmd::ICmd* cmd)
    {
      m_cmd = cmd;
    }

  private:
    motion::core::cmd::ICmd* m_cmd {};   ///< next command
  };

  /// @brief Mockup for JobList to return the result of the last executed job (we have only one job)
  class TestJobListRun : public test::MockJobListRun
  {
  public:
    //! @brief destructor
    virtual ~TestJobListRun() noexcept = default;

    motion::core::job::JobResult runAllJobs() override
    {
      motion::core::job::JobResult res = motion::core::job::JobResult::ERR_JOBLIST_IS_EMPTY;
      for (const auto& job : m_jobs)
      {
        res = job();
        if (motion::core::job::jobStatusFailed(res))
        {
          return res;
        }
      }
      return res;
    }
  };

  /// @brief Mockup for the motion object
  class TestObj : public test::MockKinObject
  {
  public:
    TestObj() = default;
    ~TestObj() noexcept = default;
    motion::core::job::ILookAhead* getLookAhead() final
    {
      return &m_lookAhead;
    }

  private:
    TestLookAhead m_lookAhead;   ///< Mockup for the look ahead
  };

  /// @brief Mockup for the insert command helper
  class TestInsertCmdHelper : public test::MockInsertCmdHelper
  {
  public:
    /// @brief set geo path interface pointer
    void setGeoPath(motion::core::IGeometryReadWritePtr* iPathGeoPtr)
    {
      m_iPathGeoPtr = iPathGeoPtr;
    };

    /// @brief set result
    void setResult(motion::core::cmd::CmdResult res)
    {
      m_res = res;
    };

    /// @brief set frame for the inserted command
    /// @param[in] frame cmdFrame to set
    void setFrameForInsteredCmd(motion::core::cmd::ICmdFrame* frame)
    {
      m_insertedCmd.setFrame(frame);
    }

    /// @brief get the inserted command
    /// @return inserted command
    motion::core::cmd::ICmd* getInsertedCmd()
    {
      return &m_insertedCmd;
    }

    motion::core::cmd::CmdResult insertNewKinCmd(const motion::core::cmd::ICmd* /*parentCmd*/, motion::core::cmd::kin::KinCmdType /*cmdType*/,
                                                 const motion::core::IContainer& /*cmdDataContainer*/, const motion::core::cmd::kin::IKinCmd** kinCmd,
                                                 const motion::core::IGeometryReadWritePtr** pathGeometryInterface = nullptr,
                                                 const motion::core::job::SectionID /*sectId*/ = motion::core::cmd::SECTION_ID_UNUSED,
                                                 bool /*setOtherParentID*/ = false) override
    {
      if (m_iPathGeoPtr != nullptr && pathGeometryInterface != nullptr)
      {
        *pathGeometryInterface = m_iPathGeoPtr;
        if (kinCmd)
        {
          *kinCmd = &m_insertedCmd;
        }
        return motion::core::cmd::CmdResult::STS_OK;
      }
      return motion::core::cmd::CmdResult::ERR_NOK;
    }

  private:
    const motion::core::IGeometryReadWritePtr* m_iPathGeoPtr {nullptr};         ///< path geometry interface of the insert command
    motion::core::cmd::CmdResult m_res {motion::core::cmd::CmdResult::STS_OK};  ///< result of Mock
    test::MockCmdKin m_insertedCmd;
  };

  /// @brief SplineAddAxes mockup
  class TestSplineAddAxs : public test::MockGeoPoly5AddAxes
  {
  public:
    /// @brief Constructor
    TestSplineAddAxs() = default;
    /// @brief Destructor
    virtual ~TestSplineAddAxs() noexcept = default;
    // functions for spline addional axes geometry mockup
    void setAddAxesTypeInfo(const ::motion::core::cmd::AxisInfo* addAxesType) override
    {
      for (std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; i++)
      {
        m_AxisInfo[i] = addAxesType[i];
      }
    }
    const ::motion::core::cmd::AxisInfo* getAddAxesTypeInfo() const override
    {
      return m_AxisInfo.data();
    }
    ::motion::core::job::JobResult setGeoParamMax(const double curveParam) override
    {
      m_curveParam = curveParam;
      return m_jobResult;
    }
    ::motion::core::job::JobResult getGeoParamMax(double& curveParam) override
    {
      curveParam = m_curveParam;
      return m_jobResult;
    }
    ::motion::core::job::JobResult setGeoStartDeriv(const motion::core::math::DerivOrder order, const double* startDeriv) override
    {
      memcpy(m_startDeriv[(int)order], startDeriv, sizeof(m_startDeriv[(int)order]));
      return m_jobResult;
    }
    ::motion::core::job::JobResult setGeoEndDeriv(const motion::core::math::DerivOrder   order, const double* endDeriv) override
    {
      memcpy(m_endDeriv[(int)order], endDeriv, sizeof(m_endDeriv[(int)order]));
      return m_jobResult;
    }

  private:
    std::array<::motion::core::cmd::AxisInfo, motion::core::MAX_AXES_PER_KIN> m_AxisInfo {{}};    ///< add. Axes info (COS,...)
    double m_curveParam {};                                                                     ///< the curveParameter
    ::motion::core::job::JobResult m_jobResult {::motion::core::job::JobResult::STS_OK};        ///< the result
    double m_startDeriv[3][motion::core::MAX_AXES_PER_KIN] {};                                  ///< gradient of the start slope
    double m_endDeriv[3][motion::core::MAX_AXES_PER_KIN] {};                                    ///< gradient of the end slope

  };

  /// @brief Mockup for the spline position
  class TestSplinePos : public test::MockGeoPoly5Pos
  {
  public:
    /// @brief Constructor
    TestSplinePos() = default;
    /// @brief Destructor
    virtual ~TestSplinePos() noexcept = default;
    // functions for spline position geometry mockup
    ::motion::core::job::JobResult setGeoStartDeriv(const motion::core::math::DerivOrder order, const ::motion::core::cmd::PositionT& startDeriv) override
    {
      m_startDerivPos[(int)order] = startDeriv;
      m_order = order;
      return m_jobResult;
    }
    ::motion::core::job::JobResult setGeoEndDeriv(const motion::core::math::DerivOrder order, const ::motion::core::cmd::PositionT& endDeriv) override
    {
      m_endDerivPos[(int)order] = endDeriv;
      m_order = order;
      return m_jobResult;
    }
    ::motion::core::job::JobResult setGeoParamMax(const double curveParam) override
    {
      m_curveParam = curveParam;
      return m_jobResult;
    }
    void setPosCapInfo(const ::motion::core::cmd::PosCap posCap) override
    {
      m_posCap = posCap;
    }

    /// @brief set a return value for the functions
    /// @param[in]  returnValue  the new return value
    virtual void setReturnValue(motion::core::job::JobResult returnValue)
    {
      m_jobResult = returnValue;
    }

    ::motion::core::job::JobResult getGeoParamMax(double& curveParam) override
    {
      curveParam = m_curveParam;
      return m_jobResult;
    }
    ::motion::core::cmd::PosCap getPosCapInfo() const override
    {
      return m_posCap;
    }

  private:
    ::motion::core::cmd::PosCap m_posCap {};                                              ///< position cabability info
    double m_curveParam = 0;                                                              ///< curve Parameter
    ::motion::core::job::JobResult m_jobResult = {::motion::core::job::JobResult::STS_OK};///< result
    ::motion::core::cmd::PositionT m_startDerivPos[3];                                    ///< gradients of the start
    ::motion::core::cmd::PositionT m_endDerivPos[3];                                      ///< gradients of the end
    ::motion::core::math::DerivOrder m_order = motion::core::math::DerivOrder::DER_0;     ///< gradient order
    ::motion::core::cmd::PositionT m_cornerPos {};                                        ///< position of the original corner
  };

  /// @brief SplineAddAxes mockup
  class TestSplineOri : public test::MockGeoBSplinePolytransOri
  {
  public:
    /// @brief Constructor
    TestSplineOri() = default;
    /// @brief Destructor
    virtual ~TestSplineOri() noexcept = default;
    // functions for spline additional axes geometry mockup
    ::motion::core::job::JobResult setGeoStartDeriv(const motion::core::math::DerivOrder order, const ::motion::core::cmd::OrientationT& startDeriv) override
    {
      m_startDerivOri[(int)order] = startDeriv;
      m_order = order;
      return m_jobResult;
    }
    ::motion::core::job::JobResult setGeoEndDeriv(const motion::core::math::DerivOrder order, const ::motion::core::cmd::OrientationT& endDeriv) override
    {
      m_endDerivOri[(int)order] = endDeriv;
      m_order = order;
      return m_jobResult;
    }
    ::motion::core::job::JobResult setGeoParamMax(const double curveParam) override
    {
      m_curveParam = curveParam;
      return m_jobResult;
    }
    void setOriCapInfo(const ::motion::core::cmd::OriCap oriCap) override
    {
      m_oriCap = oriCap;
    }
    /// @brief set a return value for the functions
    /// @param[in]  returnValue  the new return value
    virtual void setReturnValue(motion::core::job::JobResult returnValue)
    {
      m_jobResult = returnValue;
    }

    ::motion::core::job::JobResult getGeoParamMax(double& curveParam) override
    {
      curveParam = m_curveParam;
      return m_jobResult;
    }
    ::motion::core::cmd::OriCap getOriCapInfo() const override
    {
      return m_oriCap;
    }

  private:
    ::motion::core::cmd::OriCap m_oriCap {};                                              ///< orientation capability info
    double m_curveParam = 0;                                                              ///< curve Parameter
    ::motion::core::job::JobResult m_jobResult = {::motion::core::job::JobResult::STS_OK};///< result
    ::motion::core::cmd::OrientationT m_startDerivOri[3];                                 ///< gradients of the start
    ::motion::core::cmd::OrientationT m_endDerivOri[3];                                   ///< gradients of the end
    ::motion::core::math::DerivOrder m_order = motion::core::math::DerivOrder::DER_0;     ///< gradient order
  };

  /// @brief Mockup for the spline geometry
  class TestSplineGeometry : public test::MockGeometryReadWrite
  {
  public:
    /// @brief Constructor
    TestSplineGeometry() = default;
    /// @brief Destructor
    virtual ~TestSplineGeometry() noexcept = default;

    //functions for path geometry mockup
    virtual ::motion::core::job::JobResult getGeoKinPoseFromIpoParam(double way, ::motion::core::cmd::KinPose& pos, ::motion::core::job::PathReference ref = ::motion::core::job::PathReference::PATH_START) override
    {
      // Note for simplicity of the tests its not differed between AddAxes, geoPos, getGeoOri
      // This might be adapted in the future see also src\impl\geometry\geometry_handler.cpp
      double len {}, lenPos {getGeoPathLengthPos()}, lenOri {getGeoPathLengthOri()}, lenAddAxes {getGeoPathLengthAddAxes()};
      getGeoIpoLength(len);
      if (ref == ::motion::core::job::PathReference::PATH_END)
      {
        way = len - way;
      }
      if (lenPos > ::motion::core::geo::STD_GEO_EPS)
      {
        for (std::size_t i = 0; i < ::motion::core::MAX_POS_CRDS; ++i)
        {
          pos.m_pose.m_pos[i] = m_start.m_pose.m_pos[i] + (lenPos / len) * way * ((m_end.m_pose.m_pos[i] - m_start.m_pose.m_pos[i]) / lenPos);
        }
      }
      if (lenOri > ::motion::core::geo::STD_GEO_EPS)
      {
        Eigen::AngleAxisd oriDiff {m_start.m_pose.m_ori.conjugate()* m_end.m_pose.m_ori};
        oriDiff.angle() = way * lenOri / len / getRotToLinFactor() * motion::core::math::DEG_TO_RAD;
        pos.m_pose.m_ori = m_start.m_pose.m_ori * oriDiff;
      }
      if (lenAddAxes > ::motion::core::geo::STD_GEO_EPS)
      {
        for (std::size_t i = 0; i < ::motion::core::MAX_AXES_PER_KIN; ++i)
        {
          pos.m_axes[i] = m_start.m_axes[i] + (lenAddAxes / len) * way * ((m_end.m_axes[i] - m_start.m_axes[i]) / lenAddAxes);
        }
      }
      return m_jobResult;
    }
    virtual ::motion::core::job::JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& pos) const override
    {
      pos = m_start;
      return m_returnResult;
    }
    virtual ::motion::core::job::JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& pos) const override
    {
      pos = m_end;
      return m_returnResult;
    }
    virtual ::motion::core::job::JobResult getGeoDerivFromIpoParam(double way, ::motion::core::cmd::KinPose& deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, ::motion::core::job::PathReference ref = ::motion::core::job::PathReference::PATH_START) override
    {
      switch ((int)order)
      {
        case 0: return getGeoKinPoseFromIpoParam(way, deriv, ref);
        case 1:
        {
          ::motion::core::cmd::KinPoseAndDerivs kinPoseAndDerivs {};
          getGeoKinPoseDerivsAllFromIpoParam(way, kinPoseAndDerivs, order, ref);
          deriv = kinPoseAndDerivs.m_kinPoseDerivs.m_kinPoseD1.value();
          break;
        }
        case 2:
        {
          ::motion::core::cmd::KinPoseAndDerivs kinPoseAndDerivs {};
          getGeoKinPoseDerivsAllFromIpoParam(way, kinPoseAndDerivs, order, ref);
          deriv = kinPoseAndDerivs.m_kinPoseDerivs.m_kinPoseD2.value();
          break;
        }
        case 3:
        {
          ::motion::core::cmd::KinPoseAndDerivs kinPoseAndDerivs {};
          getGeoKinPoseDerivsAllFromIpoParam(way, kinPoseAndDerivs, order, ref);
          deriv = kinPoseAndDerivs.m_kinPoseDerivs.m_kinPoseD3.value();
          break;
        }
        default:
          deriv = ::motion::core::cmd::KinPose();
          break;
      }
      return m_returnResult;
    }
    virtual ::motion::core::job::JobResult getGeoKinPoseDerivsAllFromIpoParam(double ipoParam, ::motion::core::cmd::KinPoseAndDerivs& poseDerivs, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, ::motion::core::job::PathReference ref = ::motion::core::job::PathReference::PATH_START)
    {
      double length {};
      getGeoIpoLength(length);
      if (fabs(length) < ::motion::core::geo::STD_GEO_EPS)
      {
        return ::motion::core::job::JobResult::ERR_PATH_LENGTH_ZERO;
      }
      getGeoKinPoseFromIpoParam(ipoParam, poseDerivs.m_kinPose, ref);
      if (static_cast<std::uint64_t>(order) > 0)
      {
        ::motion::core::cmd::KinPose& deriv {poseDerivs.m_kinPoseDerivs.m_kinPoseD1.emplace()};
        if (m_derivIsSet)
        {
          deriv = m_deriv1;
        }
        else
        {
          double lenPos {getGeoPathLengthPos()}, lenOri {getGeoPathLengthOri()}, lenAddAxes {getGeoPathLengthAddAxes()};
          if (lenPos > ::motion::core::geo::STD_GEO_EPS)
          {
            for (std::size_t i = 0; i < ::motion::core::MAX_POS_CRDS; ++i)
            {
              deriv.m_pose.m_pos[i] = ((m_end.m_pose.m_pos[i] - m_start.m_pose.m_pos[i]) / lenPos) * (lenPos / length);
            }
          }
          if (lenOri > ::motion::core::geo::STD_GEO_EPS)
          {
            deriv.m_pose.m_ori.w() = 0.0;
            Eigen::AngleAxisd oriDiffMax {m_start.m_pose.m_ori.conjugate()* m_end.m_pose.m_ori};
            deriv.m_pose.m_ori.vec() = (lenOri > ::motion::core::geo::STD_GEO_EPS) ? m_start.m_pose.m_ori * oriDiffMax.axis() * motion::core::math::DEG_TO_RAD * (1.0 / getRotToLinFactor()) : Eigen::Vector3d(0.0, 0.0, 0.0);
            deriv.m_pose.m_ori.vec() *= (lenOri / length);
          }
          if (lenAddAxes > ::motion::core::geo::STD_GEO_EPS)
          {
            for (std::size_t i = 0; i < ::motion::core::MAX_AXES_PER_KIN; ++i)
            {
              deriv.m_axes[i] = ((m_end.m_axes[i] - m_start.m_axes[i]) / lenAddAxes) * (lenAddAxes / length);
            }
          }
        }
      }
      if (static_cast<std::uint64_t>(order) > 1)
      {
        poseDerivs.m_kinPoseDerivs.m_kinPoseD2 = (m_derivIsSet) ? m_deriv2 : ::motion::core::cmd::KinPose();
        poseDerivs.m_kinPoseDerivs.m_kinPoseD2.value().m_pose.m_ori.w() = 0.0;
      }
      if (static_cast<std::uint64_t>(order) > 2)
      {
        poseDerivs.m_kinPoseDerivs.m_kinPoseD3 = ::motion::core::cmd::KinPose();
        poseDerivs.m_kinPoseDerivs.m_kinPoseD3.value().m_pose.m_ori.w() = 0.0;
      }
      return m_returnResult;
    }
    virtual ::motion::core::job::JobResult getGeoIpoLength(double& ipoLength) override
    {
      if (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ)
      {
        ipoLength = getGeoPathLengthPos();
      }
      else if (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O)
      {
        ipoLength = sqrt(POW2(getGeoPathLengthPos()) + POW2(getGeoPathLengthOri()));
      }
      else if (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_A)
      {
        ipoLength = sqrt(POW2(getGeoPathLengthPos()) + POW2(getGeoPathLengthAddAxes()));
      }
      else if (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O_A)
      {
        ipoLength = sqrt(POW2(getGeoPathLengthPos()) + POW2(getGeoPathLengthOri()) + POW2(getGeoPathLengthAddAxes()));
      }
      return m_returnResult;
    }
    virtual ::motion::core::job::JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& newPos) override
    {
      m_start = newPos;
      return m_returnResult;
    }
    virtual ::motion::core::job::JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& newPos) override
    {
      m_end = newPos;
      return m_returnResult;
    }
    /// @brief set a return value for the functions
    /// @param[in]  returnValue  the new return value
    virtual void setDerivAtTrans(const ::motion::core::cmd::KinPose& deriv1, const ::motion::core::cmd::KinPose& deriv2)
    {
      m_deriv1 = deriv1;
      m_deriv2 = deriv2;
      m_derivIsSet = true;
    }
    /// @brief set a return value for the functions
    /// @param[in]  returnValue  the new return value
    virtual void setReturnValue(motion::core::job::JobResult returnValue)
    {
      m_returnResult = returnValue;
    }

    /// @brief set a return value for the getGeoPathLength() function
    /// @param[in]  returnValue  the new return value
    virtual void setGetGeoPathLengthReturnValue(motion::core::job::JobResult returnValue)
    {
      m_getGeoPathLengthReturnResult = returnValue;
      m_returnResult = returnValue;
    }
    virtual ::motion::core::job::GeoPosPathType getGeoPosPathType() const override
    {
      return m_pathType;
    }
    void setGeoPosPathType(motion::core::job::GeoPosPathType pathType)
    {
      m_pathType = pathType;
    }
    virtual ::motion::core::job::GeoOriPathType getGeoOriPathType() const override
    {
      return m_oriPathType;
    }
    void setGeoOriPathType(motion::core::job::GeoOriPathType pathType)
    {
      m_oriPathType = pathType;
    }
    virtual ::motion::core::job::GeoAddAxesPathType getGeoAddAxesPathType() const override
    {
      return m_addAxesPathType;
    }
    void setGeoAddAxesPathType(motion::core::job::GeoAddAxesPathType pathType)
    {
      m_addAxesPathType = pathType;
    }
    void setFeedGroup(::motion::core::cfg::FeedGroup feedGroup)
    {
      m_feedGroup = feedGroup;
    }
    ::motion::core::job::IGeoPos* getGeoPosItf() const override
    {
      return m_posPtr;
    }
    ::motion::core::job::IGeoOri* getGeoOriItf() const override
    {
      return m_oriPtr;
    }
    void setGeoOriItf(motion::core::job::IGeoOri* oriItf)
    {
      m_oriPtr = oriItf;
    }
    ::motion::core::job::IGeoAddAxes* getGeoAddAxesItf() const override
    {
      return m_addAxsPtr;
    }
    ::motion::core::job::JobResult getGeoPosPathLength(double& wayPosMax) override
    {
      wayPosMax = getGeoPathLengthPos();
      return m_jobResult;
    }
    ::motion::core::job::JobResult getGeoOriPathLength(double& wayOriMax) override
    {
      wayOriMax = getGeoPathLengthOri();
      return m_jobResult;
    }
    ::motion::core::job::JobResult getGeoAddAxesPathLength(double& wayAddMax) override
    {
      wayAddMax = getGeoPathLengthAddAxes();
      return m_jobResult;
    }

  private:
    double getGeoPathLengthPos()
    {
      double len {};
      for (std::size_t i = 0; i < ::motion::core::MAX_POS_CRDS; ++i)
      {
        len += POW2(m_end.m_pose.m_pos[i] - m_start.m_pose.m_pos[i]);
      }
      return sqrt(len);
    }

    double getGeoPathLengthOri()
    {
      Eigen::AngleAxisd oriDiffMax {m_start.m_pose.m_ori.conjugate()* m_end.m_pose.m_ori};
      return oriDiffMax.angle() * motion::core::math::RAD_TO_DEG * getRotToLinFactor();
    }

    double getGeoPathLengthAddAxes()
    {
      double len {};
      for (std::size_t i = 0; i < ::motion::core::MAX_AXES_PER_KIN; ++i)
      {
        if (getKinPoseInfo().m_axisInfo[i] == ::motion::core::cmd::AxisInfo::LIN_AXIS)
        {
          len += POW2(m_end.m_axes[i] - m_start.m_axes[i]);
        }
        else if (getKinPoseInfo().m_axisInfo[i] == ::motion::core::cmd::AxisInfo::ROT_AXIS)
        {
          len += POW2((m_end.m_axes[i] - m_start.m_axes[i])*getRotToLinFactor());
        }
      }
      return sqrt(len);
    }

    ::motion::core::cmd::KinPose m_start {};                    ///< start position
    ::motion::core::cmd::KinPose m_end {};                      ///< end position
    ::motion::core::cmd::KinPose m_deriv1 {};                   ///< first derivative at transition
    ::motion::core::cmd::KinPose m_deriv2 {};                   ///< second derivative at transition
    bool m_derivIsSet {false};                                  ///< was a derivative set for transition?
    ::motion::core::cfg::FeedGroup m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ;    ///< local active FeedGroup
    ::motion::core::math::DerivOrder m_order {};

    ::motion::core::job::GeoPosPathType m_pathType            = ::motion::core::job::GeoPosPathType::SPLINE;     ///< path type of geometry
    ::motion::core::job::GeoOriPathType m_oriPathType         = ::motion::core::job::GeoOriPathType::SLERP;      ///< path type of ori geometry
    ::motion::core::job::GeoAddAxesPathType m_addAxesPathType = ::motion::core::job::GeoAddAxesPathType::LINEAR; ///< path type of add axes geometry
    TestSplinePos m_splinePos;
    motion::core::job::IGeoPos* m_posPtr = &m_splinePos;
    TestSplineOri m_splineOri;
    motion::core::job::IGeoOri* m_oriPtr = &m_splineOri;
    TestSplineAddAxs m_addAxs;
    motion::core::job::IGeoAddAxes* m_addAxsPtr = &m_addAxs;

    ::motion::core::job::JobResult m_returnResult {::motion::core::job::JobResult::STS_OK};
    ::motion::core::job::JobResult m_getGeoPathLengthReturnResult {::motion::core::job::JobResult::STS_OK};
  };

  class TestCmd : public test::MockCmdKin
  {
  public:
    /// @brief Constructor
    /// @param[in]  jo    optional JobObject to be returned, when JobObjPolyTrans is requested
    explicit TestCmd(motion::core::job::IJobObject* jo = nullptr): m_jo(jo)
    {}

    /// @brief Destructor
    ~TestCmd() noexcept = default;

    motion::core::job::IJobObject* getJobObject(motion::core::IAmCreatable::IDType jobObjectId) const final
    {
      return (std::string(jobObjectId) == motion::core::transition::JOB_OBJECT_POLY_TRANS_ID) ? m_jo : nullptr;
    }

    /// @brief Mockup of the backward transformation PCS -> MCS.
    ///
    /// The PCS of this command is described by the frame set via setPcsFrameInMcs().
    motion::core::job::JobResult runBwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos,
                                                    motion::core::cmd::CoordSys /*inputCOS*/, motion::core::cmd::CoordSys /*outputCOS*/) final
    {
      outputPos.m_pose.m_pos = m_pcsFrameInMcs.m_pose.m_ori * inputPos.m_pose.m_pos + m_pcsFrameInMcs.m_pose.m_pos;
      outputPos.m_pose.m_ori = m_pcsFrameInMcs.m_pose.m_ori * inputPos.m_pose.m_ori;
      for (std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; ++i)
      {
        outputPos.m_axes[i] = inputPos.m_axes[i] + m_pcsFrameInMcs.m_axes[i];
      }
      return m_bwdTrafoResult;
    }

    /// @brief Mockup of the forward transformation MCS -> PCS (inverse of the backward transformation).
    motion::core::job::JobResult runFwdTrafoJobList(const motion::core::cmd::KinPose& inputPos, motion::core::cmd::KinPose& outputPos,
                                                    motion::core::cmd::CoordSys /*inputCOS*/, motion::core::cmd::CoordSys /*outputCOS*/) final
    {
      const Eigen::Quaterniond oriInv {m_pcsFrameInMcs.m_pose.m_ori.conjugate()};
      outputPos.m_pose.m_pos = oriInv * (inputPos.m_pose.m_pos - m_pcsFrameInMcs.m_pose.m_pos);
      outputPos.m_pose.m_ori = oriInv * inputPos.m_pose.m_ori;
      for (std::uint32_t i = 0; i < motion::core::MAX_AXES_PER_KIN; ++i)
      {
        outputPos.m_axes[i] = inputPos.m_axes[i] - m_pcsFrameInMcs.m_axes[i];
      }
      return m_fwdTrafoResult;
    }

    /// @brief set the frame that describes the PCS of this command within the MCS
    /// @param[in]  frame   frame of the PCS of this command, expressed in the MCS
    void setPcsFrameInMcs(const motion::core::cmd::KinPose& frame) { m_pcsFrameInMcs = frame; }

    /// @brief set the result that is returned by runBwdTrafoJobList()
    void setBwdTrafoResult(motion::core::job::JobResult res) { m_bwdTrafoResult = res; }

    /// @brief set the result that is returned by runFwdTrafoJobList()
    void setFwdTrafoResult(motion::core::job::JobResult res) { m_fwdTrafoResult = res; }

  private:
    motion::core::job::IJobObject* m_jo {};   ///< JobObject to be returned, when JobObjPolyTrans is requested
    motion::core::cmd::KinPose m_pcsFrameInMcs {};                                          ///< frame of the PCS of this command, expressed in the MCS
    motion::core::job::JobResult m_bwdTrafoResult {motion::core::job::JobResult::STS_OK};   ///< result of runBwdTrafoJobList()
    motion::core::job::JobResult m_fwdTrafoResult {motion::core::job::JobResult::STS_OK};   ///< result of runFwdTrafoJobList()
  };

  class TestJOFeedGroup : public test::MockJOFeedGroup
  {
  public: // methods
    virtual ::motion::core::job::JobResult checkPartOfFeedGroup(bool& isPart, ::motion::core::job::KinPoseSubset const subset) const override
    {
      isPart = false;
      switch (subset)
      {
        case ::motion::core::job::KinPoseSubset::POSITION:
          isPart = true;
          break;
        case ::motion::core::job::KinPoseSubset::ORIENTATION:
          if ((m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O) || (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O_A))
          {
            isPart = true;
          }
          break;
        case ::motion::core::job::KinPoseSubset::ADD_AXES:
          if ((m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_A) || (m_feedGroup == ::motion::core::cfg::FeedGroup::FG_XYZ_O_A))
          {
            isPart = true;
          }
          break;
        default:
          return ::motion::core::job::JobResult::ERR_INVALID_PARAMETER;
      }
      return ::motion::core::job::JobResult::STS_OK;
    }
    virtual motion::core::job::JobResult stripKinPose(motion::core::cmd::KinPose& kinPose) override
    {
      switch (m_feedGroup)
      {
        case ::motion::core::cfg::FeedGroup::FG_XYZ:
          kinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0};
          std::memset(kinPose.m_axes, 0, sizeof(kinPose.m_axes));
          break;
        case ::motion::core::cfg::FeedGroup::FG_XYZ_A:
          kinPose.m_pose.m_ori.coeffs() = {1.0, 0.0, 0.0, 0.0};
          break;
        case ::motion::core::cfg::FeedGroup::FG_XYZ_O:
          std::memset(kinPose.m_axes, 0, sizeof(kinPose.m_axes));
          break;
        case ::motion::core::cfg::FeedGroup::FG_XYZ_O_A:
          break;
        default:
          return ::motion::core::job::JobResult::ERR_NOK;
      }
      return ::motion::core::job::JobResult::STS_OK;
    };
    virtual motion::core::job::JobResult overwriteFeedGroup(::motion::core::cfg::FeedGroup fg) override    { m_feedGroup = fg; return motion::core::job::JobResult::STS_OK; };
    virtual motion::core::job::JobResult addToFeedGroup(::motion::core::job::KinPoseSubset addSubset) override
    {
      switch (m_feedGroup)
      {
        case ::motion::core::cfg::FeedGroup::FG_XYZ:
          if (::motion::core::job::KinPoseSubset::ADD_AXES == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_A;
          if (::motion::core::job::KinPoseSubset::ORIENTATION == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_O;
          break;

        case ::motion::core::cfg::FeedGroup::FG_XYZ_O:
          if (::motion::core::job::KinPoseSubset::ADD_AXES == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_O_A;
          break;

        case ::motion::core::cfg::FeedGroup::FG_XYZ_A:
          if (::motion::core::job::KinPoseSubset::ORIENTATION == addSubset) m_feedGroup = ::motion::core::cfg::FeedGroup::FG_XYZ_O_A;
          break;
        default:
          return motion::core::job::JobResult::ERR_NOK;
      }
      return motion::core::job::JobResult::STS_OK;
    }
  private:
    ::motion::core::cfg::FeedGroup m_feedGroup {::motion::core::cfg::FeedGroup::FG_XYZ}; ///< FeedGroup
  };

private: // data
  /// @brief test structure of geometry path
  struct TestPathGeometry
  {
    ::motion::core::cmd::KinPose   m_start {};           ///< start coordinates
    ::motion::core::cmd::KinPose   m_end {};             ///< end coordinates
    std::vector<::motion::core::cmd::KinPose> m_derTrans {};   ///< set derivative at transition point
  };

  /// @brief test structure for belt sync control flag tests
  struct TestBeltSyncCtrlFlag
  {
    motion::core::BeltSyncControlFlags m_beltSyncCntrlFlag {motion::core::BeltSyncControlFlags::UNDEF};  ///< belt sync control flag
    motion::core::BeltSyncControlFlags m_expBSCntrlFlag {motion::core::BeltSyncControlFlags::UNDEF};  ///< expected belt sync control flag
    motion::core::BeltSyncControlFlags m_expBSCntrlFlagInsertCmd {motion::core::BeltSyncControlFlags::UNDEF};  ///< expected belt sync control flag for the inserted command
  };

  /// @brief test structure for a coordinate system change between pre and post corner command
  struct TestCosChange
  {
    bool m_active {false};                                  ///< simulate a COS change between pre and post corner command
    ::motion::core::cmd::KinPose m_framePostPcsInMcs {};    ///< frame of the post corner PCS, expressed in the MCS (which is the PCS of the pre corner command in this test)
  };

  /// @brief test case structure
  struct TestCase
  {
    const wchar_t* m_name {};                               ///< name of the test case
    TestPathGeometry m_geoPath {};                          ///< first geometry path (cmd1)
    TestPathGeometry m_geoPathNext {};                      ///< second geometry path (cmd1)
    ::motion::core::cmd::OptionPolyTransT m_polyTransOpt {};///< polynomial transition options
    ::motion::core::cfg::FeedGroup m_feedGroup {::motion::core::cfg::FeedGroup::FG_XYZ};    ///< feedGroup for ipoParam and polyTrans calculations
    bool m_preventPolyTrans {false};                        ///< prevent that a polynomial transition is inserted
    TestBeltSyncCtrlFlag m_beltSyncCtrlFlag {};             ///< belt sync control flag test data
    ::motion::core::job::JobResult m_result {::motion::core::job::JobResult::STS_OK};       ///< test result
    ::motion::core::cmd::KinPose m_insStartPos {};          ///< calculated start position of the inserted command
    ::motion::core::cmd::KinPose m_insEndPos {};            ///< calculated end position of the inserted command
    bool m_checkExp {false};                                ///< check expected kinPoses
    bool m_expInsertedPolynomial {true};                    ///< expect that a polynomial was inserted
    bool m_checkTrans {true};                               ///< should check kinPose and its derivatives at transition points?
    bool m_doPlot {false};                                  ///< should plot some curves?
    bool m_geoPathLengthError {false};                      ///< return an error return code on the call of the getGeoPathLength() function
    TestCosChange m_cosChange {};                           ///< coordinate system change between pre and post corner command
  };

  /// @brief test environment structure
  struct Testenv
  {
    TestCmd m_testCmd;                                            ///< some dummy command has intern an MockJobDataHandler
    ::motion::core::ICmdPtr m_cmdPtr {&m_testCmd};                ///< JobData for the command
    TestObj m_obj;                                                ///< some mockup kinematics object
    ::motion::core::IObjPtr m_objPtr {&m_obj};                    ///< JobData for the kinematics object
    test::MockJobListRun m_jobList;                               ///< Test jobList
    test::MockJobDataHandler m_jdhNext;                           ///< Job data handler of next command
    ::motion::core::transition::JobObjPolyTrans m_polyTrans;      ///< test subject JobPolyTrans
    ::motion::core::transition::JobObjPolyTrans m_polyTrans2;     ///< second test subject JobPolyTrans
    TestCmd m_testNextCmd {&m_polyTrans2};                        ///< some dummy next command with second test subject of JobPolyTrans
    TestSplineGeometry m_geoPre;                                  ///< mockup geometry handler for pre corner command
    TestSplineGeometry m_geoPost;                                 ///< mockup geometry handler for post corner command
    ::motion::core::IGeometryReadWritePtr m_iGeoPre {&m_geoPre};  ///< geometry interface to geometry handler for pre corner command
    ::motion::core::IGeometryReadWritePtr m_iGeoPost {&m_geoPost};///< geometry interface to geometry handler for post corner command
    ::motion::core::job::JobObjGeoPoly5Pos m_geoPolyPos;          ///< jobObject with sub geometry interface for position of inserted polynomial
    ::motion::core::job::JobObjGeoBSplinePolytransOri m_geoPolyOri;          ///< jobObject with sub geometry interface for orientation of inserted polynomial
    ::motion::core::job::JobObjGeoPoly5AddAxes m_geoPolyAdd;      ///< jobObject with sub geometry interface for add axes of inserted polynomial
    ::motion::core::job::GeometryHandler m_geoPoly;               ///< geometry handler for inserted polynomial command
    ::motion::core::IGeometryReadWritePtr m_iGeoPoly {&m_geoPoly};///< geometry interface to geometry handler for inserted polynomial command
    TestJOFeedGroup m_feedGroup;                            ///< mockup of feedGroup for polynomial command option
    ::motion::core::IJobObjFeedGroupPtr m_iFeedGroup {&m_feedGroup};///< interface to mockup of feedGroup
    test::MockKinCfg m_kinCfgMock {};                              ///< mockup kinematics configuration
    ::motion::core::ObjKinCfg m_kinCfg {&m_kinCfgMock};            ///< kinematics configuration
    test::MockCmdFrame m_cmdFrameForInsertedCmd;                  ///< command frame for inserted command
    motion::core::BeltSyncControlFlagsJD m_beltsyncCtrlFlagJD;               ///< belt sync control flag job data
    motion::core::BeltSyncControlFlagsJD m_beltsyncCtrlFlagJDInsertedCmd;    ///< belt sync control flag job data for inserted command
    TestInsertCmdHelper m_insertCmdHelper;                        ///< insert command helper to insert a new polynomial transition command
    ::motion::core::IInsertCmdHelperPtr m_iInsertCmdHelperPtr {&m_insertCmdHelper}; ///< interface to insert command helper

    /// @brief Constructor to init all the test environment
    /// @param[in]  test        pointer to the test
    /// @param[in]  testCase    data of current test case
    explicit Testenv(TestJobObjPolyTrans* test, const TestCase& testCase);
  };

public:


private:

  TestObj m_obj;

private: // method

  /// @brief Execute all error test cases.
  /// @return  S_OK, when the test was successful
  HRESULT testInitialization();

  /// @brief Test for simple job object tests with unregistered data and error test cases (lookAhead, InserCmdHelper, ...).
  /// @return  S_OK, when the test was successful
  HRESULT simpleTest();

  /// @brief Run single test case
  /// @param[in]  test         single test case data
  /// @return  S_OK, when the test was successful
  HRESULT runSingleTestCase(const TestCase &test);

  /// @brief run some test cases
  /// @return  S_OK, when the test was successful
  HRESULT runTestCases();


  /// @brief check if transition between pre and post corner is c2 continuous
  /// @return  S_OK, when the test was successful
  HRESULT checkTransitionPoints(Testenv& env, const TestCase& test);

  /// @brief plot kinPose and its derivatives at all three commands
  /// @return  S_OK, when the test was successful
  HRESULT plotTestCase(Testenv& env);

  /// @brief Calc numerical kinPose derivatives by backward difference between kPAD2 and kPAD1
  /// @param kPAD1      last kinPoseDerivs
  /// @param kPAD2      current kinPoseDerivs to be calculated
  /// @param stepSize   stepSize
  void kinPoseDerivNumerical(const ::motion::core::cmd::KinPoseAndDerivs& kPAD1, ::motion::core::cmd::KinPoseAndDerivs& kPAD2, const double stepSize);

  /// @brief Remove entries from the kinPose structure where no capability is given.
  /// @param kinPose     kinPose structure that has to be adjust
  /// @param kinPoseInfo kinPoseInfo describing the capabilities
  void stripKinPoseCapability(::motion::core::cmd::KinPose& kinPose, const ::motion::core::cmd::KinPoseInfo kinPoseInfo);

  /// @brief Transforms a kinPose from the MCS into the local PCS that is described by the given frame.
  /// @param frame       frame of the local PCS, expressed in the MCS
  /// @param poseInMcs   kinPose in the MCS
  /// @return the kinPose in the local PCS
  static ::motion::core::cmd::KinPose toLocalPcs(const ::motion::core::cmd::KinPose& frame, const ::motion::core::cmd::KinPose& poseInMcs);

  /// @brief Transforms a kinPose from the local PCS that is described by the given frame into the MCS.
  /// @param frame       frame of the local PCS, expressed in the MCS
  /// @param poseInPcs   kinPose in the local PCS
  /// @return the kinPose in the MCS
  static ::motion::core::cmd::KinPose toMcs(const ::motion::core::cmd::KinPose& frame, const ::motion::core::cmd::KinPose& poseInPcs);

  /// @brief Transforms a kinPose derivative from the local PCS that is described by the given frame into the MCS.
  ///
  /// Derivatives are free vectors, so only the rotational part of the frame is applied. The orientation derivative holds an
  /// angular velocity/acceleration in the imaginary part of the quaternion and therefore is rotated as a vector as well.
  /// @param frame        frame of the local PCS, expressed in the MCS
  /// @param derivInPcs   kinPose derivative in the local PCS
  /// @return the kinPose derivative in the MCS
  static ::motion::core::cmd::KinPose toMcsDeriv(const ::motion::core::cmd::KinPose& frame, const ::motion::core::cmd::KinPose& derivInPcs);

  /// @brief Aligns the sign of the orientation quaternion of the given kinPose to the one of the reference kinPose.
  ///
  /// Unit quaternions are a double cover of SO(3), so q and -q describe exactly the same orientation. Since the kinPose
  /// comparison is done component wise, the sign has to be aligned before comparing to avoid spurious test failures.
  /// @param kinPose     kinPose whose orientation sign is aligned
  /// @param reference   reference kinPose defining the expected sign
  static void alignOriSign(::motion::core::cmd::KinPose& kinPose, const ::motion::core::cmd::KinPose& reference);

  /// @brief check belt sync control flags.
  /// @return  S_OK, when the test was successful
  HRESULT checkBeltSyncFlags(Testenv& env, const TestBeltSyncCtrlFlag &test);

  /// @brief Check if the distance parameters can be read via the generic TransitionPathAdaptFct interface.
  /// @param[in]  polyTrans      the polynomial transition job object
  /// @param[in]  testCmd        the test command providing the job data handler
  /// @return  S_OK, when the test was successful
  HRESULT checkTransitionPathAdaptFctInterface(::motion::core::transition::JobObjPolyTrans& polyTrans, ::motion::core::cmd::kin::IKinCmd& testCmd);
};
