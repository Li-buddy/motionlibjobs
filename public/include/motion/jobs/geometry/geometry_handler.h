#pragma once

/// @file
///
/// This header file is part of the motion library and implements the geometry handler
/// for calculating and distributing geometry data of position, orientation and additional axes parts.
///
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/rhidjQ">https://inside-docupedia.bosch.com/confluence/x/rhidjQ</a>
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
#include "motion/jobs/interface/i_geometry_read_write.h"
#include "motion/jobs/interface/i_geo_pos.h"
#include "motion/jobs/interface/i_geo_ori.h"
#include "motion/jobs/interface/i_geo_add_axes.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/geometry/reparametrization.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      // ---------------------------------------------------------------------------
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      /// @brief This is the class definition of geometry handler that combines
      ///        position, orientation and additional axes geometry functionality.
      class GeometryHandler : public IGeometryReadWrite
      {
      public: // methods

        /// @brief Constructor
        explicit GeometryHandler() = default;
        /// @brief Destructor
        virtual ~GeometryHandler() noexcept = default;

        /// @brief set the additional informations of the kinematics pose: axes meanings, position and orientation capabilities, coordinate system.
        /// @param[in]  kinPosInfo  additional informations of the kinematics pose
        void setKinPoseInfo(const ::motion::core::cmd::KinPoseInfo& kinPoseInfo);

        // Implementation of IGeometryReadWrite interface
        // ************************************************

        JobResult setGeoKinPoseStart(const ::motion::core::cmd::KinPose& newKinPose) final;
        JobResult setGeoKinPoseEnd(const ::motion::core::cmd::KinPose& newKinPose) final;

        IGeoPos* getGeoPosItf() const final;
        IGeoOri* getGeoOriItf() const final;
        IGeoAddAxes* getGeoAddAxesItf() const final;

        // Implementation of IGeometryRead interface
        // ************************************************

        JobResult getGeoKinPoseFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& kinPose, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& kinPose) const final;
        JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& kinPose) const final;
        JobResult getGeoDerivFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoKinPoseDerivsAllFromIpoParam(double ipoParam, ::motion::core::cmd::KinPoseAndDerivs& poseDerivs, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_3, PathReference ref = PathReference::PATH_START) final;
        JobResult getGeoPathLength(double& pathLength) final;
        JobResult getGeoIpoLength(double& ipoLength) final;
        JobResult getGeoPosPathLength(double& wayPosMax) final;
        JobResult getGeoOriPathLength(double& wayOriMax) final;
        JobResult getGeoAddAxesPathLength(double& wayAddMax) final;
        GeoPosPathType getGeoPosPathType() const final;
        GeoOriPathType getGeoOriPathType() const final;
        GeoAddAxesPathType getGeoAddAxesPathType() const final;
        const ::motion::core::cmd::KinPoseInfo getKinPoseInfo( ) const final;
        const ::motion::core::cmd::KinPoseInfo& getKinCapInfo() const final;
        double getRotToLinFactor() const final;
        JobResult getFlagPosMove(bool& flagPosMove) final;
        JobResult getFlagOriMove(bool& flagOriMove) final;
        JobResult getFlagAddAxesMove(bool& flagAddAxesMove) final;

        // public methods of the class
        // ************************************************

        /// @brief set the interface with only the position part of the geometry
        /// @param[in] geoPosItf        position interface
        void setGeoPosItf(IGeoPos* geoPosItf);

        /// @brief set the interface with only the orientation part of the geometry
        /// @param[in] geoOriItf        orientation interface
        void setGeoOriItf(IGeoOri* geoOriItf);

        /// @brief set the interface with only the additional axes part of the geometry
        /// @param[in] geoAddAxesItf    additional axes interface
        void setGeoAddAxesItf(IGeoAddAxes* geoAddAxesItf);

        /// @brief set the feedGroup interface (to overwrite the feedGroup, when required)
        /// @param[in] iFeedGroup     new feedGroup interface
        void setFeedgroupItf(IJobObjFeedGroup* iFeedGroup);

        /// @brief Sets the type for single or group parametrization in the geometry handler.
        ///        With SINGLE_PARAMETRIZATION the geometry handler calculates a single parameter each for position, orientation and additional axes.
        ///        In GROUP_PARAMETRIZATION the three parts position, orientation and additional axes work and get the same one single parameter.
        /// @param[in] groupGeometry     group geometry parametrization to set
        void setGroupParGeometry(cmd::GroupParamGeometry groupGeometry);

        /// @brief set the rotToLinFactor
        /// @param[in] rotToLinFactor    factor to convert a rotational way into a translational way
        void setRotToLinFactor(double rotToLinFactor);

      private: // methods

        /// @brief Checks if the geometry data is valid and recalculates it if necessary
        /// @return     STATUS_OK, when okay.
        JobResult checkAndRecalcGeoData();

        /// @brief Checks, if a recalculation is necessary
        /// @return true, if a recalculation is necessary
        bool isRecalcNecessary();

        /// @brief function for lambda context used in reparametrization class to initialize the corresponding table
        /// between par1 and par2. The function calls the sub geometry interfaces for pos, ori and add axes.
        /// After that the returned kinPose will be stripped for feedGroup and capabilities.
        /// @param par      parameter for the geometry function (could be a curve parameter or an ipo way, depending from calling instance)
        /// @param order    degree of the derivation (0 means the function itself)
        /// @param kinPose  result in form of a kinPose. It is kinPose(par)
        void calcKinPose(double par, motion::core::math::DerivOrder order, motion::core::cmd::KinPose& kinPose);

        /// @brief calculates the derivatives up to a given order of derivative. Delivers the derivatives regarding to the interpolation parameter.
        /// @param[in]  ipoParam          ipoParam at which derivatives are wanted
        /// @param[out] derivsIpoParam    wanted all kinPose derivatives according ipoParameter
        /// @param[in]  order             maximum order of derivatives
        /// @param[in]  ref               reference where ipoParam is regarding to
        /// @return success or error
        JobResult getKinPoseDerivsAllAccordIpoParam(double ipoParam, ::motion::core::cmd::KinPoseDerivs& derivsIpoParam, motion::core::math::DerivOrder order, PathReference ref);

        /// @brief calculates the derivatives up to a given order of derivative directly. Delivers the derivatives regarding to the given parameter.
        /// @param[in]  param         parameter (must be in form where derivative functions are defined on)
        /// @param[out] derivsParam   wanted all kinPose derivatives according internal parameter (e.g. wayAll or curveParam)
        /// @param[in]  order         maximum order of derivative
        /// @param[in]  ref           reference where param is regarding to
        /// @return success or error
        JobResult getKinPoseDerivsAllAccordParam(double param, motion::core::cmd::KinPoseDerivs& derivsParam, motion::core::math::DerivOrder order, PathReference ref);

        /// @brief calculates the derivatives up to a given order of derivative directly. Delivers the derivatives regarding to the given parameter.
        /// @param[in]  param             parameter (must be in form where derivative functions are defined on)
        /// @param[out] derivsSubParam    wanted all kinPose derivatives according to its related sub parameters (e.g. kinPose.m_pose.m_ori according paramOri, ...)
        /// @param[in]  order             maximum order of derivative
        /// @param[in]  ref               reference where param is regarding to
        /// @return success or error
        JobResult getKinPoseDerivsAllAccordSubParam(double param, motion::core::cmd::KinPoseDerivs& derivsSubParam, motion::core::math::DerivOrder order, PathReference ref);

        /// @brief calculates one kinPose or one derivative according sub parameter (wayPos, wayOri, wayAdd or curveParam) at internal intermediate parameter (e.g. wayAll or curveParam).
        /// @param[in]  param            internal intermediate parameter (e.g. wayAll or curveParam)
        /// @param[out] derivSubParam    wanted kinPose derivative according to its related sub parameters (e.g. kinPose.m_pose.m_ori according paramOri, ...)
        /// @param[in]  order            order of derivative
        /// @param[in]  ref              reference where param is regarding to
        /// @return
        JobResult getKinPoseOrDerivAccordSubParam(double param, motion::core::cmd::KinPose& derivSubParam, motion::core::math::DerivOrder order, PathReference ref);

        /// @brief check function for optional derivatives avoiding nullopt access.
        /// @param[in]  order             order of derivative
        /// @param[in]  derivsOptional    optional derivatives to check
        /// @return success or error
        JobResult checkOptionalDerivsConsistency(motion::core::math::DerivOrder order, motion::core::cmd::KinPoseDerivs derivsOptional);


        // private methods for special linear reparametrization: parameter (e.g. wayAll or curvePar) to sub parameters (e.g. wayPos, wayOri, wayAdd, curvePar)
        // **********************************************************************************************************************************************************

        /// @brief Converts the given derivatives according to sub parameters (e.g. wayPos, wayOri, wayAdd, curvePar) to derivatives according to the other parametrization of parameter (e.g. wayAll or curvePar).
        /// @param[in]  kinPoseDerivsParSub       up to three derivatives according sub parameters
        /// @param[out] kinPoseDerivsPar          up to three derivatives according parameters. Will have the same dimension of derivatives as kinPoseDerivsParSub.
        void convDerivsParSubToDerivsPar(const ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsParSub, ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar);

       /// @brief get the sub parameter for position by given parameter (e.g. wayAll or curvePar)
       /// @param[in]  par   parameter (e.g. wayAll or curvePar)
       /// @return     sub parameter for position
        virtual double getParSubPosByPar(double par);

        /// @brief get the sub parameter for orientation by given parameter (e.g. wayAll or curvePar)
        /// @param[in]  par   parameter (e.g. wayAll or curvePar)
        /// @return     sub parameter for orientation
        virtual double getParSubOriByPar(double par);

        /// @brief get the sub parameter for additional axes by given parameter (e.g. wayAll or curvePar)
        /// @param[in]  par   parameter (e.g. wayAll or curvePar)
        /// @return     sub parameter for additional axes
        virtual double getParSubAddAxesByPar(double par);


      private: // data

        IGeoPos* m_iGeoPos {};                                          ///< geometry sub interface for position part
        IGeoOri* m_iGeoOri {};                                          ///< geometry sub interface for orientation part
        IGeoAddAxes* m_iGeoAddAxes {};                                  ///< geometry sub interface for additional axes part
        IJobObjFeedGroup* m_iFeedGroup {};                              ///< pointer to the feedGroup interface (may be nullptr)
        cmd::GroupParamGeometry m_groupParGeometry {};                  ///< group geometry parametrization
        motion::core::geo::Reparametrization m_reparam {};              ///< reparametrization object for ipo param to param and vice versa
        double m_rotToLinFactor {1.0};                                  ///< factor to convert a rotational way into a translational way


        double m_ipoParMax {0.0};                                       ///< max interpolation "length" of the geometry (feed-group considered)
        double m_wayAllMax {0.0};                                       ///< max path "length" of all geometry parts

        double m_factorGeoToPosSubGeo {0.0};                            ///< it is: wayAll * m_factorGeoToPosSubGeo = waySubPos
        double m_factorGeoToOriSubGeo {0.0};                            ///< it is: wayAll * m_factorGeoToOriSubGeo = waySubOri
        double m_factorGeoToAddAxesSubGeo {0.0};                        ///< it is: wayAll * m_factorGeoToAddAxesSubGeo = waySubAdd

        const PathType m_pathType {PathType::LINEAR};                             ///< general path type of movement
        motion::core::cmd::CoordSys m_COS {motion::core::cmd::CoordSys::UNDEF};   ///< referring coordinate system of kinPoseInfo
        motion::core::cmd::KinPoseInfo m_kinCapInfo {};                   ///< capabilities of the kinematics including axisInfo and coordSys

        std::uint32_t m_consistCntPos {0};                                             ///< consistency counter for position part
        std::uint32_t m_consistCntOri {0};                                             ///< consistency counter for orientation part
        std::uint32_t m_consistCntAddAxes {0};                                         ///< consistency counter for additional axes part
      };
    }
  }
}
