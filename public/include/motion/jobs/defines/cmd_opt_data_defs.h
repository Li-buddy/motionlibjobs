#pragma once

// ---------------------------------------------------------------------------
//
//! @file       cmd_opt_data_defs.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines basic structs which
//! are used in the command options.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/defines/motionsystem_defs.h"
#include "motion/kinematics/defines/eigen3.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/jobs/job_named_type.h"
#include "motion/core/extension/i_kin_cfg.h"
#include "motion/kinematics/defines/joint_trafo_defs.h"
#include "motion/jobs/defines/kin_basic_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h" // add additional cmd data types to known job data types


#include <string>

#include "cmd_opt_data_defs_celix.h"

namespace motion
{
  namespace core
  {
    namespace cmd
    {
      //! @brief Blending distances of the commands in length
      struct OptionBlendingT
      {
        double m_d1 = 0.0;         //!< blending distance command 1
        double m_d2 = 0.0;         //!< blending distance command 2
      };

      /// @brief all data of selected tool
      struct OptionTLDT
      {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW                    ///!< https://eigen.tuxfamily.org/dox/group__TopicStructHavingEigenMembers.html
        cmd::OriCap m_rotationCap {cmd::OriCap::NO_ORI};   ///!< provides general information about the tool rotation
        Eigen::Quaterniond m_rotation {};                  ///!< rotation of tool between TCP and flange represented by quarternion
        Eigen::Vector3d m_offset {};                       ///!< tool offset between TCP and tool holder
        double m_edgeRadius;                               ///!< tool edge radius
        cfg::ToolDataEdgeOri m_edgeOri;                    ///!< tool edge orientation
        ::std::string m_orgSetName {};                     ///!< name of the set/group, that have been programmed original
      };

      //! @brief PCS set or group data for the active CS
      struct OptionPCST
      {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW                    //!< https://eigen.tuxfamily.org/dox/group__TopicStructHavingEigenMembers.html
        bool m_isToolCorr = false;                         //!< is this data for a coordinate system with tool correction?
        cmd::OriCap m_rotationCap {cmd::OriCap::NO_ORI};   //!< provides general information about the PCS rotation
        Eigen::Quaterniond m_rotation {};                  //!< rotation representes by quarternion
        Eigen::Vector3d m_translation {};                  //!< translation represented
        double m_ofsAddAxes[MAX_ADD_CRDS]{};               //!< offset of additional axes
        ::std::string m_orgSetName{};                      //!< name of the set/group, that have been programmed original
      };

      //! @brief MCS properties for transformation
      struct OptionMCST
      {
        ::std::string m_trafoName{};                      ///< name of the joint transformation which should be activated
        const joint_trafo::ParamValues* m_parameters{};   ///< pointer into the kinematics configuration to the parameters of the axis transformation to be activated
        bool m_isEternal {false};                         ///< is this the eternal command option?
        std::map<std::string, double> m_axsOffset;        ///< zero point offsets for joint trafo axes
        double m_acsPos[::motion::core::MAX_AXES_PER_KIN]{}; ///< ACS positions for transformation
        bool m_isAcsPosSet {false};                       ///< is ACS positions valid in this option
        ::std::string m_setName {};                       ///< name of the MCS set which should be activated
        joint_trafo::JntTrafoType m_pointOfWork {};       ///< point of work of the joint transformation
      };


      //! @brief type of the safe zone
      enum class OptionSafeZoneType
      {
        SAFE_ZONE,       //!< its a safe zone
        WORK_AREA_EXCL,  //!< its an exclusive work area
        WORK_AREA_INCL,  //!< its an inclusive work area
        BASIC_WORK_AREA, //!< its a basic work area (similar to a exclusive work area, but can be ignored)
      };

      //! @brief geometric object type of the safe zone
      enum class OptionSafeZoneGeometricType
      {
        BOX,          //!< its a n-dimensional box
        SPHERE,       //!< its a n-dimensional sphere         [not implemented]
        CYLINDER,     //!< its a cylinder (can only be 3D)    [not implemented]
      };

      //! @brief struct to hold the data for one single entry in a safe zone/work area
      struct OptionSafeZoneBoxEntry
      {
        double m_min {0.0};        //!< the minimum limit of the zone (in internal SI units)
        double m_max {1.0};        //!< the maximum limit of the zone (in internal SI units)
        bool m_active {false};     //!< should this coordinate be checked?
      };

      //! @brief struct to hold the data for one single safe zone/work area
      struct OptionSingleSafeZoneT
      {
        OptionSafeZoneBoxEntry m_box[::motion::core::MAX_AXES_PER_KIN] {};  //!< box data of the safe zone/work area
        OptionSafeZoneGeometricType m_geoType {OptionSafeZoneGeometricType::BOX}; //!< geometric object type
        OptionSafeZoneType m_type {OptionSafeZoneType::SAFE_ZONE};              //!< type of the zone
        std::string m_name;                                                     //!< original name of the safe zone for diagnosis
      };

      //! @brief Active safe zone data
      struct OptionSafeZonesT
      {
        std::vector<OptionSingleSafeZoneT> m_safeZonesPCS;    //!< all safe zones, that are defined in the PCS
        std::vector<OptionSingleSafeZoneT> m_safeZonesWCS;    //!< all safe zones, that are defined in the WCS
        std::vector<OptionSingleSafeZoneT> m_safeZonesMCS;    //!< all safe zones, that are defined in the MCS
        std::vector<OptionSingleSafeZoneT> m_safeZonesACS;    //!< all safe zones, that are defined in the ACS
      };

      //! @brief Active kinematics axis limitation
      struct OptionKinAxsDynLimT
      {
        std::map<std::string, ::motion::core::cmd::DynamicLimitsT> m_reducedLimits;    //!< the reduced dynamic limits of the axes
      };

      /// @brief Parameter of transition with polynomial
      struct OptionPolyTransT
      {
        double m_l1;                 ///< pre-corner distance L1
        double m_l2;                 ///< post-corner distance L2
        double m_eps;                ///< maximum permissible tolerance eps
        PolyTransMode m_mode;        ///< polynomial transition mode L1L2 or EPS
      };

      /// @brief Parameter of the feedGroup option
      struct OptionFeedGroupT
      {
        ::motion::core::cfg::FeedGroup m_feedgroup {::motion::core::cfg::FeedGroup::FG_XYZ}; ///< defined feedGroup
        bool m_isEternal {false};                            ///< defines the eternal command option mode
      };

      /// @brief Parameter of the active plane option
      struct OptionActivePlaneT
      {
        ::motion::core::cmd::ActivePlane m_plane {::motion::core::cmd::ActivePlane::XY_PLANE}; ///< defined active plane
        bool m_isEternal {false};                               ///< defines the eternal command option mode
      };

      /// @brief Parameter of the retrace generated command option
      struct OptionRetraceGeneratedT
      {
        std::pair<std::uint64_t, std::uint64_t> m_retracePointIndex {0, 0};  ///< indexes of the retrace points (lower and upper)
        bool m_isEndOfPoints {false};                          ///< is this the end of the point list (or end of increment)?
      };


      //! Here, the data types for command options have to be defined.
      //! These data types are provided by the command options.
      //! Use macro DECLARE_JOB_DATA_TYPE(NAME, BASETYPE) for this.
      //! Keep in mind, that you have to register the command options data types in the basic_structs CPP file.

      DECLARE_JOB_DATA_TYPE(OptBlending, OptionBlendingT);           //!< Option blending for kinematics
      DECLARE_JOB_DATA_TYPE(OptTLD, OptionTLDT);                     //!< Option tool data select for kinematics
      DECLARE_JOB_DATA_TYPE(OptPCS, OptionPCST);                     //!< Option product/piece/part coordinate system for kinematics
      DECLARE_JOB_DATA_TYPE(OptMCS, OptionMCST);                     //!< Option machine coordinate system for kinematics
      DECLARE_JOB_DATA_TYPE(OptSafeZones, OptionSafeZonesT);         //!< Option safe zone for kinematics
      DECLARE_JOB_DATA_TYPE(OptionKinAxsDynLim, OptionKinAxsDynLimT);//!< Option kinAxsDynLim for kinematics
      DECLARE_JOB_DATA_TYPE(OptPolyTrans, OptionPolyTransT);         //!< Option polynomial transition for kinematics
      DECLARE_JOB_DATA_TYPE(OptFeedGroup, OptionFeedGroupT);         //!< Option feedGroup for kinematics
      DECLARE_JOB_DATA_TYPE(OptActivePlaneData, OptionActivePlaneT); //!< Option active plane for kinematics
      DECLARE_JOB_DATA_TYPE(OptRadialAccLimitData, double);          //!< Option radial acceleration limit for kinematics path
      DECLARE_JOB_DATA_TYPE(OptRetraceGeneratedData, OptionRetraceGeneratedT); //!< Option retrace generated (index of the retrace point, isEndOfPoints?)
    }
  }
}
