#pragma once

/// @file
///
/// This file is part of the MExA Full SDK and defines the interface for the geometry (only read access).
/// 
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


#include "motion/base/defines/math_defs_sdk_full.h"
#include "motion/jobs/defines/geo_defs_sdk_basic.h"
#include "motion/jobs/defines/geo_defs_sdk_full.h"
#include "motion/jobs/defines/job_statusdefs_sdk_basic.h"
#include "motion/kinematics/defines/kin_basic_types_sdk_basic.h"

namespace motion
{
namespace core
{
namespace job
{

/// @brief This is the interface for the geometry (only read access) of a single motion command
class IGeometryRead
{
public: // methods

  /// @brief Destructor
  virtual ~IGeometryRead() noexcept = default;

  // -------------------------------------------------------------------------------------------------------------------
  // -------------------------------------------- Reader functions -----------------------------------------------------
  // -------------------------------------------------------------------------------------------------------------------

  /// @brief get the path KinPose for a given interpolation parameter (either from the start or the end of the path)
  /// @param[in]  ipoParam   interpolation parameter at which the KinPose is requested (way can be less than 0.0 or greater than path length to get an extrapolated KinPose)
  /// @param[out] kinPose    KinPose is returned here
  /// @param[in]  ref        reference of the interpolation parameter (either from the start or the end of the path)
  /// @return success or error
  virtual JobResult getGeoKinPoseFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& kinPose, ::motion::core::job::PathReference ref = ::motion::core::job::PathReference::PATH_START)  = 0;

  /// @brief get the path start KinPose (equal to getGeoKinPosFromIpoParam(0.0, kinPose, PathReference::PATH_START))
  /// @param[out] kinPose       start KinPose is returned here
  /// @return success or error
  virtual JobResult getGeoKinPoseStart(::motion::core::cmd::KinPose& kinPose) const = 0;

  /// @brief get the path end KinPose (equal to getGeoKinPosFromIpoParam(0.0, kinPose, PathReference::PATH_END))
  /// @param[out] kinPose        end KinPose is returned here
  /// @return success or error
  virtual JobResult getGeoKinPoseEnd(::motion::core::cmd::KinPose& kinPose) const = 0;

  /// @brief get the path derivative KinPose for a given interpolation parameter (either from the start or the end of the path).
  /// The derivative is according to given interpolation parameter.
  /// @param[in]  ipoParam   interpolation parameter at which the path derivative vector is requested (way can be less than 0.0 or greater than path length to get extrapolated derivative)
  /// @param[out] deriv      the derivative of the path KinPose
  /// @param[in]  order      nth order derivative (DER_1->direction, DER_2->curvature)
  /// @param[in]  ref        reference of the interpolation parameter (either from the start or the end of the path)
  /// @return success or error
  virtual JobResult getGeoDerivFromIpoParam(double ipoParam, ::motion::core::cmd::KinPose& deriv, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START)  = 0;

  /// @brief get the KinPose and its derivatives up to given order for a given interpolation parameter (either from the start or the end of the path).
  /// @param[in]  ipoParam    interpolation parameter at which the path derivative vector is requested (way can be less than 0.0 or greater than path length to get extrapolated derivative)
  /// @param[out] poseDerivs  wanted pose and its derivatives   
  /// @param[in]  order       nth order derivative (DER_1->direction, DER_2->curvature)
  /// @param[in]  ref         reference of the interpolation parameter (either from the start or the end of the path)
  /// @return success or error
  virtual JobResult getGeoKinPoseDerivsAllFromIpoParam(double ipoParam, ::motion::core::cmd::KinPoseAndDerivs& kinPoseDerivs, motion::core::math::DerivOrder order = motion::core::math::DerivOrder::DER_1, PathReference ref = PathReference::PATH_START) = 0;

  /// @brief get the path length including all parts of the KinPose: pos, ori, add_axes (could be 0.0)
  /// @param[out] pathLength    path length
  /// @return success or error  
  virtual JobResult getGeoPathLength(double& pathLength) = 0;

  /// @brief get the interpolated length (could be 0.0, ipoLength <= pathLength)
  /// @param[out] ipoLength     interpolated length (considering the feed group)
  /// @return success or error  
  virtual JobResult getGeoIpoLength(double& ipoLength) = 0;

  /// @brief get the effective position path length.  (could be 0.0)
  /// @param[out] wayPosMax    position path length in [m]
  /// @return success or error  
  virtual JobResult getGeoPosPathLength(double& wayPosMax) = 0;

  /// @brief get the orientation path length with rotToLinFactor consideration.  (could be 0.0)
  /// @param[out] wayOriMax    orientation path length in [m]
  /// @return success or error  
  virtual JobResult getGeoOriPathLength(double& wayOriMax) = 0;

  /// @brief get the additional axes path length with rotToLinFactor for rotational axes consideration.  (could be 0.0)
  /// @param[out] wayAddMax    additional axes path length in [m]
  /// @return success or error  
  virtual JobResult getGeoAddAxesPathLength(double& wayAddMax) = 0;

  /// @brief get the geometry position path type
  /// @return the geometry position path type
  virtual GeoPosPathType getGeoPosPathType() const = 0;

  /// @brief get the geometry orientation path type
  /// @return the geometry orientation path type
  virtual GeoOriPathType getGeoOriPathType() const = 0;

  /// @brief get the geometry additional axes path type
  /// @return the geometry additional axes path type
  virtual GeoAddAxesPathType getGeoAddAxesPathType() const = 0;

  /// @brief get the additional informations of the kinematics pose.
  /// @return    additional informations of the kinematics pose
  virtual const ::motion::core::cmd::KinPoseInfo getKinPoseInfo() const = 0;

  /// @brief get the factor between rotational and translational distances, to bring the rotational distance to the
  /// same amount like translational. transDistance = rotToLinFactor * rotDistance
  /// @return factor to bring rotational to the same amount like translational
  virtual double getRotToLinFactor() const = 0;

  /// @brief get flag if movement at current command has some position part
  /// @param[out] flagPosMove      true if position is moving else false
  /// @return success or error  
  virtual JobResult getFlagPosMove(bool& flagPosMove) = 0;

  /// @brief get flag if movement at current command has some orientation part
  /// @param[out] flagOriMove      true if orientation is moving else false
  /// @return success or error  
  virtual JobResult getFlagOriMove(bool& flagOriMove) = 0;

  /// @brief get flag if movement at current command has some additional axes part
  /// @param[out] flagAddAxesMove      true if additional axes is moving else false
  /// @return success or error  
  virtual JobResult getFlagAddAxesMove(bool& flagAddAxesMove) = 0;

  /// @brief get the information about the kinematics' capabilities
  /// PosCap, OriCap, axes of the kinemtics + interpolating coordinate system
  /// @return    additional informations of the kinematics pose
  virtual const ::motion::core::cmd::KinPoseInfo& getKinCapInfo() const = 0;
};

}
}
}
