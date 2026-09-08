#pragma once

/// @file kin_pose_cos_trafo.h
///
/// This source file is part of the motion library and implements a helper class to transform kinematic poses
/// and their derivatives between two coordinate systems (COS A and COS B).
///
/// @SPDX-FileCopyrightText: @copyright  (c) 2021-25 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
# include "motion/jobs/interface/i_kin_pose_cos_trafo.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion::core::cmd
{
  class ICmd;
}

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
{
  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief Helper class to transform kinematic poses and their derivatives between two coordinate systems A and B.
  ///
  /// The class holds the frame of COS A expressed in COS B (and its inverse) and provides transformations in both
  /// directions for a kinPose, a kinPose derivative and for a kinPose together with its derivatives.
  /// As long as the class is not initialized, all transformations return their input unchanged (identity behavior).
  class KinPoseCosTrafo : public IKinPoseCosTrafo
  {
  public: // methods

	/// Constructor
	KinPoseCosTrafo() = default;
	/// Destructor
	~KinPoseCosTrafo() noexcept = default;

  // necessary overrides
  IAmCreatable* createNew() const final
  {
    return new KinPoseCosTrafo();
  }
  IDType getID() const final
  {
    return KIN_POSE_COS_TRAFO_ID;
  }

	void initFromTrafo(const cmd::KinPose& aInB) final;
	JobResult initFromCmds(cmd::ICmd* cmdA, cmd::ICmd* cmdB) final;
	JobResult initFromBaseTrafoAndCmd(const cmd::KinPose& bInBase, cmd::CoordSys baseCos, cmd::ICmd* cmdA) final;
	void reset() final;
	bool isValid() const final;
	const cmd::KinPose& getTrafoAInB() const final;
	const cmd::KinPose& getTrafoBInA() const final;
	cmd::KinPose transformKinPoseAToB(const cmd::KinPose& kinPoseInA) const final;
	cmd::KinPose transformKinPoseBToA(const cmd::KinPose& kinPoseInB) const final;
	cmd::KinPose transformKinPoseDerivAToB(const cmd::KinPose& kinPoseDerivInA) const final;
	cmd::KinPose transformKinPoseDerivBToA(const cmd::KinPose& kinPoseDerivInB) const final;
	cmd::KinPoseAndDerivs transformKinPoseAndDerivsAToB(const cmd::KinPoseAndDerivs& kinPoseAndDerivsInA) const final;
	cmd::KinPoseAndDerivs transformKinPoseAndDerivsBToA(const cmd::KinPoseAndDerivs& kinPoseAndDerivsInB) const final;

  private:  // methods

	/// @brief Applies a frame to a kinematic pose
	/// @param[in]  frame     frame to apply
	/// @param[in]  kinPose   kinematic pose to transform
	/// @return the transformed kinematic pose
	static cmd::KinPose applyFrameToKinPose(const cmd::KinPose& frame, const cmd::KinPose& kinPose);

	/// @brief Applies the rotational part of a frame to a kinematic pose derivative
	/// @param[in]  frame          frame to apply
	/// @param[in]  kinPoseDeriv   kinematic pose derivative to transform
	/// @return the transformed kinematic pose derivative
	static cmd::KinPose applyFrameToKinPoseDeriv(const cmd::KinPose& frame, const cmd::KinPose& kinPoseDeriv);

	/// @brief Inverts a frame
	/// @param[in]  frame   frame to invert
	/// @return the inverted frame
	static cmd::KinPose invertFrame(const cmd::KinPose& frame);

	/// @brief Stores the frame of COS A in COS B and calculates its inverse
	/// @param[in]  aInB   frame of COS A expressed in COS B
	void setTrafoAInB(const cmd::KinPose& aInB);

  private:  // data

	cmd::KinPose m_aInB {};      ///< frame of COS A expressed in COS B (only valid if m_valid is true)
	cmd::KinPose m_bInA {};      ///< frame of COS B expressed in COS A (only valid if m_valid is true)
	bool m_valid {false};        ///< is a transformation available?
  };
}
