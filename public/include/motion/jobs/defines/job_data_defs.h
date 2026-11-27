#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the named types for internal use.
///
/// SPDX-FileCopyrightText: Copyright (c) 2020-2025 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include "motion/jobs/job_named_type.h"
#include "motion/jobs/defines/cmd_basic_structs.h" // add additional cmd data types to known job data types
#include "motion/jobs/defines/job_data_defs_sdk_full.h" // container types for job data, that are available in the MExA SDK
#include "motion/kinematics/defines/orientation_defs.h"


// ---------------------------------------------------------------------------
// Forward Declaration
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IObj;
    enum class MotionAxsOperationMode;

    namespace cmd
    {
      class ICmd;
      class IInsertCmdHelper;
      class ISplitCmdHelper;
    }

    namespace ipo
    {
      class IJobObjIpoKin;
      class IZoneManager;
    }

    namespace data
    {
      class IKinData;
      class IAxsData;
    }

    namespace cfg
    {
      class IKinCfg;
      class IAxsCfg;
    }

    namespace job
    {
      class ISafeZones;
      class IPathGeometry;
      class IJobObjFeedGroup;
      class IGeometryRead;
      class IGeometryReadWrite;
      class IGeoPos;
      class IGeoAddAxes;
      class IGeoOri;
      class IActivePlane;
      class ITransitionPathAdaptFct;
      class IToolSelect;
    }

    namespace statemachine
    {
      namespace kin
      {
        class IStateKin;
      }
      namespace axs
      {
        class IStateAxs;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    // Here, all types, constants and macros are defined for the job data types that are used in the motion core jobs.

    // ---------------------------------------------------------------------------
    // Declaration of symbolic constants
    // ---------------------------------------------------------------------------
    constexpr std::uint64_t USE_ACTIVE_POS_CAPABILITY = 0x01;   ///< Bit mask for the flag if the current active pos capability should be used or the full cap
    constexpr std::uint64_t USE_ACTIVE_ORI_CAPABILITY = 0x02;   ///< Bit mask for the flag if the current active ori capability should be used or the full cap
    constexpr std::uint64_t USE_ACTIVE_CAPABILITY = USE_ACTIVE_POS_CAPABILITY | USE_ACTIVE_ORI_CAPABILITY;   ///< Bit mask for the flag if the current active capability should be used or the full cap

    // ---------------------------------------------------------------------------
    // Declaration of macros
    // ---------------------------------------------------------------------------

    /// @brief Checks if a bit is set in a bit field
    /// @param[in]  bitField   The bit field to check
    /// @param[in]  bitMask    The bit mask to check against
    /// @return     True if the bit is set, false otherwise
    inline bool isBitSet(const std::uint64_t bitField, const uint64_t bitMask)
    {
      return ((bitField & bitMask) == bitMask);
    }

    /// @brief Determines the capabilities for a transformation calculation based on the additional data bit field and the original capabilities.
    /// @param[in] addDataBitField  Additional data bit field that contains flags to determine which capabilities to use.
    /// @param[in] capOrig          Original capabilities depending the current kinematics config.
    /// @return Resulting capabilities for the transformation calculation.
    inline cmd::KinCapabilitiesT determineCapForTrafo(const std::uint64_t& addDataBitField, const cmd::KinCapabilitiesT& capOrig)
    {
      // check if the active or full capabilities should be used for transformation
      cmd::KinCapabilitiesT cap {};
      cap.m_posCap = isBitSet(addDataBitField, USE_ACTIVE_POS_CAPABILITY) ? capOrig.m_posCap : cmd::PosCap::POS_3D;
      cap.m_oriCap = isBitSet(addDataBitField, USE_ACTIVE_ORI_CAPABILITY) ? capOrig.m_oriCap : cmd::OriCap::ORI_3D;
      return cap;
    }


    // Here, all required job data types have to be defined.

    // ---------------------------------------------------------------------------
    // Declaration of data types
    // ---------------------------------------------------------------------------

    /// @brief Array indicating which position coordinates have been commanded
    struct ProgPosCoords
    {
      bool m_progPosCoords[MAX_POS_CRDS]; ///< array with information abot the commanded position coordinates
    };

    /// @brief control flags for BeltSync basis states and intermediate States
    enum class BeltSyncControlFlags : std::uint8_t
    {
      // basis states
      UNDEF = 0,      ///< initial state
      ON,             ///< synchronizing   - optMetaInfo:  PERM_FIRST
      SYNC,           ///< synchronized    - optMetaInfo:  PERM_AVERAGE
      SWITCH,         ///< switch to other belt values - optMetaInfo: PERM_RECOMMAND
      OFF,            ///< desynchronizing - optMetaInfo:  PERM_FINAL
      // MoveJump and HalfJump: intermediate states for SwitchOn (synchronizing)
      ON_FIRST,       ///< synchronizing   - optMetaInfo:  PERM_FIRST
      ON_IDM,         ///< synchronizing   - optMetaInfo:  PERM_FIRST
      ON_LAST,        ///< synchronizing   - optMetaInfo:  PERM_FIRST
      // MoveJump and HalfJump: intermediate states for recommand (MoveJump and HalfJump)
      SWITCH_FIRST,   ///< recommand       - optMetaInfo: PERM_RECOMMAND
      SWITCH_IDM,     ///< recommand       - optMetaInfo: PERM_RECOMMAND
      SWITCH_LAST,    ///< recommand       - optMetaInfo: PERM_RECOMMAND
      // MoveJump and HalfJump: intermediate states for SwitchOff (desynchronizing)
      OFF_FIRST,      ///< desynchronizing - optMetaInfo: PERM_FINAL
      OFF_IDM,        ///< desynchronizing - optMetaInfo: PERM_FINAL
      OFF_LAST,       ///< desynchronizing - optMetaInfo: PERM_FINAL
      // intermediate general states for MoveJump and HalfJump
      SYNC_LIFT_UP,   ///< first cmd for SwitchOff, synchronized - optMetaInfo:  PERM_AVERAGE
                      ///< first cmd for Recommand, synchronized with previous beltSync cmdOption
      SYNC_LIFT_DOWN, ///< last cmd for SwitchOn , synchronized  - optMetaInfo:  PERM_AVERAGE
                      ///< last cmd for Recommand, synchronized with current active beltSync cmdOption
      // basis state
      NTD             ///< nothing to do
    };

    using RetracePointIdxT = std::pair<std::uint64_t, std::uint64_t>; ///< Index of the both retrace points, that are related to this command (only in the generated commands of retrace); lower and upper

    //-------------------------------------------------------------------------
    //    MExA SDK supported job data
    //
    // This section defines job data (JobNamedType specializations) for types
    // that are also supported by the MExA SDK.
    //
    // In the MExA SDK, these data types are defined (and to be used) as NamedTypes.
    // Below we will define JobNamedType, to use them in motion core.
    // Use the helper class template JobNamedTypeFromNamedType to define a
    // JobNamedType from a NamedType definition.
    //
    //-------------------------------------------------------------------------
    using IGeometryReadPtr = job::JobNamedTypeFromNamedType<motion::sdk::containers::IGeometryReadPtr>;  ///< Pointer to interface of the path geometry with read access
    
    //-------------------------------------------------------------------------
    // Motion core internal Job Data types
    //
    // Use macro DECLARE_JOB_DATA_TYPE(NAME, BASETYPE) for this.
    // Keep in mind, that you have to register the job data ID in the CPP file.
    //-------------------------------------------------------------------------
    DECLARE_JOB_DATA_TYPE( ObjKinData, data::IKinData*);               ///< Pointer to interface of kinematic state data
    DECLARE_JOB_DATA_TYPE( ObjKinCfg, cfg::IKinCfg const*);            ///< Pointer to const interface of kinematic config data
    DECLARE_JOB_DATA_TYPE( ObjKinStm, statemachine::kin::IStateKin*);  ///< Pointer to interface of kinematic statemachine data
    DECLARE_JOB_DATA_TYPE( ObjAxsData, data::IAxsData*);               ///< Pointer to interface of axis state data
    DECLARE_JOB_DATA_TYPE( ObjAxsCfg, cfg::IAxsCfg const*);            ///< Pointer to const interface of axis config data
    DECLARE_JOB_DATA_TYPE( ObjAxsStm, statemachine::axs::IStateAxs*);  ///< Pointer to interface of axis statemachine data

    //TODO: Use weaker interface for IObj and ICmd without init()/prepare()/execute() etc., which would otherwise be accessible from every job via job data handler
    DECLARE_JOB_DATA_TYPE( IObjPtr, IObj*);                            ///< Pointer to interface of the motion object of the command which contains this job data handler
    DECLARE_JOB_DATA_TYPE( ICmdPtr, cmd::ICmd*);                       ///< Pointer to interface of the command which contains this job data handler
    DECLARE_JOB_DATA_TYPE( IJobObjIpoKinPtr, ipo::IJobObjIpoKin*);     ///< Pointer to interface of the kinematics interpolator job object of the command
    DECLARE_JOB_DATA_TYPE( ISafeZonesPtr, job::ISafeZones*);           ///< Pointer to interface of the safe zone helper
    DECLARE_JOB_DATA_TYPE( IZoneMgr, ipo::IZoneManager*);              ///< Pointer to interface of the zone manager

    DECLARE_JOB_DATA_TYPE( KinAxsCfg, cmd::KinAxsCfgT);                ///< Pointer array to the config data of the kinematics slaves

    DECLARE_JOB_DATA_TYPE( StopAtCmdEnd, bool);                        ///< should we stop at the end of the command (do not create a continuous velocity profile)?
    DECLARE_JOB_DATA_TYPE( NoBlendingToPrevCmd, bool);                 ///< should we prevent blending to the previous command? (must be set before section g_safeZoneMod)
    DECLARE_JOB_DATA_TYPE( NoPolyTransToPrevCmd, bool);                ///< should we prevent a PolyTrans rounding to the previous command? (must be set before section g_safeZoneMod)
    DECLARE_JOB_DATA_TYPE( IpoAxsPos, double);                         ///< Interpolated position as set value for axis
    DECLARE_JOB_DATA_TYPE( IpoAxsVel, double);                         ///< Interpolated velocity as set value for axis
    DECLARE_JOB_DATA_TYPE( IpoAxsAcc, double);                         ///< Interpolated acceleration as set value for axis
    DECLARE_JOB_DATA_TYPE( IpoAxsJrk, double);                         ///< Interpolated jerk as set value for axis
    DECLARE_JOB_DATA_TYPE( IpoKinPos, cmd::KinPose);                   ///< Interpolated position (on path per axis) based on the InterpolatedLength
    DECLARE_JOB_DATA_TYPE( IpoKinVel, double);                         ///< Interpolated velocity 1D
    DECLARE_JOB_DATA_TYPE( IpoKinAcc, double);                         ///< Interpolated acceleration 1D
    DECLARE_JOB_DATA_TYPE( IpoKinJrk, double);                         ///< Interpolated jerk 1D
    DECLARE_JOB_DATA_TYPE( TargetIpoDistance, double);                 ///< Calculated length for 1D interpolator
    DECLARE_JOB_DATA_TYPE( TargetIpoVelocity, double);                 ///< (Commanded) target velocity for 1D interpolator (used in velocity command)
    DECLARE_JOB_DATA_TYPE( InterpolatedLength, double);                ///< Interpolated length (increasing by time)
    DECLARE_JOB_DATA_TYPE( InterpolatedTime, double);                  ///< Interpolated time
    DECLARE_JOB_DATA_TYPE( BlendingPostCmdJD, bool);                   ///< Flag signals that this command is a post corner command and it is waiting to get active or currently blending with the pre corner command.
    DECLARE_JOB_DATA_TYPE( BlendingPreCmdJD, bool);                    ///< Flag signals that this command is a pre corner command. This flag is set during preparation of post corner command and is never reset.

    DECLARE_JOB_DATA_TYPE( KinStartPos, cmd::KinPose);                     ///< Kinematic start position
    DECLARE_JOB_DATA_TYPE( JointTrafoCapabilities, cmd::CapabilitiesAllT); ///< Array containing the position and orientation capabilities of all active the joint transformations
    DECLARE_JOB_DATA_TYPE(OriDir1D, cmd::AddAttributes);                   ///< Attribute: Direction for 1D orientation movement
    DECLARE_JOB_DATA_TYPE(OriMode1DJD, cmd::OriMode);                      ///< Calculated orientation mode for 1D orientation movement based on user input and axis limits
    DECLARE_JOB_DATA_TYPE( KinCapabilities, cmd::KinCapabilitiesT);        ///< Resulting capabilities of the kinematics

    DECLARE_JOB_DATA_TYPE( GeometryInputLength, double);               ///< Input length for geometry link job list
    DECLARE_JOB_DATA_TYPE( KinematicsPos, cmd::KinPose);               ///< Kinematics position representation (MAX_AXES_PER_KIN)
    DECLARE_JOB_DATA_TYPE( KinCmdTargetCOS, cmd::kin::CmdTargetCOS);   ///< Coordinate system of kinematics start position

    DECLARE_JOB_DATA_TYPE( BwdTrafoPos, cmd::KinPose);                 ///< Input/Output position (from PCS to ACS) for the backward transformation job list
    DECLARE_JOB_DATA_TYPE( FwdTrafoPos, cmd::KinPose);                 ///< Input/Output position (from ACS TO PCS) for the forward transformation job list

    DECLARE_JOB_DATA_TYPE(SafeZoneLines, cmd::SafeZoneAllLinesT);            ///< All lines, that should be checked for safe zones (MUTABLE)
    DECLARE_JOB_DATA_TYPE(CmdTransitionLimit, cmd::CmdTransitionLimitT);     ///< Limits regarding the command transition
    DECLARE_JOB_DATA_TYPE(RequestedPathVelStart, double);                    ///< a requested start path velocity
    DECLARE_JOB_DATA_TYPE(FirstKinSingularity, cmd::FirstKinSingularityT);            ///< All lines, that should be checked for safe zones (MUTABLE)

    DECLARE_JOB_DATA_TYPE(IGeometryReadWritePtr, job::IGeometryReadWrite*);  ///< Pointer to interface of the path geometry with read and write access
    DECLARE_JOB_DATA_TYPE(IGeoPosPtr, job::IGeoPos*);                        ///< Pointer to interface for position part of the geometry
    DECLARE_JOB_DATA_TYPE(IGeoAddAxesPtr, job::IGeoAddAxes*);                ///< Pointer to interface for the additional axes part of the geometry
    DECLARE_JOB_DATA_TYPE(IGeoOriPtr, job::IGeoOri*);                        ///< Pointer to interface for the orientation part of the geometry
    DECLARE_JOB_DATA_TYPE(GroupParGeometry, cmd::GroupParamGeometry);        ///< Parameter to group or not parametrization of geometry (pos, ori, add) at geometry handler
    DECLARE_JOB_DATA_TYPE(IInsertCmdHelperPtr, cmd::IInsertCmdHelper*);      ///< Pointer to interface of the insert command helper
    DECLARE_JOB_DATA_TYPE(ISplitCmdHelperPtr, cmd::ISplitCmdHelper*);        ///< Pointer to interface of the split command helper

    DECLARE_JOB_DATA_TYPE(TargetAxisOperationMode, MotionAxsOperationMode);  ///< Target operation mode of the command for the axis
    DECLARE_JOB_DATA_TYPE(AdditionalLimits, cmd::AdditionalLimitsT);         ///< Additional limits for configured and limited axes limits

    DECLARE_JOB_DATA_TYPE(IJobObjFeedGroupPtr, job::IJobObjFeedGroup*);      ///< Pointer to interface of the path geometry from a motion object of the command which contains this job data handler
    DECLARE_JOB_DATA_TYPE(IActivePlanePtr, job::IActivePlane*);              ///< Pointer to interface of the active plane
    DECLARE_JOB_DATA_TYPE(ITransitionPathAdaptFctPtr, job::ITransitionPathAdaptFct*);  ///< Pointer to interface of the path adaptation function at command transition (e.g. PolyTrans)

    DECLARE_JOB_DATA_TYPE(CmdMainDiagnosis, std::uint32_t);                       ///< main diagnosis code on errors

    DECLARE_JOB_DATA_TYPE(OriMetaData, orientation::OriHints);               ///< orientation meta data
    DECLARE_JOB_DATA_TYPE(VelDriveSLSKinJD, double);                         ///< drive save limited speed velocity for kinematics
    DECLARE_JOB_DATA_TYPE(AllowInvMeaningJD, bool);                          ///< allow invalid meanings for commanding if corresponding value is zero

    DECLARE_JOB_DATA_TYPE(KinPoseEndOrig, cmd::KinPose);                     ///< original end KinPose of cmd before geometric manipulations like e.g. polytrans are applied
    DECLARE_JOB_DATA_TYPE(IpoAxsTrq, double);                                ///< Interpolated torque as set value for axis
    DECLARE_JOB_DATA_TYPE(TargetIpoTorque, double);                          ///< (Commanded) target torque for 1D interpolator (used in torque command)
    DECLARE_JOB_DATA_TYPE(TorqueRampLimit, double);                          ///< (Commanded) torque ramp limit for 1D interpolator (used in torque command)
    DECLARE_JOB_DATA_TYPE(TorqueVelLimit, double);                           ///< Effective torque velocity limit (override/safety speed)

    DECLARE_JOB_DATA_TYPE(TotalTimeMinIpoMoveCmdJD, double);                 ///< minimal total time of the ipo movement of the current command
    DECLARE_JOB_DATA_TYPE(KinPoseInfoJD, cmd::KinPoseInfo);                  ///< kinPoseInfo of the current command

    DECLARE_JOB_DATA_TYPE(KinProgAttributesJD, cmd::KinProgAttributes);      ///< Attribute describing the programming type for the single kinematics members

    DECLARE_JOB_DATA_TYPE(IgnoreBasicWorkAreaInCheck, bool);                 ///< Should the basic work area be ignored in the safe zone checks?
    DECLARE_JOB_DATA_TYPE(IgnoreBasicWorkAreaInExecCheck, bool);             ///< Should the basic work area be ignored in the safe zone checks (in the execution)?
    DECLARE_JOB_DATA_TYPE(AddDataForTrafoJobListJD, job::AdditionalDataForTrafoJobList);  ///< additional data for trafo job list

    DECLARE_JOB_DATA_TYPE(BeltSyncControlFlagsJD, BeltSyncControlFlags);     ///< The control flag for BeltSync basis states and intermediate states
    DECLARE_JOB_DATA_TYPE(KinPoseCapMCSJD, cmd::KinPoseCapabilitiesT);       ///< Resulting capabilities of the kinematics pose at MCS from all joint transformations
    DECLARE_JOB_DATA_TYPE(KinPoseCapWCSJD, cmd::KinPoseCapabilitiesT);       ///< Resulting capabilities of the kinematics pose at WCS from MCS <-> WCS transformation
    DECLARE_JOB_DATA_TYPE(KinPoseCapACSJD, cmd::KinPoseCapabilitiesT);       ///< Resulting capabilities of the kinematics pose at ACS from all axes are currently part of kinematics
    DECLARE_JOB_DATA_TYPE(ForbidWCSCommandingJD, bool);                      ///< This flag signals that WCS commanding is forbidden due to WCS transformation.
    DECLARE_JOB_DATA_TYPE(SuppressBeltSyncRelativeDesynchronizingJD, bool);  ///< This flag signals that the relative desynchronizing for belt sync should be suppressed
    DECLARE_JOB_DATA_TYPE(SuppressCheckAxisPosLimitsInPrepJD, bool);         ///< This flag signals that the check of axis position limits  at end point of cmd should be suppressed in the preparation of the command.
    DECLARE_JOB_DATA_TYPE(SuppressSingularityDetectionJD, bool);             ///< This flag signals that the singularity detection should be suppressed in the preparation of the command.
    DECLARE_JOB_DATA_TYPE(SuppressRawIpoAxisPartJD, bool);                   ///< This flag signals that the rawIpo axis calculations should be suppressed in the preparation of the command. No dynamics are derived from the limits of the axes and there is just one or less (accRadial) zone per command.

    DECLARE_JOB_DATA_TYPE(IToolSelectPtr, const job::IToolSelect*);          ///< Pointer to tool data interface
    DECLARE_JOB_DATA_TYPE(KinPoseStartIpoCOS, cmd::KinPose);                 ///< start KinPose of cmd in interpolation COS (ACS or PCS)
    DECLARE_JOB_DATA_TYPE(KinFeedrateScalingFactorJD, double);               ///< factor for scaling of the kinematics' feedrate
    DECLARE_JOB_DATA_TYPE(ProgPosCoordsJD, ProgPosCoords);                   ///< array with information about the programmed coordinates

    DECLARE_JOB_DATA_TYPE(DynamicLimitsAtVelMaxZoneJD, cmd::DynamicLimitsT);      ///< Dynamic limits at the zone with the maximum velocity limit

    DECLARE_JOB_DATA_TYPE(RetracePointIdx, RetracePointIdxT);                ///< Index of the both retrace points, that are related to this command (only in the generated commands of retrace)

    // ---------------------------------------------------------------------------
    // Declaration of macros that uses the job data types
    // ---------------------------------------------------------------------------

  }
}
