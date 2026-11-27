#pragma once
/// @file
///
/// @brief This file is part of the motion library and defines the sections of the motion system.
///
/// SPDX-FileCopyrightText: Copyright (c) 2018-2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <vector>
#include <string>
#include "motion/base/types/i_container.h"
#include "motion/jobs/interface/i_job_section.h"
#include "motion/jobs/defines/job_defs.h"

#ifdef __linux__
#define MOTION_LIB_JOBS_API
#else
#ifdef motion_lib_jobs_EXPORTS
#define MOTION_LIB_JOBS_API __declspec(dllexport)
#else
#define MOTION_LIB_JOBS_API __declspec(dllimport)
#endif
#endif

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
      // Declaration of constants
      // ---------------------------------------------------------------------------

#define SECTION_NAME_CONST(name)    constexpr const char* SECTION_ ## name ## _NAME = #name;     ///< section name

      // --------------------------------------- Common section names -------------------------------------
      SECTION_NAME_CONST(OBJ_DATA);                 ///< section name constant
      SECTION_NAME_CONST(CMD_DATA);                 ///< section name constant
      SECTION_NAME_CONST(PRE_WAIT);                 ///< section name constant
      SECTION_NAME_CONST(MOD_START_POS);            ///< section name constant
      SECTION_NAME_CONST(START_POS_READY);          ///< section name constant
      SECTION_NAME_CONST(INIT_PREPARATION);         ///< section name constant
      SECTION_NAME_CONST(MOD_PREPARATION);          ///< section name constant
      SECTION_NAME_CONST(INIT_AXIS_TRANSFORMATION); ///< section name constant
      SECTION_NAME_CONST(INIT_PREPARATION_POST);    ///< section name constant
      SECTION_NAME_CONST(COMMON_PREP_DATA_READY);   ///< section name constant
      SECTION_NAME_CONST(GET_CMD_START_POS);        ///< section name constant
      SECTION_NAME_CONST(CALC_TARGETPOS);           ///< section name constant
      SECTION_NAME_CONST(GET_CMD_TARGET_POS);       ///< section name constant
      SECTION_NAME_CONST(TARGETPOS_READY);          ///< section name constant
      SECTION_NAME_CONST(GET_ABS_END_POS);          ///< section name constant
      SECTION_NAME_CONST(CHECK_GEO);                ///< section name constant
      SECTION_NAME_CONST(SET_AXIS_HINTS);           ///< section name constant
      SECTION_NAME_CONST(MODIFY_END_POS);           ///< section name constant
      SECTION_NAME_CONST(SET_CMD_END_POS_PCS);      ///< section name constant
      SECTION_NAME_CONST(SET_CMD_END_POS_ACS);      ///< section name constant
      SECTION_NAME_CONST(POS_PCS_READY);            ///< section name constant

      SECTION_NAME_CONST(PREP_CUT_COMP_PRE_INIT);   ///< section name constant
      SECTION_NAME_CONST(PREP_CUT_COMP_INIT);       ///< section name constant
      SECTION_NAME_CONST(PREP_CUT_COMP_SHIFT);      ///< section name constant
      SECTION_NAME_CONST(PREP_CUT_COMP_INTERSEC);   ///< section name constant
      SECTION_NAME_CONST(PREP_CUT_COMP_CLOSE);      ///< section name constant
      SECTION_NAME_CONST(PREP_CUT_COMP_COLLISION);  ///< section name constant
      SECTION_NAME_CONST(PREP_CUT_COMP_FINISH);     ///< section name constant

      SECTION_NAME_CONST(PREP_MOVE_JUMP);           ///< section name constant
      SECTION_NAME_CONST(PREP_POLY_TRANS);          ///< section name constant
      SECTION_NAME_CONST(GEO_MOD_READY);            ///< section name constant

      SECTION_NAME_CONST(PREP_GEOMETRY);            ///< section name constant
      SECTION_NAME_CONST(CALC_POS_ACS);             ///< section name constant
      SECTION_NAME_CONST(CHECK_POS_ACS);            ///< section name constant
      SECTION_NAME_CONST(POS_ACS_READY);            ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_INPUT);           ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_PATH_PCS);        ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_ADD_PCS_GEO);     ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_PCS_READY);       ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_PCS_TRAFO);       ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_PATH_WCS);        ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_WCS_READY);       ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_WCS_TRAFO);       ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_FWD_AXIS_ORI)     ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_TOOL_OFFSET);     ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_PATH_TOOL_ZERO_POINT);     ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_PATH_MCS);        ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_MCS_READY);       ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_ACS_TRAFO_ADD);   ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_ACS_TRAFO_ORI);   ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_ACS_TRAFO);       ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_PATH_ACS);        ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_ACS_READY);       ///< section name constant
      SECTION_NAME_CONST(GEOMETRY_OUTPUT);          ///< section name constant
      SECTION_NAME_CONST(SINGULARITY_DETECT);       ///< section name constant
      SECTION_NAME_CONST(SINGULARITY_MODIFY);       ///< section name constant
      SECTION_NAME_CONST(SINGULARITY_HANDLE);       ///< section name constant
      SECTION_NAME_CONST(SAFE_ZONE_INIT);           ///< section name constant
      SECTION_NAME_CONST(SAFE_ZONE_MOD);            ///< section name constant
      SECTION_NAME_CONST(SAFE_ZONE_CHECK);          ///< section name constant
      SECTION_NAME_CONST(PATH_SYNC_SIGNAL);         ///< section name constant
      SECTION_NAME_CONST(END_OF_GEOMETRY_PREP);     ///< section name constant
      SECTION_NAME_CONST(DYNAMICS_PREPARATION_INIT);///< section name constant
      SECTION_NAME_CONST(INIT_CMD_TRANSITION_LIM);  ///< section name constant
      SECTION_NAME_CONST(MOD_CMD_TRANSITION_LIM);   ///< section name constant
      SECTION_NAME_CONST(PREP_DYN_LIMITS);          ///< section name constant
      SECTION_NAME_CONST(PREP_CMD_TRANSITION);      ///< section name constant
      SECTION_NAME_CONST(PREP_DYNAMICS);            ///< section name constant
      SECTION_NAME_CONST(PREP_ADDITIONAL_DYNAMICS); ///< section name constant
      SECTION_NAME_CONST(PREP_DYNAMICS_READY);      ///< section name constant
      SECTION_NAME_CONST(PREP_LIMITS_BLENDING);     ///< section name constant
      SECTION_NAME_CONST(PREP_BLENDING);            ///< section name constant
      SECTION_NAME_CONST(PREEXEC_OPMODE);           ///< section name constant
      SECTION_NAME_CONST(PREEXEC);                  ///< section name constant
      SECTION_NAME_CONST(EXEC_PRE_PROCESS);         ///< section name constant
      SECTION_NAME_CONST(EXEC_OVERRIDE);            ///< section name constant
      SECTION_NAME_CONST(EXEC_DYNAMICS);            ///< section name constant
      SECTION_NAME_CONST(EXEC_GEOMETRY);            ///< section name constant
      SECTION_NAME_CONST(EXEC_POST_PROCESS);        ///< section name constant
      SECTION_NAME_CONST(EXEC_BLENDING);            ///< section name constant
      SECTION_NAME_CONST(EXEC_ACS_POS_FINAL);       ///< section name constant
      SECTION_NAME_CONST(EXEC_FINAL);               ///< section name constant

      // --------------------------------------- Forward trafo section names -------------------------------------
      SECTION_NAME_CONST(FWD_TRAFO_INPUT);          ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_ACS_TO_MCS);     ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_ACS_TO_MCS_ORI); ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_ACS_TO_MCS_ADD); ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_MCS_TO_TCP);     ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_BWD_AXIS_ORI);   ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_TCP_TO_PCS);     ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_MODULO_PCS);     ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO_OUTPUT);         ///< section name constant

      // --------------------------------------- Backward trafo section names -------------------------------------
      SECTION_NAME_CONST(BWD_TRAFO_INPUT);          ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_PCS_TO_TCP);     ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_FWD_AXIS_ORI);   ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_TCP_TO_MCS);     ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_MCS_TO_ACS_ADD); ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_MCS_TO_ACS_ORI); ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_MCS_TO_ACS);     ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_MODULO_ACS);     ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO_OUTPUT);         ///< section name constant

      // --------------------------------------- Forward trafo2 section names -------------------------------------
      SECTION_NAME_CONST(FWD_TRAFO2_INPUT);         ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO2_TCP_TO_MCSF);   ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO2_MCSF_TO_WCS);   ///< section name constant
      SECTION_NAME_CONST(FWD_TRAFO2_WCS_TO_CCS);    ///< section name constant 
      SECTION_NAME_CONST(FWD_TRAFO2_OUTPUT);        ///< section name constant

      // --------------------------------------- Backward trafo2 section names -------------------------------------
      SECTION_NAME_CONST(BWD_TRAFO2_INPUT);         ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO2_CCS_TO_WCS);    ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO2_WCS_TO_MCSF);   ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO2_MCSF_TO_TCP);   ///< section name constant
      SECTION_NAME_CONST(BWD_TRAFO2_OUTPUT);        ///< section name constant



      //! @class Section
      //! This struct represents a section as a sequence order for jobs.
      //! Sections will be managed in the section manager.
      class Section : public IJobSection
      {
      public:
        //! C'tor, that writes the name of a section and gets the corresponding identification number from the section manager.
        //!
        //! @param[in] name  Name of the section.
        explicit Section( const char* name );

        //! @brief Destructor
        virtual ~Section() noexcept = default;
      };

      //! @brief This namespace includes the default sections of the motion system.
      namespace SectionNameList
      {
        MOTION_LIB_JOBS_API extern Section g_objData;            //!< This section is used to provide pointers to interfaces to state/cfg/statemachine data of the object the command is added to.
        MOTION_LIB_JOBS_API extern Section g_cmdData;            //!< This section is used to provide necessary command parameter/values.
        MOTION_LIB_JOBS_API extern Section g_preWait;            //!< This section is used to check wait, preparation of command which contain pre-wait will be blocked if wait active
        MOTION_LIB_JOBS_API extern Section g_modStartPos;        //!< This section is used to modify the start position of the command (e.g. for kinematics non buffered cmds)
        MOTION_LIB_JOBS_API extern Section g_startposReady;      //!< ----- Separator section (read only) in which the start position in ACS is available
        MOTION_LIB_JOBS_API extern Section g_initPrep;           //!< This section is used to initialize data for later read access from different job objects.
        MOTION_LIB_JOBS_API extern Section g_modPrep;            //!< This section is used to modify the data of the g_initPrep.
        MOTION_LIB_JOBS_API extern Section g_initJointTrafo;     //!< This section is used to init the axis transformation (using start pos in ACS)
        MOTION_LIB_JOBS_API extern Section g_initPrepPost;       //!< This section is used to continue initialization after some pre-initialized data has been modified.
        MOTION_LIB_JOBS_API extern Section g_commonPrepDataReady;//!< ----- Separator section (read only) in which the common used preparation data is available
        MOTION_LIB_JOBS_API extern Section g_getCmdStartPos;     //!< This section is used to calculate the command start pos in the specific COS 
        MOTION_LIB_JOBS_API extern Section g_calcTargetPos;      //!< This section is used to determine the target position internally (e.g. in case of jogging)
        MOTION_LIB_JOBS_API extern Section g_getCmdTargetPos;    //!< This section is used to calculate the command target pos in the specific COS 
        MOTION_LIB_JOBS_API extern Section g_targetPosReady;     //!< This section is used for data, that should be processed in the job list.
        MOTION_LIB_JOBS_API extern Section g_getAbsEndPos;       //!< This section is used to determine the absolute end position.
        MOTION_LIB_JOBS_API extern Section g_checkGeo;           //!< This section is used to check geometry data (e.g. intermediate point for circular interpolation).
        MOTION_LIB_JOBS_API extern Section g_setAxisHints;       //!< This section is used to generate axis hints for joint transformations
        MOTION_LIB_JOBS_API extern Section g_modifyEndPos;       //!< This section is used to modify the end position (e.g. kinematic jog)
        MOTION_LIB_JOBS_API extern Section g_setCmdEndPosPCS;    //!< This section is used to set the end position in PCS
        MOTION_LIB_JOBS_API extern Section g_setCmdEndPosACS;    //!< This section is used to set the end position in ACS
        MOTION_LIB_JOBS_API extern Section g_posPCSReady;        //!< ----- Separator section (read only) in which the positions in PCS are available

        // --------------------------------- Cut comp 2D --------------------------------
        MOTION_LIB_JOBS_API extern Section g_prepCutCompPreInit;   //!< This section is used to prepare some init data before first cut comp look ahead takes place
        MOTION_LIB_JOBS_API extern Section g_prepCutCompInit;      //!< This section is used to initialize the cut comp functionality
        MOTION_LIB_JOBS_API extern Section g_prepCutCompShift;     //!< This section is used to call the shift functionality of the cut comp
        MOTION_LIB_JOBS_API extern Section g_prepCutCompIntersec;  //!< This section is used to call the intersection functionality of the cut comp
        MOTION_LIB_JOBS_API extern Section g_prepCutCompClose;     //!< This section is used to call the close functionality of the cut comp
        MOTION_LIB_JOBS_API extern Section g_prepCutCompCollision; //!< This section is used to call the collision functionality of the cut comp
        MOTION_LIB_JOBS_API extern Section g_prepCutCompFinish;    //!< This section is used to finish the cut comp functionality

        // --------------------------------- Geometry modification --------------------------------
        MOTION_LIB_JOBS_API extern Section g_prepMoveJump;       //!< This section is used for calculation of motion sequences based on a single command like MoveJump
        MOTION_LIB_JOBS_API extern Section g_prepPolyTrans;      //!< This section is used for polynomial transition functionality
        MOTION_LIB_JOBS_API extern Section g_geoModReady;        //!< ----- Separator section (read only) where all geometry modifications are done

        // --------------------------------- Geometry preparation --------------------------------
        MOTION_LIB_JOBS_API extern Section g_prepGeometry;       //!< This section is used to prepare the geometry (e.g. calculate path length).
        MOTION_LIB_JOBS_API extern Section g_calcPosACS;         //!< This section is used to calculate the effective start and end positions in ACS
        MOTION_LIB_JOBS_API extern Section g_checkPosACS;        //!< This section is used to check the position limits
        MOTION_LIB_JOBS_API extern Section g_posACSReady;        //!< ----- Separator section (read only) in which the positions in ACS are available

        // --------------------------------- Geometry JobList --------------------------------
        MOTION_LIB_JOBS_API extern Section g_geometryInput;      //!< Geometry Link: set input data
        MOTION_LIB_JOBS_API extern Section g_geometryPathPCS;    //!< Geometry Link: path calculation in PCS
        MOTION_LIB_JOBS_API extern Section g_geometryAddPCSGeo;  //!< Geometry Link: add different PCS geometries
        MOTION_LIB_JOBS_API extern Section g_geometryPCSReady;   //!< ----- Separator section (read only) in which PCS data is available
        MOTION_LIB_JOBS_API extern Section g_geometryPCSTrafo;   //!< Geometry Link: transformation PCS->WCS
        MOTION_LIB_JOBS_API extern Section g_geometryPathWCS;    //!< Geometry Link: path calculation/modification in WCS 
        MOTION_LIB_JOBS_API extern Section g_geometryWCSReady;   //!< ----- Separator section (read only) in which WCS data is available
        MOTION_LIB_JOBS_API extern Section g_geometryWCSTrafo;   //!< Geometry Link: transformation WCS->MCS
        MOTION_LIB_JOBS_API extern Section g_geometryFwdAxisOri; //!< Geometry Link: tool/actor offset calculation
        MOTION_LIB_JOBS_API extern Section g_geometryToolOffset; //!< Geometry Link: tool/actor offset calculation
        MOTION_LIB_JOBS_API extern Section g_geometryPathTool0;  //!< Geometry Link: path calculation in MCS for tool zero point
        MOTION_LIB_JOBS_API extern Section g_geometryPathMCS;    //!< Geometry Link: path calculation/modification in MCS
        MOTION_LIB_JOBS_API extern Section g_geometryMCSReady;   //!< ----- Separator section (read only) in which MCS data is available
        MOTION_LIB_JOBS_API extern Section g_geometryACSTrafoAdd;//!< Geometry Link: transformation MCS->ACS (additional part)
        MOTION_LIB_JOBS_API extern Section g_geometryACSTrafoOri;//!< Geometry Link: transformation MCS->ACS (orientation part)
        MOTION_LIB_JOBS_API extern Section g_geometryACSTrafo;   //!< Geometry Link: transformation MCS->ACS (base/robot part)
        MOTION_LIB_JOBS_API extern Section g_geometryPathACS;    //!< Geometry Link: path calculation in ACS
        MOTION_LIB_JOBS_API extern Section g_geometryACSReady;   //!< ----- Separator section (read only) in which ACS data is available
        MOTION_LIB_JOBS_API extern Section g_geometryOutput;     //!< Geometry Link: get output data

        MOTION_LIB_JOBS_API extern Section g_singularityDetect;  //!< This section is used to detect mcs transformation singularities on the Cartesian path. The first detected singularity is put into the JobData "FirstKinSingularity".
        MOTION_LIB_JOBS_API extern Section g_singularityModify;  //!< This section can be used to modify any mcs transformation singularities on the Cartesian path. The JobData "FirstKinSingularity" can be overwritten.
        MOTION_LIB_JOBS_API extern Section g_singularityHandle;  //!< This section contains the job, to handle any found mcs transformation singularities on the Cartesian path. It gets this information of the JobData "FirstKinSingularity".

        MOTION_LIB_JOBS_API extern Section g_safeZoneInit;       //!< This section is used to inititalize the safe zone check. The path to be checked (Start-->Endpoint) is put into JobData.
        MOTION_LIB_JOBS_API extern Section g_safeZoneMod;        //!< This section is used to modify the path to be checked for safe zones. The JobData can be overwritten.
        MOTION_LIB_JOBS_API extern Section g_safeZoneCheck;      //!< This section is used to do the safe zone check.

        MOTION_LIB_JOBS_API extern Section g_pathSyncSignal;     //!< This section is used to determine/prepare path synchronized signals.
        MOTION_LIB_JOBS_API extern Section g_endOfGeometryPrep;  ///< This section is used to mark the END of the Geometry Preparation

        // --------------------------------- Dynamics preparation --------------------------------
        MOTION_LIB_JOBS_API extern Section g_dynamicsPreparationInit; //!< This section is used to initialize the dynamics preparation
        MOTION_LIB_JOBS_API extern Section g_initCmdTransitionLim; //!< This section is used to initialize the command transition limits.
        MOTION_LIB_JOBS_API extern Section g_modCmdTransitionLim;  //!< This section is used to modify the command transition limits.
        MOTION_LIB_JOBS_API extern Section g_prepDynLimits;        //!< This section is used to determine the dynamic limits (using the raw ipo).
        MOTION_LIB_JOBS_API extern Section g_prepCmdTransition;    //!< This section is used to determine the limit of command transition and prepare enough Zones for the ipo IVAJ.
        MOTION_LIB_JOBS_API extern Section g_prepDynamics;         //!< This section is used to prepare the dynamics (e.g. calculate times for acceleration/deceleration phases).
        MOTION_LIB_JOBS_API extern Section g_prepAddDynamics;      //!< This section is used for additional dynamics calculation (e.g. calculation of phase end conditions).
        MOTION_LIB_JOBS_API extern Section g_prepDynamicsReady;    //!< This section is used to implement jobs which need the fully calculated dynamics profiles.
        MOTION_LIB_JOBS_API extern Section g_prepLimitsBlending;   //!< This section is used to modify dynamic path limits before blending preparation jobs are executed.
        MOTION_LIB_JOBS_API extern Section g_prepBlending;         //!< This section is used to call the preparation of the subsequent command for look ahead.

        // --------------------------------- Preexecution JobList --------------------------------
        MOTION_LIB_JOBS_API extern Section g_preExecOpMode;      //!< This section is used to set the operation mode of an axis.
        MOTION_LIB_JOBS_API extern Section g_preExec;            //!< This section is used to prepare non-buffered commands for single axis.

        // --------------------------------- Execution JobList --------------------------------
        MOTION_LIB_JOBS_API extern Section g_execPreProcess;     //!< This section is used for pre processing the calculated axis position.
        MOTION_LIB_JOBS_API extern Section g_execOverride;       //!< This section is used to calculate the relevant override factor.
        MOTION_LIB_JOBS_API extern Section g_execDynamics;       //!< This section is used to calculate the dynamics in the 1D interpolator.
        MOTION_LIB_JOBS_API extern Section g_execGeometry;       //!< This section is used to calculate the geometry and get a path point out of the interpolated length.
        MOTION_LIB_JOBS_API extern Section g_execPostProcess;    //!< This section is used for post processing the calculated axis position.
        MOTION_LIB_JOBS_API extern Section g_execBlending;       //!< This section is used to call the execution of the previously active command.
        MOTION_LIB_JOBS_API extern Section g_execAcsPosFinal;    //!< This section is used to work with the final ACS position of every execution cycle
        MOTION_LIB_JOBS_API extern Section g_execFinal;          //!< This section is used as the output section, all results are available here.

        //! @brief create a list of section names in this namespace
        //! @return a list of section names in this namespace
        std::vector<std::string> getSectionNameList( );
      }

      //! @brief This namespace includes the forward transformation sections of the motion system.
      //!
      //! [Details on coordinate systems in general in Docupedia](https://inside-docupedia.bosch.com/confluence/x/9a7gKQ)
      //! [Details on secondary product coordinate systems in Docupedia](https://inside-docupedia.bosch.com/confluence/x/tqxSFAE)
      namespace FwdTrafoSectionNameList
      {
        MOTION_LIB_JOBS_API extern Section g_inputACS;     //!< Forward transformation job list: set input data (in ACS)
        MOTION_LIB_JOBS_API extern Section g_ACStoMCS;     //!< Forward transformation job list: transform the ACS position to a MCS position (base/robot part)
        MOTION_LIB_JOBS_API extern Section g_ACStoMCSOri;  //!< Forward transformation job list: transform the ACS position to a MCS position (orientation part)
        MOTION_LIB_JOBS_API extern Section g_ACStoMCSAdd;  //!< Forward transformation job list: transform the ACS position to a MCS position (additional part)
        MOTION_LIB_JOBS_API extern Section g_MCStoTCP;     //!< Forward transformation job list: transform MCS to tool center point (TCP)
        MOTION_LIB_JOBS_API extern Section g_BwdAxisOri;   //!< Forward transformation job list: remove orientation quaternion in case of axis Orientation
        MOTION_LIB_JOBS_API extern Section g_TCPtoPCS;     //!< Forward transformation job list: transform the TCP position to a PCS position
        MOTION_LIB_JOBS_API extern Section g_moduloPCS;    //!< Forward transformation job list: modulo calculation for PCS position
        MOTION_LIB_JOBS_API extern Section g_outputPCS;    //!< Forward transformation job list: output section

        //! @brief create a list of section names in this namespace
        //! @return a list of section names in this namespace
        std::vector<std::string> getSectionNameList( );
      }

      //! @brief This namespace includes the backward transformation sections of the motion system.
      //!
      //! [Details on coordinate systems in general in Docupedia](https://inside-docupedia.bosch.com/confluence/x/9a7gKQ)
      //! [Details on secondary product coordinate systems in Docupedia](https://inside-docupedia.bosch.com/confluence/x/tqxSFAE)
      namespace BwdTrafoSectionNameList
      {
        MOTION_LIB_JOBS_API extern Section g_inputPCS;    //!< Backward transformation job list: set input data (in PCS)
        MOTION_LIB_JOBS_API extern Section g_PCStoTCP;    //!< Backward transformation job list: transform the PCS position to a TCP position
        MOTION_LIB_JOBS_API extern Section g_FwdAxisOri;  //!< Backward transformation job list: orientation axes to orientation quaternion
        MOTION_LIB_JOBS_API extern Section g_TCPtoMCS;    //!< Backward transformation job list: tool center point (TCP) to MCS
        MOTION_LIB_JOBS_API extern Section g_MCStoACSAdd; //!< Backward transformation job list: transform the MCS position to a ACS position (additional part)
        MOTION_LIB_JOBS_API extern Section g_MCStoACSOri; //!< Backward transformation job list: transform the MCS position to a ACS position (orientation part)
        MOTION_LIB_JOBS_API extern Section g_MCStoACS;    //!< Backward transformation job list: transform the MCS position to a ACS position (base/robot part)
        MOTION_LIB_JOBS_API extern Section g_moduloACS;   //!< Backward transformation job list: modulo calculation for ACS position
        MOTION_LIB_JOBS_API extern Section g_outputACS;   //!< Backward transformation job list: output section

        //! @brief create a list of section names in this namespace
        //! @return a list of section names in this namespace
        std::vector<std::string> getSectionNameList( );
      }

      //! @brief This namespace includes the forward transformation2 sections of the motion system.
      //!
      //! [Details on coordinate systems in general in Docupedia](https://inside-docupedia.bosch.com/confluence/x/9a7gKQ)
      //! [Details on secondary product coordinate systems in Docupedia](https://inside-docupedia.bosch.com/confluence/x/tqxSFAE)
      namespace FwdTrafo2SectionNameList
      {
        MOTION_LIB_JOBS_API extern Section g_inputTCP;     //!< Forward transformation2 job list: set input data (TCP)
        MOTION_LIB_JOBS_API extern Section g_TCPtoMCSF;    //!< Forward transformation2 job list: transform the TCP position to a fix MCSF position (fix origin of a rot/swivel table)
        MOTION_LIB_JOBS_API extern Section g_MCSFtoWCS;    //!< Forward transformation2 job list: transform the MCSF position to a WCS position (world coordinates)
        MOTION_LIB_JOBS_API extern Section g_WCStoCCS;     //!< Forward transformation2 job list: transform the WCS position to a CCS position (camera/sensor coordinates)
        MOTION_LIB_JOBS_API extern Section g_outputCCS;    //!< Forward transformation2 job list: output section

        //! @brief create a list of section names in this namespace
        //! @return a list of section names in this namespace
        std::vector<std::string> getSectionNameList();
      }

      //! @brief This namespace includes the backward transformation2 sections of the motion system.
      //!
      //! [Details on coordinate systems in general in Docupedia](https://inside-docupedia.bosch.com/confluence/x/9a7gKQ)
      //! [Details on secondary product coordinate systems in Docupedia](https://inside-docupedia.bosch.com/confluence/x/tqxSFAE)
      namespace BwdTrafo2SectionNameList
      {
        MOTION_LIB_JOBS_API extern Section g_inputCCS;    //!< Backward transformation job list: set input data (in CCS)
        MOTION_LIB_JOBS_API extern Section g_CCStoWCS;    //!< Backward transformation job list: transform the CCS position to a WCS position
        MOTION_LIB_JOBS_API extern Section g_WCStoMCSF;   //!< Backward transformation job list: transforms the WCS position to MCSF
        MOTION_LIB_JOBS_API extern Section g_MCSFtoTCP;   //!< Backward transformation job list: transform the MCSF position to TCP
        MOTION_LIB_JOBS_API extern Section g_outputTCP;   //!< Backward transformation job list: output section

        //! @brief create a list of section names in this namespace
        //! @return a list of section names in this namespace
        std::vector<std::string> getSectionNameList();
      }
    }
  }
}

#undef MOTION_LIB_JOBS_API
