
// ---------------------------------------------------------------------------
//
//! @file       job_section_defs.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2018
//
// ---------------------------------------------------------------------------
//
//! File description belongs here:
//! This file is part of the motion library and defines the sections of the motion system.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_section_mgr.h"
#include "motion/jobs/defines/job_section_defs.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;


Section::Section( const char* name )
  : IJobSection( name )
{
  SectionManager::getMgr()->registerSection( this );
}


Section motion::core::job::SectionNameList::g_objData(            SECTION_OBJ_DATA_NAME);
Section motion::core::job::SectionNameList::g_cmdData(            SECTION_CMD_DATA_NAME);
Section motion::core::job::SectionNameList::g_preWait(            SECTION_PRE_WAIT_NAME);
Section motion::core::job::SectionNameList::g_modStartPos(        SECTION_MOD_START_POS_NAME);
Section motion::core::job::SectionNameList::g_startposReady(      SECTION_START_POS_READY_NAME);
Section motion::core::job::SectionNameList::g_initPrep(           SECTION_INIT_PREPARATION_NAME);
Section motion::core::job::SectionNameList::g_modPrep(            SECTION_MOD_PREPARATION_NAME);
Section motion::core::job::SectionNameList::g_initJointTrafo(     SECTION_INIT_AXIS_TRANSFORMATION_NAME);
Section motion::core::job::SectionNameList::g_initPrepPost(       SECTION_INIT_PREPARATION_POST_NAME);
Section motion::core::job::SectionNameList::g_commonPrepDataReady(SECTION_COMMON_PREP_DATA_READY_NAME);
Section motion::core::job::SectionNameList::g_getCmdStartPos(     SECTION_GET_CMD_START_POS_NAME);
Section motion::core::job::SectionNameList::g_calcTargetPos(      SECTION_CALC_TARGETPOS_NAME);
Section motion::core::job::SectionNameList::g_getCmdTargetPos(    SECTION_GET_CMD_TARGET_POS_NAME);
Section motion::core::job::SectionNameList::g_targetPosReady(     SECTION_TARGETPOS_READY_NAME);
Section motion::core::job::SectionNameList::g_getAbsEndPos(       SECTION_GET_ABS_END_POS_NAME);
Section motion::core::job::SectionNameList::g_checkGeo(           SECTION_CHECK_GEO_NAME);
Section motion::core::job::SectionNameList::g_setAxisHints(       SECTION_SET_AXIS_HINTS_NAME);
Section motion::core::job::SectionNameList::g_modifyEndPos(       SECTION_MODIFY_END_POS_NAME);
Section motion::core::job::SectionNameList::g_setCmdEndPosPCS(    SECTION_SET_CMD_END_POS_PCS_NAME);
Section motion::core::job::SectionNameList::g_setCmdEndPosACS(    SECTION_SET_CMD_END_POS_ACS_NAME);
Section motion::core::job::SectionNameList::g_posPCSReady(        SECTION_POS_PCS_READY_NAME);

Section motion::core::job::SectionNameList::g_prepCutCompPreInit(   SECTION_PREP_CUT_COMP_PRE_INIT_NAME);
Section motion::core::job::SectionNameList::g_prepCutCompInit(      SECTION_PREP_CUT_COMP_INIT_NAME);
Section motion::core::job::SectionNameList::g_prepCutCompShift(     SECTION_PREP_CUT_COMP_SHIFT_NAME);
Section motion::core::job::SectionNameList::g_prepCutCompIntersec(  SECTION_PREP_CUT_COMP_INTERSEC_NAME);
Section motion::core::job::SectionNameList::g_prepCutCompClose(     SECTION_PREP_CUT_COMP_CLOSE_NAME);
Section motion::core::job::SectionNameList::g_prepCutCompCollision( SECTION_PREP_CUT_COMP_COLLISION_NAME);
Section motion::core::job::SectionNameList::g_prepCutCompFinish(    SECTION_PREP_CUT_COMP_FINISH_NAME);

Section motion::core::job::SectionNameList::g_prepMoveJump(       SECTION_PREP_MOVE_JUMP_NAME);
Section motion::core::job::SectionNameList::g_prepPolyTrans(      SECTION_PREP_POLY_TRANS_NAME);
Section motion::core::job::SectionNameList::g_geoModReady(        SECTION_GEO_MOD_READY_NAME);


Section motion::core::job::SectionNameList::g_prepGeometry(       SECTION_PREP_GEOMETRY_NAME);
Section motion::core::job::SectionNameList::g_calcPosACS(         SECTION_CALC_POS_ACS_NAME);
Section motion::core::job::SectionNameList::g_checkPosACS(        SECTION_CHECK_POS_ACS_NAME);
Section motion::core::job::SectionNameList::g_posACSReady(        SECTION_POS_ACS_READY_NAME);

Section motion::core::job::SectionNameList::g_geometryInput(      SECTION_GEOMETRY_INPUT_NAME);
Section motion::core::job::SectionNameList::g_geometryPathPCS(    SECTION_GEOMETRY_PATH_PCS_NAME);
Section motion::core::job::SectionNameList::g_geometryAddPCSGeo(  SECTION_GEOMETRY_ADD_PCS_GEO_NAME);
Section motion::core::job::SectionNameList::g_geometryPCSReady(   SECTION_GEOMETRY_PCS_READY_NAME);
Section motion::core::job::SectionNameList::g_geometryPCSTrafo(   SECTION_GEOMETRY_PCS_TRAFO_NAME);   // PCS -> WCS
Section motion::core::job::SectionNameList::g_geometryPathWCS(    SECTION_GEOMETRY_PATH_WCS_NAME);
Section motion::core::job::SectionNameList::g_geometryWCSReady(   SECTION_GEOMETRY_WCS_READY_NAME);
Section motion::core::job::SectionNameList::g_geometryWCSTrafo(   SECTION_GEOMETRY_WCS_TRAFO_NAME);   // WCS -> MCS
Section motion::core::job::SectionNameList::g_geometryFwdAxisOri( SECTION_GEOMETRY_FWD_AXIS_ORI_NAME);
Section motion::core::job::SectionNameList::g_geometryToolOffset( SECTION_GEOMETRY_TOOL_OFFSET_NAME);
Section motion::core::job::SectionNameList::g_geometryPathTool0(  SECTION_GEOMETRY_PATH_TOOL_ZERO_POINT_NAME);      // todo: really required?
Section motion::core::job::SectionNameList::g_geometryPathMCS(    SECTION_GEOMETRY_PATH_MCS_NAME);
Section motion::core::job::SectionNameList::g_geometryMCSReady(   SECTION_GEOMETRY_MCS_READY_NAME);
Section motion::core::job::SectionNameList::g_geometryACSTrafoAdd(SECTION_GEOMETRY_ACS_TRAFO_ADD_NAME);  // MCS -> ACS  (additional part)
Section motion::core::job::SectionNameList::g_geometryACSTrafoOri(SECTION_GEOMETRY_ACS_TRAFO_ORI_NAME);  // MCS -> ACS  (orientation part)
Section motion::core::job::SectionNameList::g_geometryACSTrafo(   SECTION_GEOMETRY_ACS_TRAFO_NAME);     // MCS -> ACS  (base/robot part)
Section motion::core::job::SectionNameList::g_geometryPathACS(    SECTION_GEOMETRY_PATH_ACS_NAME);
Section motion::core::job::SectionNameList::g_geometryACSReady(   SECTION_GEOMETRY_ACS_READY_NAME);
Section motion::core::job::SectionNameList::g_geometryOutput(     SECTION_GEOMETRY_OUTPUT_NAME);

Section motion::core::job::SectionNameList::g_singularityDetect(  SECTION_SINGULARITY_DETECT_NAME);
Section motion::core::job::SectionNameList::g_singularityModify(  SECTION_SINGULARITY_MODIFY_NAME);
Section motion::core::job::SectionNameList::g_singularityHandle(  SECTION_SINGULARITY_HANDLE_NAME);

Section motion::core::job::SectionNameList::g_safeZoneInit(      SECTION_SAFE_ZONE_INIT_NAME);
Section motion::core::job::SectionNameList::g_safeZoneMod(       SECTION_SAFE_ZONE_MOD_NAME);
Section motion::core::job::SectionNameList::g_safeZoneCheck(     SECTION_SAFE_ZONE_CHECK_NAME);

Section motion::core::job::SectionNameList::g_pathSyncSignal(    SECTION_PATH_SYNC_SIGNAL_NAME);

Section motion::core::job::SectionNameList::g_endOfGeometryPrep(    SECTION_END_OF_GEOMETRY_PREP_NAME);             // This marks the END of the Geometry Preparation, put all sections that are before above this line.

Section motion::core::job::SectionNameList::g_dynamicsPreparationInit(SECTION_DYNAMICS_PREPARATION_INIT_NAME);
Section motion::core::job::SectionNameList::g_initCmdTransitionLim(SECTION_INIT_CMD_TRANSITION_LIM_NAME);
Section motion::core::job::SectionNameList::g_modCmdTransitionLim(SECTION_MOD_CMD_TRANSITION_LIM_NAME);
Section motion::core::job::SectionNameList::g_prepDynLimits(     SECTION_PREP_DYN_LIMITS_NAME);
Section motion::core::job::SectionNameList::g_prepCmdTransition( SECTION_PREP_CMD_TRANSITION_NAME);
Section motion::core::job::SectionNameList::g_prepDynamics(      SECTION_PREP_DYNAMICS_NAME);
Section motion::core::job::SectionNameList::g_prepAddDynamics(   SECTION_PREP_ADDITIONAL_DYNAMICS_NAME);
Section motion::core::job::SectionNameList::g_prepDynamicsReady( SECTION_PREP_DYNAMICS_READY_NAME);

Section motion::core::job::SectionNameList::g_prepLimitsBlending(SECTION_PREP_LIMITS_BLENDING_NAME);
Section motion::core::job::SectionNameList::g_prepBlending(      SECTION_PREP_BLENDING_NAME);
Section motion::core::job::SectionNameList::g_preExecOpMode(     SECTION_PREEXEC_OPMODE_NAME);
Section motion::core::job::SectionNameList::g_preExec(           SECTION_PREEXEC_NAME);
Section motion::core::job::SectionNameList::g_execPreProcess(    SECTION_EXEC_PRE_PROCESS_NAME);
Section motion::core::job::SectionNameList::g_execOverride(      SECTION_EXEC_OVERRIDE_NAME);
Section motion::core::job::SectionNameList::g_execDynamics(      SECTION_EXEC_DYNAMICS_NAME);
Section motion::core::job::SectionNameList::g_execGeometry(      SECTION_EXEC_GEOMETRY_NAME);
Section motion::core::job::SectionNameList::g_execPostProcess(   SECTION_EXEC_POST_PROCESS_NAME);
Section motion::core::job::SectionNameList::g_execBlending(      SECTION_EXEC_BLENDING_NAME);
Section motion::core::job::SectionNameList::g_execAcsPosFinal(   SECTION_EXEC_ACS_POS_FINAL_NAME);
Section motion::core::job::SectionNameList::g_execFinal(         SECTION_EXEC_FINAL_NAME);



std::vector<std::string> motion::core::job::SectionNameList::getSectionNameList()
{
  std::vector<std::string> res;
  res.push_back( g_objData.getName( ) );
  res.push_back( g_cmdData.getName( ) );
  res.push_back( g_preWait.getName( ) );
  res.push_back( g_modStartPos.getName( ) );
  res.push_back( g_startposReady.getName( ) );
  res.push_back( g_initPrep.getName( ) );
  res.push_back( g_modPrep.getName( ) );
  res.push_back( g_initJointTrafo.getName( ) );
  res.push_back( g_initPrepPost.getName( ) );
  res.push_back( g_commonPrepDataReady.getName( ) );
  res.push_back( g_getCmdStartPos.getName( ) );
  res.push_back( g_calcTargetPos.getName( ) );
  res.push_back( g_getCmdTargetPos.getName( ) );
  res.push_back( g_targetPosReady.getName( ) );
  res.push_back( g_getAbsEndPos.getName( ) );
  res.push_back( g_checkGeo.getName( ) );
  res.push_back( g_setAxisHints.getName( ) );
  res.push_back( g_modifyEndPos.getName( ) );
  res.push_back( g_setCmdEndPosPCS.getName( ) );
  res.push_back( g_setCmdEndPosACS.getName( ) );
  res.push_back( g_posPCSReady.getName( ) );
  res.push_back( g_prepCutCompPreInit.getName());
  res.push_back( g_prepCutCompInit.getName());
  res.push_back( g_prepCutCompShift.getName());
  res.push_back( g_prepCutCompIntersec.getName());
  res.push_back( g_prepCutCompClose.getName());
  res.push_back( g_prepCutCompCollision.getName());
  res.push_back( g_prepCutCompFinish.getName());
  res.push_back( g_prepMoveJump.getName( ) ) ;
  res.push_back( g_prepPolyTrans.getName( ) );
  res.push_back( g_geoModReady.getName()) ;
  res.push_back( g_prepGeometry.getName( ) );
  res.push_back( g_calcPosACS.getName( ) );
  res.push_back( g_checkPosACS.getName( ) );
  res.push_back( g_posACSReady.getName( ) );
                 
  res.push_back( g_geometryInput.getName( ) );
  res.push_back( g_geometryPathPCS.getName( ) );
  res.push_back( g_geometryAddPCSGeo.getName( ) );
  res.push_back( g_geometryPCSReady.getName( ) );
  res.push_back( g_geometryPCSTrafo.getName( ) );
  res.push_back( g_geometryPathWCS.getName( ) );
  res.push_back( g_geometryWCSReady.getName( ) );
  res.push_back( g_geometryWCSTrafo.getName( ) );
  res.push_back( g_geometryFwdAxisOri.getName() );
  res.push_back( g_geometryToolOffset.getName( ) );
  res.push_back( g_geometryPathTool0.getName( ) );
  res.push_back( g_geometryPathMCS.getName( ) );
  res.push_back( g_geometryMCSReady.getName( ) );
  res.push_back( g_geometryACSTrafoAdd.getName( ) );
  res.push_back( g_geometryACSTrafoOri.getName( ) );
  res.push_back( g_geometryACSTrafo.getName( ) );
  res.push_back( g_geometryPathACS.getName( ) );
  res.push_back( g_geometryACSReady.getName( ) );
  res.push_back( g_geometryOutput.getName( ) );
                 
  res.push_back( g_singularityDetect.getName() );
  res.push_back( g_singularityModify.getName() );
  res.push_back( g_singularityHandle.getName() );

  res.push_back( g_safeZoneInit.getName() );
  res.push_back( g_safeZoneMod.getName() );
  res.push_back( g_safeZoneCheck.getName() );

  res.push_back( g_pathSyncSignal.getName() );
  
  res.push_back( g_endOfGeometryPrep.getName() );

  res.push_back( g_dynamicsPreparationInit.getName() );
  res.push_back( g_initCmdTransitionLim.getName() );
  res.push_back( g_modCmdTransitionLim.getName() );
  res.push_back( g_prepDynLimits.getName( ) );
  res.push_back( g_prepCmdTransition.getName() );
  res.push_back( g_prepDynamics.getName( ) );
  res.push_back( g_prepAddDynamics.getName( ));
  res.push_back( g_prepDynamicsReady.getName( ));
  res.push_back( g_prepLimitsBlending.getName( ) );
  res.push_back( g_prepBlending.getName( ) );
  res.push_back( g_preExecOpMode.getName( ) );
  res.push_back( g_preExec.getName( ) );
  res.push_back( g_execPreProcess.getName( ) );
  res.push_back( g_execOverride.getName( ) );
  res.push_back( g_execDynamics.getName( ) );
  res.push_back( g_execGeometry.getName( ) );
  res.push_back( g_execPostProcess.getName( ) );
  res.push_back( g_execBlending.getName( ) );
  res.push_back( g_execAcsPosFinal.getName());
  res.push_back( g_execFinal.getName( ) );
  
  return res;
}


// --------------------------------------- Forward trafo -------------------------------------

Section FwdTrafoSectionNameList::g_inputACS(   SECTION_FWD_TRAFO_INPUT_NAME);
Section FwdTrafoSectionNameList::g_ACStoMCS(   SECTION_FWD_TRAFO_ACS_TO_MCS_NAME);
Section FwdTrafoSectionNameList::g_ACStoMCSOri(SECTION_FWD_TRAFO_ACS_TO_MCS_ORI_NAME);
Section FwdTrafoSectionNameList::g_ACStoMCSAdd(SECTION_FWD_TRAFO_ACS_TO_MCS_ADD_NAME);
Section FwdTrafoSectionNameList::g_MCStoTCP(   SECTION_FWD_TRAFO_MCS_TO_TCP_NAME);
Section FwdTrafoSectionNameList::g_BwdAxisOri( SECTION_FWD_TRAFO_BWD_AXIS_ORI_NAME);
Section FwdTrafoSectionNameList::g_TCPtoPCS(   SECTION_FWD_TRAFO_TCP_TO_PCS_NAME);
Section FwdTrafoSectionNameList::g_moduloPCS(  SECTION_FWD_TRAFO_MODULO_PCS_NAME);
Section FwdTrafoSectionNameList::g_outputPCS(  SECTION_FWD_TRAFO_OUTPUT_NAME);

std::vector<std::string> motion::core::job::FwdTrafoSectionNameList::getSectionNameList()
{
  std::vector<std::string> res;
  res.push_back( g_inputACS.getName( ) );
  res.push_back( g_ACStoMCS.getName( ) );
  res.push_back( g_ACStoMCSOri.getName( ) );
  res.push_back( g_ACStoMCSAdd.getName( ) );
  res.push_back( g_MCStoTCP.getName( ) );
  res.push_back(g_BwdAxisOri.getName( ) );
  res.push_back( g_TCPtoPCS.getName( ) );
  res.push_back( g_moduloPCS.getName( ) );
  res.push_back( g_outputPCS.getName( ) );

  return res;
}


// --------------------------------------- Backward trafo -------------------------------------

Section BwdTrafoSectionNameList::g_inputPCS(   SECTION_BWD_TRAFO_INPUT_NAME);
Section BwdTrafoSectionNameList::g_PCStoTCP(   SECTION_BWD_TRAFO_PCS_TO_TCP_NAME);
Section BwdTrafoSectionNameList::g_FwdAxisOri( SECTION_BWD_TRAFO_FWD_AXIS_ORI_NAME);
Section BwdTrafoSectionNameList::g_TCPtoMCS(   SECTION_BWD_TRAFO_TCP_TO_MCS_NAME);
Section BwdTrafoSectionNameList::g_MCStoACSAdd(SECTION_BWD_TRAFO_MCS_TO_ACS_ADD_NAME);
Section BwdTrafoSectionNameList::g_MCStoACSOri(SECTION_BWD_TRAFO_MCS_TO_ACS_ORI_NAME);
Section BwdTrafoSectionNameList::g_MCStoACS(   SECTION_BWD_TRAFO_MCS_TO_ACS_NAME);
Section BwdTrafoSectionNameList::g_moduloACS(  SECTION_BWD_TRAFO_MODULO_ACS_NAME);
Section BwdTrafoSectionNameList::g_outputACS(  SECTION_BWD_TRAFO_OUTPUT_NAME);

std::vector<std::string> motion::core::job::BwdTrafoSectionNameList::getSectionNameList( )
{
  std::vector<std::string> res;
  res.push_back( g_inputPCS.getName( ) );
  res.push_back( g_PCStoTCP.getName( ) );
  res.push_back(g_FwdAxisOri.getName( ) );
  res.push_back( g_TCPtoMCS.getName( ) );
  res.push_back( g_MCStoACSAdd.getName( ) );
  res.push_back( g_MCStoACSOri.getName( ) );
  res.push_back( g_MCStoACS.getName( ) );
  res.push_back( g_moduloACS.getName( ) );
  res.push_back( g_outputACS.getName( ) );

  return res;
}


// --------------------------------------- Forward trafo2 -------------------------------------

Section FwdTrafo2SectionNameList::g_inputTCP(SECTION_FWD_TRAFO2_INPUT_NAME);
Section FwdTrafo2SectionNameList::g_TCPtoMCSF(SECTION_FWD_TRAFO2_TCP_TO_MCSF_NAME);
Section FwdTrafo2SectionNameList::g_MCSFtoWCS(SECTION_FWD_TRAFO2_MCSF_TO_WCS_NAME);
Section FwdTrafo2SectionNameList::g_WCStoCCS(SECTION_FWD_TRAFO2_WCS_TO_CCS_NAME);
Section FwdTrafo2SectionNameList::g_outputCCS(SECTION_FWD_TRAFO2_OUTPUT_NAME);

std::vector<std::string> motion::core::job::FwdTrafo2SectionNameList::getSectionNameList()
{
  std::vector<std::string> res;
  res.push_back(g_inputTCP.getName());
  res.push_back(g_TCPtoMCSF.getName());
  res.push_back(g_MCSFtoWCS.getName());
  res.push_back(g_WCStoCCS.getName());
  res.push_back(g_outputCCS.getName());

  return res;
}


// --------------------------------------- Backward trafo2 -------------------------------------

Section BwdTrafo2SectionNameList::g_inputCCS(SECTION_BWD_TRAFO2_INPUT_NAME);
Section BwdTrafo2SectionNameList::g_CCStoWCS(SECTION_BWD_TRAFO2_CCS_TO_WCS_NAME);
Section BwdTrafo2SectionNameList::g_WCStoMCSF(SECTION_BWD_TRAFO2_WCS_TO_MCSF_NAME);
Section BwdTrafo2SectionNameList::g_MCSFtoTCP(SECTION_BWD_TRAFO2_MCSF_TO_TCP_NAME);
Section BwdTrafo2SectionNameList::g_outputTCP(SECTION_BWD_TRAFO2_OUTPUT_NAME);

std::vector<std::string> motion::core::job::BwdTrafo2SectionNameList::getSectionNameList()
{
  std::vector<std::string> res;
  res.push_back(g_inputCCS.getName());
  res.push_back(g_CCStoWCS.getName());
  res.push_back(g_WCStoMCSF.getName());
  res.push_back(g_MCSFtoTCP.getName());
  res.push_back(g_outputTCP.getName());

  return res;
}
