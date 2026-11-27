// ---------------------------------------------------------------------------
//
//! @file       obj_register.cpp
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
//! This header file is part of the motion library and implements
//! the objects registration in the creatable object factory.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/obj_register.h"

#include "job/job_list.h"
#include "job/job_list_reentrant.h"
#include "job/job_datahandler.h"

#include "geometry/job_obj_blending.h"
#include "geometry/job_obj_pcs.h"
#include "geometry/job_obj_mcs.h"
#include "tool/job_obj_tool_lengths.h"
#include "tool/job_obj_tool_data.h"
#include "geometry/job_obj_safe_zones.h"
#include "geometry/job_obj_kin_jog.h"
#include "geometry/job_obj_cos_pos.h"
#include "geometry/job_obj_active_plane.h"
#include "geometry/job_obj_kin_singularity.h"
#include "ipo/job_obj_ipo_axs.h"
#include "ipo/job_obj_ipo_axs_vel.h"
#include "ipo/job_obj_ipo_axs_trq.h"
#include "ipo/job_obj_ipo_kin_async.h"
#include "ipo/job_obj_radial_acc_limit.h"
#include "misc/job_obj_kin_common.h"
#include "misc/job_obj_kin_axs_dyn_lim.h"
#include "misc/job_obj_kin_nonbuffered.h"
#include "misc/job_obj_feedgroup.h"
#include "wait/job_obj_pre_wait.h"
#include "misc/job_obj_sls_move_direct.h"
#include "operationmode/job_obj_op_mode.h"
#include "retrace/job_obj_retrace.h"
#include "retrace/job_obj_retrace_generated.h"

#include "motion/common/debug_trace.h"
#include "ipo/ivaj/job_obj_kin_ivaj.h"
#include "ipo/cont_motion/job_obj_cont_motion.h"
#include "transition/job_obj_poly_trans.h"

#include "geometry/job_obj_geo_linear_pos.h"
#include "geometry/job_obj_geo_slerp_ori.h"
#include "geometry/job_obj_geo_linear_add_axes.h"
#include "geometry/job_obj_geo_async_add_axes.h"
#include "geometry/job_obj_geo_poly5_pos.h"
#include "geometry/job_obj_geo_poly5_add_axes.h"
#include "geometry/job_obj_geo_bspline_polytrans_ori.h"
#include "geometry/job_obj_geo_2d_circular_pos.h"
#include "geometry/job_obj_geo_3d_circular_pos.h"
#include "geometry/job_obj_geo_cyclic_set_point_pcs.h"
#include "geometry/job_obj_kin_pose_helper.h"
#include "geometry/job_obj_kin_reentry.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core;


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
// Declaration of classes and structures
// ---------------------------------------------------------------------------

ObjFactoryResult motion::jobs::ObjRegister::registerAllObj( IObjFactory *factory )
{
  // all objects to be registered
  std::vector< SingleObj > objects {
    {new job::JobObjBlending(),     ObjFactoryType::JOB_OBJECT},
    {new job::JobObjPCS(),          ObjFactoryType::JOB_OBJECT},
    {new job::JobObjMCS(),          ObjFactoryType::JOB_OBJECT},
    {new job::JobObjToolLengths(),  ObjFactoryType::JOB_OBJECT},
    {new job::JobObjToolData(),     ObjFactoryType::JOB_OBJECT},
    {new ipo::JobObjIpoKinAsync(),  ObjFactoryType::JOB_OBJECT},
    {new ipo::JobObjIpoAxs(),       ObjFactoryType::JOB_OBJECT},
    {new ipo::JobObjIpoAxsVel(),    ObjFactoryType::JOB_OBJECT},
    {new ipo::JobObjIpoAxsTrq(),    ObjFactoryType::JOB_OBJECT},
    {new job::JobObjKinCommon(),    ObjFactoryType::JOB_OBJECT},
    {new job::JobObjKinJog(),       ObjFactoryType::JOB_OBJECT},
    {new job::JobObjCosPos(),       ObjFactoryType::JOB_OBJECT},
    {new job::JobObjSafeZones(),    ObjFactoryType::JOB_OBJECT},
    {new job::JobObjKinAxsDynLim(), ObjFactoryType::JOB_OBJECT},
    {new job::JobObjPreWait(),      ObjFactoryType::JOB_OBJECT},
    {new job::JobObjKinNonbuffered(), ObjFactoryType::JOB_OBJECT},
    {new job::JobObjFeedGroup(),    ObjFactoryType::JOB_OBJECT},
    {new job::JobObjActivePlane(),  ObjFactoryType::JOB_OBJECT},
    {new job::JobObjKinSingularity(), ObjFactoryType::JOB_OBJECT},
    {new job::JobObjSLSMoveDirect(), ObjFactoryType::JOB_OBJECT},
    {new opmode::JobObjOpMode(),    ObjFactoryType::JOB_OBJECT},
    {new job::JobObjRetrace(),      ObjFactoryType::JOB_OBJECT},
    {new job::JobObjRetraceGenerated(), ObjFactoryType::JOB_OBJECT},

    {new job::JobList(),            ObjFactoryType::JOB_LIST},
    {new job::JobListReentrant(),   ObjFactoryType::JOB_LIST},

    {new job::JobDataHandler(),     ObjFactoryType::JOB_DATAHANDLER},

    { new job::JobObjKinIVAJ(), ObjFactoryType::JOB_OBJECT},
    { new job::JobObjContMotion(), ObjFactoryType::JOB_OBJECT},
    { new transition::JobObjPolyTrans(), ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoLinearPos, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoSlerpOri, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoLinearAddAxes, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoAsyncAddAxes, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoPoly5Pos, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoPoly5AddAxes, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoBSplinePolytransOri, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeo3dCircularPos, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeo2dCircularPos, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjGeoCyclicSetPointPCS, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjKinPoseHelper, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjRadialAccLimit, ObjFactoryType::JOB_OBJECT},
    { new job::JobObjKinReEntry, ObjFactoryType::JOB_OBJECT}
  };

  ObjFactoryResult result = ObjFactoryResult::STS_OK;
  for ( auto &ptr : objects )
  {
    if ( !ptr.m_objPtr )
    {
      return ObjFactoryResult::ERR_OUT_OF_MEMORY;
    }
    std::unique_ptr<motion::core::IAmCreatable> uPtr( ptr.m_objPtr );
    ObjFactoryResult res = factory->registerObj( uPtr, ptr.m_type );
    if ( objFactoryResultStatusFailed( res ) && ( ObjFactoryResult::ERR_REGISTER_TWICE != res ))
    {
      MOTION_CORE_TRACE_MESSAGE("Could not register object %s at object factory!", ptr.m_objPtr->getClassName());
      result = res;
    }
  }

  return result;
}
