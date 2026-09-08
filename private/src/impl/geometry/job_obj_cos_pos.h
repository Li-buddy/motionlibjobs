#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_obj_cos_pos.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2020
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the job object for
//! kinematics coordinate system update.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <functional>

#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/common/interface/i_dia.h"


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
namespace motion
{
  namespace core
  { 
    class IContainer;
  }
}

//class TestCmdOptPCS;
//class TestJobObjCosPos;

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
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class JobObjCosPos
      //! Job object for PCS transformations.
      class JobObjCosPos : public JobObjectBase
      {
      public: // methods

        //! @brief Constructor
        explicit JobObjCosPos() = default;
        //! @brief Destructor
        virtual ~JobObjCosPos() noexcept = default;

        //friend class ::TestCmdOptPCS;
        //friend class ::TestJobObjCosPos;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerInputs(IJobDataHandler *handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        std::string getJobString( ) const final;
        bool copyToInsertCmd() const final { return false;}

      private: // methods

        //! @brief Job for updating interpolation position for all coordinate systems in kinematics data
        //! @param[in,out]  context     trafo context
        //! @return     STATUS_OK, when okay.
        JobResult updateIpoKinData();

        //! @brief build up the vector containing the COS update functions
        //! @return     STATUS_OK, when okay.
        JobResult buildUpdateFuncVector();

        //! @brief generates the function vector component for MCS calculation
        //! @param[in] basisCoord  interpolating coordinate system in execution (ACS or PCS)  
        void  buildUpCalculationStepMCS(cmd::kin::CmdTargetCOS basisCOS);

        //! @brief generates the function vector component for WCS calculation
        //! @param[in] basisCoord  interpolating coordinate system in execution (ACS or PCS)  
        void buildUpCalculationStepWCS(cmd::kin::CmdTargetCOS basisCOS);

        //! @brief generates the function vector component for PCS calculation
        //! @param[in] basisCoord  interpolating coordinate system in execution (ACS or PCS)  
        void buildUpCalculationStepPCS(cmd::kin::CmdTargetCOS basisCOS);

      private: // data
        const ICmdPtr* m_cmd{};                                        ///< (INPUT) cmd in which this job runs.
        const IObjPtr* m_iObjPtr {};                                   ///< (INPUT) Interface of the motion object
        const ObjKinData*    m_kinData{};                              ///< (INPUT)  kinematics data for updating interpolated coordinate system positions
        const KinematicsPos* m_pcsIpoPos{};                            ///< (INPUT)  position refering to product coordinate system (PCS)
        const KinematicsPos* m_mcsIpoPos{};                            ///< (INPUT)  position refering to machine coordinate system (MCS)
        const KinematicsPos* m_wcsIpoPos{};                            ///< (INPUT)  position refering to world coordinate system (WCS)
        const IpoKinPos* m_IpoKinPosGeometry{};                        ///< (INPUT)  position refering to ipo position at section g_execGeometry
        const IpoKinPos* m_IpoKinPosFinal{};                           ///< (INPUT)  position refering to ipo position at section g_execFinal
        const motion::core::IGeometryReadPtr* m_iGeoReadItfPtr {};     ///< (INPUT) geometry interface for only read access to all geometry data

        KinematicsPos m_targetPos{};                                   //!<  used for internal calculations only
        motion::core::cmd::OriCap  m_oriCap {};                        //!< active trafo orientation  
        std::vector < std::function<JobResult() >> m_cosUpdateFunc{};  //!< vector of coordinate system update functions
      };
    }
  }
}
