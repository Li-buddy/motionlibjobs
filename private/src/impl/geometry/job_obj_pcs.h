#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_obj_pcs.h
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
//! PCS transformations.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/common/interface/i_dia.h"
#include "motion/kinematics/interface/i_affine_coord_trafo.h"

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

class TestCmdOptPCS;
class TestJobObjPCS;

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
      //! @class JobObjPCS
      //! Job object for PCS transformations.
      class JobObjPCS : public JobObjectBase
      {
      public: // methods

        //! @brief Constructor
        explicit JobObjPCS() = default;
        //! @brief Destructor
        virtual ~JobObjPCS() noexcept = default;

        friend class ::TestCmdOptPCS;   //!< requires access for unit tests
        friend class ::TestJobObjPCS;   //!< requires access for unit tests

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs(IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        JobResult setJobData(const IContainer* jobData) final;
        const IContainer* getJobData() const final;
        std::string getJobString( ) const final;

        JobResult checkParameter(const IContainer* /*optValues*/, dia::IDia* /*diagnosis*/) const final { return JobResult::STS_OK; }


      private: // methods

        //! @brief get the PCS parameters
        //! @return     the PCS parameters
        const cmd::OptPCS& getParam() const;

        //! @brief Job for backward transformation
        //! @param[in,out]  context     trafo context
        //! @return     STATUS_OK, when okay.
        JobResult bwdTrafo(const JobListContext &context);

        //! @brief Job for forward transformation
        //! @param[in,out]  context     trafo context
        //! @return     STATUS_OK, when okay.
        JobResult fwdTrafo(const JobListContext &context);

        /// @brief Job for a backward transformation of kinPose from {PCS} to {MCS}
        /// @param[in]  kinPosePCS        Given kinPose in {PCS}.
        /// @param[out] kinPoseMCS        Calculated kinPose in {MCS}.
        /// @return     STATUS_OK, when okay.
        JobResult bwdTrafo(const KinematicsPos& kinPosePCS, KinematicsPos& kinPoseMCS);

      private: // data
        cmd::OptPCS m_pcsData;                 //!< PCS parameter of the cmd option.

        const KinematicsPos* m_pcsPosExec{};   //!< (INPUT)  position refering to PCS (backward transformation in execution joblist)
        KinematicsPos m_mcsPosExec;            //!< (OUTPUT) position refering to MCS (backward transformation in execution joblist)

        const KinematicsPos* m_tcpPosExec{};   //!< (INPUT)  position refering to tool center point (backward transformation in execution joblist)
        KinematicsPos m_tool0PosExec;          //!< (OUTPUT) position refering to tool zero point (backward transformation in execution joblist)

        const KinCapabilities* m_capabilities {};  ///< (INPUT) capabilities of the kinematics
        std::unique_ptr<geo::IAffineCoordTrafo> m_coordTrafo {geo::getAffineCoordTrafoObject()};   ///< interface to affine coord trafo
      };
    }
  }
}
