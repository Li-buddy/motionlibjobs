#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_obj_ipo_kin.h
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
//! This file is part of the motion library and defines the interface of the
//! kinematics interpolator job object
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/math/interface/i_ipo.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace ipo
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

      //! @class IJobObjIpoKin
      //! This is the interface class for the kinematics interpolator job object.
      class IJobObjIpoKin : public job::JobObjectBase
      {
      public: // methods

        //! @brief Destructor.
        virtual ~IJobObjIpoKin() noexcept = default;
        
        //! @brief get a copy of the active ipo including the initial parameters (not modified by override or similar functions)
        //! @return a copy of the active ipo including the initial parameters (not modified by override or similar functions)
        virtual IIpo *getIpoCopy() const = 0;


        //! @brief absolute execution (to be called in the preparation of the command from foreign job objects)
        //! @param[in]  ipo       pointer to ipo
        //! @param[in]  timeAbs   absolute time, calculate the pos/vel/acc/jrk for this time stamp
        //! @param[out] pos       calculated position at the time stamp timeAbs
        //! @param[out] vel       calculated velocity at the time stamp timeAbs
        //! @param[out] acc       calculated acceleration at the time stamp timeAbs
        //! @param[out] jrk       calculated jerk at the time stamp timeAbs
        //! @return success or error
        virtual IpoResult executeAbs(IIpo* ipo, double timeAbs, double& pos, double& vel, double& acc, double& jrk) = 0;

        //! @brief absolute preparation (to be called in the preparation of the command from foreign job objects)
        //! @param[in]  ipo       pointer to ipo
        //! @return success or error
        virtual motion::core::job::JobResult prepareAbs(IIpo* ipo) = 0;
      };
    }
  }
}
