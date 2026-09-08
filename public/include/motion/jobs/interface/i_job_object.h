#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_object.h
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
//! This file is part of the motion library and implements the interface of all jobs.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <string>
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/base/interface/i_am_creatable_sdk_basic.h"


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

namespace motion
{
  namespace core
  {
    class IContainer;
    namespace cmd
    {
      class ICmd;
    }
    namespace job
    {
      class IJobList;
      class IJobDataHandler;
    }
    namespace dia
    {
      class IDia;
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
    namespace job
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

      /// @brief Enumeration to implement some simplified RTTI for the IJobObject interface.
      enum class IJobObjectType
      {
        TYPE_0,       ///< basic type in the first official version of the SDK
        TYPE_1,       ///< reserved for future use
        TYPE_2,       ///< reserved for future use
        TYPE_3,       ///< reserved for future use
        TYPE_4,       ///< reserved for future use
      };

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      //! @brief This is the interface for all JobObjects.
      class IJobObject : public IAmCreatable
      {

      public: // methods
        
        //! @brief Destructor
        virtual ~IJobObject() noexcept = default;

        /// @brief Get the type of this JobObject interface static (used for simplified RTTI).
        /// @return the type of this JobObject interface
        static IJobObjectType getTypeStatic() { return IJobObjectType::TYPE_0; }

        /// @brief Get the type of the implementation object (used for simplified RTTI).
        /// @return the type of the implementation object
        virtual IJobObjectType getType() const { return getTypeStatic(); }

        //! @brief Add all needed jobs of the module to the given joblist
        //! 
        //! @param[in]     jobList              Pointer to joblist the jobs should be added.
        //! @param[in]     jobListType          Type of joblist, the jobs should be added.
        //! @return        Return value         Indicates success or error.
        virtual JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) = 0;

        //! @brief The job object should register all it's outputs on the job data handler
        //! 
        //! @param[in]     handler              Pointer to the job data handler
        //! @return        Return value         Indicates success or error.
        virtual JobResult registerOutputs(IJobDataHandler *handler) = 0;

        //! @brief The job object should register all it's inputs on the job data handler
        //! 
        //! @param[in]     handler              Pointer to the job data handler
        //! @return        Return value         Indicates success or error.
        virtual JobResult registerInputs(IJobDataHandler *handler) = 0;

        //! @brief This method provides the job object with named type container data.
        //! 
        //! @param[in]     jobData              Pointer to named type data.
        //! @return        Return value         Indicates success or error.
        virtual JobResult setJobData(const IContainer* jobData) = 0;

        //! @brief check, if the parameters are valid (should be run before setJobData())
        //! @param[in]      values      parameter of the job object to be checked.
        //! @param[in,out]  diagnosis   diagnosis object to be filled in case of an error
        //! @return     STATUS_OK, when okay.
        virtual JobResult checkParameter(const IContainer* values, dia::IDia *diagnosis) const = 0;

        //! @brief This method returns a string, that contains the name of the job object and it's parameters to be shown in a front end.
        //! The returned string could be empty, when the job object is a pure internal (not programmable). In this case, it should not been shown to the user.
        //! Syntax for job strings:
        //!    "[<job name> '(' [ [ [<para>'=']<value> ',']*  [<para>'=']<value> ]* ')']"
        //!    examples: "", "wait()", "safeZones(zonePCS,zoneMCS)",  "blending(d1=3.0,d2=4.0)"
        //! @return        a string, that contains the name of the job object and it's parameters to be shown in a front end
        virtual std::string getJobString( ) const = 0;

        //! @brief This method returns the parameters of the JobObject in a IContainer or a nullptr (when this function is not required/supported).
        //! Note: This IContainer is related to the life time of the JobObject. When you destroy the JobObject, the IContainer becomes invalid.
        //! @return        the parameters of the JobObject in a IContainer or a nullptr (when this function is not required/supported)
        virtual const IContainer* getJobData() const = 0;

        //! @brief returns if the job object should be copied to a insert command
        //! @return     true, if the job object should be copied.
        virtual bool copyToInsertCmd() const = 0;

        /// @brief copies the output variables to the job object in the parameter
        /// @param[in]      destObj      pointer to job object in which the outputs should be copied.
        /// @return     return value     indicates success or error.
        virtual JobResult copyOutputs(IJobObject* destObj) const = 0;

        /// @brief This method provides the job object with the command option context in which it got created.
        /// @param[in]  optMetaInfo     Context of the command option that created this job object.
        /// @return     Return value    Indicates success or error.
        virtual JobResult setCmdOptMetaInfo(const OptMetaInfo optMetaInfo) = 0;

        /// @brief This method gets the command option context in which this job object got created.
        /// @return     meta infos of the job object.
        virtual OptMetaInfo getCmdOptMetaInfo() const = 0;
      };
    }
  }
}
