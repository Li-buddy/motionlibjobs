#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_object_base.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements some common methods of all jobs.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <string>

#include "i_job_object.h"
#include "motion/common/debug_trace.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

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
      
      /// @brief Helper, to check a vector of JobResults for any fail-result. Return this or STS_OK, when all was successful.
      /// Typical usage: when registering inputs or outputs of a JobObject.
      /// @param[in] result    vector with JobResults
      /// @return First found error result in vector or 
      inline motion::core::job::JobResult checkResultsVector(const std::vector<motion::core::job::JobResult>& result)
      {
        auto badRes = std::find_if(result.begin(), result.end(), [] (JobResult res)
                                   {
                                     return jobStatusFailed(res);
                                   });
        return (badRes != result.end()) ? *badRes : JobResult::STS_OK;
      }

      /// @brief Helper, to check a vector of JobResults for any fail-result. Return this (and a trace) or STS_OK, when all was successful.
      /// Typical usage: when registering inputs or outputs of a JobObject.
      /// @param[in] result    vector with pairs of JobResults and strings (trace info)
      /// @return First found error result in vector or 
      inline motion::core::job::JobResult checkResultsVector(const std::vector<std::pair<motion::core::job::JobResult, std::string>>& result)
      {
        auto badRes = std::find_if(result.begin(), result.end(), [] (const std::pair<JobResult, std::string>& entry)
                                   {
                                     return jobStatusFailed(entry.first);
                                   });
        if (badRes != result.end())
        {
          MOTION_CORE_TRACE_ERROR("Error result 0x%x for entry %s", badRes->first, badRes->second.c_str());
        }
        return (badRes != result.end()) ? badRes->first : JobResult::STS_OK;
      }

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------
      
      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class JobObjectBase
      //! This is the common interface for all jobs.
      //! All JobObjects should derive from this base class and override all required methods.
      class JobObjectBase : public IJobObject
      {

      public: // methods
        
        //! @brief Destructor
        virtual ~JobObjectBase() noexcept = default;

        virtual JobResult registerOutputs(IJobDataHandler* handler) override { return handler ? JobResult::STS_OK : JobResult::ERR_INVALID_POINTER; }
        virtual JobResult registerInputs(IJobDataHandler* handler) override { return handler ? JobResult::STS_OK : JobResult::ERR_INVALID_POINTER; }
        virtual JobResult setJobData(const IContainer* /*jobData*/) override { return JobResult::STS_OK; }
        virtual JobResult checkParameter(const IContainer* /*values*/, dia::IDia* /*diagnosis*/) const override { return JobResult::STS_OK; }
        virtual std::string getJobString( ) const override { return ""; }
        virtual const IContainer* getJobData() const override { return nullptr; }
        virtual bool copyToInsertCmd() const override { return true;}
        virtual JobResult copyOutputs(IJobObject* /*destObj*/) const override { return JobResult::STS_OK; }
        virtual JobResult setCmdOptMetaInfo(const OptMetaInfo /*optMetaInfo*/) override {return JobResult::STS_OK;}
        virtual OptMetaInfo getCmdOptMetaInfo() const override {return OptMetaInfo::OPT_PERM_AVERAGE;}

      };
    }
  }
}
