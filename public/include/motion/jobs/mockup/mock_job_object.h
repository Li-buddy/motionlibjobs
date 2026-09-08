#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_job_object.h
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
//! This file is part of the motion library and implements a mockup for a job object.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "cstring"
#include "motion/jobs/interface/job_object_base.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace test {

  // ---------------------------------------------------------------------------
  // Declaration of symbolic constants
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Declaration of macros
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Declaration of data types
  // ---------------------------------------------------------------------------

  //!ReturnValue identifier for the mockup of the jobobject
  enum class ReturnValueIdentifier : std::uint32_t
  {
    ADD_TO_JOBLIST = 0,     //!< ID of return value for addJobsToJoblist
    REGISTER_OUTPUT,        //!< ID of return value for registerOutputs
    REGISTER_INPUT,         //!< ID of return value for registerInputs
    SET_JOB_DATA,           //!< ID of return value for setJobData
    CHECK_PARAMETER,        //!< ID of return value for checkParameter
    SET_METAINFO,           //!< ID of return value for setCmdOptMetaInfo
    COUNT                   //!< number of entries here
  };

  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  //! @class MockJobObject
  //! @brief This class implements a mockup for a job object.
  class MockJobObject : public motion::core::job::JobObjectBase
  {
  public:
    //! @brief Constructor
    MockJobObject( ) = default;
    //! @brief Destructor
    virtual ~MockJobObject() noexcept = default;

    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) override { return m_returnResults[static_cast<std::uint32_t> (ReturnValueIdentifier::ADD_TO_JOBLIST)]; }
    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler* /*handler*/) override { return m_returnResults[static_cast<std::uint32_t> (ReturnValueIdentifier::REGISTER_OUTPUT)]; }
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler* /*handler*/) override { return m_returnResults[static_cast<std::uint32_t> (ReturnValueIdentifier::REGISTER_INPUT)]; }
    motion::core::job::JobResult setJobData(const motion::core::IContainer* /*container*/) override { return m_returnResults[static_cast<std::uint32_t> (ReturnValueIdentifier::SET_JOB_DATA)]; }

    motion::core::IAmCreatable* createNew() const override
    {
      auto newObj = new MockJobObject();
      memcpy(newObj->m_returnResults, m_returnResults, sizeof(m_returnResults));
      newObj->m_optMetaInfo = m_optMetaInfo;
      newObj->m_jobObjectID = m_jobObjectID;
      return newObj;
    }
    motion::core::IAmCreatable::IDType getID() const override { return m_jobObjectID.c_str(); }
    motion::core::job::JobResult checkParameter(const motion::core::IContainer* /*values*/, motion::core::dia::IDia* /*diagnosis*/) const override { return m_returnResults[static_cast<std::uint32_t> (ReturnValueIdentifier::CHECK_PARAMETER)]; }

    motion::core::job::JobResult setCmdOptMetaInfo(const motion::core::job::OptMetaInfo optMetaInfo) override {m_optMetaInfo = optMetaInfo; return m_returnResults[static_cast<std::uint32_t> (ReturnValueIdentifier::SET_METAINFO)];}
    motion::core::job::OptMetaInfo getCmdOptMetaInfo() const override {return m_optMetaInfo;}

    /// @brief set a new return value for the given method
    /// @param[in]  returnID      select the method, that should get a new return value
    /// @param[in]  returnValue   the new return value
    void setReturnValue(ReturnValueIdentifier returnID, motion::core::job::JobResult returnValue) { m_returnResults[static_cast<std::uint32_t> (returnID)] = returnValue; }

  public: // data
    std::string m_jobObjectID = "test::MockJobObject";   //!< Object ID returned by getID()

  private: // data
    motion::core::job::JobResult m_returnResults[static_cast<std::size_t>(ReturnValueIdentifier::COUNT)] {motion::core::job::JobResult::STS_OK};   ///< Return values of all methods
    motion::core::job::OptMetaInfo m_optMetaInfo {motion::core::job::OptMetaInfo::OPT_PERM_AVERAGE};                                               ///< Meta info of the job object
  };
}
