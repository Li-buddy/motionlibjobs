#pragma once

// ---------------------------------------------------------------------------
//
//! @file       mock_job_datahandler.h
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
//! This is the header file of the mockup for the job datahandler.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <map>
#include "motion/jobs/interface/i_job_datahandler.h"


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace test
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
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------
  //! @class MockJobDataHandler
  //! The mockup for the job datahandler
  class MockJobDataHandler : public motion::core::job::IJobDataHandler
  {
  public:
    //! @brief Destructor
    virtual ~MockJobDataHandler() noexcept = default;

  private:

    template <typename BASETYPE, typename SEMANTIC>
    friend class JobNamedType;

    motion::core::job::JobResult registerPublish(motion::core::DataID dataID, const motion::core::job::IJobSection * const section, const char* /*writerName*/, const motion::core::IContainer *container) override
    {
      auto dataPublished = m_publishedData.find(dataID);
      if (dataPublished != m_publishedData.end())
      {
        // this data type is published somewhere (now check for the same section)
        auto data = dataPublished->second.find(section->getID());
        if (data != dataPublished->second.end())
        {
          return motion::core::job::JobResult::ERR_DATA_DOUBLE_WRITE;
        }
      }
      m_publishedData[dataID][section->getID()] = container;
      return motion::core::job::JobResult::STS_OK;
    }

    motion::core::job::JobResult registerRead(motion::core::DataID dataID, const motion::core::job::IJobSection * const section, motion::core::job::SectionMatchMode matchMode, const char* /*readerName*/, const motion::core::IContainer * &container) override
    {
      auto dataPublished = m_publishedData.find(dataID);
      if (dataPublished == m_publishedData.end())
      {
        // this data is never published
        return motion::core::job::JobResult::ERR_DATA_NEVER_WRITTEN;
      }

      if (matchMode == motion::core::job::SectionMatchMode::MATCH_SECTION_EXACT)
      {
        auto data = dataPublished->second.find(section->getID());
        if (data == dataPublished->second.end())
        {
          // this dataID is not published in the given section
          return motion::core::job::JobResult::ERR_DATA_NOT_EXIST;
        }
        // here, we found one
        container = data->second;
        return motion::core::job::JobResult::STS_OK;
      }

      // matchmode == motion::core::job::SectionMatchMode::MATCH_SECTION_BEFORE
      // find the last section, that publishes the data
      for (auto data = dataPublished->second.crbegin(); data != dataPublished->second.crend(); ++data)
      {
        if (data->first < section->getID())
        {
          // found it!
          container = data->second;
          return motion::core::job::JobResult::STS_OK;
        }
      }
      return motion::core::job::JobResult::ERR_DATA_READ_TOO_EARLY;
    }
    motion::core::job::JobResult readWhenAvailable(motion::core::DataID dataID, const motion::core::job::IJobSection * const section, motion::core::job::SectionMatchMode matchMode, const motion::core::IContainer * &container) override
    {
      return registerRead(dataID, section, matchMode, "Dummy", container);
    }

    motion::core::IAmCreatable *createNew() const override { return new MockJobDataHandler(); }
    motion::core::IAmCreatable::IDType getID() const override { return "MockJobDataHandler"; }

    motion::core::job::JobResult registerPublishMutable(motion::core::DataID dataID, const motion::core::job::IJobSection* const section, const char* writerName, motion::core::IContainer& container) override
    {
      return registerPublish(dataID, section, writerName, &container);
    }

    motion::core::job::JobResult registerReadMutable(motion::core::DataID dataID, const motion::core::job::IJobSection* const section, motion::core::job::SectionMatchMode matchMode, const char* readerName, motion::core::IContainer*& container) override
    {
      const motion::core::IContainer* tmp;
      auto res = registerRead(dataID, section, matchMode, readerName, tmp);
      if (res == motion::core::job::JobResult::STS_OK)
      {
        container = const_cast<motion::core::IContainer*>(tmp);  // nasty hack...
        return motion::core::job::JobResult::STS_OK;
      }
      return res;
    }

    void clear() override {}

  private:
    std::map< motion::core::DataID, std::map< motion::core::job::SectionID, const motion::core::IContainer *>> m_publishedData;    // data of all published containers (sorted by sections and data ID)
  };
}
