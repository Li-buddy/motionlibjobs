// ---------------------------------------------------------------------------
//
//! @file       job_datahandler.cpp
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
//! This is the source file of the job data handler.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <algorithm> // For std::sort, std::lower_bound

#include "motion/jobs/job_named_type.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "job_section_mgr.h"
#include "job_datahandler.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;
using namespace motion::core;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------
#define SET_WHEN_THERE(PARAM, VALUE) \
   if (PARAM) \
   { \
     *PARAM = VALUE; \
   }

// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------



// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobDataHandler::JobDataHandler()
{
  m_containers.reserve(20);   // reserve memory for 20 dataIDs (in a single command)
}


JobResult JobDataHandler::registerPublish(DataID dataID, const IJobSection* section, const char* writerName, const IContainer* container)
{
  return registerPublishInternal(dataID, section, writerName, container);
}

// cppcheck-suppress constParameterReference // False positive: container is defined non-const in the base class
JobResult JobDataHandler::registerPublishMutable(DataID dataID, const IJobSection* section, const char* writerName, IContainer& container)
{
  return registerPublishInternal(dataID, section, writerName, &container);
}

JobResult JobDataHandler::registerPublishInternal(DataID dataID, const IJobSection* const section, const char* writerName, const ContainerVariant& container)
{
  if (!section)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  MapKey newKey(section->getID());

  // check, if there is a container for this data in this section
  auto dataEntryIt = std::find(m_containers.begin(), m_containers.end(), DataEntry {dataID, {}});
  if (dataEntryIt != m_containers.end())
  {
    // the dataID is known --> check if we have someone in the section
    auto containerEntryIt = std::find(dataEntryIt->m_sectionsAndContainers.begin(), dataEntryIt->m_sectionsAndContainers.end(), DataSectionEntry {newKey, {}});
    if (containerEntryIt != dataEntryIt->m_sectionsAndContainers.end())
    {
      // we have already someone the writes this dataID in the section --> error! only one writer allowed
      return JobResult::ERR_DATA_DOUBLE_WRITE;
    }

    // this dataID is written in a new section --> add this to the vector of sections and containers
    dataEntryIt->m_sectionsAndContainers.push_back(DataSectionEntry {newKey, JobDataEntry(writerName, container)});
    m_containersSorted = false;
    return JobResult::STS_OK;
  }

  // there is no one in the section, that writes this dataID --> create new container
  m_containers.push_back(DataEntry {dataID, {DataSectionEntry {newKey, JobDataEntry(writerName, container)}}});
  m_containersSorted = false;

  return JobResult::STS_OK;
}

JobResult JobDataHandler::registerRead(DataID dataID, const IJobSection * section, SectionMatchMode matchMode, const char *readerName, const IContainer*& container)
{
  ContainerVariant cont;
  auto res = readInternal(dataID, section, matchMode, readerName, cont);
  if (jobStatusFailed(res))
  {
    return res;
  }

  container = getConstContainer(cont);
  return JobResult::STS_OK;
}

JobResult JobDataHandler::registerReadMutable(DataID dataID, const IJobSection* section, SectionMatchMode matchMode, const char* readerName, IContainer*& container)
{
  ContainerVariant cont;
  auto res = readInternal(dataID, section, matchMode, readerName, cont);
  if (jobStatusFailed(res))
  {
    return res;
  }

  if (std::holds_alternative<const IContainer*>(cont))
  {
    // a const container was requested, but there is only a mutable container available
    return JobResult::ERR_READ_ONLY_JOBDATA;
  }

  container = std::get<IContainer*>(cont);
  return JobResult::STS_OK;
}

JobResult JobDataHandler::readWhenAvailable( DataID dataID, const IJobSection * const section, SectionMatchMode matchMode, const IContainer*& container)
{
  return registerRead(dataID, section, matchMode, nullptr, container);
}

const IContainer* JobDataHandler::getConstContainer(const ContainerVariant& containerVariant)
{
  if (std::holds_alternative<const IContainer*>(containerVariant))
  {
    return std::get<const IContainer*>(containerVariant);
  }

  if (std::holds_alternative<IContainer*>(containerVariant))
  {
    return std::get<IContainer*>(containerVariant);
  }

  return nullptr;
}

JobResult JobDataHandler::getContainerForRead(const JobDataEntry& jobData, [[maybe_unused]] SectionID readSectionID, [[maybe_unused]] SectionID readerSectionID, [[maybe_unused]] const char* name, ContainerVariant& containerVariant)
{ 
#if defined(_DEBUG) || !defined(NDEBUG)
  // store additional debug information only in DEBUG build
  if (name)
  {
    m_readers.push_back(JobDataReaderEntry(readSectionID, readerSectionID, name, getConstContainer(jobData.m_container)));
  }
#endif

  containerVariant = jobData.m_container;
  return JobResult::STS_OK;
}

JobResult JobDataHandler::readInternal( DataID dataID, const IJobSection * section, SectionMatchMode matchMode, const char *readerName, ContainerVariant& containerVariant)
{
  if (!section)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  if (!m_containersSorted)
  {
    // sort container vector once before we do the first read (that later finds are faster because we can use lowerbounds)
    std::sort(m_containers.begin(), m_containers.end());
    for (auto& dataEntry : m_containers)
    {
      std::sort(dataEntry.m_sectionsAndContainers.begin(), dataEntry.m_sectionsAndContainers.end());
    }
    m_containersSorted = true;
  }

  // we have a dataID request for a defined section, let's find the dataID
  auto dataEntryIt = std::lower_bound(m_containers.begin(), m_containers.end(), DataEntry {dataID, {}});
  if ((dataEntryIt == m_containers.end()) || (dataEntryIt->m_dataID != dataID))
  {
    // the dataID is never written --> error
    return JobResult::ERR_DATA_NEVER_WRITTEN;
  }

  MapKey newKey( section->getID( ) );
  const auto& sectionsAndContainers = dataEntryIt->m_sectionsAndContainers;
  auto containerEntryIt = std::lower_bound(sectionsAndContainers.begin(), sectionsAndContainers.end(), DataSectionEntry {newKey, {}});

  // usecase MATCH_SECTION_EXACT:
  if ( ( matchMode == SectionMatchMode::MATCH_SECTION_EXACT ) )
  {
    if ((containerEntryIt != sectionsAndContainers.end()) && (containerEntryIt->m_mapKey == newKey))
    {
      return getContainerForRead(containerEntryIt->m_data, containerEntryIt->m_mapKey.m_sectionID, section->getID(), readerName, containerVariant);
    }
    return JobResult::ERR_DATA_NOT_EXIST;
  }

  // usecase MATCH_SECTION_BEFORE:
  if (containerEntryIt == sectionsAndContainers.begin())
  {
    // there is no entry smaller than mine --> error
    return JobResult::ERR_DATA_READ_TOO_EARLY;
  }

  // get the entry before mine
  --containerEntryIt;
  return getContainerForRead(containerEntryIt->m_data, containerEntryIt->m_mapKey.m_sectionID, section->getID(), readerName, containerVariant);
}

const std::vector<JobDataHandler::DataEntry> & JobDataHandler::getMap()
{
  if (!m_containersSorted)
  {
    // sort container vector once before we do the first read (that later finds are faster because we can use lowerbounds)
    std::sort(m_containers.begin(), m_containers.end());
    m_containersSorted = true;
  }
  return m_containers;
}

const std::vector< JobDataHandler::JobDataReaderEntry > &JobDataHandler::getReaders()
{
  return m_readers;
}

JobDataHandler::MapKey::MapKey(SectionID sectID) : m_sectionID(sectID)
{
  if (jobStatusFailed(SectionManager::getMgr()->getSeqNr(sectID, m_sequenceNr)))
  {
    m_sequenceNr = static_cast<std::uint32_t>(-1);
  }
}

IAmCreatable *JobDataHandler::createNew() const
{
  return new JobDataHandler();
}

IAmCreatable::IDType JobDataHandler::getID() const
{
  return "motion::core::JobDataHandler";
}

void JobDataHandler::clear()
{
  m_containers.clear();
  m_readers.clear();
}
