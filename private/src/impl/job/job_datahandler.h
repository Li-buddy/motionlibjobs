#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_datahandler.h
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
//! This is the header file of the joblist datahandler.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/3llIU">https://inside-docupedia.bosch.com/confluence/x/3llIU</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <map>
#include <vector>
#include <variant>
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_job_datahandler.h"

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


      // ---------------------------------------------------------------------------
      // Forward references
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class JobDataHandler
      //! The class of the job data handler
      class JobDataHandler : public IJobDataHandler
      {
      public:
        //! @brief Container as key for the map including the section ID and the section sequence number
        struct MapKey
        {
          //! @brief Constructor
          //!
          //! Determines the sequence number from the SectionManager automatic
          //! @param[in]  sectID  Section ID for this entry
          explicit MapKey(SectionID sectID);

          SectionID m_sectionID;    //!< section ID of this map entry
          std::uint32_t m_sequenceNr;      //!< sequence number of this map entry

          /// @brief overridden operator <, that the map will be sorted by the section sequence
          /// @param[in]  other  the struct to compare with
          /// @return     true, if the sequence number of me is smaller than of the other
          bool operator<(const MapKey &other) const
          {
            return m_sequenceNr < other.m_sequenceNr;
          }

          /// @brief overridden equal operator, that we can check for the key
          /// @param[in]  other  the struct to compare with
          /// @return     true, if both keys are equal
          bool operator==(const MapKey& other) const
          {
            return m_sequenceNr == other.m_sequenceNr;
          }
        };

        using ContainerVariant = std::variant<const IContainer*, IContainer*>;  //!< variant for read-only and mutable container pointer

        //! @brief single entry for job data
        struct JobDataEntry
        {
          const char* m_name {};               //!< name of the job (for better debugging)
          ContainerVariant m_container {};     //!< the container pointer (either read-only or mutable)
        };

        //! @brief type of the inner map mapping the containers of one data id to the sections
        struct DataSectionEntry
        {
          MapKey m_mapKey;
          JobDataEntry m_data;

          /// @brief For sorting and searching, overload the less-than operator
          /// @param[in]  other  the struct to compare with
          /// @return     true, if the mapkey of me is smaller than of the other
          bool operator<(const DataSectionEntry& other) const
          {
            return m_mapKey < other.m_mapKey;
          }

          /// @brief For searching, overload the equal operator
          /// @param[in]  other  the struct to compare with
          /// @return     true, if the mapkey of me is equal to the other
          bool operator==(const DataSectionEntry& other) const
          {
            return m_mapKey == other.m_mapKey;
          }
        };

        /// @brief Container for a single DataEntry (contains data for all writers of the related DataID)
        struct DataEntry
        {
          DataID m_dataID;                              ///< the data ID of this entry
          std::vector<DataSectionEntry> m_sectionsAndContainers;     ///< the sections and containers

          /// @brief For sorting and searching, overload the less-than operator
          /// @param[in]  other  the struct to compare with
          /// @return     true, if the dataID of me is smaller than of the other
          bool operator<(const DataEntry& other) const
          {
            return m_dataID < other.m_dataID;
          }

          /// @brief For searching in unsorted vector, overload the equal operator
          /// @param[in]  other  the struct to compare with
          /// @return     true, if the dataID of me is equal to the other
          bool operator==(const DataEntry& other) const
          {
            return m_dataID == other.m_dataID;
          }
        };

        //! @brief single entry for job data reader
        struct JobDataReaderEntry
        {
          //! @brief constructor
          //! @param[in]  readSectionID     Section ID where to read from
          //! @param[in]  readerSectionID   Section ID where the reader is
          //! @param[in]  name              name of the job
          //! @param[in]  container         the data to be read
          //! @param[in]  isMutable         is this a mutable container?
          JobDataReaderEntry(SectionID readSectionID, SectionID readerSectionID, const char* name, const IContainer* container, bool isMutable = false):
            m_readSectionID(readSectionID), m_readerSectionID(readerSectionID), m_name(name), m_container(container), m_mutable {isMutable} {}
          SectionID m_readSectionID;      //!< the SectionID where to read from
          SectionID m_readerSectionID;    //!< the SectionID where to read from
          const char *m_name;             //!< name of the job (for better debugging)
          const IContainer* m_container;  //!< the container pointer
          bool m_mutable;                 //!< is this a mutable container?
        };


      public:
        //! @brief Constructor
        JobDataHandler();
        //! @brief Destructor
        virtual ~JobDataHandler() noexcept = default;

        //! delete unwanted copy constructor and assignment
        JobDataHandler(const JobDataHandler&) = delete;
        JobDataHandler & operator=(const JobDataHandler&) = delete;

        //! @brief only the named type template should have access, DO NOT USE!
        //! @param[in]  dataID      data ID of the NamedType
        //! @param[in]  section     section in which the data will be available
        //! @param[in]  writerName  name of the writer function (for debugging and diagnosis)
        //! @param[in]  container   pointer to the provided data container (read-only)
        //! @return success or error code
        JobResult registerPublish(DataID dataID, const IJobSection* const section, const char* writerName, const IContainer* container) final;
        //! @brief only the named type template should have access, DO NOT USE!
        //! @param[in]  dataID      data ID of the NamedType
        //! @param[in]  section     section in which the data will be available
        //! @param[in]  writerName  name of the writer function (for debugging and diagnosis)
        //! @param[in]  container   pointer to the provided data container (with write access)
        //! @return success or error code
        JobResult registerPublishMutable(DataID dataID, const IJobSection* const section, const char* writerName, IContainer& container) final;

        //! @brief only the named type template should have access, DO NOT USE!
        //! @param[in]  dataID      data ID of the NamedType
        //! @param[in]  section     section to be read
        //! @param[in]  matchMode   what means section? MATCH_SECTION_BEFORE or MATCH_SECTION_EXACT
        //! @param[in]  readerName  name of the reader function (for debugging and diagnosis)
        //! @param[out] container   returns a pointer to the data container of the requested section here (when successful)
        //! @return success or error code
        JobResult registerRead(DataID dataID, const IJobSection* const section, SectionMatchMode matchMode, const char* readerName, const IContainer*& container) final;
        //! @brief only the named type template should have access, DO NOT USE!
        //! @param[in]  dataID      data ID of the NamedType
        //! @param[in]  section     section to be read
        //! @param[in]  matchMode   what means section? MATCH_SECTION_BEFORE or MATCH_SECTION_EXACT
        //! @param[in]  readerName  name of the reader function (for debugging and diagnosis)
        //! @param[out] container   returns a pointer to the data container of the requested section here (when successful)
        //! @return success or error code
        JobResult registerReadMutable(DataID dataID, const IJobSection* const section, SectionMatchMode matchMode, const char* readerName, IContainer*& container) final;

        //! @brief only the named type template should have access, DO NOT USE!
        //! @param[in]  dataID      data ID of the NamedType
        //! @param[in]  section     section to be read
        //! @param[in]  matchMode   what means section? MATCH_SECTION_BEFORE or MATCH_SECTION_EXACT
        //! @param[out] container   returns a pointer to the data container of the requested section here (when successful)
        //! @return success or error code
        JobResult readWhenAvailable(DataID dataID, const IJobSection* const section, SectionMatchMode matchMode, const IContainer*& container) final;

        //! @brief Access to the map --> only for test
        //! @return  the map of containers, dataIDs and sections
        const std::vector<DataEntry> &getMap();

        //! @brief Access to the readers --> only for test
        //! @return  the vector of readers
        const std::vector< JobDataReaderEntry > &getReaders();

        //! @brief Get a const container from a ContainerVariant (its either the const container or the mutable container)
        //! @param[in]  containerVariant   variant with either const or mutable container (or none)
        //! @return     pointer to the const container (or nullptr when none)
        static const IContainer* getConstContainer(const ContainerVariant& containerVariant);

        IAmCreatable *createNew() const final;

        IAmCreatable::IDType getID() const final;

        void clear() final;

      private:
        //! @brief  the vector of containers, dataIDs and sections (internally sorted by the DataID
        std::vector<DataEntry> m_containers;
        bool m_containersSorted {true};  //!< true, when the m_containers vector is sorted

        //! @brief  keep track of all readers for better debugging
        std::vector< JobDataReaderEntry > m_readers;

        //! @brief only the named type template should have access, DO NOT USE!
        //! @param[in]  dataID      data ID of the NamedType
        //! @param[in]  section     section in which the data will be available
        //! @param[in]  writerName  name of the writer function (for debugging and diagnosis)
        //! @param[in]  container   pointer to the provided data container (read-only or mutable)
        //! @return success or error code
        JobResult registerPublishInternal(DataID dataID, const IJobSection* const section, const char* writerName, const ContainerVariant& container);

        //! @brief internal helper method for reading data
        //! @param[in]  dataID       requested data ID
        //! @param[in]  section      requested section of the data
        //! @param[in]  matchMode    requested match mode (see @SectionMatchMode for details)
        //! @param[in]  readerName   name of the reader for debugging, could be nullptr when the reader should not be registered
        //! @param[out] containerVariant  requested container should be put here
        //! @return     success or error
        JobResult readInternal(DataID dataID, const IJobSection* const section, SectionMatchMode matchMode, const char* readerName, ContainerVariant& containerVariant);

        //! @brief Get a readable container
        //! @param[in]  jobData           Structure with all the data of the required JobData
        //! @param[in]  readSectionID     Section ID where to read from
        //! @param[in]  readerSectionID   Section ID where the reader is
        //! @param[in]  name              name of the job, that reads
        //! @param[out] containerVariant  requested container should be put here
        JobResult getContainerForRead(const JobDataEntry& jobData, SectionID readSectionID, SectionID readerSectionID, const char* name, ContainerVariant &containerVariant);
      };
    }
  }
}
