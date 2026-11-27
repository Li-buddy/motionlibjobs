#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_section_mgr.h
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
//! This file is part of the motion library and defines a section manager
//! that is used as a singleton to provide unique IDs when Sections get registered 
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_section_mgr.h"

#ifdef __linux__
  #define MOTION_LIB_JOBS_API
#else
  #ifdef motion_lib_jobs_EXPORTS
    #define MOTION_LIB_JOBS_API __declspec(dllexport)
  #else
    #define MOTION_LIB_JOBS_API __declspec(dllimport)
  #endif
#endif

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

class TestJobSectionMgr;

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      //! Create the SectionManager (that is used as a Singleton
      //! when Sections get a registered ID)
      class SectionManager : public ISectionManager
      {
        friend class ::TestJobSectionMgr;

      public:
        //! @brief Destructor
        virtual ~SectionManager() noexcept = default;

        //! @brief get an instance of the SectionManager (singleton pattern)
        //! @return   an instance of the SectionManager
        static SectionManager *getMgr();

        JobResult getSeqNr(SectionID secID, std::uint32_t &secSeq) const final;
        JobResult getSectId(std::uint32_t secSeq, SectionID& secId) const final;
        JobResult readSectionSequence( const char *sectNames ) final;
        JobResult readSectionSequence( const std::vector<std::string> &sectNames ) final;
        void registerSection(IJobSection *section) final;
        IJobSection* findSection(const char* sectionName) const final;
        IJobSection* findBySeq(SectionSeq seqNr) const final;
        std::string toString(bool sortBySequence = false) const final;
        std::vector<std::string> toStringVec( bool sortBySequence = false, bool validSeqNr = false ) const final;
        bool isSectionEarlier(SectionID check, SectionID ref) const final;

      protected:
        //! @brief get SectionManager singleton reference (only for test)
        MOTION_LIB_JOBS_API static SectionManager **getMgrPointer() { return &s_manager; };

      private: // data defines

        struct Data
        {
          std::string m_name {};
          std::uint32_t m_id {};
          std::uint32_t m_seqNr {};
        };

      private: // method
        //! @brief constructor
        //!
        //! This is part of the singleton pattern. Get an instance with getMgr().
        SectionManager() = default;

        //! @brief split a string by a given delimiter
        //!
        //! This is a helper function for reading the sequence of sections from a string/file.
        //! Empty tokens are removed.
        //! @param[in]   input      input string with a lot of tokens
        //! @param[in]   delimiter  String, that separates the tokens
        //! @param[out]  result     Result: a vector of all found tokens
        void splitString(const char *input, const char *delimiter, std::vector<std::string> &result);

        //! @brief This method returns the whole map as a vector of the internal "Data" structure.
        //! @param[in]     sortBySequence      set to true ==> the list is sorted by sequence, else the list is sorted by section name
        //! @param[in]     validSeqNr          set to true ==> the list only returns sections with a defined (registered) sequence number, else all sections
        //! @return                    the whole map as a string.
        std::vector<Data> toDataVec( bool sortBySequence, bool validSeqNr = false ) const;

      private:  //data

        //! @brief this value means 'not defined'
        const std::uint32_t NOT_DEFINED = static_cast<std::uint32_t>(-1);

        //! @brief This is part of the singleton pattern. Holds the single instance.
        static SectionManager *s_manager;

        //! @brief the sequence numbers of the sections (section ID is index in the array)
        std::vector<std::uint32_t> m_seqNr;

        //! @brief list of all registered sections accessible by sectionID
        std::map<SectionID, IJobSection*> m_sectionList;
      };
    }
  }
}

#undef MOTION_LIB_JOBS_API
