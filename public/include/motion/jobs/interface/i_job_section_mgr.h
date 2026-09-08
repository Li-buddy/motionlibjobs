#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_section_mgr.h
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
//! This file is part of the motion library and defines the interface for the
//! SectionManager.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <vector>
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/interface/i_job_section.h"
#include "motion/jobs/id_manager.h"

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

      //! @class ISectionManager
      //! This is the interface for the SectionManager.
      class ISectionManager : public IDManager<SectionID>
      {
      public:
        //! @brief Destructor
        virtual ~ISectionManager() noexcept = default;

        //! @brief get the sequence number of a section (indicated by it's ID)
        //! @param[in]  secID   the ID of the section
        //! @param[out] secSeq  the sequence number of the section with ID secID
        //! @return     Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
        virtual JobResult getSeqNr(SectionID secID, std::uint32_t &secSeq) const = 0;

        /// @brief get the section id of a section (indicated by it's sequence number)
        /// @param[in]  secSeq  the sequence number of the section with ID secID
        /// @param[out] secId   the ID of the section
        /// @return     Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
        virtual JobResult getSectId(std::uint32_t secSeq, SectionID &secId) const = 0;

        //! @brief read the section sequence from a string
        //! @param[in]  sectNames   the sequence of sections (delimiter is '\n'), when you pass nullptr the section sequence is deleted
        //! @return     Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
        virtual JobResult readSectionSequence(const char *sectNames ) = 0;

        //! @brief read the section sequence from a string
        //! @param[in]  sectNames   the sequence of sections (delimiter is '\n'), when you pass nullptr the section sequence is deleted
        //! @return     Indicates success or error(check with STATUS_SUCCEEDED() or statusFailed()).
        virtual JobResult readSectionSequence( const std::vector<std::string> &sectNames ) = 0;

        //! @brief register a section from an additional bundle
        //! @param[in]  section   the section to be registered
        virtual void registerSection( IJobSection *section ) = 0;

        //! @brief find a registered section by name
        //! @param[in]  sectionName   name of a registered section
        //! @return     registered section or nullptr if section wasn't registered
        virtual IJobSection* findSection(const char* sectionName) const = 0;

        //! @brief find a registered section by it sequence number
        //! @param[in]  seqNr     sequence number of a registered section
        //! @return     registered section or nullptr if section wasn't registered
        virtual IJobSection* findBySeq(SectionSeq seqNr) const = 0;

        //! @brief This method returns the whole map as a string.
        //! @param[in]     sortBySequence      set to true ==> the list is sorted by sequence, else the list is sorted by section name
        //! @return                    the whole map as a string.
        using IDManager::toString;
        virtual std::string toString(bool sortBySequence = false) const = 0;

        //! @brief This method returns the whole map as a string vector.
        //! @param[in]     sortBySequence      set to true ==> the list is sorted by sequence, else the list is sorted by section name
        //! @param[in]     validSeqNr          set to true ==> the list only returns sections with a defined (registered) sequence number, else all sections
        //! @return                    the whole map (filtered/sorted) as a string vector.
        virtual std::vector<std::string> toStringVec( bool sortBySequence = false, bool validSeqNr = false ) const = 0;


        //! @brief Checks, if the given section scheduled before the reference section.
        //! @param[in]     check      ID of the section to be checked
        //! @param[in]     ref        ID of the reference section
        //! @return   true, when the checked section is scheduled earlier than the reference section
        virtual bool isSectionEarlier(SectionID check, SectionID ref) const = 0;
      };

      //! @brief get SectionManager singleton reference (only for test)
      extern "C" MOTION_LIB_JOBS_API ISectionManager *getSectionMgr();
    }
  }
}

#undef MOTION_LIB_JOBS_API
