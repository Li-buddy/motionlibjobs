#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_section.h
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
//! File description belongs here:
//! This file is part of the motion library and defines the sections of the motion system.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <vector>
#include <string>
#include "motion/jobs/defines/job_defs.h"


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      
      class SectionManager;
      
      // ---------------------------------------------------------------------------
      // Declaration of constants
      // ---------------------------------------------------------------------------

      //! This struct represents a section as a sequence order for jobs.
      //! Sections will be managed in the section manager.
      class IJobSection
      {
        friend class SectionManager;      //!< Section manager requires write access to m_id;

      public:
        //! C'tor, that writes the name of a section and gets the corresponding identification number from the section manager. 
        //!
        //! @param[in] name  Name of the section.
        explicit IJobSection( const char* name ) : m_id(NO_SECTION_FINISHED), m_name( name ) {}

        //! @brief Destructor
        virtual ~IJobSection() noexcept = default;

        //! @brief read the own ID
        //! @return the own ID
        SectionID getID() const { return m_id; }

        //! @brief read the name of this section
        //! @return the name of this section
        const char* getName() const { return m_name; }

      private:
        //! Identification number of the section.
        SectionID m_id;

        //! Name of the section.
        const char* m_name;
      };

    }
  }
}
