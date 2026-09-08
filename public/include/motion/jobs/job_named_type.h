#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_named_type.h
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
//! This file is part of the motion library and defines the NamedType template for job data.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/types/named_type.h"
#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/defines/job_statusdefs.h"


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
      //! @class JobNamedType
      //! @brief the named type template
      template <typename BASETYPE, typename SEMANTIC>
      class JobNamedType : public NamedType<BASETYPE, SEMANTIC>
      {
      public:
        using NamedType = motion::core::NamedType<BASETYPE, SEMANTIC>; ///< Alias for the base class type

        //! @brief Constructor
        JobNamedType() = default;
        //! @brief Constructor with initial value
        //! @param[in]  value   initial value of the container
        explicit JobNamedType(BASETYPE const& value) : NamedType(value) {}
        //! @brief Constructor with initial value
        //! @param[in]  value   initial value of the container
        explicit JobNamedType(BASETYPE&& value) : NamedType(value) {}

        //! @brief Destructor
        virtual ~JobNamedType() noexcept = default;

        //! @brief Safely casts an IContainer to a NamedType object if IDs match.
        //! @param[in]  container   input container in generic type
        //! @return   Const reference to the value.
        static const JobNamedType* safeCast( const IContainer* container )
        {
          static_assert(sizeof(JobNamedType) == sizeof(NamedType)); // job named type may not add extra data members
          return static_cast<const JobNamedType*>(NamedType::safeCast(container));
        }
        //! @brief Safely casts an IContainer to a NamedType object if IDs match.
        //! @param[in]  container   input container in generic type
        //! @return   Mutable reference to the value.
        static JobNamedType* safeCast( IContainer* container )
        {
          static_assert(sizeof(JobNamedType) == sizeof(NamedType)); // job named type may not add extra data members
          return static_cast<JobNamedType*>(NamedType::safeCast(container));
        }

        //! @brief Method to register publish data with strong type safety in a read-only container
        //!
        //! @param[in]     jdh            Pointer to the JobDataHandler, that manages the access
        //! @param[in]     section        Section, in which the data is written. (Data is valid at the end of the section)
        //! @param[in]     writerName     Name of the writer function
        //! @param[in]     container      Pointer to the container (provided by the writer).
        //! @return        Result         Indicates success or error (check with STATUS_SUCCEEDED() or statusFailed()). 
        static JobResult registerPublish(IJobDataHandler* jdh, const IJobSection* section, const char* writerName, JobNamedType* container)
        {
          static_assert(sizeof(JobNamedType) == sizeof(NamedType)); // job named type may not add extra data members
          return jdh->registerPublish(NamedType::getMyID(), section, writerName, container);
        };

        //! @brief Method to register read data with strong type safety in a read-only container
        //!
        //! @param[in]     jdh            Pointer to the JobDataHandler, that manages the access
        //! @param[in]     section        Section, in which the data is read. (Data should be valid at the start of the section)
        //! @param[in]     matchMode      MATCH_SECTION_BEFORE or MATCH_SECTION_EXACT
        //! @param[in]     readerName     Name of the reader function
        //! @param[out]    dest           Pointer to the container (provided by the writer)
        //! @return        Result         Indicates success or error (check with STATUS_SUCCEEDED() or statusFailed()). 
        static JobResult registerRead(IJobDataHandler *jdh, const IJobSection *section, SectionMatchMode matchMode, const char *readerName, const JobNamedType* &dest)
        {
          static_assert(sizeof(JobNamedType) == sizeof(NamedType)); // job named type may not add extra data members
          const IContainer *cont{};
          JobResult result = jdh->registerRead(NamedType::getMyID(), section, matchMode, readerName, cont);
          if (jobStatusFailed(result))
          {
            return result;
          }
          dest = static_cast<const JobNamedType*>(cont);

          return JobResult::STS_OK;
        };

        //! @brief Method to try to read data with strong type safety in a read-only container
        //! Could be extended in the future (e.g. return a default value, when never written).
        //!
        //! @param[in]     jdh            Pointer to the JobDataHandler, that manages the access
        //! @param[in]     section        Section, in which the data is read. (Data should be valid at the start of the section)
        //! @param[in]     matchMode      MATCH_SECTION_BEFORE or MATCH_SECTION_EXACT
        //! @param[out]    dest           Pointer to the container (provided by the writer)
        //! @return        Result         Indicates success or error (check with STATUS_SUCCEEDED() or statusFailed()). 
        static JobResult readWhenAvailable(IJobDataHandler *jdh, const IJobSection *section, SectionMatchMode matchMode, const JobNamedType*& dest)
        {
          static_assert(sizeof(JobNamedType) == sizeof(NamedType)); // job named type may not add extra data members
          const IContainer* cont {};
          JobResult result = jdh->readWhenAvailable(NamedType::getMyID(), section, matchMode, cont);
          if (jobStatusFailed(result))
          {
            return result;
          }
          dest = static_cast<const JobNamedType*>(cont);

          return JobResult::STS_OK;
        };


        //! @brief Method to register publish data with strong type safety in a mutable container
        //!
        //! @param[in]     jdh            Pointer to the JobDataHandler, that manages the access
        //! @param[in]     section        Section, in which the data is written. (Data is valid at the end of the section)
        //! @param[in]     writerName     Name of the writer function
        //! @param[in]     container      Pointer to the container (provided by the writer).
        //! @return        Result         Indicates success or error (check with STATUS_SUCCEEDED() or statusFailed()). 
        static JobResult registerPublishMutable(IJobDataHandler* jdh, const IJobSection* section, const char* writerName, JobNamedType& container)
        {
          static_assert(sizeof(JobNamedType) == sizeof(NamedType)); // job named type may not add extra data members
          return jdh->registerPublishMutable(NamedType::getMyID(), section, writerName, container);
        };

        //! @brief Method to register read data with strong type safety in a mutable container
        //!
        //! @param[in]     jdh            Pointer to the JobDataHandler, that manages the access
        //! @param[in]     section        Section, in which the data is read. (Data should be valid at the start of the section)
        //! @param[in]     matchMode      MATCH_SECTION_BEFORE or MATCH_SECTION_EXACT
        //! @param[in]     readerName     Name of the reader function
        //! @param[out]    dest           Pointer to the container (provided by the writer)
        //! @return        Result         Indicates success or error (check with STATUS_SUCCEEDED() or statusFailed()). 
        static JobResult registerReadMutable(IJobDataHandler* jdh, const IJobSection* section, SectionMatchMode matchMode, const char* readerName, JobNamedType*& dest)
        {
          static_assert(sizeof(JobNamedType) == sizeof(NamedType)); // job named type may not add extra data members
          IContainer* cont {};
          JobResult result = jdh->registerReadMutable(NamedType::getMyID(), section, matchMode, readerName, cont);
          if (jobStatusFailed(result))
          {
            return result;
          }
          dest = static_cast<JobNamedType*>(cont);

          return JobResult::STS_OK;
        };
      };

      /// @brief Helper to define a JobNamedType given a INamedType type.
      /// @tparam NAMED_TYPE  Must be a INamedType type.
      ///
      /// It uses the NAMED_TYPE::BaseType and NAMED_TYPE::SemanticType for specializing (instantiating) class template JobNamedType.
      template<typename NAMED_TYPE>
      using JobNamedTypeFromNamedType = JobNamedType<typename NAMED_TYPE::BaseType, typename NAMED_TYPE::SemanticType>;

    }
  }
}
