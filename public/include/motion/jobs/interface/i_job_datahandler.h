#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_job_datahandler.h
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
//! This is the header file of the interface for the job datahandler.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/interface/i_job_section.h"
#include "motion/base/types/i_container.h"
#include "motion/base/interface/i_am_creatable.h"


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {
      template <typename BASETYPE, typename SEMANTIC>
      class JobNamedType;
    }

    class IContainer;
  }
}

namespace motion::sdk::v1
{
  // MExA SDK class SDKJobDataHandlerImpl must be able to access private methods of the IJobDataHander
  class SDKJobDataHandlerImpl;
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


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class IJobDataHandler
      //! The interface for the job datahandler
      class IJobDataHandler : public IAmCreatable
      {
      public:
        //! @brief Destructor
        virtual ~IJobDataHandler() noexcept = default;

      private:

        template <typename BASETYPE, typename SEMANTIC>
        friend class JobNamedType;  ///< JobNamedType uses the private interface of IJobDataHandler

        friend class motion::sdk::v1::SDKJobDataHandlerImpl; ///< MExA SDK SDKJobDataHandlerImpl uses the private interface of IJobDataHandler

        //! @brief only the named type template should have access, DO NOT USE!
        virtual JobResult registerPublish(DataID dataID, const IJobSection* const section, const char* writerName, const IContainer* container) = 0;
        //! @brief only the named type template should have access, DO NOT USE!
        virtual JobResult registerRead(DataID dataID, const IJobSection* const section, SectionMatchMode matchMode, const char* readerName, const IContainer*& container) = 0;
        //! @brief only the named type template should have access, DO NOT USE!
        virtual JobResult readWhenAvailable(DataID dataID, const IJobSection* const section, SectionMatchMode matchMode, const IContainer*& container) = 0;

        //! @brief only the named type template should have access, DO NOT USE!
        virtual JobResult registerPublishMutable(DataID dataID, const IJobSection* const section, const char* writerName, IContainer& container) = 0;
        //! @brief only the named type template should have access, DO NOT USE!
        virtual JobResult registerReadMutable(DataID dataID, const IJobSection* const section, SectionMatchMode matchMode, const char* readerName, IContainer*& container) = 0;

      public:
        //! @brief Clear all registered data
        virtual void clear() = 0;
      };
    }
  }
}
