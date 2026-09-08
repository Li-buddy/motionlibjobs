#pragma once
/// @file
///
/// @brief This file is part of MExA SDK and defines SDK interfaces to access MotionCore Job Data Handler functionality.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include "motion/base/types/i_container_celix.h"
#include "motion/jobs/defines/job_defs_sdk_full.h"
#include "motion/jobs/defines/job_statusdefs_sdk_basic.h"


namespace motion::core::job
{
  class IJobDataHandler;
  class IJobSection;
}


namespace motion::sdk
{
namespace v1
{
  /// @brief MExA SDK interface for accessing MotionCore Job Data Handler functionality.
  class ICoreJobDataHandlerIf
  {
  public:
    /// @brief Destructor
    virtual ~ICoreJobDataHandlerIf() noexcept = default;

    /// @brief Register to publish a data container at a given job section in the Job Data Handler.
    /// 
    /// @param[in]  jdh         Defines the job data handler in Motion to which this register method applies.
    /// @param[in]  dataID      A unique value to identify the registered container.
    ///                         You could specify container.getID() as the argument for dataID.
    /// @param[in]  section     The section at which the container will be published.
    /// @param[in]  writerName  A text that is internally used by logging functionality, to identify the publisher.  
    /// @param[in]  container   The container that will be published at the given sectionID.
    /// @return                 A JobResult status code.
    virtual motion::core::job::JobResult registerPublish(motion::core::job::IJobDataHandler& jdh,
                                                         motion::core::DataID dataID,
                                                         const motion::core::job::IJobSection& section,
                                                         const char* writerName,
                                                         const motion::core::IContainer& container) const = 0;

    /// @brief Register to read a data container at a given job section in the Job Data Handler.
    /// 
    /// @param[in]  jdh         Defines the job data handler in MotionCore to which this register method applies.
    /// @param[in]  dataID      Defines the previously registered container to read.
    /// @param[in]  section     The section at which the container will be published.
    /// @param[in]  matchMode   Specifies whether the container should be read from the same section as it
    ///                         was published (MATCH_SECTION_EXACT), or in any previous section (MATCH_SECTION_BEFORE).
    /// @param[in]  readerName  A text that is internally used by logging functionality, to identify the reader.  
    /// @param[out] container   A pointer to the container as it was published.
    /// 
    /// @return                 A JobResult status code.
    virtual motion::core::job::JobResult registerRead(motion::core::job::IJobDataHandler& jdh,
                                                      motion::core::DataID dataID,
                                                      const motion::core::job::IJobSection& section,
                                                      motion::core::job::SectionMatchMode matchMode,
                                                      const char* readerName,
                                                      const motion::core::IContainer*& container) const = 0;

    /// @brief Try to read a data container 
    /// 
    /// @param[in]  jdh         Defines the job data handler in MotionCore to which this register function applies.
    /// @param[in]  dataID      Defines the previously registered container to read.
    /// @param[in]  section     The section at which the container will be published.
    /// @param[in]  matchMode   Specifies whether the container should be read from the same section as it
    ///                         was published (MATCH_SECTION_EXACT), or in any previous section (MATCH_SECTION_BEFORE).
    /// @param[out] container   A pointer to the container as it was published.
    /// 
    /// @return                 A JobResult status code.
    virtual motion::core::job::JobResult readWhenAvailable(motion::core::job::IJobDataHandler& jdh,
                                                           motion::core::DataID dataID,
                                                           const motion::core::job::IJobSection& section,
                                                           motion::core::job::SectionMatchMode matchMode,
                                                           const motion::core::IContainer*& container) const = 0;

    /// @brief Register to publish a mutable data container at a given job section in the Job Data Handler. 
    /// 
    /// @param[in]  jdh         Defines the job data handler in MotionCore to which this register method applies.
    /// @param[in]  dataID      A unique value to identify the registered container.
    ///                         You could specify container.getID() as the argument for dataID. 
    /// @param[in]  section     The section at which the container will be published.
    /// @param[in]  writerName  A text that is internally used by logging functionality, to identify the publisher.  
    /// @param[in]  container   The container that will be published at the given sectionID.
    /// @return                 A JobResult status code.
    virtual motion::core::job::JobResult registerPublishMutable(motion::core::job::IJobDataHandler& jdh,
                                                                motion::core::DataID dataID,
                                                                const motion::core::job::IJobSection& section,
                                                                const char* writerName,
                                                                motion::core::IContainer& container) const = 0;

    /// @brief Register to read a mutable data container at a given job section in the Job Data Handler.
    /// 
    /// @param[in]  jdh         Defines the job data handler in MotionCore to which this register method applies.
    /// @param[in]  dataID      Defines the previously registered container to read.
    /// @param[in]  section     The section at which the container will be published.
    /// @param[in]  matchMode   Specifies whether the container should be read from the same section as it
    ///                         was published (MATCH_SECTION_EXACT), or in any previous section (MATCH_SECTION_BEFORE).
    /// @param[in]  readerName  A text that is internally used by logging functionality, to identify the reader.
    /// @param[out] container   A pointer to the published container. The container can be modified.
    /// 
    /// @return                 A JobResult status code.
    virtual motion::core::job::JobResult registerReadMutable(motion::core::job::IJobDataHandler& jdh,
                                                             motion::core::DataID dataID,
                                                             const motion::core::job::IJobSection& section,
                                                             motion::core::job::SectionMatchMode matchMode,
                                                             const char* readerName,
                                                             motion::core::IContainer*& container) const = 0;
  };
}

/// @copydoc motion::sdk::v1::ICoreJobDataHandlerIf
/// This type alias can be used to use the current (latest) defined version of ICoreJobDataHandlerIf.
using ICoreJobDataHandlerIf = v1::ICoreJobDataHandlerIf;

}
