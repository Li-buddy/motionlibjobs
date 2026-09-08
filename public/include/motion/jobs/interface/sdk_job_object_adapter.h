#pragma once
/// @file
///
/// @brief The internal adapter class definition and inline implementation for user job objects.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include <cassert>
#include <memory>
#include <string>

#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/sdk_job_object_sdk_full.h"

namespace motion
{
namespace core
{
namespace job
{
/// @brief Adapter for user implemented job objects
class SDKJobObjectAdapter : public JobObjectBase
{
public:
  /// @brief Destructor
  virtual ~SDKJobObjectAdapter() noexcept = default;

  /// @brief Constructor
  /// @param[in] jobObjectName    name of the user job object.
  /// @param[in] createCallback   creation callback to create further instances of the user job object.
  /// @param[in] sdkImpl          unique pointer to user implementation
  SDKJobObjectAdapter(const std::string& jobObjectName, const motion::sdk::v1::IJobObject::CreateCB& createCallback,
                      std::unique_ptr<motion::sdk::v1::IJobObject> sdkImpl): 
                      m_jobObjectName(jobObjectName), m_sdkImplCreateCb(createCallback), m_sdkImpl(std::move(sdkImpl))
  {
    m_sdkImpl->setCoreJobObjectPtr(this);
  }

  motion::core::IAmCreatable* createNew() const override
  {
    auto newUserInstance = m_sdkImplCreateCb();
    if (!newUserInstance)
    {
      return nullptr;
    }
    return new SDKJobObjectAdapter(m_jobObjectName, m_sdkImplCreateCb, std::move(newUserInstance));
  }

  motion::core::IAmCreatable::IDType getID() const override
  {
    return m_jobObjectName.c_str();
  }

  JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType)
  {
    return m_sdkImpl->addJobsToJoblist(*jobList, jobListType);
  }

  JobResult registerOutputs(IJobDataHandler* handler) override
  {
    return m_sdkImpl->registerOutputs(*handler);
  }

  JobResult registerInputs(IJobDataHandler* handler) override
  {
    return m_sdkImpl->registerInputs(*handler);
  }

  JobResult setJobData(const IContainer* jobData) override
  {
    return m_sdkImpl->setJobData(jobData);
  }

  JobResult checkParameter(const IContainer* values, dia::IDia* diagnosis) const override
  {
    return m_sdkImpl->checkParameter(values, diagnosis);
  }

  std::string getJobString() const override
  {
    return m_sdkImpl->getJobString();
  }

  const IContainer* getJobData() const override
  {
    return m_sdkImpl->getJobData();
  }

  bool copyToInsertCmd() const override
  {
    return m_sdkImpl->copyToInsertCmd();
  }

  JobResult copyOutputs(IJobObject* destObj) const override
  {
    SDKJobObjectAdapter* adapterPtr = static_cast<SDKJobObjectAdapter*>(destObj);
    return m_sdkImpl->copyOutputs(adapterPtr->m_sdkImpl.get());
  }

  JobResult setCmdOptMetaInfo(const OptMetaInfo optMetaInfo) override
  {
    m_optMetaInfo = optMetaInfo;
    return JobResult::STS_OK;
  }

  OptMetaInfo getCmdOptMetaInfo() const override
  {
    return m_optMetaInfo;
  }

private:
  const std::string m_jobObjectName {}; ///< Name of the user job object.
  motion::sdk::v1::IJobObject::CreateCB m_sdkImplCreateCb {}; ///< callback to create user job object.
  std::unique_ptr<motion::sdk::v1::IJobObject> m_sdkImpl; ///< pointer to user implemented job object instance
  OptMetaInfo m_optMetaInfo {JobObjectBase::getCmdOptMetaInfo()}; ///< member for command option meta information
};
} // namespace job
} // namespace core
} // namespace motion
