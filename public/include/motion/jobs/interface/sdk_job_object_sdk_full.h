#pragma once
/// @file
///
/// @brief This file is part of MExA SDK, it defines the user implementable job objects.
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
#include <functional>
#include <memory>
#include <string>

#include "motion/base/types/i_container_celix.h"
#include "motion/jobs/defines/job_defs_sdk_full.h"
#include "motion/jobs/defines/job_statusdefs_sdk_basic.h"

namespace motion
{
namespace core
{
namespace job
{
  class IJobObject;
  class IJobList;
  class IJobDataHandler;
} // namespace job
namespace dia
{
  class IDia;
} // namespace dia
} // namespace core
} // namespace motion

namespace motion
{
namespace sdk
{
namespace v1
{
/// @brief This is the interface class for user job objects.
class IJobObject
{
public:
  /// @brief Creation callback to be used to create a user implemented job object.
  using CreateCB = std::function<std::unique_ptr<motion::sdk::v1::IJobObject>()>;

  /// @brief Destructor
  virtual ~IJobObject() noexcept = default;

  /// @brief                     Returns a string that identifies the job object and applicable parameter values.
  ///                            This method is used for monitoring the state of issued commands in the motion system.
  ///                            These job object strings are shown in the Datalayer nodes:
  ///                            motion/{axs,kin}/[name]/state/values/act-cmd/functions
  ///                            Also, whenever a new command option is issued, the command option handler builds
  ///                            an activation string which contain job strings (obtained by getJobString).
  ///                            User can request these activation strings:
  ///                            motion/{axs,kin}/[name]/state/diag/cmd-opt-active
  ///                            motion/{axs,kin}/[name]/state/diag/cmd-opt-preselected
  ///                            If the job string should not be visible for this job object, return an empty string.
  ///                            Job objects in motion.core use the following formatting for job object strings :
  ///                            <job object name>(<parameters...>)
  ///                            examples: "", "wait()", "safeZones(zonePCS,zoneMCS)",  "blending(d1=3.0,d2=4.0)"
  ///
  /// @return                    a string, that contains the name of the job object
  virtual std::string getJobString() const = 0;

  /// @brief                     Adds jobs of this class to the given joblist.
  ///                            This method is being called multiple times for different JobListTypes.
  ///                            In order to add a job, one needs to use IJobList interface.
  ///
  /// @param[in]  jobList        Reference to joblist interface where the jobs should be added.
  /// @param[in]  jobListType    Type of joblist.
  ///
  /// @retval STS_OK             If job is added successfully or if there exists no job to be added.
  /// @return                    Return an error if an error occurs.
  virtual motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList& jobList,
                                                        motion::core::job::JobListTypes jobListType) = 0;

  /// @brief                     Register data that this job object must publish so other job objects access it
  ///                            (typically read as const data).
  ///                            If this job has an output data which it shares with other jobs,
  ///                            it needs to register this data via JobDataHandler interface's registerPublish method.
  ///
  /// @param[in]  handler        Reference to the JobDataHandler interface
  ///
  /// @return                    Indicates success or error.
  virtual motion::core::job::JobResult registerOutputs([[maybe_unused]] motion::core::job::IJobDataHandler& handler)
  {
    return motion::core::job::JobResult::STS_OK;
  }

  /// @brief                     Register to read data that was published by others (e.g. other job objects)
  ///                            If this method depends on the data which is published by other jobs,
  ///                            it needs to register to this job data via JobDataHandler interface's registerRead method.
  ///
  /// @param[in]  handler        Reference to the JobDataHandler interface
  ///
  /// @return                    Indicates success or error.
  virtual motion::core::job::JobResult registerInputs([[maybe_unused]] motion::core::job::IJobDataHandler& handler)
  {
    return motion::core::job::JobResult::STS_OK;
  }

  /// @brief                     Passes the named type container data to the job object.
  ///                            The parameters which are valid for the life time of this object, are passed via this interface.
  ///                            (for ex. parameters coming from the command interface for configuration or calculation)
  ///                            They are non modifiable during execution of jobs.
  ///
  /// @param[in]  jobData        Pointer to named type data.
  ///
  /// @return                    Indicates success or error.
  virtual motion::core::job::JobResult setJobData([[maybe_unused]] const motion::core::IContainer* jobData)
  {
    return motion::core::job::JobResult::STS_OK;
  }

  /// @brief                     Checks whether the named type container data is valid or not
  ///                            This method must be called before setJobData() by the command (option) of this job
  ///
  /// @param[in]      values     parameter of the job object to be checked.
  /// @param[in,out]  diagnosis  diagnosis object to be filled in case of an error
  ///
  /// @retval STS_OK             all parameters are good, the job object can be used with these parameters
  /// @retval ERR_*              there is a problem with the parameters, the system should do some error reaction
  /// @return                    Return an error if an error occurs.
  virtual motion::core::job::JobResult checkParameter([[maybe_unused]] const motion::core::IContainer* values,
                                                      [[maybe_unused]] motion::core::dia::IDia* diagnosis) const
  {
    diagnosis = nullptr;
    return motion::core::job::JobResult::STS_OK;
  }

  /// @brief                     Returns the parameters of the JobObject in a IContainer
  ///                            IContainer is related to the life time of the JobObject.
  ///                            When you destroy the JobObject, the IContainer becomes invalid.
  ///
  /// @retval  nullptr           when this function is not required or supported
  /// @return                    the parameters of the JobObject in a IContainer
  virtual const motion::core::IContainer* getJobData() const
  {
    return nullptr;
  }

  /// @brief                     Provides the motion kernel with the information,
  ///                            if this JobObject should be copied to inserted commands
  ///
  /// @retval  true              the job object should be copied.
  /// @retval  false             the job object should not be copied.
  virtual bool copyToInsertCmd() const
  {
    return false;
  }

  /// @brief                     Copies the output variables to the job object in the parameter.
  ///                            This method is used for job objects, that are in an inserted command.
  ///                            The motion kernel adds all job objects, that are in the parent command,
  ///                            also in the child(inserted) command - depending on copyToInsertCmd().
  ///                            For each added JobObject, also copyOutputs() is called.
  ///                            The JobObject can use this method, to copy internal data from the job object of
  ///                            the parent command to the job object of the child(inserted) command.
  ///
  /// @param[in]  destObj        pointer to job object in which the outputs should be copied.
  ///
  /// @return                    Indicates success or error.
  virtual motion::core::job::JobResult copyOutputs([[maybe_unused]] IJobObject* destObj)
  {
    return motion::core::job::JobResult::STS_OK;
  }

  /// @brief                     Set the member m_coreJobObjectPtr. This instance could be used further in order to
  ///                            obtain information that requires motion::core::job::IJobObject object.
  /// @param[in]  coreJobObjPtr  pointer to motion core job object
  void setCoreJobObjectPtr(motion::core::job::IJobObject* coreJobObjPtr)
  {
    m_coreJobObjectPtr = coreJobObjPtr;
  }

protected:
  motion::core::job::IJobObject* m_coreJobObjectPtr{nullptr}; ///< a pointer to correspondent job object in motion kernel
};
} // namespace v1

/// @brief using declaration of which version of the IJobObject interface being used
using IJobObject = v1::IJobObject;
} // namespace sdk
} // namespace motion
