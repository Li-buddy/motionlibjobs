#pragma once

/// @file
///
/// This file is part of the motion library and defines a job object for
/// the operation mode handling of the axis 
///
/// @copyright (C) 2018-2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 



// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/interface/op_mode_switch_helper.h"
#include "motion/jobs/defines/job_data_defs.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace data
    {
      class IAxsData;
    }
  }
}


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace opmode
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

      /// @brief This class provides the needed logic to switch the operation mode of an axis.
      class JobObjOpMode : public job::JobObjectBase
      {
      public: // methods

        /// @brief Constructor.
        explicit JobObjOpMode() = default;

        /// @brief Destructor.
        virtual ~JobObjOpMode() = default;

        /// delete unwanted Copy Constructor.
        JobObjOpMode(const JobObjOpMode&) = delete;
        /// delete unwanted assignment Constructor.
        JobObjOpMode& operator=(JobObjOpMode const&) = delete;

        /// @brief This method returns the class name.
        ///
        /// @return                      Return class name.
        static const char* getClassName(void) { return (CLASS_NAME(JobObjOpMode)); }

        job::JobResult addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType) final;
        job::JobResult registerInputs(job::IJobDataHandler* handler) final;
        IAmCreatable *createNew() const final;
        IDType getID() const final;
        std::string getJobString( ) const final;

      private: // methods

        /// @brief    This method is added to the preexecute joblist and switches the operation mode of the connected device.
        /// @return   Returns if the switching was successfull.
        job::JobResult switchOperationMode();

      private: // data

        OpModeSwitchHelper::Context m_context {};               ///< context for the operation mode switch

        // inputs
        const IObjPtr* m_iObjPtr{};                             ///< (INPUT) Make interface to object pointer accessible from JobDataHandle
        const TargetAxisOperationMode* m_targetOperationMode{}; ///< (INPUT) Make target operation mode accessible from JobDataHandle
        const ICmdPtr* m_iCmdPtr {};                            ///< (INPUT) Pointer to the command
        const CmdMainDiagnosis* m_cmdMainDiag {};               ///< (INPUT) Pointer to the main diagnosis code of the command
                                                                ///<         accessible from JobDataHandle

        std::uint32_t m_opModeSwitchTimeout {};                      ///< timeout for the operation mode switch (in cycles)

      };
    }
  }
}
